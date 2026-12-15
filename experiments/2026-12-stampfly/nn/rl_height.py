"""Train a neural-network height controller with RL (PPO) in sim.py and compare it with the firmware PID.

Pilot -> NN -> motors: the NN sees the up/down button (as a climb speed), the height error since the button was
released, climb speed, battery voltage, its previous output and a slow error integral. It outputs the average motor
duty, inside the same +-15% window around hover that the firmware clamps the PID to. It runs at 100 Hz.

    .venv/bin/python rl_height.py train [--steps 3e6]   # -> out/height_policy.zip
    .venv/bin/python rl_height.py compare                # NN vs firmware PID on the same 200 random episodes
    .venv/bin/python rl_height.py replay                 # NN on real black box flights vs what the PID did
    .venv/bin/python rl_height.py export                 # -> ../src/nn_height_weights.h (shadow mode firmware)
"""
import argparse
import pathlib

import numpy as np
from gymnasium import spaces
from stable_baselines3.common.vec_env import VecEnv

import sim

OUT = pathlib.Path(__file__).resolve().parent / "out"
POLICY = OUT / "height_policy.zip"
SUBSTEPS = 4          # 400 Hz physics, 100 Hz policy
EPISODE_S = 15.0
ACT_RANGE = 0.15      # +-15% of hover duty, the firmware's clamp
I_TAU = 2.0           # s, leaky integral of the height error
N_OBS = 7


CLEARANCE_MIN, LIMIT_SINK = 0.2, 0.15  # firmware floor rule: closer than this and not held down -> climb at this


def features(e, vz, vz_cmd, vbat, a_prev, integ, following, low, dt):
    """The network's 7 inputs and the updated integral. src/nn_height.cpp computes exactly the same.

    e: height target - height (m); vz: climb speed (m/s); vz_cmd: pilot's climb speed (m/s); low: under the floor rule;
    following: the target is following the drone (button held, braking after release, or the floor rule), see Brake.
    While following, e is ~0, so the integral also collects the climb-speed error: a weak drone in a downdraft
    still gets pushed up, and after a release it keeps braking until it has stopped.
    """
    vz_cmd = np.where(low, np.maximum(vz_cmd, LIMIT_SINK), vz_cmd)
    following = following | low
    err = np.clip(e, -0.3, 0.3) + np.where(following, 0.5 * np.clip(vz_cmd - vz, -0.5, 0.5), 0.0)
    integ = integ + (err - integ) * dt / I_TAU
    obs = np.stack(np.broadcast_arrays(
        np.clip(e / 0.3, -3, 3), np.clip(vz / 0.5, -3, 3), vz_cmd / sim.PILOT_VZ, (vbat - 3.8) / 0.3,
        a_prev, integ / 0.1, following.astype(float)), -1).astype(np.float32)
    return obs, integ


class Brake:
    """The firmware's button logic (flight_control.cpp): after a release the height target keeps following the drone
    while it brakes, until it has stopped (|climb speed| < 0.05 m/s) or for at most 1 s; then it holds there."""

    def __init__(self, n):
        self.was = np.zeros(n, bool)
        self.on = np.zeros(n, bool)
        self.t = np.zeros(n)

    def reset(self, m):
        self.was[m] = self.on[m] = False

    def update(self, pressing, vz, dt):
        released = self.was & ~pressing
        self.t = np.where(released, 0.0, self.t + dt)
        self.on = ~pressing & (self.on | released) & ~((np.abs(vz) < 0.05) | (self.t > 1.0))
        self.was = pressing.copy()
        return pressing | self.on


class Controller:
    """Shared by the RL env and the comparison: holds the hold-height and the observation features."""

    def __init__(self, n):
        self.n = n
        self.z_hold = np.zeros(n)
        self.integ = np.zeros(n)
        self.a_prev = np.zeros(n)
        self.duty = np.zeros(n)
        self.thr = np.zeros(n)
        self.brake = Brake(n)

    def filt(self, target):
        """The firmware's output path, same as for the PID: Thrust_filtered (10 ms), then the duty filter (3 ms)."""
        self.thr = self.thr * 0.01 / (0.01 + sim.DT) + target * sim.DT / (0.01 + sim.DT)
        self.duty = self.duty * 0.003 / (0.003 + sim.DT) + self.thr * sim.DT / (0.003 + sim.DT)
        return self.duty

    def reset(self, m, s):
        self.z_hold[m] = s.z_est[m]
        self.brake.reset(m)
        self.integ[m] = 0
        self.a_prev[m] = 0
        self.duty[m] = self.thr[m] = sim.hover_duty(s.v_oc[m])

    def obs(self, s):
        pressing = np.abs(s.stick) >= 0.2
        low = (s.z_est < CLEARANCE_MIN) & (s.stick > -0.2)
        vz = getattr(s, "vz_est_n", s.vz_est)
        following = self.brake.update(pressing, vz, SUBSTEPS * sim.DT)
        # the height target follows the drone while the button is held and while braking after it (like the firmware)
        self.z_hold = np.where(following | low, s.z_est, self.z_hold)
        vz_cmd = s.vz_cmd if hasattr(s, "vz_cmd") else np.zeros(self.n)
        obs, self.integ = features(self.z_hold - s.z_est, vz, vz_cmd, getattr(s, "vmeas", s.v_oc), self.a_prev,
                                   self.integ, following, low, SUBSTEPS * sim.DT)
        return obs

    def duty_target(self, a, s):
        v = getattr(s, "vmeas", s.v_oc)
        return sim.hover_duty(v) * (1 + ACT_RANGE * np.clip(a, -1, 1))


class HeightEnv(VecEnv):
    def __init__(self, n=64, seed=0):
        self.s = sim.Sim(n, seed)
        self.c = Controller(n)
        super().__init__(n, spaces.Box(-5, 5, (N_OBS,), np.float32), spaces.Box(-1, 1, (1,), np.float32))
        self._actions = None
        self.ep_ret = np.zeros(n)
        self.ep_len = np.zeros(n, int)

    def reset(self):
        m = np.ones(self.num_envs, bool)
        self.s.reset(m)
        self.s.pilot()
        self.c.reset(m, self.s)
        return self.c.obs(self.s)

    def step_async(self, actions):
        self._actions = actions

    def step_wait(self):
        s, c = self.s, self.c
        a = np.clip(self._actions[:, 0], -1, 1)
        target = c.duty_target(a, s)
        crashed = np.zeros(self.num_envs, bool)
        for _ in range(SUBSTEPS):
            s.pilot()
            crashed |= s.step(c.filt(target))
        obs = c.obs(s)
        e = c.z_hold - s.z
        ve = s.vz - s.vz_cmd
        rew = (1 - np.abs(e) / 0.15 - 1.0 * np.abs(ve) / 0.3 - 0.15 * a ** 2 - 1.5 * np.abs(a - c.a_prev))
        rew = np.maximum(rew, -3) - 100 * crashed
        c.a_prev = a
        self.ep_ret += rew
        self.ep_len += 1
        done = crashed | (s.t >= EPISODE_S)
        infos = [{} for _ in range(self.num_envs)]
        if done.any():
            for i in np.flatnonzero(done):
                infos[i] = {"terminal_observation": obs[i].copy(), "TimeLimit.truncated": not crashed[i],
                            "episode": {"r": self.ep_ret[i], "l": self.ep_len[i]}}
            self.ep_ret[done] = 0
            self.ep_len[done] = 0
            s.reset(done)
            s.pilot()
            c.reset(done, s)
            obs[done] = c.obs(s)[done]
        return obs, rew.astype(np.float32), done, infos

    # VecEnv boilerplate
    def close(self):
        pass

    def get_attr(self, name, indices=None):
        return [getattr(self, name)] * self.num_envs

    def set_attr(self, name, value, indices=None):
        setattr(self, name, value)

    def env_method(self, *a, **k):
        return [None] * self.num_envs

    def env_is_wrapped(self, wrapper_class, indices=None):
        return [False] * self.num_envs

    def seed(self, seed=None):
        return [seed] * self.num_envs


def train(steps):
    from stable_baselines3 import PPO

    OUT.mkdir(exist_ok=True)
    env = HeightEnv(64)
    model = PPO("MlpPolicy", env, n_steps=256, batch_size=4096, n_epochs=5, learning_rate=3e-4, gamma=0.99,
                gae_lambda=0.95, ent_coef=0.0, clip_range=0.2, verbose=1,
                policy_kwargs=dict(net_arch=dict(pi=[64, 64], vf=[64, 64]), log_std_init=-1.0))
    model.learn(int(steps), progress_bar=False)
    model.save(POLICY)
    print("saved", POLICY)


def mlp_weights():
    """(W, b) list of the deterministic policy: obs -> tanh -> tanh -> action mean."""
    from stable_baselines3 import PPO

    p = PPO.load(POLICY, device="cpu").policy
    layers = [m for m in p.mlp_extractor.policy_net if hasattr(m, "weight")] + [p.action_net]
    return [(l.weight.detach().numpy().astype(np.float32), l.bias.detach().numpy().astype(np.float32)) for l in layers]


def nn_forward(weights, x):
    """Same math as the C code will do."""
    for k, (W, b) in enumerate(weights):
        x = x @ W.T + b
        if k < len(weights) - 1:
            x = np.tanh(x)
    return x[:, 0]


def run(controller, n=200, seed=123, randomize=True, seconds=EPISODE_S, harsh=False, battery=None):
    """Fly n episodes with 'pid' or 'nn'; returns metrics."""
    s = sim.Sim(n, seed, randomize, harsh)
    if battery is not None:
        s.v_oc[:] = battery
    m = np.ones(n, bool)
    s.pilot()
    pid = sim.FirmwarePID(n)
    pid.reset(m, s)
    c = Controller(n)
    c.reset(m, s)
    w = mlp_weights() if controller == "nn" else None
    hold_t = np.zeros(n)
    was_press = np.zeros(n, bool)
    since_rel = np.full(n, np.inf)
    z_rel, rel_dir, os_max, overshoots = np.zeros(n), np.zeros(n), np.zeros(n), []
    log = {k: [] for k in ("hold_err", "climb_err", "duty", "crash")}
    crashed = np.zeros(n, bool)
    hold_ref = s.z_est.copy()
    target = None
    for k in range(int(seconds / sim.DT)):
        s.pilot()
        if controller == "pid":
            duty = pid(s)
        else:
            if k % SUBSTEPS == 0:
                a = nn_forward(w, c.obs(s))
                target = c.duty_target(a, s)
                c.a_prev = a
            duty = c.filt(target)
        crashed |= s.step(duty)
        # metrics are independent of how each controller defines its target:
        # hold = button released for > 1.5 s: deviation from the height 1.5 s after release (sag + bobbing)
        idle = np.abs(s.stick) < 0.2
        # overshoot: how far it keeps going past where the button was released, within 2 s
        released = was_press & idle
        rel_dir = np.where(released, np.sign(prev_cmd), rel_dir) if k else rel_dir
        z_rel = np.where(released, s.z, z_rel)
        os_max = np.where(released, 0.0, os_max)
        since_rel = np.where(released, 0.0, since_rel + sim.DT)
        since_rel = np.where(~idle, np.inf, since_rel)
        tracking = since_rel <= 2.0
        os_max = np.where(tracking, np.maximum(os_max, rel_dir * (s.z - z_rel)), os_max)
        done_os = (since_rel > 2.0) & (since_rel - sim.DT <= 2.0)
        overshoots += list(os_max[done_os & (rel_dir != 0)])
        was_press = ~idle
        prev_cmd = s.vz_cmd.copy()
        hold_t = np.where(idle, hold_t + sim.DT, 0)
        hold_ref = np.where(hold_t < 1.5, s.z, hold_ref)
        if k % 4 == 0:
            log["hold_err"].append(np.where(hold_t >= 1.5, s.z - hold_ref, np.nan))
            log["climb_err"].append(np.where(~idle & (s.t > 0.5), s.vz - s.vz_cmd, np.nan))
            log["duty"].append(duty)
    he = np.array(log["hold_err"])
    ce = np.array(log["climb_err"])
    return dict(
        hold_rms_cm=100 * np.sqrt(np.nanmean(he ** 2)),
        hold_p95_cm=100 * np.nanpercentile(np.abs(he), 95),
        climb_rms=np.sqrt(np.nanmean(ce ** 2)),
        duty_jitter=np.mean(np.abs(np.diff(np.array(log["duty"]), axis=0))) * 1000,
        crashes=int(crashed.sum()),
        overshoot_cm=100 * np.mean(overshoots) if overshoots else float("nan"),
    )


def compare():
    for randomize, harsh, label in ((False, False, "nominal drone"),
                                    (True, False, "randomised drones (motor curve, lag, drag, hover +-6%)"),
                                    (True, True, "randomised + worst-case sensors (30 Hz height, 3x noise, slow climb speed)")):
        print(f"\n{label}, 200 episodes x 15 s, same pilot and air for both:")
        print(f"  {'':5s} {'hold rms':>9s} {'hold p95':>9s} {'climb rms':>10s} {'overshoot':>10s} {'duty jitter':>12s} {'crashes':>8s}")
        for ctl in ("pid", "nn"):
            r = run(ctl, randomize=randomize, harsh=harsh)
            print(f"  {ctl:5s} {r['hold_rms_cm']:7.1f}cm {r['hold_p95_cm']:7.1f}cm {r['climb_rms']:7.3f}m/s "
                  f"{r['overshoot_cm']:8.1f}cm {r['duty_jitter']:10.2f}e-3 {r['crashes']:8d}")


def replay():
    """Feed real black box flights to the network (open loop) next to what the PID did, in the same units.

    Before flashing: the network should mostly agree in direction with the PID and rarely sit at its +-1 limit.
    """
    import flightlog as fl

    w = mlp_weights()
    for f in fl.flight_files()[-6:]:
        segs = fl.segments(fl.load(f))
        if not segs:
            continue
        seg = max(segs, key=len)
        seg = seg[seg.t > seg.t.iloc[0] + 3].reset_index(drop=True)  # after the takeoff hop
        t, z = seg.t.to_numpy(), seg.alt.to_numpy()
        vz = np.convolve(np.gradient(z, t), np.ones(3) / 3, "same")  # Alt_velocity is not logged
        integ, a_prev, out, brake = 0.0, 0.0, [], Brake(1)
        for i in range(len(seg)):
            sz = seg.stick_z.iloc[i]
            press = abs(sz) >= 0.2
            e = seg.alt_ref.iloc[i] - z[i]
            low = seg.below_mm.iloc[i] / 1000 < CLEARANCE_MIN and sz > -0.2 if "below_mm" in seg else False
            dt = t[i] - t[max(i - 1, 0)]
            following = brake.update(np.array([press]), np.array([vz[i]]), dt)[0]
            x, integ = features(e, vz[i], sim.PILOT_VZ * sz if press else 0.0, seg.vbat.iloc[i], a_prev, integ,
                                np.bool_(following), np.bool_(low), dt)
            x = x[None]
            a_prev = float(np.clip(nn_forward(w, x)[0], -1, 1))
            out.append(a_prev)
        a = np.array(out)
        pid = np.clip((seg.duty / sim.hover_duty(seg.vbat) - 1) / ACT_RANGE, -1, 1).to_numpy()
        print(f"{seg.flight[0]}: NN mean {a.mean():+.2f} sd {a.std():.2f} at limit {100 * (abs(a) > 0.99).mean():3.0f}%"
              f"  | PID mean {pid.mean():+.2f} sd {pid.std():.2f} | agreement (corr) {np.corrcoef(a, pid)[0, 1]:+.2f}")


def battery_check():
    """Full vs tired battery: does the network cope with the sag better than the PID?"""
    print(f"\nby battery (randomised drones, realistic air, 200 episodes each):")
    for v in (4.1, 3.8, 3.5):
        rp, rn = run("pid", battery=v), run("nn", battery=v)
        print(f"  {v:.1f} V: hold PID {rp['hold_rms_cm']:4.1f} cm / NN {rn['hold_rms_cm']:4.1f} cm | "
              f"overshoot PID {rp['overshoot_cm']:4.1f} / NN {rn['overshoot_cm']:4.1f} cm | floor PID {rp['crashes']} / NN {rn['crashes']}")


def cfloat(v):
    """A valid C float literal (0f is not one)."""
    return f"{float(v):.8e}f"


def export():
    w = mlp_weights()
    path = pathlib.Path(__file__).resolve().parent.parent / "src" / "nn_height_weights.h"
    lines = ["// Generated by nn/rl_height.py export -- do not edit. Height policy: obs[7] -> 64 -> 64 -> 1 (tanh).",
             "#pragma once", f"#define NN_H_IN {w[0][0].shape[1]}", f"#define NN_H_HID {w[0][0].shape[0]}"]
    for k, (W, b) in enumerate(w):
        lines.append(f"static const float NN_H_W{k}[{W.size}] = {{{', '.join(map(cfloat, W.ravel()))}}};")
        lines.append(f"static const float NN_H_B{k}[{b.size}] = {{{', '.join(map(cfloat, b))}}};")
    # test vector so the firmware can check its forward pass on boot
    x = np.array([[0.5, -0.2, 0.0, 0.1, 0.05, 0.3, 0.0]], np.float32)
    lines.append(f"static const float NN_H_TEST_IN[{N_OBS}] = {{{', '.join(map(cfloat, x[0]))}}};")
    lines.append(f"static const float NN_H_TEST_OUT = {cfloat(nn_forward(w, x)[0])};")
    path.write_text("\n".join(lines) + "\n")
    print("wrote", path, f"({sum(W.size + b.size for W, b in w)} parameters)")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["train", "compare", "battery", "replay", "export"])
    ap.add_argument("--steps", type=float, default=3e6)
    a = ap.parse_args()
    {"train": lambda: train(a.steps), "compare": compare, "battery": battery_check, "replay": replay, "export": export}[a.cmd]()
