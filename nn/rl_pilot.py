"""PPO training of the full StampFly pilot network: sticks + sensors -> thrust and roll/pitch/yaw push -> mixer -> motors.

It replaces the whole PID chain (tilt, rotation speed, heading hold, height). Only the firmware's mixer (fixed
geometry) and the motor duty filter stay. Outputs are limited: thrust within +-15% of hover, each push within the
LIM_* duty differences below, every motor within 0..0.95.

Training, in sim3d.py (calibrated on the black box):
  1. warm start: the network copies the simulated firmware PID (behaviour cloning)
  2. PPO, with a curriculum that ramps in the problems seen in the logs: weak motor, battery sag, level
     calibration error, stronger air, hits

    .venv/bin/python rl_pilot.py train [--steps 1.2e7]   # -> out/pilot_policy.zip
    .venv/bin/python rl_pilot.py train --resume out/pilot_policy_h4.zip --steps 1e7   # more PPO at full difficulty
    .venv/bin/python rl_pilot.py compare                  # network vs firmware PID, scenario by scenario
    .venv/bin/python rl_pilot.py bc                       # warm start only (copies the PID) -> out/pilot_bc.zip
    .venv/bin/python rl_pilot.py export [--policy FILE]   # -> ../firmware/src/nn_pilot_weights.h
"""
import argparse
import pathlib

import numpy as np
import torch
from gymnasium import spaces
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.vec_env import VecEnv

import sim
import sim3d as S

OUT = pathlib.Path(__file__).resolve().parent / "out"
POLICY = OUT / __import__("os").environ.get("PILOT_POLICY", "pilot_policy.zip")
BC_POLICY = OUT / "pilot_bc.zip"
PERIOD = int(__import__("os").environ.get("PILOT_PERIOD", 2))  # network runs every PERIOD-th loop (2: ~165 Hz at 330 Hz)
EPISODE_S = 10.0
LIM_T = 0.15           # thrust: +-15% of hover duty (the firmware's height clamp)
LIM_RP = 0.30          # roll / pitch push: duty difference per motor (the real PID went over 0.20 in 0.5% of samples)
LIM_Y = 0.25           # yaw push (over 0.15 in 2.9%)
HIST = int(__import__("os").environ.get("PILOT_HIST", 1))  # how many of its own past outputs the network sees
THRUST_BINS, BIN_S = 4, 0.1  # its thrust over the last 0.4 s, in 0.1 s averages: the part a late height does not show yet
N_OBS, N_ACT = 22 + THRUST_BINS + 4 * HIST, 4
# Error memory as the PID's: plain integrals of the speed errors (they hold a steady correction), clipped here
I_RP_MAX, I_YAW_MAX, I_VZ_MAX = 3.0, 1.0, 1.0
ANGLE_KP, ALT_KP = 5.0, 0.38   # tilt error -> wanted rotation, height error -> wanted climb speed (flight_control.cpp)
# Extra command-to-motor delay drawn per drone, in loops (sim3d.MAX_DELAY_LOOPS): 1 = the firmware applies the
# network's output one loop late. Real wobble under h4 (flights 8-9: 153-188 deg/s) matches this sim at 9-12 ms;
# the real PID (14 deg/s) matches it at 0. Up to 5 loops (15 ms) covers it with margin.
DELAY = (1, 5)
HEIGHT_LAG = (0.05, 0.4)  # s, late height reading per drone (sim3d.MAX_LAG_S)
JERK_W = 2.0              # cost of thrust away from its own last 0.1 s: no sudden thrust. (p2 charged all thrust away from
                          # hover instead, so correcting the height cost more than leaving it: 15-25 cm vs the PID's 10)
EVAL_EVERY = int(float(__import__("os").environ.get("PILOT_EVAL", 2e6)))
CRASH = 200.0             # more than any flight can lose by staying up
ANCHOR = tuple(map(float, __import__("os").environ.get("PILOT_ANCHOR", "1.0,0.1").split(",")))       # cost of moving away from the PID copy it started from, start -> end of training
GAMMA = 0.997             # ~2 s of look-ahead at 165 Hz; 0.99 (0.6 s) is too short with a height reading 0.3 s late

# End to end (PILOT_E2E=1): every episode starts on the floor. Take-off and landing are inputs the network already
# knows: take-off = up held (0.4 m/s) until a random height, landing = down held at the firmware's landing speed;
# below CUT_M the firmware cuts the motors (auto_landing), and the drone resting there scores 1 per step.
E2E = __import__("os").environ.get("PILOT_E2E", "0") == "1"
E2E_S = 16.0
TAKE_ALT = (0.5, 0.8)
LAND_AT = (5.0, 8.0)
LAND_STICK = -0.75    # x PILOT_VZ 0.4 = 0.3 m/s down (the PID lands at 0.15: too slow from 1 m)
CUT_M = 0.10
TAKEOFF, FLYING, LANDING, LANDED = 0, 1, 2, 3


def e2e_start(s, m, rng):
    """Drones m: on the floor, motors about to start, phase TAKEOFF."""
    if not hasattr(s, "phase"):
        s.phase, s.take_alt, s.land_at = np.zeros(s.n, int), np.zeros(s.n), np.zeros(s.n)
    s.floor = True
    k = m.sum()
    s.z[m], s.vz[m], s.z_est[m], s.vz_est[m] = S.Z_REST, 0, S.Z_REST, 0
    s.on_ground[m] = True
    for a in ("roll", "pitch", "p", "q", "r", "roll_m", "pitch_m", "p_m", "q_m", "r_m", "u", "v"):
        getattr(s, a)[m] = 0
    s.phase[m] = TAKEOFF
    s.take_alt[m] = rng.uniform(*TAKE_ALT, k)
    s.land_at[m] = rng.uniform(*LAND_AT, k)


def e2e_sticks(s):
    """After s.pilot(): advance the phases and override the sticks the way the firmware will."""
    ph = s.phase
    ph[(ph == TAKEOFF) & (s.z_est >= s.take_alt)] = FLYING
    ph[(ph == FLYING) & (s.t >= s.land_at)] = LANDING
    ph[(ph == LANDING) & (s.z_est < CUT_M)] = LANDED
    take, down = ph == TAKEOFF, (ph == LANDING) | (ph == LANDED)
    s.stick = np.where(take, 1.0, np.where(down, LAND_STICK, s.stick))
    for a in (s.stick_x, s.stick_y):
        a[take | (ph == LANDED)] = 0
    s.stick_r[take | down] = 0
    s.vz_cmd = np.where(take | down, sim.PILOT_VZ * s.stick, s.vz_cmd)
WOBBLE_W = float(__import__("os").environ.get("PILOT_WOBBLE_W", 1.0))  # wobble cost weight (h4 at 1: 27 deg/s vs PID 18)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def mixer(T, R, P, Y):
    """Duty of FR, FL, RR, RL from thrust duty and pushes, with the firmware mixer's signs."""
    return np.stack([T - R + P + Y, T + R + P - Y, T - R - P - Y, T + R - P + Y], 1)


class Pilot:
    """Everything the network sees, and how its outputs become motor duties. Mirrors the firmware code to come."""

    def __init__(self, n, dt):
        self.n, self.dt = n, dt
        self.z_hold = np.zeros(n)
        self.integ = np.zeros(n)
        self.ir = np.zeros(n)
        self.ip = np.zeros(n)
        self.iy = np.zeros(n)
        self.yaw_hold = np.zeros(n)
        self.was_press = np.zeros(n, bool)
        self.braking = np.zeros(n, bool)
        self.brake_t = np.zeros(n)
        self.a_hist = np.zeros((n, HIST, N_ACT))  # [:, 0] = last output
        self.duty = np.zeros((n, 4))
        self.rate_prev, self.rate_d = np.zeros((n, 3)), np.zeros((n, 3))
        self.bin_len = max(1, round(BIN_S / dt))
        self.t_hist = np.zeros((THRUST_BINS * self.bin_len, n))  # ring of thrust outputs
        self.t_pos = 0

    def reset(self, m, s):
        self.rate_prev[m] = self.rate_d[m] = 0
        self.t_hist[:, m] = 0
        self.z_hold[m] = s.z_est[m]
        self.yaw_hold[m] = s.yaw_m[m]
        for a in (self.integ, self.ir, self.ip, self.iy, self.brake_t):
            a[m] = 0
        self.was_press[m] = self.braking[m] = False
        self.a_hist[m] = 0
        self.duty[m] = sim.hover_duty(s.v_oc[m])[:, None]

    def targets(self, s):
        roll_ref = S.stick_tilt_ref(s.stick_x)
        pitch_ref = S.stick_tilt_ref(S.STICK_PITCH_SIGN * s.stick_y)
        return roll_ref, pitch_ref

    def obs(self, s):
        dt = self.dt
        roll_ref, pitch_ref = self.targets(s)
        er, ep = roll_ref - s.roll_m, pitch_ref - s.pitch_m
        turning = s.stick_r != 0
        self.yaw_hold = np.where(turning, s.yaw_m, self.yaw_hold)
        eh = wrap(self.yaw_hold - s.yaw_m)
        # height, like the firmware: the target follows the drone while the button is held and while braking after it
        pressing = np.abs(s.stick) >= 0.2
        released = self.was_press & ~pressing
        self.brake_t = np.where(released, 0.0, self.brake_t + dt)
        self.braking = ~pressing & (self.braking | released) & ~((np.abs(s.vz_est_n) < 0.05) | (self.brake_t > 400 / 330))
        self.was_press = pressing
        low = (s.z_est < 0.2) & (s.stick > -0.2)
        following = self.following = pressing | self.braking | low
        self.z_hold = np.where(following, s.z_est, self.z_hold)
        vz_cmd = np.where(low, np.maximum(s.vz_cmd, 0.15), s.vz_cmd)
        e = self.z_hold - s.z_est
        # error memory: what the PID's integrals hold; empty on the floor, as the firmware keeps them
        fly = ~s.on_ground
        r_ref = np.where(turning, S.YAW_TURN_RATE * s.stick_r, np.clip(S.YAW_HOLD_KP * eh, -S.YAW_HOLD_MAX, S.YAW_HOLD_MAX))
        vz_ref = np.where(following, vz_cmd, ALT_KP * e)
        self.ir = fly * np.clip(self.ir + (ANGLE_KP * er - s.p_m) * dt, -I_RP_MAX, I_RP_MAX)
        self.ip = fly * np.clip(self.ip + (ANGLE_KP * ep - s.q_m) * dt, -I_RP_MAX, I_RP_MAX)
        self.iy = fly * np.clip(self.iy + (r_ref - s.r_m) * dt, -I_YAW_MAX, I_YAW_MAX)
        self.integ = fly * np.clip(self.integ + (vz_ref - s.vz_est_n) * dt, -I_VZ_MAX, I_VZ_MAX)
        rate = np.stack([s.p_m, s.q_m, s.r_m], 1)
        self.rate_d += ((rate - self.rate_prev) / dt - self.rate_d) * dt / (dt + 0.005)  # rotation acceleration (the PID's D)
        self.rate_prev = rate
        bins = np.roll(self.t_hist, -self.t_pos, 0).reshape(THRUST_BINS, self.bin_len, -1).mean(1).T  # oldest first
        self._e = (er, ep, eh, e, vz_cmd)
        return np.concatenate([np.stack([
            roll_ref / 0.2, pitch_ref / 0.2, np.clip(er / 0.2, -3, 3), np.clip(ep / 0.2, -3, 3),
            np.clip(s.p_m / 3, -3, 3), np.clip(s.q_m / 3, -3, 3), np.clip(s.r_m / 3, -3, 3),
            s.stick_r, np.clip(eh / 0.5, -3, 3),
            np.clip(e / 0.3, -3, 3), np.clip(s.vz_est_n / 0.5, -3, 3), vz_cmd / sim.PILOT_VZ,
            following.astype(float), self.integ / 0.3, (s.vmeas - 3.8) / 0.3,
            self.ir, self.ip, self.iy / 0.3, np.clip((s.acc - 1) / 0.2, -3, 3)], 1),
            np.clip(self.rate_d / 50, -3, 3), bins, self.a_hist.reshape(self.n, -1)], 1).astype(np.float32)

    @property
    def a_prev(self):
        return self.a_hist[:, 0]

    @a_prev.setter
    def a_prev(self, a):
        """Record a new output: the history shifts by one (the motors still carry the last few, ~30 ms of lag)."""
        self.a_hist = np.concatenate([np.asarray(a, dtype=float)[:, None], self.a_hist[:, :-1]], 1)
        self.t_hist[self.t_pos] = np.asarray(a)[:, 0]
        self.t_pos = (self.t_pos + 1) % len(self.t_hist)

    def to_duty(self, a, s):
        a = np.clip(a, -1, 1)
        T = sim.hover_duty(s.vmeas) * (1 + LIM_T * a[:, 0])
        return mixer(T, LIM_RP * a[:, 1], LIM_RP * a[:, 2], LIM_Y * a[:, 3])

    def filt(self, target, loop_dt):
        self.duty = self.duty * 0.003 / (0.003 + loop_dt) + target * loop_dt / (0.003 + loop_dt)
        return np.clip(self.duty, 0.0, 0.95)

    @staticmethod
    def from_duty(duty4, s):
        """Inverse of to_duty: the action that the firmware PID's motor duties correspond to (for the warm start)."""
        fr, fl, rr, rl = duty4.T
        T = duty4.mean(1)
        return np.clip(np.stack([(T / sim.hover_duty(s.vmeas) - 1) / LIM_T,
                                 (fl + rl - fr - rr) / 4 / LIM_RP,
                                 (fr + fl - rr - rl) / 4 / LIM_RP,
                                 (fr + rl - fl - rr) / 4 / LIM_Y], 1), -1, 1)


def apply_issues(s, m, d, rng):
    """The problems from the logs, at difficulty d (0 = clean drone, 1 = full): see the table in the README."""
    k = m.sum()
    if k == 0 or d <= 0:
        return
    weak = rng.random(k) < 0.25 * d  # one weak motor (damaged prop, hair): 75-90%
    km = s.k_mot[m]
    idx = rng.integers(0, 4, k)
    km[np.arange(k)[weak], idx[weak]] *= rng.uniform(0.75, 0.9, weak.sum())
    s.k_mot[m] = km
    s.r_bat[m] *= rng.uniform(1, 1 + 0.5 * d, k)                                # battery sags harder (real: <= 1.5x)
    s.v_oc[m] = np.where(rng.random(k) < 0.3 * d, rng.uniform(3.5, 3.65, k), s.v_oc[m])  # tired battery (real flights to 3.43 V loaded)
    s.off_r[m] = np.radians(rng.uniform(-2, 2, k) * d)                          # level calibration error
    s.off_p[m] = np.radians(rng.uniform(-2, 2, k) * d)
    s.air_sd[m] *= rng.uniform(0.5, 1 + d, k)                                   # air
    s.bias_p[m] *= 1 + d
    s.bias_q[m] *= 1 + d


class PilotEnv(VecEnv):
    def __init__(self, n=64, seed=0):
        self.s = S.Sim3D(n, seed, randomize=True, hits=False)
        self.s.delay_range = DELAY
        self.s.lag_range = HEIGHT_LAG
        self.c = Pilot(n, PERIOD / S.LOOP_HZ)
        self.rng = np.random.default_rng(seed + 1)
        self.difficulty = 0.0
        self.anchor_w, self.anchor = 0.0, None  # frozen weights of the PID copy (train())
        super().__init__(n, spaces.Box(-5, 5, (N_OBS,), np.float32), spaces.Box(-1, 1, (N_ACT,), np.float32))
        self.ep_ret = np.zeros(n)
        self.ep_len = np.zeros(n, int)

    def _reset(self, m):
        self.s.reset(m)
        apply_issues(self.s, m, self.difficulty, self.rng)
        self.s.hits = self.difficulty >= 0.5
        if E2E:
            e2e_start(self.s, m, self.rng)
        self.s.pilot()
        if E2E:
            e2e_sticks(self.s)
        self.c.reset(m, self.s)

    def reset(self):
        self._reset(np.ones(self.num_envs, bool))
        self._obs = self.c.obs(self.s)
        return self._obs

    def step_async(self, actions):
        self._a = actions

    def step_wait(self):
        s, c = self.s, self.c
        a = np.clip(self._a, -1, 1)
        target = c.to_duty(a, s)
        crashed = np.zeros(self.num_envs, bool)
        for _ in range(PERIOD):
            s.pilot()
            duty = c.filt(target, 1 / S.LOOP_HZ)
            if E2E:
                e2e_sticks(s)
                duty = np.where((s.phase == LANDED)[:, None], 0.0, duty)  # the firmware cut the motors
            crashed |= s.step4(duty)
        da = np.abs(a - c.a_prev).sum(1)
        recent = c.t_hist[(c.t_pos - 1 - np.arange(c.bin_len)) % len(c.t_hist)].mean(0)
        c.a_prev = a  # before the observation: like on the drone, it sees the output it just sent
        obs = c.obs(s)
        er, ep, eh, e, vz_cmd = c._e
        turning = s.stick_r != 0
        yaw_err = np.where(turning, np.abs(s.r - S.YAW_TURN_RATE * s.stick_r) / 1.0, np.abs(eh) / 0.1)
        # Each term ~1 when clearly off. Reward = exp(-cost/2): always 0..1, so staying up always pays more than
        # crashing (round 1's mostly negative reward made an early crash the cheaper way out).
        cost = ((np.abs(er) + np.abs(ep)) / 0.1                  # tilt follows the stick (6 deg total ~ 1)
                + np.minimum(yaw_err, 3)                         # turn rate / heading hold
                + WOBBLE_W * (np.abs(s.p) + np.abs(s.q)) / 1.75  # no wobble: 100 deg/s ~ 1 (round 2 rocked at 40-60 deg/s)
                + 1.0 * da                                       # smooth motors
                + 0.05 * (a[:, 1:] ** 2).sum(1)
                + JERK_W * (a[:, 0] - recent) ** 2)
        if self.anchor is not None:
            cost = cost + self.anchor_w * ((a - np.clip(nn_forward(self.anchor, self._obs), -1, 1)) ** 2).sum(1)
        # Height apart and in a straight line, so being further off always costs more: 1 = on target, -1 = 30 cm off or
        # clearly the wrong speed. Real height, not the late reading; back to the target at up to 0.4 m/s, no rush.
        dz = np.where(c.following, 0.0, c.z_hold - s.z)
        v_want = np.where(c.following, vz_cmd, np.clip(dz, -0.4, 0.4))
        height = np.maximum(1 - np.abs(dz) / 0.15 - 0.5 * np.abs(s.vz - v_want) / 0.3, -1)
        rew = 0.5 * np.exp(-0.5 * cost) + 0.5 * height - CRASH * crashed
        if E2E:
            rew = np.where(s.phase == LANDED, 1.0, rew) - CRASH * crashed * (s.phase == LANDED)
        self.ep_ret += rew
        self.ep_len += 1
        done = crashed | (s.t >= (E2E_S if E2E else EPISODE_S))
        infos = [{} for _ in range(self.num_envs)]
        if done.any():
            for i in np.flatnonzero(done):
                infos[i] = {"terminal_observation": obs[i].copy(), "TimeLimit.truncated": not crashed[i],
                            "episode": {"r": self.ep_ret[i], "l": self.ep_len[i]}}
            self.ep_ret[done] = 0
            self.ep_len[done] = 0
            s.t[done] = 0
            self._reset(done)
            obs[done] = c.obs(s)[done]
        self._obs = obs
        return obs, rew.astype(np.float32), done, infos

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


class DelayRamp(BaseCallback):
    """Extra delay ramps in from DELAY[0] to DELAY[1] over the first half (a network trained without it, like h4,
    crashes at full delay at first)."""

    def __init__(self, total):
        super().__init__()
        self.total = total

    def _on_step(self):
        hi = DELAY[0] + (DELAY[1] - DELAY[0]) * min(1.0, self.num_timesteps / (0.5 * self.total))
        self.training_env.s.delay_range = (DELAY[0], int(round(hi)))
        lo, top = HEIGHT_LAG
        self.training_env.s.lag_range = (lo, lo + (top - lo) * min(1.0, self.num_timesteps / (0.5 * self.total)))
        return True


class Curriculum(BaseCallback):
    """Problems ramp in from 0 to full over the first 60% of training."""

    def __init__(self, total):
        super().__init__()
        self.total = total

    def _on_step(self):
        self.training_env.difficulty = min(1.0, self.num_timesteps / (0.6 * self.total))
        return True


class KeepBest(BaseCallback):
    """Every `every` steps: fly the hardest scenarios in the sim and save the network if it is the best so far.
    PPO can get worse with more training (h4L collapsed after 8M steps), so the end of a run is not the result."""

    def __init__(self, every, path):
        super().__init__()
        self.every, self.path, self.next, self.best = every, path, every, None

    def _on_step(self):
        if self.num_timesteps < self.next:
            return True
        self.next += self.every
        p = self.model.policy
        layers = [m for m in p.mlp_extractor.policy_net if hasattr(m, "weight")] + [p.action_net]
        w = [(l.weight.detach().cpu().numpy(), l.bias.detach().cpu().numpy()) for l in layers]
        r = [run("nn", w=w, delay=DELAY, lag=HEIGHT_LAG, **SCENARIOS[k]) for k in ("+ weak motor / sag / calibration / air", "+ hits")]
        crashes = sum(x["crashes"] for x in r)
        missed = sum(128 - x["crashes"] - x.get("landed", 128 - x["crashes"]) for x in r)  # e2e: up but never landed
        score = crashes + 0.5 * missed + sum(x["tilt"] + x["height"] + x["bob"] / 5 + x["wobble"] / 5 for x in r)  # lower is better
        best = self.best is None or score < self.best
        print(f"eval {self.num_timesteps / 1e6:.1f}M: crashes {crashes}/256, tilt {r[0]['tilt']:.2f}/{r[1]['tilt']:.2f} deg, "
              f"height {r[0]['height']:.1f}/{r[1]['height']:.1f} cm, bob {r[0]['bob']:.0f}/{r[1]['bob']:.0f} cm/s, wobble {r[0]['wobble']:.0f}/{r[1]['wobble']:.0f} deg/s, "
              f"follow {100 * r[1]['follow']:.0f}%" + (f", landed {sum(x['landed'] for x in r)}/256 at {r[0]['touch']:.2f} m/s"
              if E2E else "") + f", score {score:.1f}{'  <- best, saved' if best else ''}", flush=True)
        if best:
            self.best = score
            self.model.save(self.path)
        return True


def pid_examples(env, seconds=240.0):
    """Behaviour cloning: the network's mean action learns to copy the simulated firmware PID. The PID flies while random
    pushes are added to its outputs (a different strength per drone), so the copy also sees how it corrects errors, and
    cannot just repeat its own last output."""
    s, c, n = env.s, env.c, env.num_envs
    pid = S.FirmwarePID3D(n)
    m = np.ones(n, bool)
    s.delay_range = (0, 1)  # the real PID behaves like the sim without extra delay
    env.reset()
    pid.reset(m, s)
    X, Y = [], []
    push, size, rng = np.zeros((n, N_ACT)), np.linspace(0, 1, n)[:, None] * np.array([0.5, 0.35, 0.35, 0.35]), np.random.default_rng(5)
    for k in range(int(seconds * S.LOOP_HZ / PERIOD)):
        push += -push * 0.15 + size * np.sqrt(0.28) * rng.normal(0, 1, push.shape)  # ~40 ms long
        x = c.obs(s)
        y = None
        for _ in range(PERIOD):
            s.pilot()
            if E2E:
                e2e_sticks(s)
                g = s.on_ground  # the firmware keeps the PID empty on the floor
                if g.any():
                    pid.reset(g, s)
            d = pid(s)
            if y is None:
                y = Pilot.from_duty(d, s)  # the PID's answer right after this observation
            d = np.clip(d + mixer(sim.hover_duty(s.vmeas) * LIM_T * push[:, 0], LIM_RP * push[:, 1], LIM_RP * push[:, 2],
                                  LIM_Y * push[:, 3]), 0, 0.95)
            if E2E:
                d = np.where((s.phase == LANDED)[:, None], 0.0, d)
            dead = s.step4(d)
        use = s.phase != LANDED if E2E else m
        X.append(x[use])
        Y.append(y[use])
        c.a_prev = np.clip(y + push, -1, 1)
        done = dead | (s.t >= (E2E_S if E2E else EPISODE_S))
        if done.any():  # only the finished ones
            s.t[done] = 0
            env._reset(done)
            pid.reset(done, s)
    return torch.as_tensor(np.concatenate(X)), torch.as_tensor(np.concatenate(Y), dtype=torch.float32)


def warm_start(model, env, data=None):
    """The network becomes a copy of the simulated PID (pid_examples)."""
    X, Y = data or pid_examples(env)
    p = model.policy
    params = list(p.mlp_extractor.policy_net.parameters()) + list(p.action_net.parameters())
    opt = torch.optim.Adam(params, lr=1e-3)
    for i in range(15000):
        for g in opt.param_groups:
            g["lr"] = 1e-3 * (1 - i / 15000) + 1e-5
        b = torch.randint(0, len(X), (2048,))
        mean = p.action_net(p.mlp_extractor.forward_actor(p.extract_features(X[b], p.pi_features_extractor)))
        loss = ((mean - Y[b]) ** 2).mean()
        opt.zero_grad()
        loss.backward()
        opt.step()
    print(f"warm start: copied the simulated PID on {len(X)} samples, error {loss.item():.4f}")


def new_model(env, hidden=64):
    from stable_baselines3 import PPO

    return PPO("MlpPolicy", env, n_steps=256, batch_size=8192, n_epochs=5, learning_rate=2e-4, gamma=GAMMA,
                gae_lambda=0.95, clip_range=0.2, verbose=1,
                policy_kwargs=dict(net_arch=dict(pi=[hidden, hidden], vf=[128, 128]),
                                   log_std_init=float(__import__("os").environ.get("PILOT_LOGSTD", -1.5))))


def bc():
    OUT.mkdir(exist_ok=True)
    env = PilotEnv(64)
    model = new_model(env)
    warm_start(model, env)
    model.save(BC_POLICY)
    print("saved", BC_POLICY)


class FromPid(BaseCallback):
    """The PID copy stays as it is while the critic learns to judge it (first 1M steps: an untrained critic would push
    it in random directions); then it improves, held near the PID copy by a cost that fades out (ANCHOR)."""

    def __init__(self, total, critic_steps=1_000_000):
        super().__init__()
        self.total, self.critic_steps = total, critic_steps

    def _on_step(self):
        f = min(1.0, self.num_timesteps / (0.7 * self.total))
        self.training_env.anchor_w = ANCHOR[0] + (ANCHOR[1] - ANCHOR[0]) * f
        learn, p = self.num_timesteps >= self.critic_steps, self.model.policy
        for q in [*p.mlp_extractor.policy_net.parameters(), *p.action_net.parameters(), p.log_std]:
            q.requires_grad_(learn)
        return True


def train(steps, resume=None, pid_copy=None):
    """Fresh: warm start + curriculum. Resume: continue a saved network at full difficulty, smaller steps.
    Either way POLICY ends up as the best network seen by KeepBest, not the last one."""
    from stable_baselines3 import PPO

    OUT.mkdir(exist_ok=True)
    env = PilotEnv(64)
    if resume:
        model = PPO.load(resume, env=env, device="cpu", learning_rate=1e-4, gamma=GAMMA)
        env.difficulty = 1.0  # the curriculum is done; hits come on with it
        kb = KeepBest(EVAL_EVERY, POLICY)
        kb.model, kb.num_timesteps, kb.next = model, 0, 0
        kb._on_step()  # baseline: the resumed network is saved first and must be beaten to be replaced
        callbacks = [kb, DelayRamp(steps)]
    else:
        model = new_model(env)
        env.s.lag_range = HEIGHT_LAG
        env.difficulty = 0.5
        if pid_copy:
            model.policy.load_state_dict(PPO.load(pid_copy, device="cpu").policy.state_dict())
        else:
            warm_start(model, env)
        model.save(OUT / (POLICY.stem + "_pidcopy.zip"))
        env.anchor = mlp_weights(OUT / (POLICY.stem + "_pidcopy.zip"))
        for k in ("randomised drones", "+ hits"):  # the bar to beat
            r = run("pid", lag=HEIGHT_LAG, **SCENARIOS[k])
            print(f"PID, {k}: " + ", ".join(f"{a} {v:.2f}" for a, v in r.items()), flush=True)
        kb = KeepBest(EVAL_EVERY, POLICY)
        kb.model, kb.num_timesteps, kb.next = model, 0, 0
        kb._on_step()
        callbacks = [FromPid(steps), Curriculum(steps), DelayRamp(steps), kb]
    model.learn(int(steps), callback=callbacks)
    print("best saved as", POLICY)


def mlp_weights(path=None):
    from stable_baselines3 import PPO

    p = PPO.load(path or POLICY, device="cpu").policy
    layers = [m for m in p.mlp_extractor.policy_net if hasattr(m, "weight")] + [p.action_net]
    return [(l.weight.detach().numpy(), l.bias.detach().numpy()) for l in layers]


def nn_forward(w, x):
    for k, (W, b) in enumerate(w):
        x = x @ W.T + b
        if k < len(w) - 1:
            x = np.tanh(x)
    return x


SCENARIOS = {
    "nominal drone": dict(randomize=False, d=0.0, hits=False),
    "randomised drones": dict(randomize=True, d=0.0, hits=False),
    "+ weak motor / sag / calibration / air": dict(randomize=True, d=1.0, hits=False),
    "+ hits": dict(randomize=True, d=1.0, hits=True),
}


def run(ctl, n=128, seed=7, randomize=True, d=0.0, hits=False, seconds=None, w=None, delay=(0, 0), e2e=None, lag=(0, 0)):
    e2e = E2E if e2e is None else e2e
    seconds = seconds or (E2E_S if e2e else EPISODE_S)
    s = S.Sim3D(n, seed, randomize=randomize, hits=hits)
    s.delay_range, s.lag_range = delay, lag
    s.reset(np.ones(n, bool))
    m = np.ones(n, bool)
    apply_issues(s, m, d, np.random.default_rng(seed))
    if e2e:
        e2e_start(s, m, np.random.default_rng(seed + 1))
    s.pilot()
    pid = S.FirmwarePID3D(n)
    pid.reset(m, s)
    c = Pilot(n, PERIOD / S.LOOP_HZ)
    c.reset(m, s)
    if ctl == "nn" and w is None:
        w = mlp_weights()
    crashed = np.zeros(n, bool)
    tilt, head, hgt, refs, angs, wob, bob = [], [], [], [], [], [], []
    target = None
    for k in range(int(seconds * S.LOOP_HZ)):
        s.pilot()
        if e2e:
            e2e_sticks(s)  # before anything reads the sticks (the pilot model holds below Z_MIN)
        if ctl == "pid":
            duty = pid(s)
            if k % PERIOD == 0:
                c.obs(s)  # same error bookkeeping for the metrics
        else:
            if k % PERIOD == 0:
                a = np.clip(nn_forward(w, c.obs(s)), -1, 1)
                target = c.to_duty(a, s)
                c.a_prev = a
            duty = c.filt(target, 1 / S.LOOP_HZ)
        if e2e:
            duty = np.where((s.phase == LANDED)[:, None], 0.0, duty)
            if k == 0:
                touch = np.full(n, np.nan)
            arrive = (s.phase == LANDED) & np.isnan(touch) & s.on_ground
            touch[arrive] = s.vz[arrive]
            vz_before = s.vz.copy()
        crashed |= s.step4(duty)
        if e2e:
            hit = (s.phase == LANDED) & np.isnan(touch) & s.on_ground
            touch[hit] = vz_before[hit]
        if k % PERIOD == 0 and k > 0.5 * S.LOOP_HZ:
            rr, pp = c.targets(s)
            tilt.append(np.where(crashed, np.nan, np.degrees(np.hypot(rr - s.roll, pp - s.pitch))))
            refs.append(np.where(np.r_[crashed, crashed], np.nan, np.r_[rr, pp]))
            angs.append(np.where(np.r_[crashed, crashed], np.nan, np.r_[s.roll, s.pitch]))
            head.append(np.where(crashed | (s.stick_r != 0), np.nan, np.degrees(np.abs(c._e[2]))))
            hold = ~crashed & ~c.following
            hgt.append(np.where(hold, 100 * np.abs(c.z_hold - s.z), np.nan))  # real height, not the late reading
            bob.append(np.where(hold, 100 * s.vz, np.nan))
            # wobble: roll/pitch rotation while the sticks are centred (asked-for tilting is not wobble)
            still = (s.stick_x == 0) & (s.stick_y == 0) & (s.stick_r == 0)
            wob.append(np.where(crashed | ~still, np.nan, np.degrees(np.hypot(s.p, s.q))))
    rms = lambda x: np.sqrt(np.nanmean(np.square(np.array(x))))
    rf, an = np.array(refs).ravel(), np.array(angs).ravel()
    ok = np.isfinite(rf) & np.isfinite(an) & (np.abs(rf) > np.radians(2))  # while the stick asks for some tilt
    follow = np.sum(rf[ok] * an[ok]) / np.sum(rf[ok] ** 2)  # how much of the asked tilt it reaches
    wobble = np.nanmedian(np.sqrt(np.nanmean(np.square(np.array(wob)), axis=0)))  # typical drone's roll/pitch rate rms
    out = dict(tilt=rms(tilt), heading=rms(head), height=rms(hgt), follow=follow, wobble=wobble, bob=rms(bob),
               crashes=int(crashed.sum()))
    if e2e:
        ok = (s.phase == LANDED) & ~crashed
        out["landed"] = int(ok.sum())
        out["touch"] = float(np.nanmedian(-touch[ok])) if ok.any() else np.nan  # m/s onto the floor
        out["takeoff_overshoot"] = 0.0
    return out


def compare():
    for delay in ((0, 0), DELAY):
        print(f"\n== extra delay {delay[0] / S.LOOP_HZ * 1000:.0f}-{delay[1] / S.LOOP_HZ * 1000:.0f} ms")
        _compare(delay)


def _compare(delay):
    print(f"{'':42s} {'tilt err':>9s} {'heading':>8s} {'height':>8s} {'follow':>7s} {'wobble':>9s} {'crashes':>8s}   (128 drones x 10 s)")
    for name, kw in SCENARIOS.items():
        for ctl in ("pid", "nn"):
            r = run(ctl, delay=delay, **kw)
            print(f"{name if ctl == 'pid' else '':38s} {ctl:4s} {r['tilt']:7.2f}deg {r['heading']:6.1f}deg "
                  f"{r['height']:6.1f}cm {100 * r['follow']:5.0f}% {r['wobble']:5.0f}deg/s {r['crashes']:8d}")


def export(path):
    """Weights as a C header for src/nn_pilot.cpp, with a test vector it checks itself against on boot."""
    w = mlp_weights(path)
    cf = lambda v: f"{float(v):.8e}f"
    out = pathlib.Path(__file__).resolve().parent.parent / "firmware" / "src" / "nn_pilot_weights.h"
    lines = [f"// Generated by nn/rl_pilot.py export from {pathlib.Path(path).name} -- do not edit.",
             f"// Pilot network: obs[{N_OBS}] -> {w[0][0].shape[0]} -> {w[1][0].shape[0]} -> {N_ACT} (tanh).",
             "#pragma once", f"#define NN_P_IN {N_OBS}", f"#define NN_P_HID {w[0][0].shape[0]}", f"#define NN_P_OUT {N_ACT}",
             f'#define NN_P_NAME "{pathlib.Path(path).stem}"']
    for k, (W, b) in enumerate(w):
        lines.append(f"static const float NN_P_W{k}[{W.size}] = {{{', '.join(map(cf, W.ravel()))}}};")
        lines.append(f"static const float NN_P_B{k}[{b.size}] = {{{', '.join(map(cf, b))}}};")
    x = np.linspace(-1, 1, N_OBS, dtype=np.float32)[None]
    lines.append(f"static const float NN_P_TEST_IN[{N_OBS}] = {{{', '.join(map(cf, x[0]))}}};")
    lines.append(f"static const float NN_P_TEST_OUT[{N_ACT}] = {{{', '.join(map(cf, nn_forward(w, x)[0]))}}};")
    out.write_text("\n".join(lines) + "\n")
    print("wrote", out, f"({sum(W.size + b.size for W, b in w)} parameters)")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["train", "bc", "compare", "export"])
    ap.add_argument("--steps", type=float, default=1.2e7)
    ap.add_argument("--policy", default=None)
    ap.add_argument("--resume", default=None, help="saved network to continue training")
    ap.add_argument("--pid-copy", default=None, help="start from this PID copy instead of making a new one")
    a = ap.parse_args()
    if a.cmd == "train":
        train(a.steps, a.resume, a.pid_copy)
    elif a.cmd == "bc":
        bc()
    elif a.cmd == "export":
        export(a.policy or (POLICY if POLICY.exists() else BC_POLICY))
    else:
        compare()
