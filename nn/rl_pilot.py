"""PPO training of the full StampFly pilot network: sticks + sensors -> thrust and roll/pitch/yaw push -> mixer -> motors.

It replaces the whole PID chain (tilt, rotation speed, heading hold, height). Only the firmware's mixer (fixed
geometry) and the motor duty filter stay. Outputs are limited: thrust within +-15% of hover, each push within the
LIM_* duty differences below, every motor within 0..0.95.

Goals (what `accept` measures against the PID): soft take-off and landing, stopping soon after the up/down button is
released, tilt that follows the stick, no wobble, calm motors, less power.

Training, in sim3d.py (calibrated on the black box), whole flights from the floor and back:
  1. warm start: the network copies the simulated firmware PID (behaviour cloning)
  2. the critic alone learns to judge that copy (it sees the simulator's truth; the pilot only its sensors)
  3. PPO in small steps, with a curriculum that ramps in the problems seen in the logs: weak motor, battery sag,
     level calibration error, stronger air, hits

    PILOT_POLICY=pilot_policy_p4.zip .venv/bin/python rl_pilot.py train [--steps 1.2e7]
    .venv/bin/python rl_pilot.py accept --policy FILE     # pass / fail against the PID on flights it never saw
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
from stable_baselines3.common.policies import ActorCriticPolicy
from stable_baselines3.common.torch_layers import MlpExtractor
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
HIST = int(__import__("os").environ.get("PILOT_HIST", 4))  # how many of its own past outputs the network sees
THRUST_BINS, BIN_S = 4, 0.1  # its thrust over the last 0.4 s, in 0.1 s averages: the part a late height does not show yet
Z_AGO = (0.1, 0.3)     # s: how much the height reading changed since then (a jump with no push felt = a step below, not a climb)
N_OBS, N_ACT = 22 + THRUST_BINS + 4 * HIST + len(Z_AGO), 4
# Error memory as the PID's: plain integrals of the speed errors (they hold a steady correction), clipped here
I_RP_MAX, I_YAW_MAX, I_VZ_MAX = 3.0, 1.0, 1.0
ANGLE_KP, ALT_KP = 5.0, 0.38   # tilt error -> wanted rotation, height error -> wanted climb speed (flight_control.cpp)
# Extra command-to-motor delay drawn per drone, in loops (sim3d.MAX_DELAY_LOOPS): 1 = the firmware applies the
# network's output one loop late. Real wobble under h4 (flights 8-9: 153-188 deg/s) matches this sim at 9-12 ms;
# the real PID (14 deg/s) matches it at 0. With the loop's pauses in the sim (sim3d.PAUSE_LOOPS) 1-2 loops explain h4;
# the 1-5 used until p5 made a drone worse than the real one, on which the PID itself falls.
DELAY = (1, 2)
HEIGHT_LAG = (0.08, 0.25)  # s, late height reading per drone (sim3d.MAX_LAG_S). Firmware 0.9.4, hand test without props:
                            # 0.16 (0.10-0.22). Before it the sensor driver averaged old readings: 0.38
JERK_W = 2.0              # cost of thrust away from its own last 0.1 s: no sudden thrust. (p2 charged all thrust away from
                          # hover instead, so correcting the height cost more than leaving it: 15-25 cm vs the PID's 10)
EVAL_EVERY = int(float(__import__("os").environ.get("PILOT_EVAL", 2e6)))
CRASH = 200.0             # more than any flight can lose by staying up
ANCHOR = tuple(map(float, __import__("os").environ.get("PILOT_ANCHOR", "1.0,0.1").split(",")))       # cost of moving away from the PID copy it started from, start -> end of training
GAMMA = 0.997             # ~2 s of look-ahead at 165 Hz
GAE = 0.99                # credit reaches ~0.5 s back; at 0.95 (0.1 s) a thrust change was judged before the height moved
REW_SCALE = 1 - GAMMA     # rewards reach PPO so that a whole future is worth ~1. Unscaled (~300) the critic explained 10% of
                          # the returns after 4M steps while already steering the pilot (p2a, p2b, p3: all got worse)
CRITIC_STEPS = 1_000_000  # critic alone, pilot frozen
TARGET_KL = 0.01          # an update stops once the pilot has changed this much: small steps
# Exploration: size of the random change tried on each output (thrust, roll, pitch, yaw), fresh at every step. Held for
# 0.2 s instead (p4), tilt never learned to damp its wobble: 135 -> 116 deg/s, against 91 -> 25 with fresh noise (p2a).
EXPLORE = tuple(map(float, __import__("os").environ.get("PILOT_EXPLORE", "0.2,0.08,0.08,0.08").split(",")))
TOUCH_W = 100.0           # cost per m/s of touching down (0.5 m/s = 0.3 s of perfect flight)
WASTE_W = 2.0             # power lost to motors working against each other

# End to end (PILOT_E2E=0 turns it off): every episode starts on the floor. Take-off and landing are inputs the network
# already knows, the wanted climb speed, eased near the ends: up at 0.4 m/s slowing towards a random height, down at
# 0.3 m/s slowing towards the floor. Below CUT_M the motors are cut, and the drone resting there scores 1 per step.
# The firmware must ask for the same speeds and cut at the same height (it cuts at 0.10 today: a drop).
E2E = __import__("os").environ.get("PILOT_E2E", "1") == "1"
E2E_S = 16.0
TAKE_ALT = (0.5, 0.8)
LAND_AT = (5.0, 8.0)
LAND_STICK = -0.75    # only says "down is held"; the speed is LAND_V
CUT_M = 0.05
TAKE_V, LAND_V = (0.10, 0.4), (0.12, 0.3)  # m/s: slowest (at the end), fastest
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
    ph[(ph == TAKEOFF) & (s.z_est >= s.take_alt - 0.03)] = FLYING
    ph[(ph == FLYING) & (s.t >= s.land_at)] = LANDING
    ph[(ph == LANDING) & (s.z_est < CUT_M)] = LANDED
    take, down = ph == TAKEOFF, (ph == LANDING) | (ph == LANDED)
    s.stick = np.where(take, 1.0, np.where(down, LAND_STICK, s.stick))
    for a in (s.stick_x, s.stick_y):
        a[take | (ph == LANDED)] = 0
    s.stick_r[take | down] = 0
    s.vz_cmd = np.where(take, np.clip(1.5 * (s.take_alt - s.z_est), *TAKE_V), s.vz_cmd)
    s.vz_cmd = np.where(down, -np.clip(0.8 * s.z_est, *LAND_V), s.vz_cmd)


N_PRIV = 31


def truth(s, c):
    """What only the critic sees: the real state and this drone's quirks. Not available on the drone, not exported."""
    ph = getattr(s, "phase", np.full(s.n, FLYING))
    return np.clip(np.concatenate([np.stack([
        s.z, s.vz / 0.5, (c.z_hold - s.z) / 0.3, s.roll / 0.2, s.pitch / 0.2, s.p / 3, s.q / 3, s.r / 3, s.u, s.v,
        s.air, (s.u_h - 1) * 10, s.ex - 1.8, s.lag / 50, s.lag_v / 50, s.delay / 5, s.bias_p / 3, s.bias_q / 3,
        s.rot_tau * 20, s.t / (E2E_S if E2E else EPISODE_S), (s.hit_left > 0) * 1.0, s.on_ground * 1.0,
        s.surf_err / 0.3], 1),
        (s.k_mot - 1) * 5, np.eye(4)[ph]], 1), -5, 5).astype(np.float32)


WOBBLE_W = float(__import__("os").environ.get("PILOT_WOBBLE_W", 1.0))  # wobble cost weight (h4 at 1: 27 deg/s vs PID 18)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def mixer(T, R, P, Y):
    """Duty of FR, FL, RR, RL from thrust duty and pushes, with the firmware mixer's signs."""
    return np.stack([T - R + P + Y, T + R + P - Y, T - R - P - Y, T + R - P + Y], 1)


def motor_waste(duty, s):
    """Power (~ duty cubed, 1 = hover) spent on motors pulling unevenly: what calmer pushes save."""
    d = duty / sim.hover_duty(s.vmeas)[:, None]
    return (d ** 3).mean(1) - d.mean(1) ** 3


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
        self.z_past = np.zeros((n, round(max(Z_AGO) / dt) + 1))  # height readings, newest first

    def reset(self, m, s):
        self.rate_prev[m] = self.rate_d[m] = 0
        self.t_hist[:, m] = 0
        self.z_hold[m] = s.z_est[m]
        self.z_past[m] = s.z_est[m][:, None]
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
        self.z_past = np.concatenate([s.z_est[:, None], self.z_past[:, :-1]], 1)
        dz = np.stack([s.z_est - self.z_past[:, round(t / dt)] for t in Z_AGO], 1)
        self._e = (er, ep, eh, e, vz_cmd)
        return np.concatenate([np.stack([
            roll_ref / 0.2, pitch_ref / 0.2, np.clip(er / 0.2, -3, 3), np.clip(ep / 0.2, -3, 3),
            np.clip(s.p_m / 3, -3, 3), np.clip(s.q_m / 3, -3, 3), np.clip(s.r_m / 3, -3, 3),
            s.stick_r, np.clip(eh / 0.5, -3, 3),
            np.clip(e / 0.3, -3, 3), np.clip(s.vz_est_n / 0.5, -3, 3), vz_cmd / sim.PILOT_VZ,
            following.astype(float), self.integ / 0.3, (s.vmeas - 3.8) / 0.3,
            self.ir, self.ip, self.iy / 0.3, np.clip((s.acc_m - 1) / 0.2, -3, 3)], 1),
            np.clip(self.rate_d / 50, -3, 3), bins, self.a_hist.reshape(self.n, -1),
            np.clip(dz / 0.2, -3, 3)], 1).astype(np.float32)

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
        self.s.surfaces = True
        self.c = Pilot(n, PERIOD / S.LOOP_HZ)
        self.rng = np.random.default_rng(seed + 1)
        self.difficulty = 0.0
        self.anchor_w, self.anchor = 0.0, None  # frozen weights of the PID copy (train())
        super().__init__(n, spaces.Box(-5, 5, (N_OBS + N_PRIV,), np.float32), spaces.Box(-1, 1, (N_ACT,), np.float32))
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
        return np.concatenate([self._obs, truth(self.s, self.c)], 1)

    def step_async(self, actions):
        self._a = actions

    def step_wait(self):
        s, c = self.s, self.c
        a = np.clip(self._a, -1, 1)
        target = c.to_duty(a, s)
        crashed = np.zeros(self.num_envs, bool)
        touch, waste = np.zeros(self.num_envs), 0.0
        for _ in range(PERIOD):
            s.pilot()
            duty = c.filt(target, 1 / S.LOOP_HZ)
            if E2E:
                e2e_sticks(s)
                duty = np.where((s.phase == LANDED)[:, None], 0.0, duty)  # the firmware cut the motors
            was_up, vz = ~s.on_ground, s.vz.copy()
            crashed |= s.step4(duty)
            touch = np.where(was_up & s.on_ground & (s.t > 1), np.maximum(-vz, 0), touch)
            waste = waste + motor_waste(duty, s) / PERIOD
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
                + JERK_W * (a[:, 0] - recent) ** 2
                + WASTE_W * waste)
        if self.anchor is not None:
            cost = cost + self.anchor_w * ((a - np.clip(nn_forward(self.anchor, self._obs), -1, 1)) ** 2).sum(1)
        # Height apart and in a straight line, so being further off always costs more: 1 = on target, -1 = 30 cm off or
        # clearly the wrong speed, and on down from there. Real height, not the late reading; back to the target at up to 0.4 m/s, no rush.
        dz = np.where(c.following, 0.0, c.z_hold - s.z)
        v_want = np.where(c.following, vz_cmd, np.clip(dz, -0.4, 0.4))
        # After the button is released (braking) speed counts double: its sum is the distance the drone carries on.
        height = 1 - np.abs(dz) / 0.15 - np.where(c.braking, 1.0, 0.5) * np.abs(s.vz - v_want) / 0.3
        # Below -1 it grows slower but never stops: cut off at -1, 2 m off cost no more than 30 cm, and p5b sometimes
        # kept climbing to the ceiling with the target at 0.3 m.
        height = np.maximum(np.where(height < -1, -1 + 0.3 * (height + 1), height), -5)
        rew = 0.5 * np.exp(-0.5 * cost) + 0.5 * height - CRASH * crashed
        if E2E:
            rew = np.where(s.phase == LANDED, 1.0, rew) - CRASH * crashed * (s.phase == LANDED) - TOUCH_W * touch
        self.ep_ret += rew
        self.ep_len += 1
        done = crashed | (s.t >= (E2E_S if E2E else EPISODE_S))
        infos = [{} for _ in range(self.num_envs)]
        full = np.concatenate([obs, truth(s, c)], 1)
        if done.any():
            for i in np.flatnonzero(done):
                infos[i] = {"terminal_observation": full[i].copy(), "TimeLimit.truncated": not crashed[i],
                            "episode": {"r": self.ep_ret[i], "l": self.ep_len[i]}}
            self.ep_ret[done] = 0
            self.ep_len[done] = 0
            s.t[done] = 0
            self._reset(done)
            # obs() also advances the error memory: undo that for the drones still flying
            keep = {k: v.copy() for k, v in vars(c).items() if isinstance(v, np.ndarray) and v.shape[0] == self.num_envs}
            obs[done] = c.obs(s)[done]
            for k, v in keep.items():
                getattr(c, k)[~done] = v[~done]
            full[done] = np.concatenate([obs, truth(s, c)], 1)[done]
        self._obs = obs
        return full, (rew * REW_SCALE).astype(np.float32), done, infos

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
        if not hasattr(self, "pid"):
            self.pid = [run("pid", lag=HEIGHT_LAG, **SCENARIOS[k]) for k in ("+ weak motor / sag / calibration / air", "+ hits")]
        # each goal relative to the PID on the same flights (1 = as good); a crash or a missed landing costs more than any gain
        rel = [x[k] / max(y[k], 1e-3) for x, y in zip(r, self.pid) for k, _, _ in GOALS if k in x]
        score = crashes + 0.5 * missed + 10 * float(np.mean(np.minimum(np.nan_to_num(rel, nan=3.0), 3.0)))  # lower is better
        best = self.best is None or score < self.best
        print(f"eval {self.num_timesteps / 1e6:.1f}M: crashes {crashes}/256, tilt {r[0]['tilt']:.2f}/{r[1]['tilt']:.2f} deg, "
              f"height {r[0]['height']:.1f}/{r[1]['height']:.1f} cm, bob {r[0]['bob']:.0f}/{r[1]['bob']:.0f} cm/s, wobble {r[0]['wobble']:.0f}/{r[1]['wobble']:.0f} deg/s, "
              f"follow {100 * r[1]['follow']:.0f}%" + (f", landed {sum(x['landed'] for x in r)}/256 at {r[0]['touch']:.2f} m/s, carries on {r[0]['coast']:.1f} cm"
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
        mean = p.action_net(p.mlp_extractor.policy_net(X[b]))
        loss = ((mean - Y[b]) ** 2).mean()
        opt.zero_grad()
        loss.backward()
        opt.step()
    print(f"warm start: copied the simulated PID on {len(X)} samples, error {loss.item():.4f}")


class TwoViews(MlpExtractor):
    """The pilot sees only its sensors (first N_OBS numbers), the critic also the truth."""

    def __init__(self, dim, net_arch, activation_fn, device):
        super().__init__(dim, net_arch, activation_fn, device)
        pilot = MlpExtractor(N_OBS, net_arch, activation_fn, device)
        self.policy_net = pilot.policy_net

    def forward_actor(self, x):
        return self.policy_net(x[:, :N_OBS])


class PilotPolicy(ActorCriticPolicy):
    def _build_mlp_extractor(self):
        self.mlp_extractor = TwoViews(self.features_dim, self.net_arch, self.activation_fn, self.device)


def new_model(env, hidden=64):
    from stable_baselines3 import PPO

    return PPO(PilotPolicy, env, n_steps=512, batch_size=8192, n_epochs=5, learning_rate=2e-4, gamma=GAMMA,
               gae_lambda=GAE, clip_range=0.2, target_kl=TARGET_KL, verbose=1,
               policy_kwargs=dict(net_arch=dict(pi=[hidden, hidden], vf=[256, 256])))


def set_exploration(model):
    with torch.no_grad():
        model.policy.log_std[:] = torch.log(torch.tensor(EXPLORE))


def bc():
    OUT.mkdir(exist_ok=True)
    env = PilotEnv(64)
    model = new_model(env)
    warm_start(model, env)
    model.save(BC_POLICY)
    print("saved", BC_POLICY)


class FromPid(BaseCallback):
    """The PID copy stays as it is while the critic learns to judge it (CRITIC_STEPS: an untrained critic would push
    it in random directions); then it improves, held near the PID copy by a cost that fades out (ANCHOR)."""

    def __init__(self, total, critic_steps=CRITIC_STEPS):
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
            load_pilot(model, pid_copy)
        else:
            warm_start(model, env)
        model.save(OUT / (POLICY.stem + "_pidcopy.zip"))
        env.anchor = mlp_weights(OUT / (POLICY.stem + "_pidcopy.zip"))
        set_exploration(model)
        env.s.lag_range = HEIGHT_LAG
        for k in ("randomised drones", "+ hits"):  # the bar to beat
            r = run("pid", lag=HEIGHT_LAG, **SCENARIOS[k])
            print(f"PID, {k}: " + ", ".join(f"{a} {v:.2f}" for a, v in r.items()), flush=True)
        kb = KeepBest(EVAL_EVERY, POLICY)
        kb.model, kb.num_timesteps, kb.next = model, 0, 0
        kb._on_step()
        callbacks = [FromPid(steps), Curriculum(steps), DelayRamp(steps), kb]
    model.learn(int(steps), callback=callbacks)
    print("best saved as", POLICY)


def load_pilot(model, path):
    """Only the pilot of a saved network (its critic may have another shape)."""
    from stable_baselines3 import PPO

    old, new = PPO.load(path, device="cpu").policy, model.policy
    new.mlp_extractor.policy_net.load_state_dict(old.mlp_extractor.policy_net.state_dict())
    new.action_net.load_state_dict(old.action_net.state_dict())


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


def run(ctl, n=128, seed=7, randomize=True, d=0.0, hits=False, seconds=None, w=None, delay=(0, 0), e2e=None, lag=(0, 0), land_at=None):
    e2e = E2E if e2e is None else e2e
    seconds = seconds or (E2E_S if e2e else EPISODE_S)
    s = S.Sim3D(n, seed, randomize=randomize, hits=hits)
    s.delay_range, s.lag_range = delay, lag
    s.surfaces = e2e
    s.reset(np.ones(n, bool))
    m = np.ones(n, bool)
    apply_issues(s, m, d, np.random.default_rng(seed))
    if e2e:
        e2e_start(s, m, np.random.default_rng(seed + 1))
        if land_at:
            s.land_at[:] = land_at
    s.pilot()
    pid = S.FirmwarePID3D(n)
    pid.reset(m, s)
    c = Pilot(n, PERIOD / S.LOOP_HZ)
    c.reset(m, s)
    if ctl == "nn" and w is None:
        w = mlp_weights()
    crashed = np.zeros(n, bool)
    tilt, head, hgt, refs, angs, wob, bob = [], [], [], [], [], [], []
    calm, power = [], []
    prev_duty, prev_brake = None, np.zeros(n, bool)
    rel_z, rel_dir, coast = np.zeros(n), np.zeros(n), []
    step_z, step_left, step_max, steps = np.zeros(n), np.zeros(n), np.zeros(n), []
    take_t, peak, dip = np.full(n, np.nan), np.zeros(n), np.zeros(n)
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
        up = ~crashed & (s.phase != LANDED if e2e else True) & ~s.on_ground
        if prev_duty is not None:
            calm.append(np.where(up, ((duty - prev_duty) ** 2).mean(1), np.nan))
        prev_duty = duty.copy()
        power.append(np.where(up, ((duty / sim.hover_duty(s.vmeas)[:, None]) ** 3).mean(1), np.nan))
        if k % PERIOD == 0:
            # carrying on after the up/down button: from where it was let go to the farthest point while braking
            let_go, stopped = c.braking & ~prev_brake, prev_brake & ~c.braking & ~c.was_press
            rel_z, rel_dir = np.where(let_go, s.z, rel_z), np.where(let_go, np.sign(s.vz), rel_dir)
            coast.append(np.where(stopped & up, 100 * np.maximum(rel_dir * (s.z - rel_z), 0), np.nan))
            prev_brake = c.braking.copy()
        # crossing a step while holding height: how far the drone really moves in the next 1.5 s
        step_max = np.where(step_left > 0, np.maximum(step_max, np.abs(s.z - step_z)), step_max)
        ended = (step_left > 0) & (step_left <= 1 / S.LOOP_HZ)
        spoiled = crashed | (s.stick != 0)
        step_left = np.where(spoiled, 0.0, step_left - 1 / S.LOOP_HZ)
        steps.append(np.where(ended & ~spoiled, 100 * step_max, np.nan))
        new = s.surf_edge & ~c.following & ~spoiled
        step_z, step_left, step_max = np.where(new, s.z, step_z), np.where(new, 1.5, step_left), np.where(new, 0.0, step_max)
        if e2e:
            early = s.t < 4.0  # take-off: time to 90% of its height, and how far it sinks back on the way
            take_t = np.where(np.isnan(take_t) & (s.z >= 0.9 * s.take_alt), s.t, take_t)
            rising = early & (s.phase == TAKEOFF)
            peak = np.where(rising, np.maximum(peak, s.z), peak)
            dip = np.where(rising, np.maximum(dip, peak - s.z), dip)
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
               crashes=int(crashed.sum()), coast=float(np.nanmean(np.array(coast))), calm=1000 * np.sqrt(np.nanmean(np.array(calm))),
               power=100 * float(np.nanmean(np.array(power))))
    if e2e:
        ok = (s.phase == LANDED) & ~crashed
        out["landed"] = int(ok.sum())
        out["touch"] = float(np.nanmedian(-touch[ok])) if ok.any() else np.nan  # m/s onto the floor
        out["step"] = float(np.nanmean(np.array(steps)))
        out["take_s"] = float(np.nanmean(np.where(crashed, np.nan, take_t)))
        out["dip"] = 100 * float(np.mean(dip[~crashed])) if (~crashed).any() else np.nan
    return out


# What the user asked for, lower is better: metric, label, unit
GOALS = (("take_s", "take-off, time to height", "s"), ("dip", "take-off, sinking back", "cm"), ("touch", "touchdown speed", "m/s"),
         ("coast", "carries on after up/down", "cm"), ("step", "moves up/down over a step", "cm"),
         ("tilt", "tilt away from the stick", "deg"), ("height", "height error", "cm"),
         ("wobble", "wobble", "deg/s"), ("calm", "motor changes per loop", "/1000"), ("power", "power, 100 = hover", "%"))


def accept(path, seeds=(101, 102, 103), n=128):
    """Pass only if, on flights never used in training or for picking the best: no more crashes and missed landings than the
    PID, nothing clearly worse (over 5% and over a margin too small to notice), and at least three goals 10% better
    (calmer motors do not count: the simulated PID passes on more sensor noise than the real one may)."""
    small = dict(step=1, take_s=0.2, dip=1, touch=0.05, coast=1, tilt=0.2, height=0.5, wobble=2, calm=0.5, power=0.5)
    w, res = mlp_weights(path), {}
    for ctl in ("pid", "nn"):
        kw = dict(w=w, delay=DELAY) if ctl == "nn" else {}
        rs = [run(ctl, n=n, seed=sd, lag=HEIGHT_LAG, **SCENARIOS[k], **kw) for sd in seeds for k in ("randomised drones", "+ hits")]
        res[ctl] = {k: float(np.nanmean([r[k] for r in rs])) for k, _, _ in GOALS if k in rs[0]}
        res[ctl]["crashes"] = sum(r["crashes"] for r in rs)
        res[ctl]["down"] = sum(r.get("landed", n - r["crashes"]) for r in rs)
        total = n * len(rs)
    p, q = res["pid"], res["nn"]
    print(f"{pathlib.Path(path).name}: {total} unseen flights each\n{'':30s}{'PID':>8s}{'network':>9s}")
    print(f"{'crashes':30s}{p['crashes']:8d}{q['crashes']:9d}\n{'landed':30s}{p['down']:8d}{q['down']:9d}")
    worse, better = [], []
    for k, label, unit in GOALS:
        if k not in p:
            continue
        mark = ""
        if not q[k] <= max(1.05 * p[k], p[k] + small[k]):
            worse.append(label)
            mark = "worse"
        elif k != "calm" and q[k] <= 0.9 * p[k] and p[k] - q[k] > small[k]:
            better.append(label)
            mark = "better"
        print(f"{label + ', ' + unit:30s}{p[k]:8.2f}{q[k]:9.2f}  {mark}")
    # it trains on 16 s flights: 2 minutes must not bring out anything new (E2E only)
    far = run("nn", n=64, seed=201, w=w, delay=DELAY, lag=HEIGHT_LAG, seconds=130, land_at=120, **SCENARIOS["randomised drones"]) if E2E else None
    if far:
        print(f"{'2-minute flights, of 64':30s}{'':8s}{far['landed']:9d}  landed, {far['crashes']} crashed, height error {far['height']:.1f} cm")
    ok = (not far or far["landed"] == 64) and q["crashes"] <= p["crashes"] and q["down"] >= p["down"] and not worse and len(better) >= 3
    print("PASS" if ok else "FAIL: do not put it on the drone")
    return ok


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
    ap.add_argument("cmd", choices=["train", "bc", "compare", "accept", "export"])
    ap.add_argument("--steps", type=float, default=1.2e7)
    ap.add_argument("--policy", default=None)
    ap.add_argument("--resume", default=None, help="saved network to continue training")
    ap.add_argument("--pid-copy", default=None, help="start from this PID copy instead of making a new one")
    a = ap.parse_args()
    if a.cmd == "train":
        train(a.steps, a.resume, a.pid_copy)
    elif a.cmd == "bc":
        bc()
    elif a.cmd == "accept":
        raise SystemExit(0 if accept(a.policy or POLICY) else 1)
    elif a.cmd == "export":
        export(a.policy or (POLICY if POLICY.exists() else BC_POLICY))
    else:
        compare()
