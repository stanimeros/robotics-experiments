"""Vertical-flight simulator of the StampFly, vectorised over N drones, plus the firmware's height PID.

Physics (400 Hz, like the firmware loop):
    effective motor voltage  u = duty * Vbat, through a first-order motor lag tau
    vertical accel           a = g * ((u / u_hover(V)) ** ex * cos(tilt) - 1) - drag * vz + air
    air: slowly wandering vertical push (random walk pulled back to 0, strength air_sd, time scale air_tau):
    room currents, prop wash off the floor and furniture. Strength fitted so the PID wobbles like the real drone
    on the same logged flights (fit 2026-12-15: real PID hold 7.1 cm, sim 7 cm).
Measured from the black box: the drone hovers at the firmware's hover_duty(V) (duty x V = 2.40 at 3.9 V up to
2.51 at 3.4 V, within 1% on every v3 flight), so u_hover(V) = hover_duty(V) * V, randomised +-6%.
Not identifiable from the logs (closed-loop data): ex, tau, drag -- randomised over plausible ranges.

Pilot model: the up/down button (stick_z in -1..1) for 0.5-3 s at a time, forward flight tilting the drone
0-15 deg (less vertical thrust), the wandering air, and a battery between 3.45 and 4.1 V that sags under load.

The controller sees what the firmware has: estimated height and climb speed (noisy, slightly late), battery
voltage, and the pilot's stick. Its output is a duty in the same +-15% window around hover that the
firmware clamps the PID to.
"""
import numpy as np

G = 9.81
DT = 1 / 400
BATTERY_VOLTAGE = 3.7     # firmware constant
PILOT_VZ = 0.4            # m/s at full button (PILOT_VZ_MPS)
HIT_EVERY = 6.0          # s, mean time between hits (kicks / brief thrust loss), randomised drones only
AIR_SD, AIR_TAU = 0.25, 1.0  # m/s^2, s: wandering vertical air, fitted to the real PID hold (7.1 cm)
Z_MIN, Z_MAX = 0.35, 1.2  # the pilot does not press down below / up above (firmware: ALT_REF_CAP)


def hover_duty(v):  # firmware: get_trim_duty(V) * HOVER_SCALE
    return (-0.2448 * v + 1.5892) * 0.97


class PID:
    """Port of src/pid.cpp, vectorised."""

    def __init__(self, n, kp, ti, td, eta):
        self.kp, self.ti, self.td, self.eta = kp, ti, td, eta
        self.i = np.zeros(n)
        self.d = np.zeros(n)
        self.e = np.zeros(n)

    def reset(self, mask):
        self.i[mask] = self.d[mask] = self.e[mask] = 0

    def update(self, err, h):
        self.i = np.clip(self.i + h * (err + self.e) / 2 / self.ti, -3e4, 3e4)
        k = 2 * self.eta * self.td
        self.d = (k - h) * self.d / (k + h) + 2 * self.td * (err - self.e) / (k + h)
        self.e = err.copy()
        return self.kp * (err + self.i + self.d)


class Sim:
    def __init__(self, n, seed=0, randomize=True, harsh=False, hits=None):
        self.n = n
        self.rng = np.random.default_rng(seed)
        self.randomize = randomize
        self.hits = randomize if hits is None else hits
        self.harsh = harsh  # worst-case sensors: 30 Hz height, 3x noise, slow climb speed estimate
        self.reset(np.ones(n, bool))

    def _u(self, lo, hi, m, nominal):
        return self.rng.uniform(lo, hi, m.sum()) if self.randomize else np.full(m.sum(), nominal)

    def reset(self, m):
        if not hasattr(self, "z"):
            for k in ("z vz ue tilt tilt_tgt air air_sd air_tau z_ref stick stick_left v_oc u_h ex tau drag "
                      "r_bat t z_est vz_est zn noise_k vz_tau tof_per hit_next hit_acc hit_left").split():
                setattr(self, k, np.zeros(self.n))
        k = m.sum()
        self.z[m] = self.rng.uniform(0.4, 1.0, k)
        self.vz[m] = 0
        self.z_ref[m] = self.z[m]
        self.t[m] = 0
        self.u_h[m] = self._u(0.94, 1.06, m, 1)  # scale on hover_duty(V) * V
        self.ex[m] = self._u(1.3, 2.2, m, 1.8)
        self.tau[m] = self._u(0.02, 0.07, m, 0.035)
        self.drag[m] = self._u(0.1, 0.8, m, 0.4)
        self.r_bat[m] = self._u(0.1, 0.35, m, 0.2)  # V of sag per unit duty above hover
        self.v_oc[m] = self.rng.uniform(3.5, 4.15, k)
        self.ue[m] = hover_duty(self.v_oc[m]) * self.v_oc[m] * self.u_h[m]
        self.tilt[m] = self.tilt_tgt[m] = 0
        self.air_sd[m] = self._u(AIR_SD * 0.5, AIR_SD * 1.5, m, AIR_SD)
        self.air_tau[m] = self._u(AIR_TAU * 0.5, AIR_TAU * 2, m, AIR_TAU)
        self.air[m] = self.rng.normal(0, 1, k) * self.air_sd[m]
        self.stick[m] = 0
        self.stick_left[m] = self.rng.uniform(0.5, 2.0, k)
        self.z_est[m] = self.z[m]
        self.vz_est[m] = 0
        self.zn[m] = 0
        self.hit_next[m] = self.rng.exponential(HIT_EVERY, k)
        self.hit_left[m] = 0
        # sensors: randomised in training so the network does not lean on a clean signal
        if self.harsh:
            self.noise_k[m], self.vz_tau[m], self.tof_per[m] = 3, 0.08, 13
        elif self.randomize:
            self.noise_k[m] = self.rng.uniform(1, 3, k)
            self.vz_tau[m] = self.rng.uniform(0.03, 0.1, k)
            self.tof_per[m] = self.rng.choice([1, 13], k)  # 13 steps = ToF at ~30 Hz, held in between
        else:
            self.noise_k[m], self.vz_tau[m], self.tof_per[m] = 1, 0.03, 1

    def vbat(self, duty):
        return self.v_oc - self.r_bat * np.maximum(duty - 0.6, 0) * 4

    def pilot(self):
        """Advance the pilot: new button press / release, forward flight tilt."""
        self.stick_left -= DT
        new = self.stick_left <= 0
        if new.any():
            k = new.sum()
            r = self.rng.random(k)
            # 50% hold still, 50% press up/down (full or partial, like the app's buttons)
            s = np.where(r < 0.5, 0.0, self.rng.choice([-1, 1], k) * self.rng.choice([0.5, 1.0], k))
            self.stick[new] = s
            self.stick_left[new] = np.where(s == 0, self.rng.uniform(1, 3, k), self.rng.uniform(0.3, 1.5, k))
            self.tilt_tgt[new] = np.where(self.rng.random(k) < 0.4, np.radians(self.rng.uniform(0, 15, k)), 0)
        # climbing past the limits stops (firmware: ALT_REF_CAP / CLEARANCE_MIN)
        vz_cmd = PILOT_VZ * self.stick
        vz_cmd = np.where((self.z_est >= Z_MAX) & (vz_cmd > 0), 0, vz_cmd)
        vz_cmd = np.where((self.z_est <= Z_MIN) & (vz_cmd < 0), 0, vz_cmd)
        self.stick = np.where(vz_cmd == 0, 0.0, self.stick)
        self.vz_cmd = vz_cmd
        self.z_ref = np.clip(self.z_ref + vz_cmd * DT, Z_MIN, Z_MAX)
        self.tilt += (self.tilt_tgt - self.tilt) * DT / 0.15

    def step(self, duty):
        """One 400 Hz physics step with the commanded motor duty (0..1, average of the 4 motors)."""
        v = self.vbat(duty)
        self.ue += (duty * v - self.ue) * DT / self.tau
        u_h = hover_duty(v) * v * self.u_h
        a = G * (np.maximum(self.ue / u_h, 0) ** self.ex * np.cos(self.tilt) - 1) - self.drag * self.vz
        self.air += (-self.air * DT + self.air_sd * np.sqrt(2 * self.air_tau * DT) * self.rng.normal(0, 1, self.n)) / self.air_tau
        a += self.air + self.rng.normal(0, 0.5, self.n)  # + fast turbulence
        if self.hits:
            # hits: a kick up or down (bumping something, ~50 ms) or a brief thrust loss (prop clipping, ~150 ms)
            self.hit_next -= DT
            new = self.hit_next <= 0
            if new.any():
                k = new.sum()
                kick = self.rng.random(k) < 0.6
                self.hit_acc[new] = np.where(kick, self.rng.choice([-1, 1], k) * self.rng.uniform(3, 12, k),
                                             -self.rng.uniform(2, 5, k))
                self.hit_left[new] = np.where(kick, 0.05, 0.15)
                self.hit_next[new] = self.rng.exponential(HIT_EVERY, k)
            a += np.where(self.hit_left > 0, self.hit_acc, 0.0)
            self.hit_left -= DT
        self.vz += a * DT
        self.z += self.vz * DT
        self.t += DT
        # estimator: ToF/Kalman height with a little noise, climb speed slightly late and noisy
        k = self.noise_k
        self.zn += (self.rng.normal(0, 0.01, self.n) * k - self.zn) * DT / 0.05
        self.steps = getattr(self, "steps", 0) + 1
        fresh = self.steps % self.tof_per.astype(int) == 0
        self.z_est = np.where(fresh, self.z + self.zn, self.z_est)
        self.vz_est += (self.vz - self.vz_est) * DT / self.vz_tau
        self.vz_est_n = self.vz_est + self.rng.normal(0, 0.03, self.n) * k
        self.v_oc -= 0.0006 * DT  # ~ 0.03 V per minute of flight
        self.vmeas = v + self.rng.normal(0, 0.01, self.n)
        crashed = (self.z < 0.03) | (self.z > 2.5)
        return crashed


class FirmwarePID:
    """The firmware's height control (flight_control.cpp, FLIGHT_MODE), vectorised over the sim's drones."""

    def __init__(self, n):
        self.n = n
        # the maker's gains, as the firmware since 0.9.2 (0.4-0.9.1 flew alt_kp 0.8, z_dot_ti 3.0)
        self.alt = PID(n, 0.38, 10.0, 0.5, 0.125)
        self.zdot = PID(n, 0.08, 0.95, 0.08, 0.125)
        self.thrust_f = np.zeros(n)
        self.duty_f = np.zeros(n)
        self.state = np.zeros(n, int)  # 0 hold, 1 pilot, 2 braking
        self.brake = np.zeros(n)
        self.alt_ref = np.zeros(n)
        self.vk = np.ones(n)
        self.first = np.ones(n, bool)

    def reset(self, m, sim):
        self.alt.reset(m)
        self.zdot.reset(m)
        self.state[m] = 0
        self.alt_ref[m] = sim.z_est[m]
        self.first[m] = True

    def __call__(self, sim):
        v = sim.vmeas if hasattr(sim, "vmeas") else sim.v_oc
        self.vk = np.where(self.first, v, self.vk + (v - self.vk) * 0.01)
        vk = np.clip(BATTERY_VOLTAGE / self.vk, 0.85, 1.2)
        t0 = hover_duty(v)
        z, vz = sim.z_est, getattr(sim, "vz_est_n", sim.vz_est)
        zref = self.alt.update(self.alt_ref - z, DT)
        s = sim.stick
        press = np.abs(s) >= 0.2
        self.state = np.where(press, 1, np.where(self.state == 1, 2, self.state))
        self.brake = np.where(self.state == 2, np.where(press, 0, self.brake + 1), 0)
        zref = np.where(self.state == 1, sim.vz_cmd, np.where(self.state == 2, 0.0, zref))
        done_brake = (self.state == 2) & ((np.abs(vz) < 0.05) | (self.brake > 400))
        self.state = np.where(done_brake, 0, self.state)
        moving = self.state != 0
        # Limits (flight_control.cpp): closer than CLEARANCE_MIN_M to the floor and not held down -> climb back
        low = (z < 0.2) & (s > -0.2)
        zref = np.where(low, np.maximum(zref, 0.15), zref)
        self.alt_ref = np.where(low, np.maximum(self.alt_ref, z), self.alt_ref)
        self.alt_ref = np.where(moving, z, self.alt_ref)
        self.alt.reset(moving)
        cmd = (t0 + vk * self.zdot.update(zref - vz, DT)) * BATTERY_VOLTAGE
        if self.first.any():
            self.thrust_f[self.first] = t0[self.first] * BATTERY_VOLTAGE
            self.duty_f[self.first] = t0[self.first]
            self.first[:] = False
        self.thrust_f = self.thrust_f * 0.01 / (0.01 + DT) + cmd * DT / (0.01 + DT)
        th = np.clip(self.thrust_f / BATTERY_VOLTAGE, t0 * 0.85, t0 * 1.15)
        self.duty_f = self.duty_f * 0.003 / (0.003 + DT) + th * DT / (0.003 + DT)
        return self.duty_f
