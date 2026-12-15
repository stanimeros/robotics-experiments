"""Fly the simulator with a real flight's pilot: the logged up/down button, the drone's real tilt and battery.

Plots the real height next to the simulated drone flown by the firmware PID and by the network, so you can see
(1) whether the simulator behaves like the real drone (real vs sim PID) and (2) what the network would do.
The wandering air is random, the same seed for both controllers.

    .venv/bin/python sim_on_log.py v4/flight-0003 v3/flight-0010    # -> out/simlog-*.png
    .venv/bin/python sim_on_log.py --fit     # fit the simulator's wandering air to the real flights
"""
import sys

import numpy as np

import flightlog as fl
import rl_height as R
import sim


def fly(seg, controller, n_drones=1, seed=1, air_sd=None, air_tau=None):
    """Times, heights (n_drones x T) and thrust actions (n_drones x T); every drone gets its own air."""
    t = seg.t.to_numpy() - seg.t.iloc[0]
    n = int(t[-1] / sim.DT)
    N = n_drones
    idx = np.searchsorted(t, np.arange(n) * sim.DT, side="right") - 1
    stick = seg.stick_z.to_numpy()[idx]
    tilt = np.arccos(np.cos(seg.roll_rad) * np.cos(seg.pitch_rad)).to_numpy()[idx]
    vbat = seg.vbat.to_numpy()[idx]

    s = sim.Sim(N, seed=seed, randomize=False)
    if air_sd is not None:
        s.air_sd[:], s.air_tau[:] = air_sd, air_tau
        s.air[:] = s.rng.normal(0, air_sd, N)
    s.z[:] = s.z_est[:] = s.z_ref[:] = seg.alt.iloc[0]
    s.v_oc[:] = vbat[0] + 0.08
    s.stick_left[:] = 1e9  # the log is the pilot

    def pilot(i):
        s.stick[:] = stick[i]
        s.vz_cmd = np.where(np.abs(s.stick) >= 0.2, sim.PILOT_VZ * s.stick, 0.0)
        s.tilt[:] = tilt[i]
        s.v_oc[:] = vbat[i] + 0.08  # logged voltage is under load; v_oc is before the sag

    pilot(0)
    s.vz_cmd = np.zeros(N)
    pid = sim.FirmwarePID(N)
    pid.reset(np.ones(N, bool), s)
    c = R.Controller(N)
    c.reset(np.ones(N, bool), s)
    w = R.mlp_weights() if controller == "nn" else None
    z, act, target = [], [], None
    for i in range(n):
        pilot(i)
        if controller == "pid":
            duty = pid(s)
        else:
            if i % R.SUBSTEPS == 0:
                a = R.nn_forward(w, c.obs(s))
                target = c.duty_target(a, s)
                c.a_prev = a
            duty = c.filt(target)
        s.step(duty)
        s.z = np.maximum(s.z, 0.0)  # sitting on the floor
        s.vz = np.where(s.z <= 0, np.maximum(s.vz, 0), s.vz)
        if i % 16 == 0:
            z.append(s.z.copy())
            act.append((duty / sim.hover_duty(vbat[i]) - 1) / R.ACT_RANGE)
    return np.arange(len(z)) * 16 * sim.DT, np.array(z).T, np.array(act).T


def hold_rms(t, z, t_real, stick_z):
    """Same metric as rl_height.compare: button released > 1.5 s, deviation from the height at 1.5 s (cm)."""
    st = np.interp(t, t_real, np.abs(stick_z))
    idle_t, ref, e = 0.0, z[0], []
    for k in range(len(t)):
        idle_t = idle_t + (t[k] - t[k - 1] if k else 0) if st[k] < 0.2 else 0
        if idle_t < 1.5:
            ref = z[k]
        else:
            e.append(z[k] - ref)
    return 100 * np.sqrt(np.mean(np.square(e))) if e else float("nan")


def climb_rms(t, z):
    """How fast it wanders up and down: rms of the 0.25 s smoothed vertical speed (m/s)."""
    vz = np.gradient(z, t)
    k = max(1, int(0.25 / np.median(np.diff(t))))
    return np.sqrt(np.mean(np.convolve(vz, np.ones(k) / k, "same") ** 2))


FIT_FLIGHTS = ["v3/flight-0010", "v3/flight-0011", "v3/flight-0012", "v3/flight-0013", "v4/flight-0001", "v4/flight-0003"]


def load_seg(name):
    seg = max(fl.segments(fl.load(fl.LOG_DIR / f"{name}.csv")), key=len)
    return seg[seg.t > seg.t.iloc[0] + 3].reset_index(drop=True)  # after the takeoff hop


def fit():
    """Find the air strength / time scale at which the simulated PID wobbles like the real drone."""
    segs = {n: load_seg(n) for n in FIT_FLIGHTS}
    real = {}
    for n, seg in segs.items():
        tr = seg.t.to_numpy() - seg.t.iloc[0]
        real[n] = (hold_rms(tr, seg.alt.to_numpy(), tr, seg.stick_z.to_numpy()), climb_rms(tr, seg.alt.to_numpy()))
    rh, rc = np.mean([v[0] for v in real.values()]), np.mean([v[1] for v in real.values()])
    print(f"real drone, {len(segs)} flights with today's gains: hold {rh:.1f} cm, vertical speed {rc:.3f} m/s")
    best = None
    for tau in (1.0, 2.0, 4.0):
        for sd in (0.1, 0.2, 0.3, 0.45, 0.6):
            hs, cs = [], []
            for n, seg in segs.items():
                tr = seg.t.to_numpy() - seg.t.iloc[0]
                t, z, _ = fly(seg, "pid", n_drones=8, air_sd=sd, air_tau=tau)
                hs += [hold_rms(t, zi, tr, seg.stick_z.to_numpy()) for zi in z]
                cs += [climb_rms(t, zi) for zi in z]
            h, c = np.nanmean(hs), np.mean(cs)
            err = np.log(h / rh) ** 2 + np.log(c / rc) ** 2
            print(f"  air sd {sd:4.2f} m/s2, tau {tau:3.1f} s -> sim PID hold {h:5.1f} cm, vertical speed {c:.3f} m/s"
                  f"{'   <- best so far' if best is None or err < best[0] else ''}")
            if best is None or err < best[0]:
                best = (err, sd, tau)
    print(f"best: AIR_SD, AIR_TAU = {best[1]}, {best[2]}")


def main(names):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    for name in names:
        seg = load_seg(name)
        t_real = seg.t.to_numpy() - seg.t.iloc[0]
        tp, zp, ap = fly(seg, "pid", n_drones=16)
        tn, zn, an = fly(seg, "nn", n_drones=16)

        sz = seg.stick_z.to_numpy()
        hp = np.nanmean([hold_rms(tp, z, t_real, sz) for z in zp])
        hn = np.nanmean([hold_rms(tn, z, t_real, sz) for z in zn])
        summary = (f"hold rms: real {hold_rms(t_real, seg.alt.to_numpy(), t_real, sz):.1f} cm, "
                   f"sim PID {hp:.1f} cm, sim NN {hn:.1f} cm (mean of 16 simulated drones, same air for both)")
        zp, zn, an = zp[0], zn[0], an[0]  # plot one drone
        print(name, "|", summary)

        fig, ax = plt.subplots(3, 1, figsize=(12, 8), sharex=True, gridspec_kw=dict(height_ratios=[3, 1, 1.5]))
        ax[0].plot(t_real, seg.alt, "k", lw=1.6, label="real drone (PID)")
        ax[0].plot(tp, zp, color="tab:blue", lw=1.1, label="simulator, PID")
        ax[0].plot(tn, zn, color="tab:orange", lw=1.1, label="simulator, network")
        ax[0].set_ylabel("height (m)")
        ax[0].set_title(f"{name}: your real flight replayed in the simulator\n{summary}")
        ax[0].legend(loc="upper right", fontsize=8)
        ax[1].plot(t_real, seg.stick_z, color="tab:green", lw=1, label="up/down button")
        ax[1].plot(t_real, np.degrees(np.arccos(np.cos(seg.roll_rad) * np.cos(seg.pitch_rad))) / 15, color="gray",
                   lw=0.8, label="tilt / 15 deg")
        ax[1].set_ylim(-1.1, 1.1)
        ax[1].legend(loc="upper right", fontsize=8)
        real_pid = np.clip((seg.duty / sim.hover_duty(seg.vbat) - 1) / R.ACT_RANGE, -1, 1)
        ax[2].plot(t_real, real_pid, "k", lw=1, label="real PID thrust")
        if "nn_a" in seg and seg.nn_a.notna().any():
            ax[2].plot(t_real, seg.nn_a, color="tab:red", lw=1, alpha=0.8, label="real network, shadow mode")
        ax[2].plot(tn, an, color="tab:orange", lw=1, alpha=0.8, label="simulator, network")
        ax[2].set_ylabel("thrust vs hover\n(-1..1 = -15..+15%)", fontsize=8)
        ax[2].set_ylim(-1.1, 1.1)
        ax[2].set_xlabel("time after takeoff hop (s)")
        ax[2].legend(loc="upper right", fontsize=8)
        fig.tight_layout()
        out = R.OUT / f"simlog-{name.replace('/', '-')}.png"
        fig.savefig(out, dpi=110)
        plt.close(fig)
        print("  ->", out)


if __name__ == "__main__":
    if sys.argv[1:2] == ["--fit"]:
        fit()
    else:
        main(sys.argv[1:] or ["v4/flight-0003"])
