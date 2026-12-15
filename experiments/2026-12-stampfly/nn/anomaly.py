"""Anomaly detector for StampFly flights: "does the drone do what a normal flight would do next?"

A small MLP sees the last H samples (attitude, rates, height, accelerometer, bottom ToF, motor duties,
battery, sticks) and predicts the change to the next sample. Trained on normal flights only. The prediction
error, scaled by how big errors usually are, is the anomaly score, per group, so it also says *what* is weird:
  attitude (roll/pitch/rates), height, accel, tof.

Evaluation is leave-one-flight-out: each flight is scored by a model that never saw it, and the score peaks
are listed next to the drone's own event log (jolts, surface changes, land commands).

    .venv/bin/python anomaly.py            # evaluate on all v3 flights, plots in out/
    .venv/bin/python anomaly.py --export   # train on every flight, save out/anomaly.pt for later use
"""
import argparse
import pathlib

import numpy as np
import torch
import torch.nn as nn

import flightlog as fl

OUT = pathlib.Path(__file__).resolve().parent / "out"
H = 4  # samples of history (~0.19 s)
GROUPS = {
    "attitude": ["roll_rad", "pitch_rad", "p_rad", "q_rad", "r_rad"],
    "height": ["alt"],
    "accel": ["ax", "ay", "az"],
    "tof": ["below_m"],
}
STATE = [c for g in GROUPS.values() for c in g]
CONTROL = ["m_fr_d", "m_fl_d", "m_rr_d", "m_rl_d", "vbat", "stick_x", "stick_y", "stick_z", "stick_r", "alt_ref"]
MODES = ("FLY", "LAND")


def windows(seg):
    """(X, Y, t) for one gap-free segment: X = H samples of state+control, Y = next state minus last."""
    seg = seg.copy()
    seg["below_m"] = seg["below_mm"] / 1000.0
    s = seg[STATE].to_numpy(np.float32)
    c = seg[CONTROL].to_numpy(np.float32)
    sc = np.concatenate([s, c], axis=1)
    n = len(seg) - H
    if n <= 0:
        return None
    X = np.stack([sc[i : i + H].reshape(-1) for i in range(n)])
    Y = s[H:] - s[H - 1 : -1]
    return X, Y, seg["t"].to_numpy()[H:]


def dataset(segs):
    parts = [w for w in map(windows, segs) if w is not None]
    return np.concatenate([p[0] for p in parts]), np.concatenate([p[1] for p in parts])


class Model(nn.Module):
    def __init__(self, nx, ny, x_mu, x_sd, y_sd):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(nx, 64), nn.Tanh(), nn.Linear(64, 64), nn.Tanh(), nn.Linear(64, ny))
        for k, v in dict(x_mu=x_mu, x_sd=x_sd, y_sd=y_sd, err_sd=torch.ones(ny), thr=torch.ones(len(GROUPS))).items():
            self.register_buffer(k, torch.as_tensor(v, dtype=torch.float32))

    def forward(self, x):  # predicted next-state change, in y_sd units
        return self.net((x - self.x_mu) / self.x_sd)

    def group_scores(self, X, Y):
        """Per sample and group: mean squared error in units of the error normally seen on training flights."""
        with torch.no_grad():
            e = (self(torch.as_tensor(X)) - torch.as_tensor(Y) / self.y_sd) / self.err_sd
        cols = []
        for g, names in GROUPS.items():
            idx = [STATE.index(n) for n in names]
            cols.append((e[:, idx] ** 2).mean(1))
        return torch.stack(cols, 1).numpy()


def train(segs, steps=3000, seed=0):
    torch.manual_seed(seed)
    X, Y = dataset(segs)
    x_mu, x_sd = X.mean(0), X.std(0) + 1e-6
    y_sd = Y.std(0) + 1e-6
    m = Model(X.shape[1], Y.shape[1], x_mu, x_sd, y_sd)
    Xt, Yt = torch.as_tensor(X), torch.as_tensor(Y) / m.y_sd
    opt = torch.optim.Adam(m.parameters(), lr=3e-3, weight_decay=1e-4)
    for i in range(steps):
        b = torch.randint(0, len(Xt), (512,))
        loss = ((m(Xt[b]) - Yt[b]) ** 2).mean()
        opt.zero_grad()
        loss.backward()
        opt.step()
    with torch.no_grad():
        m.err_sd.copy_((m(Xt) - Yt).std(0) + 1e-6)
    # Alarm threshold per group: what 99.5% of normal training samples stay under
    m.thr.copy_(torch.as_tensor(np.percentile(m.group_scores(X, Y), 99.5, axis=0)))
    return m


def score_flight(m, segs):
    """t, per-group score / threshold (>1 = anomalous) for the given segments of one flight."""
    ts, ss = [], []
    for seg in segs:
        w = windows(seg)
        if w is None:
            continue
        X, Y, t = w
        ts.append(t)
        ss.append(m.group_scores(X, Y) / m.thr.numpy())
    return np.concatenate(ts), np.concatenate(ss)


def peaks(t, s, min_gap=1.0, top=5):
    """Biggest alarms (score > 1), at least min_gap apart: (t, group, score)."""
    best = s.max(1)
    order = np.argsort(-best)
    out = []
    for i in order:
        if best[i] < 1 or len(out) >= top:
            break
        if all(abs(t[i] - o[0]) >= min_gap for o in out):
            out.append((t[i], list(GROUPS)[int(s[i].argmax())], best[i]))
    return sorted(out)


def plot(name, t, s, evs, path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(11, 3.2))
    for k, g in enumerate(GROUPS):
        ax.plot(t, s[:, k], lw=1, label=g)
    ax.axhline(1, color="k", ls="--", lw=0.8)
    ax.set_yscale("log")
    ax.set_ylim(0.01, max(10, s.max() * 1.5))
    for et, lvl, text in evs:
        if t[0] - 1 <= et <= t[-1] + 1 and lvl in ("W", "E") or "surface" in text:
            ax.axvline(et, color="r" if lvl == "E" else "gray", lw=0.8, alpha=0.7)
            ax.text(et, ax.get_ylim()[1], text[:28], rotation=90, va="top", fontsize=6)
    ax.set_title(f"{name}: anomaly score / alarm threshold (model never saw this flight)")
    ax.set_xlabel("t (s)")
    ax.legend(fontsize=7, loc="upper left")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def evaluate():
    OUT.mkdir(exist_ok=True)
    files = fl.flight_files()
    flights = {f: fl.segments(fl.load(f), MODES) for f in files}
    for f in files:
        name = pathlib.Path(f).stem
        others = [s for g, segs in flights.items() if g != f for s in segs]
        m = train(others)
        t, s = score_flight(m, flights[f])
        evs = fl.events(f)
        plot(name, t, s, evs, OUT / f"anomaly-{name}.png")
        notable = [e for e in evs if t[0] - 1 <= e[0] <= t[-1] + 1 and (e[1] in ("W", "E") or "surface" in e[2])]
        print(f"\n== {name}  ({t[-1] - t[0]:.0f} s airborne, {100 * (s.max(1) > 1).mean():.1f}% of samples over threshold)")
        for pt, g, v in peaks(t, s):
            near = [e for e in notable if abs(e[0] - pt) <= 1.0]
            tag = f"  <- {near[0][2]}" if near else ""
            print(f"  alarm {pt:6.2f} s  {g:8s} x{v:5.1f}{tag}")
        for e in notable:
            if not any(abs(e[0] - p[0]) <= 1.0 for p in peaks(t, s, top=50)):
                print(f"  missed {e[0]:6.2f} s  {e[2]}")


def export():
    OUT.mkdir(exist_ok=True)
    segs = fl.all_segments(modes=MODES)
    m = train(segs)
    torch.save(m.state_dict(), OUT / "anomaly.pt")
    print("saved", OUT / "anomaly.pt", "thresholds", dict(zip(GROUPS, m.thr.numpy().round(2))))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--export", action="store_true")
    a = ap.parse_args()
    export() if a.export else evaluate()
