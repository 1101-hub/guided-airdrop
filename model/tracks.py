"""
The paper's Figure 2: ground tracks of eight descents, flown twice.

The same eight sets of conditions are flown once with no wind estimate and
once with the onboard EKF, both by the flight controller (sim.py's default),
and drawn on identical axes so the two panels compare directly.

    wind speed  U(1.0, 3.0) m/s, any direction
    release     U(30, 55) m
    compass     bias U(-12, 12) deg, as in montecarlo.py

Run:
    cd model
    python tracks.py
"""

import numpy as np

import sim as S
import ekf as K
from experiments import make_params

TARGET = (20.0, 10.0)
TEAL, INK, INK3, LINE = "#00665E", "#1a1a1a", "#8a8a8a", "#d9d9d9"


def conditions(n=8, seed=4):
    rng = np.random.default_rng(seed)
    out = []
    for i in range(n):
        W = rng.uniform(1.0, 3.0)
        d = rng.uniform(0.0, 2 * np.pi)
        out.append(((W * np.cos(d), W * np.sin(d)), rng.uniform(30.0, 55.0),
                    rng.uniform(-12.0, 12.0), 300 + i))
    return out


def fly_all(p, mode):
    runs = []
    for wind, height, bias, seed in conditions():
        if mode == "none":
            r = S.simulate(TARGET, wind, p, height0=height, dt=0.05,
                           wind_assumed=(0.0, 0.0), heading_bias_deg=bias, seed=seed)
        else:
            r = S.simulate(TARGET, wind, p, height0=height, dt=0.05,
                           wind_estimator=K.WindEKF(va0=p["v_h"]),
                           heading_bias_deg=bias, seed=seed)
        runs.append(r)
    return runs


def panel(runs, lims, path_out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # A fixed size, not a tight crop, so both panels come out identical.
    fig, ax = plt.subplots(figsize=(2.9, 3.0), dpi=300)
    fig.patch.set_facecolor("white")
    for r in runs:
        t = r["track"]
        ax.plot(t[:, 1], t[:, 2], color=TEAL, lw=0.9, alpha=0.6, zorder=2)
    for r in runs:
        ax.plot(*r["landing"], "o", color=TEAL, ms=4.2, mec="white", mew=0.6, zorder=4)
    ax.plot(0, 0, "o", color=INK, ms=4.6, zorder=5)
    ax.plot(*TARGET, "X", color=INK, ms=6.5, mec="white", mew=0.5, zorder=6)
    ax.set_xlim(*lims[0])
    ax.set_ylim(*lims[1])
    ax.set_aspect("equal")
    ax.set_xlabel("East (m)", fontsize=7)
    ax.set_ylabel("North (m)", fontsize=7)
    ax.grid(True, color="#eeeeee", lw=0.5)
    for sp in ax.spines.values():
        sp.set_color(LINE)
    ax.tick_params(colors=INK3, labelsize=6, length=2)
    fig.tight_layout(pad=0.3)
    fig.savefig(path_out, facecolor="white")


def main():
    p = make_params()
    runs = {m: fly_all(p, m) for m in ("none", "ekf")}

    # One frame for both panels: the bounding box of every track, padded.
    pts = np.vstack([r["track"][:, 1:3] for m in runs for r in runs[m]] + [[0.0, 0.0]])
    lo, hi = pts.min(axis=0) - 6.0, pts.max(axis=0) + 6.0
    lims = ((lo[0], hi[0]), (lo[1], hi[1]))

    panel(runs["none"], lims, "../figures/fig1a_no_estimate.png")
    panel(runs["ekf"], lims, "../figures/fig1b_ekf_estimate.png")
    for m in ("none", "ekf"):
        miss = np.array([r["miss"] for r in runs[m]])
        print("  %-4s  median miss %.2f m   (each: %s)"
              % (m, np.median(miss), " ".join("%.1f" % v for v in miss)))
    print("  conditions: wind %s m/s, release %s m"
          % (" ".join("%.1f" % np.hypot(*c[0]) for c in conditions()),
             " ".join("%.0f" % c[1] for c in conditions())))
    print("  wrote ../figures/fig1a_no_estimate.png, ../figures/fig1b_ekf_estimate.png")


if __name__ == "__main__":
    main()
