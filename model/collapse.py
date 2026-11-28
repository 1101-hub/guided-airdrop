"""
The scaling law, measured: does miss distance really go as the turn radius?

What design.py argues
---------------------
    turn radius       R  ~  loading                       (exact, from physics)
    loading needed to beat wind W  ~  W^2                 (exact, from physics)
    miss distance     ~  R                                (ASSERTED)
    therefore miss    ~  W^2

The two outer steps are algebra. The middle one -- "you cannot correct an error
smaller than your own turning circle" -- is an argument, and the whole W^2 law
hangs on it. Nothing in the project tests it. This module does.

The test: change the units
--------------------------
Stop measuring in metres and metres per second. Measure instead in the
parafoil's own units:

    every length   in turn radii       miss / R
    every speed    in airspeeds        wind / V

If the turn radius really is the thing that sets accuracy, then designs that
are far apart in metres -- a light canopy missing by 1 m and a heavy one by
8 m -- should give the SAME number in turn radii. Plot miss/R against wind/V
for many wing loadings and the curves should fall on top of one another. That
is called a collapse, and it is how a scaling law is shown rather than argued.

Why it could fail
-----------------
The collapse is not built in. Every design here is dropped from the same 30 m
at the same target 22 m away, with the same GPS noise in m/s. In turn radii
those are all DIFFERENT for each design: 30 m is sixteen turn radii for the
lightest and under three for the heaviest. If release height, target distance
or sensor noise mattered more than R, the curves would stay apart. So this is
a test that can fail.

What it buys
------------
If the curves collapse, each guidance law is summed up by one curve k(W/V):

    miss  =  k * R

and the W^2 law stops being a proportionality and becomes a prediction in
metres. Design for wind W with a margin m (airspeed V = m*W):

    R     =  V^2 / (g tan(bank))  =  m^2 W^2 / (g tan(bank))
    miss  =  k * m^2 * W^2 / (g tan(bank))

with k read off the collapsed curve. A better controller is then simply a
smaller k -- and comparing k for the weave and for MPC says how much accuracy
is guidance and how much is the airframe.

Run:
    cd model
    python collapse.py            # 30 drops per point, all cores
    python collapse.py 12 4       # 12 drops per point, 4 worker processes
"""

import os
import sys
import time
import numpy as np

import parafoil as PF
import guidance as G
import sim as S
import ekf as K
import optctrl as OC

CL, CD, BANK = 0.80, 0.27, 20.0
TARGET = (20.0, 10.0)
HEIGHT = 30.0

LOADINGS = (0.4, 0.8, 1.2, 1.6, 2.0, 2.4)          # kg/m^2
RATIOS = (0.0, 0.15, 0.30, 0.45, 0.60, 0.75, 0.90)  # wind speed / airspeed
CTRLS = ("weave", "outback", "mpc")


def design_point(loading):
    """Steady-state numbers for one wing loading."""
    E, vh, vz = PF.glide_state(loading, 1.0, CL, CD)
    return dict(v_h=vh, v_z=vz, R=PF.turn_radius(vh, bank_deg=BANK))


def draw_conditions(n, seed=11):
    """One fixed batch of (wind direction, compass bias, noise seed).

    Every loading and every wind ratio is flown on this SAME batch -- common
    random numbers, as in codesign.py -- so a difference between two points on
    the chart is the design, not the luck of the draw."""
    rng = np.random.default_rng(seed)
    return [(rng.uniform(0, 2 * np.pi), rng.uniform(-12, 12), 5000 + i)
            for i in range(n)]


def _cell(args):
    """All drops for one (loading, wind ratio) point, every controller."""
    li, ri, loading, ratio, cond = args
    p = design_point(loading)
    vh = p["v_h"]
    out = {c: [] for c in CTRLS}
    for d, bias, seed in cond:
        wind = (ratio * vh * np.cos(d), ratio * vh * np.sin(d))
        for c in CTRLS:
            f = K.WindEKF(va0=vh)
            ctrl = {"weave": lambda: G.WeaveGuidance(p),
                    "outback": lambda: G.OutAndBackGuidance(p),
                    "mpc": lambda: OC.MPCGuidance(p, dt_sim=0.1)}[c]()
            r = S.simulate(TARGET, wind, p, height0=HEIGHT, wind_estimator=f,
                           controller=ctrl, heading_bias_deg=bias, seed=seed)
            out[c].append(r["miss"])
    return li, ri, out


def run(n=30, workers=None, cache="_grid_collapse.npz"):
    """Miss for every (loading, ratio, drop). Returns dict of (L, r, n) arrays."""
    if cache and os.path.exists(cache):
        z = np.load(cache)
        if all(c in z for c in CTRLS) and z["weave"].shape[2] == n:
            print("  loaded cached collapse grid")
            return {c: z[c] for c in CTRLS}

    cond = draw_conditions(n)
    jobs = [(li, ri, L, r, cond) for li, L in enumerate(LOADINGS)
            for ri, r in enumerate(RATIOS)]
    M = {c: np.full((len(LOADINGS), len(RATIOS), n), np.nan) for c in CTRLS}

    t0 = time.time()
    if workers is None:
        workers = max((os.cpu_count() or 2) - 2, 1)
    if workers > 1:
        from multiprocessing import Pool
        with Pool(workers) as pool:
            results = pool.imap_unordered(_cell, jobs)
            for k, (li, ri, out) in enumerate(results):
                for c in CTRLS:
                    M[c][li, ri] = out[c]
                print("  %2d/%d points  (%.0fs)" % (k + 1, len(jobs),
                                                   time.time() - t0), flush=True)
    else:
        for k, job in enumerate(jobs):
            li, ri, out = _cell(job)
            for c in CTRLS:
                M[c][li, ri] = out[c]
            print("  %2d/%d points  (%.0fs)" % (k + 1, len(jobs),
                                               time.time() - t0), flush=True)
    if cache:
        np.savez(cache, **M)
    return M


# ---------------------------------------------------------------------------
# Reading the result
# ---------------------------------------------------------------------------

def _spread(med):
    """Largest / smallest value down each column: 1.0 is a perfect collapse."""
    return med.max(axis=0) / med.min(axis=0)


def analyse(M):
    Rs = np.array([design_point(L)["R"] for L in LOADINGS])
    names = {"weave": "ORIGINAL WEAVE + EKF", "outback": "OUT-AND-BACK WEAVE + EKF",
             "mpc": "MPC + EKF"}
    out = {}

    print("\n  turn radius by loading:  "
          + "   ".join("%.1f kg/m2 -> %.1f m" % (L, R)
                       for L, R in zip(LOADINGS, Rs)))

    for c in CTRLS:
        med = np.median(M[c], axis=2)                 # (loading, ratio), metres
        sc = med / Rs[:, None]                        # in turn radii
        k = np.median(M[c] / Rs[:, None, None], axis=(0, 2))   # pooled curve

        # miss ~ R^p : slope of log(miss) against log(R), one fit per ratio
        fits = [np.polyfit(np.log(Rs), np.log(med[:, j]), 1) for j in range(len(RATIOS))]
        slopes = np.array([f[0] for f in fits])
        # goodness of each log-log fit: R^2 over the six loadings
        r2 = np.array([1 - np.sum((np.log(med[:, j]) - np.polyval(f, np.log(Rs))) ** 2)
                       / np.sum((np.log(med[:, j]) - np.log(med[:, j]).mean()) ** 2)
                       for j, f in enumerate(fits)])

        print("\n  %s -- median miss, metres" % names[c])
        print("  loading  " + "".join("  W/V=%.2f" % r for r in RATIOS))
        for i, L in enumerate(LOADINGS):
            print("   %4.1f    %s" % (L, "".join("%10.2f" % v for v in med[i])))
        print("  %s -- the same, in turn radii (miss / R)" % names[c])
        for i, L in enumerate(LOADINGS):
            print("   %4.1f    %s" % (L, "".join("%10.2f" % v for v in sc[i])))
        print("  pooled k  %s" % "".join("%10.2f" % v for v in k))
        print("  spread across loadings (max/min):")
        print("    metres  %s" % "".join("%10.1f" % v for v in _spread(med)))
        print("    in R    %s" % "".join("%10.1f" % v for v in _spread(sc)))
        print("  exponent p in miss ~ R^p, per ratio:")
        print("            %s" % "".join("%10.2f" % v for v in slopes))
        print("  mean exponent %.2f  (1.00 = miss proportional to turn radius)"
              % slopes.mean())
        print("  fit R^2 per ratio (log miss on log R, %d loadings):" % len(LOADINGS))
        print("            %s" % "".join("%10.3f" % v for v in r2))
        out[c] = dict(med=med, scaled=sc, k=k, slopes=slopes)

    # ---- the W^2 law, now with numbers on it -----------------------------
    margin = 1.35
    j = int(np.argmin(np.abs(np.array(RATIOS) - 1.0 / margin)))
    gt = PF.G * np.tan(np.radians(BANK))
    print("\n  THE W^2 LAW IN METRES   miss = k * (%.2f W)^2 / (g tan %d deg),"
          "  k at W/V = %.2f" % (margin, BANK, RATIOS[j]))
    print("  design wind    turn radius    " + "    ".join(
        "%s (k=%.2f)" % (c, out[c]["k"][j]) for c in CTRLS))
    for W in (2.0, 3.0, 4.0, 5.0):
        R = (margin * W) ** 2 / gt
        print("    %.0f m/s        %5.1f m      " % (W, R) + "".join(
            "%13.1f m     " % (out[c]["k"][j] * R) for c in CTRLS))
    return Rs, out


def figure(M, Rs, res, path_out="../figures/collapse.png"):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap

    INK, INK2, INK3, LINE = "#12181C", "#46545C", "#74848C", "#DDE2E4"
    ACC = "#F0407A"
    ramp = LinearSegmentedColormap.from_list(
        "load", ["#8FCBD4", "#3E9DAC", "#1C6B7C", "#0B3742"])
    cols = [ramp(i / (len(LOADINGS) - 1)) for i in range(len(LOADINGS))]
    x = np.array(RATIOS)

    fig, axes = plt.subplots(len(CTRLS), 2, figsize=(11.2, 4.1 * len(CTRLS) + 0.4),
                             dpi=170, sharex=True)
    fig.patch.set_facecolor("white")
    titles = {"weave": "Original weave", "outback": "Out-and-back weave",
              "mpc": "Online optimal control (MPC)"}

    for row, c in enumerate(CTRLS):
        med, sc, k = res[c]["med"], res[c]["scaled"], res[c]["k"]
        for col, (Y, unit) in enumerate(((med, "metres"), (sc, "turn radii"))):
            ax = axes[row, col]
            for i, L in enumerate(LOADINGS):
                ax.plot(x, Y[i], "-o", color=cols[i], lw=1.6, ms=4.5,
                        label="%.1f kg/m²   R = %.1f m" % (L, Rs[i]))
            if col == 1:
                ax.plot(x, k, color=ACC, lw=2.6, zorder=5,
                        label="all loadings pooled:  k")
            ax.set_yscale("log")
            # Same number of decades in both columns, so the left panel's
            # spread and the right panel's collapse are drawn to one scale.
            mid = np.sqrt(Y.min() * Y.max())
            ax.set_ylim(mid / 10 ** 0.95, mid * 10 ** 0.95)
            ax.grid(True, which="major", color=LINE, lw=0.6)
            ax.set_title("%s  ·  miss in %s" % (titles[c], unit), fontsize=10.5,
                         color=INK, weight="600", loc="left")
            ax.text(0.98, 0.05, "spread across loadings: %.1f×"
                    % np.median(_spread(Y)), transform=ax.transAxes,
                    fontsize=8.5, color=INK2, ha="right", va="bottom")
            ax.set_ylabel("median miss  (m)" if col == 0 else "median miss / R",
                          fontsize=9.5, color=INK2)
            if row == len(CTRLS) - 1:
                ax.set_xlabel("wind speed ÷ airspeed", fontsize=9.5, color=INK2)
            for sp in ax.spines.values():
                sp.set_color(LINE)
            ax.tick_params(colors=INK3, labelsize=8.5, which="both")

    h, l = axes[0, 1].get_legend_handles_labels()
    fig.legend(h, l, loc="lower center", ncol=4, fontsize=8.5, frameon=False,
               title="wing loading and its turn radius", title_fontsize=8.5)
    fig.suptitle("In turn radii the designs collapse: tightly under MPC and the "
                 "out-and-back weave, loosely under the original",
                 fontsize=13.5, color=INK, weight="600", x=0.065, ha="left",
                 y=0.995)
    fig.text(0.065, 0.958, "%d drops per point on identical conditions · "
             "release %.0f m · target %.0f m away · GPS noise 0.25 m/s"
             % (M["weave"].shape[2], HEIGHT, np.hypot(*TARGET)),
             fontsize=8.5, color=INK3)
    fig.tight_layout(rect=(0, 0.055, 1, 0.965))
    fig.savefig(path_out, facecolor="white", bbox_inches="tight")
    print("\n  wrote", path_out)


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 30
    workers = int(sys.argv[2]) if len(sys.argv) > 2 else None
    os.makedirs("../figures", exist_ok=True)
    M = run(n, workers)
    Rs, res = analyse(M)
    figure(M, Rs, res)
