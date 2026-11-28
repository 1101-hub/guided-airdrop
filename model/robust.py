"""
Robustness: what the kinematic model assumes, and what happens when it is wrong.

Every result in montecarlo.py is flown on a model in which a commanded turn
starts instantly. A real parafoil does not turn instantly: on the 6-DOF model
(sixdof.py, the published Snowflake airframe) the yaw answers a brake step in
0.13 s but the flight path takes 1.39 s, because the vehicle skids before it
curves. This file measures how much that costs and what recovers it.

Part A -- turn lag on the kinematic model
    A first-order lag tau on the turn rate (sim.py, roll_tau), swept from 0 to
    1.5 s. Every guidance law is flown on the same drops. The lag-aware variant
    gives the out-and-back law a turn radius R + kappa * v * tau: the turn
    costs more path than an instant turn of radius R, and R is the only way
    the guidance can know it. kappa is chosen on seed set 0 (`tune` mode).

Part B -- the 6-DOF airframe
    The same drops on the 6-DOF model, with v_h, v_z, R identified from its
    straight glide and full-brake turn, and tau its measured path lag.

Seed set 1 (montecarlo.py's untuned drops) for both parts; kappa on seed 0.

Run:
    cd model
    python robust.py tune      # kappa, seed set 0
    python robust.py           # parts A and B, figure
"""

import os
import sys
import time

import numpy as np

import guidance as G
import sim as S
import ekf as K
import circlefit as C
import montecarlo as M
import optctrl as OC
import sixdof as X

LAGS = (0.0, 0.25, 0.5, 1.0, 1.5)
KAPPA = 0.5            # from `python robust.py tune` (seed set 0)
LAWS_A = ("outback", "lagaware", "predict", "mpc", "loiter")
NAMES = {"outback": "Out-and-back", "lagaware": "Out-and-back, lag-aware R",
         "predict": "Out-and-back, predictive", "mpc": "MPC", "loiter": "Loiter-exit"}
# "predict" decides from the state the lag tau ahead (guidance.predict_state),
# using the turn rate of the air track; tau is the vehicle's measured lag and
# nothing is tuned. Chosen over the gyro rate on seed set 0: equal on the
# kinematic model, and the only one that works on the skidding 6-DOF airframe.


def _lag_R(p, tau, kappa=KAPPA):
    return p["R"] + kappa * p["v_h"] * tau


def _ctrl(law, p, tau, kappa=KAPPA):
    if law in ("outback", "predict"):          # predict: same law, predicted state
        return G.OutAndBackGuidance(p)
    if law == "lagaware":
        return G.OutAndBackGuidance(dict(p, R=_lag_R(p, tau, kappa)))
    if law == "mpc":
        return OC.MPCGuidance(p, dt_sim=M.DT)
    if law == "loiter":
        return G.LoiterGuidance(p)
    raise ValueError("unknown law %r" % law)   # never fall through silently


def _trial_a(args):
    (i, wind, h, bias, W, d, sd), laws, lags, kappa = args
    p = M.params()
    out = {}
    for tau in lags:
        for law in laws:
            extra = {}
            if law == "predict":
                extra = dict(predict_tau=tau or None, predict_rate="track")
            r = S.simulate(M.TARGET, wind, p, height0=h, dt=M.DT, gps_noise=M.GPS_NOISE,
                           heading_bias_deg=bias, seed=sd, wind_estimator=K.WindEKF(va0=p["v_h"]),
                           controller=_ctrl(law, p, tau, kappa), roll_tau=tau or None, **extra)
            out[(law, tau)] = r["miss"]
    return i, out


def _pool(fn, jobs, workers=None, chunk=2):
    from multiprocessing import Pool
    workers = workers or max((os.cpu_count() or 2) - 2, 1)
    with Pool(workers) as pool:
        return dict(pool.map(fn, jobs, chunksize=chunk))


def tune(n=150):
    """kappa on seed set 0: lag-aware out-and-back, EKF, at 0.5 and 1.0 s."""
    rows = {}
    for kappa in (0.0, 0.25, 0.5, 0.75, 1.0):
        jobs = [(dr, ("lagaware",), (0.5, 1.0), kappa) for dr in M.draws(n, 0)]
        res = _pool(_trial_a, jobs)
        rows[kappa] = [np.array([res[i][("lagaware", t)] for i in range(n)]) for t in (0.5, 1.0)]
    print("  LAG-AWARE RADIUS  R + kappa v tau  (seed set 0, N=%d, EKF; median / mean, m)\n" % n)
    print("  %-7s %-20s %-20s" % ("kappa", "tau 0.5 s", "tau 1.0 s"))
    best = None
    for kappa, (a, b) in rows.items():
        print("  %-7.2f %5.2f / %5.2f        %5.2f / %5.2f"
              % (kappa, np.median(a), a.mean(), np.median(b), b.mean()))
        score = a.mean() + b.mean()
        if best is None or score < best[0]:
            best = (score, kappa)
    print("\n  lowest mean (both lags): kappa = %.2f   in use: %.2f" % (best[1], KAPPA))
    print("  paired against kappa = %.2f (per drop, both lags; + = candidate better):" % KAPPA)
    base = rows[KAPPA][0] + rows[KAPPA][1]
    for kappa, (a, b) in rows.items():
        if kappa == KAPPA:
            continue
        dlt = base - (a + b)
        se = dlt.std(ddof=1) / np.sqrt(len(dlt))
        print("    kappa %.2f mean gain %+.3f m, SE %.3f  -> %s" % (kappa, dlt.mean(), se,
              "replaces %.2f" % KAPPA if dlt.mean() > 2 * se else "within 2 SE: %.2f kept" % KAPPA))


def part_a(n=150, seed0=1, cache="_robust_a.npz"):
    if os.path.exists(cache):
        z = np.load(cache, allow_pickle=True)
        return z["res"].item()
    t0 = time.time()
    res = _pool(_trial_a, [(dr, LAWS_A, LAGS, KAPPA) for dr in M.draws(n, seed0)])
    out = {k: np.array([res[i][k] for i in range(n)]) for k in res[0]}
    np.savez(cache, res=np.array(out, dtype=object))
    print("  part A flown in %.0fs" % (time.time() - t0))
    return out


# ---------------------------------------------------------------------------
# Part B: the 6-DOF airframe
# ---------------------------------------------------------------------------

CFG_B = ("oracle", "oracle_lag", "oracle_pred", "ekf", "ekf_lag", "ekf_pred", "circle_lag",
         "loiter")
NAMES_B = {"oracle": "Oracle, identified R", "oracle_lag": "Oracle, lag-aware R",
           "oracle_pred": "Oracle, predictive",
           "ekf": "EKF, identified R", "ekf_lag": "EKF, lag-aware R",
           "ekf_pred": "EKF, predictive",
           "circle_lag": "Circle fit, lag-aware R", "loiter": "Loiter-exit, EKF"}


def _trial_b(args):
    (i, wind, h, bias, W, d, sd), (V, x_trim, p, tau) = args
    pl = dict(p, R=_lag_R(p, tau))
    out = {}
    for cfg in CFG_B:
        kw = dict(height0=h, dt=M.DT, gps_noise=M.GPS_NOISE, seed=sd)
        pg = pl if cfg.endswith("_lag") else p
        if cfg.startswith("oracle"):
            kw.update(wind_assumed=wind, heading_bias_deg=0.0)
        elif cfg.startswith("circle"):
            kw.update(wind_estimator=C.CircleWindFilter(va0=p["v_h"]), heading_bias_deg=bias)
        else:
            kw.update(wind_estimator=K.WindEKF(va0=p["v_h"]), heading_bias_deg=bias)
        if cfg.endswith("_pred"):
            kw.update(predict_tau=tau, predict_rate="track")
        ctrl = G.LoiterGuidance(pg) if cfg == "loiter" else G.OutAndBackGuidance(pg)
        out[cfg] = X.simulate6(M.TARGET, wind, p, V, x_trim, controller=ctrl, **kw)["miss"]
    return i, out


def part_b(n=150, seed0=1, cache="_robust_b.npz"):
    V, idp, p = X.setup()
    tau, tau_yaw = X.path_lag(V, idp["trim"]["x"], p["v_h"] / p["R"])
    info = dict(p=p, tau=tau, tau_yaw=tau_yaw, turn_sink=idp["turn"]["v_z"],
                bank=idp["turn"]["phi"], beta=idp["turn"]["beta"], scale=V["scale"],
                trim_full=X.trim(X.vehicle())["Va"], Va_ref=X.vehicle()["Va_ref"])
    if os.path.exists(cache):
        z = np.load(cache, allow_pickle=True)
        return z["res"].item(), info
    t0 = time.time()
    res = _pool(_trial_b, [(dr, (V, idp["trim"]["x"], p, tau)) for dr in M.draws(n, seed0)])
    out = {c: np.array([res[i][c] for i in range(n)]) for c in CFG_B}
    np.savez(cache, res=np.array(out, dtype=object))
    print("  part B flown in %.0fs" % (time.time() - t0))
    return out, info


# ---------------------------------------------------------------------------
# Report and figure
# ---------------------------------------------------------------------------

def report(A, B, info):
    print("\n  PART A  turn lag on the kinematic model  (seed set 1, N=150, EKF)")
    print("  median miss, m (95% CI)\n")
    print("  %-26s" % "tau (s)" + "".join("%-19s" % t for t in LAGS))
    for law in LAWS_A:
        cells = []
        for tau in LAGS:
            a = A[(law, tau)]
            lo, hi = M._boot_ci(a)
            cells.append("%5.2f (%4.2f-%4.2f)" % (np.median(a), lo, hi))
        print("  %-26s" % NAMES[law] + " ".join("%-18s" % c for c in cells))
    print("\n  90th percentile, m")
    for law in LAWS_A:
        print("  %-26s" % NAMES[law] + "".join("%-19.2f" % np.percentile(A[(law, t)], 90)
                                              for t in LAGS))
    print("\n  paired, predictive out-and-back against (+ = predictive closer):")
    for other in ("outback", "lagaware", "mpc"):
        for tau in LAGS[1:]:
            red = A[(other, tau)] - A[("predict", tau)]
            lo, hi = M._boot_ci(red)
            print("    vs %-26s tau %.2f s: closer in %3d/%d, median %+.2f m (%+.2f to %+.2f)"
                  % (NAMES[other], tau, np.sum(red > 0), len(red), np.median(red), lo, hi))
    p = info["p"]
    print("\n  PART B  the 6-DOF airframe  (Froude scale %.3f, %.2f kg/m^2)" % (info["scale"], M.LOADING))
    print("    full size trims at %.2f m/s (paper: %.2f)" % (info["trim_full"], info["Va_ref"]))
    print("    identified v_h %.2f m/s, v_z %.2f m/s, R %.2f m; full brake sinks %.2f m/s,"
          " banks %.1f deg, sideslip %.1f deg" % (p["v_h"], p["v_z"], p["R"], info["turn_sink"],
                                                   info["bank"], info["beta"]))
    print("    path lag %.2f s (yaw %.2f s); lag-aware R = %.2f m\n"
          % (info["tau"], info["tau_yaw"], _lag_R(p, info["tau"])))
    print("  %-26s %-24s %-8s %-6s" % ("config", "median (95% CI)", "90th", "<=5m"))
    for c in CFG_B:
        a = B[c]
        lo, hi = M._boot_ci(a)
        print("  %-26s %5.2f (%5.2f-%5.2f)      %6.2f   %3.0f%%"
              % (NAMES_B[c], np.median(a), lo, hi, np.percentile(a, 90), 100 * np.mean(a <= 5)))
    red = B["ekf"] - B["ekf_lag"]
    lo, hi = M._boot_ci(red)
    print("\n  paired: lag-aware R over identified R (EKF): closer in %d/%d, median %.2f m (%.2f-%.2f)"
          % (np.sum(red > 0), len(red), np.median(red), lo, hi))
    red = B["loiter"] - B["ekf_lag"]
    lo, hi = M._boot_ci(red)
    print("  paired: lag-aware out-and-back over loiter-exit: closer in %d/%d, median %.2f m (%.2f-%.2f)"
          % (np.sum(red > 0), len(red), np.median(red), lo, hi))
    for a, b, lab in (("ekf", "ekf_pred", "predictive over identified R (EKF)"),
                      ("ekf_lag", "ekf_pred", "predictive over lag-aware R (EKF)"),
                      ("oracle", "oracle_pred", "predictive over identified R (oracle)")):
        red = B[a] - B[b]
        lo, hi = M._boot_ci(red)
        print("  paired: %-40s closer in %d/%d, median %.2f m (%.2f-%.2f)"
              % (lab, np.sum(red > 0), len(red), np.median(red), lo, hi))


def figure(A, B, info, path_out="../figures/robust.png"):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    INK, INK2, INK3, LINE = "#12181C", "#46545C", "#74848C", "#DDE2E4"
    COL = {"outback": "#2a78d6", "lagaware": "#1baf7a", "predict": "#8b5cf6",
           "mpc": "#eb6834", "loiter": INK3}
    from matplotlib.ticker import FuncFormatter
    fig, axes = plt.subplots(1, 2, figsize=(9.6, 3.9), dpi=200, sharey=True)
    tau = info["tau"]
    stats = (("median", np.median, "median miss distance (m)"),
             ("90th percentile", lambda a: np.percentile(a, 90), None))
    for ax, (title, stat, ylab) in zip(axes, stats):
        for law in LAWS_A:
            val = [stat(A[(law, t)]) for t in LAGS]
            ls = "--" if law == "loiter" else "-"
            if title == "median":
                ci = np.array([M._boot_ci(A[(law, t)], reps=4000) for t in LAGS])
                ax.fill_between(LAGS, ci[:, 0], ci[:, 1], color=COL[law], alpha=0.13, lw=0)
            ax.plot(LAGS, val, ls, color=COL[law], lw=2, marker="o", ms=4.5,
                    mec="white", mew=1.2, label=NAMES[law])
        for c, law in (("ekf", "outback"), ("ekf_lag", "lagaware"), ("ekf_pred", "predict"),
                       ("loiter", "loiter")):
            ax.plot([tau], [stat(B[c])], marker="D", ms=7, mfc="white", mec=COL[law], mew=2,
                    ls="none")
        ax.set_yscale("log")
        ax.yaxis.set_major_formatter(FuncFormatter(lambda v, _: "%g" % v))
        ax.set_title(title, fontsize=10, color=INK, loc="left")
        ax.set_xlabel("turn-rate lag  $\\tau$  (s)", fontsize=9.5, color=INK2)
        if ylab:
            ax.set_ylabel("miss distance (m)", fontsize=9.5, color=INK2)
        ax.grid(True, which="major", color=LINE, lw=0.6)
        ax.tick_params(colors=INK3, labelsize=8.5)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        for s in ("left", "bottom"):
            ax.spines[s].set_color(LINE)
    axes[0].plot([], [], marker="D", ms=7, mfc="white", mec=INK2, mew=2, ls="none",
                 label="6-DOF airframe (path lag %.2f s)" % tau)
    h, lab = axes[0].get_legend_handles_labels()
    fig.legend(h, lab, loc="lower center", ncol=3, fontsize=8, frameon=False,
               bbox_to_anchor=(0.5, -0.12))
    fig.tight_layout()
    fig.savefig(path_out, facecolor="white", bbox_inches="tight")
    print("  wrote", path_out)


PANEL_NAMES = {"outback": "Out-and-back", "lagaware": "Lag-aware radius",
               "predict": "Predictive law", "mpc": "MPC", "loiter": "Loiter-exit"}


def figure_panels(A, B, info, stem="../figures/robust"):
    """The two panels of robust.png as separate, title-less files (robust_median.png,
    robust_p90.png) on one y-scale, for subfigures in synopsis.tex."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import FuncFormatter
    INK2, INK3, LINE = "#46545C", "#74848C", "#DDE2E4"
    COL = {"outback": "#2a78d6", "lagaware": "#1baf7a", "predict": "#8b5cf6",
           "mpc": "#eb6834", "loiter": INK3}
    tau = info["tau"]
    for name, stat, ylab in (("median", np.median, "median miss distance (m)"),
                             ("p90", lambda a: np.percentile(a, 90),
                              "90th-percentile miss distance (m)")):
        fig, ax = plt.subplots(figsize=(4.8, 4.1), dpi=200)
        for law in LAWS_A:
            val = [stat(A[(law, t)]) for t in LAGS]
            if name == "median":
                ci = np.array([M._boot_ci(A[(law, t)], reps=4000) for t in LAGS])
                ax.fill_between(LAGS, ci[:, 0], ci[:, 1], color=COL[law], alpha=0.13, lw=0)
            ax.plot(LAGS, val, "--" if law == "loiter" else "-", color=COL[law], lw=2,
                    marker="o", ms=4.5, mec="white", mew=1.2, label=PANEL_NAMES[law])
        for c, law in (("ekf", "outback"), ("ekf_lag", "lagaware"), ("ekf_pred", "predict"),
                       ("loiter", "loiter")):
            ax.plot([tau], [stat(B[c])], marker="D", ms=7, mfc="white", mec=COL[law], mew=2,
                    ls="none")
        ax.plot([], [], marker="D", ms=7, mfc="white", mec=INK2, mew=2, ls="none",
                label="6-DOF model, $\\tau$ = %.2f s" % tau)
        ax.set_yscale("log")
        ax.set_ylim(0.1, 40)
        ax.yaxis.set_major_formatter(FuncFormatter(lambda v, _: "%g" % v))
        ax.set_xlabel("turn-rate lag  $\\tau$  (s)", fontsize=9.5, color=INK2)
        ax.set_ylabel(ylab, fontsize=9.5, color=INK2)
        ax.grid(True, which="major", color=LINE, lw=0.6)
        ax.tick_params(colors=INK3, labelsize=8.5)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        for s in ("left", "bottom"):
            ax.spines[s].set_color(LINE)
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.17), ncol=2, fontsize=8,
                  frameon=False)
        fig.tight_layout()
        fig.savefig("%s_%s.png" % (stem, name), facecolor="white", bbox_inches="tight")
        plt.close(fig)
        print("  wrote %s_%s.png" % (stem, name))


if __name__ == "__main__":
    os.makedirs("../figures", exist_ok=True)
    if len(sys.argv) > 1 and sys.argv[1] == "tune":
        tune()
    elif len(sys.argv) > 1 and sys.argv[1] == "panels":
        A = part_a()
        B, info = part_b()
        figure_panels(A, B, info)
    else:
        A = part_a()
        B, info = part_b()
        report(A, B, info)
        figure(A, B, info)
