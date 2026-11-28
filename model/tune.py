"""
The tuning record: how the gate size and the out-and-back threshold were chosen.

OutAndBackGuidance has two numbers: the gate (turn radii of straight final
approach) and the ratio below which it flies away from the target. Both are
chosen here, on montecarlo.py's seed set 0, with the onboard EKF in steady
wind. Nothing in this file looks at seed set 1, which the paper reports.

Run:
    cd model
    python tune.py            # writes the grid; ~1 min on 8 cores
"""

import os
import sys
import numpy as np

import guidance as G
import sim as S
import ekf as K
import montecarlo as M
from windfield import WindField

GATES = (0.0, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0)
THRESH = (0.5, 2.0 / np.pi, 0.75, 0.85, 0.95)


def _one(args):
    (i, wind, height, bias, W, d, sd), gate, wmin, gusty = args
    p = M.params()
    f = K.WindEKF(va0=p["v_h"])
    extra = {}
    if gusty:
        extra["wind_true_fn"] = WindField(w_ref=W, dir_deg=np.degrees(d),
                                          gust_sigma=0.25 * W + 0.15, seed=sd + 1)
    r = S.simulate(M.TARGET, wind, p, height0=height, dt=M.DT, gps_noise=M.GPS_NOISE,
                   heading_bias_deg=bias, seed=sd, wind_estimator=f,
                   controller=G.OutAndBackGuidance(p, gate=gate, weave_min=wmin), **extra)
    return (gate, wmin, i), r["miss"]


def run(n=150, seed0=0, gusty=False, workers=None):
    if seed0 != 0:
        raise ValueError("tuning uses seed set 0 only")
    workers = workers or max((os.cpu_count() or 2) - 2, 1)
    jobs = [(dr, g, w, gusty) for g in GATES for w in THRESH for dr in M.draws(n, seed0)]
    from multiprocessing import Pool
    with Pool(workers) as pool:
        res = dict(pool.map(_one, jobs, chunksize=20))

    print("  TUNING GRID  (seed set 0, N=%d, EKF, %s wind)"
          % (n, "sheared + gusting" if gusty else "steady"))
    print("  median / mean / 90th percentile miss, m\n")
    print("  gate \\ threshold " + "".join("%18.3f" % w for w in THRESH))
    best = None
    for g in GATES:
        cells = []
        for w in THRESH:
            a = np.array([res[(g, w, i)] for i in range(n)])
            cells.append("%5.2f/%5.2f/%5.2f" % (np.median(a), a.mean(), np.percentile(a, 90)))
            if best is None or a.mean() < best[0]:
                best = (a.mean(), g, w)
        print("  %4.1f R            " % g + " ".join("%17s" % c for c in cells))
    print("\n  lowest mean: gate %.1f R, threshold %.3f (%.2f m)" % (best[1], best[2], best[0]))
    print("  in use:      gate %.1f R, threshold %.3f" % (G.GATE, G.WEAVE_MIN))
    return res


KS = (None, 16.0, 8.0, 4.0, 2.0, 1.0)


def _one_k(args):
    (i, wind, height, bias, W, d, sd), k, cfg, gusty = args
    p = M.params()
    extra = {}
    if gusty:
        extra["wind_true_fn"] = WindField(w_ref=W, dir_deg=np.degrees(d),
                                          gust_sigma=0.25 * W + 0.15, seed=sd + 1)
    ctrl = G.OutAndBackGuidance(p, k_head=k)
    common = dict(height0=height, dt=M.DT, gps_noise=M.GPS_NOISE, seed=sd, controller=ctrl)
    if cfg == "ekf":
        r = S.simulate(M.TARGET, wind, p, wind_estimator=K.WindEKF(va0=p["v_h"]),
                       heading_bias_deg=bias, **common, **extra)
    else:                                     # oracle: true wind, unbiased compass
        r = S.simulate(M.TARGET, wind, p, wind_assumed=wind, heading_bias_deg=0.0,
                       **common, **extra)
    return (k, cfg, gusty, i), r["miss"]


def run_k(n=150, workers=None):
    """The heading-loop gain, chosen on seed set 0 by the mean EKF miss summed
    over steady and gusty wind. None is the original bang-bang loop."""
    workers = workers or max((os.cpu_count() or 2) - 2, 1)
    jobs = [(dr, k, cfg, g) for k in KS for cfg in ("ekf", "oracle")
            for g in (False, True) for dr in M.draws(n, 0)]
    from multiprocessing import Pool
    with Pool(workers) as pool:
        res = dict(pool.map(_one_k, jobs, chunksize=20))
    print("  HEADING-LOOP GAIN  (seed set 0, N=%d; median / mean / 90th, m)\n" % n)
    print("  %-10s %-20s %-20s %-20s %-20s" % ("k_head", "EKF steady", "oracle steady",
                                               "EKF gusty", "oracle gusty"))
    best = None
    for k in KS:
        cells, score = [], 0.0
        for g in (False, True):
            for cfg in ("ekf", "oracle"):
                a = np.array([res[(k, cfg, g, i)] for i in range(n)])
                cells.append((g, cfg, "%5.2f/%5.2f/%5.2f" % (np.median(a), a.mean(),
                                                              np.percentile(a, 90))))
                if cfg == "ekf":
                    score += a.mean()
        order = {(False, "ekf"): 0, (False, "oracle"): 1, (True, "ekf"): 2, (True, "oracle"): 3}
        cells.sort(key=lambda c: order[(c[0], c[1])])
        print("  %-10s " % ("bang-bang" if k is None else "%.0f" % k)
              + " ".join("%-20s" % c[2] for c in cells))
        if best is None or score < best[0]:
            best = (score, k)
    print("\n  lowest EKF mean (steady + gusty): k_head = %s" % best[1])
    print("\n  paired against bang-bang (per drop, steady + gusty miss; + = candidate better):")
    base = np.array([res[(None, "ekf", False, i)] + res[(None, "ekf", True, i)] for i in range(n)])
    for k in KS[1:]:
        c = np.array([res[(k, "ekf", False, i)] + res[(k, "ekf", True, i)] for i in range(n)])
        dlt = base - c
        se = dlt.std(ddof=1) / np.sqrt(n)
        print("    k %-4.0f mean gain %+.3f m, SE %.3f  -> %s" % (k, dlt.mean(), se,
              "replaces bang-bang" if dlt.mean() > 2 * se else "within 2 SE: bang-bang kept"))


TAUS = (None, 0.5, 1.0, 2.0, 4.0)


def _one_tau(args):
    (i, wind, height, bias, W, d, sd), tau, cfg = args
    p = M.params()
    common = dict(height0=height, dt=M.DT, gps_noise=M.GPS_NOISE, seed=sd, heading_tau=tau)
    if cfg == "ekf":
        r = S.simulate(M.TARGET, wind, p, wind_estimator=K.WindEKF(va0=p["v_h"]),
                       heading_bias_deg=bias, **common)
    else:
        r = S.simulate(M.TARGET, wind, p, wind_assumed=wind, heading_bias_deg=0.0, **common)
    lx, ly = r["landing"]
    hf = G.into_wind_heading(wind)
    along = (lx - M.TARGET[0]) * np.cos(hf) + (ly - M.TARGET[1]) * np.sin(hf)
    return (tau, cfg, i), (r["miss"], along)


def run_tau(n=150, workers=None):
    """The heading filter: raw compass (None) against a gyro-compass
    complementary filter of time constant tau. Seed set 0, steady wind. The
    oracle (true wind, unbiased compass) shows the raw-compass short landing."""
    workers = workers or max((os.cpu_count() or 2) - 2, 1)
    jobs = [(dr, tau, cfg) for tau in TAUS for cfg in ("ekf", "oracle")
            for dr in M.draws(n, 0)]
    from multiprocessing import Pool
    with Pool(workers) as pool:
        res = dict(pool.map(_one_tau, jobs, chunksize=20))
    print("  HEADING FILTER  (seed set 0, N=%d, steady wind)\n" % n)
    print("  %-8s %-7s %-26s %s" % ("tau (s)", "config", "median / mean / 90th (m)",
                                     "along-track mean (m, + = long)"))
    for cfg in ("oracle", "ekf"):
        for tau in TAUS:
            a = np.array([res[(tau, cfg, i)] for i in range(n)])
            print("  %-8s %-7s %5.3f / %5.3f / %5.3f        %+6.3f"
                  % ("raw" if tau is None else tau, cfg, np.median(a[:, 0]), a[:, 0].mean(),
                     np.percentile(a[:, 0], 90), a[:, 1].mean()))
    print("\n  in use: tau = 1.0 s (flat for 0.5-4 s)")


HOLDS = (np.inf, 0.5, 0.3, 0.2)


def _one_hold(args):
    (i, wind, height, bias, W, d, sd), sh, gusty = args
    p = M.params()
    extra = {}
    if gusty:
        extra["wind_true_fn"] = WindField(w_ref=W, dir_deg=np.degrees(d),
                                          gust_sigma=0.25 * W + 0.15, seed=sd + 1)
    r = S.simulate(M.TARGET, wind, p, height0=height, dt=M.DT, gps_noise=M.GPS_NOISE,
                   heading_bias_deg=bias, seed=sd, wind_estimator=K.WindEKF(va0=p["v_h"]),
                   controller=G.OutAndBackGuidance(p, sigma_hold=sh), **extra)
    return (sh, gusty, i), r["miss"]


def run_hold(n=150, workers=None):
    """The out-leg hold: circle while the filter's wind sigma exceeds the
    threshold. Seed set 0, EKF, steady and gusty; chosen by the mean miss
    summed over both, as k_head was."""
    workers = workers or max((os.cpu_count() or 2) - 2, 1)
    jobs = [(dr, sh, g) for sh in HOLDS for g in (False, True) for dr in M.draws(n, 0)]
    from multiprocessing import Pool
    with Pool(workers) as pool:
        res = dict(pool.map(_one_hold, jobs, chunksize=10))
    print("  OUT-LEG HOLD  (seed set 0, N=%d, EKF; median / mean / 90th / max, m)\n" % n)
    print("  %-10s %-28s %-28s" % ("sigma", "steady", "gusty"))
    best = None
    for sh in HOLDS:
        cells, score = [], 0.0
        for g in (False, True):
            a = np.array([res[(sh, g, i)] for i in range(n)])
            cells.append("%5.2f/%5.2f/%5.2f/%6.2f" % (np.median(a), a.mean(),
                                                      np.percentile(a, 90), a.max()))
            score += a.mean()
        print("  %-10s %-28s %-28s" % ("off" if np.isinf(sh) else "%.1f m/s" % sh, *cells))
        if best is None or score < best[0]:
            best = (score, sh)
    print("\n  lowest mean (steady + gusty): sigma_hold = %s" % best[1])


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "hold":
        run_hold()
    elif len(sys.argv) > 1 and sys.argv[1] == "tau":
        run_tau()
    elif len(sys.argv) > 1 and sys.argv[1] == "k":
        run_k()
    else:
        run(int(sys.argv[1]) if len(sys.argv) > 1 else 150,
            gusty=len(sys.argv) > 2 and sys.argv[2] == "gusty")
