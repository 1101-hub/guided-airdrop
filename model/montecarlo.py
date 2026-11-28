"""
The headline Monte-Carlo: miss distance by guidance configuration.

This is the experiment behind the paper's results table. Every row is flown
under identical conditions, so the table is self-consistent and reproducible
from this one script.

Protocol (matches the paper's Methods)
--------------------------------------
    flight model   C_L = 0.80, C_D = 0.27, 20 deg bank, wing loading 1.2 kg/m^2
    integration    dt = 0.05 s, guidance replans every step
    sensing        GNSS velocity noise 0.25 m/s, magnetometer bias ~ U(-12,12) deg
    each trial     wind speed U(0, 3.2) m/s, uniform heading; release U(20,60) m
    target         (20, 10) m from the release point
    N              150 drops, the same conditions flown under every configuration
    gusty          optional: power-law shear plus Ornstein-Uhlenbeck gusts
                   (windfield.py), gust sigma 0.25 W + 0.15 m/s

Seed sets
---------
    seed 0   the set on which the out-and-back threshold and gate size were
             chosen (spiral.py)
    seed 1   a fresh set, used for the paper: nothing was tuned on it

Configurations
--------------
    none      out-and-back weave, assuming still air      (no wind information)
    weave     the ORIGINAL weave, onboard EKF              (before the proof)
    ekf       out-and-back weave, onboard EKF              (the system)
    true      out-and-back weave, handed the true wind, raw (biased) compass
    oracle    out-and-back weave, true wind AND unbiased compass
                                                           (information ceiling)
    mpc       online optimal control, onboard EKF          (the benchmark)
    loiter    conventional loiter-then-exit, onboard EKF   (the textbook pattern)
    nohold    as ekf, without the hold rule                 (ablation)

The EKF also learns the compass bias, which `true` never corrects, so the EKF
can beat `true`; `oracle` is the fair ceiling.
    optimal   open-loop optimum knowing the true wind      (reachability check)

Statistics: 95% bootstrap percentile intervals on the median from 20,000
resamples, mean +/- standard error, 90th percentile, paired comparisons.

Run:
    cd model
    python montecarlo.py                 # N=150, seed 1, steady wind
    python montecarlo.py 150 1 gusty     # sheared, gusting wind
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
from windfield import WindField

CL, CD, BANK = 0.80, 0.27, 20.0
LOADING = 1.2
TARGET = (20.0, 10.0)
DT = 0.05
GPS_NOISE = 0.25

CFGS = ("none", "weave", "ekf", "nohold", "true", "oracle", "mpc", "loiter", "opt")
NAMES = {"none": "No-estimate", "weave": "EKF, original weave", "ekf": "EKF",
         "true": "True wind, biased compass", "oracle": "Oracle", "mpc": "MPC",
         "loiter": "Loiter-exit", "nohold": "EKF, no hold", "opt": "Optimal"}


def params():
    E, vh, vz = PF.glide_state(LOADING, 1.0, CL, CD)
    R = PF.turn_radius(vh, bank_deg=BANK)
    return dict(v_h=vh, v_z=vz, R=R, E=E)


def _boot_ci(a, reps=20000, seed=0):
    rng = np.random.default_rng(seed)
    a = np.asarray(a, float)
    meds = np.median(rng.choice(a, size=(reps, len(a)), replace=True), axis=1)
    return np.percentile(meds, 2.5), np.percentile(meds, 97.5)


def draws(n, seed0):
    """The trial conditions: (index, wind, height, bias, W, direction, seed)."""
    rng = np.random.default_rng(seed0)
    out = []
    for i in range(n):
        W = rng.uniform(0.0, 3.2)
        d = rng.uniform(0.0, 2 * np.pi)
        wind = (W * np.cos(d), W * np.sin(d))
        height = rng.uniform(20.0, 60.0)
        bias = rng.uniform(-12.0, 12.0)
        out.append((i, wind, height, bias, W, d, 10007 * seed0 + i))
    return out


def trial(args):
    """Fly one set of conditions under every configuration."""
    (i, wind, height, bias, W, d, sd), gusty = args
    p = params()
    common = dict(height0=height, dt=DT, gps_noise=GPS_NOISE, heading_bias_deg=bias,
                  seed=sd)

    def field():
        # A fresh field per flight with the same seed, so every configuration
        # meets exactly the same gusts.
        if not gusty:
            return {}
        return {"wind_true_fn": WindField(w_ref=W, dir_deg=np.degrees(d),
                                          gust_sigma=0.25 * W + 0.15, seed=sd + 1)}

    out = {}
    r = S.simulate(TARGET, wind, p, wind_assumed=(0.0, 0.0), **common, **field())
    out["none"] = r["miss"]

    f = K.WindEKF(va0=p["v_h"])
    r = S.simulate(TARGET, wind, p, wind_estimator=f, controller=G.WeaveGuidance(p),
                   **common, **field())
    out["weave"] = r["miss"]

    f = K.WindEKF(va0=p["v_h"])
    r = S.simulate(TARGET, wind, p, wind_estimator=f, **common, **field())
    out["ekf"] = r["miss"]
    out["werr"] = float(np.hypot(f.x[0] - wind[0], f.x[1] - wind[1]))

    f = K.WindEKF(va0=p["v_h"])
    r = S.simulate(TARGET, wind, p, wind_estimator=f,
                   controller=G.OutAndBackGuidance(p, sigma_hold=np.inf), **common, **field())
    out["nohold"] = r["miss"]

    r = S.simulate(TARGET, wind, p, wind_assumed=wind, **common, **field())
    out["true"] = r["miss"]

    # Same seed, so the same compass noise; only the bias is removed.
    r = S.simulate(TARGET, wind, p, wind_assumed=wind,
                   **dict(common, heading_bias_deg=0.0), **field())
    out["oracle"] = r["miss"]

    f = K.WindEKF(va0=p["v_h"])
    r = S.simulate(TARGET, wind, p, wind_estimator=f,
                   controller=OC.MPCGuidance(p, dt_sim=DT), **common, **field())
    out["mpc"] = r["miss"]

    f = K.WindEKF(va0=p["v_h"])
    r = S.simulate(TARGET, wind, p, wind_estimator=f, controller=G.LoiterGuidance(p),
                   **common, **field())
    out["loiter"] = r["miss"]

    if not gusty:
        out["opt"] = OC.solve_ocp((0.0, 0.0, 0.0), TARGET, wind, p, height, N=80)["miss"]
    return i, out


def run(n=150, seed0=1, gusty=False, workers=None, verbose=True):
    if workers is None:
        workers = max((os.cpu_count() or 2) - 2, 1)
    jobs = [(dr, gusty) for dr in draws(n, seed0)]
    t0 = time.time()
    res = {}
    if workers > 1:
        from multiprocessing import Pool
        with Pool(workers) as pool:
            for k, (i, out) in enumerate(pool.imap_unordered(trial, jobs)):
                res[i] = out
                if verbose and (k + 1) % 25 == 0:
                    print("  %3d/%d  (%.0fs)" % (k + 1, n, time.time() - t0), flush=True)
    else:
        for k, job in enumerate(jobs):
            i, out = trial(job)
            res[i] = out
            if verbose and (k + 1) % 10 == 0:
                print("  %3d/%d  (%.0fs)" % (k + 1, n, time.time() - t0), flush=True)

    cfgs = [c for c in CFGS if c in res[0]]
    miss = {c: np.array([res[i][c] for i in range(n)]) for c in cfgs}
    werr = np.array([res[i]["werr"] for i in range(n)])

    # ---- summary --------------------------------------------------------
    rows = {}
    for c in cfgs:
        a = miss[c]
        lo, hi = _boot_ci(a)
        rows[c] = dict(median=np.median(a), ci=(lo, hi), mean=a.mean(),
                       se=a.std(ddof=1) / np.sqrt(len(a)),
                       p90=np.percentile(a, 90), within5=100 * np.mean(a <= 5.0))

    print("\n  RESULTS  (N=%d, seed set %d, %s wind, %.0fs)"
          % (n, seed0, "sheared + gusting" if gusty else "steady", time.time() - t0))
    print("  %-24s %-22s %-14s %-9s %-7s"
          % ("config", "median (95% CI)", "mean +/- SE", "90th", "<=5m"))
    for c in cfgs:
        r = rows[c]
        print("  %-24s %5.2f (%5.2f-%5.2f)      %5.2f +/- %4.2f   %6.2f   %3.0f%%"
              % (NAMES[c], r["median"], r["ci"][0], r["ci"][1], r["mean"],
                 r["se"], r["p90"], r["within5"]))

    # 95% bootstrap percentile interval on the 90th percentile, same resampling as the median
    print("\n  90th percentile with 95% bootstrap CI (20,000 resamples)")
    for c in cfgs:
        a = np.asarray(miss[c], float)
        q = np.percentile(np.random.default_rng(0).choice(a, size=(20000, len(a)), replace=True),
                          90, axis=1)
        print("  90th CI  %-24s %6.2f (%5.2f-%5.2f)"
              % (NAMES[c], np.percentile(a, 90), np.percentile(q, 2.5), np.percentile(q, 97.5)))

    def paired(a, b, label):
        """How much closer configuration a lands than b, drop by drop."""
        red = miss[b] - miss[a]
        lo, hi = _boot_ci(red)
        print("  paired: %-38s closer in %3d/%d, median reduction %.2f m (95%% CI %.2f-%.2f)"
              % (label, np.sum(red > 0), n, np.median(red), lo, hi))

    print()
    paired("ekf", "none", "EKF over no-estimate")
    paired("ekf", "weave", "out-and-back over original weave")
    paired("ekf", "mpc", "out-and-back over MPC")
    paired("ekf", "loiter", "out-and-back over loiter-exit")
    paired("oracle", "ekf", "oracle over EKF (cost of estimating)")
    paired("ekf", "nohold", "hold over no hold")
    print("  EKF wind-estimate error at touchdown: median %.3f m/s (%.3f-%.3f)"
          % (np.median(werr), *_boot_ci(werr)))
    hs = np.array([dr[2] for dr in draws(n, seed0)])
    top = np.argsort(miss["ekf"])[::-1][:2]
    print("  EKF largest misses: %s" % ", ".join("%.2f m (release %.1f m)" % (miss["ekf"][j], hs[j])
                                                  for j in top))
    if "loiter" in miss:
        Ws = np.array([dr[4] for dr in draws(n, seed0)])
        big = miss["loiter"] > 5.0
        calm = Ws < 0.5
        print("  loiter-exit: %d misses beyond 5 m, all with W < %.2f m/s; median miss %.2f m"
              " below 0.5 m/s (%d drops), %.2f m above"
              % (big.sum(), Ws[big].max() if big.any() else 0.0,
                 np.median(miss["loiter"][calm]), calm.sum(), np.median(miss["loiter"][~calm])))

    # LaTeX rows for the paper's table
    print("\n  --- LaTeX (tab:results) ---")
    for c in cfgs:
        if c == "opt":
            continue
        r = rows[c]
        print("  %-20s & $%.2f$ ($%.2f$--$%.2f$) & $%.2f \\pm %.2f$ & $%.2f$ \\\\"
              % (NAMES[c], r["median"], r["ci"][0], r["ci"][1], r["mean"],
                 r["se"], r["p90"]))
    return rows, miss


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 150
    seed0 = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    gusty = len(sys.argv) > 3 and sys.argv[3] == "gusty"
    run(n, seed0, gusty)
