"""
Head-to-head experiments: the geometric guidance against the optimal-control
benchmark, in steady wind and in a sheared, gusting field.

Four configurations are flown on IDENTICAL conditions (same wind, height, compass
bias and random seed per trial -- only the guidance/information changes):

    no-estimate   WeaveGuidance assuming still air          (the paper's baseline)
    weave + EKF   WeaveGuidance using the EKF wind estimate (the current system)
    mpc + EKF     MPCGuidance using the EKF wind estimate   (new: optimal control)
    optimal       open-loop optimum knowing the true wind   (the theoretical floor)

The point is the OPTIMALITY GAP: how far the realisable controllers sit above the
floor, and whether re-solving the optimal control problem online (MPC) beats the
hand-tuned weave/orbit rule.

Run:
    cd model
    python experiments.py            # default: 24 steady trials
    python experiments.py 40 both    # 40 trials, steady and turbulent
    python experiments.py 1 demo     # plot one trajectory comparison
"""

import sys
import time
import numpy as np

import parafoil as PF
import sim as S
import ekf as K
import optctrl as OC
from windfield import WindField

CL, CD, BANK = 0.80, 0.27, 20.0
TARGET = (20.0, 10.0)


def make_params(loading=1.2, cl=CL, cd=CD, bank=BANK):
    E, vh, vz = PF.glide_state(loading, 1.0, cl, cd)
    R = PF.turn_radius(vh, bank_deg=bank)
    return dict(v_h=vh, v_z=vz, R=R, E=E, loading=loading)


def _draw(rng):
    """One random condition: wind vector, release height, compass bias."""
    W = rng.uniform(0.0, 3.2)
    d = rng.uniform(0.0, 2 * np.pi)
    wind = np.array([W * np.cos(d), W * np.sin(d)])
    height = rng.uniform(20.0, 60.0)
    bias = rng.uniform(-12.0, 12.0)
    return wind, height, bias, W


def _summary(name, arr):
    arr = np.asarray([a for a in arr if np.isfinite(a)], float)
    if len(arr) == 0:
        return "%-16s   no finite results" % name
    return ("%-16s  median %6.2f m   mean %6.2f m   90th %6.2f m   "
            "within 5 m %3.0f%%"
            % (name, np.median(arr), arr.mean(),
               np.percentile(arr, 90), 100.0 * np.mean(arr <= 5.0)))


# ---------------------------------------------------------------------------
# Steady-wind comparison
# ---------------------------------------------------------------------------

def run_steady(n=24, seed0=0, verbose=True):
    params = make_params()
    rng = np.random.default_rng(seed0)
    res = {k: [] for k in ("none", "weave", "mpc", "opt")}
    gaps = []

    t0 = time.time()
    for i in range(n):
        wind, height, bias, W = _draw(rng)
        seed = 10007 * seed0 + i

        # 1. no estimate (still-air assumption) -- the paper's baseline
        r = S.simulate(TARGET, wind, params, height0=height,
                       wind_assumed=(0.0, 0.0), heading_bias_deg=bias, seed=seed)
        res["none"].append(r["miss"])

        # 2. weave + EKF -- the current system
        f = K.WindEKF(va0=params["v_h"])
        r = S.simulate(TARGET, wind, params, height0=height, wind_estimator=f,
                       heading_bias_deg=bias, seed=seed)
        res["weave"].append(r["miss"])

        # 3. MPC + EKF -- online optimal control
        f = K.WindEKF(va0=params["v_h"])
        mpc = OC.MPCGuidance(params, dt_sim=0.1)
        r = S.simulate(TARGET, wind, params, height0=height, wind_estimator=f,
                       controller=mpc, heading_bias_deg=bias, seed=seed)
        res["mpc"].append(r["miss"])

        # 4. optimal open-loop, known wind -- the theoretical floor
        sol = OC.solve_ocp((0.0, 0.0, 0.0), TARGET, wind, params, height, N=80)
        res["opt"].append(sol["miss"])

        gaps.append(res["weave"][-1] - sol["miss"])
        if verbose:
            print("  trial %2d/%d  W=%.1f h=%.0f  none %5.1f  weave %5.1f  "
                  "mpc %5.1f  opt %4.2f" % (i + 1, n, W, height, res["none"][-1],
                  res["weave"][-1], res["mpc"][-1], res["opt"][-1]), flush=True)

    dt = time.time() - t0
    print("\n  STEADY WIND  (N=%d, %.0fs)" % (n, dt))
    print("  " + _summary("no-estimate", res["none"]))
    print("  " + _summary("weave + EKF", res["weave"]))
    print("  " + _summary("mpc + EKF", res["mpc"]))
    print("  " + _summary("optimal floor", res["opt"]))
    mw, mm = np.median(res["weave"]), np.median(res["mpc"])
    mo = np.median(res["opt"])
    print("\n  median optimality gap:  weave %.2f m   mpc %.2f m   above the "
          "known-wind floor (%.2f m)" % (mw - mo, mm - mo, mo))
    return res


# ---------------------------------------------------------------------------
# Turbulent / sheared comparison
# ---------------------------------------------------------------------------

def run_turbulent(n=24, seed0=0, verbose=True):
    params = make_params()
    rng = np.random.default_rng(seed0 + 1)
    res = {k: [] for k in ("weave", "mpc")}

    t0 = time.time()
    for i in range(n):
        wind, height, bias, W = _draw(rng)
        d = np.degrees(np.arctan2(wind[1], wind[0]))
        gust = 0.25 * W + 0.15
        seed = 20011 * seed0 + i

        field = WindField(w_ref=W, dir_deg=d, gust_sigma=gust, seed=i + 1)
        f = K.WindEKF(va0=params["v_h"])
        r = S.simulate(TARGET, (0.0, 0.0), params, height0=height,
                       wind_estimator=f, wind_true_fn=field,
                       heading_bias_deg=bias, seed=seed)
        res["weave"].append(r["miss"])

        field = WindField(w_ref=W, dir_deg=d, gust_sigma=gust, seed=i + 1)
        f = K.WindEKF(va0=params["v_h"])
        mpc = OC.MPCGuidance(params, dt_sim=0.1)
        r = S.simulate(TARGET, (0.0, 0.0), params, height0=height,
                       wind_estimator=f, controller=mpc, wind_true_fn=field,
                       heading_bias_deg=bias, seed=seed)
        res["mpc"].append(r["miss"])

        if verbose:
            print("  trial %2d/%d  W=%.1f h=%.0f gust=%.2f  weave %5.1f  "
                  "mpc %5.1f" % (i + 1, n, W, height, gust, res["weave"][-1],
                  res["mpc"][-1]), flush=True)

    dt = time.time() - t0
    print("\n  SHEARED + GUSTING WIND  (N=%d, %.0fs)" % (n, dt))
    print("  " + _summary("weave + EKF", res["weave"]))
    print("  " + _summary("mpc + EKF", res["mpc"]))
    return res


# ---------------------------------------------------------------------------
# One-trajectory picture
# ---------------------------------------------------------------------------

def demo_plot(path_out="../figures/optctrl_compare.png", height=45.0,
              wind=(1.6, 0.9), seed=3):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    params = make_params()
    wind = np.array(wind, float)

    sol = OC.solve_ocp((0.0, 0.0, 0.0), TARGET, wind, params, height, N=90)

    f = K.WindEKF(va0=params["v_h"])
    rw = S.simulate(TARGET, wind, params, height0=height, wind_estimator=f,
                    heading_bias_deg=8.0, seed=seed)
    f = K.WindEKF(va0=params["v_h"])
    mpc = OC.MPCGuidance(params, dt_sim=0.1)
    rm = S.simulate(TARGET, wind, params, height0=height, wind_estimator=f,
                    controller=mpc, heading_bias_deg=8.0, seed=seed)

    fig, ax = plt.subplots(figsize=(6.4, 6.0), dpi=160)
    ax.plot(sol["track"][:, 0], sol["track"][:, 1], color="#0B3742", lw=2.2,
            label="optimal (known wind)  miss %.2f m" % sol["miss"])
    ax.plot(rw["track"][:, 1], rw["track"][:, 2], color="#F0407A", lw=1.6,
            label="weave + EKF  miss %.2f m" % rw["miss"])
    ax.plot(rm["track"][:, 1], rm["track"][:, 2], color="#3E9DAC", lw=1.6,
            label="MPC + EKF  miss %.2f m" % rm["miss"])
    ax.plot(0, 0, "ko", ms=6)
    ax.annotate("release", (0, 0), textcoords="offset points", xytext=(6, 6),
                fontsize=8)
    ax.plot(TARGET[0], TARGET[1], "x", color="k", ms=10, mew=2)
    ax.annotate("target", TARGET, textcoords="offset points", xytext=(6, 6),
                fontsize=8)
    ax.set_aspect("equal")
    ax.set_xlabel("east (m)")
    ax.set_ylabel("north (m)")
    ax.set_title("Three ways down the same wind  (release %.0f m)" % height,
                 fontsize=11, loc="left")
    ax.legend(fontsize=8, loc="best")
    fig.tight_layout()
    fig.savefig(path_out)
    print("wrote", path_out,
          "\n  optimal %.2f m | weave %.2f m | mpc %.2f m"
          % (sol["miss"], rw["miss"], rm["miss"]))


# ---------------------------------------------------------------------------

if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 24
    mode = sys.argv[2] if len(sys.argv) > 2 else "steady"

    if mode in ("steady", "both"):
        run_steady(n)
    if mode in ("turb", "both"):
        run_turbulent(n)
    if mode == "demo":
        demo_plot()
