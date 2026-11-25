"""
Tightening the MPC: does re-planning faster, or asking for an into-wind
touchdown, actually help?

The baseline MPC (optctrl.MPCGuidance defaults) re-solves the full-horizon
problem once a second with the only objective being terminal miss. Two knobs are
worth testing:

    replan_dt   how often it re-solves. Faster re-planning corrects a bad early
                plan sooner -- early on the EKF wind estimate is still poor, and
                the first plan can commit to a loiter in the wrong place.

    w_head      a weight pulling the FINAL heading into the wind. Landing into
                wind makes ground speed (airspeed minus wind) as small as
                possible -- a softer touchdown -- at the cost of spending some
                control authority that would otherwise go to the miss.

So we measure BOTH miss and the touchdown ground speed, on identical conditions,
against the weave baseline and the known-wind optimal floor.
"""

import sys
import time
import numpy as np

import parafoil as PF
import sim as S
import ekf as K
import optctrl as OC

CL, CD, BANK = 0.80, 0.27, 20.0
TARGET = (20.0, 10.0)
DT = 0.1


def make_params():
    E, vh, vz = PF.glide_state(1.2, 1.0, CL, CD)
    R = PF.turn_radius(vh, bank_deg=BANK)
    return dict(v_h=vh, v_z=vz, R=R, E=E)


def land_speed(track, params, wind):
    """Ground speed at touchdown from the last track row's heading."""
    th = track[-1, 4]
    vg = np.array([params["v_h"] * np.cos(th), params["v_h"] * np.sin(th)]) \
        + np.asarray(wind, float)
    return float(np.hypot(*vg))


def run(n=24, seed0=0):
    p = make_params()
    vh = p["v_h"]
    rng = np.random.default_rng(seed0)

    variants = {
        "weave":     dict(kind="weave"),
        "mpc_base":  dict(kind="mpc", replan_dt=1.0, w_head=0.0),
        "mpc_fast":  dict(kind="mpc", replan_dt=0.5, w_head=0.0),
        "mpc_head":  dict(kind="mpc", replan_dt=1.0, w_head=5.0),
        "mpc_fast_head": dict(kind="mpc", replan_dt=0.5, w_head=5.0),
    }
    miss = {k: [] for k in variants}
    land = {k: [] for k in variants}
    floor = []

    t0 = time.time()
    for i in range(n):
        W = rng.uniform(0.0, 3.2)
        d = rng.uniform(0.0, 2 * np.pi)
        wind = (W * np.cos(d), W * np.sin(d))
        height = rng.uniform(20.0, 60.0)
        bias = rng.uniform(-12.0, 12.0)
        sd = 7001 * seed0 + i

        for name, cfg in variants.items():
            f = K.WindEKF(va0=vh)
            if cfg["kind"] == "weave":
                ctrl = None
            else:
                ctrl = OC.MPCGuidance(p, dt_sim=DT, replan_dt=cfg["replan_dt"],
                                      w_head=cfg["w_head"])
            r = S.simulate(TARGET, wind, p, height0=height, dt=DT,
                           wind_estimator=f, controller=ctrl,
                           heading_bias_deg=bias, seed=sd)
            miss[name].append(r["miss"])
            land[name].append(land_speed(r["track"], p, wind))

        sol = OC.solve_ocp((0.0, 0.0, 0.0), TARGET, wind, p, height, N=80)
        floor.append(sol["miss"])

        if (i + 1) % 6 == 0:
            print("  %2d/%d (%.0fs)" % (i + 1, n, time.time() - t0), flush=True)

    print("\n  MPC TUNING  (N=%d, %.0fs)" % (n, time.time() - t0))
    print("  %-14s %7s %7s %7s %8s %9s"
          % ("variant", "median", "mean", "90th", "<=5m", "land m/s"))
    for name in variants:
        a = np.array(miss[name])
        l = np.array(land[name])
        print("  %-14s %7.2f %7.2f %7.2f %7.0f%% %9.2f"
              % (name, np.median(a), a.mean(), np.percentile(a, 90),
                 100 * np.mean(a <= 5.0), np.median(l)))
    print("  %-14s %7.2f" % ("optimal floor", np.median(floor)))
    return miss, land, floor


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 24
    run(n)
