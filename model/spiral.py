"""
The weave, proved -- and what the proof found wrong with it.

guidance.py steers by  cos(alpha) = d / budget  and says that as height runs
out "d/budget rises toward 1 and alpha falls smoothly to zero". This module
proves what the law actually does, shows why the version that flies misses,
and replaces the part that causes it.

1. The ideal law holds d / budget constant
------------------------------------------
Work in the air frame, where the wind has gone and the aim point stands still.
Fly at airspeed V at angle alpha to the line joining you to the aim point. In a
short time dt

        the distance closes by     V cos(alpha) dt
        the budget shrinks by      V dt

so the ratio r = d / budget becomes

        (d - V cos(alpha) dt) / (budget - V dt)

Cross-multiply: this equals d / budget exactly when cos(alpha) = d / budget --
which is precisely what the law sets. So r never changes. Three consequences:

  * alpha never changes either. It is fixed at release and nothing straightens
    out: d and budget shrink in step, so their ratio stays where it started.
  * d and budget reach zero at the same instant. The vehicle arrives exactly as
    its height runs out. The law is exact, not approximate.
  * a path that keeps a fixed angle to the line joining it to a point is a
    LOGARITHMIC SPIRAL,  d = d0 * exp(-phi * cot(alpha))  with phi the angle
    swept round the aim point. Its length from distance d to the centre is
    d / cos(alpha) -- which is the budget. It winds round the target infinitely
    many times, in a finite length.

2. Why the version that flies drifts
------------------------------------
A real parafoil cannot hold bearing + alpha: WeaveGuidance swings its heading
from one side to the other at full turn rate and flips the moment it reaches
alpha, so the heading error sweeps steadily back and forth across
[-alpha, +alpha]. The average of cos over that sweep is

        (1 / 2alpha) * integral of cos(e) de, from -alpha to alpha  =  sin(alpha) / alpha

the sinc function, which is always larger than cos(alpha). The sweep closes on
the target FASTER than the law intended. Putting sinc(alpha) in place of
cos(alpha) above, with s = ln(budget):

        dr/ds  =  sinc(alpha) - cos(alpha)        with cos(alpha) = r

This is positive, so as the budget shrinks r FALLS: the vehicle gets close too
early, alpha widens to its 70 degree cap, and it drops into the orbit -- a
circle of radius R round the target. That is the trap. From that circle the
target sits at the centre of the vehicle's own turning circle, the one point a
vehicle with turn radius R cannot fly straight to, and leaving the orbit at the
right moment is the very problem the weave was meant to avoid. check_drift()
integrates the equation and lays it over the simulator.

3. What fixes it -- and what does not
-------------------------------------
The obvious fix is to choose the sweep whose AVERAGE closing rate is right:
sinc(alpha) = r, alpha = sinc^-1(r). SincWeaveGuidance does that, and it does
hold r constant (check 2). It does not land any better (compare()). The drift
was never harmful in itself; it was harmful because of where it led.

So replace where it leads. OutAndBackGuidance (now guidance.py's flight
controller, and sim.py's default) keeps the weave exactly as it is, and changes
two things:

  * OUT-AND-BACK instead of the orbit. When r falls below 2/pi, fly straight
    AWAY from the target. Then d grows at V while the budget shrinks at V, so r
    climbs at the fastest rate possible. As soon as r is back above 2/pi, turn
    and weave in. (2/pi is sinc of 90 degrees: below it, even a sweep of +/-90
    degrees -- which never makes progress away from the target -- arrives too
    early. The repo's threshold, cos 70 deg, was also tried; 2/pi lands closer.)

  * a GATE. The spiral law has no length scale -- it would hold r to the very
    end -- but the vehicle has one, its turn radius R. So aim the law at a
    gate c*R short of the target,

        r  =  (d - cR) / (budget - cR)

    which arrives at the gate, lined up, with exactly cR of budget left, and
    flies the last cR straight. This is brakes.py's flare reservation, applied
    to the turn. c = 3; 2 and 4 land the same within the noise.

Neither change helps on its own: the gate alone still meets the orbit, and
out-and-back alone arrives with no straight final. Together they are the large
improvement compare() measures.

Run:
    cd model
    python spiral.py          # all checks, the comparison, the figure
    python spiral.py quick    # the three checks only
"""

import os
import sys
import time
import numpy as np
from scipy.integrate import solve_ivp

import dubins as DB
import guidance as G
import sim as S
import ekf as K
import optctrl as OC
from experiments import make_params
from windfield import WindField

TARGET = (20.0, 10.0)


# ---------------------------------------------------------------------------
# sinc and its inverse
# ---------------------------------------------------------------------------

def sinc(a):
    """sin(a) / a, with sinc(0) = 1."""
    return np.sinc(np.asarray(a, float) / np.pi)


# sinc falls monotonically from 1 to 0 over [0, pi], so a table inverts it. A
# lookup table is also what a microcontroller would use.
_A = np.linspace(0.0, np.pi, 4001)
_S = sinc(_A)


def sinc_inv(r):
    """The alpha in [0, pi] with sinc(alpha) = r."""
    return float(np.interp(np.clip(r, 0.0, 1.0), _S[::-1], _A[::-1]))


# ---------------------------------------------------------------------------
# The sweep correction (the out-and-back fix is guidance.OutAndBackGuidance)
# ---------------------------------------------------------------------------

class SincWeaveGuidance(G.WeaveGuidance):
    """The weave with alpha = sinc^-1(r): the sweep's average closing rate is
    the one the law wants, so r is conserved by the swinging vehicle. No orbit:
    sweeps approaching 180 degrees each way make no net progress. Holds r as
    the proof says; does not land better (see module docstring)."""

    def __init__(self, params, gate=G.GATE):
        super().__init__(params)
        self.gate = gate

    def command(self, state, target_xy, wind_vec, height):
        d, bearing, budget, r = G.gated_ratio(state, target_xy, wind_vec, height,
                                              self.p, self.gate)
        if budget <= 1e-9:
            return 0.0, 0.0, d, budget
        alpha = sinc_inv(r)
        err = G._wrap(state[2] - bearing)
        if self.side > 0 and err > alpha:
            self.side = -1.0
        elif self.side < 0 and err < -alpha:
            self.side = 1.0
        # Turn toward side*alpha measured FROM THE BEARING, without wrapping,
        # so the sweep passes through the bearing even when alpha > 90 deg.
        turn = np.sign(self.side * alpha - err)
        return float(turn), float(alpha), float(d), float(budget)


# ---------------------------------------------------------------------------
# Check 1: the ideal law conserves r and lands exactly
# ---------------------------------------------------------------------------

def fly_ideal(d0, height, params, dt):
    """Hold heading at exactly bearing + arccos(d/budget), no turn limit, still
    air. Returns (miss, r history, swept angle phi, distance history, path)."""
    v_h, v_z = params["v_h"], params["v_z"]
    x, y, z = 0.0, 0.0, height
    tx, ty = d0, 0.0
    rs, phis, ds, path = [], [], [], [(x, y)]
    phi = 0.0
    prev = np.arctan2(y - ty, x - tx)
    while z > 1e-12:
        step = min(dt, z / v_z)
        B = v_h * z / v_z
        d = np.hypot(tx - x, ty - y)
        r = d / B
        rs.append(r)
        ds.append(d)
        phis.append(phi)
        th = np.arctan2(ty - y, tx - x) + np.arccos(min(r, 1.0))
        x += v_h * np.cos(th) * step
        y += v_h * np.sin(th) * step
        z -= v_z * step
        path.append((x, y))
        ang = np.arctan2(y - ty, x - tx)
        phi += abs(G._wrap(ang - prev))
        prev = ang
    return (np.hypot(x - tx, y - ty), np.array(rs), np.array(phis), np.array(ds),
            np.array(path))


def check_conservation(params, d0=60.0, height=40.0):
    """r stays constant, miss falls with the step size, and ln d falls linearly
    with the swept angle at slope -cot(alpha) -- the logarithmic spiral."""
    print("\n  CHECK 1  the ideal law conserves d/budget  (d0 = %.0f m, release %.0f m)"
          % (d0, height))
    r0 = d0 / (params["v_h"] * height / params["v_z"])
    alpha = np.arccos(r0)
    print("  r0 = %.4f, so alpha = %.2f deg for the whole flight" % (r0, np.degrees(alpha)))
    print("    step dt      miss          r drift (max |r - r0|, first 95% of flight)")
    for dt in (0.1, 0.01, 0.001):
        miss, rs, phis, ds, _ = fly_ideal(d0, height, params, dt)
        n = int(0.95 * len(rs))
        print("    %-9g  %9.2e m     %.2e" % (dt, miss, np.max(np.abs(rs[:n] - r0))))
    # Spiral test on the finest run: fit ln d against phi.
    n = int(0.95 * len(rs))
    slope = np.polyfit(phis[:n], np.log(ds[:n]), 1)[0]
    print("    ln d against swept angle: slope %.5f, spiral predicts -cot(alpha) = %.5f"
          % (slope, -1.0 / np.tan(alpha)))


# ---------------------------------------------------------------------------
# Check 2: the implemented weave drifts exactly as dr/ds = sinc - cos predicts
# ---------------------------------------------------------------------------

def fly(ctrl, target, height, params, th0=0.0, dt=0.01):
    """Fly a controller in still air with perfect sensors. Returns
    (miss, array of (budget, d, alpha, x, y))."""
    v_h, v_z, R = params["v_h"], params["v_z"], params["R"]
    om = v_h / R
    x = y = 0.0
    th, z = th0, height
    rec = []
    while z > 1e-9:
        turn, alpha, d, B = ctrl.command((x, y, th), target, (0.0, 0.0), z)
        rec.append((B, d, alpha, x, y))
        th += turn * om * dt
        x += v_h * np.cos(th) * dt
        y += v_h * np.sin(th) * dt
        z -= v_z * dt
    return float(np.hypot(x - target[0], y - target[1])), np.array(rec)


def drift_ode(r0, B0, B1):
    """Integrate dr/d(ln B) = sinc(arccos r) - r from B0 down to B1, stopping
    if r reaches the orbit threshold cos(70 deg)."""
    cmax = np.cos(np.radians(70.0))
    stop = lambda s, y: y[0] - cmax
    stop.terminal = True
    return solve_ivp(lambda s, y: [sinc(np.arccos(np.clip(y[0], -1, 1))) - y[0]],
                     (np.log(B0), np.log(B1)), [r0], dense_output=True,
                     max_step=0.005, events=stop, rtol=1e-9, atol=1e-11)


def check_drift(params, height=200.0, r0s=(0.9, 0.75, 0.6)):
    """Far from the target (d many turn radii), compare the weave's r against
    the drift equation -- a test that can fail, since the equation knows
    nothing of the simulator -- and confirm the sinc law holds r instead."""
    print("\n  CHECK 2  the weave's drift against dr/d(ln budget) = sinc(alpha) - cos(alpha)")
    B0 = params["v_h"] * height / params["v_z"]
    worst = worst_sinc = 0.0
    for r0 in r0s:
        _, rec = fly(G.WeaveGuidance(params), (r0 * B0, 0.0), height, params)
        _, rec_s = fly(SincWeaveGuidance(params, gate=0.0), (r0 * B0, 0.0), height, params)
        B, d = rec[:, 0], rec[:, 1]
        Bs, ds = rec_s[:, 0], rec_s[:, 1]
        sol = drift_ode(r0, B0, B[-1] + 1e-6)
        cells = []
        for frac in (0.9, 0.7, 0.5, 0.3):
            i = int(np.argmin(np.abs(B - frac * B0)))
            j = int(np.argmin(np.abs(Bs - frac * B0)))
            worst_sinc = max(worst_sinc, abs(ds[j] / Bs[j] - r0))
            if np.log(frac * B0) >= sol.t[-1]:
                pred = sol.sol(np.log(frac * B0))[0]
                worst = max(worst, abs(d[i] / B[i] - pred))
                cells.append("%3.0f%%: %.3f / %.3f" % (100 * frac, d[i] / B[i], pred))
            else:
                cells.append("%3.0f%%: %.3f / orbit" % (100 * frac, d[i] / B[i]))
        print("    r0 %.2f   budget left -> r simulated / predicted   %s"
              % (r0, "   ".join(cells)))
    print("    largest disagreement before the orbit: %.4f" % worst)
    print("    sinc weave, same starts: largest |r - r0| down to 30%% of the budget: %.4f"
          % worst_sinc)
    return worst


# ---------------------------------------------------------------------------
# Check 3: deterministic miss, still air, perfect sensors
# ---------------------------------------------------------------------------

def still_air_cases(params, n=120, seed=1):
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(n):
        tx, ty = rng.uniform(10, 90), rng.uniform(-60, 60)
        h, th0 = rng.uniform(20, 60), rng.uniform(-np.pi, np.pi)
        if np.hypot(tx, ty) < 0.9 * params["v_h"] * h / params["v_z"]:
            out.append((tx, ty, h, th0))
    return out


def check_still_air(params):
    """With no wind and perfect sensors any miss is the guidance law's own."""
    cases = still_air_cases(params)
    print("\n  CHECK 3  still air, perfect sensors, %d random releases" % len(cases))
    for name, mk in (("original weave", lambda: G.WeaveGuidance(params)),
                     ("sinc weave", lambda: SincWeaveGuidance(params)),
                     ("out-and-back weave", lambda: G.OutAndBackGuidance(params))):
        m = np.array([fly(mk(), (tx, ty), h, params, th0=th0, dt=0.02)[0]
                      for tx, ty, h, th0 in cases])
        print("    %-20s median %.2f m   mean %.2f m   90th %.2f m   miss > 1 m: %d of %d"
              % (name, np.median(m), m.mean(), np.percentile(m, 90), np.sum(m > 1), len(m)))


# ---------------------------------------------------------------------------
# The comparison that matters: noisy drops, the montecarlo.py protocol
# ---------------------------------------------------------------------------

LAWS = ("weave", "sinc", "orbit_gate", "out_nogate", "outback", "mpc")
# Extra runs: the out-and-back weave on the compass-free circle filter, and the
# two weaves on the EKF with its bias guard off, to count the lock-ins.
EXTRA = ("outback_gps", "weave_rawekf", "outback_rawekf")
NAMES = {"weave": "original weave", "sinc": "sinc weave",
         "orbit_gate": "gate, orbit kept", "out_nogate": "out-and-back, no gate",
         "outback": "out-and-back weave", "mpc": "MPC",
         "outback_gps": "out-and-back, GPS only", "weave_rawekf": "original weave",
         "outback_rawekf": "out-and-back weave"}


def _draws(n=150, seed=0):
    """The montecarlo.py conditions, in the same order, so for seed 0 row i
    is montecarlo.py's drop i."""
    rng = np.random.default_rng(seed)
    out = []
    for i in range(n):
        W = rng.uniform(0.0, 3.2)
        d = rng.uniform(0.0, 2 * np.pi)
        out.append((i, (W * np.cos(d), W * np.sin(d)), rng.uniform(20.0, 60.0),
                    rng.uniform(-12.0, 12.0), W, d))
    return out


def _controller(law, p):
    law = law.replace("_rawekf", "").replace("_gps", "")
    return {"weave": lambda: G.WeaveGuidance(p),
            "sinc": lambda: SincWeaveGuidance(p),
            "orbit_gate": lambda: G.OutAndBackGuidance(p, excess="orbit"),
            "out_nogate": lambda: G.OutAndBackGuidance(p, gate=0.0),
            "outback": lambda: G.OutAndBackGuidance(p),
            "mpc": lambda: OC.MPCGuidance(p, dt_sim=0.05)}[law]()


def _estimator(law, gusty, p):
    """Every law flies ekf.WindEKF, whose compass-bias estimate is held within
    +/-45 degrees. *_rawekf turns that guard off, to count the lock-ins it
    prevents; *_gps flies the compass-free circle filter instead."""
    if law.endswith("_gps"):
        from circlefit import CircleWindFilter
        return CircleWindFilter(va0=p["v_h"])
    if law.endswith("_rawekf"):
        return K.WindEKF(va0=p["v_h"], bias_limit=None)
    return K.WindEKF(va0=p["v_h"])


def _drop(args):
    (i, wind, height, bias, W, d), law, gusty, seed = args
    p = make_params()
    f = _estimator(law, gusty, p)
    sd = 1000 * seed + i
    kw = {}
    if gusty:
        kw["wind_true_fn"] = WindField(w_ref=W, dir_deg=np.degrees(d),
                                       gust_sigma=0.25 * W + 0.15, seed=sd + 1)
    t0 = time.process_time()
    r = S.simulate(TARGET, wind, p, height0=height, dt=0.05, wind_estimator=f,
                   controller=_controller(law, p), heading_bias_deg=bias, seed=sd,
                   **kw)
    cpu = (time.process_time() - t0) / max(len(r["track"]), 1)
    return i, r["miss"], cpu


def _boot_ci(a, reps=20000, seed=0):
    rng = np.random.default_rng(seed)
    meds = np.median(rng.choice(a, size=(reps, len(a)), replace=True), axis=1)
    return np.percentile(meds, 2.5), np.percentile(meds, 97.5)


def compare(n=150, workers=None, cache="_spiral_compare.npz"):
    """Every law on identical conditions, steady and gusty, on two seed sets.

    Seed set 0 is montecarlo.py's own conditions, and is where the gate size and
    the out-and-back threshold were chosen. Seed set 1 is fresh: nothing was
    tuned on it, so it is the honest test. The cache is filled in run by run,
    so adding a law does not re-fly the slow MPC."""
    R = {}
    if cache and os.path.exists(cache):
        R = np.load(cache, allow_pickle=True)["R"].item()
    todo = [(seed, gusty, law) for seed in (0, 1) for gusty in (False, True)
            for law in LAWS + EXTRA if (seed, gusty, law) not in R]
    if todo:
        from multiprocessing import Pool
        if workers is None:
            workers = max((os.cpu_count() or 2) - 2, 1)
        t0 = time.time()
        with Pool(workers) as pool:
            for seed, gusty, law in todo:
                out = pool.map(_drop, [(dr, law, gusty, seed) for dr in _draws(n, seed)],
                               chunksize=2)
                out.sort()
                R[(seed, gusty, law)] = {"miss": np.array([o[1] for o in out]),
                                         "cpu": np.array([o[2] for o in out])}
                print("  seed set %d, %s, %s done (%.0fs)" % (
                    seed, "gusty" if gusty else "steady", NAMES[law], time.time() - t0),
                    flush=True)
                if cache:
                    np.savez(cache, R=np.array(R, dtype=object))
    else:
        print("\n  loaded cached comparison")
    _report(R, n)
    return R


def _report(R, n):
    for seed in (0, 1):
        for gusty in (False, True):
            print("\n  %s, seed set %d%s, N=%d"
                  % ("SHEARED + GUSTING" if gusty else "STEADY WIND",
                     seed, " (tuned here)" if seed == 0 else " (fresh)", n))
            print("    %-24s %-21s %-6s %-6s %s" % ("law", "median (95% CI)", "mean", "90th", "<=5m"))
            for law in LAWS:
                a = R[(seed, gusty, law)]["miss"]
                lo, hi = _boot_ci(a)
                print("    %-24s %5.2f (%4.2f-%4.2f)    %5.2f  %5.2f  %3.0f%%"
                      % (NAMES[law], np.median(a), lo, hi, a.mean(), np.percentile(a, 90),
                         100 * np.mean(a <= 5)))
            w, o, m = (R[(seed, gusty, k)]["miss"] for k in ("weave", "outback", "mpc"))
            print("    paired: out-and-back closer than original weave in %d/%d (median change %+.2f m),"
                  " than MPC in %d/%d (%+.2f m)"
                  % (np.sum(o < w), n, np.median(o - w), np.sum(o < m), n, np.median(o - m)))
    cpu = {law: np.median(R[(0, False, law)]["cpu"]) for law in ("weave", "outback", "mpc")}
    print("\n  guidance + simulation cost per 0.05 s step (median, Python):  "
          + "   ".join("%s %.2f ms" % (NAMES[l], 1e3 * cpu[l]) for l in cpu))

    print("\n  COMPASS-FREE: the out-and-back weave flown on circlefit.CircleWindFilter")
    print("    %-34s %-7s %-6s %-6s %-6s   EKF median, same drops" % ("", "median", "mean", "90th", "<=5m"))
    for seed in (0, 1):
        for gusty in (False, True):
            a = R[(seed, gusty, "outback_gps")]["miss"]
            e = R[(seed, gusty, "outback")]["miss"]
            print("    seed set %d, %-22s %5.2f   %5.2f  %5.2f  %3.0f%%    %5.2f"
                  % (seed, "gusty" if gusty else "steady", np.median(a), a.mean(),
                     np.percentile(a, 90), 100 * np.mean(a <= 5), np.median(e)))

    print("\n  LOCK-IN: gusty drops missing by more than 50 m, EKF without the bias guard and with it")
    for seed in (0, 1):
        for law in ("weave", "outback"):
            raw = R[(seed, True, law + "_rawekf")]["miss"]
            grd = R[(seed, True, law)]["miss"]
            print("    seed set %d, %-20s unguarded %d of %d   guarded %d of %d"
                  % (seed, NAMES[law], np.sum(raw > 50), n, np.sum(grd > 50), n))
    for seed in (0, 1):
        for law in ("weave", "outback"):
            grd = R[(seed, False, law)]["miss"]
            raw = R[(seed, False, law + "_rawekf")]["miss"]
            print("    steady wind, seed set %d, %-20s drops whose miss the guard changes: %d of %d"
                  % (seed, NAMES[law], np.sum(np.abs(raw - grd) > 1e-9), n))


# ---------------------------------------------------------------------------
# Figure
# ---------------------------------------------------------------------------

def figure(params, R, path_out="../figures/spiral.png"):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import NullFormatter

    INK, INK2, INK3, LINE = "#0b0b0b", "#52514e", "#8a8984", "#e4e3df"
    S1, S2, S3 = "#2a78d6", "#eb6834", "#1baf7a"      # blue, orange, aqua

    fig, ax = plt.subplots(1, 3, figsize=(16.0, 5.6), dpi=170)
    fig.patch.set_facecolor("white")

    # (a) one release, three laws
    height, tgt = 60.0, (40.0, 0.0)
    m_i, _, _, _, path_i = fly_ideal(tgt[0], height, params, 0.01)
    m_w, rec_w = fly(G.WeaveGuidance(params), tgt, height, params)
    m_o, rec_o = fly(G.OutAndBackGuidance(params), tgt, height, params)
    a = ax[0]
    a.plot(path_i[:, 0], path_i[:, 1], color=S3, lw=2.0,
           label="ideal law, no turn limit: log spiral, miss %.2f m" % m_i)
    a.plot(rec_w[:, 3], rec_w[:, 4], color=S2, lw=1.3,
           label="original weave: drifts into the orbit, miss %.1f m" % m_w)
    a.plot(rec_o[:, 3], rec_o[:, 4], color=S1, lw=1.3,
           label="out-and-back weave, miss %.2f m" % m_o)
    a.plot(0, 0, "o", color=INK, ms=5, zorder=5)
    a.plot(*tgt, "x", color=INK, ms=10, mew=2.2, zorder=5)
    a.annotate("release", (0, 0), xytext=(-6, 8), textcoords="offset points",
               fontsize=8, color=INK2, ha="right")
    a.annotate("target", tgt, xytext=(14, 16), textcoords="offset points",
               fontsize=8, color=INK2)
    a.set_aspect("equal", adjustable="datalim")
    a.set_xlabel("east  (m)", fontsize=9, color=INK2)
    a.set_ylabel("north  (m)", fontsize=9, color=INK2)
    a.set_title("One release (%.0f m up, %.0f m away), still air"
                % (height, tgt[0]), fontsize=10.5, color=INK, weight="600", loc="left")
    a.legend(fontsize=7.6, loc="upper center", bbox_to_anchor=(0.5, -0.13),
             frameon=False)

    # (b) the drift equation against the simulator
    a = ax[1]
    v_h, v_z = params["v_h"], params["v_z"]
    h2 = 200.0
    B0 = v_h * h2 / v_z
    for r0 in (0.9, 0.75, 0.6):
        _, rec = fly(G.WeaveGuidance(params), (r0 * B0, 0.0), h2, params)
        B, d = rec[:, 0], rec[:, 1]
        keep = B > 0.12 * B0
        a.plot(B[keep][::250] / B0, (d / B)[keep][::250], "o", color=S2, ms=4.5,
               mfc="white", mew=1.2, zorder=3)
        sol = drift_ode(r0, B0, 0.12 * B0)
        ss = np.linspace(np.log(B0), sol.t[-1], 200)
        a.plot(np.exp(ss) / B0, sol.sol(ss)[0], color=INK, lw=1.4, zorder=2)
        _, rec = fly(SincWeaveGuidance(params, gate=0.0), (r0 * B0, 0.0), h2, params)
        B, d = rec[:, 0], rec[:, 1]
        keep = B > 0.12 * B0
        a.plot(B[keep] / B0, (d / B)[keep], color=S1, lw=1.3, zorder=2)
    c70 = np.cos(np.radians(70))
    a.axhline(c70, color=INK3, lw=0.9, ls=(0, (4, 3)), zorder=0)
    a.annotate("below this the repo weave orbits", (0.95, c70), xytext=(0, -11),
               textcoords="offset points", fontsize=7.8, color=INK3)
    a.set_xscale("log")
    a.set_xlim(1.0, 0.12)
    a.set_ylim(0.2, 1.0)
    a.xaxis.set_minor_formatter(NullFormatter())
    a.set_xticks([1.0, 0.5, 0.25, 0.12])
    a.set_xticklabels(["100%", "50%", "25%", "12%"])
    a.set_xlabel("budget left  (share of the budget at release, log scale)",
                 fontsize=9, color=INK2)
    a.set_ylabel("r  =  distance ÷ budget", fontsize=9, color=INK2)
    a.set_title("The drift, predicted and flown  (three starting ratios)",
                fontsize=10.5, color=INK, weight="600", loc="left")
    a.legend(handles=[plt.Line2D([], [], color=S2, marker="o", ls="", mfc="white", ms=5,
                                 label="original weave, simulated"),
                      plt.Line2D([], [], color=INK, lw=1.4,
                                 label="dr/d(ln B) = sinc α − cos α, integrated"),
                      plt.Line2D([], [], color=S1, lw=1.3,
                                 label="sinc weave: r held, as proved")],
             fontsize=7.8, loc="upper center", bbox_to_anchor=(0.5, -0.13), frameon=False)

    # (c) the payoff, both seed sets pooled
    a = ax[2]
    for law, col, lw in (("weave", S2, 1.6), ("mpc", S3, 1.6), ("outback", S1, 2.0)):
        m = np.sort(np.concatenate([R[(s, False, law)]["miss"] for s in (0, 1)]))
        yv = np.arange(1, len(m) + 1) / len(m)
        a.step(m, yv, where="post", color=col, lw=lw,
               label="%s, median %.2f m" % (NAMES[law], np.median(m)))
        a.plot(np.median(m), 0.5, "o", color=col, ms=5, zorder=4)
    a.axhline(0.5, color=LINE, lw=1.0, zorder=0)
    a.set_xscale("log")
    a.set_xlim(0.05, 40)
    a.set_ylim(0, 1)
    a.set_xlabel("miss distance  (m, log scale)", fontsize=9, color=INK2)
    a.set_ylabel("share of drops landing this close or closer", fontsize=9, color=INK2)
    a.set_title("%d drops, steady wind, wind estimated by the EKF"
                % (2 * len(R[(0, False, "weave")]["miss"])), fontsize=10.5, color=INK,
                weight="600", loc="left")
    a.legend(fontsize=7.8, loc="upper center", bbox_to_anchor=(0.5, -0.13),
             frameon=False, title="same conditions for every law · dot = median",
             title_fontsize=7.6)

    for a in ax:
        a.grid(True, which="major", color=LINE, lw=0.6)
        for sp in a.spines.values():
            sp.set_color(LINE)
        a.tick_params(colors=INK3, labelsize=8, which="both")
    fig.suptitle("The weave law holds a ratio constant. The flown weave drifts into an orbit "
                 "it cannot leave cleanly; replacing the orbit fixes it.",
                 fontsize=12.5, color=INK, weight="600", x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(path_out, facecolor="white", bbox_inches="tight")
    print("\n  wrote", path_out)


if __name__ == "__main__":
    p = make_params()
    check_conservation(p)
    check_drift(p)
    check_still_air(p)
    if len(sys.argv) > 1 and sys.argv[1] == "quick":
        sys.exit()
    os.makedirs("../figures", exist_ok=True)
    R = compare()
    figure(p, R)
