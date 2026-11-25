"""
Design and trajectory, optimised together.

design.py argues from physics that the best wing loading is "the lightest one
that still penetrates the wind you expect, with margin" -- because accuracy is
floored by the turn radius, which grows with loading (R ~ W^2), while
penetration needs enough airspeed, which grows with loading too. That is a
closed-form argument. This module checks it the hard way: it OPTIMISES the
design against the simulator, letting the trajectories actually flown decide
which design is best.

The cost of a design
--------------------
A design is a wing loading and a bank angle (bank sets the turn radius for a
given speed). Its cost is what you care about on a BAD day, over the winds you
expect to meet:

    J(loading, bank) = 90th-percentile miss over a wind distribution  (accuracy)
                     + w_land * excess touchdown speed                 (soft landing)

The 90th percentile, not the median, is deliberate. A too-light design nails the
many calm days but is blown away on the windy ones it cannot penetrate -- and the
median simply does not see that tail, so optimising the median just chases the
lightest, tiniest-turn-radius design and ignores the failures. The 90th
percentile is the bad-day miss, so it punishes BOTH failure modes: blown away
when too light, and the turn-radius accuracy floor when too heavy.

Each evaluation flies a batch of guided descents (weave + EKF) in randomly drawn
winds, so everything the geometry does -- penetration failures when too light,
the turn-radius accuracy floor when too heavy, the energy management in between
-- is already in the number. Then we search the 2-D design space.

The result to look for
----------------------
A U-shaped cost in loading: too light is blown away (huge miss), too heavy both
lands hard and cannot correct inside its own turning circle. The minimum should
land just heavy enough to beat the expected wind -- the same answer design.py
gets from W^2, but now earned by simulation rather than asserted.
"""

import numpy as np

import parafoil as PF
import sim as S
import ekf as K

CL, CD = 0.80, 0.27
TARGET = (18.0, 8.0)


def wind_sampler(w_scale=1.6, w_max=4.2):
    """Expected wind environment: speed from a half-normal (mostly light, a
    long tail of strong days), direction uniform."""
    def sampler(rng):
        s = min(abs(rng.normal(0.0, w_scale)) + 0.3, w_max)
        d = rng.uniform(0, 2 * np.pi)
        return np.array([s * np.cos(d), s * np.sin(d)]), s
    return sampler


def design_point(loading, bank):
    """Steady-state numbers for one design."""
    E, vh, vz = PF.glide_state(loading, 1.0, CL, CD)
    R = PF.turn_radius(vh, bank_deg=bank)
    return dict(v_h=vh, v_z=vz, R=R, E=E)


def draw_conditions(sampler, n, height=30.0, seed=7):
    """One fixed batch of drop conditions: (wind vector, wind speed, bias, seed,
    height). Every design is scored on this SAME batch -- common random numbers
    -- so differences between designs are real, not an artefact of which winds
    each happened to draw. Without this the 90th percentile is far too noisy and
    the search picks whichever design got a lucky batch."""
    rng = np.random.default_rng(seed)
    cond = []
    for i in range(n):
        wvec, wspeed = sampler(rng)
        cond.append((wvec, wspeed, rng.uniform(-12, 12), 1000 + i, height))
    return cond


def expected_cost(loading, bank, conditions, w_land=1.2, v_land_ok=3.5, q=90):
    """90th-percentile miss over the fixed condition batch, plus a touchdown-
    speed penalty.

    Touchdown speed is taken as the into-wind ground speed (airspeed minus wind,
    floored at zero) -- the slowest the design can arrive, which is what a
    sensible final approach achieves. Heavier designs fly faster and so land
    harder; the penalty prices that in alongside accuracy.
    """
    d = design_point(loading, bank)
    vh, vz, R = d["v_h"], d["v_z"], d["R"]
    misses, land = [], []
    for wvec, wspeed, bias, sd, height in conditions:
        f = K.WindEKF(va0=vh)
        r = S.simulate(TARGET, tuple(wvec), dict(v_h=vh, v_z=vz, R=R),
                       height0=height, wind_estimator=f,
                       heading_bias_deg=bias, seed=sd)
        misses.append(r["miss"])
        land.append(max(vh - wspeed, 0.0))
    miss = float(np.percentile(misses, q))         # the bad-day miss
    land_pen = w_land * max(float(np.mean(land)) - v_land_ok, 0.0)
    return miss + land_pen, miss, land_pen, vh


def optimize(sampler=None, loadings=None, banks=(15, 20, 25, 30),
             n=60, height=30.0, seed=1):
    """Grid-search the design space on a fixed wind batch, then refine the
    loading at the best bank."""
    if sampler is None:
        sampler = wind_sampler()
    if loadings is None:
        loadings = np.linspace(0.35, 2.4, 12)
    cond = draw_conditions(sampler, n, height=height, seed=seed)

    best = None
    surface = np.full((len(banks), len(loadings)), np.nan)
    for bi, bank in enumerate(banks):
        for li, L in enumerate(loadings):
            J, miss, lp, vh = expected_cost(L, bank, cond)
            surface[bi, li] = J
            if best is None or J < best["J"]:
                best = dict(J=J, loading=L, bank=bank, miss=miss,
                            land_pen=lp, vh=vh)
        print("  bank %2d deg done" % bank, flush=True)

    # Refine the loading around the best, at the best bank (parabola on 3 pts),
    # on the SAME batch so it stays comparable.
    L0, bank = best["loading"], best["bank"]
    step = (loadings[1] - loadings[0]) * 0.6
    trio = np.clip([L0 - step, L0, L0 + step], loadings[0], loadings[-1])
    Js = [expected_cost(L, bank, cond)[0] for L in trio]
    denom = (Js[0] - 2 * Js[1] + Js[2])
    if abs(denom) > 1e-9:
        L_ref = trio[1] - 0.5 * step * (Js[2] - Js[0]) / denom
        L_ref = float(np.clip(L_ref, loadings[0], loadings[-1]))
    else:
        L_ref = L0
    Jr, miss_r, lp_r, vh_r = expected_cost(L_ref, bank, cond)
    return dict(best=best, refined=dict(J=Jr, loading=L_ref, bank=bank,
                miss=miss_r, land_pen=lp_r, vh=vh_r),
                loadings=loadings, banks=banks, surface=surface)


def _report():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    sampler = wind_sampler(w_scale=1.6)
    res = optimize(sampler=sampler)
    b, r = res["best"], res["refined"]
    print("\n  grid optimum   loading %.2f kg/m2  bank %.0f deg   "
          "J %.2f  (90th-pct miss %.2f m, land pen %.2f, airspeed %.2f m/s)"
          % (b["loading"], b["bank"], b["J"], b["miss"], b["land_pen"], b["vh"]))
    print("  refined        loading %.2f kg/m2  bank %.0f deg   "
          "J %.2f  (90th-pct miss %.2f m, airspeed %.2f m/s)"
          % (r["loading"], r["bank"], r["J"], r["miss"], r["vh"]))

    # The W^2-rule recommendation, for comparison: lightest loading whose
    # airspeed beats the distribution's ~90th-percentile wind by 35%.
    rng = np.random.default_rng(0)
    winds = np.array([sampler(rng)[1] for _ in range(2000)])
    w90 = np.percentile(winds, 90)
    rule_L = None
    for L in np.linspace(0.2, 2.4, 300):
        if PF.glide_state(L, 1.0, CL, CD)[1] > 1.35 * w90:
            rule_L = L
            break
    print("  W^2 rule        lightest beating 90th-pct wind (%.1f m/s) by 35%%:"
          "  loading %.2f kg/m2" % (w90, rule_L))

    loadings, banks, surf = res["loadings"], res["banks"], res["surface"]
    fig, ax = plt.subplots(figsize=(7.2, 4.8), dpi=170)
    for bi, bank in enumerate(banks):
        ax.plot(loadings, surf[bi], lw=1.6, label="bank %d deg" % bank)
    ax.axvline(r["loading"], color="#1C6B7C", ls="--", lw=1.2,
               label="co-design optimum")
    if rule_L:
        ax.axvline(rule_L, color="#F0407A", ls=":", lw=1.4, label="W^2 rule")
    ax.set_xlabel("wing loading  (kg / m²)")
    ax.set_ylabel("expected cost  J  (m)")
    ax.set_title("Design cost over the wind distribution", loc="left",
                 fontsize=11)
    ax.legend(fontsize=8)
    ax.set_ylim(0, min(np.nanmax(surf), 25))
    fig.tight_layout()
    out = "../figures/codesign.png"
    fig.savefig(out)
    print("  wrote", out)


if __name__ == "__main__":
    _report()
