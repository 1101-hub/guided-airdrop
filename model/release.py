"""
Where should the aircraft let go? -- release-point optimisation from the
reachable set.

The guidance (weave, MPC) already cancels wind DRIFT: it shifts the aim point
upwind by wind*t and flies there, so a guided parafoil lands on target from any
release point the target is reachable from. What the guidance cannot create is
MARGIN. If the target sits near the downwind edge of the reachable set, there is
almost no spare room, and any wind the filter has not yet pinned down pushes the
target clean out of reach -- a hard miss no controller recovers from.

The reachable set (parafoil.reachable_set) is a circle:

    radius  V * t                 (how far it can fly through the air)
    centre  wind * t  downwind     (how far the air carries it)        t = h / sink

So the margin for a target at position T (relative to the release point) is

    margin(T) = V*t - | T - wind*t |

and it is largest when T sits at the centre of the circle, i.e. when the target
is wind*t downwind of the release. Turned around: release UPWIND of the target
by exactly the drift wind*t, and the target lands dead centre with the full V*t
of margin in every direction. This is the classic computed air-release point.

With the wind only known approximately, the right release is the one whose
WORST-CASE margin over the plausible winds is largest -- which is the centre of
the smallest circle enclosing the drift vectors {wind_i * t}. This module
computes both, and flies a Monte-Carlo drop set to show the failure tail the
release point removes.
"""

import numpy as np
from scipy.optimize import minimize

import parafoil as PF


def time_aloft(height, params):
    return height / params["v_z"]


def margin(offset, target, wind, height, params):
    """Reachability margin (m, positive = inside) for releasing at
    `offset` relative to the target, i.e. release position = target + offset."""
    t = time_aloft(height, params)
    V = params["v_h"]
    # Target relative to the release point is -offset; reachable centre is
    # wind*t downwind of the release.
    T = -np.asarray(offset, float)
    centre = np.asarray(wind, float) * t
    return V * t - np.linalg.norm(T - centre)


def optimal_release(target, wind, height, params):
    """Release offset that centres the target in the reachable set.

    Analytic: offset = -wind*t (release upwind by the drift). Margin = V*t.
    Returns (offset, margin).
    """
    t = time_aloft(height, params)
    offset = -np.asarray(wind, float) * t
    return offset, params["v_h"] * t


def robust_release(target, wind_samples, height, params):
    """Release offset whose worst-case margin over `wind_samples` is largest.

    Maximising the minimum of  V*t - |offset + wind_i*t|  is the same as
    minimising  max_i |offset + wind_i*t| -- the Chebyshev (smallest-enclosing-
    circle) centre of the drift points {wind_i*t}. We solve the min-max directly.
    Returns (offset, worst_margin).
    """
    t = time_aloft(height, params)
    pts = np.asarray(wind_samples, float) * t          # drift vectors
    V = params["v_h"]

    def worst(c):                                      # max distance to a point
        return np.max(np.linalg.norm(pts + c, axis=1))

    c0 = -pts.mean(axis=0)
    res = minimize(worst, c0, method="Nelder-Mead",
                   options={"xatol": 1e-3, "fatol": 1e-3})
    offset = res.x
    return offset, V * t - res.fun


# ---------------------------------------------------------------------------
# Monte-Carlo: does a good release point actually reduce misses?
# ---------------------------------------------------------------------------

def symmetric_wind(w_nom=(2.8, 0.0), sigma=0.8):
    """Wind error that is zero-mean and the same in every direction."""
    w = np.asarray(w_nom, float)
    return lambda rng: w + rng.normal(0.0, sigma, 2)


def gusting_wind(w_dir_deg=0.0, calm=1.8, gust_lo=3.4, gust_hi=4.6,
                 p_gust=0.3, spread_deg=10.0):
    """Skewed, one-sided uncertainty: most days a light breeze near `calm`, but
    with probability p_gust a strong gust in [gust_lo, gust_hi]. The MEAN sits
    down near the calm value, far from the middle of the range -- so CARP, which
    centres on the mean, under-hedges and the target falls off the downwind edge
    on gust days, while the robust min-max centres to cover the whole range."""
    d0 = np.radians(w_dir_deg)

    def sampler(rng):
        if rng.random() < p_gust:
            s = rng.uniform(gust_lo, gust_hi)
        else:
            s = abs(rng.normal(calm, 0.3))
        d = d0 + np.radians(rng.normal(0.0, spread_deg))
        return np.array([s * np.cos(d), s * np.sin(d)])
    return sampler


def monte_carlo(params, wind_sampler=None, height=28.0, n=200, seed=0,
                fail_m=5.0, label="", use_ekf=True):
    """Fly n drops under an uncertain wind from three release strategies.

    naive   release directly over the target (offset 0)
    carp    release upwind by the MEAN drift (analytic optimum for that mean)
    robust  release at the Chebyshev centre of the sampled drifts (min-max)

    use_ekf=True  flies the ordinary weave + EKF guidance, which estimates and
                  cancels the bulk wind in flight, so only the release point
                  changes between strategies.
    use_ekf=False flies OPEN-LOOP on the forecast each strategy planned for
                  (its own assumed wind, no in-flight estimation) -- this is
                  where covering the whole wind range (robust) can beat centring
                  on the mean (CARP), because now the forecast error is the full
                  wind deviation, not what the filter has left to correct.

    Reports median miss and the fraction of drops missing by more than fail_m.
    """
    import sim as S
    import ekf as K

    if wind_sampler is None:
        wind_sampler = symmetric_wind()
    rng = np.random.default_rng(seed)
    t = time_aloft(height, params)
    target = np.array([15.0, 0.0])

    # Characterise the wind from a sample set: its mean (for CARP) and the full
    # cloud (for the robust min-max).
    samples = np.array([wind_sampler(rng) for _ in range(80)])
    w_mean = samples.mean(axis=0)
    off_naive = np.zeros(2)
    off_carp, m_carp = optimal_release(target, w_mean, height, params)
    off_robust, m_rob = robust_release(target, samples, height, params)

    out = {k: [] for k in ("naive", "carp", "robust")}
    for i in range(n):
        w_true = wind_sampler(rng)
        sd = int(seed * 7919 + i)
        for name, off in (("naive", off_naive), ("carp", off_carp),
                          ("robust", off_robust)):
            sim_target = -off                            # target relative to release
            if use_ekf:
                f = K.WindEKF(va0=params["v_h"])
                r = S.simulate(tuple(sim_target), tuple(w_true), params,
                               height0=height, wind_estimator=f,
                               heading_bias_deg=rng.uniform(-12, 12), seed=sd)
            else:
                w_plan = -off / t                        # wind this release assumes
                r = S.simulate(tuple(sim_target), tuple(w_true), params,
                               height0=height, wind_assumed=tuple(w_plan),
                               heading_bias_deg=rng.uniform(-12, 12), seed=sd)
            out[name].append(r["miss"])

    print("  %s  mean wind %.1f m/s, height %.0f m, V*t = %.0f m, EKF %s"
          % (label, np.hypot(*w_mean), height, params["v_h"] * t,
             "on" if use_ekf else "OFF"))
    print("  carp margin %.0f m   robust worst-case margin %.0f m" % (m_carp, m_rob))
    for name in ("naive", "carp", "robust"):
        a = np.array(out[name])
        print("    %-7s  median %5.2f m   mean %5.2f m   90th %5.2f m   "
              "miss>%.0fm %3.0f%%"
              % (name, np.median(a), a.mean(), np.percentile(a, 90),
                 fail_m, 100 * np.mean(a > fail_m)))
    return out


def _figure(params, w_nom=(2.8, 0.0), height=28.0):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = time_aloft(height, params)
    target = np.array([15.0, 0.0])
    off_carp, _ = optimal_release(target, w_nom, height, params)

    fig, ax = plt.subplots(figsize=(6.6, 6.0), dpi=170)
    for off, col, lab in ((np.zeros(2), "#F0407A", "release over target"),
                          (off_carp, "#1C6B7C", "release upwind by drift (CARP)")):
        release = target + off
        centre = release + np.asarray(w_nom) * t
        ang = np.linspace(0, 2 * np.pi, 200)
        circ = centre[:, None] + params["v_h"] * t * np.stack([np.cos(ang),
                                                               np.sin(ang)])
        ax.plot(circ[0], circ[1], color=col, lw=1.6, label=lab)
        ax.plot(*release, "o", color=col, ms=7)
        ax.annotate("  release", release, color=col, fontsize=8)
    ax.plot(*target, "kx", ms=12, mew=2.5)
    ax.annotate("  target", target, fontsize=9)
    ax.arrow(target[0], target[1] + 8, w_nom[0] * 3, w_nom[1] * 3,
             head_width=1.5, color="#46545C")
    ax.annotate("wind", (target[0] + w_nom[0] * 3, target[1] + 8 + w_nom[1] * 3),
                color="#46545C", fontsize=8)
    ax.set_aspect("equal")
    ax.set_xlabel("east (m)")
    ax.set_ylabel("north (m)")
    ax.set_title("Release point sets the margin, not the drift", loc="left",
                 fontsize=11)
    ax.legend(fontsize=8, loc="lower right")
    fig.tight_layout()
    out = "../figures/release_point.png"
    fig.savefig(out)
    print("  wrote", out)


if __name__ == "__main__":
    import parafoil as PF
    E, vh, vz = PF.glide_state(1.2, 1.0, 0.80, 0.27)
    R = PF.turn_radius(vh, bank_deg=20.0)
    params = dict(v_h=vh, v_z=vz, R=R)
    print("SYMMETRIC wind error, EKF on -- CARP (centre on the mean) is best:")
    monte_carlo(params, symmetric_wind(), label="symmetric")
    print("\nSKEWED gusts, EKF on -- the filter cancels bulk wind, so CARP still wins:")
    monte_carlo(params, gusting_wind(), label="gusting ")
    print("\nSKEWED gusts, OPEN-LOOP on a forecast (no EKF) -- robust min-max earns it:")
    monte_carlo(params, gusting_wind(), label="gusting ", use_ekf=False)
    _figure(params)
