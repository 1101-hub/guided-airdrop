"""
How well can the wind be known at all? A closed-form answer.

sensing.py shows numerically that turning makes the wind observable: it builds
an information matrix and reads off its eigenvalues. This module solves the same
problem by hand. The result is a formula for the best accuracy ANY estimator --
the EKF, the circle filter, or anything cleverer -- can reach from a given set
of headings, and it says exactly how much each sensor is worth.

The measurement
---------------
Each GPS reading is

        v_k  =  w  +  V u_k  +  noise          u_k = (cos theta_k, sin theta_k)

wind w, airspeed V, heading theta_k, and GPS noise of sigma per axis. Three
sensor cases, differing in what is unknown:

        compass    heading known exactly                unknowns  w, V
        biased     compass with an unknown fixed bias b  unknowns  w, V, b
        gps-only   no compass: every heading unknown     unknowns  w, V, theta_1..theta_N

The bound
---------
The Cramer-Rao bound: no unbiased estimator can have a covariance smaller than
the inverse of the Fisher information, which for Gaussian noise is

        F  =  (1 / sigma^2) * sum over readings of  J_k^T J_k

with J_k the derivative of the reading with respect to the unknowns. Only the
wind is wanted, so the other unknowns are eliminated with the Schur complement:
the wind block of F^-1 is the inverse of  F_ww - F_wo F_oo^-1 F_ow.

Two averages of the headings carry everything:

        m  =  mean of u_k                (the mean heading vector, length rho)
        C  =  mean of u_k u_k^T - m m^T  (how the heading vectors scatter)

rho is 1 on a straight line and 0 on a full circle: it measures how much the
vehicle has NOT turned.

compass.  J_k = [ I  u_k ].  Summing:  F = (N/sigma^2) [[I, m], [m^T, 1]].
Eliminating V:

        Cov(w)  >=  (sigma^2 / N) (I - m m^T)^-1

Along the mean heading that is sigma^2 / (N (1 - rho^2)); across it, sigma^2 / N.
On a straight line (rho = 1) the along-track variance is infinite: a headwind
and a slow airspeed give the same reading, as the explainer says in words.

biased.  J_k = [ I  u_k  V u_k_perp ], u_perp the heading turned 90 degrees.
The extra column adds  -m_perp m_perp^T, and since m and m_perp are at right
angles with the same length, m m^T + m_perp m_perp^T = rho^2 I:

        Cov(w)  >=  sigma^2 / (N (1 - rho^2))  *  I

The bias spreads the along-track weakness to every direction. Knowing the wind
across track needs the heading, and the heading needs the bias.

gps-only.  With theta_k unknown, each reading's sideways component (along
u_k_perp) is spent on estimating theta_k; only the radial component, along u_k,
is left for the wind. Each reading then contributes [u_k; 1][u_k^T 1] and
eliminating V leaves

        Cov(w)  >=  (sigma^2 / N) C^-1

The wind is learned only from how much the heading vectors SPREAD.

A steady sweep
--------------
For headings sweeping evenly over [-alpha, +alpha] (a weave):

        rho  =  sin(alpha) / alpha  =  sinc(alpha)            (spiral.py's sinc again)
        biased   along = across :  sigma^2 / (N (1 - sinc^2 alpha))
        gps-only along          :  sigma^2 / (N ((1 + sinc 2alpha)/2 - sinc^2 alpha))
        gps-only across         :  sigma^2 / (N (1 - sinc 2alpha)/2)

and for narrow sweeps (Taylor-expand sinc):

        biased    variance  ~  3 sigma^2 / (N alpha^2)
        gps-only  variance  ~  45 sigma^2 / (N alpha^4)      along track

Dropping the compass costs a factor 15 / alpha^2 in variance: about 55 at a
30 degree sweep, 1.4 at 180. A narrow weave is nearly useless to a compass-free
filter, which is the bad tail circlefit.py found.

And the lock-in
---------------
On a straight leg rho = 1 and the biased bound is infinite in every direction:
there is a whole family of (wind, airspeed, bias) that fit the readings exactly,
including one with the bias 180 degrees out. A filter that lands on it and then
flies straight never collects the information that would move it off.
spiral.py's _GuardedEKF exists because of this.

Run:
    cd model
    python windbound.py
"""

import numpy as np
from scipy.optimize import least_squares

SIGMA = 0.25          # GPS velocity noise per axis, m/s (as in sim.py)
V_AIR = 4.52          # airspeed at 1.2 kg/m^2, m/s
W_TRUE = np.array([1.6, 0.9])
CASES = ("compass", "biased", "gps")
LABELS = {"compass": "compass, heading known",
          "biased": "compass with unknown bias",
          "gps": "GPS only, no compass"}


# ---------------------------------------------------------------------------
# The bound: closed form, and brute force to check the algebra
# ---------------------------------------------------------------------------

def bound(headings, case, sigma=SIGMA):
    """Closed-form lower bound on the 2x2 covariance of the wind estimate."""
    th = np.asarray(headings, float)
    u = np.column_stack([np.cos(th), np.sin(th)])
    N = len(u)
    m = u.mean(axis=0)
    if case == "compass":
        M = np.eye(2) - np.outer(m, m)
    elif case == "biased":
        M = (1.0 - m @ m) * np.eye(2)
    elif case == "gps":
        M = (u.T @ u) / N - np.outer(m, m)
    else:
        raise ValueError(case)
    return sigma ** 2 / N * np.linalg.inv(M)


def bound_bruteforce(headings, case, V=V_AIR, sigma=SIGMA):
    """The same bound, by building the full Fisher information over every
    unknown and inverting it numerically -- no Schur complement, no algebra."""
    th = np.asarray(headings, float)
    N = len(th)
    c, s = np.cos(th), np.sin(th)
    n_extra = {"compass": 0, "biased": 1, "gps": N}[case]
    J = np.zeros((2 * N, 3 + n_extra))
    J[0::2, 0] = 1.0
    J[1::2, 1] = 1.0
    J[0::2, 2] = c
    J[1::2, 2] = s
    if case == "biased":
        J[0::2, 3] = -V * s
        J[1::2, 3] = V * c
    elif case == "gps":
        k = np.arange(N)
        J[2 * k, 3 + k] = -V * s
        J[2 * k + 1, 3 + k] = V * c
    F = J.T @ J / sigma ** 2
    return np.linalg.inv(F)[:2, :2]


def sweep(alpha, case, N=1, sigma=SIGMA):
    """(along, across) standard deviations for a continuous even sweep over
    [-alpha, alpha], from the closed forms. Mean heading is along x."""
    a = np.asarray(alpha, float)
    sc = np.sinc(a / np.pi)
    sc2 = np.sinc(2 * a / np.pi)
    if case == "compass":
        along, across = 1.0 / (1.0 - sc ** 2), np.ones_like(a)
    elif case == "biased":
        along = across = 1.0 / (1.0 - sc ** 2)
    elif case == "gps":
        along = 1.0 / ((1.0 + sc2) / 2.0 - sc ** 2)
        across = 1.0 / ((1.0 - sc2) / 2.0)
    return sigma * np.sqrt(along / N), sigma * np.sqrt(across / N)


# ---------------------------------------------------------------------------
# Can the bound actually be reached? Maximum-likelihood fits on synthetic data
# ---------------------------------------------------------------------------

def _fit(case, th, v, rng):
    """Maximum-likelihood wind estimate for one batch of readings."""
    u = np.column_stack([np.cos(th), np.sin(th)])
    if case == "compass":
        # Linear in (w, V): ordinary least squares is exactly ML.
        A = np.zeros((2 * len(th), 3))
        A[0::2, 0] = 1.0
        A[1::2, 1] = 1.0
        A[0::2, 2] = u[:, 0]
        A[1::2, 2] = u[:, 1]
        return np.linalg.lstsq(A, v.ravel(), rcond=None)[0][:2]
    if case == "biased":
        def res(q):
            wx, wy, V, b = q
            return (v - np.array([wx, wy])
                    - V * np.column_stack([np.cos(th + b), np.sin(th + b)])).ravel()
        # Started at the truth: this tests local efficiency, which is what the
        # bound is about. Where a filter STARTS is the lock-in question above.
        q0 = np.r_[W_TRUE, V_AIR, 0.0]
        return least_squares(res, q0, method="lm").x[:2]
    # gps-only: the geometric circle fit is ML once each heading is eliminated
    # (the best heading for a reading is the nearest point on the circle).
    A = np.column_stack([2 * v[:, 0], 2 * v[:, 1], np.ones(len(v))])
    a, b, c0 = np.linalg.lstsq(A, (v ** 2).sum(axis=1), rcond=None)[0]
    q0 = np.r_[a, b, np.sqrt(max(c0 + a * a + b * b, 0.1))]
    res = lambda q: np.hypot(v[:, 0] - q[0], v[:, 1] - q[1]) - q[2]
    return least_squares(res, q0, method="lm").x[:2]


def check(alphas_deg=(15, 30, 45, 60, 90, 120, 180), N=200, trials=400, seed=0):
    """For each sweep and sensor case: the closed form, the brute-force
    inverse, and the scatter of an ML estimator over `trials` noisy batches."""
    rng = np.random.default_rng(seed)
    print("\n  CHECK 1  closed form against brute-force inversion of the full Fisher information")
    worst = 0.0
    for a in alphas_deg:
        th = np.linspace(-np.radians(a), np.radians(a), N)
        for case in CASES:
            c1, c2 = bound(th, case), bound_bruteforce(th, case)
            worst = max(worst, np.max(np.abs(c1 - c2) / np.abs(c2).max()))
    print("    largest relative difference over %d sweeps x 3 cases: %.1e"
          % (len(alphas_deg), worst))

    print("\n  CHECK 2  can the bound be reached?  ML fits, N = %d readings, %d batches each"
          % (N, trials))
    print("    sweep     case                          along: bound   ML     ratio   "
          "across: bound   ML     ratio")
    rows = []
    for a in alphas_deg:
        th = np.linspace(-np.radians(a), np.radians(a), N)
        u = np.column_stack([np.cos(th), np.sin(th)])
        clean = W_TRUE + V_AIR * u
        for case in CASES:
            B = bound(th, case)
            est = np.array([_fit(case, th, clean + rng.normal(0, SIGMA, clean.shape), rng)
                            for _ in range(trials)]) - W_TRUE
            sd = est.std(axis=0)
            bd = np.sqrt(np.diag(B))
            rows.append((a, case, bd[0], sd[0], bd[1], sd[1]))
            print("    %3d deg   %-29s %8.3f %7.3f   %5.2f   %12.3f %7.3f   %5.2f"
                  % (a, LABELS[case], bd[0], sd[0], sd[0] / bd[0], bd[1], sd[1], sd[1] / bd[1]))
    return rows


def asymptotes():
    """Small-sweep behaviour: the variance ratio gps-only / biased -> 15/alpha^2."""
    print("\n  CHECK 3  narrow sweeps: along-track variance ratio, GPS-only over biased compass")
    for a in (5, 10, 20, 30, 60, 180):
        r = np.radians(a)
        g = sweep(r, "gps")[0] ** 2
        b = sweep(r, "biased")[0] ** 2
        print("    %3d deg   exact %8.1f    15/alpha^2 %8.1f" % (a, g / b, 15 / r ** 2))


# ---------------------------------------------------------------------------
# Does the bound explain real flights? Weave + EKF drops, replayed
# ---------------------------------------------------------------------------

def flights(n=100, window=10.0, seed0=0):
    """Fly n weave + EKF drops, replay each one's GPS through the compass-free
    filter, and ask whether the bound -- computed from the true headings over
    the last `window` seconds -- ranks the drops by how badly each filter ends up.
    Rank correlation (Spearman) is used: the bound is a floor, not a forecast,
    so only the ordering is tested."""
    from scipy.stats import spearmanr
    import sim as S
    import ekf as K
    from circlefit import CircleWindFilter, _Recorder, _draw
    from experiments import make_params, TARGET

    p = make_params()
    rng = np.random.default_rng(seed0)
    out = []
    for i in range(n):
        wind, height, bias, W, d = _draw(rng)
        rec = _Recorder(K.WindEKF(va0=p["v_h"]))
        r = S.simulate(TARGET, wind, p, height0=height, wind_estimator=rec,
                       heading_bias_deg=bias, seed=10007 * seed0 + i)
        cf = CircleWindFilter(va0=p["v_h"])
        for vk in rec.v:
            cf.update(0.0, vk, 0.1)
        th = r["track"][:, 4]
        k = int(window / 0.1)
        e_ekf = np.hypot(*(np.array(rec.inner.estimate()) - wind))
        e_cf = np.hypot(*(np.array(cf.estimate()) - wind))
        b_bias = np.sqrt(np.trace(bound(th[-k:], "biased")))
        b_gps = np.sqrt(np.trace(bound(th[-k:], "gps")))
        out.append((e_ekf, e_cf, b_bias, b_gps))
    A = np.array(out)
    rho_e = spearmanr(A[:, 2], A[:, 0]).correlation
    rho_c = spearmanr(A[:, 3], A[:, 1]).correlation
    print("\n  CHECK 4  %d weave drops: does the bound over the last %.0f s rank the filters' errors?"
          % (n, window))
    print("    compass + EKF       vs biased bound    Spearman %.2f" % rho_e)
    print("    GPS-only circle     vs gps-only bound  Spearman %.2f" % rho_c)
    worst = A[:, 1] >= np.percentile(A[:, 1], 90)
    print("    worst 10%% of circle-filter drops: median bound %.2f m/s, the rest %.2f m/s"
          % (np.median(A[worst, 3]), np.median(A[~worst, 3])))
    return A


# ---------------------------------------------------------------------------
# Figure
# ---------------------------------------------------------------------------

def figure(rows, path_out="../figures/windbound.png", N=200):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    INK, INK2, INK3, LINE = "#0b0b0b", "#52514e", "#8a8984", "#e4e3df"
    COL = {"compass": "#2a78d6", "biased": "#eb6834", "gps": "#1baf7a"}
    YMIN, YMAX = 0.01, 30.0

    fig, ax = plt.subplots(1, 2, figsize=(13.0, 5.4), dpi=170, sharey=True)
    fig.patch.set_facecolor("white")
    al = np.radians(np.linspace(4, 180, 400))

    for k, (a, which) in enumerate(zip(ax, ("along", "across"))):
        for case in CASES:
            a.plot(np.degrees(al), sweep(al, case, N=N)[k], color=COL[case],
                   lw=2.4 if case == "compass" else 1.8, zorder=2,
                   label=LABELS[case])
            for row in rows:
                if row[1] != case:
                    continue
                bd, ml = row[2 + 2 * k], row[3 + 2 * k]
                if ml / bd < 3:
                    a.plot(row[0], ml, "o", color=COL[case], ms=6.5, mfc="white",
                           mew=1.6, zorder=4)
                else:
                    a.annotate("best fit diverges here\n(spread %.0f m/s)" % ml,
                               (row[0], YMAX * 0.92), xytext=(10, -26),
                               textcoords="offset points", fontsize=7.8, color=INK2,
                               arrowprops=dict(arrowstyle="->", color=INK3, lw=0.8))
        a.set_yscale("log")
        a.set_ylim(YMIN, YMAX)
        a.set_xlim(0, 185)
        a.set_xticks([0, 30, 60, 90, 120, 150, 180])
        a.set_xlabel("sweep half-angle α  (heading swings over ±α, degrees)",
                     fontsize=9, color=INK2)
        a.grid(True, which="major", color=LINE, lw=0.6)
        for sp in a.spines.values():
            sp.set_color(LINE)
        a.tick_params(colors=INK3, labelsize=8, which="both")

    ax[0].set_ylabel("smallest possible wind error  (m/s, one standard deviation)",
                     fontsize=9, color=INK2)
    ax[0].set_title("Along the mean heading", fontsize=10.5, color=INK,
                    weight="600", loc="left")
    ax[1].set_title("Across it", fontsize=10.5, color=INK, weight="600", loc="left")

    # Direct labels. Along track the two compass cases are the same curve.
    ax[0].annotate("GPS only, no compass", (22, sweep(np.radians(22), "gps", N=N)[0]),
                   xytext=(9, 0), textcoords="offset points", fontsize=8, color=INK2,
                   va="center")
    ax[0].annotate("compass, bias known or not:\nthe same curve along track",
                   (70, sweep(np.radians(70), "compass", N=N)[0]), xytext=(0, -14),
                   textcoords="offset points", fontsize=8, color=INK2, ha="center", va="top")
    ax[1].annotate("compass with unknown bias, and GPS only:\nalmost the same curve across track",
                   (40, sweep(np.radians(40), "gps", N=N)[1]), xytext=(10, 14),
                   textcoords="offset points", fontsize=8, color=INK2)
    ax[1].annotate("compass, heading known: turning not needed",
                   (100, sweep(np.radians(100), "compass", N=N)[1]), xytext=(0, -13),
                   textcoords="offset points", fontsize=8, color=INK2, ha="center")

    h, l = ax[1].get_legend_handles_labels()
    h.append(plt.Line2D([], [], color=INK3, marker="o", ls="", mfc="white", mew=1.6, ms=6.5))
    l.append("best-fit estimator on 400 noisy batches (formula is the line)")
    fig.legend(h, l, loc="lower center", ncol=4, fontsize=8, frameon=False)
    fig.suptitle("How well %d GPS readings can pin down the wind: without a compass, "
                 "a narrow weave tells you almost nothing" % N,
                 fontsize=12.5, color=INK, weight="600", x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0.07, 1, 0.95))
    fig.savefig(path_out, facecolor="white", bbox_inches="tight")
    print("\n  wrote", path_out)


if __name__ == "__main__":
    rows = check()
    asymptotes()
    flights()
    figure(rows)
