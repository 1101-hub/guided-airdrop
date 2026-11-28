"""
Wind from GPS alone -- no compass at all.

The idea
--------
ekf.py subtracts two vectors: ground velocity (from GPS) minus air velocity
(from the compass and the glide model). The compass is the weak half. It carries
a bias the filter then has to estimate, and that bias is the only reason the
filter is an EXTENDED Kalman filter rather than a plain one.

There is a way to not need it. Write the wind triangle again:

        ground velocity  =  air velocity  +  wind

The air velocity has a FIXED LENGTH -- the airspeed, set by wing loading -- and
only its direction changes as the parafoil turns. So as the heading sweeps
round, the tip of the ground-velocity vector traces a CIRCLE:

        centre  =  the wind vector
        radius  =  the airspeed

Plot the GPS velocities of a turning parafoil as points and they lie on a
circle. Find the circle and you have read off the wind and the airspeed in one
go, and the compass never entered. (This picture of velocities-as-points is
called a hodograph.)

Why it is a LINEAR problem
--------------------------
A point (vx, vy) on a circle with centre (a, b) and radius r satisfies

        (vx - a)^2 + (vy - b)^2 = r^2

Expand it and collect the unknowns:

        vx^2 + vy^2  =  2a*vx + 2b*vy + c          c = r^2 - a^2 - b^2

The left side is measured. The right side is LINEAR in (a, b, c). So fitting
the circle is ordinary least squares -- no iteration, no Jacobian of a cosine --
and tracking it over time is a plain, three-state, linear Kalman filter:

        state        x = [ a, b, c ]  =  [ wx, wy, va^2 - |w|^2 ]
        measurement  y = vx^2 + vy^2
        model        y = [ 2vx, 2vy, 1 ] . x

ekf.py notes that with a perfectly known heading the problem would be linear.
Dropping the heading altogether gets the same prize without needing it known.

Observability, again
--------------------
On one heading every GPS velocity is the same point, and infinitely many
circles pass through one point: any wind with a matching airspeed fits. Turn,
and the points spread along an arc, and only one circle fits an arc. It is the
same condition ekf.py needs, seen as a picture -- and the weave supplies it for
free, exactly as before.

Heading comes for free too
--------------------------
Once the wind is known, (ground velocity - wind) IS the air velocity, and its
direction is the heading. So the guidance can steer without a compass as well.
`heading()` returns that, and sim.py uses it when the estimator offers it.

What it costs
-------------
Honest limits, all visible in the report below:
  * the heading comes from a noisy GPS velocity, so it is a little noisier than
    a (bias-corrected) compass, and it lags by one GPS sample;
  * in the first seconds, before the parafoil has turned, there is no circle
    yet and the wind is unknown -- the EKF has the same problem, but it at
    least has a compass to steer by in the meantime;
  * the regressors (vx, vy) are themselves noisy, which biases a least-squares
    fit slightly towards a smaller circle. At GPS noise of a few tenths of a
    m/s on a 4 m/s circle the effect is a few cm/s.
"""

import numpy as np


def fit_circle(v):
    """Least-squares circle through GPS velocity samples (the Kasa fit).

    v : (n, 2) array of ground velocities.
    Returns (wind_xy, airspeed). One shot, over the whole batch -- this is the
    version for drawing the picture and for checking the filter against.
    """
    v = np.asarray(v, float)
    A = np.column_stack([2.0 * v[:, 0], 2.0 * v[:, 1], np.ones(len(v))])
    a, b, c = np.linalg.lstsq(A, (v ** 2).sum(axis=1), rcond=None)[0]
    return np.array([a, b]), float(np.sqrt(max(c + a * a + b * b, 0.0)))


class CircleWindFilter:
    """Linear Kalman filter on the circle parameters [wx, wy, va^2 - |w|^2].

    Same interface as ekf.WindEKF, so sim.py takes either. The compass reading
    handed to update() is ignored -- that is the point.
    """

    def __init__(self, va0, wind0=(0.0, 0.0),
                 p_wind=4.0, p_c=6.0,
                 q_wind=0.02, q_c=0.1,
                 r_gps=0.25):
        # ---- state ------------------------------------------------------
        w = np.asarray(wind0, float)
        self.x = np.array([w[0], w[1], va0 ** 2 - w @ w], dtype=float)

        # ---- covariance -------------------------------------------------
        # Wind starts unknown, as in the EKF. c = va^2 - |w|^2 is known about
        # as well as the airspeed is: an airspeed error of 0.5 m/s (the EKF's
        # starting value) moves c by 2*va*0.5, around 5 m^2/s^2.
        self.P = np.diag([p_wind, p_wind, p_c]) ** 2

        # ---- process noise ----------------------------------------------
        # The wind drifts (gusts, shear), so a and b get the EKF's value. c
        # moves whenever the wind does, so it gets a matching one.
        self.Q = np.diag([q_wind, q_wind, q_c]) ** 2

        self.r_gps = r_gps
        self._air = np.array([va0, 0.0])     # last (ground velocity - wind)
        self.n_updates = 0

    # -----------------------------------------------------------------
    def predict(self, dt):
        """Time update: the state holds, the uncertainty grows."""
        self.P = self.P + self.Q * dt

    def update(self, heading_meas, v_ground_meas, dt=0.1):
        """Measurement update from one GPS velocity reading.

        heading_meas is accepted for interface compatibility and not used.
        """
        self.predict(dt)

        v = np.asarray(v_ground_meas, float)
        y = v @ v                                        # measured |v|^2
        H = np.array([2.0 * v[0], 2.0 * v[1], 1.0])      # exact, no linearising

        # Noise on |v|^2 when each component carries GPS noise sigma:
        #   var = 4 |v|^2 sigma^2 + 4 sigma^4
        s2 = self.r_gps ** 2
        R = 4.0 * y * s2 + 4.0 * s2 * s2

        S = H @ self.P @ H + R                           # innovation variance
        K = self.P @ H / S                               # Kalman gain
        self.x = self.x + K * (y - H @ self.x)
        I_KH = np.eye(3) - np.outer(K, H)
        self.P = I_KH @ self.P @ I_KH.T + R * np.outer(K, K)

        self._air = v - self.x[:2]
        self.n_updates += 1

    # -----------------------------------------------------------------
    def estimate(self):
        """Best guess at the wind vector: the centre of the circle."""
        return (float(self.x[0]), float(self.x[1]))

    @property
    def airspeed(self):
        """The radius of the circle."""
        a, b, c = self.x
        return float(np.sqrt(max(c + a * a + b * b, 0.25)))

    @property
    def bias(self):
        """No compass, so no compass bias. Kept so callers can ask."""
        return 0.0

    def heading(self, heading_meas=None):
        """Heading without a compass: the direction of (ground velocity - wind)
        at the last GPS sample."""
        return float(np.arctan2(self._air[1], self._air[0]))

    def wind_sigma(self):
        """One-sigma uncertainty on the wind estimate, m/s."""
        return float(np.sqrt(self.P[0, 0] + self.P[1, 1]))


# ---------------------------------------------------------------------------
# Does it work? Same drops, compass + EKF against GPS alone.
# ---------------------------------------------------------------------------

class _Recorder:
    """Wraps an estimator and keeps every GPS velocity it was shown, so one
    flight can be replayed through a second estimator or drawn as a hodograph."""

    def __init__(self, inner):
        self.inner = inner
        self.v, self.th, self.w = [], [], []
        if hasattr(inner, "heading"):
            self.heading = inner.heading

    def update(self, heading_meas, v_ground_meas, dt=0.1):
        self.inner.update(heading_meas, v_ground_meas, dt)
        self.v.append(np.array(v_ground_meas, float))
        self.th.append(heading_meas)
        self.w.append(self.inner.estimate())

    def estimate(self):
        return self.inner.estimate()

    @property
    def bias(self):
        return self.inner.bias

    def wind_sigma(self):
        return self.inner.wind_sigma()


def _draw(rng):
    """One random condition -- the protocol of experiments.py / montecarlo.py."""
    W = rng.uniform(0.0, 3.2)
    d = rng.uniform(0.0, 2 * np.pi)
    return (np.array([W * np.cos(d), W * np.sin(d)]), rng.uniform(20.0, 60.0),
            rng.uniform(-12.0, 12.0), W, np.degrees(d))


def _row(name, a):
    a = np.asarray(a, float)
    return ("  %-26s median %5.2f m   mean %5.2f m   90th %5.2f m   within 5 m %3.0f%%"
            % (name, np.median(a), a.mean(), np.percentile(a, 90),
               100.0 * np.mean(a <= 5.0)))


def compare(n=100, seed0=0, gusty=False, with_mpc=True, bias_scale=1.0,
            verbose=True):
    """Fly n drops with each estimator on identical conditions.

    bias_scale multiplies the compass bias (1.0 = the usual +/-12 deg). The
    compass-free filter cannot notice it; the EKF has to estimate it.
    """
    import sim as S
    import ekf as K
    import optctrl as OC
    from experiments import make_params, TARGET
    from windfield import WindField

    p = make_params()
    vh = p["v_h"]
    rng = np.random.default_rng(seed0)
    ests = {"compass + EKF": lambda: K.WindEKF(va0=vh),
            "GPS only (circle)": lambda: CircleWindFilter(va0=vh)}
    ctrls = ["weave"] + (["mpc"] if with_mpc else [])
    miss = {(c, e): [] for c in ctrls for e in ests}
    werr = {e: [] for e in ests}

    for i in range(n):
        wind, height, bias, W, d = _draw(rng)
        bias *= bias_scale
        seed = 10007 * seed0 + i
        for c in ctrls:
            for e, make in ests.items():
                f = make()
                ctrl = OC.MPCGuidance(p, dt_sim=0.1) if c == "mpc" else None
                kw = {}
                if gusty:
                    kw["wind_true_fn"] = WindField(
                        w_ref=W, dir_deg=d, gust_sigma=0.25 * W + 0.15, seed=i + 1)
                r = S.simulate(TARGET, wind, p, height0=height, wind_estimator=f,
                               controller=ctrl, heading_bias_deg=bias, seed=seed,
                               **kw)
                miss[(c, e)].append(r["miss"])
                if c == "weave" and not gusty:
                    werr[e].append(np.hypot(*(np.array(f.estimate()) - wind)))
        if verbose and (i + 1) % 25 == 0:
            print("   %3d/%d" % (i + 1, n), flush=True)

    print("\n  %s WIND, compass bias +/-%.0f deg  (N=%d)"
          % ("SHEARED + GUSTING" if gusty else "STEADY", 12 * bias_scale, n))
    for c in ctrls:
        for e in ests:
            print(_row("%s, %s" % (c, e), miss[(c, e)]))
        a, b = (np.array(miss[(c, e)]) for e in ests)
        print("    paired: GPS-only lands closer in %d/%d, median change %+.2f m"
              % (np.sum(b < a), n, np.median(b - a)))
    if not gusty:
        for e in ests:
            w = np.array(werr[e])
            print("  wind-estimate error at touchdown, %-18s median %.3f m/s   "
                  "90th %.3f m/s" % (e, np.median(w), np.percentile(w, 90)))
    return miss, werr


def _figure(path_out="../figures/circle_fit.png", wind=(1.6, 0.9), height=45.0,
            bias_deg=8.0, seed=3):
    """One descent, drawn as a hodograph, and the two estimates against time."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import sim as S
    import ekf as K
    from experiments import make_params, TARGET

    INK, INK2, INK3, LINE = "#12181C", "#46545C", "#74848C", "#DDE2E4"
    TEAL, ACC = "#1C6B7C", "#F0407A"

    p = make_params()
    vh = p["v_h"]
    wind = np.asarray(wind, float)

    # Fly it once on the EKF and record what the GPS said; replay the same
    # readings through the circle filter, so both see identical data.
    rec = _Recorder(K.WindEKF(va0=vh))
    S.simulate(TARGET, wind, p, height0=height, wind_estimator=rec,
               heading_bias_deg=bias_deg, seed=seed)
    v = np.array(rec.v)
    t = 0.1 * np.arange(1, len(v) + 1)
    e_ekf = np.hypot(*(np.array(rec.w) - wind).T)

    cf = CircleWindFilter(va0=vh)
    e_cf = []
    for vk in v:
        cf.update(0.0, vk, 0.1)
        e_cf.append(np.hypot(*(np.array(cf.estimate()) - wind)))
    centre, radius = fit_circle(v)

    fig, ax = plt.subplots(1, 2, figsize=(11.6, 5.2), dpi=170)
    fig.patch.set_facecolor("white")

    a = ax[0]
    a.axhline(0, color=LINE, lw=0.8, zorder=0)
    a.axvline(0, color=LINE, lw=0.8, zorder=0)
    a.scatter(v[:, 0], v[:, 1], s=7, color="#8FCBD4", alpha=0.75, linewidths=0,
              label="GPS ground velocity, one dot per reading")
    ang = np.linspace(0, 2 * np.pi, 300)
    a.plot(centre[0] + radius * np.cos(ang), centre[1] + radius * np.sin(ang),
           color=TEAL, lw=2.0, label="fitted circle")
    a.annotate("", xy=centre, xytext=(0, 0),
               arrowprops=dict(arrowstyle="-|>", color=TEAL, lw=2.0))
    a.plot(*wind, "x", color=ACC, ms=11, mew=2.4, zorder=6, label="true wind")
    a.annotate("centre = wind\n%.2f m/s  (true %.2f)"
               % (np.hypot(*centre), np.hypot(*wind)),
               xy=centre, xytext=(centre[0], -0.6),
               ha="center", va="top", fontsize=8.5, color=INK2)
    a.annotate("radius = airspeed\n%.2f m/s  (true %.2f)" % (radius, vh),
               xy=(centre[0] - radius * 0.71, centre[1] + radius * 0.71),
               xytext=(centre[0] - radius * 1.05, centre[1] + radius * 1.12),
               fontsize=8.5, color=INK2,
               arrowprops=dict(arrowstyle="-", color=INK3, lw=0.8))
    a.set_aspect("equal")
    lim = radius + np.hypot(*centre) + 1.2
    a.set_xlim(-lim, lim)
    a.set_ylim(-lim, lim + 1.2)
    a.set_xlabel("east velocity over the ground  (m/s)", fontsize=9.5, color=INK2)
    a.set_ylabel("north velocity over the ground  (m/s)", fontsize=9.5, color=INK2)
    a.set_title("One descent, plotted as velocities", fontsize=11.5, color=INK,
                weight="600", loc="left")
    a.legend(fontsize=8, loc="upper left", frameon=False)

    b = ax[1]
    b.plot(t, e_ekf, color=ACC, lw=1.8, label="compass + EKF  (4 states, nonlinear)")
    b.plot(t, e_cf, color=TEAL, lw=1.8, label="GPS only, circle filter  (3 states, linear)")
    b.set_yscale("log")
    b.set_xlabel("time since release  (s)", fontsize=9.5, color=INK2)
    b.set_ylabel("wind-estimate error  (m/s)", fontsize=9.5, color=INK2)
    b.set_title("Same GPS readings through both filters", fontsize=11.5,
                color=INK, weight="600", loc="left")
    b.grid(True, which="major", color=LINE, lw=0.6)
    b.legend(fontsize=8, loc="upper right", frameon=False)

    for a_ in ax:
        for sp in a_.spines.values():
            sp.set_color(LINE)
        a_.tick_params(colors=INK3, labelsize=8.5)
    fig.tight_layout()
    fig.savefig(path_out, facecolor="white", bbox_inches="tight")
    print("  wrote", path_out)
    print("  this flight: circle centre (%.2f, %.2f) vs true wind (%.2f, %.2f); "
          "radius %.2f vs airspeed %.2f" % (*centre, *wind, radius, vh))


if __name__ == "__main__":
    import sys
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 100
    _figure()
    compare(n)
    compare(n, gusty=True)
    compare(n, bias_scale=2.5, with_mpc=False)
