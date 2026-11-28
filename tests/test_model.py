"""
Regression tests for the model. Standard library only:

    python -m unittest discover tests        (from the repository root)

Each test pins down either an invariant of the mathematics or a bug that was
found and fixed, so it cannot come back unnoticed.
"""

import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "model"))

import dubins as DB          # noqa: E402
import ekf as K              # noqa: E402
import guidance as G         # noqa: E402
import merged as MG          # noqa: E402
import montecarlo as M       # noqa: E402
import sim as S              # noqa: E402
import sixdof as X           # noqa: E402
import spiral as SP          # noqa: E402
from windfield import WindField  # noqa: E402


class Mathematics(unittest.TestCase):

    def test_dubins_endpoint(self):
        """Every solved Dubins path, flown segment by segment, ends where and
        pointing how it was asked to."""
        rng = np.random.default_rng(1)
        for _ in range(200):
            a = (*rng.uniform(-30, 30, 2), rng.uniform(-np.pi, np.pi))
            b = (*rng.uniform(-30, 30, 2), rng.uniform(-np.pi, np.pi))
            path = DB.solve(a, b, 4.0)
            end = DB.sample(path, step=0.01)[-1]
            self.assertLess(np.hypot(end[0] - b[0], end[1] - b[1]), 1e-6)
            self.assertLess(abs(G._wrap(end[2] - b[2])), 1e-6)

    def test_weave_law_conserves_ratio(self):
        """cos(alpha) = d/s held exactly keeps d/s constant (the proof)."""
        p = M.params()
        d0, h = 60.0, 40.0
        r0 = d0 / (p["v_h"] * h / p["v_z"])
        _, rs, _, _, _ = SP.fly_ideal(d0, h, p, 0.001)
        n = int(0.95 * len(rs))
        self.assertLess(np.max(np.abs(rs[:n] - r0)), 1e-3)


class Simulator(unittest.TestCase):

    def test_touchdown_is_interpolated(self):
        """Straight flight in still air lands exactly v_h * h / v_z away.
        (The loop used to stop one step past z = 0.)"""
        p = M.params()

        class Straight:
            def command(self, *a):
                return 0.0, 0.0, 0.0, 0.0

        for h in (20.0, 33.3, 47.1):
            r = S.simulate((100.0, 0.0), (0.0, 0.0), p, height0=h, dt=0.05,
                           heading_noise_deg=0.0, controller=Straight())
            self.assertAlmostEqual(r["landing"][0], p["v_h"] * h / p["v_z"], places=9)

    def test_ekf_bias_correction_sign(self):
        """The EKF's b converges to MINUS the compass bias, and the simulator
        must add it. Subtracting it once doubled the heading error."""
        p = M.params()
        for bias in (10.0, -8.0):
            f = K.WindEKF(va0=p["v_h"])
            S.simulate(M.TARGET, (1.5, -1.0), p, height0=40.0, dt=0.05,
                       wind_estimator=f, heading_bias_deg=bias, seed=3)
            residual = bias + np.degrees(f.bias)        # what th_meas + b leaves
            self.assertLess(abs(residual), 1.5)

    def test_ekf_starts_from_first_fix(self):
        """First update sets wind = ground velocity - nominal air velocity."""
        f = K.WindEKF(va0=4.0)
        f.update(0.3, (5.0, 1.0), 0.05)
        self.assertAlmostEqual(f.x[0], 5.0 - 4.0 * np.cos(0.3))
        self.assertAlmostEqual(f.x[1], 1.0 - 4.0 * np.sin(0.3))
        self.assertAlmostEqual(f.wind_sigma(), np.sqrt(2) * 1.5)

    def test_hold_circles_on_unknown_wind(self):
        """Out-leg wanted, wind unknown: circle. Wind known: fly away."""
        p = M.params()
        g = G.OutAndBackGuidance(p)
        state, height = (20.0, 10.0, 0.0), 55.0       # over the target, high
        g.wind_sigma = 1.0
        turn, *_ = g.command(state, M.TARGET, (0.0, 0.0), height)
        self.assertEqual(turn, g.side)
        g.wind_sigma = 0.0
        _, alpha, *_ = g.command(state, M.TARGET, (0.0, 0.0), height)
        self.assertEqual(alpha, np.pi)                  # the out-leg

    def test_fused_heading_removes_short_landing(self):
        """Raw compass samples in the guidance loop land an oracle short; the
        gyro-compass filter removes it (tune.py, mode tau). Small sample."""
        p = M.params()
        along = {None: [], 1.0: []}
        for i, wind, h, bias, W, d, sd in M.draws(30, 0):
            for tau in along:
                r = S.simulate(M.TARGET, wind, p, height0=h, dt=M.DT, wind_assumed=wind,
                               heading_bias_deg=0.0, seed=sd, heading_tau=tau)
                hf = G.into_wind_heading(wind)
                ex, ey = np.subtract(r["landing"], M.TARGET)
                along[tau].append(ex * np.cos(hf) + ey * np.sin(hf))
        self.assertLess(np.mean(along[None]), -0.2)
        self.assertLess(abs(np.mean(along[1.0])), 0.15)


class Prediction(unittest.TestCase):

    def test_straight_prediction(self):
        """No turn, no wind: tau ahead is v*tau along the heading, v_z*tau lower."""
        x, y, th, z = G.predict_state(0.0, 0.0, 0.3, 20.0, 0.0, 0.0, 0.8, 4.0, 1.5, (0.0, 0.0))
        self.assertAlmostEqual(np.hypot(x, y), 4.0 * 0.8, places=9)
        self.assertAlmostEqual(np.arctan2(y, x), 0.3, places=9)
        self.assertAlmostEqual(th, 0.3)
        self.assertAlmostEqual(z, 20.0 - 1.5 * 0.8)

    def test_steady_turn_prediction(self):
        """Holding a turn rate w: the chord of a circle of radius v/w."""
        v, w, tau = 4.0, 0.7, 1.2
        x, y, th, _ = G.predict_state(0.0, 0.0, 0.0, 30.0, w, w, tau, v, 1.5, (0.0, 0.0), n=400)
        self.assertAlmostEqual(th, w * tau, places=9)
        # midpoint integration: second-order error, ~1e-6 m at n = 400
        self.assertAlmostEqual(np.hypot(x, y), 2 * (v / w) * np.sin(w * tau / 2), places=5)

    def test_wind_drift_added(self):
        x, y, _, _ = G.predict_state(0.0, 0.0, 0.0, 30.0, 0.0, 0.0, 1.0, 4.0, 1.5, (1.0, -2.0))
        self.assertAlmostEqual(x, 5.0, places=9)
        self.assertAlmostEqual(y, -2.0, places=9)

    def test_robust_laws_never_fall_through(self):
        """robust._ctrl once flew the loiter controller for an unknown law name."""
        import robust
        p = M.params()
        self.assertIsInstance(robust._ctrl("predict", p, 0.5), G.OutAndBackGuidance)
        with self.assertRaises(ValueError):
            robust._ctrl("no-such-law", p, 0.5)


class SixDOF(unittest.TestCase):

    def test_scalar_derivatives_match_reference(self):
        V = X.vehicle(loading=1.2)
        rng = np.random.default_rng(0)
        for _ in range(200):
            x = np.concatenate([rng.normal(0, 5, 3), rng.uniform(-0.6, 0.6, 3),
                                [rng.uniform(3, 8)], rng.normal(0, 1, 2), rng.normal(0, 0.8, 3)])
            W, dl = rng.normal(0, 3, 3), rng.uniform(-1, 1)
            a, b = X.derivs(x, dl, W, V), X.derivs_reference(x, dl, W, V)
            np.testing.assert_allclose(a, b, rtol=1e-12, atol=1e-12)

    def test_full_size_trim(self):
        """Published coefficients trim near the paper's stated 24 ft/s."""
        tr = X.trim(X.vehicle())
        self.assertAlmostEqual(tr["Va"], 7.88, delta=0.03)
        self.assertAlmostEqual(tr["E"], 1.90, delta=0.02)

    def test_froude_scaling(self):
        """Speeds scale with sqrt(length scale), glide ratio is unchanged."""
        a, b = X.trim(X.vehicle()), X.trim(X.vehicle(scale=0.25))
        self.assertAlmostEqual(b["Va"] / a["Va"], 0.5, places=4)
        self.assertAlmostEqual(b["E"], a["E"], places=4)

    def test_left_turn_is_left(self):
        """Guidance turn +1 (left, heading increasing) maps to the brake
        that turns the airframe left."""
        V, idp, p = X.setup()

        class Left:
            def command(self, *a):
                return 1.0, 0.0, 0.0, 0.0

        r = X.simulate6((100.0, 0.0), (0.0, 0.0), p, V, idp["trim"]["x"], height0=10.0,
                        heading_noise_deg=0.0, controller=Left())
        self.assertGreater(r["landing"][1], 2.0)

    def test_gusts_advance_by_elapsed_time(self):
        """The wind is sampled at every integration substep; a gusting field
        must be advanced by the time actually elapsed (it once got the guidance
        step at every substep, running the gusts five times too fast)."""
        V, idp, p = X.setup()
        seen = []

        def field(x, y, z, t, dt):
            seen.append(dt)
            return (1.0, 0.0)

        r = X.simulate6((20.0, 10.0), (1.0, 0.0), p, V, idp["trim"]["x"], height0=10.0,
                        wind_true_fn=field)
        self.assertAlmostEqual(sum(seen), r["t_total"], delta=0.02)


def _fly(filters, k_true, gust=0.0, T=60.0, dt=0.05, seed=0):
    """Synthetic flight of alternating 6 s turns and straights. The air velocity
    points along heading + k_true * (turn rate low-passed 0.5 s); the compass
    reads 8 degrees low. Returns the true mean wind."""
    rng = np.random.default_rng(seed)
    va, w, b = 4.5, np.array([1.5, -0.8]), np.radians(8.0)
    fld = WindField(w_ref=0.0, dir_deg=0.0, gust_sigma=gust, seed=seed + 1) if gust else None
    psi, r_lp, t = 0.3, 0.0, 0.0
    while t < T:
        r = (0.6, 0.0, -0.6, 0.0)[int(t // 6) % 4]
        psi += r * dt
        r_lp += (r - r_lp) * dt / 0.5
        chi = psi + k_true * r_lp
        wt = w + (fld(0.0, 0.0, 10.0, t, dt) if fld else 0.0)
        vg = va * np.array([np.cos(chi), np.sin(chi)]) + wt + rng.normal(0.0, 0.25, 2)
        hm = psi - b + rng.normal(0.0, np.radians(1.0))
        for f in filters:
            f.update(hm, vg, dt)
        t += dt
    return w


class Merged(unittest.TestCase):

    def test_ou_mean_factor(self):
        """Average of e^{-s/tau} over [0, T]: 1 as T -> 0, tau/T for T >> tau,
        and the quadrature in between."""
        self.assertAlmostEqual(MG.ou_mean_factor(1e-6, 2.5), 1.0, places=3)
        self.assertAlmostEqual(MG.ou_mean_factor(500.0, 2.5), 2.5 / 500.0, places=9)
        s = np.linspace(0.0, 7.0, 70001)
        f = np.exp(-s / 2.5)
        trap = (f.sum() - 0.5 * (f[0] + f[-1])) * (s[1] - s[0]) / 7.0
        self.assertAlmostEqual(MG.ou_mean_factor(7.0, 2.5), trap, places=6)

    def test_skid_filter_learns_skid(self):
        """On a skidding flight the filter learns k and the wind; the plain EKF,
        which assumes the canopy flies where it points, gets the wind wrong."""
        s, e = MG.SkidEKF(4.5), K.WindEKF(4.5)
        w = _fly([s, e], k_true=-0.7)
        self.assertAlmostEqual(s.k, -0.7, delta=0.05)
        self.assertLess(np.hypot(*(np.array(s.estimate()) - w)), 0.08)
        self.assertGreater(np.hypot(*(np.array(e.estimate()) - w)), 0.12)

    def test_skid_filter_without_skid(self):
        """No skid: k stays near zero and the wind is as good as the EKF's."""
        s = MG.SkidEKF(4.5)
        w = _fly([s], k_true=0.0)
        self.assertLess(abs(s.k), 0.05)
        self.assertLess(np.hypot(*(np.array(s.estimate()) - w)), 0.08)

    def test_steady_filter_has_no_gust(self):
        """gust_sigma = 0 is the steady-air filter: the gust states stay zero."""
        s = MG.SkidEKF(4.5)
        _fly([s], k_true=-0.7, gust=0.8)
        self.assertEqual(float(np.abs(s.x[2:4]).max()), 0.0)

    def test_bank_picks_the_air_it_is_in(self):
        """Bayes' rule on the innovations: the steady model in steady air, the
        gust model in gusts."""
        for sd in range(3):
            steady, gusty = MG.estimator(4.5), MG.estimator(4.5)
            _fly([steady], k_true=-0.7, seed=sd)
            _fly([gusty], k_true=-0.7, gust=0.8, seed=sd)
            self.assertLess(steady.mu[1], 0.1)
            self.assertGreater(gusty.mu[1], 0.9)
            self.assertAlmostEqual(float(steady.mu.sum()), 1.0, places=12)

    def test_merged_algorithm_lands(self):
        """The merged estimator and controller fly the kinematic drops."""
        p = M.params()
        miss = []
        for (i, wind, h, bias, W, d, sd) in M.draws(8, 1):
            est = MG.estimator(p["v_h"])
            r = S.simulate(M.TARGET, wind, p, height0=h, dt=M.DT, gps_noise=M.GPS_NOISE,
                           heading_bias_deg=bias, seed=sd, wind_estimator=est,
                           controller=MG.controller(p, est))
            miss.append(r["miss"])
        self.assertLess(np.median(miss), 0.5)


class Demo(unittest.TestCase):
    """demo/hil.py hands the guidance to a brain one step at a time. With the
    laptop brain it must fly exactly the drop simulate6 flies, so the board,
    which answers the same protocol, is tested against the published numbers."""

    def test_hil_loop_is_simulate6(self):
        sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "demo"))
        import hil
        six = hil.setup()
        V, x_trim, p, tau = six
        for gusty in (False, True):
            d = M.draws(150, 1)[50]
            _, wind, h, bias, W, dr, sd = d
            est = MG.estimator(p["v_h"])
            kw = dict(height0=h, dt=M.DT, gps_noise=M.GPS_NOISE, seed=sd, predict_tau=tau,
                      predict_rate="track", wind_estimator=est, heading_bias_deg=bias)
            if gusty:
                kw["wind_true_fn"] = MG._field(W, dr, sd)
            ref = X.simulate6(M.TARGET, wind, p, V, x_trim, controller=MG.controller(p, est), **kw)
            _, miss = hil.fly(hil.PyBrain(), d, gusty, six)
            self.assertAlmostEqual(miss, ref["miss"], places=9)


if __name__ == "__main__":
    unittest.main()
