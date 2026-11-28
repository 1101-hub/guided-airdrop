"""
The merged algorithm: one guidance loop built from the project's results.

Each step answers one way in which a real canopy differs from the simple
model the guidance was derived on.

    1  SENSE     A skid-aware wind filter. A turning canopy skids: the air meets
                 it at a sideslip angle, so it does not fly where its nose
                 points. The filter models the direction of travel through the
                 air as
                         heading + compass bias + k * turn rate
                 and learns k (seconds) in flight, alongside the wind, the
                 airspeed and the bias. The guidance steers on that direction.
    2  ADAPT     Two such filters run side by side. One assumes steady air (the
                 wind is a slow random walk). The other adds a gust, modelled
                 as an Ornstein-Uhlenbeck process (a first-order Gauss-Markov
                 shaping filter, the longitudinal Dryden form). Bayes' rule on
                 each filter's innovations, with a few seconds' memory, weights
                 them: multiple-model adaptive estimation (Magill 1965).
    3  FORECAST  The wind the guidance plans with is the average expected over
                 the time to go T = z / v_z. For an OU gust g with correlation
                 time tau the conditional mean drift is g tau (1 - e^{-T/tau}),
                 so the planning wind is
                         mean + g * tau (1 - e^{-T/tau}) / T.
                 A gust is trusted for the next few seconds and forgotten after.
    4  PREDICT   Decide from the state one path lag ahead (guidance.predict_state,
                 a Smith predictor), because the flight path answers a brake
                 step 1.39 s late on the 6-DOF airframe.
    5  PLAN      The out-and-back weave law (guidance.OutAndBackGuidance), whose
                 path length conserves the glide budget exactly.

Steps 1 and 4 together answer the 6-DOF airframe's two mismatches: the lag is
in time, the skid is in angle. Neither works alone (report, section 9; `python merged.py ablate`).

Settings, all chosen before the held-out runs
---------------------------------------------
    RATE_TAU    0.5 s  turn-rate low-pass in the skid term (seed set 0, 6-DOF)
    GUST_SIGMA  0.8    gust model's std, m/s (seed set 0, kinematic gusty)
    GUST_TAU    2.5 s  gust correlation time: the wind model's own value
    MEMORY      5 s    likelihood memory of the bank (2-20 s alike on seed 0)

Run
---
    cd model
    python merged.py tune      # seed set 0: the settings above
    python merged.py           # seed sets 1 and 2; writes ../figures/merged.png
    python merged.py ablate    # seed set 1, 6-DOF: which part does what
"""

import os
import sys
import time

import numpy as np

import guidance as G
import sim as S
import ekf as K
import montecarlo as M
import sixdof as X
from windfield import WindField

RATE_TAU = 0.5
GUST_SIGMA = 0.8
GUST_TAU = 2.5
MEMORY = 5.0


def ou_mean_factor(T, tau):
    """Average of the OU conditional mean over the next T seconds, as a fraction
    of today's gust: (1/T) * integral_0^T e^{-s/tau} ds = tau (1 - e^{-T/tau}) / T."""
    T = max(float(T), 1e-3)
    return tau * (1.0 - np.exp(-T / tau)) / T


class SkidEKF:
    """Extended Kalman filter on [mx, my, gx, gy, va, b, k].

        mx, my   mean wind, m/s (random walk)
        gx, gy   gust, m/s (Ornstein-Uhlenbeck, std gust_sigma, time gust_tau);
                 gust_sigma = 0 removes it and the filter is the steady-air one
        va       airspeed, m/s
        b        compass bias, rad
        k        skid coefficient, s: the air velocity points along
                 heading + b + k * r, with r the low-passed turn rate. k
                 multiplies a filtered rate, so it is an effective coefficient:
                 its learned value depends on rate_tau, and it equals the
                 steady-turn sideslip / turn rate only near rate_tau = 0.25 s

    Measurement: GPS ground velocity = va [cos, sin](heading + b + k r) + m + g.
    """

    def __init__(self, va0, gust_sigma=0.0, gust_tau=GUST_TAU, rate_tau=RATE_TAU,
                 q_mean=0.02, q_va=1e-4, q_bias=1e-6, q_k=1e-4,
                 p_wind=4.0, p_va=0.5, p_bias=0.3, p_k=1.0, r_gps=0.25,
                 p_wind_init=1.5, va_range=(0.6, 1.6), bias_limit=np.pi / 4, k_limit=2.0,
                 k0=0.0):
        # k0 with p_k = q_k = 0 holds k fixed (the ablations of `python merged.py ablate`).
        self.x = np.array([0.0, 0.0, 0.0, 0.0, va0, 0.0, k0])
        self.sig, self.tau = float(gust_sigma), float(gust_tau)
        self.P = np.diag([p_wind, p_wind, self.sig, self.sig, p_va, p_bias, p_k]) ** 2
        self.q = np.array([q_mean, q_mean, 0.0, 0.0, q_va, q_bias, q_k]) ** 2
        self.R = np.eye(2) * r_gps ** 2
        self.va_lim = (va_range[0] * va0, va_range[1] * va0)
        self.p_wind_init, self.bias_limit, self.k_limit = p_wind_init, bias_limit, k_limit
        self.rate_tau, self.rate, self.th_prev = rate_tau, 0.0, None
        self.n_updates = 0
        self.last = None              # (innovation, its covariance) for the bank

    def predict(self, dt):
        a = np.exp(-dt / self.tau)
        F = np.diag([1.0, 1.0, a, a, 1.0, 1.0, 1.0])
        g2 = self.sig ** 2 * (1.0 - a * a)          # keeps the gust's std at sigma
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + np.diag(self.q * dt + np.array([0, 0, g2, g2, 0, 0, 0]))

    def update(self, heading_meas, v_ground_meas, dt=0.1):
        if self.th_prev is not None:
            raw = G._wrap(heading_meas - self.th_prev) / dt
            self.rate += (raw - self.rate) * min(1.0, dt / self.rate_tau)
        self.th_prev = heading_meas
        self.predict(dt)
        v = np.asarray(v_ground_meas, float)
        mx, my, gx, gy, va, b, k = self.x
        r = self.rate
        th = heading_meas + b + k * r
        c, s = np.cos(th), np.sin(th)
        if self.n_updates == 0:
            # First fix: wind = ground velocity - air velocity (ekf.py explains why).
            self.x[0], self.x[1] = v[0] - va * c, v[1] - va * s
            self.P[0, :] = self.P[:, 0] = 0.0
            self.P[1, :] = self.P[:, 1] = 0.0
            self.P[0, 0] = self.P[1, 1] = self.p_wind_init ** 2
            self.n_updates += 1
            self.last = None
            return
        h = np.array([va * c + mx + gx, va * s + my + gy])
        H = np.array([[1.0, 0.0, 1.0, 0.0, c, -va * s, -va * s * r],
                      [0.0, 1.0, 0.0, 1.0, s, va * c, va * c * r]])
        y = v - h
        Sy = H @ self.P @ H.T + self.R
        Kg = self.P @ H.T @ np.linalg.inv(Sy)
        self.x = self.x + Kg @ y
        I = np.eye(7)
        self.P = (I - Kg @ H) @ self.P @ (I - Kg @ H).T + Kg @ self.R @ Kg.T
        self.x[4] = float(np.clip(self.x[4], *self.va_lim))
        self.x[5] = float(np.clip(self.x[5], -self.bias_limit, self.bias_limit))
        self.x[6] = float(np.clip(self.x[6], -self.k_limit, self.k_limit))
        self.n_updates += 1
        self.last = (y, Sy)

    def estimate(self):
        """Current wind, mean plus gust."""
        return (float(self.x[0] + self.x[2]), float(self.x[1] + self.x[3]))

    def plan_wind(self, T):
        """Expected average wind over the next T seconds."""
        return self.x[0:2] + self.x[2:4] * ou_mean_factor(T, self.tau)

    @property
    def bias(self):
        """Heading correction: compass bias plus the skid at the current turn
        rate. The simulators steer on heading + bias, so the guidance sees the
        estimated direction of travel through the air."""
        return float(self.x[5] + self.x[6] * self.rate)

    @property
    def airspeed(self):
        return float(self.x[4])

    @property
    def k(self):
        return float(self.x[6])

    def wind_sigma(self):
        return float(np.sqrt(self.P[0, 0] + self.P[1, 1]))


class FilterBank:
    """Multiple-model adaptive estimator over a list of filters. Each filter's
    weight is proportional to the likelihood of its own innovations,
        log L_j <- lambda log L_j + log N(y_j; 0, S_j),   lambda = e^{-dt/memory},
    so it is Bayes' rule with a memory of a few seconds. Outputs are the
    weighted averages of the filters' outputs."""

    def __init__(self, filters, memory=MEMORY):
        self.f = list(filters)
        self.memory = memory
        self.ll = np.zeros(len(self.f))
        self.mu = np.ones(len(self.f)) / len(self.f)

    def update(self, heading_meas, v_ground_meas, dt=0.1):
        lam = np.exp(-dt / self.memory)
        for j, f in enumerate(self.f):
            f.update(heading_meas, v_ground_meas, dt)
            if f.last is not None:
                y, Sy = f.last
                self.ll[j] = lam * self.ll[j] - 0.5 * (
                    y @ np.linalg.solve(Sy, y) + np.log(np.linalg.det(2.0 * np.pi * Sy)))
        w = np.exp(self.ll - self.ll.max())
        self.mu = w / w.sum()

    def _avg(self, fn):
        return sum(m * np.asarray(fn(f), float) for m, f in zip(self.mu, self.f))

    def estimate(self):
        return tuple(float(v) for v in self._avg(lambda f: f.estimate()))

    def plan_wind(self, T):
        return self._avg(lambda f: f.plan_wind(T))

    @property
    def bias(self):
        return float(self._avg(lambda f: f.bias))

    @property
    def airspeed(self):
        return float(self._avg(lambda f: f.airspeed))

    @property
    def k(self):
        return float(self._avg(lambda f: f.k))

    def wind_sigma(self):
        # The hold rule waits for the steady-air filter: a gust is never 'known'
        # better than its own variation, so the gust filter's sigma never falls.
        return self.f[0].wind_sigma()


class ForecastGuidance(G.OutAndBackGuidance):
    """The out-and-back law, planning with the forecast wind over the time to go
    instead of the wind right now."""

    def __init__(self, params, estimator, **kw):
        super().__init__(params, **kw)
        self.est = estimator
        self.v_z = params["v_z"]

    def command(self, state, target_xy, wind_vec, height):
        T = max(height, 0.0) / self.v_z
        return super().command(state, target_xy, self.est.plan_wind(T), height)


def estimator(va0):
    """Steps 1-2: the bank of a steady-air and a gusty-air skid-aware filter."""
    return FilterBank([SkidEKF(va0), SkidEKF(va0, gust_sigma=GUST_SIGMA)])


def controller(params, est):
    """Steps 3 and 5. Step 4 is the simulators' predict_tau (the vehicle's lag)."""
    return ForecastGuidance(params, est)


# ---------------------------------------------------------------------------
# Evaluation: the published law, the skid-aware filter alone, the merged
# algorithm, on seed sets 1 and 2 (seed set 0 chose the settings above).
# ---------------------------------------------------------------------------

CFG_KIN = ("ekf", "skid", "merged")
CFG_6 = ("ekf", "skid", "merged", "oracle")
NAMES = {"ekf": "EKF (published law)", "skid": "Skid-aware filter",
         "merged": "Merged algorithm", "oracle": "Oracle (true wind)"}


def _field(W, d, sd):
    # montecarlo.py's gusty field: shear plus OU gusts, the same for every config.
    return WindField(w_ref=W, dir_deg=np.degrees(d), gust_sigma=0.25 * W + 0.15, seed=sd + 1)


def _arm(cfg, p):
    """A config string: name[:opt=value...][/np]. Names: ekf, skid, merged.
    Options: rt (RATE_TAU), sig (GUST_SIGMA), mem (MEMORY), k (skid held fixed).
    '/np' flies it without the predictive law (6-DOF only)."""
    name, *opts = cfg.split("/")[0].split(":")
    o = dict(kv.split("=") for kv in opts)
    rt = float(o.get("rt", RATE_TAU))
    if name == "ekf":
        return K.WindEKF(va0=p["v_h"]), None
    if name == "skid":
        if "k" in o:
            return SkidEKF(p["v_h"], rate_tau=rt, k0=float(o["k"]), p_k=0.0, q_k=0.0), None
        return SkidEKF(p["v_h"], rate_tau=rt), None
    est = FilterBank([SkidEKF(p["v_h"], rate_tau=rt),
                      SkidEKF(p["v_h"], rate_tau=rt, gust_sigma=float(o.get("sig", GUST_SIGMA)))],
                     memory=float(o.get("mem", MEMORY)))
    return est, controller(p, est)


def _trial_kin(args):
    (i, wind, h, bias, W, d, sd), gusty, cfgs = args
    p = M.params()
    out = {}
    for cfg in cfgs:
        kw = dict(height0=h, dt=M.DT, gps_noise=M.GPS_NOISE, heading_bias_deg=bias, seed=sd)
        if gusty:
            kw["wind_true_fn"] = _field(W, d, sd)
        est, ctrl = _arm(cfg, p)
        out[cfg] = S.simulate(M.TARGET, wind, p, wind_estimator=est, controller=ctrl, **kw)["miss"]
    return i, out


def _trial_6(args):
    (i, wind, h, bias, W, d, sd), (V, x_trim, p, tau, gusty), cfgs = args
    out = {}
    for cfg in cfgs:
        kw = dict(height0=h, dt=M.DT, gps_noise=M.GPS_NOISE, seed=sd)
        if not cfg.endswith("/np"):
            kw.update(predict_tau=tau, predict_rate="track")
        if gusty:
            kw["wind_true_fn"] = _field(W, d, sd)
        if cfg == "oracle":
            est, ctrl = None, None
            kw.update(wind_assumed=wind, heading_bias_deg=0.0)
        else:
            est, ctrl = _arm(cfg, p)
            kw.update(wind_estimator=est, heading_bias_deg=bias)
        out[cfg] = X.simulate6(M.TARGET, wind, p, V, x_trim, controller=ctrl, **kw)["miss"]
        if est is not None:
            out["werr_" + cfg] = float(np.hypot(*(np.asarray(est.estimate()) - wind)))
        if cfg.startswith("skid"):
            out["k_" + cfg] = est.k
        if cfg == "merged":
            out["k"], out["mu"] = est.k, float(est.mu[1])
    return i, out


def _pool(fn, jobs):
    from multiprocessing import Pool
    with Pool(max((os.cpu_count() or 2) - 2, 1)) as pool:
        res = dict(pool.map(fn, jobs, chunksize=2))
    keys = res[0].keys()
    return {c: np.array([res[i][c] for i in range(len(jobs))]) for c in keys}


def run(n=150, seeds=(1, 2), loadings=(0.8, 2.0), cache="_merged.npz"):
    if os.path.exists(cache):
        z = np.load(cache, allow_pickle=True)
        return z["res"].item(), z["info"].item()
    t0 = time.time()
    res, info = {}, {}
    six = {}
    for L in (M.LOADING,) + tuple(loadings):
        V, idp, p = X.setup(L)
        tau, _ = X.path_lag(V, idp["trim"]["x"], p["v_h"] / p["R"])
        six[L] = (V, idp["trim"]["x"], p, tau)
        info[L] = dict(tau=tau, beta=idp["turn"]["beta"], R=p["R"], v_h=p["v_h"],
                       k_id=float(np.radians(idp["turn"]["beta"]) / (p["v_h"] / p["R"])))
    for s in seeds:
        dr = M.draws(n, s)
        for env in ("steady", "gusty"):
            res[("kin", env, s)] = _pool(_trial_kin, [(d, env == "gusty", CFG_KIN) for d in dr])
            res[("6dof", env, s, M.LOADING)] = _pool(
                _trial_6, [(d, six[M.LOADING] + (env == "gusty",), CFG_6) for d in dr])
    for L in loadings:
        dr = M.draws(n, seeds[0])
        for env in ("steady", "gusty"):
            res[("6dof", env, seeds[0], L)] = _pool(
                _trial_6, [(d, six[L] + (env == "gusty",), CFG_6) for d in dr])
    np.savez(cache, res=np.array(res, dtype=object), info=np.array(info, dtype=object))
    print("  flown in %.0fs" % (time.time() - t0))
    return res, info


def _paired(a, b):
    """b against a: closer count, median reduction with 95% bootstrap CI, mean +/- SE."""
    red = a - b
    lo, hi = M._boot_ci(red)
    return (int(np.sum(red > 0)), len(red), float(np.median(red)), lo, hi,
            float(red.mean()), float(red.std(ddof=1) / np.sqrt(len(red))))


def report(res, info):
    def rows(key, cfgs):
        r = res[key]
        for c in cfgs:
            a = r[c]
            lo, hi = M._boot_ci(a)
            print("    %-24s %5.2f (%5.2f-%5.2f)   %6.2f   %5.2f +/- %.2f"
                  % (NAMES[c], np.median(a), lo, hi, np.percentile(a, 90), a.mean(),
                     a.std(ddof=1) / np.sqrt(len(a))))
        for a, b in (("ekf", "merged"), ("skid", "merged"), ("ekf", "skid"))\
                + ((("oracle", "merged"),) if "oracle" in cfgs else ()):
            cl, n, med, lo, hi, mn, se = _paired(r[a], r[b])
            print("    paired: %-6s over %-6s closer in %3d/%d, median reduction %5.2f m "
                  "(95%% CI %5.2f-%5.2f), mean reduction %5.2f +/- %.2f m"
                  % (b, a, cl, n, med, lo, hi, mn, se))

    print("\n  MERGED ALGORITHM  (settings from seed set 0; N=150 per seed set)")
    d = info[M.LOADING]
    print("  6-DOF airframe: path lag %.2f s, full-brake sideslip %.1f deg, R %.2f m;"
          " identified skid coefficient beta/omega = %.3f s" % (d["tau"], d["beta"], d["R"], d["k_id"]))
    print("  config                     median (95% CI)        90th    mean +/- SE")
    for key in sorted(res, key=lambda k: (k[0] != "kin", k[2], k[1] != "steady", k[3:])):
        model = "kinematic model" if key[0] == "kin" else "6-DOF airframe, loading %.2f" % key[3]
        print("\n  %s, %s wind, seed set %d" % (model, key[1], key[2]))
        rows(key, CFG_KIN if key[0] == "kin" else CFG_6)
        r = res[key]
        if key[0] == "6dof":
            for lab, kk in (("skid-aware filter", "k_skid"), ("merged bank", "k")):
                q = np.percentile(r[kk], [25, 50, 75])
                print("    learned skid coefficient k, %s: median %.3f s (IQR %.3f to %.3f);"
                      " identified %.3f s" % (lab, q[1], q[0], q[2], info[key[3]]["k_id"]))
            print("    gust-model weight at touchdown: median %.2f" % np.median(r["mu"]))
            if key[1] == "steady":
                print("    wind error at touchdown, m/s (median): EKF %.2f, skid-aware %.2f, merged %.2f"
                      % tuple(np.median(r["werr_" + c]) for c in ("ekf", "skid", "merged")))
    # The two held-out seed sets are independent draws: pool them.
    print("\n  POOLED, seed sets %s (N=%d): merged over skid-aware filter (the gust layer)"
          % ("+".join(str(k[2]) for k in res if k[:2] == ("kin", "gusty")),
             sum(len(res[k]["ekf"]) for k in res if k[:2] == ("kin", "gusty"))))
    for model, env in (("kin", "steady"), ("kin", "gusty"), ("6dof", "steady"), ("6dof", "gusty")):
        keys = [k for k in res if k[0] == model and k[1] == env and (model == "kin" or k[3] == M.LOADING)]
        a = np.concatenate([res[k]["skid"] for k in keys])
        b = np.concatenate([res[k]["merged"] for k in keys])
        cl, n, med, lo, hi, mn, se = _paired(a, b)
        print("    %-9s %-6s closer in %3d/%d, median reduction %5.2f m (95%% CI %5.2f-%5.2f),"
              " mean reduction %5.2f +/- %.2f m" % (model, env, cl, n, med, lo, hi, mn, se))


def _line(name, a, base=None):
    s = "    %-28s median %5.2f  90th %6.2f  mean %5.2f" % (name, np.median(a), np.percentile(a, 90), a.mean())
    if base is not None:
        cl, n, med, lo, hi, mn, se = _paired(base, a)
        s += "  | closer in %3d/%d, median red %5.2f (%5.2f-%5.2f), mean red %5.2f +/- %.2f" % (
            cl, n, med, lo, hi, mn, se)
    return s


def _six(L=None):
    V, idp, p = X.setup(M.LOADING if L is None else L)
    tau, _ = X.path_lag(V, idp["trim"]["x"], p["v_h"] / p["R"])
    return (V, idp["trim"]["x"], p, tau)


def tune(n=150, seed=0):
    """Seed set 0 only. The skid term's rate filter on the 6-DOF airframe; the
    gust model's sigma and the bank's memory on the kinematic model in gusts,
    with a check that each costs nothing in steady wind."""
    dr = M.draws(n, seed)
    six = _six()
    print("\n  MERGED ALGORITHM: TUNING  (seed set %d, N=%d; paired against the first row)" % (seed, n))
    print("\n  turn-rate filter of the skid term, 6-DOF airframe, steady wind, predictive law")
    cfgs = ["ekf"] + ["skid:rt=%g" % t for t in (0.1, 0.2, 0.3, 0.5, 0.8, round(six[3], 2), 2.0)]
    r = _pool(_trial_6, [(d, six + (False,), cfgs) for d in dr])
    for c in cfgs:
        print(_line("EKF" if c == "ekf" else "skid-aware, rate filter %s s" % c.split("=")[1],
                    r[c], None if c == "ekf" else r["ekf"])
              + ("" if c == "ekf" else "  | learned k median %.3f s" % np.median(r["k_" + c])))
    V, idp, p = X.setup()
    print("    identified skid coefficient %.3f s"
          % (np.radians(idp["turn"]["beta"]) / (p["v_h"] / p["R"])))
    for env in ("gusty", "steady"):
        print("\n  gust model sigma (m/s), kinematic model, %s wind" % env)
        cfgs = ["skid"] + ["merged:sig=%g" % g for g in (0.3, 0.5, 0.8, 1.2)]
        r = _pool(_trial_kin, [(d, env == "gusty", cfgs) for d in dr])
        for c in cfgs:
            print(_line("skid-aware" if c == "skid" else "merged, sigma %s" % c.split("=")[1],
                        r[c], None if c == "skid" else r["skid"]))
    print("\n  bank memory (s), kinematic model, gusty wind")
    cfgs = ["skid"] + ["merged:mem=%g" % m for m in (2, 5, 10, 20)]
    r = _pool(_trial_kin, [(d, True, cfgs) for d in dr])
    for c in cfgs:
        print(_line("skid-aware" if c == "skid" else "merged, memory %s s" % c.split("=")[1],
                    r[c], None if c == "skid" else r["skid"]))


def ablate(n=150, seed=1):
    """Seed set 1, 6-DOF airframe. Which part does what: filter x predictive law,
    and the skid coefficient learned, held at its identified value, or reversed."""
    dr = M.draws(n, seed)
    six = _six()
    V, idp, p = X.setup()
    k_id = float(np.radians(idp["turn"]["beta"]) / (p["v_h"] / p["R"]))
    print("\n  MERGED ALGORITHM: ABLATION  (6-DOF airframe, seed set %d, N=%d)" % (seed, n))
    names = {"ekf/np": "EKF, no prediction", "ekf": "EKF, predictive",
             "skid/np": "skid-aware, no prediction", "skid": "skid-aware, predictive",
             "merged/np": "merged, no prediction", "merged": "merged, predictive",
             "skid:k=%.3f" % k_id: "skid held at identified k",
             "skid:k=%.3f" % -k_id: "skid held at reversed k"}
    for env in ("steady", "gusty"):
        print("\n  %s wind (paired against EKF, predictive)" % env)
        cfgs = list(names)
        r = _pool(_trial_6, [(d, six + (env == "gusty",), cfgs) for d in dr])
        for c in cfgs:
            print(_line(names[c], r[c], None if c == "ekf" else r["ekf"]))
    print("  identified skid coefficient %.3f s" % k_id)


def figure(res, info, seed=1, path_out="../figures/merged.png"):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    INK, INK2, INK3, LINE = "#12181C", "#46545C", "#74848C", "#DDE2E4"
    COL = {"ekf": "#74848C", "skid": "#2a78d6", "merged": "#8b5cf6", "oracle": INK}
    fig, axes = plt.subplots(1, 2, figsize=(9.6, 3.9), dpi=200)
    panels = (("kinematic model", [("kin", "steady", seed), ("kin", "gusty", seed)], CFG_KIN),
              ("6-DOF airframe (Snowflake, Froude-scaled)",
               [("6dof", "steady", seed, M.LOADING), ("6dof", "gusty", seed, M.LOADING)], CFG_6))
    for ax, (title, keys, cfgs) in zip(axes, panels):
        w = 0.8 / len(cfgs)
        for g, key in enumerate(keys):
            for j, c in enumerate(cfgs):
                a = res[key][c]
                x = g + (j - (len(cfgs) - 1) / 2) * w
                lo, hi = M._boot_ci(a, reps=4000)
                med, p90 = np.median(a), np.percentile(a, 90)
                hollow = c == "oracle"
                ax.plot([x, x], [lo, hi], color=COL[c], lw=2, solid_capstyle="round")
                ax.plot([x], [med], marker="o", ms=7, ls="none", mec=COL[c], mew=2,
                        mfc="white" if hollow else COL[c], label=NAMES[c] if g == 0 else None)
                ax.plot([x], [p90], marker="_", ms=11, mew=2, ls="none", color=COL[c])
                if c == "merged":
                    ax.annotate("%.2f" % med, (x, med), xytext=(7, -3), textcoords="offset points",
                                fontsize=8, color=INK)
        ax.plot([], [], marker="o", ms=7, ls="none", color=INK2, label="median, 95% CI")
        ax.plot([], [], marker="_", ms=11, mew=2, ls="none", color=INK2, label="90th percentile")
        ax.set_xticks(range(len(keys)))
        ax.set_xticklabels(["steady wind", "gusts + shear"], fontsize=9, color=INK2)
        ax.set_xlim(-0.6, len(keys) - 0.4)
        ax.set_ylim(bottom=0)
        ax.set_title(title, fontsize=10, color=INK, loc="left")
        ax.set_ylabel("miss distance (m)", fontsize=9.5, color=INK2)
        ax.grid(True, axis="y", color=LINE, lw=0.6)
        ax.tick_params(colors=INK3, labelsize=8.5)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        for s in ("left", "bottom"):
            ax.spines[s].set_color(LINE)
    h, lab = axes[1].get_legend_handles_labels()
    fig.legend(h, lab, loc="lower center", ncol=6, fontsize=8, frameon=False,
               bbox_to_anchor=(0.5, -0.07))
    fig.tight_layout()
    fig.savefig(path_out, facecolor="white", bbox_inches="tight")
    print("  wrote", path_out)


PANEL_NAMES = {"ekf": "EKF", "skid": "Skid-aware filter", "merged": "Merged algorithm",
               "oracle": "Oracle"}


def figure_panels(res, info, seed=1, stem="../figures/merged"):
    """The two panels of merged.png as separate, title-less files (merged_kin.png,
    merged_6dof.png), for subfigures in synopsis.tex."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    INK, INK2, INK3, LINE = "#12181C", "#46545C", "#74848C", "#DDE2E4"
    COL = {"ekf": "#74848C", "skid": "#2a78d6", "merged": "#8b5cf6", "oracle": INK}
    panels = (("kin", [("kin", "steady", seed), ("kin", "gusty", seed)], CFG_KIN),
              ("6dof", [("6dof", "steady", seed, M.LOADING), ("6dof", "gusty", seed, M.LOADING)],
               CFG_6))
    for name, keys, cfgs in panels:
        fig, ax = plt.subplots(figsize=(4.8, 4.1), dpi=200)
        w = 0.8 / len(cfgs)
        for g, key in enumerate(keys):
            for j, c in enumerate(cfgs):
                a = res[key][c]
                x = g + (j - (len(cfgs) - 1) / 2) * w
                lo, hi = M._boot_ci(a, reps=4000)
                med, p90 = np.median(a), np.percentile(a, 90)
                ax.plot([x, x], [lo, hi], color=COL[c], lw=2, solid_capstyle="round")
                ax.plot([x], [med], marker="o", ms=7, ls="none", mec=COL[c], mew=2,
                        mfc="white" if c == "oracle" else COL[c],
                        label=PANEL_NAMES[c] if g == 0 else None)
                ax.plot([x], [p90], marker="_", ms=11, mew=2, ls="none", color=COL[c])
                if c == "merged":
                    ax.annotate("%.2f" % med, (x, med), xytext=(7, -3), textcoords="offset points",
                                fontsize=8, color=INK)
        ax.plot([], [], marker="o", ms=7, ls="none", color=INK2, label="median, 95% CI")
        ax.plot([], [], marker="_", ms=11, mew=2, ls="none", color=INK2, label="90th percentile")
        ax.set_xticks(range(len(keys)))
        ax.set_xticklabels(["steady wind", "gusty wind"], fontsize=9, color=INK2)
        ax.set_xlim(-0.6, len(keys) - 0.4)
        ax.set_ylim(bottom=0)
        ax.set_ylabel("miss distance (m)", fontsize=9.5, color=INK2)
        ax.grid(True, axis="y", color=LINE, lw=0.6)
        ax.tick_params(colors=INK3, labelsize=8.5)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        for s in ("left", "bottom"):
            ax.spines[s].set_color(LINE)
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=3, fontsize=8,
                  frameon=False)
        fig.tight_layout()
        fig.savefig("%s_%s.png" % (stem, name), facecolor="white", bbox_inches="tight")
        plt.close(fig)
        print("  wrote %s_%s.png" % (stem, name))


if __name__ == "__main__":
    os.makedirs("../figures", exist_ok=True)
    if len(sys.argv) > 1 and sys.argv[1] == "tune":
        tune()
    elif len(sys.argv) > 1 and sys.argv[1] == "panels":
        res, info = run()
        figure_panels(res, info)
    elif len(sys.argv) > 1 and sys.argv[1] == "ablate":
        ablate()
    else:
        res, info = run()
        report(res, info)
        figure(res, info)
