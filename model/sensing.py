"""
Active sensing -- flying to be seen clearly.

The EKF (ekf.py) can only separate wind from airspeed and compass bias when the
parafoil TURNS: on a straight leg a 1 m/s headwind and a 1 m/s airspeed error
produce exactly the same GPS reading, so the two are confounded and the filter
cannot tell them apart. Turning rotates the airspeed contribution while the wind
stays fixed in the world, and the confusion breaks.

This module makes that precise and then uses it. "Dual control" is the idea that
a controller has two jobs at once -- make progress AND gather information -- and
that early on, when the wind estimate is still poor, it can be worth spending a
little progress to learn the wind faster, because every later decision rides on
that estimate.

Two parts:

1.  HOW MUCH a manoeuvre reveals, as a number. One EKF measurement contributes
    H^T R^-1 H to the Fisher information of the state; summed over a heading
    schedule that gives a 4x4 information matrix whose size measures how
    observable the whole state (wind, airspeed, bias) is. A straight line makes
    it singular; turning fills it in.

2.  WHETHER a deliberate scan pays off. A short alternating-turn preamble flown
    before the normal descent converges the wind estimate sooner; we measure the
    estimate error against a straight and a steady-circle leg to see by how much.
"""

import numpy as np

import ekf as K


def _H(heading, va, bias=0.0):
    """EKF measurement Jacobian at one heading (rows: GPS vx, vy)."""
    th = heading + bias
    c, s = np.cos(th), np.sin(th)
    return np.array([[1.0, 0.0, c, -va * s],
                     [0.0, 1.0, s,  va * c]])


def information_matrix(headings, va, bias=0.0, r_gps=0.25):
    """Fisher information accumulated over a heading schedule.

    I = sum_k H_k^T R^-1 H_k,  R = r_gps^2 * I.  A larger I (bigger determinant,
    bigger smallest eigenvalue) means the state is more observable from that
    manoeuvre. Order of the state is [wx, wy, va, bias].
    """
    Rinv = np.eye(2) / (r_gps ** 2)
    I = np.zeros((4, 4))
    for th in headings:
        H = _H(th, va, bias)
        I += H.T @ Rinv @ H
    return I


def observability(headings, va, bias=0.0, r_gps=0.25):
    """Scalar scores for a manoeuvre: (det, smallest eigenvalue) of I.

    The smallest eigenvalue is the honest one -- it is the information in the
    WORST-observed direction, and on a straight line that direction (wind along
    track vs airspeed) collapses to zero.
    """
    I = information_matrix(headings, va, bias, r_gps)
    ev = np.linalg.eigvalsh(I)
    return float(np.linalg.det(I)), float(ev[0])


# ---------------------------------------------------------------------------
# Heading profiles to compare
# ---------------------------------------------------------------------------

def profile(kind, n, dt, omega, turns_per=1.0):
    """A heading schedule of n steps. omega is the max turn rate (rad/s)."""
    k = np.arange(n)
    if kind == "straight":
        return np.zeros(n)
    if kind == "circle":
        return omega * dt * k
    if kind == "weave":                      # alternate +/- at a fixed period
        period = max(int(round((2 * np.pi / omega) / dt / 2)), 2)
        sign = np.where((k // period) % 2 == 0, 1.0, -1.0)
        return np.cumsum(sign * omega * dt)
    if kind == "figure8":                    # sinusoidal turn rate
        return np.cumsum(omega * np.sin(2 * np.pi * turns_per * k / n) * dt)
    raise ValueError(kind)


# ---------------------------------------------------------------------------
# Does turning actually converge the EKF faster? (filter-only Monte Carlo)
# ---------------------------------------------------------------------------

def ekf_convergence(kind, params, wind=(1.8, 0.8), bias_deg=8.0, height=40.0,
                    dt=0.1, trials=40, seed=0):
    """Fly a heading profile in a known wind, feed the EKF synthetic GPS +
    compass, and return the median wind-estimate error against time.

    Nothing here steers to a target -- it isolates the estimator so the only
    difference between profiles is the manoeuvre's information content.
    """
    v_h, v_z, R = params["v_h"], params["v_z"], params["R"]
    omega = v_h / R
    n = int((height / v_z) / dt)
    heads = profile(kind, n, dt, omega)
    bias = np.radians(bias_deg)
    w = np.asarray(wind, float)

    errs = np.zeros((trials, n))
    for tr in range(trials):
        rng = np.random.default_rng(seed * 101 + tr)
        f = K.WindEKF(va0=v_h)
        for i, th in enumerate(heads):
            v_ground = np.array([v_h * np.cos(th), v_h * np.sin(th)]) + w
            th_meas = th + bias + rng.normal(0, np.radians(3.0))
            vg_meas = v_ground + rng.normal(0, 0.25, 2)
            f.update(th_meas, vg_meas, dt)
            errs[tr, i] = np.hypot(f.x[0] - w[0], f.x[1] - w[1])
    return np.arange(n) * dt, np.median(errs, axis=0)


# ---------------------------------------------------------------------------

def _report(params):
    v_h, v_z, R = params["v_h"], params["v_z"], params["R"]
    omega = v_h / R
    n, dt = 200, 0.1
    print("  manoeuvre information over %.0f s (det I, smallest eigenvalue):"
          % (n * dt))
    for kind in ("straight", "circle", "weave", "figure8"):
        heads = profile(kind, n, dt, omega)
        det, lmin = observability(heads, v_h)
        print("    %-9s  det %10.2e   lambda_min %8.3f" % (kind, det, lmin))

    print("\n  median wind-estimate error (m/s) along the descent:")
    ts = {}
    for kind in ("straight", "circle", "weave"):
        t, e = ekf_convergence(kind, params)
        ts[kind] = (t, e)
        # error at 2 s, 5 s, 10 s, and final
        idx = [int(s / 0.1) for s in (2, 5, 10)] + [-1]
        vals = [e[min(i, len(e) - 1)] for i in idx]
        print("    %-9s  2s %.2f   5s %.2f   10s %.2f   final %.2f"
              % (kind, *vals))

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(7.0, 4.6), dpi=170)
        for kind, col in (("straight", "#F0407A"), ("circle", "#B07A00"),
                          ("weave", "#1C6B7C")):
            t, e = ts[kind]
            ax.plot(t, e, color=col, lw=1.8, label=kind)
        ax.set_xlabel("time since release (s)")
        ax.set_ylabel("median wind-estimate error (m/s)")
        ax.set_title("Turning is what makes the wind observable", loc="left",
                     fontsize=11)
        ax.legend(fontsize=9)
        fig.tight_layout()
        out = "../figures/active_sensing.png"
        fig.savefig(out)
        print("\n  wrote", out)
    except Exception as e:
        print("  (plot skipped:", e, ")")


if __name__ == "__main__":
    import parafoil as PF
    E, vh, vz = PF.glide_state(1.2, 1.0, 0.80, 0.27)
    R = PF.turn_radius(vh, bank_deg=20.0)
    params = dict(v_h=vh, v_z=vz, R=R)
    _report(params)
