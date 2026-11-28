"""
Six-degree-of-freedom parafoil model: does the guidance survive real dynamics?

The guidance and the wind filter were designed on a kinematic model (sim.py):
constant airspeed and sink, a turn is a rate limit, heading is the direction of
travel through the air. A real parafoil does none of that exactly. It rolls into
a turn and sinks faster while it is there, it sideslips, it pitches, the payload
swings, and the canopy drags a large mass of accelerated air with it. This file
flies the SAME guidance and the SAME filter on a rigid-body model with all of
those effects, and measures how far the results move.

The model
---------
Slegers, N. J. & Yakimenko, O. A. (2009). Optimal control for terminal guidance
of autonomous parafoils. 20th AIAA Aerodynamic Decelerator Systems Technology
Conference, Seattle, AIAA 2009-2958. Section IV.A, Eqs. (12)-(27).

The canopy and payload are one rigid body with its origin at the system mass
centre (x forward, z down). State:

    N, E, D          position, north-east-down, m
    phi, theta, psi  roll, pitch, yaw (3-2-1 Euler angles)
    u, v, w          body-frame velocity, m/s
    p, q, r          body-frame angular rate, rad/s

Loads are weight, aerodynamics (canopy and payload lumped into standard
derivatives, Eqs. 17-18) and the canopy's apparent mass and inertia (Eqs.
19-24, after Lissaman & Brown 1993), giving the 6x6 system of Eq. (25):

    [ m I + Ia        -Ia S(r)          ] [ dv/dt ]   [ F ]
    [ S(r) Ia    J + Ii - S(r) Ia S(r)  ] [ dw/dt ] = [ M ]

with r the vector from the mass centre to the apparent-mass centre, Ia and Ii
the apparent mass and inertia rotated through the canopy incidence. The matrix
is constant in the body frame, so it is inverted once.

One sign differs from the printed Eq. (27): the wind term of the moment is
taken as -S(r) Ia S(w) W, the moment about the mass centre of the force term
-Ia S(w) W in Eq. (26), which is how it follows from the apparent-mass momentum.
It is not negligible: check_wind_sign() puts the two landing points 3.2 m
apart after a 20 s full-brake turn in 3 m/s wind.

Parameters: the paper's Appendix, for the NPS "Snowflake" (2.4 kg, 1 m^2),
converted to SI. The paper prints the inertias in slug*m^2; only slug*ft^2 fits
the vehicle (a 0.3 kg canopy 1.1 m above the mass centre alone gives
~0.4 kg m^2), so slug*ft^2 is used. With the published coefficients the model
trims at 7.9 m/s against the paper's stated 24 ft/s (7.3 m/s); trim() reports it.

Scaling
-------
The paper's vehicle is loaded at 2.3 kg/m^2; the project's design point is 1.2.
Froude scaling keeps the dynamics similar: lengths x L, masses x L^3, inertias
x L^5, speeds x sqrt(L), times x sqrt(L), every coefficient unchanged. vehicle()
picks L so the wing loading matches. (Reynolds number is not matched; at these
sizes it changes the coefficients little, but it is not zero.)

How the guidance flies it
-------------------------
Nothing in guidance.py or ekf.py is changed. A team with hardware would measure
three numbers from flight: straight-glide airspeed and sink, and the turn rate
at full brake. identify() measures exactly those on this model and hands them
to the guidance as v_h, v_z, R. The turn command maps to the asymmetric brake,
delta = -turn (left turn = negative), through a servo lag. The guidance sees
GNSS position and velocity, altitude, and a magnetometer yaw fused with a rate
gyro (as sim.py); the filter sees what it sees in sim.py.

What the kinematic model leaves out, and this one has: the roll-in lag of every
turn, extra sink while turning (the time budget is computed from straight-glide
sink), sideslip (yaw is not the direction of travel), and payload pendulum.
"""

import math

import numpy as np

import guidance as G

RHO, GRAV = 1.225, 9.81
SLUG, FT = 14.5939029, 0.3048

# --- Slegers & Yakimenko (2009), Appendix, as printed (imperial) -------------
SNOWFLAKE = dict(
    m=0.162,                 # slug
    S=11.0,                  # ft^2
    b=4.45, c=2.47,          # ft
    gamma_deg=-12.0,         # canopy incidence
    Ixx=0.312, Iyy=0.296, Izz=0.039, Ixz=0.022,   # slug ft^2 (see docstring)
    A=0.008, B=0.0022, C=0.029,                   # apparent mass, slug
    P=0.04, Q=0.10, R=0.0018,                     # apparent inertia, slug ft^2
    xBM=0.15, zBM=-3.64,     # ft, mass centre -> apparent-mass centre
    Va_ref=24.0,             # ft/s, stated steady airspeed
)
COEF = dict(CD0=0.25, CDa2=0.12, CYb=-0.23, CL0=0.091, CLa=0.90,
            Cm0=0.35, Cma=-0.72, Cmq=-1.49,
            Clb=-0.036, Clp=-0.84, Clr=-0.082, Clda=-0.0035,
            Cnb=-0.0015, Cnp=-0.082, Cnr=-0.27, Cnda=0.0115)


def _skew(a):
    return np.array([[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]])


def vehicle(loading=None, scale=None):
    """The Snowflake in SI, Froude-scaled. loading (kg/m^2) picks the scale;
    with neither argument it is full size."""
    s = SNOWFLAKE
    m0, S0 = s["m"] * SLUG, s["S"] * FT ** 2
    if scale is None:
        scale = 1.0 if loading is None else loading / (m0 / S0)
    L = float(scale)
    I_si = SLUG * FT ** 2
    gam = np.radians(s["gamma_deg"])
    cg, sg = np.cos(gam), np.sin(gam)
    T_bp = np.array([[cg, 0.0, -sg], [0.0, 1.0, 0.0], [sg, 0.0, cg]])   # body -> canopy
    Ia = T_bp.T @ np.diag([s["A"], s["B"], s["C"]]) @ T_bp * SLUG * L ** 3
    Ii = T_bp.T @ np.diag([s["P"], s["Q"], s["R"]]) @ T_bp * I_si * L ** 5
    J = np.array([[s["Ixx"], 0.0, s["Ixz"]], [0.0, s["Iyy"], 0.0],
                  [s["Ixz"], 0.0, s["Izz"]]]) * I_si * L ** 5
    r = np.array([s["xBM"], 0.0, s["zBM"]]) * FT * L
    m = m0 * L ** 3
    Sr = _skew(r)
    Mm = np.block([[m * np.eye(3) + Ia, -Ia @ Sr],
                   [Sr @ Ia, J + Ii - Sr @ Ia @ Sr]])
    Minv = np.linalg.inv(Mm)
    V = dict(m=m, S=S0 * L ** 2, b=s["b"] * FT * L, c=s["c"] * FT * L,
             J=J, Ia=Ia, Ii=Ii, r=r, Minv=Minv, scale=L,
             loading=m / (S0 * L ** 2), Va_ref=s["Va_ref"] * FT * np.sqrt(L),
             coef=dict(COEF), wind_sign=-1.0)
    # Plain-float copies for the scalar derivs().
    V["_c"] = dict(m=float(m), S=float(V["S"]), b=float(V["b"]), c=float(V["c"]),
                   r=tuple(float(a) for a in r),
                   Ia=tuple(tuple(float(a) for a in row) for row in Ia),
                   JI=tuple(tuple(float(a) for a in row) for row in J + Ii),
                   Minv=tuple(tuple(float(a) for a in row) for row in Minv))
    return V


# ---------------------------------------------------------------------------
# Equations of motion
# ---------------------------------------------------------------------------

def _T_ib(phi, th, psi):
    """Inertial -> body rotation, Eq. (12)."""
    cf, sf, ct, st, cp, sp = (np.cos(phi), np.sin(phi), np.cos(th), np.sin(th),
                              np.cos(psi), np.sin(psi))
    return np.array([
        [ct * cp, ct * sp, -st],
        [sf * st * cp - cf * sp, sf * st * sp + cf * cp, sf * ct],
        [cf * st * cp + sf * sp, cf * st * sp - sf * cp, cf * ct]])


def derivs(x, delta, W, V):
    """State derivative. x as in the module docstring, delta the asymmetric
    brake in [-1, 1] (delta_a / d), W the wind in NED (m/s), V a vehicle().

    Scalar arithmetic throughout: on 3-vectors numpy's call overhead costs
    ten times the arithmetic. derivs_reference() below is the same equations
    written with numpy, kept as the readable version and as a test oracle."""
    _, _, _, phi, th, psi, u, v, w, p, q, r = (float(a) for a in x)
    k, cst = V["coef"], V["_c"]
    cf, sf, ct, st, cp, sp = (math.cos(phi), math.sin(phi), math.cos(th),
                              math.sin(th), math.cos(psi), math.sin(psi))
    t11, t12, t13 = ct * cp, ct * sp, -st
    t21, t22, t23 = sf * st * cp - cf * sp, sf * st * sp + cf * cp, sf * ct
    t31, t32, t33 = cf * st * cp + sf * sp, cf * st * sp - sf * cp, cf * ct
    WN, WE, WD = float(W[0]), float(W[1]), float(W[2])
    wbx = t11 * WN + t12 * WE + t13 * WD
    wby = t21 * WN + t22 * WE + t23 * WD
    wbz = t31 * WN + t32 * WE + t33 * WD
    ur, vr, wr = u - wbx, v - wby, w - wbz
    Va = math.sqrt(ur * ur + vr * vr + wr * wr)
    alpha = math.atan2(wr, ur)
    beta = math.asin(max(-1.0, min(1.0, vr / max(Va, 1e-9))))
    qS = 0.5 * RHO * Va * Va * cst["S"]
    b, c = cst["b"], cst["c"]
    CL = k["CL0"] + k["CLa"] * alpha
    CD = k["CD0"] + k["CDa2"] * alpha * alpha
    ca, sa = math.cos(alpha), math.sin(alpha)
    m, mg = cst["m"], cst["m"] * GRAV
    Fx = qS * (-CD * ca + CL * sa) - mg * st
    Fy = qS * k["CYb"] * beta + mg * sf * ct
    Fz = qS * (-CD * sa - CL * ca) + mg * cf * ct
    hb, hc = b / (2.0 * Va), c / (2.0 * Va)
    Mx = qS * b * (k["Clb"] * beta + hb * k["Clp"] * p + hb * k["Clr"] * r + k["Clda"] * delta)
    My = qS * c * (k["Cm0"] + k["Cma"] * alpha + hc * k["Cmq"] * q)
    Mz = qS * b * (k["Cnb"] * beta + hb * k["Cnp"] * p + hb * k["Cnr"] * r + k["Cnda"] * delta)
    # -m w x v
    Fx -= m * (q * w - r * v); Fy -= m * (r * u - p * w); Fz -= m * (p * v - q * u)
    rx, ry, rz = cst["r"]
    # vbar = v_rel + w x r ; Pam = Ia vbar ; wW = Ia (w x Wb)
    vbx = ur + (q * rz - r * ry); vby = vr + (r * rx - p * rz); vbz = wr + (p * ry - q * rx)
    (a11, a12, a13), (a21, a22, a23), (a31, a32, a33) = cst["Ia"]
    Px = a11 * vbx + a12 * vby + a13 * vbz
    Py = a21 * vbx + a22 * vby + a23 * vbz
    Pz = a31 * vbx + a32 * vby + a33 * vbz
    cx, cy, cz = q * wbz - r * wby, r * wbx - p * wbz, p * wby - q * wbx
    Wx = a11 * cx + a12 * cy + a13 * cz
    Wy = a21 * cx + a22 * cy + a23 * cz
    Wz = a31 * cx + a32 * cy + a33 * cz
    # - w x Pam - wW
    wpx, wpy, wpz = q * Pz - r * Py, r * Px - p * Pz, p * Py - q * Px
    Fx -= wpx + Wx; Fy -= wpy + Wy; Fz -= wpz + Wz
    # moments: - w x (J w) - r x (w x Pam) - w x (Ii w) + sign * r x wW
    (j11, j12, j13), (j21, j22, j23), (j31, j32, j33) = cst["JI"]      # J + Ii
    Jx = j11 * p + j12 * q + j13 * r
    Jy = j21 * p + j22 * q + j23 * r
    Jz = j31 * p + j32 * q + j33 * r
    Mx -= q * Jz - r * Jy; My -= r * Jx - p * Jz; Mz -= p * Jy - q * Jx
    Mx -= ry * wpz - rz * wpy; My -= rz * wpx - rx * wpz; Mz -= rx * wpy - ry * wpx
    s = V["wind_sign"]
    Mx += s * (ry * Wz - rz * Wy); My += s * (rz * Wx - rx * Wz); Mz += s * (rx * Wy - ry * Wx)
    rhs = (Fx, Fy, Fz, Mx, My, Mz)
    acc = [sum(mi * fi for mi, fi in zip(row, rhs)) for row in cst["Minv"]]
    tt = st / ct
    out = np.empty(12)
    out[0] = t11 * u + t21 * v + t31 * w
    out[1] = t12 * u + t22 * v + t32 * w
    out[2] = t13 * u + t23 * v + t33 * w
    out[3] = p + (q * sf + r * cf) * tt
    out[4] = q * cf - r * sf
    out[5] = (q * sf + r * cf) / ct
    out[6:12] = acc
    return out


def derivs_reference(x, delta, W, V):
    """derivs() written with numpy: the readable form, and its test oracle."""
    phi, th, psi = x[3:6]
    vb, w = x[6:9], x[9:12]
    k = V["coef"]
    T = _T_ib(phi, th, psi)
    Wb = T @ W
    vr = vb - Wb
    Va = float(np.sqrt(vr @ vr))
    alpha = np.arctan2(vr[2], vr[0])
    beta = np.arcsin(np.clip(vr[1] / max(Va, 1e-9), -1.0, 1.0))
    qS = 0.5 * RHO * Va * Va * V["S"]
    b, c = V["b"], V["c"]
    CL = k["CL0"] + k["CLa"] * alpha
    CD = k["CD0"] + k["CDa2"] * alpha * alpha
    ca, sa = np.cos(alpha), np.sin(alpha)
    Fa = qS * np.array([-CD * ca + CL * sa, k["CYb"] * beta, -CD * sa - CL * ca])
    m = V["m"]
    Fg = m * GRAV * np.array([-np.sin(th), np.sin(phi) * np.cos(th), np.cos(phi) * np.cos(th)])
    hb, hc = b / (2.0 * Va), c / (2.0 * Va)
    p, q, r = w
    Ma = qS * np.array([
        b * (k["Clb"] * beta + hb * k["Clp"] * p + hb * k["Clr"] * r + k["Clda"] * delta),
        c * (k["Cm0"] + k["Cma"] * alpha + hc * k["Cmq"] * q),
        b * (k["Cnb"] * beta + hb * k["Cnp"] * p + hb * k["Cnr"] * r + k["Cnda"] * delta)])
    Ia, Ii, rb = V["Ia"], V["Ii"], V["r"]
    vbar = vr + np.cross(w, rb)                 # apparent-mass centre, through the air
    Pam = Ia @ vbar
    wW = Ia @ np.cross(w, Wb)
    F = Fa + Fg - m * np.cross(w, vb) - np.cross(w, Pam) - wW
    M = (Ma - np.cross(w, V["J"] @ w) - np.cross(rb, np.cross(w, Pam))
         - np.cross(w, Ii @ w) + V["wind_sign"] * np.cross(rb, wW))
    acc = V["Minv"] @ np.concatenate([F, M])
    sf, cf, tt = np.sin(phi), np.cos(phi), np.tan(th)
    euler = np.array([p + (q * sf + r * cf) * tt, q * cf - r * sf,
                      (q * sf + r * cf) / np.cos(th)])
    return np.concatenate([T.T @ vb, euler, acc])


def rk4(x, delta, W, V, h):
    k1 = derivs(x, delta, W, V)
    k2 = derivs(x + 0.5 * h * k1, delta, W, V)
    k3 = derivs(x + 0.5 * h * k2, delta, W, V)
    k4 = derivs(x + h * k3, delta, W, V)
    return x + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


# ---------------------------------------------------------------------------
# Trim, steady turn, identification
# ---------------------------------------------------------------------------

def _settle(V, delta, T=60.0, h=0.01, x0=None):
    """Fly at fixed brake in still air until steady; return the final state."""
    if x0 is None:
        v0 = V["Va_ref"]
        x0 = np.array([0, 0, 0, 0, 0.0, 0, v0 * 0.9, 0, v0 * 0.4, 0, 0, 0], float)
    x = x0.copy()
    W = np.zeros(3)
    for _ in range(int(T / h)):
        x = rk4(x, delta, W, V, h)
    return x


def _flight_numbers(x, V, delta):
    d = derivs(x, delta, np.zeros(3), V)
    vN, vE, vD = d[0:3]
    vr = x[6:9]
    Va = float(np.linalg.norm(vr))
    return dict(Va=Va, v_h=float(np.hypot(vN, vE)), v_z=float(vD),
                alpha=float(np.degrees(np.arctan2(vr[2], vr[0]))),
                beta=float(np.degrees(np.arcsin(vr[1] / Va))),
                phi=float(np.degrees(x[3])), theta=float(np.degrees(x[4])),
                psi_dot=float(d[5]))


def trim(V):
    """Steady straight glide at zero brake."""
    x = _settle(V, 0.0)
    out = _flight_numbers(x, V, 0.0)
    out["E"] = out["v_h"] / out["v_z"]
    out["x"] = x
    return out


def steady_turn(V, delta, x0=None):
    """Steady turn at fixed brake delta: rate, radius, sink, bank."""
    x = _settle(V, delta, T=60.0, x0=x0)
    out = _flight_numbers(x, V, delta)
    out["radius"] = out["v_h"] / abs(out["psi_dot"]) if out["psi_dot"] else np.inf
    out["x"] = x
    return out


def identify(V, delta_max=1.0):
    """What a team would measure: straight-glide airspeed and sink, and the
    turn rate at full brake. Returned in the guidance's params format."""
    tr = trim(V)
    tn = steady_turn(V, delta_max, x0=tr["x"])
    om = abs(tn["psi_dot"])
    return dict(v_h=tr["v_h"], v_z=tr["v_z"], R=tr["v_h"] / om, E=tr["E"],
                trim=tr, turn=tn, delta_max=delta_max)


# ---------------------------------------------------------------------------
# Closed loop: the guidance and filter of sim.py, on this airframe
# ---------------------------------------------------------------------------

def simulate6(target, wind_true, params, V, x_trim, height0=30.0, th0=0.0,
              wind_assumed=None, dt=0.05, h=0.01, wind_estimator=None,
              gps_noise=0.25, heading_noise_deg=3.0, heading_bias_deg=0.0,
              controller=None, wind_true_fn=None, seed=0, heading_tau=1.0,
              gyro_noise_dps=0.5, servo_tau=0.1, delta_max=1.0,
              track_weight=0.0, sink_tau=None, heading_lead=0.0, predict_tau=None,
              predict_rate="gyro"):
    """Fly one descent on the 6-DOF model. Same interface and sensors as
    sim.simulate; the plane is x east, y north, heading th = 90 deg - yaw.

    params : the guidance's v_h, v_z, R (from identify()).
    x_trim : trim state, for the release condition (steady glide, in the air).
    track_weight : how much of the guidance heading is the AIR TRACK (GPS
             velocity minus the wind estimate) rather than the fused yaw. 0 is
             yaw only, as on the kinematic model; 1 is track only. The yaw
             answers a brake step in 0.13 s, the track in 1.4 s: a blend keeps
             the yaw's speed and the track's truth, a lead compensator.
    heading_lead : lead time (s): steer on heading + lead * gyro yaw rate,
             the predicted direction of travel (see sim.py).
    sink_tau : if set, the guidance's sink rate is the measured descent rate,
             low-passed with this time constant (s), instead of straight-glide
             sink. Turning sinks faster; the budget then sees it.
    """
    if wind_assumed is None:
        wind_assumed = (0.0, 0.0)
    ctrl = controller if controller is not None else G.OutAndBackGuidance(params)
    rng = np.random.default_rng(seed)
    rng_gyro = np.random.default_rng(seed + 7919)
    h_bias, h_noise = np.radians(heading_bias_deg), np.radians(heading_noise_deg)
    g_noise = np.radians(gyro_noise_dps)

    t_wind = [None]

    def wind_ned(xe, yn, alt, t):
        if wind_true_fn is not None:
            # The wind is sampled at every integration substep h, so a gusting
            # field is advanced by the time elapsed since its last sample, not
            # by the guidance step dt (which would run the gusts dt/h too fast).
            el = 0.0 if t_wind[0] is None else max(t - t_wind[0], 0.0)
            t_wind[0] = t
            we, wn = wind_true_fn(xe, yn, alt, t, el)
        else:
            we, wn = wind_true
        return np.array([wn, we, 0.0])

    # Release: steady glide, already moving with the air.
    x = x_trim.copy()
    x[0:3] = (0.0, 0.0, -height0)
    x[3] = 0.0
    x[5] = np.pi / 2.0 - th0
    W0 = wind_ned(0.0, 0.0, height0, 0.0)
    x[6:9] = x_trim[6:9] + _T_ib(x[3], x[4], x[5]) @ W0

    t, delta = 0.0, 0.0
    vg_last, vz_hat, alt_prev = None, params["v_z"], None
    turn_prev, trk_prev, trk_rate = 0.0, None, 0.0
    p_live = dict(ctrl.p) if hasattr(ctrl, "p") else dict(params)
    if sink_tau and hasattr(ctrl, "p"):
        ctrl.p = p_live           # the controller's own R and v_h, live sink
    th_hat, d_gyro, rate_meas = None, 0.0, 0.0
    track = []
    n_sub = max(int(round(dt / h)), 1)
    while -x[2] > 0.0 and t < 600.0:
        xe, yn, alt = x[1], x[0], -x[2]
        th_true = np.pi / 2.0 - x[5]
        th_meas = th_true + h_bias + rng.normal(0.0, h_noise)
        if heading_tau:
            if th_hat is None:
                th_hat = th_meas
            else:
                th_hat += d_gyro
                th_hat += (dt / heading_tau) * G._wrap(th_meas - th_hat)
            th_meas = th_hat
        if wind_estimator is not None:
            w_guess = np.asarray(wind_estimator.estimate(), float)
            if hasattr(wind_estimator, "heading"):
                th_ctrl = wind_estimator.heading(th_meas)   # GPS air track
            else:
                th_ctrl = th_meas + wind_estimator.bias
        else:
            w_guess = np.asarray(wind_assumed, float)
            th_ctrl = th_meas
        if track_weight and vg_last is not None:
            air = vg_last - w_guess
            th_trk = np.arctan2(air[1], air[0])
            th_ctrl = th_ctrl + track_weight * G._wrap(th_trk - th_ctrl)
        if heading_lead:
            th_ctrl = th_ctrl + heading_lead * rate_meas
        if sink_tau:
            if alt_prev is not None:
                vz_hat += ((alt_prev - alt) / dt - vz_hat) * (dt / sink_tau)
            alt_prev = alt
            p_live["v_z"] = vz_hat
        if hasattr(ctrl, "wind_sigma") and hasattr(wind_estimator, "wind_sigma"):
            ctrl.wind_sigma = wind_estimator.wind_sigma()   # how sure the filter is
        if predict_tau:
            # Turn rate for the prediction: the gyro's yaw rate, or the rate of
            # the air track itself (low-passed from GPS), which is what lags.
            if predict_rate == "track" and vg_last is not None:
                air = vg_last - w_guess
                th_trk = np.arctan2(air[1], air[0])
                if trk_prev is not None:
                    trk_rate += (G._wrap(th_trk - trk_prev) / dt - trk_rate) * min(1.0, dt / 0.3)
                trk_prev = th_trk
                r_now = trk_rate
            else:
                r_now = rate_meas
            om = params["v_h"] / params["R"]
            xs, ys, ths, zs = G.predict_state(xe, yn, th_ctrl, alt, r_now, turn_prev * om,
                                              predict_tau, params["v_h"], params["v_z"], w_guess)
        else:
            xs, ys, ths, zs = xe, yn, th_ctrl, alt
        turn, alpha, _, _ = ctrl.command((xs, ys, ths), target, w_guess, zs)
        turn_prev = turn
        cmd = -float(turn) * delta_max

        x_prev, psi_prev = x.copy(), x[5]
        for _ in range(n_sub):
            delta += (cmd - delta) * (h / servo_tau)
            x = rk4(x, delta, wind_ned(x[1], x[0], -x[2], t), V, h)
            t += h
        if heading_tau:
            d_gyro = -(x[5] - psi_prev) + rng_gyro.normal(0.0, g_noise) * dt
            rate_meas = d_gyro / dt
        else:
            rate_meas = -(x[5] - psi_prev) / dt

        vned = _T_ib(x[3], x[4], x[5]).T @ x[6:9]
        vg_last = np.array([vned[1], vned[0]]) + rng_gyro.normal(0.0, gps_noise, 2)
        if wind_estimator is not None:
            vg = np.array([vned[1], vned[0]]) + rng.normal(0.0, gps_noise, 2)
            wind_estimator.update(th_meas, vg, dt)
        if -x[2] <= 0.0:
            f = x_prev[2] / (x_prev[2] - x[2])       # D goes from - to +
            x[0:2] = x_prev[0:2] + f * (x[0:2] - x_prev[0:2])
            x[2] = 0.0
        track.append((t, x[1], x[0], -x[2], np.pi / 2.0 - x[5],
                      np.degrees(x[3]), delta))
    track = np.array(track)
    land = (float(x[1]), float(x[0]))
    return {"track": track, "miss": float(np.hypot(land[0] - target[0], land[1] - target[1])),
            "landing": land, "t_total": t}


def check_wind_sign(V, x_trim, W=3.0):
    """How much the one sign that differs from the printed Eq. (27) matters:
    a full-brake turn in steady wind, flown with each sign."""
    out = {}
    for sgn in (-1.0, 1.0):
        V2 = dict(V, wind_sign=sgn)
        x = x_trim.copy()
        Wn = np.array([W, 0.0, 0.0])
        x[6:9] = x_trim[6:9] + _T_ib(x[3], x[4], x[5]) @ Wn
        for _ in range(int(20.0 / 0.01)):
            x = rk4(x, 1.0, Wn, V2, 0.01)
        out[sgn] = x[0:3].copy()
    return float(np.linalg.norm(out[-1.0] - out[1.0]))


LOADING = 1.2


def setup(loading=LOADING):
    """The Froude-scaled vehicle at the design loading, its identified
    guidance parameters, and the measured path lag of a full-brake turn."""
    V = vehicle(loading=loading)
    idp = identify(V)
    params = dict(v_h=idp["v_h"], v_z=idp["v_z"], R=idp["R"], E=idp["E"])
    return V, idp, params


def path_lag(V, x_trim, om_ss, h=0.01, servo_tau=0.1):
    """Time for the flight path (not the yaw) to reach 63% of the steady turn
    rate after a full-brake step, and the same for yaw. Returns (track, yaw)."""
    x = x_trim.copy()
    x[0:3] = 0.0
    x[5] = 0.0
    d, t, W = 0.0, 0.0, np.zeros(3)
    ts, crs, yaw_rate = [], [], []
    while t < 8.0:
        d += (1.0 - d) * (h / servo_tau)
        x = rk4(x, d, W, V, h)
        t += h
        vn = _T_ib(*x[3:6]).T @ x[6:9]
        ts.append(t)
        crs.append(np.arctan2(vn[1], vn[0]))
        yaw_rate.append(derivs(x, d, W, V)[5])
    ts, crs = np.array(ts), np.unwrap(crs)
    trk_rate = np.gradient(crs, ts)
    return (float(ts[np.argmax(trk_rate > 0.632 * om_ss)]),
            float(ts[np.argmax(np.array(yaw_rate) > 0.632 * om_ss)]))


if __name__ == "__main__" and len(__import__("sys").argv) > 1 and __import__("sys").argv[1] == "sign":
    V, idp, p = setup()
    print("  wind-term sign: landing points differ by %.3f m after a 20 s turn in 3 m/s wind"
          % check_wind_sign(V, idp["trim"]["x"]))
elif __name__ == "__main__":
    full = vehicle()
    tr = trim(full)
    print("  FULL-SIZE SNOWFLAKE  (m %.2f kg, S %.2f m^2, loading %.2f kg/m^2)"
          % (full["m"], full["S"], full["loading"]))
    print("    trim airspeed %.2f m/s (paper states %.2f), alpha %.1f deg, theta %.1f deg"
          % (tr["Va"], full["Va_ref"], tr["alpha"], tr["theta"]))
    print("    horizontal %.2f m/s, sink %.2f m/s, glide ratio %.2f"
          % (tr["v_h"], tr["v_z"], tr["E"]))
    for dl in (0.25, 0.5, 1.0):
        tn = steady_turn(full, dl, x0=tr["x"])
        print("    brake %.2f: turn %5.1f deg/s, radius %5.1f m, bank %5.1f deg, sink %.2f m/s"
              % (dl, np.degrees(tn["psi_dot"]), tn["radius"], tn["phi"], tn["v_z"]))
