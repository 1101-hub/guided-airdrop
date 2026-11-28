"""
Full descent simulation: fly the plan and see where it actually lands.

This is where the pieces meet. The planner (guidance.py) says what route to
fly; this steps the parafoil along, second by second, under a wind that may not
be the wind the planner was told about -- and reports the miss distance.

Receding horizon
----------------
The plan is not computed once and blindly followed. It is recomputed every
control step from wherever the parafoil actually is, and only the FIRST
instruction ("turn left", "go straight") is obeyed before replanning.

That sounds wasteful but it is the standard approach in real guidance, and it
matters here because it makes the system self-correcting: if wind pushes it off
the intended route, the next plan simply starts from the new position and works
out a fresh route. Errors do not accumulate.

The honest experiment
---------------------
`wind_true` is what the air actually does. `wind_assumed` is what the guidance
believes. Setting them differently is the whole point -- it measures how much
accuracy is lost by not knowing the wind, which is exactly the error the
Kalman filter is meant to remove.
"""

import numpy as np

import dubins as DB
import guidance as G


def steer_command(path, ds):
    """Which way to turn right now: +1 left, -1 right, 0 straight.

    Reads the first segment of the Dubins plan. If that segment is almost
    finished, look at the next one instead, so the controller does not dither
    on a segment boundary.
    """
    if path is None:
        return 0.0
    kinds = path["type"]
    lens = (path["t"], path["p"], path["q"])
    for k, L in zip(kinds, lens):
        if L > ds * 0.5:
            return {"L": 1.0, "S": 0.0, "R": -1.0}[k]
    return 0.0


def simulate(target, wind_true, params, height0=30.0, state0=(0.0, 0.0, 0.0),
             wind_assumed=None, dt=0.1, replan_every=1.0, wind_estimator=None,
             gps_noise=0.25, heading_noise_deg=3.0, heading_bias_deg=0.0,
             controller=None, wind_true_fn=None, roll_tau=None, seed=0,
             heading_tau=1.0, gyro_noise_dps=0.5, heading_lead=0.0, predict_tau=None,
             predict_rate="gyro"):
    """Fly one descent. Returns a dict with the track and the miss distance.

    wind_estimator : optional object with .update(...) and .estimate() used to
                     infer the wind in flight (see ekf.py). When given, the
                     guidance uses the ESTIMATE rather than `wind_assumed`.
    controller     : optional guidance object with a .command(state, target,
                     wind, height) -> (turn, ...) interface. Defaults to
                     OutAndBackGuidance; pass G.WeaveGuidance for the original
                     weave, or an optctrl.MPCGuidance to fly MPC.
    wind_true_fn   : optional callable (x, y, z, t, dt) -> (wx, wy) for a wind
                     field that varies with height/time (see windfield.py).
                     When given it overrides the constant `wind_true`.
    roll_tau       : optional first-order roll time constant (s). None = turns
                     are instantaneous (the original behaviour); a value adds
                     actuator lag so a commanded turn is followed, not snapped to.
    heading_lead   : lead time (s). The guidance steers on the heading this far
                     ahead, th + lead * (gyro rate): a PD heading loop that
                     anticipates a lagging turn (roll_tau, or the 6-DOF model).
    predict_tau    : the vehicle's turn lag (s), measured once. When set, the
                     guidance decides from the state predicted that far ahead
                     (guidance.predict_state), not the current one. None = off.
    predict_rate   : the turn rate the prediction starts from: "gyro" (heading
                     rate) or "track" (rate of the air track, GPS velocity minus
                     the wind estimate, low-passed). They agree here; on a
                     skidding airframe only the track rate is right (sixdof.py).
    heading_tau    : complementary-filter time constant (s), default 1 s: the
                     compass is fused with a rate gyro (noise gyro_noise_dps,
                     deg/s), as an attitude-heading reference does -- the gyro
                     carries the heading between samples and the compass
                     corrects it slowly. None feeds each raw compass sample to
                     the guidance; the weave's side-flip test then fires early
                     on noise, the sweeps narrow, and an oracle given the true
                     wind lands 0.4 m short on average (tune.py, mode tau).
    """
    v_h, v_z, R = params["v_h"], params["v_z"], params["R"]
    omega = v_h / R                      # max turn rate, rad/s

    if wind_assumed is None:
        wind_assumed = (0.0, 0.0)

    x, y, th = state0
    z = height0
    wind_true = np.asarray(wind_true, float)

    ctrl = controller if controller is not None else G.OutAndBackGuidance(params)
    rng = np.random.default_rng(seed)
    h_bias = np.radians(heading_bias_deg)
    h_noise = np.radians(heading_noise_deg)
    track = []
    t = 0.0
    turn_act = 0.0                       # actual turn, lagged behind command
    # The gyro gets its own stream, so a run with the filter meets exactly the
    # same compass and GPS noise as one without.
    rng_gyro = np.random.default_rng(seed + 7919)
    g_noise = np.radians(gyro_noise_dps)
    th_hat, d_gyro, rate_meas = None, 0.0, 0.0
    turn_prev = 0.0
    # GPS velocity for the track-rate prediction, on its own noise stream so
    # turning it on changes nothing else.
    rng_trk = np.random.default_rng(seed + 104729)
    vg_trk, trk_prev, trk_rate = None, None, 0.0

    while z > 0.0:
        # What the compass says. Every run has the same physical bias; only
        # a run with the EKF can work out what it is and subtract it.
        th_meas = th + h_bias + rng.normal(0.0, h_noise)
        if heading_tau:
            if th_hat is None:
                th_hat = th_meas
            else:
                th_hat += d_gyro                                  # gyro: propagate
                th_hat += (dt / heading_tau) * G._wrap(th_meas - th_hat)  # compass: correct
            th_meas = th_hat

        if wind_estimator is not None:
            w_guess = np.asarray(wind_estimator.estimate(), float)
            if hasattr(wind_estimator, "heading"):
                # Compass-free estimator (circlefit.py): heading from GPS.
                th_ctrl = wind_estimator.heading(th_meas)
            else:
                # The EKF models the air direction as th_meas + b, so its b
                # converges to MINUS the compass bias: add it, don't subtract.
                # (Subtracting doubled the error; tests/test_sim.py checks.)
                th_ctrl = th_meas + wind_estimator.bias
        else:
            w_guess = np.asarray(wind_assumed, float)
            th_ctrl = th_meas                            # stuck with the bias

        if heading_lead:
            th_ctrl = th_ctrl + heading_lead * rate_meas
        if hasattr(ctrl, "wind_sigma") and hasattr(wind_estimator, "wind_sigma"):
            ctrl.wind_sigma = wind_estimator.wind_sigma()   # how sure the filter is
        if predict_tau:
            r_now = rate_meas
            if predict_rate == "track" and vg_trk is not None:
                air = vg_trk - w_guess
                th_trk = np.arctan2(air[1], air[0])
                if trk_prev is not None:
                    trk_rate += (G._wrap(th_trk - trk_prev) / dt - trk_rate) * min(1.0, dt / 0.3)
                trk_prev = th_trk
                r_now = trk_rate
            xs, ys, ths, zs = G.predict_state(x, y, th_ctrl, z, r_now, turn_prev * omega,
                                              predict_tau, v_h, v_z, w_guess)
        else:
            xs, ys, ths, zs = x, y, th_ctrl, z
        turn, alpha, d_left, budget = ctrl.command((xs, ys, ths), target, w_guess, zs)
        turn_prev = turn
        mode = "weave" if alpha > 0.05 else "approach"

        # --- integrate one step ------------------------------------------
        if roll_tau:
            turn_act += (turn - turn_act) * (dt / roll_tau)
        else:
            turn_act = turn
        th = th + turn_act * omega * dt
        if heading_tau:
            d_gyro = turn_act * omega * dt + rng_gyro.normal(0.0, g_noise) * dt
            rate_meas = d_gyro / dt
        else:
            rate_meas = turn_act * omega
        v_air = np.array([v_h * np.cos(th), v_h * np.sin(th)])
        if wind_true_fn is not None:
            w_now = np.asarray(wind_true_fn(x, y, z, t, dt), float)
        else:
            w_now = wind_true
        v_ground = v_air + w_now
        if predict_tau and predict_rate == "track":
            vg_trk = v_ground + rng_trk.normal(0.0, gps_noise, 2)

        if wind_estimator is not None:
            # The filter only ever sees what a real vehicle can measure: a
            # compass reading (biased and noisy) and a GPS velocity (noisy).
            # It never sees wind_true, and it is not told the true airspeed.
            vg_meas = v_ground + rng.normal(0.0, gps_noise, 2)
            wind_estimator.update(th_meas, vg_meas, dt)

        x_prev, y_prev, z_prev = x, y, z
        x += v_ground[0] * dt
        y += v_ground[1] * dt
        z -= v_z * dt
        t += dt
        if z <= 0.0:
            # Touchdown happened part-way through this step: interpolate to
            # z = 0. Without this the miss includes up to one step of ground
            # travel (~0.25 m at dt = 0.05 s), comparable to the misses.
            frac = z_prev / (z_prev - z)
            x = x_prev + frac * (x - x_prev)
            y = y_prev + frac * (y - y_prev)
            t -= (1.0 - frac) * dt
            z = 0.0

        track.append((t, x, y, max(z, 0.0), th,
                      w_guess[0], w_guess[1],
                      1.0 if mode == "loiter" else 0.0))

        if t > 10000:
            break

    track = np.array(track)
    miss = float(np.hypot(x - target[0], y - target[1]))
    return {"track": track, "miss": miss, "landing": (x, y), "t_total": t}
