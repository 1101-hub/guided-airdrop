"""
Trajectory optimisation as an OPTIMAL CONTROL problem -- the benchmark the
geometric guidance is measured against.

Why this module exists
----------------------
The rest of the project steers with geometry: Dubins gives the shortest route
(dubins.py), and WeaveGuidance (guidance.py) burns excess height by flying at an
angle. Both are clever heuristics, but neither *minimises a cost*. So the honest
question -- "how close does the heuristic get to the best a controller could
possibly do?" -- has no answer yet.

This module answers it. It states the descent as a continuous optimal control
problem and solves it numerically:

    state     s = (x, y, psi)           position and heading
    control   u in [-1, 1]              normalised turn rate (u*omega_max)
    dynamics  x' = V cos psi + w_x
              y' = V sin psi + w_y
              psi' = omega_max * u
    horizon   T = height / sink_rate    FIXED (constant sink rate), as always
    minimise  J = |(x,y)(T) - target|^2   (+ tiny smoothness, optional heading)

The time of flight is fixed, so this is a fixed-horizon, free-final-state
problem in a single bounded control -- the cleanest nontrivial optimal control
problem there is. We solve it by DIRECT SINGLE SHOOTING: discretise the control
into N piecewise-constant values, integrate the dynamics exactly (the turn rate
is constant across a step, so each step is an exact circular arc plus wind
drift -- no integration error), and hand the terminal cost to a bounded
quasi-Newton optimiser (L-BFGS-B).

Two things come out of it:
  * an OPEN-LOOP optimum -- the best trajectory if you knew the wind exactly.
    That is the theoretical floor every real controller is compared against.
  * an MPC controller (MPCGuidance) -- re-solve the problem every second from
    the current state using the EKF's wind estimate, fly the first command,
    repeat. This is the principled replacement for the hand-tuned weave/orbit
    switching, and it drops straight into sim.py in place of WeaveGuidance.
"""

import numpy as np
from scipy.optimize import minimize

import guidance as G   # for into_wind_heading only


def _wrap(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


# ---------------------------------------------------------------------------
# Exact forward integration of the point-mass kinematics
# ---------------------------------------------------------------------------

def rollout(u_seq, state0, params, dt, wind):
    """Fly a control sequence and return the (N+1, 3) track of (x, y, psi).

    Over one step the turn rate omega*u is constant, so heading is exactly
    linear and the ground track is a circular arc of radius V/|omega*u| with a
    straight wind drift added. We use the closed form, which is both exact and
    fast -- important because the optimiser calls this thousands of times.
    """
    v_h, R = params["v_h"], params["R"]
    omega = v_h / R
    w0, w1 = float(wind[0]), float(wind[1])

    x, y, th = state0
    N = len(u_seq)
    traj = np.empty((N + 1, 3))
    traj[0] = (x, y, th)

    for k in range(N):
        om = omega * u_seq[k]
        if abs(om) > 1e-9:
            th1 = th + om * dt
            x += (v_h / om) * (np.sin(th1) - np.sin(th)) + w0 * dt
            y += (v_h / om) * (np.cos(th) - np.cos(th1)) + w1 * dt
            th = th1
        else:
            x += (v_h * np.cos(th) + w0) * dt
            y += (v_h * np.sin(th) + w1) * dt
        traj[k + 1] = (x, y, th)

    return traj


# ---------------------------------------------------------------------------
# A good starting guess: pure pursuit toward the wind-shifted target
# ---------------------------------------------------------------------------

def _pursuit_guess(state0, target, wind, params, N, dt):
    """Roll out a simple 'always steer at the target' law to warm-start the
    optimiser. It is not optimal -- it ignores the fixed path length and tends
    to arrive early and loiter -- but it lands near the target, which is a far
    better basin to start the search in than zeros."""
    v_h, R = params["v_h"], params["R"]
    omega = v_h / R
    T = N * dt
    tgt = np.asarray(target, float) - np.asarray(wind, float) * T
    x, y, th = state0
    u = np.zeros(N)
    for k in range(N):
        bearing = np.arctan2(tgt[1] - y, tgt[0] - x)
        u[k] = np.clip(_wrap(bearing - th) / (omega * dt), -1.0, 1.0)
        om = omega * u[k]
        if abs(om) > 1e-9:
            th1 = th + om * dt
            x += (v_h / om) * (np.sin(th1) - np.sin(th)) + wind[0] * dt
            y += (v_h / om) * (np.cos(th) - np.cos(th1)) + wind[1] * dt
            th = th1
        else:
            x += (v_h * np.cos(th) + wind[0]) * dt
            y += (v_h * np.sin(th) + wind[1]) * dt
    return u


# ---------------------------------------------------------------------------
# The optimal control problem
# ---------------------------------------------------------------------------

def cost_and_grad(u, state0, target, params, dt, wind,
                  w_head=0.0, heading_f=None, w_smooth=1e-3):
    """Terminal-miss cost and its EXACT gradient w.r.t. the control sequence,
    by reverse-mode (adjoint) differentiation of the closed-form step.

    One forward pass stores each step's heading and turn rate; one backward pass
    propagates the terminal-cost sensitivity. Cost is O(N) instead of the O(N^2)
    of a finite-difference gradient, which is what makes the MPC affordable.
    """
    v_h, R = params["v_h"], params["R"]
    omega = v_h / R
    w0, w1 = float(wind[0]), float(wind[1])
    tx, ty = float(target[0]), float(target[1])
    N = len(u)

    xs = np.empty(N + 1); ys = np.empty(N + 1); ths = np.empty(N + 1)
    th1s = np.empty(N); oms = np.empty(N)
    x, y, th = state0
    xs[0], ys[0], ths[0] = x, y, th
    for k in range(N):
        om = omega * u[k]; oms[k] = om
        th1 = th + om * dt
        if abs(om) > 1e-7:
            x += (v_h / om) * (np.sin(th1) - np.sin(th)) + w0 * dt
            y += (v_h / om) * (np.cos(th) - np.cos(th1)) + w1 * dt
        else:
            x += (v_h * np.cos(th) + w0) * dt
            y += (v_h * np.sin(th) + w1) * dt
        th1s[k] = th1; th = th1
        xs[k + 1], ys[k + 1], ths[k + 1] = x, y, th

    dxN, dyN = xs[-1] - tx, ys[-1] - ty
    cost = dxN * dxN + dyN * dyN
    lam_x, lam_y = 2.0 * dxN, 2.0 * dyN
    if w_head > 0.0 and heading_f is not None:
        cost += w_head * (1.0 - np.cos(ths[-1] - heading_f))
        lam_th = w_head * np.sin(ths[-1] - heading_f)
    else:
        lam_th = 0.0

    grad = np.zeros(N)
    for k in range(N - 1, -1, -1):
        th, th1, om = ths[k], th1s[k], oms[k]
        if abs(om) > 1e-7:
            A = v_h / om
            dx_dth = A * (np.cos(th1) - np.cos(th))
            dy_dth = A * (np.sin(th1) - np.sin(th))
            dx_dom = -v_h / (om * om) * (np.sin(th1) - np.sin(th)) + A * dt * np.cos(th1)
            dy_dom = -v_h / (om * om) * (np.cos(th) - np.cos(th1)) + A * dt * np.sin(th1)
        else:
            dx_dth = -v_h * np.sin(th) * dt
            dy_dth = v_h * np.cos(th) * dt
            dx_dom = -0.5 * v_h * np.sin(th) * dt * dt
            dy_dom = 0.5 * v_h * np.cos(th) * dt * dt
        grad[k] = (lam_x * dx_dom + lam_y * dy_dom + lam_th * dt) * omega
        lam_th = lam_x * dx_dth + lam_y * dy_dth + lam_th      # lam_x, lam_y unchanged

    if w_smooth > 0.0 and N > 1:
        du = np.diff(u)
        cost += w_smooth * np.mean(du * du)
        c = 2.0 * w_smooth / (N - 1)
        grad[:-1] += c * du
        grad[1:] -= c * du

    return cost, grad


def solve_ocp(state0, target, wind, params, height, N=60, maxiter=100,
              w_head=0.0, heading_f=None, w_smooth=1e-3, u_init=None,
              multistart=True):
    """Solve for the control sequence that minimises terminal miss.

    state0   : (x, y, psi) at release / now
    target   : (x, y) ground target
    wind     : (wx, wy) assumed constant over the horizon
    params   : dict with v_h, v_z, R
    height   : metres remaining -> fixes the horizon T = height / v_z
    w_head   : optional weight pulling the final heading to heading_f (into wind)
    u_init   : optional warm-start control sequence (used by the MPC)

    Returns dict: u, track, miss, dt, T, N.
    """
    v_z = params["v_z"]
    T = height / v_z
    dt = T / N
    tgt = np.asarray(target, float)
    wind = np.asarray(wind, float)

    def obj(u):
        return cost_and_grad(u, state0, tgt, params, dt, wind,
                             w_head=w_head, heading_f=heading_f, w_smooth=w_smooth)

    guesses = []
    if u_init is not None and len(u_init) == N:
        guesses.append(np.clip(np.asarray(u_init, float), -1.0, 1.0))
    guesses.append(_pursuit_guess(state0, target, wind, params, N, dt))
    if multistart:
        guesses += [np.zeros(N), 0.5 * np.ones(N), -0.5 * np.ones(N)]

    bounds = [(-1.0, 1.0)] * N
    best = None
    for g in guesses:
        res = minimize(obj, g, method="L-BFGS-B", jac=True, bounds=bounds,
                       options={"maxiter": maxiter, "ftol": 1e-12})
        if best is None or res.fun < best.fun:
            best = res
        if best.fun < 1e-4:          # essentially on the target; stop early
            break

    u = np.clip(best.x, -1.0, 1.0)
    traj = rollout(u, state0, params, dt, wind)
    xf, yf, _ = traj[-1]
    miss = float(np.hypot(xf - tgt[0], yf - tgt[1]))
    return {"u": u, "track": traj, "miss": miss, "dt": dt, "T": T, "N": N,
            "cost": float(best.fun)}


# ---------------------------------------------------------------------------
# Model Predictive Control -- the closed-loop version
# ---------------------------------------------------------------------------

class MPCGuidance:
    """Receding-horizon optimal control, as a drop-in for WeaveGuidance.

    Every `replan_dt` seconds it re-solves the full remaining-horizon OCP from
    the current state, using the wind estimate it is handed (the EKF's), warm-
    started from the previous solution. It flies the first control until the
    next re-solve. Because the horizon is recomputed from the real position
    each time, wind error and disturbances are corrected automatically -- the
    same self-correcting property the receding horizon gives WeaveGuidance,
    but now optimising terminal miss directly instead of matching path length.

    The interface matches WeaveGuidance.command exactly -- it returns
    (turn, alpha, distance_left, budget) with turn in [-1, 1] -- so sim.py can
    take either controller with no change.
    """

    def __init__(self, params, dt_sim=0.1, plan_dt=0.5, replan_dt=1.0,
                 N_cap=48, maxiter=50, w_head=0.0):
        self.p = params
        self.dt_sim = dt_sim
        self.plan_dt = plan_dt
        self.replan_every = max(int(round(replan_dt / dt_sim)), 1)
        self.reps = max(int(round(plan_dt / dt_sim)), 1)
        self.N_cap = N_cap
        self.maxiter = maxiter
        self.w_head = w_head
        self.queue = []
        self.calls_since = 10 ** 9
        self.prev_u = None

    def estimate_wind(self):
        return (0.0, 0.0)

    def command(self, state, target_xy, wind_vec, height):
        v_h, v_z, R = self.p["v_h"], self.p["v_z"], self.p["R"]
        t_rem = height / v_z
        budget = v_h * t_rem

        # Too low to plan a meaningful horizon -- steer straight at the
        # wind-shifted target and take what we get.
        if height <= 1e-6 or t_rem <= self.plan_dt:
            return self._greedy(state, target_xy, wind_vec, t_rem), 0.0, 0.0, budget

        if self.calls_since >= self.replan_every or not self.queue:
            N = int(np.clip(round(t_rem / self.plan_dt), 4, self.N_cap))
            hf = G.into_wind_heading(wind_vec) if self.w_head > 0.0 else None
            warm = self.prev_u if (self.prev_u is not None
                                   and len(self.prev_u) == N) else None
            sol = solve_ocp(state, target_xy, wind_vec, self.p, height, N=N,
                            maxiter=self.maxiter, w_head=self.w_head,
                            heading_f=hf, u_init=warm,
                            multistart=(warm is None))
            self.prev_u = sol["u"]
            self.queue = list(np.repeat(sol["u"], self.reps))
            self.calls_since = 0

        turn = self.queue.pop(0) if self.queue else 0.0
        self.calls_since += 1
        return float(np.clip(turn, -1.0, 1.0)), 0.0, 0.0, budget

    def _greedy(self, state, target_xy, wind_vec, t_rem):
        x, y, th = state
        tgt = np.asarray(target_xy, float) - np.asarray(wind_vec, float) * t_rem
        bearing = np.arctan2(tgt[1] - y, tgt[0] - x)
        return float(np.sign(_wrap(bearing - th)))
