"""
A wind field that varies with height and gusts -- the realism the paper's
Discussion says is missing.

The simulations elsewhere use a single constant wind vector. Real wind does two
things that a constant cannot capture, and both matter for a descending vehicle:

  1. SHEAR. Wind speed grows with height above ground. The standard engineering
     model is the power law

            W(z) = W_ref * (z / z_ref) ^ alpha

     with alpha about 1/7 (0.143) over open ground. So a parafoil released at
     50 m meets a noticeably stronger wind than it does near touchdown, and the
     wind it must estimate is literally changing under it as it descends.

  2. GUSTS. On top of the mean, the wind fluctuates. We model the fluctuation as
     an Ornstein-Uhlenbeck process -- the simplest process that is random but
     correlated in time (a gust does not vanish the instant after it appears),
     which is the cheap stand-in for a Dryden/von Karman turbulence spectrum.

Why this is a real test, not decoration
---------------------------------------
The EKF and the guidance assume ONE wind vector. Flown in a sheared, gusting
field they are now wrong by construction, and the question is how much accuracy
that costs -- and whether the filter, which already models wind as a slowly
drifting quantity (q_wind in ekf.py), tracks the changing mean well enough to
cope. That is exactly the robustness question the single-vector model cannot ask.

Usage
-----
    field = WindField(w_ref=2.0, dir_deg=90, gust_sigma=0.4, seed=3)
    sim.simulate(target, (0, 0), params, wind_true_fn=field, ...)

`field(x, y, z, t, dt)` returns the instantaneous wind vector and advances the
gust state by dt. It ignores x, y (the field is horizontally uniform) but the
signature leaves room for a spatially varying field later.
"""

import numpy as np


class WindField:
    def __init__(self, w_ref, dir_deg, z_ref=10.0, alpha=0.143,
                 gust_sigma=0.0, gust_tau=2.5, seed=0):
        """w_ref    mean wind speed at z_ref metres, m/s
           dir_deg  direction the wind blows TOWARD, degrees (0 = +x, 90 = +y)
           alpha    power-law shear exponent (0.143 = neutral, open terrain)
           gust_sigma  std dev of the gust fluctuation, m/s (0 = steady)
           gust_tau    gust correlation time, s
        """
        self.w_ref = float(w_ref)
        self.dir = np.radians(dir_deg)
        self.z_ref = float(z_ref)
        self.alpha = float(alpha)
        self.sigma = float(gust_sigma)
        self.tau = float(gust_tau)
        self.rng = np.random.default_rng(seed)
        self.g = np.zeros(2)                       # current gust vector
        self._unit = np.array([np.cos(self.dir), np.sin(self.dir)])

    def mean(self, z):
        """Mean wind vector at height z, from the power-law shear profile."""
        z = max(float(z), 0.5)                     # avoid z=0 singularity
        speed = self.w_ref * (z / self.z_ref) ** self.alpha
        return speed * self._unit

    def __call__(self, x, y, z, t, dt):
        w = self.mean(self.z_ref if z is None else z)
        if self.sigma > 0.0 and dt > 0.0:
            # Ornstein-Uhlenbeck step: pull toward zero, add correlated noise.
            a = dt / self.tau
            self.g += -a * self.g + self.sigma * np.sqrt(2.0 * a) \
                * self.rng.standard_normal(2)
            w = w + self.g
        return w

    def mean_vector(self):
        """The reference mean wind as a plain (wx, wy) vector at z_ref -- what a
        forecast would give you, and what the optimal open-loop plan assumes."""
        return self.w_ref * self._unit
