"""
Symmetric-brake longitudinal control -- a second control axis the rest of the
project does not use.

What the model has so far
-------------------------
Everywhere else the parafoil has ONE control: asymmetric brake, which turns it.
The glide ratio, airspeed and sink rate are fixed by wing loading and never
change in flight. Excess height is burned purely by flying a longer horizontal
path (weaving, loitering).

The control a real parafoil also has
------------------------------------
Pull BOTH brakes together -- symmetric brake -- and you change the aerodynamics
instead of the direction:

    * lift coefficient rises       C_L(d) = C_L0 + a_l * d
    * drag coefficient rises faster C_D(d) = C_D0 + a_d * d^2

with d in [0, 1] the symmetric brake fraction (0 = hands up, 1 = deep brake,
just short of stall). Drag grows quadratically, so the glide ratio E = C_L/C_D
FALLS as you brake, and two useful things follow:

    * the glide path steepens -- you descend faster over the same ground, so you
      can spend excess height WITHOUT flying sideways. This is a longitudinal
      ("along-track") energy control, the natural partner to the turn.

    * airspeed drops (more lift per unit speed), so a deep-brake "flare" at the
      end gives a slower, softer touchdown -- which matters with something
      fragile in the box.

Because ground range in still air is exactly E * height (the horizontal/vertical
speed ratio IS the glide ratio), choosing the brake chooses the range. A target
that the fixed-glide vehicle can only reach by weaving in from the side, this
one can reach flying STRAIGHT, trading the excess height into a steeper descent.

This module models that control, maps the reachable envelope, and flies a
straight-in, brake-regulated approach so it can be compared with the weave.
"""

import numpy as np

import parafoil as PF

CL0, CD0 = 0.80, 0.27          # hands-up coefficients (match the rest of the model)
A_L, A_D = 0.45, 0.60          # how C_L, C_D grow with symmetric brake
BANK = 20.0


class BrakeModel:
    """Steady glide as a function of symmetric brake fraction d in [0, 1]."""

    def __init__(self, loading=1.2, area=1.0, cl0=CL0, cd0=CD0,
                 a_l=A_L, a_d=A_D, bank_deg=BANK):
        self.loading = float(loading)
        self.area = float(area)
        self.cl0, self.cd0, self.a_l, self.a_d = cl0, cd0, a_l, a_d
        self.bank = bank_deg

    def coeffs(self, d):
        d = np.clip(d, 0.0, 1.0)
        return self.cl0 + self.a_l * d, self.cd0 + self.a_d * d * d

    def glide(self, d):
        """Return dict(E, v_h, v_z, R) at brake fraction d."""
        cl, cd = self.coeffs(d)
        E, vh, vz = PF.glide_state(self.loading, self.area, cl, cd)
        R = PF.turn_radius(vh, bank_deg=self.bank)
        return dict(E=E, v_h=vh, v_z=vz, R=R)

    # -- the control authority, as plain ranges ---------------------------
    def glide_range(self):
        """(E_min, E_max): glide ratio at full brake and hands-up."""
        return self.glide(1.0)["E"], self.glide(0.0)["E"]

    def reachable_range(self, height):
        """Still-air ground distance reachable flying straight, as (near, far).

        near = E_min * height   (full brake, steepest)
        far  = E_max * height   (hands up, flattest)
        Any target between these two is hit flying a straight line, by brake
        alone -- no weaving needed.
        """
        e_min, e_max = self.glide_range()
        return e_min * height, e_max * height

    def brake_for_glide(self, E_target):
        """Brake fraction that gives glide ratio E_target, or the nearest bound.

        E(d) = (cl0 + a_l d) / (cd0 + a_d d^2) is monotonic decreasing in d over
        [0,1] here, so a bisection inverts it cleanly.
        """
        e_min, e_max = self.glide_range()
        if E_target >= e_max:
            return 0.0
        if E_target <= e_min:
            return 1.0
        lo, hi = 0.0, 1.0
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            if self.glide(mid)["E"] > E_target:
                lo = mid           # need more brake to lower E
            else:
                hi = mid
        return 0.5 * (lo + hi)


# ---------------------------------------------------------------------------
# Straight-in, brake-regulated approach -- a self-contained simulator
# ---------------------------------------------------------------------------

def simulate_glidepath(model, target, wind, height0=30.0, state0=(0.0, 0.0, 0.0),
                       dt=0.1, flare_height=3.0, seed=0, gps_noise=0.0):
    """Fly straight at the target, regulating the glide path with brake.

    Each step:
      1. estimate remaining time from the current sink rate, and shift the
         target upwind by wind * t_rem to get the air-frame aim point;
      2. the still-air range still to fly is that aim point's distance d; the
         glide ratio that covers exactly d from the height left is E = d / z,
         so set the brake to hit that E (clipped to the envelope);
      3. steer the heading toward the aim point (bang-bang on turn rate);
      4. below flare_height, go to deep brake for the softest touchdown.

    No weaving, no loiter: height is managed purely along-track, by descending
    at whatever angle makes the straight line come out right.
    """
    x, y, th = state0
    z = height0
    wind = np.asarray(wind, float)
    e_flare = model.glide(1.0)["E"]              # steep glide held during flare
    track = []
    t = 0.0
    brake = 0.0
    while z > 0.0:
        g = model.glide(brake)
        vz = g["v_z"]
        t_rem = z / vz
        tgt_air = np.asarray(target, float) - wind * t_rem
        dx, dy = tgt_air[0] - x, tgt_air[1] - y
        d = np.hypot(dx, dy)
        bearing = np.arctan2(dy, dx)

        if z <= flare_height:
            brake_cmd = 1.0                      # flare: softest touchdown
        else:
            # Reserve the flare: the last flare_height metres are flown at the
            # steep flare glide e_flare, so the cruise above only has to cover
            # what is left after that.
            d_cruise = d - e_flare * flare_height
            E_req = d_cruise / max(z - flare_height, 1e-6)
            brake_cmd = model.brake_for_glide(E_req)
        brake += np.clip(brake_cmd - brake, -0.1, 0.1)   # rate-limited servo

        g = model.glide(brake)
        vh, vz, R = g["v_h"], g["v_z"], g["R"]
        omega = vh / R
        err = (bearing - th + np.pi) % (2 * np.pi) - np.pi
        turn = np.clip(err / (omega * dt), -1.0, 1.0)
        th += turn * omega * dt

        v_ground = np.array([vh * np.cos(th), vh * np.sin(th)]) + wind
        x += v_ground[0] * dt
        y += v_ground[1] * dt
        z -= vz * dt
        t += dt
        track.append((t, x, y, max(z, 0.0), th, brake, vh))
        if t > 10000:
            break

    track = np.array(track)
    miss = float(np.hypot(x - target[0], y - target[1]))
    land_speed = float(np.hypot(*(np.array([model.glide(brake)["v_h"]
                                            * np.cos(th),
                                            model.glide(brake)["v_h"]
                                            * np.sin(th)]) + wind)))
    return {"track": track, "miss": miss, "landing": (x, y),
            "land_speed": land_speed, "t_total": t}


# ---------------------------------------------------------------------------

def _demo():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    m = BrakeModel(loading=1.2)
    ds = np.linspace(0, 1, 101)
    E = np.array([m.glide(d)["E"] for d in ds])
    vh = np.array([m.glide(d)["v_h"] for d in ds])
    vz = np.array([m.glide(d)["v_z"] for d in ds])

    e_min, e_max = m.glide_range()
    print("  glide ratio   hands-up %.2f   full brake %.2f  (range control %.0f%%)"
          % (e_max, e_min, 100 * (1 - e_min / e_max)))
    for h in (20, 30, 45):
        near, far = m.reachable_range(h)
        print("  from %2d m: straight-in reach %.0f-%.0f m by brake alone"
              % (h, near, far))

    # Hit three targets at different ranges, flying straight, by brake alone.
    print("\n  straight-in, brake-regulated approaches (no wind):")
    fig, ax = plt.subplots(1, 2, figsize=(11.5, 4.8), dpi=170)
    for d_tgt in (45.0, 65.0, 85.0):
        r = simulate_glidepath(m, (d_tgt, 0.0), (0.0, 0.0), height0=30.0)
        print("    target %4.0f m   miss %.2f m   landing speed %.2f m/s"
              % (d_tgt, r["miss"], r["land_speed"]))
        ax[0].plot(r["track"][:, 1], r["track"][:, 3],
                   label="target %.0f m (miss %.1f)" % (d_tgt, r["miss"]))
    ax[0].set_xlabel("ground distance (m)")
    ax[0].set_ylabel("height (m)")
    ax[0].set_title("Same release, three targets -- brake sets the glide path")
    ax[0].legend(fontsize=8)

    ax[1].plot(ds, E, label="glide ratio E")
    ax[1].plot(ds, vh, label="airspeed (m/s)")
    ax[1].plot(ds, vz, label="sink rate (m/s)")
    ax[1].set_xlabel("symmetric brake fraction")
    ax[1].set_title("The longitudinal control envelope")
    ax[1].legend(fontsize=8)
    fig.tight_layout()
    out = "../figures/brakes_envelope.png"
    fig.savefig(out)
    print("\n  wrote", out)


if __name__ == "__main__":
    _demo()
