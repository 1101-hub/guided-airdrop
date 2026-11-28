"""
Hardware-in-the-loop demo: the merged algorithm flies a simulated parafoil
from a NodeMCU.

The laptop runs the 6-DOF parafoil (model/sixdof.py), the wind and the
sensors. Every 50 ms it sends the board what the GPS, compass and gyro would
read. The board runs the whole guidance algorithm (demo/brain/brain.h) and
answers with a steering command, and its servos pull the brake lines. The
screen shows the drop live, next to the published EKF flying the same drop.

    python hil.py                  # the brain runs on the laptop (rehearsal, backup)
    python hil.py --board          # the brain runs on the NodeMCU (port found automatically)
    python hil.py --board COM5     # ... on a named port
    python hil.py --exe brain.exe  # the C++ brain built for the laptop (host/host.cpp)

    --drop N     which of the 150 held-out drops (seed set 1) to fly; default 50,
                 the drop where both algorithms land closest to their typical
                 (median) miss. Not a best case.
    --gusty      the gusty wind field instead of steady wind
    --speed S    1 = real time (default), 2 = twice as fast, 0 = as fast as possible
    --no-plot    terminal only
    --log FILE   write every step to a CSV file

The physics loop below is sixdof.simulate6 step for step, with the guidance
taken out and sent to the brain. With the laptop brain it lands exactly where
simulate6 does (tests/test_model.py checks it).
"""

import argparse
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))

import guidance as G          # noqa: E402
import ekf as K               # noqa: E402
import merged as MG           # noqa: E402
import montecarlo as M        # noqa: E402
import sixdof as X            # noqa: E402

PHASES = {0: "Circling: learning the wind", 1: "Flying away: too high, losing height",
          2: "Weaving in", 3: "Final approach: straight in", 4: "Down"}
DEFAULT_DROP = 50


def setup():
    """The 6-DOF canopy at the design loading, its guidance parameters and its
    measured path lag, exactly as merged.py flies it."""
    V, idp, p = X.setup(M.LOADING)
    tau, _ = X.path_lag(V, idp["trim"]["x"], p["v_h"] / p["R"])
    return V, idp["trim"]["x"], p, tau


# ---------------------------------------------------------------------------
# Brains: the same step() on the laptop, a laptop program, or the board
# ---------------------------------------------------------------------------

class PyBrain:
    """The merged algorithm in Python, from the project's own modules: what
    simulate6 does on the guidance side, one step at a time."""
    name = "laptop (Python)"

    def reset(self, dt, p, tau, target):
        self.dt, self.p, self.tau, self.target = dt, p, tau, target
        self.est = MG.estimator(p["v_h"])
        self.ctrl = MG.controller(p, self.est)
        self.first, self.th_hat, self.th_prev = True, None, None
        self.trk_prev, self.trk_rate, self.turn_prev = None, 0.0, 0.0

    def step(self, x, y, alt, th_mag, d_gyro, vg, vt):
        dt, p = self.dt, self.p
        t0 = time.perf_counter()
        if not self.first:
            self.est.update(self.th_prev, vg, dt)
        if self.th_hat is None:
            self.th_hat = th_mag
        else:
            self.th_hat += d_gyro
            self.th_hat += dt * G._wrap(th_mag - self.th_hat)
        th_meas = self.th_hat
        w = np.asarray(self.est.estimate(), float)
        th_ctrl = th_meas + self.est.bias
        self.ctrl.wind_sigma = self.est.wind_sigma()
        r_now = 0.0
        if not self.first:
            air = vt - w
            th_trk = np.arctan2(air[1], air[0])
            if self.trk_prev is not None:
                self.trk_rate += (G._wrap(th_trk - self.trk_prev) / dt - self.trk_rate) * min(1.0, dt / 0.3)
            self.trk_prev = th_trk
            r_now = self.trk_rate
        om = p["v_h"] / p["R"]
        xs, ys, ths, zs = G.predict_state(x, y, th_ctrl, alt, r_now, self.turn_prev * om,
                                          self.tau, p["v_h"], p["v_z"], w)
        turn, _, _, _ = self.ctrl.command((xs, ys, ths), self.target, w, zs)
        self.turn_prev, self.th_prev, self.first = turn, th_meas, False
        us = (time.perf_counter() - t0) * 1e6
        # which phase the law is in, for the display (gated_ratio is a pure function)
        pw = self.est.plan_wind(max(zs, 0.0) / p["v_z"])
        _, _, budget, r = G.gated_ratio((xs, ys, ths), self.target, pw, zs, p, self.ctrl.gate)
        if budget <= 1e-9:
            phase = 4
        elif r < self.ctrl.weave_min:
            phase = 0 if self.ctrl.wind_sigma > self.ctrl.sigma_hold else 1
        else:
            phase = 3 if r >= 1.0 else 2
        return dict(turn=float(turn), k=self.est.k, mu=float(self.est.mu[1]), wx=w[0], wy=w[1],
                    sigma=self.est.wind_sigma(), phase=phase, us=us)


class LineBrain:
    """A brain on the other end of a text line: the board, or host.cpp."""
    fmt = "%.17g"

    def _send(self, s):
        raise NotImplementedError

    def _recv(self):
        raise NotImplementedError

    def _expect(self, prefix, tries=200):
        for _ in range(tries):
            line = self._recv()
            if line is None:
                break
            if line.startswith(prefix):
                return line
        raise RuntimeError("the brain stopped answering (expected '%s')" % prefix)

    def reset(self, dt, p, tau, target):
        self._send("R " + " ".join(self.fmt % v for v in
                                   (dt, p["v_h"], p["v_z"], p["R"], tau, target[0], target[1])))
        self._expect("OK")

    def step(self, x, y, alt, th_mag, d_gyro, vg, vt):
        vals = (x, y, alt, th_mag, d_gyro, vg[0], vg[1], vt[0], vt[1])
        self._send("S " + " ".join(self.fmt % v for v in vals))
        f = self._expect("C ").split()
        return dict(turn=float(f[1]), k=float(f[2]), mu=float(f[3]), wx=float(f[4]),
                    wy=float(f[5]), sigma=float(f[6]), phase=int(f[7]), us=float(f[8]))


class ExeBrain(LineBrain):
    def __init__(self, path):
        import subprocess
        self.name = "laptop C++ (%s)" % os.path.basename(path)
        self.proc = subprocess.Popen([path], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     text=True, bufsize=1)
        self._expect("READY")

    def _send(self, s):
        self.proc.stdin.write(s + "\n")
        self.proc.stdin.flush()

    def _recv(self):
        line = self.proc.stdout.readline()
        return line.strip() if line else None


class BoardBrain(LineBrain):
    fmt = "%.7g"      # the board computes in float

    def __init__(self, port=None, baud=115200):
        try:
            import serial
            import serial.tools.list_ports
        except ImportError:
            sys.exit("Install pyserial first:  python -m pip install pyserial")
        if port is None:
            ports = list(serial.tools.list_ports.comports())
            usb = [q for q in ports if any(s in (q.description or "").upper()
                                           for s in ("CH340", "CP210", "USB-SERIAL", "USB SERIAL"))]
            pick = usb or ports
            if not pick:
                sys.exit("No serial port found. Is the NodeMCU plugged in, with the CH340 driver installed?")
            port = pick[0].device
        self.name = "NodeMCU on %s" % port
        print("  connecting to the board on %s ..." % port)
        self.ser = serial.Serial(port, baud, timeout=2.0)   # opening the port resets the board
        deadline = time.time() + 10.0
        while time.time() < deadline:                       # boot noise, servo self-test, READY
            line = self._recv()
            if line and "READY" in line:
                break
            if line is None:
                self._send("P")
        else:
            sys.exit("The board did not say READY. Is brain.ino uploaded, and the Serial Monitor closed?")
        self.ser.reset_input_buffer()

    def _send(self, s):
        self.ser.write((s + "\n").encode())

    def _recv(self):
        raw = self.ser.readline()
        return raw.decode("ascii", "ignore").strip() if raw else None


# ---------------------------------------------------------------------------
# The flight: sixdof.simulate6 with the guidance handed to the brain
# ---------------------------------------------------------------------------

def fly(brain, drop, gusty, six, on_step=None):
    V, x_trim, p, tau = six
    _, wind, h0, bias, W, d, sd = drop
    dt, h, gps_noise = M.DT, 0.01, M.GPS_NOISE
    rng = np.random.default_rng(sd)
    rng_gyro = np.random.default_rng(sd + 7919)
    h_bias, h_noise, g_noise = np.radians(bias), np.radians(3.0), np.radians(0.5)
    field = MG._field(W, d, sd) if gusty else None
    t_wind, w_now = [None], [np.asarray(wind, float)]

    def wind_ned(xe, yn, alt, t):
        if field is not None:
            el = 0.0 if t_wind[0] is None else max(t - t_wind[0], 0.0)
            t_wind[0] = t
            we, wn = field(xe, yn, alt, t, el)
        else:
            we, wn = wind
        w_now[0] = np.array([we, wn])
        return np.array([wn, we, 0.0])

    x = x_trim.copy()
    x[0:3] = (0.0, 0.0, -h0)
    x[3] = 0.0
    x[5] = np.pi / 2.0
    x[6:9] = x_trim[6:9] + X._T_ib(x[3], x[4], x[5]) @ wind_ned(0.0, 0.0, h0, 0.0)

    brain.reset(dt, p, tau, M.TARGET)
    t, delta, d_gyro = 0.0, 0.0, 0.0
    vg = vt = np.zeros(2)
    n_sub = max(int(round(dt / h)), 1)
    rows = []
    while -x[2] > 0.0 and t < 600.0:
        xe, yn, alt = x[1], x[0], -x[2]
        th_mag = np.pi / 2.0 - x[5] + h_bias + rng.normal(0.0, h_noise)
        out = brain.step(xe, yn, alt, th_mag, d_gyro, vg, vt)
        cmd = -float(out["turn"])
        x_prev, psi_prev = x.copy(), x[5]
        for _ in range(n_sub):
            delta += (cmd - delta) * (h / 0.1)
            x = X.rk4(x, delta, wind_ned(x[1], x[0], -x[2], t), V, h)
            t += h
        d_gyro = -(x[5] - psi_prev) + rng_gyro.normal(0.0, g_noise) * dt
        vned = X._T_ib(x[3], x[4], x[5]).T @ x[6:9]
        vt = np.array([vned[1], vned[0]]) + rng_gyro.normal(0.0, gps_noise, 2)
        vg = np.array([vned[1], vned[0]]) + rng.normal(0.0, gps_noise, 2)
        if -x[2] <= 0.0:
            f = x_prev[2] / (x_prev[2] - x[2])
            x[0:2] = x_prev[0:2] + f * (x[0:2] - x_prev[0:2])
            x[2] = 0.0
        row = dict(t=t, x=x[1], y=x[0], alt=-x[2], heading=np.pi / 2.0 - x[5],
                   wtx=w_now[0][0], wty=w_now[0][1], **out)
        rows.append(row)
        if on_step is not None:
            on_step(row)
    miss = float(np.hypot(x[1] - M.TARGET[0], x[0] - M.TARGET[1]))
    return rows, miss


def ghost(drop, gusty, six):
    """The published algorithm (EKF + predictive law) on the same drop, with
    its wind estimate recorded: merged.py's 'ekf' configuration."""
    V, x_trim, p, tau = six
    _, wind, h0, bias, W, d, sd = drop
    last = [np.asarray(wind, float)]
    kw = dict(height0=h0, dt=M.DT, gps_noise=M.GPS_NOISE, seed=sd, predict_tau=tau,
              predict_rate="track", heading_bias_deg=bias)
    if gusty:
        field = MG._field(W, d, sd)

        def fn(*a):
            last[0] = np.asarray(field(*a), float)
            return last[0]
        kw["wind_true_fn"] = fn

    class Rec:
        def __init__(self, inner):
            self.inner, self.err = inner, []

        def update(self, th, v, dt):
            self.inner.update(th, v, dt)
            self.err.append(float(np.hypot(*(np.asarray(self.inner.estimate()) - last[0]))))

        def __getattr__(self, name):
            return getattr(self.inner, name)

    est = Rec(K.WindEKF(va0=p["v_h"]))
    out = X.simulate6(M.TARGET, wind, p, V, x_trim, wind_estimator=est, **kw)
    out["werr"] = np.array(est.err)
    return out


# ---------------------------------------------------------------------------
# The live display
# ---------------------------------------------------------------------------

BLUE, GREY, INK, RED, MUTED = "#2563eb", "#9ca3af", "#111827", "#dc2626", "#6b7280"


class Display:
    def __init__(self, drop, gusty, gh, brain_name, p):
        import matplotlib.pyplot as plt
        self.plt = plt
        plt.ion()
        i, wind, h0, bias, W, d, sd = drop
        self.gh = gh
        fig = plt.figure(figsize=(14, 7.8))
        try:
            fig.canvas.manager.set_window_title("Guided airdrop: hardware-in-the-loop")
        except Exception:
            pass
        gs = fig.add_gridspec(4, 2, width_ratios=[1.25, 1], height_ratios=[1.05, 1, 1, 1],
                              hspace=0.62, wspace=0.16, left=0.05, right=0.98, top=0.92, bottom=0.12)
        fig.suptitle("Drop %d of 150 unseen drops   ·   %s wind %.1f m/s   ·   released at %.0f m   ·   my algorithm running on: %s"
                     % (i, "gusty" if gusty else "steady", W, h0, brain_name), fontsize=11.5, color=INK)

        # --- map ---
        ax = fig.add_subplot(gs[:, 0])
        g = gh["track"]
        self.pts_x = list(g[:, 1]) + [0.0, M.TARGET[0]]
        self.pts_y = list(g[:, 2]) + [0.0, M.TARGET[1]]
        ax.set_aspect("equal", adjustable="box")
        self._fit(ax)
        ax.grid(True, color="#e5e7eb", lw=0.8)
        ax.set_xlabel("east (m)")
        ax.set_ylabel("north (m)")
        ax.plot(*M.TARGET, marker="X", ms=14, color=RED, ls="none", label="target", zorder=5)
        ax.plot(0, 0, marker="o", ms=6, color=INK, ls="none", label="release point", zorder=5)
        self.g_line, = ax.plot([], [], color=GREY, lw=2, ls="--",
                               label="simple wind filter (laptop)")
        self.line, = ax.plot([], [], color=BLUE, lw=2, label="my algorithm")
        self.dot, = ax.plot([], [], marker="o", ms=8, color=BLUE, zorder=6)
        self.nose, = ax.plot([], [], color=BLUE, lw=3, zorder=6)
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.06), ncol=2, fontsize=9, frameon=False)
        self.ax = ax

        # --- status: what the brain is doing, and the wind ---
        st = fig.add_subplot(gs[0, 1])
        st.axis("off")
        self.status = st.text(0.0, 0.5, "", transform=st.transAxes, fontsize=12, color=INK,
                              va="center", family="monospace")
        rose = st.inset_axes([0.74, -0.15, 0.26, 1.3])
        rose.set_aspect("equal")
        lim = 3.6
        rose.set_xlim(-lim, lim)
        rose.set_ylim(-lim, lim)
        rose.set_xticks([])
        rose.set_yticks([])
        for s in rose.spines.values():
            s.set_visible(False)
        for rad in (1, 2, 3):
            rose.add_patch(plt.Circle((0, 0), rad, fill=False, ec="#e5e7eb", lw=0.8))
        rose.text(0, lim * 0.98, "N", ha="center", va="top", fontsize=8, color=MUTED)
        rose.set_title("wind (rings 1, 2, 3 m/s)\nblack true, blue estimated", fontsize=8, color=MUTED)
        self.q_true = rose.quiver(0, 0, 0, 0, angles="xy", scale_units="xy", scale=1,
                                  color=INK, width=0.03, zorder=3)
        self.q_est = rose.quiver(0, 0, 0, 0, angles="xy", scale_units="xy", scale=1,
                                 color=BLUE, width=0.03, zorder=4)

        # --- time panels ---
        t_end = max(gh["t_total"], h0 / p["v_z"]) * 1.05
        self.axk = fig.add_subplot(gs[1, 1])
        self.axw = fig.add_subplot(gs[2, 1], sharex=self.axk)
        self.axt = fig.add_subplot(gs[3, 1], sharex=self.axk)
        self.axk.set_xlim(0, t_end)
        self.axk.set_title("Skid my algorithm has learned, k (s)", fontsize=10, loc="left")
        self.axk.set_ylim(-2.1, 0.6)
        self.axk.axhline(0, color=GREY, lw=0.8)
        self.k_line, = self.axk.plot([], [], color=BLUE, lw=2)

        self.axw.set_title("Wind error (m/s)", fontsize=10, loc="left")
        self.tg, self.werr_g = (np.arange(len(gh["werr"])) + 1) * M.DT, gh["werr"]
        self.axw.set_ylim(0, min(max(2.0, 1.1 * float(np.percentile(gh["werr"], 95))), 4.0))
        self.wg_line, = self.axw.plot([], [], color=GREY, lw=2, ls="--", label="simple wind filter")
        self.w_line, = self.axw.plot([], [], color=BLUE, lw=2, label="my algorithm")
        self.axw.legend(loc="upper right", fontsize=8.5)

        self.axt.set_title("Thinking time per step (ms)", fontsize=10, loc="left")
        self.axt.axhline(1000 * M.DT, color=RED, lw=1, ls=":")
        self.axt.text(0.01, 1000 * M.DT, " real-time limit: one step is %.0f ms" % (1000 * M.DT),
                      transform=self.axt.get_yaxis_transform(), fontsize=8, color=RED, va="bottom")
        self.axt.set_ylim(0, 1000 * M.DT * 1.4)
        self.axt.set_xlabel("time since release (s)")
        self.t_line, = self.axt.plot([], [], color=BLUE, lw=1.5)
        for a in (self.axk, self.axw, self.axt):
            a.grid(True, color="#e5e7eb", lw=0.8)
        self.rows = []
        self.fig = fig
        plt.show(block=False)

    def _fit(self, ax, pad=8.0):
        """Map limits holding every point seen so far, with a margin."""
        ax.set_xlim(min(self.pts_x) - pad, max(self.pts_x) + pad)
        ax.set_ylim(min(self.pts_y) - pad, max(self.pts_y) + pad)

    def add(self, row):
        self.rows.append(row)

    def draw(self):
        r = self.rows
        if not r:
            return
        t = r[-1]["t"]
        x = np.array([q["x"] for q in r])
        y = np.array([q["y"] for q in r])
        ts = np.array([q["t"] for q in r])
        self.line.set_data(x, y)
        self.dot.set_data([x[-1]], [y[-1]])
        hd = r[-1]["heading"]
        self.nose.set_data([x[-1], x[-1] + 3 * np.cos(hd)], [y[-1], y[-1] + 3 * np.sin(hd)])
        g = self.gh["track"]
        m = g[:, 0] <= t
        self.g_line.set_data(g[m, 1], g[m, 2])
        x0, x1 = self.ax.get_xlim()
        y0, y1 = self.ax.get_ylim()
        if x.min() < x0 + 2 or x.max() > x1 - 2 or y.min() < y0 + 2 or y.max() > y1 - 2:
            self.pts_x += [x.min(), x.max()]
            self.pts_y += [y.min(), y.max()]
            self._fit(self.ax)
        self.q_true.set_UVC(r[-1]["wtx"], r[-1]["wty"])
        self.q_est.set_UVC(r[-1]["wx"], r[-1]["wy"])
        self.k_line.set_data(ts, [q["k"] for q in r])
        self.w_line.set_data(ts, [np.hypot(q["wx"] - q["wtx"], q["wy"] - q["wty"]) for q in r])
        mg = self.tg <= t
        self.wg_line.set_data(self.tg[mg], self.werr_g[mg])
        ms = np.array([q["us"] for q in r]) / 1000.0
        self.t_line.set_data(ts, ms)
        if ms.max() > self.axt.get_ylim()[1]:
            self.axt.set_ylim(0, ms.max() * 1.2)
        brake = {1.0: "<< LEFT brake", -1.0: "RIGHT brake >>"}.get(r[-1]["turn"], "brakes off")
        self.status.set_text("time   %5.1f s\nheight %5.1f m\n\n%s\n%s\n\nskid k %+.2f s   gust weight %.2f"
                             % (t, r[-1]["alt"], PHASES[r[-1]["phase"]], brake, r[-1]["k"], r[-1]["mu"]))
        self.fig.canvas.draw_idle()

    def finish(self, miss, gh):
        self.draw()
        g = self.gh["track"]
        self.g_line.set_data(g[:, 1], g[:, 2])
        self.wg_line.set_data(self.tg, self.werr_g)
        self.ax.plot(g[-1, 1], g[-1, 2], marker="o", ms=9, mfc="white", mec=GREY, mew=2, zorder=6)
        for rad, c in ((gh["miss"], GREY), (miss, BLUE)):
            self.ax.add_patch(self.plt.Circle(M.TARGET, rad, fill=False, ec=c, lw=1, ls=":"))
        self.pts_x += list(g[:, 1])
        self.pts_y += list(g[:, 2])
        self._fit(self.ax)
        r = self.rows[-1]
        self.status.set_text("LANDED after %.1f s\n\nsimple wind filter missed by %5.2f m\nmy algorithm missed by %5.2f m\n\nskid k learned %+.2f s"
                             % (r["t"], gh["miss"], miss, r["k"]))
        self.fig.canvas.draw_idle()


# ---------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--board", nargs="?", const="auto", default=None,
                    help="fly with the NodeMCU (optionally name the port, e.g. COM5)")
    ap.add_argument("--exe", default=None, help="fly with a laptop build of brain.h")
    ap.add_argument("--drop", type=int, default=DEFAULT_DROP)
    ap.add_argument("--gusty", action="store_true")
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--no-plot", action="store_true")
    ap.add_argument("--log", default=None)
    a = ap.parse_args()

    if a.board:
        brain = BoardBrain(None if a.board == "auto" else a.board)
    elif a.exe:
        brain = ExeBrain(a.exe)
    else:
        brain = PyBrain()

    drop = M.draws(150, 1)[a.drop]
    print("  setting up the 6-DOF canopy ...")
    six = setup()
    print("  flying the simple wind filter on drop %d for comparison ..." % a.drop)
    gh = ghost(drop, a.gusty, six)
    print("  simple wind filter missed by %.2f m. Now my algorithm, on the %s." % (gh["miss"], brain.name))

    disp = None if a.no_plot else Display(drop, a.gusty, gh, brain.name, six[2])
    t_wall0 = time.perf_counter()
    last_draw = [0.0]

    def on_step(row):
        if disp is not None:
            disp.add(row)
            if row["t"] - last_draw[0] >= 0.2:
                disp.draw()
                last_draw[0] = row["t"]
                disp.plt.pause(0.001)
        if a.speed > 0:
            ahead = row["t"] / a.speed - (time.perf_counter() - t_wall0)
            if ahead > 0:
                if disp is not None:
                    disp.plt.pause(ahead)
                else:
                    time.sleep(ahead)

    rows, miss = fly(brain, drop, a.gusty, six, on_step)
    wall = time.perf_counter() - t_wall0
    us = np.array([r["us"] for r in rows])
    print("  my algorithm missed by %.2f m  (simple wind filter %.2f m)" % (miss, gh["miss"]))
    print("  %d steps; thinking time per step: median %.2f ms, worst %.2f ms (limit %.0f ms)"
          % (len(rows), np.median(us) / 1000, us.max() / 1000, 1000 * M.DT))
    print("  learned skid k = %.2f s; flight %.1f s simulated in %.1f s"
          % (rows[-1]["k"], rows[-1]["t"], wall))
    if a.log:
        keys = list(rows[0].keys())
        with open(a.log, "w") as f:
            f.write(",".join(keys) + "\n")
            for r in rows:
                f.write(",".join("%.6g" % r[k] for k in keys) + "\n")
        print("  wrote %s" % a.log)
    if disp is not None:
        disp.finish(miss, gh)
        disp.plt.ioff()
        disp.plt.show()


if __name__ == "__main__":
    main()
