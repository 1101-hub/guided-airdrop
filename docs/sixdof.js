/* ===========================================================================
   sixdof.js — the "real canopy": the 6-DOF parafoil of ../model/sixdof.py,
   ported line for line so the page flies what the paper flies.

     sixdof.py  -> derivs, rk4, Tib        (the equations of motion)
     ../demo/hil.py fly() -> fly6          (the closed loop, one brain per drop)

   The vehicle's constants come from sixdof_data.js, written by
   model/export_sixdof.py. A real canopy rolls into each turn, sinks faster
   while turning and skids sideways, so its path answers the brakes about
   1.4 s late; the kinematic model in physics.js does none of that.
   =========================================================================== */
import { SIX } from './sixdof_data.js?v=13';
import { rng } from './physics.js?v=13';

const RHO = 1.225, GRAV = 9.81;

/* Inertial -> body rotation, Eq. (12). Rows of the 3x3 matrix. */
export function Tib(phi, th, psi) {
  const cf = Math.cos(phi), sf = Math.sin(phi), ct = Math.cos(th), st = Math.sin(th);
  const cp = Math.cos(psi), sp = Math.sin(psi);
  return [
    [ct * cp, ct * sp, -st],
    [sf * st * cp - cf * sp, sf * st * sp + cf * cp, sf * ct],
    [cf * st * cp + sf * sp, cf * st * sp - sf * cp, cf * ct]];
}

/* sixdof.derivs: state [N, E, D, phi, theta, psi, u, v, w, p, q, r],
   delta the asymmetric brake in [-1, 1], W the wind in NED. */
export function derivs(x, delta, W) {
  const phi = x[3], th = x[4], psi = x[5];
  const u = x[6], v = x[7], w = x[8], p = x[9], q = x[10], r = x[11];
  const k = SIX.coef;
  const cf = Math.cos(phi), sf = Math.sin(phi), ct = Math.cos(th), st = Math.sin(th);
  const cp = Math.cos(psi), sp = Math.sin(psi);
  const t11 = ct * cp, t12 = ct * sp, t13 = -st;
  const t21 = sf * st * cp - cf * sp, t22 = sf * st * sp + cf * cp, t23 = sf * ct;
  const t31 = cf * st * cp + sf * sp, t32 = cf * st * sp - sf * cp, t33 = cf * ct;
  const WN = W[0], WE = W[1], WD = W[2];
  const wbx = t11 * WN + t12 * WE + t13 * WD;
  const wby = t21 * WN + t22 * WE + t23 * WD;
  const wbz = t31 * WN + t32 * WE + t33 * WD;
  const ur = u - wbx, vr = v - wby, wr = w - wbz;
  const Va = Math.sqrt(ur * ur + vr * vr + wr * wr);
  const alpha = Math.atan2(wr, ur);
  const beta = Math.asin(Math.max(-1.0, Math.min(1.0, vr / Math.max(Va, 1e-9))));
  const qS = 0.5 * RHO * Va * Va * SIX.S;
  const b = SIX.b, c = SIX.c;
  const CL = k.CL0 + k.CLa * alpha;
  const CD = k.CD0 + k.CDa2 * alpha * alpha;
  const ca = Math.cos(alpha), sa = Math.sin(alpha);
  const m = SIX.m, mg = SIX.m * GRAV;
  let Fx = qS * (-CD * ca + CL * sa) - mg * st;
  let Fy = qS * k.CYb * beta + mg * sf * ct;
  let Fz = qS * (-CD * sa - CL * ca) + mg * cf * ct;
  const hb = b / (2.0 * Va), hc = c / (2.0 * Va);
  let Mx = qS * b * (k.Clb * beta + hb * k.Clp * p + hb * k.Clr * r + k.Clda * delta);
  let My = qS * c * (k.Cm0 + k.Cma * alpha + hc * k.Cmq * q);
  let Mz = qS * b * (k.Cnb * beta + hb * k.Cnp * p + hb * k.Cnr * r + k.Cnda * delta);
  // -m w x v
  Fx -= m * (q * w - r * v); Fy -= m * (r * u - p * w); Fz -= m * (p * v - q * u);
  const [rx, ry, rz] = SIX.r;
  // vbar = v_rel + w x r ; Pam = Ia vbar ; wW = Ia (w x Wb)
  const vbx = ur + (q * rz - r * ry), vby = vr + (r * rx - p * rz), vbz = wr + (p * ry - q * rx);
  const [[a11, a12, a13], [a21, a22, a23], [a31, a32, a33]] = SIX.Ia;
  const Px = a11 * vbx + a12 * vby + a13 * vbz;
  const Py = a21 * vbx + a22 * vby + a23 * vbz;
  const Pz = a31 * vbx + a32 * vby + a33 * vbz;
  const cx = q * wbz - r * wby, cy = r * wbx - p * wbz, cz = p * wby - q * wbx;
  const Wx = a11 * cx + a12 * cy + a13 * cz;
  const Wy = a21 * cx + a22 * cy + a23 * cz;
  const Wz = a31 * cx + a32 * cy + a33 * cz;
  // - w x Pam - wW
  const wpx = q * Pz - r * Py, wpy = r * Px - p * Pz, wpz = p * Py - q * Px;
  Fx -= wpx + Wx; Fy -= wpy + Wy; Fz -= wpz + Wz;
  // moments: - w x (J w) - r x (w x Pam) - w x (Ii w) + sign * r x wW
  const [[j11, j12, j13], [j21, j22, j23], [j31, j32, j33]] = SIX.JI;   // J + Ii
  const Jx = j11 * p + j12 * q + j13 * r;
  const Jy = j21 * p + j22 * q + j23 * r;
  const Jz = j31 * p + j32 * q + j33 * r;
  Mx -= q * Jz - r * Jy; My -= r * Jx - p * Jz; Mz -= p * Jy - q * Jx;
  Mx -= ry * wpz - rz * wpy; My -= rz * wpx - rx * wpz; Mz -= rx * wpy - ry * wpx;
  const s = SIX.windSign;
  Mx += s * (ry * Wz - rz * Wy); My += s * (rz * Wx - rx * Wz); Mz += s * (rx * Wy - ry * Wx);
  const rhs = [Fx, Fy, Fz, Mx, My, Mz];
  const out = new Array(12);
  out[0] = t11 * u + t21 * v + t31 * w;
  out[1] = t12 * u + t22 * v + t32 * w;
  out[2] = t13 * u + t23 * v + t33 * w;
  const tt = st / ct;
  out[3] = p + (q * sf + r * cf) * tt;
  out[4] = q * cf - r * sf;
  out[5] = (q * sf + r * cf) / ct;
  for (let i = 0; i < 6; i++) {
    let acc = 0;
    for (let j = 0; j < 6; j++) acc += SIX.Minv[i][j] * rhs[j];
    out[6 + i] = acc;
  }
  return out;
}

export function rk4(x, delta, W, h) {
  const k1 = derivs(x, delta, W);
  const k2 = derivs(x.map((v, i) => v + 0.5 * h * k1[i]), delta, W);
  const k3 = derivs(x.map((v, i) => v + 0.5 * h * k2[i]), delta, W);
  const k4 = derivs(x.map((v, i) => v + h * k3[i]), delta, W);
  return x.map((v, i) => v + (h / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]));
}

/* What the guidance is told about this canopy, and its measured path lag. */
export const SIX_PARAMS = SIX.params;
export const SIX_TAU = SIX.tau;

/* One descent of the 6-DOF canopy with `brain` steering: hil.py fly() for a
   steady wind. The plane is x east, y north; heading th = 90 deg - yaw. The
   brain sees what a real one would: the compass (biased and noisy), the gyro's
   heading change, GNSS velocity, position and height. Never the wind. */
export function fly6(brain, {
  target = [20, 10], windTrue = [0, 0], height0 = 40, headingBiasDeg = 0, seed = 0,
  gpsNoise = 0.25, headingNoiseDeg = 3.0, gyroNoiseDeg = 0.5, dt = 0.05, h = 0.01,
  servoTau = 0.1,
} = {}) {
  const r = rng(seed), rg = rng(seed + 7919);
  const hBias = headingBiasDeg * Math.PI / 180, hNoise = headingNoiseDeg * Math.PI / 180;
  const gNoise = gyroNoiseDeg * Math.PI / 180;
  const W = [windTrue[1], windTrue[0], 0.0];          // NED

  // Release: steady glide, already moving with the air, heading east.
  let x = SIX.xTrim.slice();
  x[0] = 0.0; x[1] = 0.0; x[2] = -height0; x[3] = 0.0; x[5] = Math.PI / 2.0;
  const T0 = Tib(x[3], x[4], x[5]);
  for (let i = 0; i < 3; i++)
    x[6 + i] = SIX.xTrim[6 + i] + (T0[i][0] * W[0] + T0[i][1] * W[1] + T0[i][2] * W[2]);

  brain.reset(dt, SIX.params, SIX.tau, target);
  let t = 0.0, delta = 0.0, dGyro = 0.0, vg = [0, 0], vt = [0, 0];
  const nSub = Math.max(Math.round(dt / h), 1);
  const track = [];
  let out = null;
  while (-x[2] > 0.0 && t < 600.0) {
    const xe = x[1], yn = x[0], alt = -x[2];
    const thMag = Math.PI / 2.0 - x[5] + hBias + r.normal(0, hNoise);
    out = brain.step(xe, yn, alt, thMag, dGyro, vg, vt);
    const cmd = -out.turn;
    const xPrev = x.slice(), psiPrev = x[5];
    for (let i = 0; i < nSub; i++) {
      delta += (cmd - delta) * (h / servoTau);
      x = rk4(x, delta, W, h);
      t += h;
    }
    dGyro = -(x[5] - psiPrev) + rg.normal(0, gNoise) * dt;
    const T = Tib(x[3], x[4], x[5]);
    const vN = T[0][0] * x[6] + T[1][0] * x[7] + T[2][0] * x[8];
    const vE = T[0][1] * x[6] + T[1][1] * x[7] + T[2][1] * x[8];
    vt = [vE + rg.normal(0, gpsNoise), vN + rg.normal(0, gpsNoise)];
    vg = [vE + r.normal(0, gpsNoise), vN + r.normal(0, gpsNoise)];
    if (-x[2] <= 0.0) {
      const f = xPrev[2] / (xPrev[2] - x[2]);          // D goes from - to +
      x[0] = xPrev[0] + f * (x[0] - xPrev[0]);
      x[1] = xPrev[1] + f * (x[1] - xPrev[1]);
      x[2] = 0.0;
    }
    track.push([t, x[1], x[0], -x[2], Math.PI / 2.0 - x[5], out.mode]);
  }
  const landing = [x[1], x[0]];
  const w = out ? out.wind : [0, 0];
  return {
    track, landing, tTotal: t,
    miss: Math.hypot(landing[0] - target[0], landing[1] - target[1]),
    windErr: brain.estimates ? Math.hypot(w[0] - windTrue[0], w[1] - windTrue[1]) : null,
  };
}
