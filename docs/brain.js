/* ===========================================================================
   brain.js — what steers the canopy, one step every 0.05 s.

     MergedBrain  the new algorithm: a port of ../demo/brain/brain.h, itself a
                  line-for-line port of model/merged.py on the guidance side of
                  sixdof.simulate6 (heading fusion, two skid-aware wind filters
                  weighted by Bayes' rule, the gust forecast, the prediction
                  one path lag ahead, the out-and-back law)
     EkfBrain     the earlier algorithm: one wind filter (physics.js WindEKF)
                  that assumes the canopy travels where it points, with the
                  same prediction and the same out-and-back law
     FixedBrain   no filter: a wind handed to it (zero, or the true wind)

   Every brain has step(x, y, alt, thMag, dGyro, vg, vt): position, height,
   the raw compass heading, the gyro's heading change and two GNSS velocity
   readings from the last step. flyKin flies one on the kinematic canopy;
   sixdof.js fly6 flies one on the 6-DOF canopy.
   =========================================================================== */
import { WindEKF, OutAndBackGuidance, rng } from './physics.js?v=13';

const TAU2 = 2 * Math.PI;
const wrap = a => ((a + Math.PI) % TAU2 + TAU2) % TAU2 - Math.PI;
const HEADING_TAU = 1.0;

/* guidance.predict_state: where the canopy will be after its lag tau if the
   turn rate relaxes from rateNow to rateCmd (a first-order lag). */
export function predictState(x, y, th, z, rateNow, rateCmd, tau, vh, vz, wind, n = 10) {
  if (!tau) return [x, y, th, z];
  const h = tau / n;
  for (let k = 0; k < n; k++) {
    const tm = (k + 0.5) * h;
    const r = rateCmd + (rateNow - rateCmd) * Math.exp(-tm / tau);
    const thm = th + r * h / 2.0;
    x += (vh * Math.cos(thm) + wind[0]) * h;
    y += (vh * Math.sin(thm) + wind[1]) * h;
    th += r * h;
  }
  return [x, y, th, Math.max(z - vz * tau, 1e-6)];
}

/* ---------------------------------------------- merged.SkidEKF (brain.h) */
/* State [mx, my, gx, gy, va, b, k]: mean wind, gust (Ornstein-Uhlenbeck),
   airspeed, compass bias, skid coefficient. The canopy travels along
   heading + b + k * turn rate. */
class SkidEKF {
  constructor(va0, gustSigma, gustTau = 2.5, rateTau = 0.5) {
    const pWind = 4, pVa = 0.5, pBias = 0.3, pK = 1;
    const qMean = 0.02, qVa = 1e-4, qBias = 1e-6, qK = 1e-4;
    this.x = [0, 0, 0, 0, va0, 0, 0];
    const pd = [pWind, pWind, gustSigma, gustSigma, pVa, pBias, pK];
    const qd = [qMean, qMean, 0, 0, qVa, qBias, qK];
    this.q = qd.map(v => v * v);
    this.P = pd.map((v, i) => pd.map((_, j) => (i === j ? v * v : 0)));
    this.sig = gustSigma; this.tau = gustTau; this.r2 = 0.25 * 0.25;
    this.vaLo = 0.6 * va0; this.vaHi = 1.6 * va0;
    this.pWindInit = 1.5; this.biasLimit = Math.PI / 4; this.kLimit = 2;
    this.rateTau = rateTau; this.rate = 0; this.thPrev = 0;
    this.hasPrev = false; this.hasLast = false; this.n = 0;
    this.y = [0, 0]; this.S = [[0, 0], [0, 0]];
  }
  predict(dt) {
    const a = Math.exp(-dt / this.tau);
    const f = [1, 1, a, a, 1, 1, 1];
    this.x[2] *= a; this.x[3] *= a;
    for (let i = 0; i < 7; i++) for (let j = 0; j < 7; j++) this.P[i][j] *= f[i] * f[j];
    const g2 = this.sig * this.sig * (1 - a * a);
    for (let i = 0; i < 7; i++) this.P[i][i] += this.q[i] * dt;
    this.P[2][2] += g2; this.P[3][3] += g2;
  }
  update(heading, vx, vy, dt) {
    if (this.hasPrev) {
      const raw = wrap(heading - this.thPrev) / dt;
      this.rate += (raw - this.rate) * Math.min(1, dt / this.rateTau);
    }
    this.thPrev = heading; this.hasPrev = true;
    this.predict(dt);
    const [mx, my, gx, gy, va, b, k] = this.x, r = this.rate, P = this.P;
    const th = heading + b + k * r, c = Math.cos(th), s = Math.sin(th);
    if (this.n === 0) {                     // first fix: wind = ground - air velocity
      this.x[0] = vx - va * c; this.x[1] = vy - va * s;
      for (let i = 0; i < 7; i++) { P[0][i] = P[i][0] = 0; P[1][i] = P[i][1] = 0; }
      P[0][0] = P[1][1] = this.pWindInit * this.pWindInit;
      this.n++; this.hasLast = false;
      return;
    }
    const H = [[1, 0, 1, 0, c, -va * s, -va * s * r], [0, 1, 0, 1, s, va * c, va * c * r]];
    const yv = [vx - (va * c + mx + gx), vy - (va * s + my + gy)];
    const PHt = Array.from({ length: 7 }, (_, i) => [0, 1].map(m => {
      let acc = 0; for (let j = 0; j < 7; j++) acc += P[i][j] * H[m][j]; return acc;
    }));
    const Sy = [0, 1].map(m => [0, 1].map(n => {
      let acc = 0; for (let j = 0; j < 7; j++) acc += H[m][j] * PHt[j][n];
      return acc + (m === n ? this.r2 : 0);
    }));
    const det = Sy[0][0] * Sy[1][1] - Sy[0][1] * Sy[1][0];
    const Si = [[Sy[1][1] / det, -Sy[0][1] / det], [-Sy[1][0] / det, Sy[0][0] / det]];
    const K = PHt.map(row => [0, 1].map(n => row[0] * Si[0][n] + row[1] * Si[1][n]));
    for (let i = 0; i < 7; i++) this.x[i] += K[i][0] * yv[0] + K[i][1] * yv[1];
    // Joseph form: P = (I - KH) P (I - KH)^T + K R K^T
    const A = K.map((Ki, i) => H[0].map((_, j) => (i === j ? 1 : 0) - (Ki[0] * H[0][j] + Ki[1] * H[1][j])));
    const T = A.map(Ai => P[0].map((_, j) => {
      let acc = 0; for (let m = 0; m < 7; m++) acc += Ai[m] * P[m][j]; return acc;
    }));
    for (let i = 0; i < 7; i++)
      for (let j = 0; j < 7; j++) {
        let acc = 0; for (let m = 0; m < 7; m++) acc += T[i][m] * A[j][m];
        P[i][j] = acc + this.r2 * (K[i][0] * K[j][0] + K[i][1] * K[j][1]);
      }
    this.x[4] = Math.max(this.vaLo, Math.min(this.vaHi, this.x[4]));
    this.x[5] = Math.max(-this.biasLimit, Math.min(this.biasLimit, this.x[5]));
    this.x[6] = Math.max(-this.kLimit, Math.min(this.kLimit, this.x[6]));
    this.n++; this.hasLast = true;
    this.y = yv; this.S = Sy;
  }
  static ou(T, tau) { T = Math.max(T, 1e-3); return tau * (1 - Math.exp(-T / tau)) / T; }
  bias() { return this.x[5] + this.x[6] * this.rate; }
  windSigma() { return Math.sqrt(this.P[0][0] + this.P[1][1]); }
}

/* merged.FilterBank: the steady-air and the gusty-air filter, Bayes-weighted. */
class Bank {
  constructor(va0) {
    this.f = [new SkidEKF(va0, 0), new SkidEKF(va0, 0.8)];
    this.ll = [0, 0]; this.mu = [0.5, 0.5]; this.memory = 5;
  }
  update(heading, vx, vy, dt) {
    const lam = Math.exp(-dt / this.memory);
    for (let j = 0; j < 2; j++) {
      const f = this.f[j];
      f.update(heading, vx, vy, dt);
      if (f.hasLast) {
        const S = f.S, [y0, y1] = f.y;
        const det = S[0][0] * S[1][1] - S[0][1] * S[1][0];
        const quad = (S[1][1] * y0 * y0 - (S[0][1] + S[1][0]) * y0 * y1 + S[0][0] * y1 * y1) / det;
        this.ll[j] = lam * this.ll[j] - 0.5 * (quad + Math.log(4 * Math.PI * Math.PI * det));
      }
    }
    const m = Math.max(this.ll[0], this.ll[1]);
    const w0 = Math.exp(this.ll[0] - m), w1 = Math.exp(this.ll[1] - m);
    this.mu = [w0 / (w0 + w1), w1 / (w0 + w1)];
  }
  estimate() {
    const [a, b] = this.f, [m0, m1] = this.mu;
    return [m0 * (a.x[0] + a.x[2]) + m1 * (b.x[0] + b.x[2]),
            m0 * (a.x[1] + a.x[3]) + m1 * (b.x[1] + b.x[3])];
  }
  planWind(T) {
    let wx = 0, wy = 0;
    for (let j = 0; j < 2; j++) {
      const f = this.f[j], o = SkidEKF.ou(T, f.tau);
      wx += this.mu[j] * (f.x[0] + f.x[2] * o);
      wy += this.mu[j] * (f.x[1] + f.x[3] * o);
    }
    return [wx, wy];
  }
  bias() { return this.mu[0] * this.f[0].bias() + this.mu[1] * this.f[1].bias(); }
  k() { return this.mu[0] * this.f[0].x[6] + this.mu[1] * this.f[1].x[6]; }
  windSigma() { return this.f[0].windSigma(); }   // the hold waits for the steady filter
}

/* The common loop of every brain: heading fusion, the air-track turn rate,
   the prediction, the out-and-back law. Subclasses supply the wind. */
class BaseBrain {
  reset(dt, params, tau, target) {
    this.dt = dt; this.p = params; this.tau = tau; this.target = target;
    this.ctrl = new OutAndBackGuidance(params);
    this.first = true; this.thHat = null; this.thPrev = 0;
    this.trkPrev = null; this.trkRate = 0; this.turnPrev = 0;
    this.init();
  }
  init() {}
  learn() {}
  step(x, y, alt, thMag, dGyro, vg, vt) {
    const dt = this.dt, { vh, vz, R } = this.p;
    if (!this.first) this.learn(this.thPrev, vg, dt);
    if (this.thHat === null) this.thHat = thMag;          // gyro carries, compass corrects
    else { this.thHat += dGyro; this.thHat += (dt / HEADING_TAU) * wrap(thMag - this.thHat); }
    const thMeas = this.thHat;
    const { w, thCtrl, sigma } = this.read(thMeas);
    this.ctrl.windSigma = sigma;
    let rNow = 0;
    if (!this.first) {
      const thTrk = Math.atan2(vt[1] - w[1], vt[0] - w[0]);
      if (this.trkPrev !== null)
        this.trkRate += (wrap(thTrk - this.trkPrev) / dt - this.trkRate) * Math.min(1, dt / 0.3);
      this.trkPrev = thTrk;
      rNow = this.trkRate;
    }
    const [xs, ys, ths, zs] = predictState(x, y, thCtrl, alt, rNow, this.turnPrev * (vh / R),
                                           this.tau, vh, vz, w);
    const cmd = this.ctrl.command([xs, ys, ths], this.target, this.plan(w, zs), zs);
    this.turnPrev = cmd.turn; this.thPrev = thMeas; this.first = false;
    return { turn: cmd.turn, mode: cmd.mode, wind: w, ...this.extra() };
  }
  plan(w) { return w; }
  extra() { return {}; }
}

export class MergedBrain extends BaseBrain {
  get estimates() { return true; }
  init() { this.bank = new Bank(this.p.vh); }
  learn(th, vg, dt) { this.bank.update(th, vg[0], vg[1], dt); }
  read(thMeas) {
    return { w: this.bank.estimate(), thCtrl: thMeas + this.bank.bias(), sigma: this.bank.windSigma() };
  }
  plan(w, zs) { return this.bank.planWind(Math.max(zs, 0) / this.p.vz); }
  extra() { return { k: this.bank.k(), mu: this.bank.mu[1] }; }
}

export class EkfBrain extends BaseBrain {
  get estimates() { return true; }
  init() { this.ekf = new WindEKF(this.p.vh); }
  learn(th, vg, dt) { this.ekf.update(th, vg, dt); }
  read(thMeas) {
    return { w: this.ekf.estimate(), thCtrl: thMeas + this.ekf.bias, sigma: this.ekf.windSigma() };
  }
}

export class FixedBrain extends BaseBrain {
  constructor(wind = [0, 0]) { super(); this.wind = wind; }
  get estimates() { return false; }
  read(thMeas) { return { w: this.wind, thCtrl: thMeas, sigma: 0 }; }
}

/* One descent of the kinematic ("ideal") canopy with a brain steering: the
   physics of physics.js simulate(), the sensors handed over as fly6 does. */
export function flyKin(brain, {
  target = [20, 10], windTrue = [0, 0], params, height0 = 40, headingBiasDeg = 0, seed = 0,
  gpsNoise = 0.25, headingNoiseDeg = 3.0, gyroNoiseDeg = 0.5, dt = 0.05,
} = {}) {
  const { vh, vz, R } = params, omega = vh / R;
  const r = rng(seed), rg = rng(seed + 7919);
  const hBias = headingBiasDeg * Math.PI / 180, hNoise = headingNoiseDeg * Math.PI / 180;
  const gNoise = gyroNoiseDeg * Math.PI / 180;
  brain.reset(dt, params, 0, target);
  let x = 0, y = 0, th = 0, z = height0, t = 0, dGyro = 0, vg = [0, 0], vt = [0, 0], out = null;
  const track = [];
  while (z > 0 && track.length < 40000) {
    out = brain.step(x, y, z, th + hBias + r.normal(0, hNoise), dGyro, vg, vt);
    const dTh = out.turn * omega * dt;
    th += dTh;
    dGyro = dTh + rg.normal(0, gNoise) * dt;
    const v = [vh * Math.cos(th) + windTrue[0], vh * Math.sin(th) + windTrue[1]];
    vt = [v[0] + rg.normal(0, gpsNoise), v[1] + rg.normal(0, gpsNoise)];
    vg = [v[0] + r.normal(0, gpsNoise), v[1] + r.normal(0, gpsNoise)];
    const xp = x, yp = y, zp = z;
    x += v[0] * dt; y += v[1] * dt; z -= vz * dt; t += dt;
    if (z <= 0) {
      const f = zp / (zp - z);
      x = xp + f * (x - xp); y = yp + f * (y - yp); t -= (1 - f) * dt; z = 0;
    }
    track.push([t, x, y, Math.max(z, 0), th, out.mode]);
  }
  const w = out ? out.wind : [0, 0];
  return {
    track, landing: [x, y], tTotal: t,
    miss: Math.hypot(x - target[0], y - target[1]),
    windErr: brain.estimates ? Math.hypot(w[0] - windTrue[0], w[1] - windTrue[1]) : null,
  };
}
