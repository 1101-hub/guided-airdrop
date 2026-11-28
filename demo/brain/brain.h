// The merged algorithm, for a microcontroller.
//
// A line-for-line port of the guidance side of model/sixdof.py simulate6 when
// it flies model/merged.py's algorithm:
//
//   heading     compass fused with the gyro (time constant 1 s)
//   SENSE/ADAPT two skid-aware wind filters, steady and gusty, weighted by
//               Bayes' rule on their GPS innovations (merged.SkidEKF, FilterBank)
//   FORECAST    plan with the average wind expected over the time to go
//   PREDICT     decide from where the canopy will be one path lag ahead
//   PLAN        the out-and-back weave law with a 3R gate (guidance.py)
//
// No Arduino calls in here, so the same file builds on a laptop for testing
// (demo/host/host.cpp) and on the ESP8266 (demo/brain/brain.ino). `real` is
// float on the board; build the laptop test with -DBRAIN_DOUBLE to compare
// against the Python bit for bit, or without it to see what float costs.

#pragma once
#include <cmath>

#ifdef BRAIN_DOUBLE
typedef double real;
#else
typedef float real;
#endif

namespace brain {

static const real PI_ = (real)3.14159265358979323846;
static const real TWO_PI_ = (real)6.28318530717958647692;

inline real clampr(real v, real lo, real hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline real minr(real a, real b) { return a < b ? a : b; }
inline real sgn(real v) { return v > 0 ? (real)1 : (v < 0 ? (real)-1 : (real)0); }

// guidance._wrap: (a + pi) % 2pi - pi, Python's floored modulo
inline real wrap(real a) {
  real m = a + PI_;
  m -= TWO_PI_ * std::floor(m / TWO_PI_);
  return m - PI_;
}

// dubins._mod2pi
inline real mod2pi(real x) { return x - TWO_PI_ * std::floor(x / TWO_PI_); }

// ---------------------------------------------------------------------------
// Dubins: only the length of the shortest path is needed (guidance.gated_ratio)
// ---------------------------------------------------------------------------

inline bool d_lsl(real a, real b, real d, real& t, real& p, real& q) {
  real tmp = std::atan2(std::cos(b) - std::cos(a), d + std::sin(a) - std::sin(b));
  real p_sq = 2 + d * d - 2 * std::cos(a - b) + 2 * d * (std::sin(a) - std::sin(b));
  if (p_sq < 0) return false;
  t = mod2pi(-a + tmp); p = std::sqrt(p_sq); q = mod2pi(b - tmp);
  return true;
}
inline bool d_rsr(real a, real b, real d, real& t, real& p, real& q) {
  real tmp = std::atan2(std::cos(a) - std::cos(b), d - std::sin(a) + std::sin(b));
  real p_sq = 2 + d * d - 2 * std::cos(a - b) + 2 * d * (std::sin(b) - std::sin(a));
  if (p_sq < 0) return false;
  t = mod2pi(a - tmp); p = std::sqrt(p_sq); q = mod2pi(-b + tmp);
  return true;
}
inline bool d_lsr(real a, real b, real d, real& t, real& p, real& q) {
  real p_sq = -2 + d * d + 2 * std::cos(a - b) + 2 * d * (std::sin(a) + std::sin(b));
  if (p_sq < 0) return false;
  p = std::sqrt(p_sq);
  real tmp = std::atan2(-std::cos(a) - std::cos(b), d + std::sin(a) + std::sin(b))
             - std::atan2((real)-2, p);
  t = mod2pi(-a + tmp); q = mod2pi(-mod2pi(b) + tmp);
  return true;
}
inline bool d_rsl(real a, real b, real d, real& t, real& p, real& q) {
  real p_sq = d * d - 2 + 2 * std::cos(a - b) - 2 * d * (std::sin(a) + std::sin(b));
  if (p_sq < 0) return false;
  p = std::sqrt(p_sq);
  real tmp = std::atan2(std::cos(a) + std::cos(b), d - std::sin(a) - std::sin(b))
             - std::atan2((real)2, p);
  t = mod2pi(a - tmp); q = mod2pi(b - tmp);
  return true;
}
inline bool d_rlr(real a, real b, real d, real& t, real& p, real& q) {
  real tmp = (6 - d * d + 2 * std::cos(a - b) + 2 * d * (std::sin(a) - std::sin(b))) / 8;
  if (std::fabs(tmp) > 1) return false;
  p = mod2pi(2 * PI_ - std::acos(tmp));
  t = mod2pi(a - std::atan2(std::cos(a) - std::cos(b), d - std::sin(a) + std::sin(b)) + p / 2);
  q = mod2pi(a - b - t + p);
  return true;
}
inline bool d_lrl(real a, real b, real d, real& t, real& p, real& q) {
  real tmp = (6 - d * d + 2 * std::cos(a - b) + 2 * d * (std::sin(b) - std::sin(a))) / 8;
  if (std::fabs(tmp) > 1) return false;
  p = mod2pi(2 * PI_ - std::acos(tmp));
  t = mod2pi(-a + std::atan2(-std::cos(a) + std::cos(b), d + std::sin(a) - std::sin(b)) + p / 2);
  q = mod2pi(mod2pi(b) - a - t + mod2pi(p));
  return true;
}

// dubins.solve(...)["length"]; returns < 0 if nothing connects (cannot happen for R > 0)
inline real dubins_length(real x0, real y0, real th0, real x1, real y1, real th1, real R) {
  real dx = x1 - x0, dy = y1 - y0;
  real d = std::sqrt(dx * dx + dy * dy) / R;
  real phi = std::atan2(dy, dx);
  real a = mod2pi(th0 - phi), b = mod2pi(th1 - phi);
  typedef bool (*Solver)(real, real, real, real&, real&, real&);
  static const Solver solvers[6] = {d_lsl, d_lsr, d_rsl, d_rsr, d_rlr, d_lrl};
  real best = -1;
  for (int i = 0; i < 6; i++) {
    real t, p, q;
    if (!solvers[i](a, b, d, t, p, q)) continue;
    real len = (t + p + q) * R;
    if (best < 0 || len < best) best = len;
  }
  return best;
}

// ---------------------------------------------------------------------------
// merged.SkidEKF: state [mx, my, gx, gy, va, b, k]
// ---------------------------------------------------------------------------

struct SkidEKF {
  real x[7], P[7][7], q[7];
  real sig, tau, r2, va_lo, va_hi, p_wind_init, bias_limit, k_limit;
  real rate_tau, rate, th_prev;
  bool has_prev, has_last;
  long n_updates;
  real y[2], S[2][2];

  void init(real va0, real gust_sigma, real gust_tau = (real)2.5, real rate_tau_ = (real)0.5) {
    const real p_wind = 4, p_va = (real)0.5, p_bias = (real)0.3, p_k = 1;
    const real q_mean = (real)0.02, q_va = (real)1e-4, q_bias = (real)1e-6, q_k = (real)1e-4;
    const real r_gps = (real)0.25;
    real x0[7] = {0, 0, 0, 0, va0, 0, 0};
    real pd[7] = {p_wind, p_wind, gust_sigma, gust_sigma, p_va, p_bias, p_k};
    real qd[7] = {q_mean, q_mean, 0, 0, q_va, q_bias, q_k};
    for (int i = 0; i < 7; i++) {
      x[i] = x0[i];
      q[i] = qd[i] * qd[i];
      for (int j = 0; j < 7; j++) P[i][j] = (i == j) ? pd[i] * pd[i] : 0;
    }
    sig = gust_sigma; tau = gust_tau; r2 = r_gps * r_gps;
    va_lo = (real)0.6 * va0; va_hi = (real)1.6 * va0;
    p_wind_init = (real)1.5; bias_limit = PI_ / 4; k_limit = 2;
    rate_tau = rate_tau_; rate = 0; th_prev = 0;
    has_prev = false; has_last = false; n_updates = 0;
  }

  void predict(real dt) {
    real a = std::exp(-dt / tau);
    real f[7] = {1, 1, a, a, 1, 1, 1};
    x[2] *= a; x[3] *= a;
    for (int i = 0; i < 7; i++)
      for (int j = 0; j < 7; j++) P[i][j] *= f[i] * f[j];
    real g2 = sig * sig * (1 - a * a);
    for (int i = 0; i < 7; i++) P[i][i] += q[i] * dt;
    P[2][2] += g2; P[3][3] += g2;
  }

  void update(real heading, real vx, real vy, real dt) {
    if (has_prev) {
      real raw = wrap(heading - th_prev) / dt;
      rate += (raw - rate) * minr(1, dt / rate_tau);
    }
    th_prev = heading; has_prev = true;
    predict(dt);
    real mx = x[0], my = x[1], gx = x[2], gy = x[3], va = x[4], b = x[5], k = x[6];
    real r = rate;
    real th = heading + b + k * r;
    real c = std::cos(th), s = std::sin(th);
    if (n_updates == 0) {
      // First fix: wind = ground velocity - air velocity
      x[0] = vx - va * c; x[1] = vy - va * s;
      for (int i = 0; i < 7; i++) { P[0][i] = P[i][0] = 0; P[1][i] = P[i][1] = 0; }
      P[0][0] = P[1][1] = p_wind_init * p_wind_init;
      n_updates++;
      has_last = false;
      return;
    }
    real H[2][7] = {{1, 0, 1, 0, c, -va * s, -va * s * r},
                    {0, 1, 0, 1, s, va * c, va * c * r}};
    real yv[2] = {vx - (va * c + mx + gx), vy - (va * s + my + gy)};
    real PHt[7][2];
    for (int i = 0; i < 7; i++)
      for (int m = 0; m < 2; m++) {
        real acc = 0;
        for (int j = 0; j < 7; j++) acc += P[i][j] * H[m][j];
        PHt[i][m] = acc;
      }
    real Sy[2][2];
    for (int m = 0; m < 2; m++)
      for (int n = 0; n < 2; n++) {
        real acc = 0;
        for (int j = 0; j < 7; j++) acc += H[m][j] * PHt[j][n];
        Sy[m][n] = acc + (m == n ? r2 : 0);
      }
    real det = Sy[0][0] * Sy[1][1] - Sy[0][1] * Sy[1][0];
    real Si[2][2] = {{Sy[1][1] / det, -Sy[0][1] / det}, {-Sy[1][0] / det, Sy[0][0] / det}};
    real K[7][2];
    for (int i = 0; i < 7; i++)
      for (int n = 0; n < 2; n++) K[i][n] = PHt[i][0] * Si[0][n] + PHt[i][1] * Si[1][n];
    for (int i = 0; i < 7; i++) x[i] += K[i][0] * yv[0] + K[i][1] * yv[1];
    // Joseph form: P = (I - KH) P (I - KH)^T + K R K^T
    real A[7][7], T[7][7];
    for (int i = 0; i < 7; i++)
      for (int j = 0; j < 7; j++)
        A[i][j] = (i == j ? 1 : 0) - (K[i][0] * H[0][j] + K[i][1] * H[1][j]);
    for (int i = 0; i < 7; i++)
      for (int j = 0; j < 7; j++) {
        real acc = 0;
        for (int m = 0; m < 7; m++) acc += A[i][m] * P[m][j];
        T[i][j] = acc;
      }
    for (int i = 0; i < 7; i++)
      for (int j = 0; j < 7; j++) {
        real acc = 0;
        for (int m = 0; m < 7; m++) acc += T[i][m] * A[j][m];
        P[i][j] = acc + r2 * (K[i][0] * K[j][0] + K[i][1] * K[j][1]);
      }
    x[4] = clampr(x[4], va_lo, va_hi);
    x[5] = clampr(x[5], -bias_limit, bias_limit);
    x[6] = clampr(x[6], -k_limit, k_limit);
    n_updates++;
    has_last = true;
    y[0] = yv[0]; y[1] = yv[1];
    for (int m = 0; m < 2; m++)
      for (int n = 0; n < 2; n++) S[m][n] = Sy[m][n];
  }

  // merged.ou_mean_factor
  static real ou(real T, real tau_) {
    if (T < (real)1e-3) T = (real)1e-3;
    return tau_ * (1 - std::exp(-T / tau_)) / T;
  }
  real bias() const { return x[5] + x[6] * rate; }
  real wind_sigma() const { return std::sqrt(P[0][0] + P[1][1]); }
};

// ---------------------------------------------------------------------------
// merged.FilterBank: the steady-air and the gusty-air filter, Bayes-weighted
// ---------------------------------------------------------------------------

struct Bank {
  SkidEKF f[2];
  real ll[2], mu[2], memory;

  void init(real va0) {
    f[0].init(va0, 0);
    f[1].init(va0, (real)0.8);          // GUST_SIGMA
    ll[0] = ll[1] = 0; mu[0] = mu[1] = (real)0.5; memory = 5;
  }

  void update(real heading, real vx, real vy, real dt) {
    real lam = std::exp(-dt / memory);
    for (int j = 0; j < 2; j++) {
      f[j].update(heading, vx, vy, dt);
      if (f[j].has_last) {
        const real(&S)[2][2] = f[j].S;
        real det = S[0][0] * S[1][1] - S[0][1] * S[1][0];
        real y0 = f[j].y[0], y1 = f[j].y[1];
        real quad = (S[1][1] * y0 * y0 - (S[0][1] + S[1][0]) * y0 * y1 + S[0][0] * y1 * y1) / det;
        ll[j] = lam * ll[j] - (real)0.5 * (quad + std::log(4 * PI_ * PI_ * det));
      }
    }
    real m = ll[0] > ll[1] ? ll[0] : ll[1];
    real w0 = std::exp(ll[0] - m), w1 = std::exp(ll[1] - m);
    mu[0] = w0 / (w0 + w1); mu[1] = w1 / (w0 + w1);
  }

  void estimate(real& wx, real& wy) const {
    wx = mu[0] * (f[0].x[0] + f[0].x[2]) + mu[1] * (f[1].x[0] + f[1].x[2]);
    wy = mu[0] * (f[0].x[1] + f[0].x[3]) + mu[1] * (f[1].x[1] + f[1].x[3]);
  }
  void plan_wind(real T, real& wx, real& wy) const {
    wx = wy = 0;
    for (int j = 0; j < 2; j++) {
      real o = SkidEKF::ou(T, f[j].tau);
      wx += mu[j] * (f[j].x[0] + f[j].x[2] * o);
      wy += mu[j] * (f[j].x[1] + f[j].x[3] * o);
    }
  }
  real bias() const { return mu[0] * f[0].bias() + mu[1] * f[1].bias(); }
  real k() const { return mu[0] * f[0].x[6] + mu[1] * f[1].x[6]; }
  real wind_sigma() const { return f[0].wind_sigma(); }   // the hold waits for the steady filter
};

// ---------------------------------------------------------------------------
// guidance.OutAndBackGuidance (bang-bang heading loop, K_HEAD = None)
// ---------------------------------------------------------------------------

enum Phase { PH_HOLD = 0, PH_OUT = 1, PH_WEAVE = 2, PH_FINAL = 3, PH_DOWN = 4 };

struct Guide {
  real vh, vz, R, gate, weave_min, sigma_hold, side, wind_sigma;

  void init(real vh_, real vz_, real R_) {
    vh = vh_; vz = vz_; R = R_;
    gate = 3; weave_min = 2 / PI_; sigma_hold = (real)0.2;
    side = 1; wind_sigma = 0;
  }

  real command(real x, real y, real th, real tx, real ty, real wx, real wy, real height,
               int& phase) {
    real t = height / vz;
    real budget = vh * t;
    real ax = tx - wx * t, ay = ty - wy * t;            // air_frame_target
    real dx = ax - x, dy = ay - y;
    real d = std::sqrt(dx * dx + dy * dy);
    real bearing = std::atan2(dy, dx);
    if (budget <= (real)1e-9) { phase = PH_DOWN; return 0; }
    real d_eff = dubins_length(x, y, th, ax, ay, bearing, R);
    if (d_eff < 0) d_eff = d;
    real g = gate * R, r;
    if (budget <= g || d_eff >= budget) r = 1;          // past the gate: straight in
    else if (d_eff <= g) r = 0;
    else r = (d_eff - g) / (budget - g);

    if (r < weave_min) {
      if (wind_sigma > sigma_hold) { phase = PH_HOLD; return side; }   // circle until the wind is known
      phase = PH_OUT;
      return sgn(wrap(bearing + PI_ - th));                         // fly straight away
    }
    real alpha = std::acos(clampr(r, -1, 1));
    real err = wrap(th - bearing);
    if (side > 0 && err > alpha) side = -1;
    else if (side < 0 && err < -alpha) side = 1;
    phase = (r >= 1) ? PH_FINAL : PH_WEAVE;
    return sgn(wrap(bearing + side * alpha - th));
  }
};

// ---------------------------------------------------------------------------
// The loop: what sixdof.simulate6 does on the guidance side, once per step
// ---------------------------------------------------------------------------

struct Out {
  real turn, k, mu_gust, wx, wy, wind_sigma;
  int phase;
};

struct Brain {
  Bank bank;
  Guide guide;
  real dt, vh, vz, R, tau, tx, ty, heading_tau;
  bool first, has_trk_prev;
  real th_hat, th_meas_prev, trk_prev, trk_rate, turn_prev;

  void reset(real dt_, real vh_, real vz_, real R_, real tau_, real tx_, real ty_) {
    dt = dt_; vh = vh_; vz = vz_; R = R_; tau = tau_; tx = tx_; ty = ty_;
    heading_tau = 1;
    bank.init(vh);
    guide.init(vh, vz, R);
    first = true; has_trk_prev = false;
    th_hat = th_meas_prev = trk_prev = trk_rate = turn_prev = 0;
  }

  // x, y, alt   GPS position (m) and barometric height (m), now
  // th_mag      compass heading (rad, anticlockwise from east), now
  // d_gyro      gyro heading change over the last step (rad)
  // vgx, vgy    GPS ground velocity from the last step, for the wind filter
  // vtx, vty    GPS ground velocity from the last step, for the track rate
  //             (the simulator draws its noise separately; on a real
  //             canopy both are the same reading)
  // The velocity and gyro arguments are ignored on the first step.
  Out step(real x, real y, real alt, real th_mag, real d_gyro,
           real vgx, real vgy, real vtx, real vty) {
    if (!first) bank.update(th_meas_prev, vgx, vgy, dt);

    // heading: gyro propagates, compass corrects
    if (first) th_hat = th_mag;
    else {
      th_hat += d_gyro;
      th_hat += (dt / heading_tau) * wrap(th_mag - th_hat);
    }
    real th_meas = th_hat;

    real wx, wy;
    bank.estimate(wx, wy);
    real th_ctrl = th_meas + bank.bias();           // the estimated direction of travel
    guide.wind_sigma = bank.wind_sigma();

    // PREDICT: the turn rate of the air track, then the state one lag ahead
    real r_now = 0;
    if (!first) {
      real th_trk = std::atan2(vty - wy, vtx - wx);
      if (has_trk_prev)
        trk_rate += (wrap(th_trk - trk_prev) / dt - trk_rate) * minr(1, dt / (real)0.3);
      trk_prev = th_trk; has_trk_prev = true;
      r_now = trk_rate;
    }
    real rate_cmd = turn_prev * (vh / R);
    real xs = x, ys = y, ths = th_ctrl;
    const int n = 10;
    real h = tau / n;
    for (int i = 0; i < n; i++) {                    // guidance.predict_state
      real tm = (i + (real)0.5) * h;
      real rr = rate_cmd + (r_now - rate_cmd) * std::exp(-tm / tau);
      real thm = ths + rr * h / 2;
      xs += (vh * std::cos(thm) + wx) * h;
      ys += (vh * std::sin(thm) + wy) * h;
      ths += rr * h;
    }
    real zs = alt - vz * tau;
    if (zs < (real)1e-6) zs = (real)1e-6;

    // FORECAST, then PLAN
    real T = (zs > 0 ? zs : 0) / vz;
    real pwx, pwy;
    bank.plan_wind(T, pwx, pwy);
    Out o;
    o.turn = guide.command(xs, ys, ths, tx, ty, pwx, pwy, zs, o.phase);
    turn_prev = o.turn;
    th_meas_prev = th_meas;
    first = false;

    o.k = bank.k(); o.mu_gust = bank.mu[1];
    o.wx = wx; o.wy = wy; o.wind_sigma = guide.wind_sigma;
    return o;
  }
};

}  // namespace brain
