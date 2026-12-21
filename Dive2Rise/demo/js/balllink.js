// External ball measurements (e.g. a LiDAR ball detector) -> release detection -> Kalman filter.
//
// The problem: the ball is first carried and accelerated in the thrower's hand. A constant-velocity
// + gravity KF fed with those points is biased for the whole flight (the hand phase looks like a
// huge, unmodelled acceleration, and the training KF's process noise q_vel = 1e-4 per step cannot
// absorb it). So the track is segmented first:
//
//   search  every new point: least-squares fit of a *ballistic* model (known gravity, free p0/v0)
//           over the newest `minPts` points; chi2 against the measurement sigma. The ball counts
//           as released only when that window is free flight AND it moves towards the goal fast
//           enough AND it would reach the save plane. The window is then extended backwards as
//           long as it stays ballistic (the oldest point's residual is checked separately), and
//           the KF is initialised from that fit (mean + LS covariance). Everything before it is
//           tagged 'hand' and never reaches the filter.
//   flight  normal predict/correct with timestamps (any rate, any latency, out-of-order dropped).
//           Normalised innovation (NIS, 3 dof) above the gate: the point is skipped; `nisCount`
//           in a row = manoeuvre (bounce, release detected too early, deflection) -> back to
//           search starting at the first bad point.
//   done    the ball went past the goal; ignored until it shows up in front again.
//
// Frames / units: the field frame of the demo (MuJoCo world): origin = robot home on the ground,
// +x towards the thrower, +z up, metres. The LiDAR side has to apply its extrinsics first.
// Times are seconds on the simulation clock (BallFeed maps sender timestamps onto it).

import { matInv3 } from './math.js';

export const BALL_CFG = {
  sigma: 0.03,            // measurement noise per axis (m), LiDAR centroid
  g: 9.81,
  minPts: 4,              // release test window: at least this many points (>= 3) ...
  minSpan: 0.12,          // ... covering at least this long (s)
  maxBack: 12,            // max points kept when extending the flight segment backwards
  guard: 1,               // drop this many oldest points of the accepted segment (the last hand
                          // frames before release look ballistic within the noise)
  pInflate: 4.0,          // initial covariance = LS covariance x this (robust to a leaked point)
  chi2K: 3.0,             // accept if chi2 <= dof + chi2K * sqrt(2 dof)
  pointGate: 3.0,         // and every residual of the extension point <= pointGate * sigma
  vMinApproach: 1.5,      // released ball must move towards the goal faster than this (m/s)
  minX: 1.0,              // ... and be at least this far in front of the robot (m)
  catchX: 0.1,            // save plane (same as SHOT_CFG.catch_x)
  maxTStar: 2.5,          // ... and reach it within this time (s)
  qPos: 1e-6, qVel: 1e-4, qDt: 0.02,  // KF process noise per qDt (training values per 20 ms step)
  nisGate: 16.3,          // chi2(3) 99.9 %
  nisCount: 2,            // consecutive gated points -> manoeuvre
  gapReset: 0.6,          // no point for this long -> new track (s)
  endX: -1.0,             // past the goal -> done
  keep: 240,              // points kept for display
  // naive comparison filter (what happens if the hand phase is fed in)
  naiveOnsetSpeed: 1.0,   // starts at the first point moving towards the goal faster than this
  vPrior: [-5.89, 0.0, 3.99], vPriorStd: [1.82, 3.22, 0.84], // training shot prior
};

// ---------------------------------------------------------------- ballistic least squares
/**
 * Fit p(t) = p0 + v0 (t - tRef) + 0.5 [0, 0, -g] (t - tRef)^2 to pts ({t, p}) per axis.
 * Returns {mu: [p0, v0] (6), P (6x6 row-major), chi2, dof, res: per-point max |residual|}.
 */
export function fitBallistic(pts, tRef, sigma, g = 9.81) {
  const n = pts.length;
  let S1 = 0, St = 0, Stt = 0;
  const Sy = [0, 0, 0], Sty = [0, 0, 0];
  const ys = pts.map(({ t, p }) => {
    const tau = t - tRef;
    S1 += 1; St += tau; Stt += tau * tau;
    const y = [p[0], p[1], p[2] + 0.5 * g * tau * tau];
    for (let k = 0; k < 3; k++) { Sy[k] += y[k]; Sty[k] += tau * y[k]; }
    return { tau, y };
  });
  const det = S1 * Stt - St * St;
  if (n < 2 || det < 1e-12) return null;
  const mu = new Float64Array(6);
  for (let k = 0; k < 3; k++) {
    mu[3 + k] = (S1 * Sty[k] - St * Sy[k]) / det;
    mu[k] = (Sy[k] - mu[3 + k] * St) / S1;
  }
  let chi2 = 0;
  const res = ys.map(({ tau, y }) => {
    let m = 0;
    for (let k = 0; k < 3; k++) {
      const r = y[k] - (mu[k] + mu[3 + k] * tau);
      chi2 += (r * r) / (sigma * sigma);
      m = Math.max(m, Math.abs(r));
    }
    return m;
  });
  const s2 = sigma * sigma;
  const P = new Float64Array(36);
  for (let k = 0; k < 3; k++) {
    P[k * 7] = (s2 * Stt) / det;
    P[k * 6 + 3 + k] = P[(3 + k) * 6 + k] = (-s2 * St) / det;
    P[(3 + k) * 7] = (s2 * S1) / det;
  }
  return { mu, P, chi2, dof: 3 * (n - 2), res };
}

// ---------------------------------------------------------------- KF with timestamps
export class BallKF {
  constructor(cfg = BALL_CFG) { this.cfg = cfg; this.ready = false; }

  init(t, mu, P) {
    this.t = t;
    this.mu = Float64Array.from(mu);
    this.P = Float64Array.from(P);
    this.ready = true;
  }

  static propagate(mu0, P0, dt, cfg) {
    const g = cfg.g;
    const mu = Float64Array.from(mu0);
    for (let i = 0; i < 3; i++) mu[i] += mu[3 + i] * dt;
    mu[2] += -0.5 * g * dt * dt;
    mu[5] += -g * dt;
    // P' = A P A^T + Q,  A = [[I, dt I], [0, I]]
    const P = new Float64Array(36);
    const a = (i, j) => P0[i * 6 + j];
    for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) {
      let v = a(i, j);
      if (i < 3) v += dt * a(i + 3, j);
      if (j < 3) v += dt * a(i, j + 3);
      if (i < 3 && j < 3) v += dt * dt * a(i + 3, j + 3);
      P[i * 6 + j] = v;
    }
    const s = Math.max(dt, 0) / cfg.qDt;
    for (let i = 0; i < 3; i++) { P[i * 7] += cfg.qPos * s; P[(3 + i) * 7] += cfg.qVel * s; }
    return { mu, P };
  }

  predict(t) {
    if (t <= this.t) return;
    const { mu, P } = BallKF.propagate(this.mu, this.P, t - this.t, this.cfg);
    this.mu = mu; this.P = P; this.t = t;
  }

  /** State predicted to time t without changing the filter. */
  peek(t) {
    if (!this.ready) return null;
    return BallKF.propagate(this.mu, this.P, Math.max(t - this.t, 0), this.cfg);
  }

  /** Normalised innovation squared of a measurement at the current filter time. */
  nis(meas, r2) {
    const P = this.P, mu = this.mu;
    const Si = matInv3([P[0] + r2, P[1], P[2], P[6], P[7] + r2, P[8], P[12], P[13], P[14] + r2]);
    const e = [meas[0] - mu[0], meas[1] - mu[1], meas[2] - mu[2]];
    let s = 0;
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) s += e[i] * Si[i * 3 + j] * e[j];
    return s;
  }

  correct(meas, r2) {
    const P = this.P, mu = this.mu;
    const Si = matInv3([P[0] + r2, P[1], P[2], P[6], P[7] + r2, P[8], P[12], P[13], P[14] + r2]);
    const K = new Float64Array(18);
    for (let i = 0; i < 6; i++) for (let j = 0; j < 3; j++) {
      let s = 0;
      for (let k = 0; k < 3; k++) s += P[i * 6 + k] * Si[k * 3 + j];
      K[i * 3 + j] = s;
    }
    const e = [meas[0] - mu[0], meas[1] - mu[1], meas[2] - mu[2]];
    for (let i = 0; i < 6; i++) mu[i] += K[i * 3] * e[0] + K[i * 3 + 1] * e[1] + K[i * 3 + 2] * e[2];
    const Pn = new Float64Array(36);
    for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) {
      Pn[i * 6 + j] = P[i * 6 + j] - (K[i * 3] * P[j] + K[i * 3 + 1] * P[6 + j] + K[i * 3 + 2] * P[12 + j]);
    }
    this.P = Pn;
  }
}

/** Crossing of the save plane x = catchX: {plane: [x, y, z], sigma: [sy, sz, st], t} or null. */
export function interceptOf(mu, P, catchX = BALL_CFG.catchX, g = 9.81) {
  const vx = mu[3];
  if (!(vx < -0.1)) return null;
  const t = Math.min(Math.max((catchX - mu[0]) / vx, 0), 2);
  const y = mu[1] + mu[4] * t;
  const z = mu[2] + mu[5] * t - 0.5 * g * t * t;
  const dzdt = mu[5] - g * t;
  // same Jacobian as GoalkeeperController._updateIntercept
  const J = [
    [-1 / vx, 0, 0, (catchX - mu[0]) / (vx * vx), 0, 0],
    [-mu[4] / vx, 1, 0, (mu[4] * t) / vx, t, 0],
    [-dzdt / vx, 0, 1, (dzdt * t) / vx, 0, t],
  ];
  const sd = J.map((r) => {
    let s = 0;
    for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) s += r[i] * P[i * 6 + j] * r[j];
    return Math.sqrt(Math.max(s, 1e-8));
  });
  return { plane: [catchX, y, z], sigma: [sd[1], sd[2], sd[0]], t };
}

/** Ballistic arc from state mu over [0, tEnd] (n points). */
export function arcPoints(mu, tEnd, n = 24, g = 9.81) {
  const out = [];
  for (let i = 0; i <= n; i++) {
    const t = (i / n) * tEnd;
    const p = [mu[0] + mu[3] * t, mu[1] + mu[4] * t, mu[2] + mu[5] * t - 0.5 * g * t * t];
    out.push(p);
    if (p[2] < 0) break; // stop at the ground
  }
  return out;
}

// ---------------------------------------------------------------- segmentation + filter
export class BallTrack {
  constructor(cfg = BALL_CFG) {
    this.cfg = cfg;
    this.kf = new BallKF(cfg);
    this.naive = new BallKF(cfg);
    this.events = [];
    this.stats = { points: 0, hand: 0, flight: 0, outliers: 0, releases: 0, manoeuvres: 0 };
    this.reset();
  }

  reset() {
    this.pts = [];          // {t, p, tag: 'hand' | 'flight' | 'outlier' | 'post'}
    this.phase = 'idle';    // idle | search | flight | done
    this.segStart = 0;      // index into pts where the current search segment starts
    this.lastT = null;
    this.bad = 0;
    this.kf.ready = false;
    this.naive.ready = false;
    this.release = null;
    this.trackId = (this.trackId || 0) + 1;
  }

  drainEvents() { const e = this.events; this.events = []; return e; }

  latest() { return this.pts.length ? this.pts[this.pts.length - 1] : null; }

  /** Add one measurement (sim-clock time, field-frame position). */
  add(t, p) {
    const c = this.cfg;
    if (this.lastT !== null && t - this.lastT > c.gapReset) this.reset();
    if (this.lastT !== null && t <= this.lastT) return; // out of order / duplicate
    this.lastT = t;
    this.stats.points += 1;
    const pt = { t, p: [p[0], p[1], p[2]], tag: 'hand' };
    this.pts.push(pt);
    if (this.pts.length > c.keep) { this.pts.shift(); this.segStart = Math.max(0, this.segStart - 1); }
    this._naive(pt);
    if (this.phase === 'idle') this.phase = 'search';
    if (this.phase === 'done') {
      if (p[0] > c.minX) { this.phase = 'search'; this.segStart = this.pts.length - 1; this.release = null; this.kf.ready = false; this.naive.ready = false; }
      else { pt.tag = 'post'; return; }
    }
    if (this.phase === 'search') this._search();
    else if (this.phase === 'flight') this._flight(pt);
    if (pt.tag === 'hand') this.stats.hand += 1;
  }

  _accept(fit) {
    if (!fit) return false;
    return fit.chi2 <= fit.dof + this.cfg.chi2K * Math.sqrt(2 * fit.dof);
  }

  _search() {
    const c = this.cfg, pts = this.pts;
    const n = pts.length;
    if (n - this.segStart < c.minPts) return;
    // window: the newest points covering >= minSpan seconds (and >= minPts points), so the
    // test has the same power at any frame rate
    const tNow = pts[n - 1].t;
    let w0 = n - c.minPts;
    while (w0 > this.segStart && tNow - pts[w0].t < c.minSpan) w0--;
    if (tNow - pts[w0].t < c.minSpan - 1e-9) return;
    const win = pts.slice(w0);
    const fit = fitBallistic(win, tNow, c.sigma, c.g);
    if (!this._accept(fit)) return;
    const mu = fit.mu;
    if (!(mu[3] < -c.vMinApproach) || !(mu[0] > c.minX)) return;
    const ic = interceptOf(mu, fit.P, c.catchX, c.g);
    if (!ic || (c.catchX - mu[0]) / mu[3] > c.maxTStar || ic.plane[2] < -0.5) return;
    // extend backwards while the whole segment stays ballistic and the new oldest point fits
    let first = w0, best = fit;
    while (first - 1 >= this.segStart && n - (first - 1) <= c.maxBack) {
      const f = fitBallistic(pts.slice(first - 1, n), tNow, c.sigma, c.g);
      if (!this._accept(f) || f.res[0] > c.pointGate * c.sigma) break;
      first -= 1; best = f;
    }
    // guard: the oldest accepted points are the most likely to still be in the hand
    const g = Math.min(c.guard, Math.max(0, n - first - 3)); // keep >= 3 points
    if (g > 0) { first += g; best = fitBallistic(pts.slice(first, n), tNow, c.sigma, c.g); }
    for (let i = first; i < n; i++) pts[i].tag = 'flight';
    // points before the segment that were not yet counted stay 'hand'
    this.kf.init(tNow, best.mu, best.P.map((v) => v * c.pInflate));
    this.phase = 'flight';
    this.bad = 0;
    const prev = first > 0 ? pts[first - 1].t : null;
    this.release = {
      t: pts[first].t,                       // first point accepted as free flight
      tLastHand: prev,                       // last point rejected (release happened in between)
      tDetect: tNow, nPts: n - first, chi2: best.chi2, dof: best.dof,
      p: Array.from(best.mu.subarray(0, 3)), v: Array.from(best.mu.subarray(3, 6)),
      handPts: first - this.segStart,
    };
    this.stats.releases += 1;
    this.stats.flight += n - first;
    this.stats.hand -= n - first - 1; // the newest point is counted by add() after this returns
    this.events.push({ type: 'release', ...this.release });
  }

  _flight(pt) {
    const c = this.cfg, r2 = c.sigma * c.sigma;
    this.kf.predict(pt.t);
    const nis = this.kf.nis(pt.p, r2);
    if (nis > c.nisGate) {
      pt.tag = 'outlier';
      this.stats.outliers += 1;
      this.bad += 1;
      if (this.bad >= c.nisCount) {
        // manoeuvre: restart the search from the first rejected point
        const i0 = this.pts.length - this.bad;
        for (let i = i0; i < this.pts.length; i++) this.pts[i].tag = 'hand';
        this.segStart = i0;
        this.phase = 'search';
        this.kf.ready = false;
        this.stats.manoeuvres += 1;
        this.events.push({ type: 'manoeuvre', t: pt.t, nis });
        this._search();
      }
      return;
    }
    this.bad = 0;
    this.kf.correct(pt.p, r2);
    pt.tag = 'flight';
    this.stats.flight += 1;
    if (this.kf.mu[0] < c.endX) { this.phase = 'done'; this.events.push({ type: 'done', t: pt.t }); }
  }

  _naive(pt) {
    // Comparison only: a KF that starts at motion onset (so it is fed the hand acceleration).
    const c = this.cfg, r2 = c.sigma * c.sigma;
    if (!this.naive.ready) {
      const n = this.pts.length;
      if (n < 2) return;
      const a = this.pts[n - 2];
      const vx = (pt.p[0] - a.p[0]) / Math.max(pt.t - a.t, 1e-3);
      if (vx > -c.naiveOnsetSpeed) return; // motion towards the goal starts (= the push in the hand)
      const P = new Float64Array(36);
      for (let i = 0; i < 3; i++) { P[i * 7] = r2; P[(3 + i) * 7] = c.vPriorStd[i] ** 2; }
      this.naive.init(pt.t, [...pt.p, ...c.vPrior], P);
      return;
    }
    this.naive.predict(pt.t);
    this.naive.correct(pt.p, r2);
  }

  /** Display snapshot at sim time t. */
  view(t) {
    const kf = this.phase === 'flight' && this.kf.ready ? this.kf.peek(t) : null;
    const nv = this.naive.ready && this.phase !== 'done' ? this.naive.peek(t) : null;
    const pack = (s) => {
      if (!s) return null;
      const ic = interceptOf(s.mu, s.P, this.cfg.catchX, this.cfg.g);
      return { pos: Array.from(s.mu.subarray(0, 3)), vel: Array.from(s.mu.subarray(3, 6)), ic,
        arc: ic && ic.t > 0 ? arcPoints(s.mu, ic.t) : null };
    };
    return { phase: this.phase, pts: this.pts, kf: pack(kf), naive: pack(nv), release: this.release };
  }
}

// ---------------------------------------------------------------- transport -> sim clock
/**
 * Queue of measurements on the simulation clock. Network messages carry the sender's timestamp;
 * the offset sim - sender is fixed by the first message after a pause (> 1 s without data) and
 * then held, so the sender's spacing is kept exactly even when messages arrive in bursts or the
 * page runs slower than real time (they then wait in the queue). Points are released to the
 * tracker once the sim clock reaches them.
 */
export class BallFeed {
  // max lead of a measurement over the sim clock before re-anchoring (s). The page steps much faster than real
  // time (2-5 ms per 20 ms step), so this only fires after a real stall
  static MAX_LEAD = 0.3;

  constructor() { this.q = []; this.off = null; this.lastRecv = -Infinity; this.received = 0; this.dropped = 0; }

  /** msg: {t?, p: [x,y,z]} or {t?, x, y, z}; t in seconds on the sender clock (optional). */
  pushNet(msg, simNow, recvT = simNow) {
    const p = msg.p ?? [msg.x, msg.y, msg.z];
    if (!p || p.length !== 3 || !p.every(Number.isFinite)) { this.dropped += 1; return; }
    const ts = Number.isFinite(msg.t) ? msg.t : null;
    let t = simNow;
    if (ts !== null) {
      const off = simNow - ts;
      if (this.off === null || recvT - this.lastRecv > 1.0) this.off = off;
      else if (ts + this.off - simNow > BallFeed.MAX_LEAD) {
        // the sim clock stood still while data kept arriving (pause, hidden tab, a long frame): re-anchor
        // instead of lagging by the stall forever, and drop the backlog (it belongs to the stalled time)
        this.off = off;
        this.resyncs = (this.resyncs || 0) + 1;
        this.dropped += this.q.length;
        this.q = [];
      }
      t = ts + this.off;
    }
    this.lastRecv = recvT;
    this.pushSim(t, p);
  }

  pushSim(t, p) {
    this.received += 1;
    let i = this.q.length;
    while (i > 0 && this.q[i - 1].t > t) i--;
    this.q.splice(i, 0, { t, p: [p[0], p[1], p[2]] });
  }

  drain(simNow) {
    let i = 0;
    while (i < this.q.length && this.q[i].t <= simNow + 1e-9) i++;
    return this.q.splice(0, i);
  }

  clear() { this.q = []; this.off = null; }
}

// ---------------------------------------------------------------- aiming helpers (game-style throw UI)
/**
 * Free flight from p0 with velocity v0 (quadratic drag, ground bounce at ball radius 0.11 m),
 * sampled every 10 ms. Returns {pts, cross: {t, p, v} at x = catchX or null, bounce: first ground
 * contact {t, p} or null}.
 */
export function flyBall(p0, v0, { drag = 0.0133, catchX = BALL_CFG.catchX, tMax = 2.5, g = 9.81, stopX = -1.0 } = {}) {
  const p = p0.slice(), u = v0.slice(), h = 1e-3;
  const pts = [p.slice()];
  let cross = null, bounce = null;
  for (let i = 1, t = h; t <= tMax; i++, t += h) {
    const sp = Math.hypot(...u);
    u[0] -= drag * sp * u[0] * h; u[1] -= drag * sp * u[1] * h; u[2] -= (g + drag * sp * u[2]) * h;
    const px = p[0];
    for (let k = 0; k < 3; k++) p[k] += u[k] * h;
    if (p[2] < 0.11 && u[2] < 0) {
      if (!bounce) bounce = { t, p: p.slice() };
      p[2] = 0.11; u[2] *= -0.6; u[0] *= 0.8; u[1] *= 0.8;
    }
    if (!cross && px > catchX && p[0] <= catchX) cross = { t, p: p.slice(), v: u.slice(), bounced: !!bounce };
    if (i % 10 === 0) pts.push(p.slice());
    if (p[0] < stopX || (Math.abs(u[0]) + Math.abs(u[1]) < 0.2 && p[2] <= 0.111)) break;
  }
  pts.push(p.slice());
  return { pts, cross, bounce };
}

/** Release velocity from speed (m/s), yaw (rad, + = towards +y, i.e. the thrower's right) and elevation (rad). */
export function throwVelocity(speed, yaw, elev) {
  return [-speed * Math.cos(elev) * Math.cos(yaw), speed * Math.cos(elev) * Math.sin(yaw), speed * Math.sin(elev)];
}

/**
 * Yaw / elevation that send a ball released at p0 with `speed` through (catchX, ty, tz), drag
 * included (low, direct trajectory). Returns {yaw, elev, ok} (ok = false: not reachable at this speed).
 */
export function aimAt(p0, speed, ty, tz, opts = {}) {
  const catchX = opts.catchX ?? BALL_CFG.catchX, g = 9.81;
  const dx = p0[0] - catchX;
  let yaw = Math.atan2(ty - p0[1], dx);
  const d = Math.hypot(dx, ty - p0[1]), h = tz - p0[2];
  // drag-free low solution as the start
  const disc = speed ** 4 - g * (g * d * d + 2 * h * speed * speed);
  let elev = disc >= 0 ? Math.atan((speed * speed - Math.sqrt(disc)) / (g * d)) : Math.PI / 4;
  let ok = false;
  for (let it = 0; it < 12; it++) {
    const f = flyBall(p0, throwVelocity(speed, yaw, elev), { ...opts, catchX });
    if (!f.cross) { elev = Math.min(elev + 0.05, 0.75); continue; }
    // a crossing after a ground bounce counts as "too low"
    const ey = ty - f.cross.p[1], ez = f.cross.bounced ? Math.max(tz + 0.3, 0.3) : tz - f.cross.p[2];
    if (Math.hypot(ey, ez) < 0.005) { ok = true; break; }
    yaw += Math.atan2(ey, d);
    elev += Math.atan2(ez, d) * 1.2;
    elev = Math.min(Math.max(elev, -0.5), 1.2);
  }
  if (!ok) {
    const f = flyBall(p0, throwVelocity(speed, yaw, elev), { ...opts, catchX });
    ok = !!f.cross && !f.cross.bounced && Math.hypot(ty - f.cross.p[1], tz - f.cross.p[2]) < 0.03;
  }
  return { yaw, elev, ok };
}

// ---------------------------------------------------------------- synthetic throw (testing)
/**
 * A hand throw as a LiDAR would see it: hold (jitter), wind-up, accelerate in the hand to the
 * release velocity, then free flight with air drag and a ground bounce, sampled at `rate` Hz with
 * Gaussian noise and random drop-outs. Times are relative to the first sample (s).
 * Returns {meas: [{t, p}], release: {t, p, v}, target: [x, y, z], truth(t)}.
 */
export function syntheticThrow(rng, o = {}) {
  const rate = o.rate ?? 20, sigma = o.sigma ?? 0.03, drop = o.drop ?? 0.03;
  const x0 = o.x ?? rng.range(3.0, 5.0), y0 = o.y ?? rng.range(-0.8, 0.8);
  const zr = o.zRelease ?? rng.range(1.0, 1.6);
  const ty = o.target_y ?? rng.range(-1.2, 1.2), tz = o.target_z ?? rng.range(0.3, 0.9);
  const T = o.flight ?? rng.range(0.7, 1.2);   // to the save plane
  const hold = o.hold ?? rng.range(0.4, 0.8), windup = o.windup ?? 0.35, push = o.push ?? rng.range(0.15, 0.25);
  const drag = o.drag ?? 0.0133;                // football: 0.5 rho Cd A / m (1/m)
  const catchX = BALL_CFG.catchX, g = 9.81;
  const pr = [x0, y0, zr];
  const v = [(catchX - x0) / T, (ty - y0) / T, (tz - zr + 0.5 * g * T * T) / T];
  if (o.vRelease) for (let k = 0; k < 3; k++) v[k] = o.vRelease[k]; // game-style: velocity given
  // shooting: correct the release velocity so the ball *with drag* crosses the plane at the
  // target after T seconds
  const fly = (u0) => {
    const p = pr.slice(), u = u0.slice(), h = 1e-3;
    for (let t = 0; t < 4; t += h) {
      if (p[0] <= catchX) return { t, p };
      const sp = Math.hypot(...u);
      u[0] -= drag * sp * u[0] * h; u[1] -= drag * sp * u[1] * h; u[2] -= (g + drag * sp * u[2]) * h;
      for (let k = 0; k < 3; k++) p[k] += u[k] * h;
    }
    return null;
  };
  for (let it = 0; it < 6 && drag > 0 && !o.vRelease; it++) {
    const hit = fly(v);
    if (!hit) break;
    v[0] *= hit.t / T;
    v[1] += (ty - hit.p[1]) / T;
    v[2] += (tz - hit.p[2]) / T;
  }
  // hand: hold at ph, wind back to pw, then push to pr reaching v (cubic Hermite, v=0 at pw)
  const pw = [0, 1, 2].map((k) => pr[k] - v[k] * push * (o.handShape ?? 0.55));
  const ph = [pw[0] + 0.05, pw[1], pw[2] - 0.15];
  const herm = (a, b, va, vb, s, D) => {
    const h00 = 2 * s ** 3 - 3 * s ** 2 + 1, h10 = s ** 3 - 2 * s ** 2 + s, h01 = -2 * s ** 3 + 3 * s ** 2, h11 = s ** 3 - s ** 2;
    return a * h00 + va * D * h10 + b * h01 + vb * D * h11;
  };
  const tRel = hold + windup + push;
  // flight integrated with drag + bounce, fine steps
  const fl = [];
  {
    let p = pr.slice(), u = v.slice();
    const h = 1e-3;
    for (let t = 0; t < 3.0; t += h) {
      fl.push(p.slice());
      const sp = Math.hypot(...u);
      const a = [-drag * sp * u[0], -drag * sp * u[1], -g - drag * sp * u[2]];
      for (let k = 0; k < 3; k++) { u[k] += a[k] * h; p[k] += u[k] * h; }
      if (p[2] < 0.11 && u[2] < 0) { p[2] = 0.11; u[2] *= -0.6; u[0] *= 0.8; u[1] *= 0.8; }
      if (p[0] < -1.5) break;
    }
  }
  const truth = (t) => {
    if (t < hold) return ph.map((v0, k) => v0 + 0.01 * Math.sin(7 * t + k));
    if (t < hold + windup) { const s = (t - hold) / windup, w = s * s * (3 - 2 * s); return ph.map((a, k) => a + (pw[k] - a) * w); }
    if (t < tRel) { const s = (t - hold - windup) / push; return [0, 1, 2].map((k) => herm(pw[k], pr[k], 0, v[k], s, push)); }
    const i = Math.round((t - tRel) / 1e-3);
    return i < fl.length ? fl[i] : null;
  };
  const meas = [];
  const t0 = rng.uniform() / rate; // release is not aligned with the frames
  for (let t = t0; ; t += 1 / rate) {
    const p = truth(t);
    if (!p) break;
    if (rng.uniform() < drop) continue;
    meas.push({ t, p: p.map((x) => x + sigma * rng.normal()) });
  }
  return { meas, release: { t: tRel, p: pr, v }, target: [catchX, ty, tz], truth, flight: T };
}
