// Goalkeeper controller: the deploy-side half of `Mjlab-Goalkeeper-Save-K1` / `-SaveDR-K1` (same observation layout).
//
// Port of k1_goalkeeper_mjlab/mdp/{commands.py, ball_tracker.py, observations.py} for one robot:
//   * shot: `_launch` solves the ball velocity through the save plane (catch_x = 0.1 m),
//   * ball sensor: noisy position measurement, sigma shrinking with the time to the plane,
//   * position-only Kalman filter (constant velocity + gravity) started at the launch point
//     with the shot prior, `_update_kf_intercept` -> trunk-frame (y*, z*, t*) and its sigma,
//   * IMU dead-reckoned trunk pose (bias + noise) for the launch-frame -> trunk-frame mapping,
//   * actor observation: 78-D frame x 10 history, term-major (mjlab ObservationManager with a
//     group history_length), newest frame last; the buffer is filled with the first frame.
//   * ARMED (idle before the shot, `launch_hold_robot`): the robot is pinned to the ready pose;
//     each step it moves for one control step under the policy action and is re-pinned, exactly
//     as in training (see Director.armedTick). The ball observation is zero until the shot.
//
// Frames: the training env's local frame = this sim's world frame. The robot's home pose is the
// origin facing +x; shots come from +x (3-5 m) towards the goal behind the robot.

import { Rng, matMul, matTVec, matVec, quatToMat, rotvecToMat, orthonormalize, matInv3 } from './math.js';

export const SHOT_CFG = {
  catch_x: 0.1, miss_x: -0.25,
  start_x_range: [3.0, 5.0], start_width_range: [-1.3, 1.3], start_height_range: [0.25, 1.05],
  end_x_range: [-0.6, -0.15], flight_time_range: [0.65, 1.5], flight_fast_range: [0.65, 0.85],
  // final training distribution (save_task.py stage 4): z 0.25-1.30, |y| <= 1.35
  target_y_range: [-1.35, 1.35], target_z_range: [0.25, 1.30],
  gravity_z: -9.81, t_star_cap: 1.5,
  ball_noise_pos_start: 0.25, ball_noise_pos_end: 0.02,
  prediction_noise_ref_time: 0.85, prediction_noise_decay: 1.0,
  tracker_noise_scale: 1.0, tracker_q_pos: 1e-6, tracker_q_vel: 1e-4,
  tracker_v_prior: [-5.89, 0.0, 3.99], tracker_v_prior_std: [1.82, 3.22, 0.84],
  tracker_sigma_floor: 0.02,
  imu_accel_bias_std: 0.05, imu_gyro_bias_std_deg: 0.2, imu_accel_noise: 0.05, imu_gyro_noise_deg: 0.2,
  bounce: null,          // ground-bounce model of the KF (BOUNCE below); null = free flight only, as in training
  ground_dz: -0.2,       // with `bounce`: a ball that touches the ground first is given to the policy this much lower
                         // (m). The policy only trained on airborne balls and dives over low ones; tuned in test/duel.mjs
  stopped_vx_threshold: 0.3, stop_min_x: 0.0, block_delta_vx: 2.0, block_distance: 0.38,
};

/**
 * Ball on the pitch, fitted on the 1000 simulated G1 kicks of assets/g1_bank.json: vertical speed x e; horizontal
 * speed loses mu * (vertical impulse), at most 1 - kMin of it. First bounce (sliding ball) / later ones (already rolling).
 */
export const BOUNCE = { r: 0.11, e: 0.76, eStd: 0.05, mu: [0.5, 0.2], kMin: [0.78, 0.85], kStd: 0.02, vRoll: 0.3 };

/** Velocity factors [horizontal, vertical] of bounce number n (0 = first) for incoming velocity v. */
export function bounceGain(v, n, b = BOUNCE) {
  const i = Math.min(n, 1), vh = Math.max(Math.hypot(v[0], v[1]), 1e-6), up = -b.e * v[2] < b.vRoll ? 0 : b.e;
  return [Math.max(1 - (b.mu[i] * (1 + b.e) * Math.abs(v[2])) / vh, b.kMin[i]), -up];
}

/** Ball state (6) carried on to the plane x = X with ground bounces: [t, y, z, bounces on the way]; n = bounces so far. */
export function crossWithBounces(mu, X, n, b = BOUNCE, tMax = 2, gain = [1, 1]) {
  const p = [mu[0], mu[1], Math.max(mu[2], b.r)], v = [mu[3], mu[4], mu[5]], g = 9.81;
  let t = 0;
  for (let i = 0; i < 12; i++) {
    const tx = Math.min(Math.max((X - p[0]) / v[0], 0), tMax - t);
    const rolling = p[2] - b.r < 1e-6 && Math.abs(v[2]) < 1e-6;
    const tg = rolling ? Infinity : (v[2] + Math.sqrt(v[2] * v[2] + 2 * g * (p[2] - b.r))) / g; // next touch
    const dt = Math.min(tx, tg);
    t += dt;
    for (let k = 0; k < 2; k++) p[k] += v[k] * dt;
    if (rolling) return [t, p[1], b.r, i + 1];
    p[2] += v[2] * dt - 0.5 * g * dt * dt; v[2] -= g * dt;
    if (tx <= tg) return [t, p[1], p[2], i];
    const [kh, kv] = bounceGain(v, n + i, b);
    v[0] *= kh * gain[0]; v[1] *= kh * gain[0]; v[2] *= kv * gain[1]; p[2] = b.r;
  }
  return [t, p[1], b.r, 12];
}

const HIST = 10;
const TERMS = [3, 3, 22, 22, 22, 3, 3]; // ang_vel, gravity, joint_pos, joint_vel, actions, kf_sigma, kf_intercept
const FRAME = TERMS.reduce((a, b) => a + b, 0); // 78
const DEG = Math.PI / 180;

/** Solve the shot like JumpSaveCommand._launch. */
export function solveShot(shot, cfg = SHOT_CFG) {
  const { start, target_y, target_z, end_x, flight } = shot;
  const [sx, sy, sz] = start;
  const tTarget = Math.max(((cfg.catch_x - sx) / (end_x - sx)) * flight, 1e-3);
  const vx = (end_x - sx) / flight;
  const vy = (target_y - sy) / tTarget;
  const vz = (target_z - sz - 0.5 * cfg.gravity_z * tTarget * tTarget) / tTarget;
  return { start: [sx, sy, sz], vel: [vx, vy, vz], target: [cfg.catch_x, target_y, target_z], tTarget };
}

/** A random shot from the final training distribution (target point chosen by the caller if given). */
export function randomShot(rng, { target_y, target_z, flight } = {}, cfg = SHOT_CFG) {
  const fast = rng.uniform() < 0.5;
  return {
    start: [rng.range(...cfg.start_x_range), rng.range(...cfg.start_width_range), rng.range(...cfg.start_height_range)],
    target_y: target_y ?? rng.range(...cfg.target_y_range),
    target_z: target_z ?? rng.range(...cfg.target_z_range),
    end_x: rng.range(...cfg.end_x_range),
    flight: flight ?? (fast ? rng.range(...cfg.flight_fast_range) : rng.range(...cfg.flight_time_range)),
  };
}

export class GoalkeeperController {
  constructor(sim, session, { seed = 7, noise = true, cfg = SHOT_CFG } = {}) {
    this.sim = sim;
    this.session = session; // ort.InferenceSession
    this.cfg = cfg;
    this.noise = noise;
    this.rng = new Rng(seed);
    this.dt = sim.controlDt;
    this.hist = TERMS.map((w) => new Float32Array(w * HIST));
    this.obs = new Float32Array(FRAME * HIST);
    this.lastAction = new Float32Array(22);
    this.resetEpisode();
  }

  resetEpisode() {
    this.measHist = [];
    this.measSigma = 0;
    this.histInit = false;
    this.lastAction.fill(0);
    this.launched = false;
    this.firedNow = false;
    this.episodeStep = 0;
    this.launchStep = 0;
    this.kfReady = false;
    this.kfMu = new Float64Array(6);
    this.kfP = new Float64Array(36);
    this.kfIntercept = [0, 0, 0];
    this.kfSigma = [0, 0, 0];
    this.kfPlane = [0, 0, 0];
    this.blockFlag = false;
    this.saveDone = false;
    this.outcome = null; // 'save' | 'goal' | 'wide'
    this.shot = null;
    this.imuSteps = 0;
    this.ext = null; // BallTrack when the ball comes from an external sensor (balllink.js)
  }

  // ------------------------------------------------------------------ shot
  fire(shot) {
    const s = solveShot(shot, this.cfg);
    this.shot = { ...shot, ...s };
    this.initialVel = s.vel.slice();
    this.sim.setBall(s.start, s.vel);
    this.ext = null;
    this.launched = true;
    this.firedNow = true;
    this.launchStep = this.episodeStep;
    this.blockFlag = false;
    this.saveDone = false;
    this.outcome = null;
    this.measHist = [];
    this._initTracker(s.start, shot.flight);
    return this.shot;
  }

  /**
   * Shot from an external ball sensor: `track` (balllink.BallTrack) has just detected the release.
   * The KF state comes from the track (fitted on free-flight points only); the sim ball is put on
   * that state so the save itself is still decided by physics.
   */
  fireExternal(track) {
    const st = track.kf.peek(this.sim.time);
    const mu = st.mu;
    this.ext = track;
    this.initialVel = [mu[3], mu[4], mu[5]];
    this.sim.setBall([mu[0], mu[1], mu[2]], this.initialVel);
    this.launched = true;
    this.firedNow = true;
    this.launchStep = this.episodeStep;
    this.blockFlag = false;
    this.saveDone = false;
    this.outcome = null;
    this.measHist = [];
    this.kfMu.set(mu);
    this.kfP = Float64Array.from(st.P);
    this.kfReady = true;
    this._initImu();
    this.shot = { live: true, start: [mu[0], mu[1], mu[2]], vel: this.initialVel.slice(), target: [this.cfg.catch_x, 0, 0], flight: 0 };
    return this.shot;
  }

  _initTracker(start, flight) {
    const c = this.cfg;
    const ratio = Math.min(Math.max(flight / c.prediction_noise_ref_time, 0), 1) ** c.prediction_noise_decay;
    let sigma0 = c.tracker_noise_scale * (c.ball_noise_pos_end + (c.ball_noise_pos_start - c.ball_noise_pos_end) * ratio);
    sigma0 = Math.max(sigma0, c.tracker_sigma_floor);
    this.kfMu.set([start[0], start[1], start[2], ...c.tracker_v_prior]);
    this.kfP.fill(0);
    for (let i = 0; i < 3; i++) this.kfP[i * 7] = sigma0 * sigma0;
    for (let i = 0; i < 3; i++) this.kfP[(3 + i) * 7] = c.tracker_v_prior_std[i] ** 2;
    this.kfReady = true;
    this.kfBounces = 0;
    this._initImu();
  }

  /** IMU anchor restarts at the shot. */
  _initImu() {
    const c = this.cfg;
    this.imuP = [0, 0, 0];
    this.imuV = [0, 0, 0];
    this.imuR = [1, 0, 0, 0, 1, 0, 0, 0, 1];
    const n = () => (this.noise ? this.rng.normal() : 0);
    this.imuBa = [n() * c.imu_accel_bias_std, n() * c.imu_accel_bias_std, n() * c.imu_accel_bias_std];
    const gb = c.imu_gyro_bias_std_deg * DEG;
    this.imuBg = [n() * gb, n() * gb, n() * gb];
    this.prevTrunkVel = [0, 0, 0];
    this.imuSteps = 0;
  }

  // ------------------------------------------------------------------ per control step
  /** JumpSaveCommand._update_command: outcome bookkeeping, IMU anchor, KF, intercept. */
  updateCommand() {
    const c = this.cfg, sim = this.sim;
    this.episodeStep += 1;
    const live = this.launched && !this.firedNow;
    if (this.launched) {
      const bp = sim.ballPos(), bv = sim.ballVel();
      if (live && !this.saveDone) {
        const deflected = bv[0] - this.initialVel[0] > c.block_delta_vx;
        const stopped = bv[0] >= -c.stopped_vx_threshold;
        const dist = Math.min(...['Trunk', 'left_hand_link', 'right_hand_link'].map((b) => {
          const p = sim.bodyPos(b);
          return Math.hypot(p[0] - bp[0], p[1] - bp[1], p[2] - bp[2]);
        }));
        const blockEvent = (stopped || deflected) && bp[0] > c.stop_min_x && dist < c.block_distance;
        if (blockEvent && !this.blockFlag) this.blockFlag = true;
        const done = deflected || (stopped && bp[0] > 0) || bp[0] < c.miss_x || Math.abs(bp[1]) > 2.5;
        if (done) {
          this.saveDone = true;
          this.saveStep = this.episodeStep;
          this.outcome = this.blockFlag ? 'save' : (bp[0] < c.miss_x && Math.abs(bp[1]) < 1.45 && bp[2] < 1.4 ? 'goal' : 'wide');
        }
      }
      this._updateImuAnchor();
      if (!this.firedNow) (this.ext ? this._updateExternalTracker() : this._updatePositionTracker());
      this._updateIntercept();
    }
    this.firedNow = false;
  }

  _updateImuAnchor() {
    const c = this.cfg, sim = this.sim, dt = this.dt;
    const pos = sim.rootPos();
    const vel = sim.rootLinVelW();
    const R = sim.rootMat();
    const angW = sim.rootAngVelW();
    if (this.imuSteps === 0) {
      this.imuP = pos.slice();
      this.imuV = vel.slice();
      this.imuR = R.slice();
    }
    const acc = this.imuSteps === 0 ? [0, 0, 0] : [0, 1, 2].map((i) => (vel[i] - this.prevTrunkVel[i]) / dt);
    const g = [0, 0, -9.81];
    const fBody = matTVec(R, [acc[0] - g[0], acc[1] - g[1], acc[2] - g[2]]);
    const wBody = matTVec(R, angW);
    const n = () => (this.noise ? this.rng.normal() : 0);
    const fm = fBody.map((v, i) => v + this.imuBa[i] + n() * c.imu_accel_noise);
    const wm = wBody.map((v, i) => v + this.imuBg[i] + n() * c.imu_gyro_noise_deg * DEG);
    this.imuR = orthonormalize(matMul(this.imuR, rotvecToMat(wm.map((v) => v * dt))));
    const ae = matVec(this.imuR, fm).map((v, i) => v + g[i]);
    for (let i = 0; i < 3; i++) {
      this.imuP[i] += this.imuV[i] * dt + 0.5 * ae[i] * dt * dt;
      this.imuV[i] += ae[i] * dt;
    }
    this.imuSteps += 1;
    this.prevTrunkVel = vel.slice();
  }

  _updatePositionTracker() {
    const c = this.cfg;
    const bp = this.sim.ballPos(), bv = this.sim.ballVel();
    const approaching = bv[0] < -0.5;
    let tPred = approaching ? (c.catch_x - bp[0]) / Math.max(-bv[0], 1e-6) : 0;
    tPred = Math.min(Math.max(tPred, 0), c.t_star_cap);
    const w = Math.min(Math.max(tPred / c.prediction_noise_ref_time, 0), 1) ** c.prediction_noise_decay;
    let sigma = c.tracker_noise_scale * (c.ball_noise_pos_end + (c.ball_noise_pos_start - c.ball_noise_pos_end) * w);
    sigma = Math.max(sigma, c.tracker_sigma_floor);
    const meas = bp.map((v) => v + (this.noise ? this.rng.normal() * sigma : 0));
    const active = approaching && bp[0] > c.catch_x - 0.05 && !this.blockFlag && this.launched;
    this.measSigma = sigma;
    if (!active) return;
    // what the tracker actually received (for the observation view)
    this.measHist.push(meas.slice());
    if (this.measHist.length > 80) this.measHist.shift();
    if (!this.kfReady) {
      this.kfMu.set([...meas, ...c.tracker_v_prior]);
      this.kfP.fill(0);
      for (let i = 0; i < 3; i++) this.kfP[i * 7] = sigma * sigma;
      for (let i = 0; i < 3; i++) this.kfP[(3 + i) * 7] = c.tracker_v_prior_std[i] ** 2;
      this.kfReady = true;
    }
    this._kfPredict();
    this._kfCorrect(meas, sigma * sigma);
  }

  /** External sensor: the track filters the real measurements; read its state at this step. */
  _updateExternalTracker() {
    const c = this.cfg, tr = this.ext;
    this.measSigma = tr.cfg.sigma;
    this.measHist = tr.pts.filter((p) => p.tag === 'flight').slice(-80).map((p) => p.p);
    if (tr.phase !== 'flight' || !tr.kf.ready) return; // manoeuvre / gone: keep the last state
    const st = tr.kf.peek(this.sim.time);
    // same gating as the simulated sensor: only while the ball approaches the save plane
    const active = st.mu[3] < -0.5 && st.mu[0] > c.catch_x - 0.05 && !this.blockFlag;
    if (!active) return;
    this.kfMu.set(st.mu);
    this.kfP = st.P;
  }

  _kfPredict() {
    const dt = this.dt, c = this.cfg;
    const mu = this.kfMu, P = this.kfP;
    // A = [[I, dt I], [0, I]], plus gravity
    for (let i = 0; i < 3; i++) mu[i] += mu[3 + i] * dt;
    mu[2] += -0.5 * 9.81 * dt * dt;
    mu[5] += -9.81 * dt;
    const A = new Float64Array(36);
    for (let i = 0; i < 6; i++) A[i * 7] = 1;
    for (let i = 0; i < 3; i++) A[i * 6 + 3 + i] = dt;
    const AP = mm6(A, P);
    const APAt = mm6t(AP, A);
    for (let i = 0; i < 3; i++) APAt[i * 7] += c.tracker_q_pos;
    for (let i = 3; i < 6; i++) APAt[i * 7] += c.tracker_q_vel;
    this.kfP = APAt;
    if (c.bounce && mu[2] < c.bounce.r && mu[5] < 0) this._kfBounce(c.bounce);
  }

  /** The predicted ball touched the ground: reflect the state, scale the velocity covariance, add the model's spread. */
  _kfBounce(b) {
    const mu = this.kfMu, P = this.kfP, v = [mu[3], mu[4], mu[5]], [kh, kv] = bounceGain(v, this.kfBounces, b);
    mu[2] = b.r + (kv ? b.e * (b.r - mu[2]) : 0);
    mu[3] *= kh; mu[4] *= kh; mu[5] *= kv;
    const D = [1, 1, kv || 1, kh, kh, kv];
    for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) P[i * 6 + j] *= D[i] * D[j];
    P[21] += (b.kStd * v[0]) ** 2; P[28] += (b.kStd * v[1]) ** 2; P[35] += (b.eStd * v[2]) ** 2 + 0.05 ** 2;
    if (kv) this.kfBounces += 1;
  }

  _kfCorrect(meas, r2) {
    const P = this.kfP, mu = this.kfMu;
    const S = [P[0] + r2, P[1], P[2], P[6], P[7] + r2, P[8], P[12], P[13], P[14] + r2];
    const Si = matInv3(S);
    // K = P[:, :3] Si  (6x3)
    const K = new Float64Array(18);
    for (let i = 0; i < 6; i++) for (let j = 0; j < 3; j++) {
      let s = 0;
      for (let k = 0; k < 3; k++) s += P[i * 6 + k] * Si[k * 3 + j];
      K[i * 3 + j] = s;
    }
    const innov = [meas[0] - mu[0], meas[1] - mu[1], meas[2] - mu[2]];
    for (let i = 0; i < 6; i++) mu[i] += K[i * 3] * innov[0] + K[i * 3 + 1] * innov[1] + K[i * 3 + 2] * innov[2];
    // P = P - K P[:3, :]
    const Pn = new Float64Array(36);
    for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) {
      Pn[i * 6 + j] = P[i * 6 + j] - (K[i * 3] * P[j] + K[i * 3 + 1] * P[6 + j] + K[i * 3 + 2] * P[12 + j]);
    }
    this.kfP = Pn;
  }

  _updateIntercept() {
    const c = this.cfg;
    const mu = this.kfMu, P = this.kfP;
    const vx = mu[3];
    const valid = this.kfReady && vx < -0.1;
    if (!valid) return;
    if (c.bounce) return this._interceptWithBounces(c.bounce);
    const p = [mu[0], mu[1], mu[2]], v = [mu[3], mu[4], mu[5]];
    let t = (c.catch_x - p[0]) / vx;
    t = Math.min(Math.max(t, 0), 2);
    const y = p[1] + v[1] * t;
    const z = p[2] + v[2] * t - 0.5 * 9.81 * t * t;
    const J = new Float64Array(18); // 3x6
    J[0] = -1 / vx;
    J[3] = (c.catch_x - p[0]) / (vx * vx);
    J[6 + 1] = 1;
    J[6 + 4] = t;
    J[6 + 0] = -v[1] / vx;
    J[6 + 3] = (v[1] * t) / vx;
    const dzdt = v[2] - 9.81 * t;
    J[12 + 2] = 1;
    J[12 + 5] = t;
    J[12 + 0] = -dzdt / vx;
    J[12 + 3] = (dzdt * t) / vx;
    const JP = new Float64Array(18);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 6; j++) {
      let s = 0;
      for (let k = 0; k < 6; k++) s += J[i * 6 + k] * P[k * 6 + j];
      JP[i * 6 + j] = s;
    }
    const Sd = [0, 0, 0];
    for (let i = 0; i < 3; i++) {
      let s = 0;
      for (let k = 0; k < 6; k++) s += JP[i * 6 + k] * J[i * 6 + k];
      Sd[i] = s;
    }
    const sy = Math.sqrt(Math.max(Sd[1], 1e-8));
    const sz = Math.sqrt(Math.max(Sd[2], 1e-8));
    const st = Math.sqrt(Math.max(Sd[0], 1e-8));
    this._setIntercept(t, y, z, [sy, sz, st]);
  }

  /** Same outputs as the free-flight version, with the ground in the way; sigma from finite differences. */
  _interceptWithBounces(b) {
    const X = this.cfg.catch_x, mu = Array.from(this.kfMu), P = this.kfP, n = this.kfBounces;
    const f = (m, gain) => crossWithBounces(m, X, n, b, 2, gain), [t, y, z, ahead] = f(mu);
    const J = mu.map((_, k) => { // d(t, y, z) / d mu_k
      const h = k < 3 ? 0.01 : 0.05, a = mu.slice(), c = mu.slice();
      a[k] += h; c[k] -= h;
      const fa = f(a), fc = f(c);
      return [0, 1, 2].map((i) => (fa[i] - fc[i]) / (2 * h));
    });
    const gk = f(mu, [1 + b.kStd, 1]), ge = f(mu, [1, 1 + b.eStd / b.e]), base = [t, y, z];
    const s = [0, 1, 2].map((i) => {
      let q = (gk[i] - base[i]) ** 2 + (ge[i] - base[i]) ** 2; // spread of the bounces still to come
      for (let k = 0; k < 6; k++) for (let l = 0; l < 6; l++) q += J[k][i] * P[k * 6 + l] * J[l][i];
      return Math.sqrt(Math.max(q, 1e-8));
    });
    this._setIntercept(t, y, z, [s[1], s[2], s[0]], n + ahead ? this.cfg.ground_dz : 0);
  }

  /** dz: shift of the height given to the policy; kfPlane keeps the prediction itself. */
  _setIntercept(t, y, z, sigma, dz = 0) {
    const c = this.cfg;
    this.kfPlane = [c.catch_x, y, z];
    const plane = [c.catch_x, y, z + dz];
    const pb = matTVec(this.imuR, [plane[0] - this.imuP[0], plane[1] - this.imuP[1], plane[2] - this.imuP[2]]);
    this.kfIntercept = [pb[1], pb[2], t];
    this.kfSigma = sigma;
  }

  // ------------------------------------------------------------------ observation + action
  _frame(pinned) {
    const sim = this.sim;
    const q = sim.jointPos(), qd = sim.jointVel();
    const f = new Float32Array(FRAME);
    let o = 0;
    const put = (arr) => { for (const v of arr) f[o++] = v; };
    // While pinned (idle), training read the gyro/gravity of the one-step-moved robot (derived
    // quantities are stale after the re-pin) and the joints of the re-pinned one.
    put(pinned ? pinned.gyro : sim.rootAngVelB());            // R_trunk^T w_world
    put(pinned ? pinned.grav : sim.projectedGravity());
    for (let i = 0; i < 22; i++) f[o++] = q[i] - sim.defaultPos[i];
    put(qd);
    put(this.lastAction);
    put([this.kfSigma[0] / 0.3, this.kfSigma[1] / 0.3, this.kfSigma[2] / 0.2]);
    put(this.kfIntercept);
    return f;
  }

  _pushHistory(frame) {
    let off = 0;
    TERMS.forEach((w, t) => {
      const h = this.hist[t];
      if (!this.histInit) {
        for (let k = 0; k < HIST; k++) h.set(frame.subarray(off, off + w), k * w);
      } else {
        h.copyWithin(0, w);
        h.set(frame.subarray(off, off + w), (HIST - 1) * w);
      }
      off += w;
    });
    this.histInit = true;
    let o = 0;
    for (const h of this.hist) { this.obs.set(h, o); o += h.length; }
  }

  /** Observation for the current (post-physics) state; call after updateCommand(). */
  observe(pinned = null) {
    this._pushHistory(this._frame(pinned));
    return this.obs;
  }

  async act(ort) {
    const out = await this.session.run({ obs: new ort.Tensor('float32', this.obs, [1, FRAME * HIST]) });
    const a = out.action.data;
    this.lastAction.set(a);
    // Also before the shot: the idle-phase physics step runs on the policy action, then the
    // director re-pins the robot (JumpSaveCommand._park with launch_hold_robot).
    this.sim.setTargetsFromAction(a);
    return a;
  }
}

function mm6(A, B) {
  const C = new Float64Array(36);
  for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) {
    let s = 0;
    for (let k = 0; k < 6; k++) s += A[i * 6 + k] * B[k * 6 + j];
    C[i * 6 + j] = s;
  }
  return C;
}

function mm6t(A, B) { // A B^T
  const C = new Float64Array(36);
  for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) {
    let s = 0;
    for (let k = 0; k < 6; k++) s += A[i * 6 + k] * B[j * 6 + k];
    C[i * 6 + j] = s;
  }
  return C;
}
