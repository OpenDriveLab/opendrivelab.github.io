// Deployable estimate of the two privileged get-up inputs (trunk height z, trunk linear velocity)
// from what the real robot has: joint encoders + IMU attitude (forward kinematics), gyro, and a
// noisy/biased accelerometer. Flat ground at z = 0 is assumed.
//
// Forward kinematics here = the sim's geom poses relative to the trunk. On the robot the same
// numbers come from FK with the measured joint angles and the IMU roll/pitch (yaw is irrelevant
// for heights; a 0.2 deg tilt error moves a 0.5 m lever by ~2 mm).
//
//   z_fk   = z_trunk - min over collision geoms of their lowest point     (support = ground)
//   v_kin  = -d/dt (p_c - p_trunk) for the body-fixed support points p_c of the geoms touching
//            the ground (no-slip; exact for rolling contacts too), averaged
//   v_imu  = complementary filter: integrate R f_meas + g, pull towards v_kin while in contact
//
// Modes: truth | fk | fk_v0 | fk_kin | fk_kin_imu

import { Rng } from './math.js';

const BOX = 6, CYL = 5, MESH = 7;

export const EST_CFG = {
  contact_band: 0.015,   // a geom within this of the lowest point counts as touching the ground
  gain: 0.03,            // complementary-filter pull towards v_kin per 50 Hz step (tau ~ 0.7 s; 0.08/0.2 = more retries)
  accel_bias_std: 0.05,  // m/s^2 per axis per episode (~5 mg: HI13R initial bias 3 mg + 0.2 deg tilt leak)
  accel_noise: 0.05,     // m/s^2 per sample (datasheet white noise is ~10x smaller)
};

export class StateEstimator {
  constructor(sim, mode = 'truth', { seed = 5, cfg = EST_CFG } = {}) {
    this.sim = sim;
    this.mode = mode;
    this.cfg = cfg;
    this.rng = new Rng(seed);
    const m = sim.model, root = sim.meta.root_body;
    // robot collision geoms: every collidable geom on a body below the root (ball/floor excluded)
    const inRobot = (b) => { while (b > 0) { if (b === root) return true; b = m.body_parentid[b]; } return false; };
    this.geoms = [];
    for (let g = 0; g < m.ngeom; g++) {
      if (!(m.geom_contype[g] || m.geom_conaffinity[g])) continue;
      const t = m.geom_type[g];
      if (!inRobot(m.geom_bodyid[g]) || ![BOX, CYL, MESH].includes(t)) continue;
      const size = Array.from(m.geom_size.slice(3 * g, 3 * g + 3));
      const e = { g, t, size, pts: null };
      if (t === MESH) e.pts = meshSupportSet(m, m.geom_dataid[g]);
      this.geoms.push(e);
    }
    this.prev = null;           // per geom: {local, rel} of the last step
    this.vKin = [0, 0, 0];
    this.vImu = null;
    this.prevTrueV = null;
    this.nContact = 0;
    this.err = { n: 0, z: [], v: [], vz: [] };
    this.reset();
    this.update();
  }

  /** New episode: resample the accelerometer bias (filter state is kept warm). */
  reset() {
    const n = () => this.rng.normal() * this.cfg.accel_bias_std;
    this.ba = [n(), n(), n()];
  }

  /** Record estimate-vs-truth errors (call during get-up). */
  track() {
    const z = this.z(), v = this.vW(), zt = this.sim.rootPos()[2], vt = this.sim.rootLinVelW();
    this.err.z.push(Math.abs(z - zt));
    this.err.v.push(Math.hypot(v[0] - vt[0], v[1] - vt[1], v[2] - vt[2]));
    this.err.vz.push(Math.abs(v[2] - vt[2]));
  }

  errSummary() {
    const q = (a, p) => { const s = [...a].sort((x, y) => x - y); return s[Math.min(s.length - 1, Math.floor(p * s.length))]; };
    const f = (a) => `p50 ${q(a, 0.5).toFixed(3)} p95 ${q(a, 0.95).toFixed(3)} max ${q(a, 1).toFixed(3)}`;
    return this.err.z.length ? `|z err| m: ${f(this.err.z)} | |v err| m/s: ${f(this.err.v)} | |vz err|: ${f(this.err.vz)}` : 'no samples';
  }

  /** Lowest point of geom e in its local frame (support point along world -z). */
  _support(e, R) {
    // world -z in the geom frame: d = R^T (0,0,-1) = -(row 2 of R)
    const d = [-R[6], -R[7], -R[8]];
    if (e.t === BOX) return e.size.map((h, i) => Math.sign(d[i] || 1) * h);
    if (e.t === CYL) {
      const [r, h] = e.size;
      const rho = Math.hypot(d[0], d[1]);
      const rx = rho > 1e-6 ? r * d[0] / rho : 0, ry = rho > 1e-6 ? r * d[1] / rho : 0;
      return [rx, ry, Math.abs(d[2]) > 1e-6 ? Math.sign(d[2]) * h : 0];
    }
    let best = null, bv = -Infinity;
    for (const p of e.pts) {
      const v = p[0] * d[0] + p[1] * d[1] + p[2] * d[2];
      if (v > bv) { bv = v; best = p; }
    }
    return best;
  }

  /** Call once per control step, after physics. */
  update() {
    const sim = this.sim, D = sim.data, dt = sim.controlDt;
    const pT = sim.rootPos();
    const cur = [];
    let zmin = Infinity;
    for (const e of this.geoms) {
      const R = D.geom_xmat.slice(9 * e.g, 9 * e.g + 9), x = D.geom_xpos.slice(3 * e.g, 3 * e.g + 3);
      const toW = (l) => [0, 1, 2].map((i) => x[i] + R[3 * i] * l[0] + R[3 * i + 1] * l[1] + R[3 * i + 2] * l[2] - pT[i]);
      const local = this._support(e, R);
      const rel = toW(local);
      // the previous step's body-fixed support point, seen now
      const relPrevPt = this.prev ? toW(this.prev[cur.length].local) : null;
      cur.push({ local, rel, relPrevPt });
      zmin = Math.min(zmin, rel[2]);
    }
    this._z = -zmin;
    // contact kinematics
    const v = [0, 0, 0];
    let n = 0;
    if (this.prev) {
      cur.forEach((c, i) => {
        if (this.prev[i].rel[2] - zmin < this.cfg.contact_band + 0.005 && c.rel[2] - zmin < this.cfg.contact_band) {
          for (let k = 0; k < 3; k++) v[k] -= (c.relPrevPt[k] - this.prev[i].rel[k]) / dt;
          n++;
        }
      });
    }
    if (n) this.vKin = v.map((a) => a / n);
    this.nContact = n;
    // accelerometer (simulated from the true trunk velocity) + complementary filter
    const vT = sim.rootLinVelW();
    if (this.prevTrueV && this.vImu) {
      const R = sim.rootMat();
      const a = [0, 1, 2].map((i) => (vT[i] - this.prevTrueV[i]) / dt);
      const f = [a[0], a[1], a[2] + 9.81];
      const fb = [0, 1, 2].map((i) => R[i] * f[0] + R[3 + i] * f[1] + R[6 + i] * f[2] + this.ba[i] + this.rng.normal() * this.cfg.accel_noise);
      const aw = [0, 1, 2].map((i) => R[3 * i] * fb[0] + R[3 * i + 1] * fb[1] + R[3 * i + 2] * fb[2]);
      aw[2] -= 9.81;
      for (let k = 0; k < 3; k++) {
        this.vImu[k] += aw[k] * dt;
        if (n) this.vImu[k] += this.cfg.gain * (this.vKin[k] - this.vImu[k]);
      }
    } else {
      this.vImu = this.vKin.slice();
    }
    this.prevTrueV = vT;
    this.prev = cur;
  }

  /** Trunk height used by the get-up stack. */
  z() {
    return this.mode === 'truth' ? this.sim.rootPos()[2] : this._z;
  }

  /** Trunk linear velocity (world frame) used by the get-up stack. */
  vW() {
    switch (this.mode) {
      case 'truth': case 'fk': return this.sim.rootLinVelW();
      case 'fk_v0': return [0, 0, 0];
      case 'fk_kin': return this.vKin.slice();
      case 'fk_kin_imu': return this.vImu.slice();
      default: throw new Error(this.mode);
    }
  }
}

/** Extreme vertices of a mesh along 400 directions (enough for its lowest point within ~1 mm). */
function meshSupportSet(m, mesh) {
  const a = m.mesh_vertadr[mesh], nv = m.mesh_vertnum[mesh], V = m.mesh_vert;
  const keep = new Set();
  const N = 400, ga = Math.PI * (3 - Math.sqrt(5));
  for (let k = 0; k < N; k++) {
    const y = 1 - (2 * k + 1) / N, r = Math.sqrt(1 - y * y), th = ga * k;
    const d = [Math.cos(th) * r, y, Math.sin(th) * r];
    let best = 0, bv = -Infinity;
    for (let i = 0; i < nv; i++) {
      const j = 3 * (a + i);
      const v = V[j] * d[0] + V[j + 1] * d[1] + V[j + 2] * d[2];
      if (v > bv) { bv = v; best = i; }
    }
    keep.add(best);
  }
  return [...keep].map((i) => [V[3 * (a + i)], V[3 * (a + i) + 1], V[3 * (a + i) + 2]]);
}
