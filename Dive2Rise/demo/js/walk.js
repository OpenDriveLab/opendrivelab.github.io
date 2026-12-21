// Walk back home: GoalController (pose error -> (vf, vl, w)) + omnidirectional motion matching
// (port of supermimic_k1/mm_k1.py OmniRef for one robot) + the lafan_walk SuperMimic tracker.
// The MM features of the database were computed by the original MMDB class (export_motions.py);
// here only the robot-side features, the search and the reference bookkeeping run.

import { GOAL_N, GOAL_STRIDE } from './tracker.js';
import { quatMul, quatZ, wrap, yawOf, clamp } from './math.js';

const DT = 1 / 50;
const FUT_S = [1 / 3, 2 / 3, 1.0];
const SEL = ['Head_2', 'left_hand_link', 'right_hand_link', 'left_foot_link', 'right_foot_link'];
const FEET = ['left_foot_link', 'right_foot_link'];

function rotXY(v, a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]];
}

export class OmniRef {
  constructor(db, tracker) {
    this.db = db;
    this.tracker = tracker;
    const A = db.arrays;
    this.cfg = db.meta.mm_cfg;
    this.fwd = db.meta.fwd;
    this.feat = A.feat;
    this.scale = A.scale;
    this.cand = A.cand;
    this.nc = this.cand.length;
    this.D = this.scale.length; // 33
    // contiguous candidate features + squared norms for a fast search
    this.candFeat = new Float32Array(this.nc * this.D);
    this.candSq = new Float32Array(this.nc);
    for (let i = 0; i < this.nc; i++) {
      const f = this.cand[i];
      let s = 0;
      for (let d = 0; d < this.D; d++) {
        const v = this.feat[f * this.D + d];
        this.candFeat[i * this.D + d] = v;
        s += v * v;
      }
      this.candSq[i] = s;
    }
    this.reset();
  }

  reset() {
    this.f = this.cand[0];
    this.phi = 0;
    this.omega = 0;
    this.k = 0;
    this.cmd = [0, 0, 0];
    this.force = true;
    this.jumps = 0;
  }

  bodyPose(sim) {
    const root = sim.rootPos();
    const yaw = yawOf(sim.rootQuat());
    const out = [];
    for (const b of SEL) {
      const p = sim.bodyPos(b);
      out.push(...rotXY([p[0] - root[0], p[1] - root[1], p[2] - root[2]], -yaw));
    }
    out.push(...rotXY(sim.rootLinVelW(), -yaw));
    for (const b of FEET) out.push(...rotXY(sim.bodyLinVelW(b), -yaw));
    return { pose: out, yaw };
  }

  desiredTraj(cmd) {
    const [vf, vl, w] = cmd;
    const out = [];
    for (const k of FUT_S) {
      const lim = this.cfg.turn_rate * k;
      const turn = clamp(w * k, -lim, lim);
      const a = this.fwd + turn / 2;
      const c = Math.cos(a), s = Math.sin(a);
      out.push(c * vf - s * vl, s * vf + c * vl, turn);
    }
    return out;
  }

  /** OmniRef.update for one env (before the tracker acts). */
  update(sim) {
    const A = this.db.arrays, cfg = this.cfg;
    if (!this.force) {
      this.f = Math.min(this.f + 1, A.last[this.f]);
      this.phi += this.omega * DT;
    }
    this.k += 1;
    const { pose, yaw } = this.bodyPose(sim);
    const curOk = A.has_future[this.f] === 1;
    const search = this.force || this.k % cfg.mm_every === 0 || !curOk;
    if (search) {
      const qraw = pose.concat(this.desiredTraj(this.cmd));
      const q = new Float32Array(this.D);
      let qq = 0;
      for (let d = 0; d < this.D; d++) { q[d] = qraw[d] * this.scale[d]; qq += q[d] * q[d]; }
      let bc = Infinity, bi = 0;
      const cf = this.candFeat, D = this.D;
      for (let i = 0; i < this.nc; i++) {
        let dot = 0;
        const o = i * D;
        for (let d = 0; d < D; d++) dot += q[d] * cf[o + d];
        const c = this.candSq[i] - 2 * dot + qq;
        if (c < bc) { bc = c; bi = i; }
      }
      const best = this.cand[bi];
      let cur = Infinity;
      if (curOk) {
        cur = 0;
        for (let d = 0; d < this.D; d++) cur += (this.feat[this.f * this.D + d] - q[d]) ** 2;
      }
      const same = A.clip[best] === A.clip[this.f] && Math.abs(best - this.f) < cfg.min_jump;
      const jump = this.force || (!same && (bc < cur - cfg.switch_margin || !curOk));
      if (jump) {
        this.f = best;
        this.phi = yaw - A.yaw[best];
        this.jumps += 1;
      }
    }
    this.force = false;
    const g = Math.min(this.f + 25, A.last[this.f]);
    const own = wrap(A.yaw[g] - A.yaw[this.f]);
    const e = 0.5 * this.cmd[2] - own;
    this.omega = clamp(cfg.kp * e, -cfg.omega_max, cfg.omega_max);
    // goal window
    const last = A.last[this.f];
    const frames = [];
    for (let k = 0; k < GOAL_N; k++) frames.push(Math.min(this.f + k * GOAL_STRIDE, last));
    this.tracker.setGoal(A.joint_pos, A.joint_vel, frames, (k) => {
      const ang = this.phi + this.omega * k * GOAL_STRIDE * DT;
      return quatMul(quatZ(ang), Array.from(A.root_quat.subarray(4 * frames[k], 4 * frames[k] + 4)));
    });
  }
}

/** Full-model qpos of the current MM reference frame, placed on the robot (for the ghost view). */
OmniRef.prototype.refQpos = function refQpos(sim) {
  const A = this.db.arrays, f = this.f, meta = sim.meta;
  const q = Float64Array.from(sim.data.qpos);
  const r = sim.rootPos();
  q[0] = r[0]; q[1] = r[1]; q[2] = A.root_z ? A.root_z[f] : r[2];
  q.set(quatMul(quatZ(this.phi), Array.from(A.root_quat.subarray(4 * f, 4 * f + 4))), 3);
  meta.joint_qadr.forEach((a, j) => { q[a] = A.joint_pos[22 * f + j]; });
  return q;
};

/** Port of supermimic_k1/goal_controller.py (GoalControllerCfg defaults). */
export const GOAL_CFG = {
  kp: 1.2, k_yaw: 1.5, vx_max: 0.6, vx_min: -0.4, vy_max: 0.35, wz_max: 1.2,
  v_min: 0.2, wz_min: 0.5, far_dist: 0.8, pos_tol: 0.06, yaw_tol: 0.04,
};

export class GoalController {
  constructor(cfg = GOAL_CFG) {
    this.cfg = cfg;
    this.arrived = false;
  }

  reset() { this.arrived = false; }

  command(xy, yaw, goalXy, goalYaw) {
    const c = this.cfg;
    const d = [goalXy[0] - xy[0], goalXy[1] - xy[1]];
    const dist = Math.hypot(d[0], d[1]);
    const cy = Math.cos(yaw), sy = Math.sin(yaw);
    const ex = cy * d[0] + sy * d[1];
    const ey = -sy * d[0] + cy * d[1];
    let travel = Math.atan2(d[1], d[0]);
    const back = Math.abs(wrap(travel + Math.PI - yaw)) < Math.abs(wrap(travel - yaw)) - 0.5;
    if (back && dist < 2.0) travel = wrap(travel + Math.PI);
    const blend = clamp((dist - c.pos_tol * 3) / Math.max(c.far_dist, 1e-6), 0, 1);
    const eFinal = wrap(goalYaw - yaw);
    const eTravel = wrap(travel - yaw);
    const eYaw = blend >= 1 ? eTravel : wrap(eFinal + blend * wrap(eTravel - eFinal));
    const okNow = dist < c.pos_tol && Math.abs(eFinal) < c.yaw_tol;
    const leave = dist > 2 * c.pos_tol || Math.abs(eFinal) > 2 * c.yaw_tol;
    this.arrived = this.arrived ? !leave : okNow;
    let v = [c.kp * ex, c.kp * ey];
    const slow = clamp(1.0 - (Math.abs(eYaw) - 0.6) / 0.9, 0.3, 1.0);
    v = [v[0] * slow, v[1] * slow];
    const vxLim = v[0] >= 0 ? c.vx_max : -c.vx_min;
    const s = Math.sqrt((v[0] / vxLim) ** 2 + (v[1] / c.vy_max) ** 2);
    const sc = Math.max(s, 1.0);
    v = [v[0] / sc, v[1] / sc];
    const vn = Math.hypot(v[0], v[1]);
    if (dist > c.pos_tol && vn > 1e-6 && vn < c.v_min) v = [v[0] * c.v_min / vn, v[1] * c.v_min / vn];
    let wz = clamp(c.k_yaw * eYaw, -c.wz_max, c.wz_max);
    if (Math.abs(wz) > 1e-6 && Math.abs(wz) < c.wz_min && Math.abs(eYaw) > c.yaw_tol) wz = Math.sign(wz) * c.wz_min;
    if (this.arrived) return { cmd: [0, 0, 0], dist, eYaw: eFinal };
    return { cmd: [v[0], v[1], wz], dist, eYaw: eFinal };
  }
}
