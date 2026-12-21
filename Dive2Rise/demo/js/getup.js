// Get-up by motion matching over the 6 BONES get-up clips + the bones6 SuperMimic tracker.
//
// MM picks the clip frame whose lying pose best matches the robot (gravity in the trunk frame,
// trunk height, joint angles), anchors the reference heading on the robot with the optimal
// rotation about the vertical (robust when lying, where Euler yaw is ill-defined), and then
// plays the clip forward from there; the tracker follows it to standing. A failed attempt
// (the robot drops away from the reference) is re-matched from wherever the robot ends up.

import { GOAL_N, GOAL_STRIDE } from './tracker.js';
import { quatMul, quatToMat, quatZ, matTVec } from './math.js';

export const GETUP_CFG = {
  w_grav: 4.0,       // per unit of |g_b - g_ref|^2
  w_height: 25.0,    // per m^2 of trunk height difference
  w_joint: 1.5,      // per rad^2, averaged over joints
  min_remain_s: 2.0, // a start frame needs this much clip left
  max_start_z: 0.40, // start frames are still on the ground
  stand_hold_s: 0.6, // keep tracking the last (standing) frame this long before handing over
  fail_z: 0.25,      // |z_ref - z| that counts as a failed attempt (tracker's termination)
  fail_grav: 0.8,    // |g_ref_z - g_z| (tracker's anchor_ori termination)
  max_attempts: 4,
};

export class GetupMM {
  constructor(db, tracker, cfg = GETUP_CFG) {
    this.db = db;
    this.tracker = tracker;
    this.cfg = cfg;
    const A = db.arrays;
    this.T = db.shapes.joint_pos[0];
    this.ends = Array.from(A.motion_ends);
    this.clip = new Int32Array(this.T);
    this.last = new Int32Array(this.T);
    let s = 0;
    this.ends.forEach((e, c) => { for (let f = s; f < e; f++) { this.clip[f] = c; this.last[f] = e - 1; } s = e; });
    this.grav = new Float32Array(this.T * 3);
    for (let f = 0; f < this.T; f++) {
      const q = Array.from(A.root_quat.subarray(4 * f, 4 * f + 4));
      this.grav.set(matTVec(quatToMat(q), [0, 0, -1]), 3 * f);
    }
    const minRemain = Math.round(cfg.min_remain_s * 50);
    this.cand = [];
    for (let f = 0; f < this.T; f++) {
      if (this.last[f] - f >= minRemain && A.root_pos[3 * f + 2] < cfg.max_start_z) this.cand.push(f);
    }
    this.active = false;
    this.attempts = 0;
  }

  /** Cost of starting the reference at frame f from the robot state. */
  cost(f, g, z, q) {
    const A = this.db.arrays, c = this.cfg;
    let dg = 0;
    for (let i = 0; i < 3; i++) dg += (g[i] - this.grav[3 * f + i]) ** 2;
    const dz = z - A.root_pos[3 * f + 2];
    let dq = 0;
    for (let j = 0; j < 22; j++) dq += (q[j] - A.joint_pos[22 * f + j]) ** 2;
    return c.w_grav * dg + c.w_height * dz * dz + c.w_joint * dq / 22;
  }

  /** Match the robot and start a get-up attempt. */
  start(sim) {
    const g = sim.projectedGravity();
    const z = sim.est ? sim.est.z() : sim.rootPos()[2];
    const q = sim.jointPos();
    let best = -1, bc = Infinity;
    for (const f of this.cand) {
      const c = this.cost(f, g, z, q);
      if (c < bc) { bc = c; best = f; }
    }
    this.f = best;
    this.matchCost = bc;
    // Optimal heading: argmax_phi tr(R_robot^T Rz(phi) R_ref), A = R_ref R_robot^T.
    const Rr = sim.rootMat();
    const Rf = quatToMat(Array.from(this.db.arrays.root_quat.subarray(4 * best, 4 * best + 4)));
    const a = (i, j) => Rf[3 * i] * Rr[3 * j] + Rf[3 * i + 1] * Rr[3 * j + 1] + Rf[3 * i + 2] * Rr[3 * j + 2];
    this.phi = Math.atan2(a(0, 1) - a(1, 0), a(0, 0) + a(1, 1));
    this.qphi = quatZ(this.phi);
    this.active = true;
    this.attempts += 1;
    this.standSteps = 0;
    this.badSteps = 0;
    this.clipName = this.db.meta.clips[this.clip[best]];
    return { frame: best, clip: this.clipName, cost: bc, phi: this.phi, offset: best - (this.clip[best] ? this.ends[this.clip[best] - 1] : 0) };
  }

  reset() {
    this.active = false;
    this.attempts = 0;
  }

  /** Reference for this control step (call before tracker.act). Returns the status. */
  update(sim, advance = true) {
    const A = this.db.arrays;
    if (advance) {
      if (this.f < this.last[this.f]) this.f += 1;
      else this.standSteps += 1;
    }
    const last = this.last[this.f];
    const frames = [];
    for (let k = 0; k < GOAL_N; k++) frames.push(Math.min(this.f + k * GOAL_STRIDE, last));
    this.tracker.setGoal(A.joint_pos, A.joint_vel, frames,
      (k) => quatMul(this.qphi, Array.from(A.root_quat.subarray(4 * frames[k], 4 * frames[k] + 4))));
    // failure check against the current reference frame
    const zr = A.root_pos[3 * this.f + 2];
    const z = sim.est ? sim.est.z() : sim.rootPos()[2];
    const gz = sim.projectedGravity()[2];
    const bad = Math.abs(zr - z) > this.cfg.fail_z || Math.abs(this.grav[3 * this.f + 2] - gz) > this.cfg.fail_grav;
    this.badSteps = bad ? this.badSteps + 1 : 0;
    if (this.badSteps > 10) return 'failed';
    if (this.standSteps * sim.controlDt >= this.cfg.stand_hold_s) return 'done';
    return 'running';
  }

  /** Full-model qpos of the current reference frame, placed on the robot (for the ghost view). */
  refQpos(sim) {
    const A = this.db.arrays, f = this.f, meta = sim.meta;
    const q = Float64Array.from(sim.data.qpos);
    const r = sim.rootPos();
    q[0] = r[0]; q[1] = r[1]; q[2] = A.root_pos[3 * f + 2];
    q.set(quatMul(this.qphi, Array.from(A.root_quat.subarray(4 * f, 4 * f + 4))), 3);
    meta.joint_qadr.forEach((a, j) => { q[a] = A.joint_pos[22 * f + j]; });
    return q;
  }

  progress() {
    const c = this.clip[this.f];
    const s = c ? this.ends[c - 1] : 0;
    return (this.f - s) / Math.max(1, this.ends[c] - 1 - s);
  }
}
