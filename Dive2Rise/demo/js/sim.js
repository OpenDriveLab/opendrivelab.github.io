// K1 physics wrapper: one MuJoCo model (robot + ball + floor, exported from the goalkeeper
// training env), the mjlab DC-motor PD actuator law, and the state accessors the three
// controllers need. One control step = `decimation` physics steps + one mj_forward, the same
// sequence as mjlab's ManagerBasedRlEnv.step (actuators -> mj_step per substep, then forward()
// before commands/observations are computed).

import { quatToMat, matVec, matTVec } from './math.js';
import { netContact, netDrag, onFrame } from './net.js';

// Solver settings each policy was trained with (build_scene.py check: the robot is identical,
// only these differ between the goalkeeper env and the SuperMimic tracking env).
export const PHYSICS = {
  goalkeeper: { cone: 1, impratio: 10 }, // elliptic
  tracker: { cone: 0, impratio: 1 },     // pyramidal
};

export class K1Sim {
  constructor(mj, model, meta) {
    this.mj = mj;
    this.model = model;
    this.meta = meta;
    this.data = new mj.MjData(model);
    this.nj = meta.joint_names.length;
    this.dt = meta.timestep;
    this.decimation = meta.decimation;
    this.controlDt = this.dt * this.decimation;
    this.kp = Float64Array.from(meta.kp);
    this.kd = Float64Array.from(meta.kd);
    this.effort = Float64Array.from(meta.effort);
    this.sat = Float64Array.from(meta.saturation);
    this.vlim = Float64Array.from(meta.vel_limit);
    this.defaultPos = Float64Array.from(meta.default_joint_pos);
    this.actionScale = Float64Array.from(meta.action_scale);
    this.qadr = meta.joint_qadr;
    this.vadr = meta.joint_vadr;
    this.act = meta.actuator_ids;
    this.bodyIds = meta.body_ids;
    this.targets = Float64Array.from(meta.default_joint_pos);
    this.lastTorque = new Float64Array(this.nj);
    this.time = 0;
    this.physicsMode = null;
    this.ballR = 0.11;
    this.frameHit = false; // the ball touched the goal frame / the net since the last setBall()
    this.netHit = false;
    this.setPhysics('goalkeeper');
  }

  setPhysics(mode) {
    if (this.physicsMode === mode) return;
    const p = PHYSICS[mode];
    this.model.opt.cone = p.cone;
    this.model.opt.impratio = p.impratio;
    this.physicsMode = mode;
  }

  /** mjlab DcMotorActuator: PD torque clipped to the linear torque-speed curve. */
  _applyTorques() {
    const qpos = this.data.qpos, qvel = this.data.qvel, ctrl = this.data.ctrl;
    for (let i = 0; i < this.nj; i++) {
      const q = qpos[this.qadr[i]];
      const qd = qvel[this.vadr[i]];
      let tau = this.kp[i] * (this.targets[i] - q) - this.kd[i] * qd;
      const vlim = this.vlim[i], sat = this.sat[i], eff = this.effort[i];
      const vAtLim = vlim * (1 + eff / sat);
      const vc = Math.min(Math.max(qd, -vAtLim), vAtLim);
      const top = Math.min(sat * (1 - vc / vlim), eff);
      const bot = Math.max(sat * (-1 - vc / vlim), -eff);
      tau = Math.min(Math.max(tau, bot), top);
      ctrl[this.act[i]] = tau;
      this.lastTorque[i] = tau;
    }
  }

  /** Advance one control step holding the current joint targets. `hook()` runs per substep. */
  controlStep(hook = null) {
    for (let k = 0; k < this.decimation; k++) {
      this._applyTorques();
      const prev = this.ballPos();
      this.mj.mj_step(this.model, this.data);
      this._goalContact(prev);
      if (hook) hook(k);
    }
    this.mj.mj_forward(this.model, this.data);
    this.time += this.controlDt;
  }

  setTargetsFromAction(action) {
    for (let i = 0; i < this.nj; i++) this.targets[i] = this.defaultPos[i] + this.actionScale[i] * action[i];
  }

  setTargets(pos) {
    for (let i = 0; i < this.nj; i++) this.targets[i] = pos[i];
  }

  // ------------------------------------------------------------------ robot state
  rootPos() {
    const q = this.data.qpos;
    return [q[0], q[1], q[2]];
  }
  rootQuat() {
    const q = this.data.qpos;
    return [q[3], q[4], q[5], q[6]];
  }
  rootMat() {
    return quatToMat(this.rootQuat());
  }
  /** Root (= Trunk) link linear velocity, world frame (free-joint qvel[0:3]). */
  rootLinVelW() {
    const v = this.data.qvel;
    return [v[0], v[1], v[2]];
  }
  /** Root angular velocity in the body frame (free-joint qvel[3:6]). */
  rootAngVelB() {
    const v = this.data.qvel;
    return [v[3], v[4], v[5]];
  }
  rootAngVelW() {
    return matVec(this.rootMat(), this.rootAngVelB());
  }
  jointPos() {
    const q = this.data.qpos;
    const out = new Float64Array(this.nj);
    for (let i = 0; i < this.nj; i++) out[i] = q[this.qadr[i]];
    return out;
  }
  jointVel() {
    const v = this.data.qvel;
    const out = new Float64Array(this.nj);
    for (let i = 0; i < this.nj; i++) out[i] = v[this.vadr[i]];
    return out;
  }
  projectedGravity() {
    return matTVec(this.rootMat(), [0, 0, -1]);
  }
  bodyId(name) {
    const id = this.bodyIds[name];
    if (id === undefined) throw new Error(`unknown body ${name}`);
    return id;
  }
  bodyPos(name) {
    const b = this.bodyId(name), x = this.data.xpos;
    return [x[3 * b], x[3 * b + 1], x[3 * b + 2]];
  }
  bodyQuat(name) {
    const b = this.bodyId(name), x = this.data.xquat;
    return [x[4 * b], x[4 * b + 1], x[4 * b + 2], x[4 * b + 3]];
  }
  /** Body link (frame origin) linear velocity in the world frame, as mjlab body_link_lin_vel_w. */
  bodyLinVelW(name) {
    const b = this.bodyId(name);
    const cv = this.data.cvel, xp = this.data.xpos, sc = this.data.subtree_com;
    const root = this.meta.root_body;
    const w = [cv[6 * b], cv[6 * b + 1], cv[6 * b + 2]];
    const l = [cv[6 * b + 3], cv[6 * b + 4], cv[6 * b + 5]];
    const r = [xp[3 * b] - sc[3 * root], xp[3 * b + 1] - sc[3 * root + 1], xp[3 * b + 2] - sc[3 * root + 2]];
    return [l[0] + w[1] * r[2] - w[2] * r[1], l[1] + w[2] * r[0] - w[0] * r[2], l[2] + w[0] * r[1] - w[1] * r[0]];
  }
  bodyAngVelW(name) {
    const b = this.bodyId(name), cv = this.data.cvel;
    return [cv[6 * b], cv[6 * b + 1], cv[6 * b + 2]];
  }

  setRobotState({ pos, quat, joints, rootVel = [0, 0, 0, 0, 0, 0], jointVel = null }) {
    const q = this.data.qpos, v = this.data.qvel;
    for (let i = 0; i < 3; i++) q[i] = pos[i];
    for (let i = 0; i < 4; i++) q[3 + i] = quat[i];
    for (let i = 0; i < 6; i++) v[i] = rootVel[i];
    for (let i = 0; i < this.nj; i++) {
      q[this.qadr[i]] = joints[i];
      v[this.vadr[i]] = jointVel ? jointVel[i] : 0;
    }
    this.mj.mj_forward(this.model, this.data);
  }

  // ------------------------------------------------------------------ ball
  ballPos() {
    const a = this.meta.ball_qadr, q = this.data.qpos;
    return [q[a], q[a + 1], q[a + 2]];
  }
  ballVel() {
    const a = this.meta.ball_vadr, v = this.data.qvel;
    return [v[a], v[a + 1], v[a + 2]];
  }
  setBall(pos, vel = [0, 0, 0], angVel = [0, 0, 0]) {
    this.frameHit = false; this.netHit = false;
    const a = this.meta.ball_qadr, b = this.meta.ball_vadr;
    const q = this.data.qpos, v = this.data.qvel;
    q[a] = pos[0]; q[a + 1] = pos[1]; q[a + 2] = pos[2];
    q[a + 3] = 1; q[a + 4] = 0; q[a + 5] = 0; q[a + 6] = 0;
    for (let i = 0; i < 3; i++) { v[b + i] = vel[i]; v[b + 3 + i] = angVel[i]; }
    this.mj.mj_forward(this.model, this.data);
  }
  /** The net (net.js) stops the ball; the frame is part of the MuJoCo model, only noted here. */
  _goalContact(prev) {
    const pos = this.ballPos();
    if (!this.frameHit && onFrame(pos, this.ballR)) this.frameHit = true;
    const c = netContact(prev, pos, this.ballVel(), this.ballR);
    const a = this.meta.ball_qadr, b = this.meta.ball_vadr, q = this.data.qpos, v = this.data.qvel;
    if (c) this.netHit = true;
    if (this.netHit) { const k = netDrag(pos, this.dt); for (const i of [0, 1, 3, 4, 5]) v[b + i] *= k; }
    if (!c) return;
    for (let i = 0; i < 3; i++) { q[a + i] = c.pos[i]; v[b + i] = c.vel[i]; v[b + 3 + i] *= 0.9; }
  }

  reset() {
    this.mj.mj_resetData(this.model, this.data);
    this.frameHit = false; this.netHit = false;
    this.time = 0;
  }
}
