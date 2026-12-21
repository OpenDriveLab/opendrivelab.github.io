// SuperMimic tracker (official MultiEncoderAE, actor_obs = rep_state, history 1).
// Input assembly = supermimic.representations (gencoord): see tools/export_policies.py.
//   rep_state = [z, g_b(3), v_b(3), w_b(3), q_j(22) absolute, v_j(22)]   (root = Trunk)
//   content   = 10 reference frames (stride 5 = 0.1 s), each [joint_pos(22), joint_vel(22)]
//   target_quat = the same 10 frames' reference root orientation (anchored in yaw by the caller)
// The relative-orientation goal (rot6d of q_root^-1 q_target) is computed inside the ONNX graph.

import { matTVec } from './math.js';

export const GOAL_N = 10;
export const GOAL_STRIDE = 5;

export class Tracker {
  constructor(sim, session, name, est = null) {
    this.sim = sim;
    this.est = est;  // StateEstimator for z / linear velocity (null = simulator truth)
    this.session = session;
    this.name = name;
    this.rep = new Float32Array(54);
    this.content = new Float32Array(GOAL_N * 44);
    this.rootQuat = new Float32Array(4);
    this.targetQuat = new Float32Array(GOAL_N * 4);
    this.lastAction = new Float32Array(22);
  }

  repState() {
    const s = this.sim;
    const R = s.rootMat();
    const g = matTVec(R, [0, 0, -1]);
    const v = matTVec(R, this.est ? this.est.vW() : s.rootLinVelW());
    const w = s.rootAngVelB();
    const q = s.jointPos(), qd = s.jointVel();
    const r = this.rep;
    r[0] = this.est ? this.est.z() : s.rootPos()[2];
    r.set(g, 1); r.set(v, 4); r.set(w, 7);
    for (let i = 0; i < 22; i++) { r[10 + i] = q[i]; r[32 + i] = qd[i]; }
    return r;
  }

  /**
   * frames: GOAL_N frame indices into `db` (already clamped to the clip end);
   * quatAt(k) -> reference root quaternion of window slot k (yaw-anchored by the caller).
   */
  setGoal(jointPos, jointVel, frames, quatAt) {
    for (let k = 0; k < GOAL_N; k++) {
      const f = frames[k];
      const o = k * 44;
      for (let j = 0; j < 22; j++) {
        this.content[o + j] = jointPos[f * 22 + j];
        this.content[o + 22 + j] = jointVel[f * 22 + j];
      }
      this.targetQuat.set(quatAt(k), k * 4);
    }
  }

  async act(ort) {
    this.repState();
    this.rootQuat.set(this.sim.rootQuat());
    const out = await this.session.run({
      rep_state: new ort.Tensor('float32', this.rep, [1, 54]),
      content: new ort.Tensor('float32', this.content, [1, GOAL_N * 44]),
      root_quat: new ort.Tensor('float32', this.rootQuat, [1, 4]),
      target_quat: new ort.Tensor('float32', this.targetQuat, [1, GOAL_N, 4]),
    }, ['action']);   // a packed walk.onnx also has the walkdb_* outputs: never fetch them per step
    const a = out.action.data;
    this.lastAction.set(a);
    this.sim.setTargetsFromAction(a);
    return a;
  }
}
