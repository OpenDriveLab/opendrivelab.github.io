// Unitree G1 free-kick (RoboNaldo) in its own MuJoCo world: JS port of RoboNaldo_Deploy
// policy/robonaldo/FreeKick.py (sim mode) + deploy_mujoco.py's loop. One tick = 50 Hz:
//   sense -> FreeKick.run() -> 10 x [PD torque clipped to tau_limit, mj_step(2 ms)].
// Stand-alone world (g1_scene.mjb, test/g1_parity.mjs) or attached to the goalkeeper world (duel_scene.mjb):
// meta.q0 / v0 / u0 are the robot's first qpos / qvel / ctrl; in the second case duel.js runs the physics.
import { quatToMat, matTVec, matVec, quatMul, quatConj, quatNormalize, quatZ, yawOf } from './math.js';

const H = 5, NJ = 29;
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const clip8 = (v) => v.map((x) => Math.min(Math.max(x, -8), 8));

export class G1Kicker {
  constructor(mj, ort, model, session, meta, { motionStart = 0, data = null } = {}) {
    Object.assign(this, { mj, ort, model, session, meta });
    this.data = data || new mj.MjData(model);
    this.shared = !!data;
    this.q0 = meta.q0 || 0; this.v0 = meta.v0 || 0; this.u0 = meta.u0 || 0;
    this.dt = 0.02;
    this.nMotion = meta.motion.joint_pos.length;
    this.frame0 = Math.round(motionStart / this.dt); // FreeKick's motion_start_s option
    const n = NJ;
    this.m2i = meta.mj_to_isaac;
    this.i2m = new Array(n); this.m2i.forEach((i, m) => { this.i2m[i] = m; });
    this.targetQ = Float64Array.from(meta.default_q);
    this.reset({ ball: [1.4, 0, 0.115] });
  }

  get spec() { return this.meta.motion; }

  /** Stand on the reference's first frame at (x, y, yaw); put the ball down. ball / target: world frame. */
  reset({ ball, target = [5, 0, 0.115], pose = [0, 0, 0] }) {
    const d = this.data, M = this.spec, f = this.frame0;
    if (!this.shared) this.mj.mj_resetData(this.model, d);
    const q0 = M.root_quat[f];
    const q = quatMul(quatZ(pose[2] - yawOf(q0)), q0);
    this.pose0 = [pose[0], pose[1], M.root_pos[f][2], ...q, ...this.m2i.map((i) => M.joint_pos[f][i])];
    this.ballSpot = ball.slice();
    this.targetQ.set(this.pose0.slice(7));
    this.pin();
    this.target = target.slice();
    this.ballObs = ball.slice();
    this.n = 0;             // control steps since the policy was entered
    this.lastAction = new Float32Array(NJ);
    this.hist = { w: [], q: [], qd: [], a: [], b: [], t: [] };
    for (const [k, w] of Object.entries({ w: 3, q: NJ, qd: NJ, a: NJ, b: 3, t: 3 })) for (let i = 0; i < H; i++) this.hist[k].push(new Array(w).fill(0));
    // FreeKick.enter(): yaw alignment and the anchor origin
    const tq = this.torsoQuat(), rel = quatMul(tq, quatConj(M.anchor_quat[f]));
    this.q0w = quatZ(yawOf(rel));
    this.R0w = quatToMat(this.q0w);
    this.refOrigin = matVec(this.R0w, M.anchor_pos[f]);
    this.entryTorso = this.torsoPos();
    this.entryQ = this.pose0.slice(7);
  }

  /** Put robot and ball (back) on their start state. */
  pin() {
    const d = this.data, b = this.meta.ball_qadr;
    d.qpos.set(this.pose0, this.q0);
    d.qpos.set([...this.ballSpot, 1, 0, 0, 0], b);
    for (let i = 0; i < 6 + NJ; i++) d.qvel[this.v0 + i] = 0;
    for (let i = 0; i < 6; i++) d.qvel[this.meta.ball_vadr + i] = 0;
    this.mj.mj_forward(this.model, d);
  }

  v3(a, i) { return [a[3 * i], a[3 * i + 1], a[3 * i + 2]]; }
  torsoPos() { return this.v3(this.data.xpos, this.meta.torso_body); }
  torsoQuat() { const x = this.data.xquat, b = 4 * this.meta.torso_body; return [x[b], x[b + 1], x[b + 2], x[b + 3]]; }
  rootPos() { return Array.from(this.data.qpos.subarray(this.q0, this.q0 + 3)); }
  rootQuat() { return Array.from(this.data.qpos.subarray(this.q0 + 3, this.q0 + 7)); }
  ballPos() { const a = this.meta.ball_qadr; return Array.from(this.data.qpos.subarray(a, a + 3)); }
  ballVel() { const a = this.meta.ball_vadr; return Array.from(this.data.qvel.subarray(a, a + 6)); } // lin (world), ang (body)
  ballQuat() { const a = this.meta.ball_qadr + 3; return Array.from(this.data.qpos.subarray(a, a + 4)); }
  fallen() { return this.data.qpos[this.q0 + 2] < 0.5; }
  motionTime() { return Math.min(this.frame0 + Math.max(this.n - this.meta.warmup, 0), this.nMotion - 1) * this.dt; }

  buildObs() {
    const d = this.data, M = this.spec;
    const t = Math.min(this.frame0 + Math.max(this.n - this.meta.warmup, 0), this.nMotion - 1);
    const tq = this.torsoQuat(), Rt = quatToMat(tq), tp = this.torsoPos();
    const anchorDisp = sub(matVec(this.R0w, M.anchor_pos[t]), this.refOrigin);
    const anchorB = matTVec(Rt, sub(anchorDisp, sub(tp, this.entryTorso)));
    const rel = quatNormalize(quatMul(quatConj(tq), quatMul(this.q0w, M.anchor_quat[t])));
    const Rr = quatToMat(rel);
    const Rp = quatToMat(this.rootQuat()), pp = this.rootPos();
    const push = (k, v) => { this.hist[k].push(v); this.hist[k].shift(); };
    push('w', Array.from(d.qvel.subarray(this.v0 + 3, this.v0 + 6)));
    const q = new Array(NJ), qd = new Array(NJ);
    for (let i = 0; i < NJ; i++) { const m = this.i2m[i]; q[i] = d.qpos[this.q0 + 7 + m] - this.meta.default_q[m]; qd[i] = d.qvel[this.v0 + 6 + m]; }
    push('q', q); push('qd', qd);
    push('a', Array.from(this.lastAction));
    push('b', clip8(matTVec(Rp, sub(this.ballObs, pp))));
    push('t', clip8(matTVec(Rp, sub(this.target, pp))));
    const h = this.hist;
    return Float32Array.from([...M.joint_pos[t], ...M.joint_vel[t], ...anchorB,
      Rr[0], Rr[1], Rr[3], Rr[4], Rr[6], Rr[7],
      ...h.w.flat(), ...h.q.flat(), ...h.qd.flat(), ...h.a.flat(), ...h.b.flat(), ...h.t.flat()]);
  }

  async policy() {
    const meta = this.meta;
    if (this.n % meta.ball_every === 0) this.ballObs = this.v3(this.data.xpos, meta.ball_body); // 10 Hz ball sensor (xpos, as deploy_mujoco.py)
    if (this.n < meta.warmup) { // blend into the first reference pose
      const a = (this.n + 1) / meta.warmup, f = this.spec.joint_pos[this.frame0];
      for (let m = 0; m < NJ; m++) this.targetQ[m] = (1 - a) * this.entryQ[m] + a * f[this.m2i[m]];
      return;
    }
    const obs = (this.obs = this.buildObs());
    const out = await this.session.run({ obs: new this.ort.Tensor('float32', obs, [1, obs.length]) });
    const a = out.actions.data;
    for (let i = 0; i < NJ; i++) this.lastAction[i] = Math.min(Math.max(a[i], meta.clip_lo[i]), meta.clip_hi[i]);
    for (let m = 0; m < NJ; m++) this.targetQ[m] = meta.default_q[m] + meta.action_scale[m] * this.lastAction[this.m2i[m]];
  }

  applyTorques() {
    const { qpos, qvel, ctrl } = this.data, { meta, q0, v0, u0 } = this;
    for (let m = 0; m < NJ; m++) {
      const tau = (this.targetQ[m] - qpos[q0 + 7 + m]) * meta.kps[m] - qvel[v0 + 6 + m] * meta.kds[m];
      ctrl[u0 + m] = Math.min(Math.max(tau, -meta.tau[m]), meta.tau[m]);
    }
  }

  physics() { for (let k = 0; k < this.meta.decimation; k++) { this.applyTorques(); this.mj.mj_step(this.model, this.data); } }

  async tick() { await this.policy(); this.physics(); this.n += 1; }
}

const session = async (ort, loadBytes) => ort.InferenceSession.create(new Uint8Array(await loadBytes('assets/g1_kick.onnx')), { executionProviders: ['wasm'] });
const json = async (loadBytes, p) => JSON.parse(new TextDecoder().decode(await loadBytes(p)));

/** The G1 alone in the official scene. */
export async function loadG1(mj, ort, loadBytes, opts) {
  const meta = await json(loadBytes, 'assets/g1.json');
  mj.FS.writeFile('/g1_scene.mjb', new Uint8Array(await loadBytes('assets/g1_scene.mjb')));
  const model = mj.MjModel.from_binary_path('/g1_scene.mjb', new mj.MjVFS());
  mj.FS.unlink('/g1_scene.mjb');
  return new G1Kicker(mj, ort, model, await session(ort, loadBytes), meta, opts);
}

/** The G1 inside the duel world `sim` (K1Sim on duel_scene.mjb): both robots' torques, one mj_step. */
export async function attachG1(sim, ort, loadBytes) {
  const g1 = new G1Kicker(sim.mj, ort, sim.model, await session(ort, loadBytes), await json(loadBytes, 'assets/duel_g1.json'), { data: sim.data });
  const own = sim._applyTorques.bind(sim);
  sim._applyTorques = () => { own(); g1.applyTorques(); };
  return g1;
}
