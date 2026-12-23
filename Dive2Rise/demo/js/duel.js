// G1 (RoboNaldo free kick) vs K1 (goalkeeper) in one MuJoCo world (tools/g1/build_duel_scene.py):
// one ground, one ball (the goalkeeper's), each robot with its own foot-ground friction. 2 ms steps.
// K1 is at the origin facing +x; the ball spot is `dist` in front of it and the G1 behind the ball, facing it.
import { SHOT_CFG, BOUNCE } from './goalkeeper.js';
import { GOAL, TRAINED, inEffective } from './field.js';

export const DUEL_CFG = {
  dist: 8,                 // ball spot -> K1 (m)
  kind: 'any',             // 'air' = crosses the goal in the air (what K1 was trained on), 'ground' = rolls / bounces first, 'any' = both
  motionStart: 2.5,        // skip the reference's first 2.5 s (standing still)
  spotY: 1.0,              // the ball spot may be up to this far off the centre line
};
export const PENALTY = 5.4;  // the pitch's penalty spot: 6.0 m from the goal line, 5.4 m from K1
/** Where a whole ball fits into the goal mouth (ball radius 0.11 m). */
export const MOUTH = { y: [-GOAL.halfWidth + 0.11, GOAL.halfWidth - 0.11], z: [0.11, GOAL.height - 0.11] };
export const MAX_FLIGHT = 2.0;

/** Asset loader for buildApp: the goalkeeper app on the duel world. */
export const duelAssets = (loadBytes) => (p) => loadBytes({ 'assets/k1_scene.mjb': 'assets/duel_scene.mjb', 'assets/meta.json': 'assets/duel_meta.json' }[p] || p);

/** Ball has left the foot: fast, and no horizontal push over the last control step (v, pv: along the kick, sideways). */
export const released = (v, pv) => !!pv && v[0] > 2 && Math.hypot(v[0] - pv[0], v[1] - pv[1]) < 0.3;

/**
 * Where a library kick crosses the save plane with the ball spot at (dist, 0), from its recorded ball path
 * (path: [forward, left, up] from the spot every k.dt s after release; tb: first ground contact).
 */
export function crossing(k, dist, planeX = SHOT_CFG.catch_x) {
  const X = dist - planeX, P = k.path;
  for (let i = 1; i < P.length; i++) {
    if (P[i][0] < X) continue;
    const a = (X - P[i - 1][0]) / (P[i][0] - P[i - 1][0]), t = (i - 1 + a) * k.dt;
    return { t, y: -(P[i - 1][1] + a * (P[i][1] - P[i - 1][1])), z: P[i - 1][2] + a * (P[i][2] - P[i - 1][2]), kind: k.tb !== null && k.tb < t ? 'ground' : 'air' };
  }
  return null; // stops short
}

export class Duel {
  constructor({ g1, director, bank, cfg = {} }) {
    this.g1 = g1; this.d = director; this.sim = director.sim; this.gk = director.gk;
    this.cfg = { ...DUEL_CFG, ...cfg };
    this.d.cfg = { ...this.d.cfg, ballPark: [-40, 30, 0.11] }; // the ball is taken off the pitch after each save
    this.gk.cfg = { ...this.gk.cfg, bounce: BOUNCE }; // G1's low kicks touch the ground before the goal
    this.d.enterSave = (shot) => this._enterSave(shot);
    this.bank = bank;
    this.missed = 0;
    this.kick = this.pick({});
    this.reset();
  }

  /** Kicks of the chosen kind that reach the goal at the current distance; `z`: height range of the airborne ones. */
  candidates([z0, z1] = TRAINED.z) {
    const { dist, kind } = this.cfg;
    return this.bank.map((k) => ({ k, c: crossing(k, dist) })).filter(({ c }) => c && c.t < MAX_FLIGHT && c.z <= z1
      && (kind === 'any' || c.kind === kind) && (c.kind === 'ground' || c.z >= z0));
  }

  /** Choose a library kick + ball-spot offset for a target (y, z) on the save plane; none given = random. */
  pick({ y = null, z = null, rng = Math, effective = true } = {}) {
    const cand = this.candidates(y === null ? TRAINED.z : MOUTH.z); // a chosen target may be anywhere in the goal
    if (!cand.length) return null;
    const S = this.cfg.spotY, u = () => (rng.uniform ? rng.uniform() : rng.random());
    if (y === null) {
      const kinds = ['air', 'ground'].map((v) => cand.filter(({ c }) => c.kind === v)).filter((l) => l.length); // both equally often
      for (let i = 0; i < 500; i++) {
        const list = kinds[Math.floor(u() * kinds.length)], { k, c } = list[Math.floor(u() * list.length)], spotY = (2 * u() - 1) * S, yy = spotY + c.y;
        if (effective ? inEffective(yy, Math.max(c.z, 0.25)) : Math.abs(yy) <= TRAINED.y[1]) return { ...k, spotY, cross: { ...c, y: yy } };
      }
      return null;
    }
    let best = null, bd = Infinity;
    for (const { k, c } of cand) {
      const spotY = Math.min(Math.max(y - c.y, -S), S);
      const d = (spotY + c.y - y) ** 2 + (c.z - z) ** 2 + 1e-3 * spotY * spotY;
      if (d < bd) { bd = d; best = { ...k, spotY, cross: { ...c, y: spotY + c.y } }; }
    }
    return best;
  }

  /** Both robots back to their start. */
  reset() {
    this.d.pendingShot = null;
    this.d.resetRobot(); // resets the whole world
    this.setKick(this.kick);
  }

  /** Put G1 and the ball down for this kick. */
  setKick(kick) {
    if (!kick) return false;
    this.kick = kick;
    const { g1, cfg } = this, [bx, by, bz] = kick.ball;
    this.origin = [cfg.dist + bx, kick.spotY + by];
    g1.frame0 = Math.round(cfg.motionStart / g1.dt);
    g1.reset({ ball: this.toPitch([bx, by, bz - 0.005]), target: this.toPitch(kick.target), pose: [...this.origin, Math.PI] }); // ball radius 0.11, official 0.115
    this.phase = 'ready';   // ready -> kick -> done (follow-through) -> ready
    this.prevV = null;
    return true;
  }

  /** G1 start frame (x forward) -> pitch: half a turn. */
  toPitch(p) { return [this.origin[0] - p[0], this.origin[1] - p[1], p[2]]; }

  canKick() { return this.phase === 'ready' && this.d.canShoot(); }
  start() { if (!this.canKick()) return false; this.phase = 'kick'; this.tKick = 0; return true; }

  _enterSave(shot) { // Director.enterSave for a ball that is already flying
    const { d, gk, sim } = this, p = sim.ballPos(), v = sim.ballVel(), c = shot.cross;
    sim.setPhysics('goalkeeper');
    gk.shot = { start: p, vel: v, target: [SHOT_CFG.catch_x, c.y, c.z], flight: c.t };
    gk.initialVel = v.slice();
    gk.ext = null;
    gk.launched = true; gk.firedNow = true; gk.launchStep = gk.episodeStep;
    gk.blockFlag = false; gk.saveDone = false; gk.outcome = null; gk.measHist = [];
    gk._initTracker(p, c.t);
    d.stats.shots += 1;
    d.shotRecord = { shot: gk.shot, t0: sim.time };
    d.lastOutcome = null; d.outcomeLogged = false;
    this.lastKick = { speed: Math.hypot(...v), cross: c };
    d.log_(`G1 kick: ${this.lastKick.speed.toFixed(1)} m/s from ${p[0].toFixed(1)} m -> y=${c.y.toFixed(2)} z=${c.z.toFixed(2)} in ${c.t.toFixed(2)} s (${c.kind})`);
    d.setState('save');
  }

  async tick() {
    const { g1, d, sim } = this, active = this.phase !== 'ready';
    if (active) await g1.policy();
    await d.tick(); // the one physics step of the world (both robots' torques, see attachG1)
    if (!active) { g1.pin(); return; } // waiting: G1 and ball held on their start state, like the armed K1
    g1.n += 1;
    this.tKick += g1.dt;
    if (this.phase !== 'kick') return;
    const w = sim.ballVel(), v = [-w[0], -w[1]];
    if (released(v, this.prevV)) { d.pendingShot = { cross: this.kick.cross }; this.phase = 'done'; } // K1 reacts from the next step
    else if (this.tKick > 5) { d.log_('G1 missed the ball'); this.missed += 1; this.phase = 'done'; }
    this.prevV = v;
  }

  /** K1 finished its cycle: a new kick may be set up. */
  idle() { return this.phase === 'done' && (this.d.state === 'arming' || this.d.state === 'armed') && !this.d.pendingShot; }
}
