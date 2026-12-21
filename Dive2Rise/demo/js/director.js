// Save -> get up -> walk back -> armed: the state machine that hands the robot between the
// three policies. One `tick()` = one 50 Hz control step:
//   physics (decimation x [actuators, mj_step], mj_forward) -> controller update -> policy -> targets.
//
// States
//   armed    the robot is pinned to the ready pose at home, exactly like the training idle phase
//            (launch_hold_robot): one physics step under the policy action, then re-pinned; the
//            policy's 10-frame history and last_action are warm when the shot comes.
//   save     goalkeeper policy in control from the shot until the robot has settled.
//   getup    motion-matched BONES get-up + bones6 tracker (re-matched after a failed attempt).
//   recover  between get-up attempts: joints go limp-ish (hold current pose) until settled.
//   walk     GoalController -> MM reference -> lafan_walk tracker, back to the home pose.
//   arming   kinematic posture blend (standing -> ready crouch) where the walk stopped, then -> armed.

import { GoalController } from './walk.js';
import { BallFeed, BallTrack, BALL_CFG } from './balllink.js';
import { GOAL } from './field.js';
import { yawOf, wrap, quatZ, quatNormalize } from './math.js';

export const DIRECTOR_CFG = {
  home: [0, 0], homeYaw: 0,
  armedMinS: 0.4,          // history warm-up before a shot is accepted
  saveMaxS: 5.0,           // training episodes are 7 s incl. the idle phase
  settleS: 0.4,            // still for this long = settled
  settleLin: 0.25, settleAng: 1.0,
  postOutcomeMinS: 1.0,    // let the dive finish before judging
  uprightZ: 0.45, uprightGz: -0.85,
  walkMaxS: 45, walkAcceptDist: 0.12, walkAcceptYaw: 0.10, walkAcceptS: 1.0,
  armingS: 1.2,
  kinematicSpeed: 1.0,   // m/s, kinematic move back to the home spot when walk_db is not installed
  recoverS: 1.0,
  ballPark: [5.5, 0.0, 0.11],
  netX: -0.75,             // soft net behind the goal line (visual goal is at x = -0.6)
  // live ball (external sensor): the sim ball follows the measurements / the KF until it is this
  // close to the trunk, then physics takes over (contact with the simulated robot)
  liveSyncDist: 0.8,
  liveHandMinX: 1.0,       // held ball is mirrored into the sim only this far in front of the robot
  liveHandStale: 0.3,      // ... and only while the newest point is fresher than this (s)
  // How the robot waits for the shot:
  //   'pin' = pinned to the ready pose like training's idle phase (sim only);
  //   'pvt' = free, held by a stiff joint PD like the real robot's STAND_PVT (booster_deploy
  //           prepare_state gains); the policy takes over at the release. Experiment for deployment.
  armed: 'pin',
  pvt: {
    pose: 'stand',         // 'stand' = booster prepare_state.joint_pos, 'ready' = goalkeeper default pose
    hist: 'live',          // 'live' = observe while standing (action term = PD target as an action);
                           // 'fill' = history restarts at the release (filled with the first frame)
  },
};

// booster_deploy/booster_deploy/robots/booster.py K1_CFG.prepare_state (STAND_PVT), joint order = ours
export const STAND_PVT = {
  kp: [40, 40, 40, 50, 20, 20, 40, 50, 20, 20, 350, 350, 180, 350, 250, 250, 350, 350, 180, 350, 250, 250],
  kd: [1.5, 1.5, 0.5, 1.5, 0.2, 0.2, 0.5, 1.5, 0.2, 0.2, 7.5, 7.5, 3, 5.5, 5, 5, 7.5, 7.5, 3, 5.5, 5, 5],
  pose: [0, 0, 0, -1.3, 0, 0, 0, 1.3, 0, 0, 0, 0, 0, 0.105, -0.10, 0, 0, 0, 0, 0.105, -0.10, 0],
};

export class Director {
  constructor({ sim, ort, gk, getup, getupTracker, omni, walkTracker, cfg = DIRECTOR_CFG, log = () => {} }) {
    Object.assign(this, { sim, ort, gk, getup, getupTracker, omni, walkTracker, cfg, log });
    this.goalCtl = new GoalController();
    this.pendingShot = null;
    this.stats = { shots: 0, saves: 0, goals: 0, wide: 0, blocked: 0, getups: 0, getupAttempts: 0, getupFails: 0, walks: 0 };
    this.history = [];
    // ball source: 'sim' (shots solved in the page) or 'live' (BallFeed <- LiDAR / UDP / HTTP)
    this.ballMode = 'sim';
    this.feed = new BallFeed();
    this.track = new BallTrack({ ...BALL_CFG });
    this.resetRobot();
  }

  setBallMode(mode) {
    this.ballMode = mode;
    this.pendingShot = null;
    this.feed.clear();
    this.track.reset();
    this.log_(mode === 'live' ? 'ball source: external sensor (live)' : 'ball source: simulated shots');
  }

  // ------------------------------------------------------------------ helpers
  log_(msg) { this.log(`[${this.sim.time.toFixed(2)}s] ${msg}`); }

  setState(s) {
    this.state = s;
    this.stateT = 0;
    this.stillT = 0;
  }

  resetRobot() {
    const s = this.sim;
    this.armPose = null;
    s.reset();
    s.setRobotState({ pos: s.meta.init_root_pos, quat: [1, 0, 0, 0], joints: s.defaultPos });
    s.setBall(this.cfg.ballPark);
    s.setTargets(s.defaultPos);
    this.enterArmed();
  }

  upright() {
    const z = this.sim.est ? this.sim.est.z() : this.sim.rootPos()[2];
    return z > this.cfg.uprightZ && this.sim.projectedGravity()[2] < this.cfg.uprightGz;
  }

  updateStill() {
    const v = this.sim.rootLinVelW(), w = this.sim.rootAngVelB();
    const still = Math.hypot(...v) < this.cfg.settleLin && Math.hypot(...w) < this.cfg.settleAng;
    this.stillT = still ? this.stillT + this.sim.controlDt : 0;
    return this.stillT >= this.cfg.settleS;
  }

  homeError() {
    const p = this.sim.rootPos();
    return {
      dist: Math.hypot(p[0] - this.cfg.home[0], p[1] - this.cfg.home[1]),
      yaw: Math.abs(wrap(yawOf(this.sim.rootQuat()) - this.cfg.homeYaw)),
    };
  }

  // ------------------------------------------------------------------ transitions
  enterArmed() {
    this.sim.setPhysics('goalkeeper');
    if (this.cfg.armed === 'pvt') this.placePvt();
    else this.pinHome();
    this.gk.resetEpisode();
    this.sim.setBall(this.cfg.ballPark);
    this.setState('armed');
  }

  // ------------------------------------------------------------------ STAND_PVT waiting (experiment)
  pvtPose() { return this.cfg.pvt.pose === 'ready' ? Array.from(this.sim.defaultPos) : STAND_PVT.pose; }

  /** Place the robot at home in the PVT pose with the feet on the ground, switch to the PVT gains. */
  placePvt() {
    const s = this.sim, pose = this.pvtPose();
    const footZ = () => Math.min(s.bodyPos('left_foot_link')[2], s.bodyPos('right_foot_link')[2]);
    s.setRobotState({ pos: this.homePos(), quat: this.homeQuat(), joints: s.defaultPos });
    const z0 = footZ();
    s.setRobotState({ pos: this.homePos(), quat: this.homeQuat(), joints: pose });
    const p = this.homePos();
    p[2] += z0 - footZ();
    s.setRobotState({ pos: p, quat: this.homeQuat(), joints: pose });
    if (!this.trainGains) this.trainGains = { kp: Float64Array.from(s.kp), kd: Float64Array.from(s.kd) };
    s.kp.set(STAND_PVT.kp);
    s.kd.set(STAND_PVT.kd);
    s.setTargets(pose);
    this.pvtAction = Float32Array.from(pose, (q, i) => (q - s.defaultPos[i]) / s.actionScale[i]);
  }

  restoreTrainGains() {
    if (!this.trainGains) return;
    this.sim.kp.set(this.trainGains.kp);
    this.sim.kd.set(this.trainGains.kd);
  }

  enterSave(shot) {
    this.sim.setPhysics('goalkeeper');
    const s = this.gk.fire(shot);
    this.stats.shots += 1;
    this.shotRecord = { shot: s, t0: this.sim.time };
    this.lastOutcome = null;
    this.outcomeLogged = false;
    this.log_(`shot -> y=${s.target[1].toFixed(2)} z=${s.target[2].toFixed(2)} flight=${shot.flight.toFixed(2)}s`);
    this.setState('save');
  }

  enterSaveLive() {
    this.sim.setPhysics('goalkeeper');
    const s = this.gk.fireExternal(this.track);
    this.liveRelease = this.track.release; // this flight belongs to the save from now on
    this.stats.shots += 1;
    this.shotRecord = { shot: s, t0: this.sim.time, release: this.track.release };
    this.lastOutcome = null;
    this.outcomeLogged = false;
    const r = this.track.release;
    this.log_(`ball released (live): ${r.nPts} flight pts, ${r.handPts} hand pts dropped, detected ${((this.sim.time - r.t) * 1000).toFixed(0)} ms after the first flight pt, v=(${r.v.map((v) => v.toFixed(1)).join(', ')}) m/s`);
    this.setState('save');
  }

  /** Live mode, every tick: measurements -> track; mirror the ball into the sim; release -> save. */
  liveBall() {
    const sim = this.sim, cfg = this.cfg, tr = this.track, gk = this.gk;
    for (const m of this.feed.drain(sim.time)) tr.add(m.t, m.p);
    // no data for a while (ball out of view / stopped): end the track instead of extrapolating
    if (tr.lastT !== null && sim.time - tr.lastT > tr.cfg.gapReset && !this.feed.q.length) tr.reset();
    for (const ev of tr.drainEvents()) {
      if (ev.type === 'release') {
        if (this.state === 'armed' && this.stateT >= cfg.armedMinS) this.pendingShot = { live: true };
        else if (!(this.state === 'save' && gk.ext === tr)) this.log_(`ball released but the robot is not ready (${this.state}) -> only tracked`);
      } else if (ev.type === 'manoeuvre') this.log_(`ball trajectory broke (NIS ${ev.nis.toFixed(0)}: bounce / still in the hand?) -> re-segmenting`);
    }
    // a release followed by a trajectory break in the same batch leaves no KF to fire from: drop the shot
    if (this.pendingShot && this.pendingShot.live && !(tr.phase === 'flight' && tr.kf.ready)) {
      this.pendingShot = null;
      this.log_('release withdrawn (trajectory broke before the save started) -> waiting for the next release');
    }
    // the sim ball mirrors the real one: held ball kinematically, flying ball = KF state, until it
    // gets close to the robot (then contact physics decides the save)
    const trunk = sim.bodyPos('Trunk');
    const owned = this.state === 'save' && gk.ext === tr;
    // once the save that used this flight is over (or decided), the sim ball is left to physics
    const consumed = tr.release && tr.release === this.liveRelease && (!owned || gk.saveDone || gk.blockFlag);
    if (tr.phase === 'flight' && tr.kf.ready && !consumed) {
      const { mu } = tr.kf.peek(sim.time);
      const d = Math.hypot(mu[0] - trunk[0], mu[1] - trunk[1], mu[2] - trunk[2]);
      const b = sim.ballPos();
      const db = Math.hypot(b[0] - trunk[0], b[1] - trunk[1], b[2] - trunk[2]);
      if (d > cfg.liveSyncDist && db > cfg.liveSyncDist) sim.setBall([mu[0], mu[1], mu[2]], [mu[3], mu[4], mu[5]]);
    } else if (tr.phase === 'search' && !owned) {
      const p = tr.latest();
      if (p && sim.time - p.t < cfg.liveHandStale && p.p[0] > cfg.liveHandMinX) sim.setBall(p.p);
    }
  }

  enterGetup() {
    this.sim.setPhysics('tracker');
    if (this.sim.est && this.state !== 'recover') this.sim.est.reset();
    const m = this.getup.start(this.sim);
    this.stats.getupAttempts += 1;
    this.log_(`get-up attempt ${this.getup.attempts}: ${m.clip} @${m.offset} (cost ${m.cost.toFixed(2)})`);
    this.setState('getup');
  }

  enterWalk() {
    if (!this.omni) {
      // No walk motion database (walk_db, built from LAFAN1, not distributed): skip the walk and
      // blend the robot kinematically back to the home spot during arming.
      this.log_('walk_db not installed: moving back to the home spot kinematically');
      this.enterArming(true);
      return;
    }
    this.sim.setPhysics('tracker');
    this.omni.reset();
    this.goalCtl.reset();
    this.acceptT = 0;
    this.stats.walks += 1;
    const e = this.homeError();
    this.log_(`walk home: ${e.dist.toFixed(2)} m, ${(e.yaw * 180 / Math.PI).toFixed(0)} deg`);
    this.setState('walk');
  }

  // The ready pose is pinned where the walk actually stopped (no sliding onto the exact home
  // spot); the goalkeeper's observations are all trunk-relative, so a few cm do not matter.
  homePos() {
    const p = this.armPose || { x: this.cfg.home[0], y: this.cfg.home[1] };
    return [p.x, p.y, this.sim.meta.init_root_pos[2]];
  }
  homeQuat() { return quatZ(this.armPose ? this.armPose.yaw : this.cfg.homeYaw); }

  /** Re-pin the robot to the ready pose at home with zero velocity (JumpSaveCommand._park). */
  pinHome() {
    this.sim.setRobotState({ pos: this.homePos(), quat: this.homeQuat(), joints: this.sim.defaultPos });
  }

  enterArming(toHome = false) {
    this.sim.setPhysics('goalkeeper');
    const r = this.sim.rootPos();
    this.armPose = toHome ? null : { x: r[0], y: r[1], yaw: yawOf(this.sim.rootQuat()) };
    let quat = this.sim.rootQuat();
    if (quat[0] * this.homeQuat()[0] + quat[3] * this.homeQuat()[3] < 0) quat = quat.map((v) => -v);
    this.armFrom = { pos: this.sim.rootPos(), quat, joints: Array.from(this.sim.jointPos()) };
    const e = this.homeError();
    // without walk_db the robot is blended kinematically onto the home spot: report the error after the
    // blend (0) and how far it was moved; the blend runs at <= kinematicSpeed m/s
    this.armingDur = toHome ? Math.max(this.cfg.armingS, e.dist / this.cfg.kinematicSpeed) : this.cfg.armingS;
    this.lastArrival = toHome ? { dist: 0, yaw: 0, walkS: 0, timeout: false, kinematic: true, moved: e.dist, turned: e.yaw }
      : { ...e, walkS: this.stateT, timeout: this.stateT > this.cfg.walkMaxS };
    this.log_(toHome ? `moving ${(e.dist * 100).toFixed(1)} cm, ${(e.yaw * 180 / Math.PI).toFixed(1)} deg back to the home spot -> arming`
      : `home reached: ${(e.dist * 100).toFixed(1)} cm, ${(e.yaw * 180 / Math.PI).toFixed(1)} deg -> arming`);
    this.setState('arming');
  }

  requestShot(shot) {
    if (this.ballMode === 'sim' && this.state === 'armed' && this.stateT >= this.cfg.armedMinS) {
      this.pendingShot = shot;
      return true;
    }
    return false;
  }

  canShoot() { return this.ballMode === 'sim' && this.state === 'armed' && this.stateT >= this.cfg.armedMinS && !this.pendingShot; }

  // ------------------------------------------------------------------ main step
  async tick() {
    const sim = this.sim, cfg = this.cfg, ort = this.ort;
    sim.controlStep();
    if (sim.est) sim.est.update();
    this.stateT += sim.controlDt;
    // soft net: once behind the goal line the ball loses its speed
    const bp = sim.ballPos();
    if (bp[0] < cfg.netX && Math.abs(bp[1]) < 1.6 && bp[2] < 1.5) sim.dampBall(0.85);
    if (this.ballMode === 'live') this.liveBall();

    switch (this.state) {
      case 'armed': {
        if (cfg.armed === 'pvt') {
          const gk = this.gk;
          if (this.pendingShot) {
            // release: the policy takes over from wherever the PVT stance is
            const shot = this.pendingShot;
            this.pendingShot = null;
            this.fireState = { z: sim.rootPos()[2], gz: sim.projectedGravity()[2], gyro: Math.hypot(...sim.rootAngVelB()) };
            this.restoreTrainGains();
            if (cfg.pvt.hist === 'fill') gk.histInit = false;
            if (shot.live) this.enterSaveLive();
            else this.enterSave(shot);
            gk.updateCommand();
            gk.observe();
            await gk.act(ort);
          } else {
            gk.updateCommand();
            gk.lastAction.set(this.pvtAction);
            gk.observe();
            sim.setTargets(this.pvtPose());
            if (!this.upright()) { this.log_('fell while waiting in STAND_PVT'); this.stats.pvtFalls = (this.stats.pvtFalls || 0) + 1; this.restoreTrainGains(); this.enterGetup(); }
          }
          break;
        }
        if (this.pendingShot) {
          // Fire inside this command update (JumpSaveCommand._fire): no re-pin, the robot is
          // released from where this step's physics left it.
          const shot = this.pendingShot;
          this.pendingShot = null;
          if (shot.live) this.enterSaveLive();
          else this.enterSave(shot);
          this.gk.updateCommand();
          this.gk.observe();
        } else {
          // Idle (launch_hold_robot): read gyro/gravity of the moved robot, re-pin, then observe.
          const pinned = { gyro: sim.rootAngVelB(), grav: sim.projectedGravity() };
          this.pinHome();
          this.gk.updateCommand();
          this.gk.observe(pinned);
        }
        await this.gk.act(ort);
        break;
      }
      case 'save': {
        this.gk.updateCommand();
        // live: there is no aimed target; record the KF's predicted crossing until the outcome
        if (this.gk.ext && !this.gk.saveDone && this.gk.kfReady) this.shotRecord.shot.target = this.gk.kfPlane.slice();
        this.gk.observe();
        await this.gk.act(ort);
        if (this.gk.outcome && !this.outcomeLogged) {
          // 'save' = the training success criterion (ball stopped/deflected within 0.38 m of the
          // trunk or a hand). Otherwise watch where the ball goes: into the goal, wide, or kept
          // out by another body part (legs, head).
          let o = this.gk.outcome === 'save' ? 'save' : null;
          const since = (this.gk.episodeStep - this.gk.saveStep) * sim.controlDt;
          if (!o) {
            const b = sim.ballPos();
            if (b[0] < GOAL.x) o = Math.abs(b[1]) < GOAL.halfWidth && b[2] < GOAL.height ? 'goal' : 'wide';
            else if (since > 1.5) o = 'blocked';
          }
          if (o) {
            this.outcomeLogged = true;
            this.stats[{ save: 'saves', goal: 'goals', wide: 'wide', blocked: 'blocked' }[o]] += 1;
            this.shotRecord.outcome = o;
            this.lastOutcome = o;
            this.log_({ save: 'SAVED', goal: 'GOAL conceded', wide: 'shot went wide', blocked: 'kept out by the body' }[o]);
          }
        }
        const still = this.updateStill();
        const afterOutcome = this.gk.outcome ? (this.gk.episodeStep - this.gk.saveStep) * sim.controlDt : 0;
        if ((this.outcomeLogged && afterOutcome >= cfg.postOutcomeMinS && still) || this.stateT > cfg.saveMaxS) {
          if (!this.outcomeLogged) { this.stats.blocked += 1; this.shotRecord.outcome = 'blocked'; this.lastOutcome = 'blocked'; }
          this.outcomeLogged = false;
          sim.setBall(cfg.ballPark); // clear the ball away before getting up
          this.shotRecord.fell = !this.upright();
          this.history.push(this.shotRecord);
          this.getup.reset();
          if (this.upright()) this.enterWalk();
          else this.enterGetup();
          await this.actCurrent();
        }
        break;
      }
      case 'getup': {
        const st = this.getup.update(sim);
        if (sim.est) sim.est.track();
        await this.getupTracker.act(ort);
        if (st === 'done') {
          this.stats.getups += 1;
          this.log_(`stood up (${this.getup.attempts} attempt${this.getup.attempts > 1 ? 's' : ''})`);
          this.enterWalk();
          await this.actCurrent(false);
        } else if (st === 'failed') {
          this.stats.getupFails += 1;
          this.log_(`get-up attempt ${this.getup.attempts} failed`);
          this.holdPose = sim.jointPos();
          sim.setTargets(this.holdPose);
          this.setState('recover');
        }
        break;
      }
      case 'recover': {
        const still = this.updateStill();
        if ((still && this.stateT > cfg.recoverS) || this.stateT > 4) {
          if (this.upright()) { this.enterWalk(); await this.actCurrent(); }
          else if (this.getup.attempts >= this.getup.cfg.max_attempts) {
            this.log_('giving up: robot stays down (press Reset)');
            this.setState('down');
          } else { this.enterGetup(); await this.actCurrent(); }
        }
        break;
      }
      case 'walk': {
        await this.walkStep();
        break;
      }
      case 'arming': {
        // Kinematic blend from where the walk stopped into the pinned ready pose at home (the
        // goalkeeper was trained from exactly that state; PD alone cannot hold the crouch).
        const a = Math.min(this.stateT / (this.armingDur || cfg.armingS), 1);
        const w = a * a * (3 - 2 * a);
        const f = this.armFrom;
        const pos = [0, 1, 2].map((i) => (1 - w) * f.pos[i] + w * this.homePos()[i]);
        const quat = quatNormalize(f.quat.map((v, i) => (1 - w) * v + w * this.homeQuat()[i]));
        const joints = f.joints.map((v, i) => (1 - w) * v + w * sim.defaultPos[i]);
        sim.setRobotState({ pos, quat, joints });
        sim.setTargets(joints);
        if (a >= 1) this.enterArmed();
        break;
      }
      case 'down': break;
      default: throw new Error(this.state);
    }
  }

  async walkStep() {
    const sim = this.sim, cfg = this.cfg;
    if (sim.rootPos()[2] < 0.3) {
      this.log_('fell while walking -> get up');
      this.getup.reset();
      this.enterGetup();
      await this.actCurrent();
      return;
    }
    if (this.omni.k % 5 === 0 || this.stateT < 1e-9) {
      const p = sim.rootPos();
      const { cmd } = this.goalCtl.command([p[0], p[1]], yawOf(sim.rootQuat()), cfg.home, cfg.homeYaw);
      this.omni.cmd = cmd;
    }
    this.omni.update(sim);
    await this.walkTracker.act(this.ort);
    const e = this.homeError();
    const close = e.dist < cfg.walkAcceptDist && e.yaw < cfg.walkAcceptYaw;
    this.acceptT = (close || this.goalCtl.arrived) ? this.acceptT + sim.controlDt : 0;
    if (this.acceptT >= cfg.walkAcceptS || this.stateT > cfg.walkMaxS) this.enterArming();
  }

  /** First action of a freshly entered state, from the current state (same tick). */
  async actCurrent(advance = false) {
    if (this.state === 'getup') {
      this.getup.update(this.sim, advance);
      await this.getupTracker.act(this.ort);
    } else if (this.state === 'walk') {
      const p = this.sim.rootPos();
      this.omni.cmd = this.goalCtl.command([p[0], p[1]], yawOf(this.sim.rootQuat()), this.cfg.home, this.cfg.homeYaw).cmd;
      this.omni.update(this.sim);
      await this.walkTracker.act(this.ort);
    }
  }
}
