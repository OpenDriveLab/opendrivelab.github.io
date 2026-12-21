// LiDAR calibration + ball trajectory recording (live mode only).
//
// Calibration model (owned by tools/jt128/jt128_web_ball_node.py, saved on the LiDAR host in
// ~/.config/k1_jt128/calib.json):
//   levelled Trunk  b = R(level_rpy) p_lidar            floor normal = +z_b (from the floor fit)
//   field           f = Rz(-yaw) (b - [home_x_b, home_y_b, -lidar_height])
// Every ball message carries "b" (levelled Trunk), so captures here are averaged in b and stay valid
// when home / yaw change; only a new floor fit (new level_rpy) invalidates them.
//
// Steps on the page:
//   1 floor   node fits the floor plane -> LiDAR height + tilt (level_rpy)
//   2 goal    virtual (default): goal-line centre (x, y in b) + heading typed / nudged on the page,
//             training size; for a LiDAR mounted on a post, whose view of the ball near the goal is
//             poor, the goal can be moved forward. Or measured: ball on the ground against the inside
//             of the left / right post (centred on the goal line), optionally held against the
//             crossbar -> goal line, centre, normal, width, height
//   3 home    home position: goal centre + d along the goal normal (training: d = 0.6 m) or the ball
//             on the home spot; heading: goal normal, or a second ball point on the centre line
//   4 check   home confirmation: the page shows the home ring; done only once the ball sits inside
//             the tolerance for 2 s (>= 70 % of frames detected, no gap > 0.3 s, sigma <= 1.5 cm, on
//             the ground). Optionally snaps the origin to the ball's measured position (the robot is
//             then carried onto the ball spot: the origin is where the LiDAR sees that ball).
//   5 robot   3 retro-reflective markers on the robot: the node clusters small bright blobs near
//             home; "save template" stores them with the robot standing exactly at home, later
//             captures are matched to the template (2-D Kabsch) -> robot pose error at home.
// Recording: tools/serve.mjs writes every relayed ball message to web_demo/recordings/*.jsonl while
// on; the page adds its log lines as events. Recordings can be downloaded or replayed in the page.

import * as THREE from 'three';
import { GOAL } from './field.js';

const $ = (id) => document.getElementById(id);
const v3 = (p) => new THREE.Vector3(p[0], p[2], -p[1]); // MuJoCo -> three
const DEG = 180 / Math.PI;
const f2 = (v, n = 2) => (Number.isFinite(v) ? v.toFixed(n) : '–');
const post = (url, body) => fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body || {}) })
  .then((r) => r.json());

// ------------------------------------------------------------------ frame math
export function bToF(c, b) {
  const dx = b[0] - c.home_x_b, dy = b[1] - c.home_y_b;
  const co = Math.cos(c.yaw), si = Math.sin(c.yaw);
  return [co * dx + si * dy, -si * dx + co * dy, b[2] + c.lidar_height];
}
function fToB(c, f) {
  const co = Math.cos(c.yaw), si = Math.sin(c.yaw);
  return [c.home_x_b + co * f[0] - si * f[1], c.home_y_b + si * f[0] + co * f[1], f[2] - c.lidar_height];
}
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

/** 2-D rigid fit M ≈ R(th) T + t over xy; returns {th, t, rms, rmsZ}. */
// Acceptance gates of a 3-marker robot fit (same values as tools/jt128/robot_pose.py RobotPoseTracker).
const ROBOT_FIT = { maxRms: 0.03, maxRmsZ: 0.05, yawMax: (60 * Math.PI) / 180 };

function kabsch2(T, M) {
  const n = T.length;
  const ct = [0, 0], cm = [0, 0];
  for (let i = 0; i < n; i++) { ct[0] += T[i][0] / n; ct[1] += T[i][1] / n; cm[0] += M[i][0] / n; cm[1] += M[i][1] / n; }
  let sxx = 0, sxy = 0;
  for (let i = 0; i < n; i++) {
    const tx = T[i][0] - ct[0], ty = T[i][1] - ct[1], mx = M[i][0] - cm[0], my = M[i][1] - cm[1];
    sxx += tx * mx + ty * my; sxy += tx * my - ty * mx;
  }
  const th = Math.atan2(sxy, sxx), co = Math.cos(th), si = Math.sin(th);
  const t = [cm[0] - (co * ct[0] - si * ct[1]), cm[1] - (si * ct[0] + co * ct[1])];
  let e = 0, ez = 0, maxRes = 0;
  for (let i = 0; i < n; i++) {
    const px = co * T[i][0] - si * T[i][1] + t[0], py = si * T[i][0] + co * T[i][1] + t[1];
    const r2 = (px - M[i][0]) ** 2 + (py - M[i][1]) ** 2;
    e += r2; maxRes = Math.max(maxRes, Math.sqrt(r2));
    ez += (T[i][2] - M[i][2]) ** 2;
  }
  return { th, t, rms: Math.sqrt(e / n), rmsZ: Math.sqrt(ez / n), maxRes };
}
function* perms(a) {
  if (a.length <= 1) { yield a; return; }
  for (let i = 0; i < a.length; i++) for (const p of perms([...a.slice(0, i), ...a.slice(i + 1)])) yield [a[i], ...p];
}
function* combos(a, k, s = 0, cur = []) {
  if (cur.length === k) { yield cur; return; }
  for (let i = s; i < a.length; i++) yield* combos(a, k, i + 1, [...cur, a[i]]);
}

// ------------------------------------------------------------------ main object
export class LiveTools {
  constructor({ director, sim, renderer, log }) {
    Object.assign(this, { director, sim, renderer, log });
    this.calib = null;          // node calibration (with its extras)
    this.nodeInfo = {};
    this.lastBall = null;       // {b, p, n, at}
    this.capture = null;        // running capture {key, until, pts}
    this.caps = {};             // key -> {b, std, n, level}
    this.floorRes = null;
    this.markerRes = null;      // last marker capture (node reply)
    this.robotFit = null;
    this.proposal = null;
    this.jobs = {};             // id -> progress text
    this.rec = { on: false };
    this.replay = null;
    this.calibOpen = false;
    this.hc = null;             // home confirmation {on, pts, held, ...}
    this._virtInit = false;     // virtual-goal inputs filled from the node calibration once
    this._buildOverlay();
    this._bindUi();
    this.cmd('get');
    this.refreshRecList();
    fetch('rec/status').then((r) => r.json()).then((s) => this.onRec(s)).catch(() => {});
  }

  // ---------------------------------------------------------------- node I/O
  cmd(cmd, extra = {}) {
    const id = `${cmd}-${Date.now().toString(36)}`;
    post('calib/cmd', { cmd, id, ...extra }).then((r) => { if (!r.ok) this.status(`command ${cmd} failed: ${r.error}`); })
      .catch((e) => this.status(`command ${cmd} failed: ${e.message}`));
    return id;
  }
  status(t) { $('calmsg').textContent = t; }

  /** Non-ball SSE message (has "type"). */
  onMessage(m) {
    if (m.type === 'calib') {
      const oldLevel = this.calib && JSON.stringify(this.calib.level_rpy);
      this.calib = m.calib;
      this.nodeInfo = { ws: m.workspace_x_min, thr: m.reflectivity_threshold, r: m.ball_radius };
      if (!this._virtInit) {
        this._virtInit = true;
        const sg = m.calib.goal;
        $('cgmode').value = sg && sg.postL_b && !sg.virtual ? 'measured' : 'virtual';
        if (sg && sg.virtual && sg.centre_b) this.setVirtual(sg.centre_b[0], sg.centre_b[1], sg.yaw);
        else this.virtualFromCalib();
      }
      if (oldLevel && oldLevel !== JSON.stringify(m.calib.level_rpy)) {
        this.caps = {}; this.markerRes = null; this.robotFit = null;
        this.status('The floor (levelling) calibration changed: earlier captures are void, capture the goal / home spot again.');
      }
      if (m.saved) this.status(`Applied and saved to ${m.calib.path} (${m.calib.saved})`);
      if (this.calibOpen && m.workspace_x_min > -1.4) this.cmd('workspace', { x_min: -1.5 });
      this.recompute();
    } else if (m.type === 'floor') {
      this.floorRes = m;
      this.jobs.floor = '';
      this.status('Floor fit done; check the numbers, then press "Apply floor".');
    } else if (m.type === 'markers') {
      this.markerRes = m;
      this.jobs.markers = '';
      this.fitRobot();
    } else if (m.type === 'progress') {
      this.jobs[m.job] = `${m.got}/${m.need} frames`;
    } else if (m.type === 'calib_error') {
      this.jobs = {};
      this.status(`LiDAR node error: ${m.error}`);
    } else if (m.type === 'rec') this.onRec(m);
    this.render();
  }

  /** Live ball message (raw, before the director). Returns false if it must be ignored (replay running). */
  onBall(m) {
    if (m.b) this.lastBall = { b: m.b, p: m.p, n: m.n, at: performance.now() };
    if (this.capture && m.b) this.capture.pts.push(m.b);
    if (this.hc && this.hc.on && m.b) this.hc.pts.push({ t: performance.now(), b: m.b });
    return !this.replay;
  }

  // ---------------------------------------------------------------- captures (ball at rest)
  startCapture(key) {
    if (!this.calib) { this.status('No calibration received from the LiDAR node yet (is the node running?)'); return; }
    this.capture = { key, until: performance.now() + 2000, pts: [] };
    this.status(`Capturing "${CAP[key]}": keep the ball still for 2 s…`);
    setTimeout(() => this.finishCapture(), 2050);
  }
  finishCapture() {
    const c = this.capture;
    this.capture = null;
    if (!c) return;
    if (c.pts.length < 10) { this.status(`"${CAP[c.key]}" failed: only ${c.pts.length} detections in 2 s (is the ball in view? At the posts it may be cut off by the LiDAR workspace)`); this.render(); return; }
    const n = c.pts.length, mean = [0, 1, 2].map((k) => c.pts.reduce((s, p) => s + p[k], 0) / n);
    const std = [0, 1, 2].map((k) => Math.sqrt(c.pts.reduce((s, p) => s + (p[k] - mean[k]) ** 2, 0) / n));
    this.caps[c.key] = { b: mean, std, n, level: JSON.stringify(this.calib.level_rpy) };
    const bad = Math.max(...std) > 0.02;
    this.status(`"${CAP[c.key]}": ${n} detections, σ = ${std.map((v) => (v * 100).toFixed(1)).join(' / ')} cm${bad ? '  ⚠ ball moving? Large jitter, capture again' : ''}`);
    this.recompute();
    this.render();
  }

  // ---------------------------------------------------------------- goal / home proposal
  goalFromCaps() {
    const L = this.caps.postL, R = this.caps.postR;
    if (!L || !R) return null;
    const r = this.nodeInfo.r || 0.115;
    const u = [L.b[0] - R.b[0], L.b[1] - R.b[1]];
    const d = Math.hypot(u[0], u[1]);
    if (d < 0.3) return null;
    u[0] /= d; u[1] /= d;
    const xhat = [u[1], -u[0]]; // field +x (towards the thrower) = left x up
    const c = [(L.b[0] + R.b[0]) / 2, (L.b[1] + R.b[1]) / 2];
    const H = this.calib.lidar_height;
    let height = Number($('cgh').value) || null;
    if (this.caps.bar) height = this.caps.bar.b[2] + H + r;
    const o = r + 0.05; // post centre lines: ball centre + radius + half a post outwards
    return { centre_b: c, xhat, yaw: Math.atan2(xhat[1], xhat[0]), width: d + 2 * r, height,
      postL_b: L.b, postR_b: R.b, zL: L.b[2] + H, zR: R.b[2] + H, r,
      posts_b: [[L.b[0] + u[0] * o, L.b[1] + u[1] * o], [R.b[0] - u[0] * o, R.b[1] - u[1] * o]] };
  }
  /** Virtual goal from the page inputs (goal-line centre + heading in b, training size). */
  virtualGoal() {
    const x = Number($('cvx').value), y = Number($('cvy').value), yd = Number($('cvyaw').value);
    if (![x, y, yd].every(Number.isFinite) || $('cvx').value === '') return null;
    return goalAt([x, y], yd / DEG);
  }
  goalSel() { return $('cgmode').value === 'virtual' ? this.virtualGoal() : this.goalFromCaps(); }
  setVirtual(x, y, yaw) {
    $('cvx').value = x.toFixed(3); $('cvy').value = y.toFixed(3); $('cvyaw').value = (wrap(yaw) * DEG).toFixed(2);
  }
  /** Goal that puts the current saved home d in front of its line (inverse of step 3). */
  virtualFromCalib() {
    const c = this.calib;
    if (!c) return;
    const d = Number($('chd').value) || -GOAL.x;
    this.setVirtual(c.home_x_b - d * Math.cos(c.yaw), c.home_y_b - d * Math.sin(c.yaw), c.yaw);
  }
  nudge(k, v) {
    if ($('cvx').value === '') this.virtualFromCalib();
    const id = { x: 'cvx', y: 'cvy', yaw: 'cvyaw' }[k];
    $(id).value = (Number($(id).value) + v).toFixed(k === 'yaw' ? 2 : 3);
    this.recompute(); this.render();
  }
  recompute() {
    if (!this.calib) { this.proposal = null; return; }
    const g = this.goalSel();
    const posSrc = $('chpos').value, yawSrc = $('chyaw').value;
    const d = Number($('chd').value);
    let home = null, yaw = null, why = [];
    if (posSrc === 'goal' && g) { home = [g.centre_b[0] + d * g.xhat[0], g.centre_b[1] + d * g.xhat[1]]; why.push(`home = ${d.toFixed(2)} m in front of the goal centre`); }
    if (posSrc === 'ball' && this.caps.home) { home = [this.caps.home.b[0], this.caps.home.b[1]]; why.push('home = ball on the home spot'); }
    if (yawSrc === 'goal' && g) { yaw = g.yaw; why.push('heading = goal normal'); }
    if (yawSrc === 'fwd' && this.caps.fwd) {
      const h0 = home || [this.calib.home_x_b, this.calib.home_y_b];
      const dx = this.caps.fwd.b[0] - h0[0], dy = this.caps.fwd.b[1] - h0[1];
      if (Math.hypot(dx, dy) > 0.8) { yaw = Math.atan2(dy, dx); why.push('heading = home → centre-line point ahead'); }
    }
    if (yawSrc === 'keep') yaw = this.calib.yaw;
    this.goal = g;
    this.proposal = home || yaw !== null
      ? { home_x_b: home ? home[0] : this.calib.home_x_b, home_y_b: home ? home[1] : this.calib.home_y_b,
        yaw: yaw !== null ? yaw : this.calib.yaw, why: why.join('; ') || 'partial change only' }
      : null;
  }
  applyProposal() {
    if (!this.proposal) return;
    const p = this.proposal, g = this.goal;
    const upd = { home_x_b: p.home_x_b, home_y_b: p.home_y_b, yaw: p.yaw };
    if (g && g.virtual) upd.goal = { virtual: true, centre_b: g.centre_b, yaw: g.yaw, width: g.width, height: g.height, set: new Date().toISOString() };
    else if (g) upd.goal = { postL_b: g.postL_b, postR_b: g.postR_b, width: g.width, height: g.height, r: g.r, measured: new Date().toISOString() };
    upd.note = p.why;
    this.cmd('set', { calib: upd });
  }
  /** Proposal not yet applied (home / heading differ from the node's calibration). */
  dirty() {
    const p = this.proposal, c = this.calib;
    return !!(p && c && (Math.hypot(p.home_x_b - c.home_x_b, p.home_y_b - c.home_y_b) > 0.002 || Math.abs(wrap(p.yaw - c.yaw)) > 0.002));
  }

  // ---------------------------------------------------------------- home confirmation
  startHomeCheck() {
    if (!this.calib) { this.status('No calibration received from the LiDAR node yet (is the node running?)'); return; }
    if (this.dirty()) { this.status('Goal / home spot changes are not applied yet: press "Apply and save" first, then run the home check.'); return; }
    this.hc = { on: true, pts: [], held: 0, t0: performance.now() };
    this.status('Home check: put the ball in the centre of the cyan ring and leave it still.');
    this.render();
  }
  stopHomeCheck(msg) {
    if (this.hc) this.hc.on = false;
    if (msg) this.status(msg);
    this.render();
  }
  evalHomeCheck() {
    const H = this.hc, c = this.calib;
    if (!H || !H.on || !c) return;
    const now = performance.now(), W = HC.window_ms;
    H.pts = H.pts.filter((p) => now - p.t <= 3 * W);
    const tol = Math.max(0.005, (Number($('chtol').value) || 3) / 100), r = this.nodeInfo.r || 0.115;
    const pts = H.pts.map((p) => ({ t: p.t, b: p.b, f: bToF(c, p.b) }));
    // longest recent run of points inside the tolerance, on the ground, without a detection gap
    let start = null, prevT = now;
    for (let i = pts.length - 1; i >= 0; i--) {
      const p = pts[i];
      if (prevT - p.t > HC.gap_ms) break;
      if (Math.hypot(p.f[0], p.f[1]) > tol || Math.abs(p.f[2] - r) > HC.z_tol) break;
      start = p.t; prevT = p.t;
    }
    H.held = start === null ? 0 : now - start;
    const recent = pts.filter((p) => now - p.t <= 500);
    H.mean = recent.length ? [0, 1, 2].map((k) => recent.reduce((s, p) => s + p.f[k], 0) / recent.length) : null;
    H.seenAgo = pts.length ? now - pts.at(-1).t : Infinity;
    const win = pts.filter((p) => now - p.t <= W);
    const dts = pts.slice(1).map((p, i) => p.t - pts[i].t).sort((a, b) => a - b);
    const dt = dts.length >= 5 ? Math.min(Math.max(dts[dts.length >> 1], 25), 200) : 50; // frame period estimate
    H.rate = { got: win.length, want: Math.round(W / dt) };
    H.std = win.length >= 3 ? [0, 1, 2].map((k) => {
      const m = win.reduce((s, p) => s + p.f[k], 0) / win.length;
      return Math.sqrt(win.reduce((s, p) => s + (p.f[k] - m) ** 2, 0) / win.length);
    }) : null;
    H.tol = tol;
    const steady = H.std && Math.max(H.std[0], H.std[1], H.std[2]) <= HC.std_max;
    if (H.held >= W && win.length >= HC.min_frac * H.rate.want && steady) this.finishHomeCheck(win, tol);
  }
  finishHomeCheck(win, tol) {
    const c = this.calib, H = this.hc;
    const n = win.length;
    const mb = [0, 1].map((k) => win.reduce((s, p) => s + p.b[k], 0) / n);
    const mf = [0, 1, 2].map((k) => win.reduce((s, p) => s + p.f[k], 0) / n);
    const snap = $('chsnap').checked;
    const check = { at: new Date().toISOString(), dx_cm: +(mf[0] * 100).toFixed(1), dy_cm: +(mf[1] * 100).toFixed(1),
      z: +mf[2].toFixed(3), std_cm: H.std.map((v) => +(v * 100).toFixed(1)), n, frames: H.rate.want, tol_cm: +(tol * 100).toFixed(1), snapped: snap };
    const upd = { home_check: check };
    if (snap) {
      upd.home_x_b = mb[0]; upd.home_y_b = mb[1];
      upd.note = 'home check: origin snapped to the measured ball on the home spot';
      const g = $('cgmode').value === 'virtual' ? this.virtualGoal() : null;
      if (g) { // the virtual goal moves with the origin (home stays d in front of its line)
        const d = Number($('chd').value) || -GOAL.x;
        const cb = [mb[0] - d * Math.cos(c.yaw), mb[1] - d * Math.sin(c.yaw)];
        this.setVirtual(cb[0], cb[1], c.yaw);
        upd.goal = { virtual: true, centre_b: cb, yaw: c.yaw, width: g.width, height: g.height, set: check.at };
      }
    }
    this.cmd('set', { calib: upd });
    H.on = false; H.result = check;
    this.status(`✅ Home check passed${snap ? ', origin snapped to the ball' : ''}. Now remove the ball and bring the robot: midpoint between the feet on where the ball was, toes towards the thrower (normal of the green goal); start the robot program once it stands square.`);
    this.log(`Home check: ball off by Δx=${check.dx_cm} Δy=${check.dy_cm} cm, σ ${check.std_cm.join('/')} cm, ${n}/${H.rate.want} frames${snap ? ', snapped' : ''}`);
    this.recompute();
    this.render();
  }

  // ---------------------------------------------------------------- robot markers
  markerClusters() {
    if (!this.markerRes) return [];
    return this.markerRes.clusters.filter((c) => c.extent < 0.1 && c.hit_rate >= 0.15);
  }
  fitRobot() {
    this.robotFit = null;
    const cl = this.markerClusters();
    const T = this.calib && this.calib.markers_body;
    if (!T || T.length < 3 || cl.length < 3) return;
    const cand = cl.slice(0, 6);
    let best = null;
    for (const sel of combos(cand, 3)) {
      for (const perm of perms(sel)) {
        const k = kabsch2(T.slice(0, 3), perm.map((c) => c.f));
        // same gates as tools/jt128/robot_pose.py RobotPoseTracker: never accept an assignment that turns
        // the robot by more than ROBOT_FIT.yawMax (e.g. the 180 deg flip of a near-symmetric marker triangle)
        if (Math.abs(k.th) > ROBOT_FIT.yawMax) continue;
        const cost = k.rms + 0.5 * k.rmsZ;
        if (!best || cost < best.cost) best = { ...k, cost, sel: perm };
      }
    }
    if (best) {
      best.why = best.rms > ROBOT_FIT.maxRms ? `xy rms ${(best.rms * 100).toFixed(1)} cm > ${ROBOT_FIT.maxRms * 100} cm`
        : best.maxRes > 1.5 * ROBOT_FIT.maxRms ? `a marker is ${(best.maxRes * 100).toFixed(1)} cm off`
        : best.rmsZ > ROBOT_FIT.maxRmsZ ? `z rms ${(best.rmsZ * 100).toFixed(1)} cm > ${ROBOT_FIT.maxRmsZ * 100} cm` : null;
      best.ok = best.why === null;
    }
    this.robotFit = best;
  }
  saveTemplate() {
    const cl = this.markerClusters();
    if (cl.length < 3) { this.status(`Need 3 markers, only ${cl.length} qualify (size < 10 cm, hit rate ≥ 15%)`); return; }
    // keep a fixed order: sorted by y (left first) so the layout reads naturally
    const T = cl.slice(0, 3).map((c) => c.f.map((v) => Number(v.toFixed(4)))).sort((a, b) => b[1] - a[1]);
    this.cmd('set', { calib: { markers_body: T } });
    this.status('Saved the current 3 markers as the template "robot standing on the home spot".');
  }
  setHomeFromRobot() {
    const k = this.robotFit, c = this.calib;
    if (!k || !c) return;
    if (!k.ok) { this.status(`Marker fit rejected (${k.why}): home not changed.`); return; }
    // the template is defined in the current field frame; the robot is now at (t, th) relative to it
    // -> move the field origin there: new home (b) = f->b(t), new yaw = yaw + th
    const nb = fToB(c, [k.t[0], k.t[1], 0]);
    this.cmd('set', { calib: { home_x_b: nb[0], home_y_b: nb[1], yaw: wrap(c.yaw + k.th), note: 'home = current robot position (markers)' } });
    this.status('The robot\'s current stance is now the home spot (the template follows; the next measurement should read close to 0).');
  }

  // ---------------------------------------------------------------- recording
  onRec(s) {
    const was = this.rec.on;
    this.rec = s;
    if (was && !s.on) this.refreshRecList();
    if (!was && s.on) this.refreshRecList();
    this.renderRec();
  }
  toggleRec() {
    if (this.rec.on) post('rec/stop').then((s) => { this.onRec(s); this.log(`Recording stopped: ${s.file}`); });
    else {
      const meta = { calib: this.calib, page: location.href, sigma: this.director.track.cfg.sigma };
      post('rec/start', { name: $('recname').value.trim(), meta }).then((s) => { this.onRec(s); this.log(`Recording → ${s.file}`); });
    }
  }
  /** Page log lines go into the recording as events (release, outcome, …). */
  event(msg) {
    if (this.rec.on) post('rec/event', { msg, simT: this.sim.time, state: this.director.state }).catch(() => {});
  }
  refreshRecList() {
    fetch('rec/list').then((r) => r.json()).then((list) => {
      const el = $('reclist');
      el.innerHTML = '';
      if (!list.length) { el.textContent = '(no recordings yet)'; return; }
      for (const f of list.slice(0, 12)) {
        const row = document.createElement('div');
        row.className = 'recrow';
        const kb = f.size / 1024;
        row.innerHTML = `<span class="mono" title="${f.file}">${f.file.replace('.jsonl', '')}</span><span class="muted">${kb < 1024 ? `${kb.toFixed(0)} KB` : `${(kb / 1024).toFixed(1)} MB`}</span>`;
        const a = document.createElement('a');
        a.href = `rec/file/${encodeURIComponent(f.file)}`; a.textContent = 'download'; a.download = f.file;
        const b = document.createElement('button');
        b.textContent = f.active ? 'recording' : 'replay'; b.disabled = f.active;
        b.onclick = () => this.startReplay(f.file);
        row.append(a, b);
        el.appendChild(row);
      }
    }).catch(() => { $('reclist').textContent = '(could not read the list)'; });
  }
  async startReplay(file) {
    this.stopReplay();
    const text = await (await fetch(`rec/file/${encodeURIComponent(file)}`)).text();
    const rows = text.split('\n').filter(Boolean).map((l) => { try { return JSON.parse(l); } catch { return null; } })
      .filter((m) => m && Array.isArray(m.p) && Number.isFinite(m.rt));
    if (!rows.length) { this.log(`Replay ${file}: no ball data`); return; }
    const d = this.director;
    d.track.reset(); d.feed.clear();
    const w0 = performance.now(), r0 = rows[0].rt;
    this.replay = { file, i: 0, n: rows.length, dur: rows.at(-1).rt - r0 };
    this.log(`Replay ${file}: ${rows.length} points, ${this.replay.dur.toFixed(1)} s (live data ignored meanwhile)`);
    const step = () => {
      const R = this.replay;
      if (!R || R.file !== file) return;
      const now = (performance.now() - w0) / 1000;
      while (R.i < rows.length && rows[R.i].rt - r0 <= now) {
        const m = rows[R.i++];
        d.feed.pushNet({ t: m.t, p: m.p }, this.sim.time, performance.now() / 1000);
      }
      if (R.i >= rows.length) { this.log(`Replay finished: ${file}`); this.replay = null; this.renderRec(); return; }
      R.timer = setTimeout(step, 10);
      this.renderRec();
    };
    step();
  }
  stopReplay() {
    if (!this.replay) return;
    clearTimeout(this.replay.timer);
    this.replay = null;
    this.director.track.reset(); this.director.feed.clear();
    this.renderRec();
  }

  // ---------------------------------------------------------------- UI
  _bindUi() {
    $('calsec').addEventListener('toggle', () => {
      this.calibOpen = $('calsec').open;
      // the posts are near / behind the LiDAR plane: widen the extractor workspace while calibrating
      this.cmd('workspace', { x_min: this.calibOpen ? -1.5 : 0.0 });
      this.overlay.visible = this.calibOpen || $('calshow').checked;
    });
    $('calshow').onchange = () => { this.overlay.visible = this.calibOpen || $('calshow').checked; };
    $('cfloor').onclick = () => { this.floorRes = null; this.jobs.floor = 'starting…'; this.cmd('floor', { frames: 10 }); this.render(); };
    $('cfloorapply').onclick = () => {
      const f = this.floorRes;
      if (!f) return;
      this.cmd('set', { calib: { level_rpy: f.level_rpy, lidar_height: f.lidar_height,
        floor: { pitch_deg: f.pitch_deg, roll_deg: f.roll_deg, resid_cm: f.resid_cm, inliers: f.inliers, at: new Date().toISOString() } } });
    };
    for (const k of Object.keys(CAP)) $(`cap_${k}`).onclick = () => this.startCapture(k);
    for (const id of ['chpos', 'chyaw', 'chd', 'cgh', 'cgmode', 'cvx', 'cvy', 'cvyaw']) $(id).onchange = () => { this.recompute(); this.render(); };
    for (const b of document.querySelectorAll('[data-nudge]')) {
      const [k, v] = b.dataset.nudge.split(',');
      b.onclick = () => this.nudge(k, Number(v));
    }
    $('cvfromcal').onclick = () => { this.virtualFromCalib(); this.recompute(); this.render(); };
    $('cvfrommeas').onclick = () => {
      const g = this.goalFromCaps();
      if (!g) { this.status('Left and right posts not captured yet (switch to "Measured posts" to capture them)'); return; }
      this.setVirtual(g.centre_b[0], g.centre_b[1], g.yaw); this.recompute(); this.render();
    };
    $('chchk').onclick = () => this.startHomeCheck();
    $('chchkstop').onclick = () => this.stopHomeCheck('Home check cancelled.');
    $('chapply').onclick = () => this.applyProposal();
    $('cmark').onclick = () => {
      this.markerRes = null; this.robotFit = null; this.jobs.markers = 'starting…';
      this.cmd('markers', { frames: 40, center_f: [0, 0], radius: Number($('cmrad').value) || 0.8, thr: Number($('cmthr').value) || 100, z_min: 0.05 });
      this.render();
    };
    $('cmtpl').onclick = () => this.saveTemplate();
    $('cmhome').onclick = () => this.setHomeFromRobot();
    $('recbtn').onclick = () => this.toggleRec();
    $('recrefresh').onclick = () => this.refreshRecList();
    $('recstop').onclick = () => this.stopReplay();
  }

  render() {
    const c = this.calib;
    const lb = this.lastBall && performance.now() - this.lastBall.at < 500 ? this.lastBall : null;
    // current
    let t = '';
    if (!c) t = 'No calibration info from the LiDAR node (node not running, or an old node version)';
    else {
      t += `now    LiDAR height ${f2(c.lidar_height, 3)} m · pitch ${c.floor ? f2(c.floor.pitch_deg, 1) : '?'}° roll ${c.floor ? f2(c.floor.roll_deg, 1) : '?'}° · heading ${f2(c.yaw * DEG, 1)}°\n`;
      t += `       origin (b) x=${f2(c.home_x_b, 3)} y=${f2(c.home_y_b, 3)}${c.saved ? ` · saved ${c.saved}` : ' · not saved (defaults)'}\n`;
      t += lb ? `ball   field (${lb.p.map((v) => f2(v)).join(', ')})  b (${lb.b.map((v) => f2(v)).join(', ')})  ${lb.n ?? ''} pts`
        : 'ball   (not seen)';
      if (this.nodeInfo.ws !== undefined) t += `\nLiDAR workspace x_b ≥ ${f2(this.nodeInfo.ws, 1)} m${this.nodeInfo.ws < -0.1 ? ' (widened for calibration)' : ''}`;
    }
    $('calcur').textContent = t;
    // step 1
    const f = this.floorRes;
    $('cfloorres').textContent = this.jobs.floor ? `fitting ${this.jobs.floor}` : f
      ? `height ${f2(f.lidar_height, 3)} m (now ${f2(f.current.lidar_height, 3)}) · pitch ${f2(f.pitch_deg)}° · roll ${f2(f.roll_deg)}° · residual ${f2(f.resid_cm)} cm · ${f.inliers} pts`
      : '';
    $('cfloorapply').disabled = !f;
    // step 2/3 captures
    for (const k of Object.keys(CAP)) {
      const cp = this.caps[k];
      const el = $(`cap_${k}`);
      el.classList.toggle('done', !!cp);
      el.classList.toggle('busy', !!(this.capture && this.capture.key === k));
      el.title = cp ? `b=(${cp.b.map((v) => f2(v, 3)).join(', ')}) σ=${cp.std.map((v) => (v * 100).toFixed(1)).join('/')} cm n=${cp.n}` : '';
    }
    let g = '';
    const G = this.goal;
    if (G && c) {
      const cf = bToF(c, [G.centre_b[0], G.centre_b[1], -c.lidar_height]);
      g += `goal   inner width ${f2(G.width)} m · height ${G.height ? f2(G.height) : '?'} m · ball centre above floor L/R ${f2(G.zL, 3)} / ${f2(G.zR, 3)} m\n`;
      g += `       goal-line centre in the current field frame x=${f2(cf[0])} y=${f2(cf[1])} · normal ${f2(wrap(G.yaw - c.yaw) * DEG, 1)}°\n`;
      g += `       training: goal line x=${GOAL.x.toFixed(2)}, width ${(2 * GOAL.halfWidth).toFixed(2)}, height ${GOAL.height.toFixed(2)}`;
      if (Math.abs(G.zL - G.r) > 0.04 || Math.abs(G.zR - G.r) > 0.04) g += '\n       ⚠ ball centre height ≠ ball radius: floor calibration off, or the ball is not on the floor';
    }
    const P = this.proposal;
    if (G && G.virtual && c) {
      const cf = bToF(c, [G.centre_b[0], G.centre_b[1], -c.lidar_height]), lf = bToF(c, [0, 0, 0]);
      g = `virtual goal  goal-line centre ${f2(Math.hypot(G.centre_b[0], G.centre_b[1]))} m from the LiDAR · width ${f2(G.width)} · height ${f2(G.height)}\n`
        + `       goal-line centre in the current field frame x=${f2(cf[0])} y=${f2(cf[1])} · LiDAR at x=${f2(lf[0])} y=${f2(lf[1])} height ${f2(c.lidar_height)} m`;
      if (Math.abs((Number($('chd').value) || 0) + GOAL.x) > 0.01) g += `\n       ⚠ d ≠ ${(-GOAL.x).toFixed(2)}: the goal drawn by the page (goal line x=${GOAL.x}) will not match the virtual goal`;
    }
    if (P && c) {
      const hf = bToF(c, [P.home_x_b, P.home_y_b, -c.lidar_height]);
      g += `${g ? '\n' : ''}new origin  relative to current: Δx=${f2(hf[0])} Δy=${f2(hf[1])} m, Δheading=${f2(wrap(P.yaw - c.yaw) * DEG, 1)}°${this.dirty() ? '  ← not applied' : '  (already current)'}\n       (${P.why})`;
    }
    $('chres').textContent = g;
    $('chapply').disabled = !P;
    $('cgvirt').hidden = $('cgmode').value !== 'virtual';
    $('cgmeas').hidden = $('cgmode').value === 'virtual';
    this.renderHomeCheck();
    // step 4
    let m = '';
    if (this.jobs.markers) m = `capturing ${this.jobs.markers}`;
    else if (this.markerRes) {
      const R = this.markerRes, ok = this.markerClusters();
      m += `${R.frames} frames · bright points ${R.points} · clusters ${R.clusters.length} · usable ${ok.length}\n`;
      for (const k of R.clusters.slice(0, 6)) {
        m += `  ${ok.includes(k) ? '✓' : '✗'} (${k.f.map((v) => f2(v)).join(', ')})  hits ${(100 * k.hit_rate).toFixed(0)}%  ${k.pts} pts  size ${(100 * k.extent).toFixed(0)} cm  σ ${k.std_cm.join('/')} cm\n`;
      }
    }
    const tpl = c && c.markers_body;
    m += tpl ? `template  ${tpl.map((p) => `(${p.map((v) => f2(v)).join(',')})`).join(' ')}` : 'template  (not set: with the robot on the home spot press "Save as template")';
    if (this.robotFit) {
      const k = this.robotFit;
      m += `\nrobot  relative to home: Δx=${f2(k.t[0] * 100, 1)} cm  Δy=${f2(k.t[1] * 100, 1)} cm  Δheading=${f2(k.th * DEG, 1)}°  (fit rms ${f2(k.rms * 100, 1)} cm, z ${f2(k.rmsZ * 100, 1)} cm)`;
      if (!k.ok) m += `\n  ⚠ fit rejected (${k.why}): wrong marker / stale template / another reflective object`;
    }
    $('cmres').textContent = m;
    $('cmtpl').disabled = this.markerClusters().length < 3;
    $('cmhome').disabled = !(this.robotFit && this.robotFit.ok);
    this._updateOverlay();
  }
  renderHomeCheck() {
    const H = this.hc, c = this.calib;
    const on = !!(H && H.on);
    $('chchk').hidden = on; $('chchkstop').hidden = !on;
    $('chchk').disabled = !c || this.dirty();
    $('chchk').title = this.dirty() ? 'apply and save the goal / home spot first' : '';
    const bar = $('chchkbar');
    const frac = on ? Math.min(1, H.held / HC.window_ms) : H && H.result ? 1 : 0;
    bar.firstElementChild.style.width = `${(100 * frac).toFixed(0)}%`;
    bar.classList.toggle('ok', !!(H && !H.on && H.result));
    let t = '';
    if (on) {
      if (!H.mean || H.seenAgo > 500) {
        t = `Ball not seen${Number.isFinite(H.seenAgo) ? ` (last ${(H.seenAgo / 1000).toFixed(1)} s ago)` : ''}.\n`
          + 'Ball in place but not seen = the LiDAR cannot see the home spot well: move the virtual goal forward, apply, and check again.';
      } else {
        const m = H.mean, d = Math.hypot(m[0], m[1]), r = this.nodeInfo.r || 0.115;
        const inside = d <= H.tol;
        const dir = [];
        if (Math.abs(m[0]) > 0.005) dir.push(`${m[0] > 0 ? 'back' : 'forward'} ${Math.abs(m[0] * 100).toFixed(1)} cm`);
        if (Math.abs(m[1]) > 0.005) dir.push(`${m[1] > 0 ? 'right' : 'left'} ${Math.abs(m[1] * 100).toFixed(1)} cm`);
        t = `${(d * 100).toFixed(1)} cm from the home spot (tolerance ${(H.tol * 100).toFixed(1)})  ${inside ? '✓ inside the ring, keep it still' : `→ move the ball ${dir.join(', ')}`}\n`;
        t += `ball centre height ${f2(m[2], 3)} m${Math.abs(m[2] - r) > HC.z_tol ? '  ⚠ not on the floor?' : ''}`;
        t += ` · detected ${H.rate.got}/${H.rate.want} frames (2 s)`;
        if (H.std) t += ` · σ ${H.std.map((v) => (v * 100).toFixed(1)).join('/')} cm${Math.max(...H.std) > HC.std_max ? ' ⚠ moving' : ''}`;
        const shaky = H.std && Math.max(...H.std) > HC.std_max, few = H.rate.got < HC.min_frac * H.rate.want;
        t += `\ninside the ring ${(Math.min(H.held, HC.window_ms) / 1000).toFixed(1)} / ${(HC.window_ms / 1000).toFixed(1)} s`;
        if (H.held >= HC.window_ms && (shaky || few)) t += shaky ? ' · waiting for the ball to settle (σ ≤ 1.5 cm)' : ' · too few detections (the LiDAR sees the ball poorly here)';
      }
      t += '\n(forward = towards the thrower, left = left hand when facing the thrower)';
    } else if (H && H.result) {
      const R = H.result;
      t = `✅ passed ${R.at.slice(11, 19)}: ball off by Δx=${R.dx_cm} Δy=${R.dy_cm} cm · σ ${R.std_cm.join('/')} cm · ${R.n}/${R.frames} frames${R.snapped ? ' · origin snapped to the ball' : ''}\n`
        + 'Next: remove the ball → put the midpoint between the robot\'s feet where the ball was, toes towards the thrower → start the robot program once it stands square.';
    } else if (c && c.home_check) {
      const R = c.home_check;
      t = `last check ${String(R.at).slice(0, 19).replace('T', ' ')} (UTC): Δx=${R.dx_cm} Δy=${R.dy_cm} cm · σ ${(R.std_cm || []).join('/')} cm${R.snapped ? ' · snapped' : ''}`;
    } else t = 'Home spot not checked yet.';
    $('chchkres').textContent = t;
  }
  renderRec() {
    const s = this.rec;
    const b = $('recbtn');
    b.classList.toggle('rec', !!s.on);
    b.textContent = s.on ? `⏹ Stop recording (${s.n} pts · ${(s.dur || 0).toFixed(0)} s)` : '⏺ Start recording';
    $('recstat').textContent = s.on ? `writing recordings/${s.file} · events ${s.events}` : (s.file ? `last: ${s.file}` : '');
    const R = this.replay;
    $('recplay').textContent = R ? `replaying ${R.file}: ${R.i}/${R.n}` : '';
    $('recstop').hidden = !R;
  }

  // ---------------------------------------------------------------- 3-D overlay
  _buildOverlay() {
    const g = (this.overlay = new THREE.Group());
    g.visible = false;
    this.renderer.scene.add(g);
    const mat = (color, o = 1) => new THREE.MeshBasicMaterial({ color, transparent: o < 1, opacity: o, depthTest: o >= 1 });
    this.ovGoal = new THREE.Group(); g.add(this.ovGoal);
    this.ovGoalMat = mat(0xff8c1a, 0.9);
    this.ovVGoalMat = mat(0x4dff88, 0.9);
    this.ovLidarMat = mat(0xf2f2f2, 0.9);
    const ring = (color) => {
      const grp = new THREE.Group();
      const r = new THREE.Mesh(new THREE.RingGeometry(0.17, 0.22, 40), mat(color, 0.9));
      r.rotation.x = -Math.PI / 2; grp.add(r);
      const a = new THREE.Mesh(new THREE.ConeGeometry(0.07, 0.22, 3), mat(color, 0.9));
      a.rotation.z = -Math.PI / 2; a.position.set(0.38, 0.01, 0); grp.add(a);
      grp.visible = false; g.add(grp);
      return grp;
    };
    this.ovHome = ring(0x29e0ff);   // proposed home
    this.ovRobot = ring(0xff4dd2);  // robot pose from markers
    this.ovMarkers = new THREE.InstancedMesh(new THREE.SphereGeometry(0.025, 12, 8), mat(0xff4dd2), 20);
    this.ovMarkers.count = 0; this.ovMarkers.frustumCulled = false; g.add(this.ovMarkers);
    this.ovTpl = new THREE.InstancedMesh(new THREE.TorusGeometry(0.035, 0.006, 6, 20), mat(0xffffff), 6);
    this.ovTpl.count = 0; this.ovTpl.frustumCulled = false; g.add(this.ovTpl);
    // home check: tolerance circle (unit ring, scaled) + live ball
    this.ovTol = new THREE.Group();
    const tr = new THREE.Mesh(new THREE.RingGeometry(0.93, 1.0, 64), mat(0xffffff, 0.8));
    tr.rotation.x = -Math.PI / 2; this.ovTol.add(tr); this.ovTol.visible = false; g.add(this.ovTol);
    this.ovBallMat = mat(0xffd84d, 0.85);
    this.ovBall = new THREE.Mesh(new THREE.SphereGeometry(0.115, 20, 14), this.ovBallMat);
    this.ovBall.visible = false; g.add(this.ovBall);
    this.ovCaps = new THREE.InstancedMesh(new THREE.SphereGeometry(0.115, 18, 12), mat(0xffd84d, 0.45), 8);
    this.ovCaps.count = 0; this.ovCaps.frustumCulled = false; g.add(this.ovCaps);
  }
  _pose(obj, x, y, yaw) {
    obj.position.copy(v3([x, y, 0.006]));
    obj.rotation.set(0, yaw, 0); // three: rotation about +y (up) = MuJoCo yaw
  }
  _updateOverlay() {
    const c = this.calib;
    if (!c) return;
    // goal: virtual / measured proposal, else the saved one
    this.ovGoal.traverse((o) => { if (o.geometry) o.geometry.dispose(); });
    this.ovGoal.clear();
    const cyl = (a, b, matl = this.ovGoalMat, rad = 0.03) => {
      const A = v3(a), B = v3(b);
      const m = new THREE.Mesh(new THREE.CylinderGeometry(rad, rad, A.distanceTo(B), 10), matl);
      m.position.copy(A).add(B).multiplyScalar(0.5);
      m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), B.clone().sub(A).normalize());
      this.ovGoal.add(m);
    };
    // the LiDAR: white pole from the floor to its height
    const lf = bToF(c, [0, 0, 0]);
    cyl([lf[0], lf[1], 0], [lf[0], lf[1], c.lidar_height], this.ovLidarMat, 0.025);
    const G = this.goal || goalFromSaved(c.goal);
    if (G) {
      const [pl, pr] = G.posts_b.map((p) => bToF(c, [p[0], p[1], -c.lidar_height]));
      const h = G.height || GOAL.height;
      const gm = G.virtual ? this.ovVGoalMat : this.ovGoalMat;
      cyl([pl[0], pl[1], 0], [pl[0], pl[1], h], gm);
      cyl([pr[0], pr[1], 0], [pr[0], pr[1], h], gm);
      cyl([pl[0], pl[1], h], [pr[0], pr[1], h], gm);
      cyl([pl[0], pl[1], 0.01], [pr[0], pr[1], 0.01], gm);
    }
    // home ring: the current origin while confirming / when nothing is pending, else the proposal
    const P = this.proposal, H = this.hc;
    if (P && this.dirty() && !(H && H.on)) {
      const hf = bToF(c, [P.home_x_b, P.home_y_b, -c.lidar_height]);
      this._pose(this.ovHome, hf[0], hf[1], wrap(P.yaw - c.yaw));
    } else this._pose(this.ovHome, 0, 0, 0);
    this.ovHome.visible = true;
    const tol = Math.max(0.005, (Number($('chtol').value) || 3) / 100);
    this._pose(this.ovTol, 0, 0, 0);
    this.ovTol.scale.set(tol, 1, tol);
    this.ovTol.visible = !!(H && H.on);
    const lb = this.lastBall && performance.now() - this.lastBall.at < 500 ? this.lastBall : null;
    if (lb) {
      const f = bToF(c, lb.b);
      this.ovBall.position.copy(v3(f));
      this.ovBallMat.color.set(H && H.on && Math.hypot(f[0], f[1]) <= tol ? 0x3ddc84 : 0xffd84d);
    }
    this.ovBall.visible = !!lb;
    // captured ball positions
    const m4 = new THREE.Matrix4();
    const caps = Object.values(this.caps);
    caps.forEach((cp, i) => { m4.makeTranslation(v3(bToF(c, cp.b))); this.ovCaps.setMatrixAt(i, m4); });
    this.ovCaps.count = caps.length; this.ovCaps.instanceMatrix.needsUpdate = true;
    // markers + template + robot pose
    const cl = this.markerRes ? this.markerRes.clusters.slice(0, 20) : [];
    cl.forEach((k, i) => { m4.makeTranslation(v3(bToF(c, k.b))); this.ovMarkers.setMatrixAt(i, m4); });
    this.ovMarkers.count = cl.length; this.ovMarkers.instanceMatrix.needsUpdate = true;
    const T = c.markers_body || [];
    const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2);
    T.slice(0, 6).forEach((p, i) => { m4.compose(v3(p), q, new THREE.Vector3(1, 1, 1)); this.ovTpl.setMatrixAt(i, m4); });
    this.ovTpl.count = Math.min(T.length, 6); this.ovTpl.instanceMatrix.needsUpdate = true;
    if (this.robotFit) { this._pose(this.ovRobot, this.robotFit.t[0], this.robotFit.t[1], this.robotFit.th); this.ovRobot.visible = true; } else this.ovRobot.visible = false;
  }
  /** Per frame (cheap): live text only. */
  tick() {
    // the first 'get' can go out before the SSE stream is open (reply lost): ask again until it arrives
    if (!this.calib && (!this._getT || performance.now() - this._getT > 2000)) { this._getT = performance.now(); this.cmd('get'); }
    if (this.calibOpen && (!this._wsT || performance.now() - this._wsT > 30000)) { this._wsT = performance.now(); this.cmd('workspace', { x_min: -1.5 }); }
    if (this.hc && this.hc.on && (!this._hcT || performance.now() - this._hcT > 100)) { this._hcT = performance.now(); this.evalHomeCheck(); }
    if (this.calibOpen && (!this._lastR || performance.now() - this._lastR > (this.hc && this.hc.on ? 100 : 250))) { this._lastR = performance.now(); this.render(); }
  }
}

const CAP = { postL: 'left post (ball touching its inside, on the goal line)', postR: 'right post', bar: 'crossbar (top of the ball touching its underside)', home: 'ball on the home spot', fwd: 'ball on the centre line ahead (≥1 m)' };

// home confirmation: 2 s inside the tolerance, >= 70 % of the frames, no gap > 0.3 s, sigma <= 1.5 cm,
// ball centre within 4 cm of its radius above the floor
const HC = { window_ms: 2000, gap_ms: 300, min_frac: 0.7, std_max: 0.015, z_tol: 0.04 };

/** Goal of training size with its line centre at c (b frame) and normal (towards the thrower) at yaw. */
function goalAt(c, yaw, width = 2 * GOAL.halfWidth, height = GOAL.height) {
  const xhat = [Math.cos(yaw), Math.sin(yaw)], yhat = [-xhat[1], xhat[0]], hw = width / 2;
  return { virtual: true, centre_b: c, xhat, yaw, width, height,
    posts_b: [[c[0] + hw * yhat[0], c[1] + hw * yhat[1]], [c[0] - hw * yhat[0], c[1] - hw * yhat[1]]] };
}
/** Goal saved in calib.json (virtual or measured) -> overlay goal. */
function goalFromSaved(sg) {
  if (!sg) return null;
  if (sg.virtual && sg.centre_b) return goalAt(sg.centre_b, sg.yaw, sg.width, sg.height);
  if (!sg.postL_b || !sg.postR_b) return null;
  const L = sg.postL_b, R = sg.postR_b, r = sg.r || 0.115;
  const u = [L[0] - R[0], L[1] - R[1]], d = Math.hypot(u[0], u[1]);
  if (d < 0.3) return null;
  u[0] /= d; u[1] /= d;
  const o = r + 0.05;
  return { height: sg.height, posts_b: [[L[0] + u[0] * o, L[1] + u[1] * o], [R[0] - u[0] * o, R[1] - u[1] * o]] };
}
