// Browser entry: loads MuJoCo WASM + the policies, builds the director, runs the 50 Hz control
// loop against wall-clock time and draws the scene / UI.

import * as ort from 'onnxruntime-web';
import loadMujoco from '@mujoco/mujoco';
import { buildApp } from './app.js';
import { maybeGunzip } from './assets.js';
import { Renderer } from './render.js';
import { randomShot, solveShot, SHOT_CFG } from './goalkeeper.js';
import { GOAL, TRAINED, EFFECTIVE, clampEffective, sampleEffective, inEffective } from './field.js';
import { Rng, yawOf } from './math.js';
import { syntheticThrow, flyBall, throwVelocity, aimAt } from './balllink.js';
import { LiveTools } from './calib.js';

const $ = (id) => document.getElementById(id);
ort.env.wasm.wasmPaths = new URL('../vendor/ort/', import.meta.url).href;
ort.env.wasm.numThreads = self.crossOriginIsolated ? Math.min(4, navigator.hardwareConcurrency || 1) : 1;

// ------------------------------------------------------------------ loading with progress
const SIZES = { 'assets/k1_scene.mjb': 49.4, 'assets/goalkeeper.onnx': 4.9, 'assets/getup.onnx': 27, 'assets/walk.onnx': 27, 'assets/getup_db.bin': 1.5 };
const TOTAL = Object.values(SIZES).reduce((a, b) => a + b, 0) * 1e6;
let loaded = 0;
async function loadBytes(p) {
  const res = await fetch(p);
  if (!res.ok) throw new Error(`${p}: HTTP ${res.status}`);
  const raw = Number(res.headers.get('X-Raw-Length') || res.headers.get('Content-Length') || 0);
  if (!res.body || !raw) { const b = await res.arrayBuffer(); loaded += b.byteLength; setLoad(); return maybeGunzip(b); }
  const reader = res.body.getReader();
  const chunks = [];
  let n = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    chunks.push(value);
    n += value.length;
    loaded += value.length;
    setLoad(p);
  }
  const out = new Uint8Array(n);
  let o = 0;
  for (const c of chunks) { out.set(c, o); o += c.length; }
  return maybeGunzip(out.buffer);
}
function setLoad(p) {
  const tot = Math.max(TOTAL, loaded);   // a packed walk.onnx is larger than SIZES says
  $('loadbar').style.width = `${Math.min(100, (100 * loaded) / tot).toFixed(1)}%`;
  if (p) $('loaddetail').textContent = `${p}  (${(loaded / 1e6).toFixed(0)} / ${(tot / 1e6).toFixed(0)} MB)`;
}

// ------------------------------------------------------------------ log
const logEl = $('log');
function log(msg) {
  const div = document.createElement('div');
  if (/SAVED|kept out by the body/.test(msg)) div.className = 'save';
  if (/GOAL/.test(msg)) div.className = 'goal';
  div.textContent = msg;
  if (liveTools) liveTools.event(msg);
  logEl.appendChild(div);
  while (logEl.childNodes.length > 200) logEl.removeChild(logEl.firstChild);
  logEl.scrollTop = logEl.scrollHeight;
}

// ------------------------------------------------------------------ boot
let app;
let liveTools = null; // calibration + trajectory recording (live mode, created on first switch)
try {
  $('loadmsg').textContent = 'Loading MuJoCo WASM…';
  const mj = await loadMujoco();
  app = await buildApp({ mj, ort, loadBytes, log, est: new URLSearchParams(location.search).get('est'), progress: (m) => { $('loadmsg').textContent = `Loading ${m}…`; } });
} catch (e) {
  $('loadmsg').textContent = `Loading failed: ${e.message || e}`;
  console.error(e);
  throw e;
}
const { sim, director, gk, getup, omni } = app;
const renderer = new Renderer($('view'), sim);
$('loading').style.display = 'none';
log(`Ready: MuJoCo ${sim.model.nq} qpos · ORT wasm threads ${ort.env.wasm.numThreads}${self.crossOriginIsolated ? '' : ' (not cross-origin isolated: single thread)'}`);

// ?simple=1: reduced panel (project page embed): click the goal = shoot, fewer stats
const SIMPLE = new URLSearchParams(location.search).get('simple') === '1';
if (SIMPLE) { document.body.classList.add('simple'); renderer.resize(); }
// Where random shots (Random shot, Auto-fire, Random target) and clicks on the goal land:
//   'train'     the whole training distribution, incl. the high, fast balls it misses (headless --full: ~6 % goals);
//   'effective' the effective save region, Shift-click for the training range (it saves nearly everything there).
// The project-page embed (?simple=1) uses 'train' so that some shots go in; ?range= overrides.
const RANGE = new URLSearchParams(location.search).get('range') || (SIMPLE ? 'train' : 'effective');
if (SIMPLE && RANGE === 'train') $('rangeHint').textContent = 'yellow: where it saves best';

// ------------------------------------------------------------------ shot pad (shooter's view: +y to the right)
const pad = $('pad');
const PX = (y) => 160 + y * 100;
const PZ = (z) => 178 - z * 100;
const YP = (px) => (px - 160) / 100;
const ZP = (py) => (178 - py) / 100;
let target = { y: 0.7, z: 0.5 };
const marks = [];
function drawPad() {
  const g = GOAL;
  const t = TRAINED;
  let s = '';
  s += `<rect x="0" y="0" width="320" height="190" fill="#12301a"/>`;
  s += `<line x1="0" y1="178" x2="320" y2="178" stroke="#e8e8e8" stroke-width="1.5"/>`;
  s += `<rect x="${PX(-g.halfWidth)}" y="${PZ(g.height)}" width="${g.halfWidth * 200}" height="${g.height * 100}" fill="rgba(255,255,255,0.05)" stroke="#fff" stroke-width="4"/>`;
  s += `<rect x="${PX(t.y[0])}" y="${PZ(t.z[1])}" width="${(t.y[1] - t.y[0]) * 100}" height="${(t.z[1] - t.z[0]) * 100}" fill="none" stroke="#8a96a3" stroke-dasharray="3 4" stroke-width="1"/>`;
  s += `<text x="${PX(t.y[1]) - 64}" y="${PZ(t.z[1]) + 11}" fill="#8a96a3" font-size="9">Training range</text>`;
  for (const r of EFFECTIVE) {
    s += `<rect x="${PX(r.y[0])}" y="${PZ(r.z[1])}" width="${(r.y[1] - r.y[0]) * 100}" height="${(r.z[1] - r.z[0]) * 100}" fill="rgba(200,255,0,0.10)" stroke="none"/>`;
  }
  const e0 = EFFECTIVE[0], e1 = EFFECTIVE[1];
  const outline = [[e0.y[0], e0.z[0]], [e0.y[0], e0.z[1]], [e1.y[0], e0.z[1]], [e1.y[0], e1.z[1]], [e1.y[1], e1.z[1]], [e1.y[1], e0.z[1]], [e0.y[1], e0.z[1]], [e0.y[1], e0.z[0]]];
  s += `<polygon points="${outline.map(([y, z]) => `${PX(y)},${PZ(z)}`).join(' ')}" fill="none" stroke="#c8ff00" stroke-dasharray="4 3" stroke-width="1.2"/>`;
  s += `<text x="${PX(e1.y[0]) + 3}" y="${PZ(e1.z[1]) + 11}" fill="#c8ff00" font-size="9">Effective save region</text>`;
  // robot silhouette (ready pose, ~to scale)
  const body = '#9aa7b6';
  s += `<g stroke="${body}" stroke-width="5" stroke-linecap="round" fill="none" opacity="0.9">`;
  s += `<line x1="${PX(-0.07)}" y1="${PZ(0.36)}" x2="${PX(-0.12)}" y2="${PZ(0.02)}"/><line x1="${PX(0.07)}" y1="${PZ(0.36)}" x2="${PX(0.12)}" y2="${PZ(0.02)}"/>`;
  s += `<line x1="${PX(-0.12)}" y1="${PZ(0.64)}" x2="${PX(-0.42)}" y2="${PZ(0.48)}"/><line x1="${PX(0.12)}" y1="${PZ(0.64)}" x2="${PX(0.42)}" y2="${PZ(0.48)}"/></g>`;
  s += `<rect x="${PX(-0.12)}" y="${PZ(0.72)}" width="24" height="36" rx="5" fill="${body}"/>`;
  s += `<circle cx="${PX(0)}" cy="${PZ(0.82)}" r="8" fill="${body}"/>`;
  for (const m of marks.slice(-24)) {
    const col = { save: '#3ddc84', blocked: '#9be7b8', goal: '#ff5a5f', wide: '#b0b0b0' }[m.o] || '#fff';
    s += `<circle cx="${PX(m.y)}" cy="${PZ(m.z)}" r="4" fill="${col}" opacity="0.85"/>`;
  }
  s += `<g stroke="#ff5050" stroke-width="2"><circle cx="${PX(target.y)}" cy="${PZ(target.z)}" r="9" fill="none"/>`;
  s += `<line x1="${PX(target.y) - 13}" y1="${PZ(target.z)}" x2="${PX(target.y) + 13}" y2="${PZ(target.z)}"/>`;
  s += `<line x1="${PX(target.y)}" y1="${PZ(target.z) - 13}" x2="${PX(target.y)}" y2="${PZ(target.z) + 13}"/></g>`;
  if (!SIMPLE) s += `<text x="4" y="12" fill="#cfd8e3" font-size="10">y=${target.y.toFixed(2)} m  z=${target.z.toFixed(2)} m</text>`;
  s += `<g id="padkf"></g><g id="padaim"></g>`;
  pad.innerHTML = s;
}
pad.addEventListener('click', (ev) => {
  const r = pad.getBoundingClientRect();
  const px = ((ev.clientX - r.left) / r.width) * 320;
  const py = ((ev.clientY - r.top) / r.height) * 190;
  // Shift-click (or RANGE 'train'): anywhere in the training distribution (incl. high balls it rarely saves).
  target = ev.shiftKey || RANGE === 'train'
    ? { y: Math.min(Math.max(YP(px), TRAINED.y[0]), TRAINED.y[1]), z: Math.min(Math.max(ZP(py), TRAINED.z[0]), TRAINED.z[1]) }
    : clampEffective(YP(px), ZP(py));
  drawPad();
  if (director.ballMode === 'live') autoAim();
  else updateAim();
  if (SIMPLE) queueShot(false);
});
drawPad();

// ------------------------------------------------------------------ controls
const rng = new Rng((Date.now() & 0xffff) + 1);
let queued = null;
let auto = false;
let speed = 1;
let paused = false;
$('flight').addEventListener('input', () => { $('flightv').textContent = `${Number($('flight').value).toFixed(2)} s`; });
function makeShot(randomTarget) {
  let s;
  if (randomTarget && RANGE === 'train') s = randomShot(rng);   // target and flight time from the training distribution
  else {
    const tgt = randomTarget ? sampleEffective(rng) : target;
    s = randomShot(rng, { target_y: tgt.y, target_z: tgt.z, flight: randomTarget ? undefined : Number($('flight').value) });
  }
  if (!$('randStart').checked) { s.start = [4.0, 0.0, 0.3]; s.end_x = -0.4; }
  if (randomTarget) { target = { y: s.target_y, z: s.target_z }; drawPad(); }
  return s;
}
function queueShot(randomTarget) {
  queued = makeShot(randomTarget || $('randTarget').checked);
  $('queued').textContent = director.canShoot() ? '' : 'Queued. It fires when the robot is back in the goal.';
}
$('shoot').onclick = () => queueShot(false);
$('random').onclick = () => queueShot(true);
$('auto').onclick = () => { auto = !auto; $('auto').classList.toggle('on', auto); };
$('pause').onclick = () => { paused = !paused; $('pause').textContent = paused ? '▶ Resume' : '⏸ Pause'; };
$('reset').onclick = () => { queued = null; director.resetRobot(); renderer.trail.length = 0; log('— reset —'); };
$('viewReset').onclick = () => $('reset').click();
$('push').onclick = () => {
  if (director.state === 'armed' || director.state === 'arming') { log('While armed the robot is pinned in the ready pose (as in training) and cannot be pushed'); return; }
  const a = rng.range(-Math.PI, Math.PI);
  const v = sim.data.qvel;
  v[0] += 0.9 * Math.cos(a); v[1] += 0.9 * Math.sin(a);
  log(`Push: ${(0.9).toFixed(1)} m/s @ ${(a * 57.3).toFixed(0)}°`);
};
$('noise').onchange = () => { gk.noise = $('noise').checked; };
for (const b of $('speed').querySelectorAll('button')) {
  b.onclick = () => { speed = Number(b.dataset.v); for (const x of $('speed').children) x.classList.toggle('on', x === b); };
}
for (const b of $('cam').querySelectorAll('button')) {
  b.onclick = () => { renderer.setCamera(b.dataset.v); for (const x of $('cam').children) x.classList.toggle('on', x === b); };
}
window.addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT' && e.target.type !== 'range' && e.target.type !== 'checkbox') return;
  if (director.ballMode === 'live' && throwKeys(e)) return;
  if (e.code === 'Space') { e.preventDefault(); queueShot(false); }
  else if (e.key === 'r') queueShot(true);
  else if (e.key === 'a') $('auto').click();
  else if (e.key === 'p') $('pause').click();
  else if (e.key === 'f') $('push').click();
  else if (e.key === 'Backspace') $('reset').click();
});

// ------------------------------------------------------------------ live ball (external sensor)
// The LiDAR side sends to tools/serve.mjs (UDP :9870 or POST /ball); the server relays every
// message to the page over SSE (/ball/stream). Measurements are mapped onto the sim clock by
// BallFeed and segmented / filtered by BallTrack (balllink.js) inside the director.
const live = { es: null, n: 0, recv: [], connected: false, err: '' };
function connectLive() {
  if (live.es) return;
  const es = (live.es = new EventSource('ball/stream'));
  es.onopen = () => { live.connected = true; live.err = ''; };
  es.onerror = () => { live.connected = false; live.err = 'disconnected, reconnecting…'; };
  es.onmessage = (ev) => {
    let msg;
    try { msg = JSON.parse(ev.data); } catch { return; }
    for (const m of Array.isArray(msg) ? msg : [msg]) {
      if (m && m.type === 'reset') { director.track.reset(); director.feed.clear(); continue; }
      if (m && m.type) { liveTools && liveTools.onMessage(m); continue; } // calibration / recording replies
      if (liveTools && !liveTools.onBall(m)) continue;                     // replay running: ignore live data
      director.feed.pushNet(m, sim.time, performance.now() / 1000);
      live.n += 1;
      live.recv.push(performance.now());
    }
    while (live.recv.length > 60) live.recv.shift();
  };
}
function setBallSource(mode) {
  if (mode === director.ballMode) return;
  director.setBallMode(mode);
  for (const x of $('ballsrc').children) x.classList.toggle('on', x.dataset.v === mode);
  $('livebox').hidden = mode !== 'live';
  $('toolsec').hidden = mode !== 'live';
  if (mode === 'live' && !liveTools) liveTools = new LiveTools({ director, sim, renderer, log });
  for (const id of ['shoot', 'random', 'auto']) $(id).disabled = mode === 'live';
  // the simulated-shot controls are irrelevant with a live ball: make room for the throw panel
  for (const id of ['flight', 'randStart', 'shoot']) $(id).closest('.row').style.display = mode === 'live' ? 'none' : '';
  if (mode === 'live') {
    queued = null;
    if (auto) $('auto').click();
    $('speed').querySelector('[data-v="1"]').click(); // sensor data arrives in real time
    if (!params.get('cam')) $('cam').querySelector('[data-v="wide"]').click();
    connectLive();
  }
  updateAim();
}
for (const b of $('ballsrc').querySelectorAll('button')) b.onclick = () => setBallSource(b.dataset.v);
$('lsigma').onchange = () => { const v = Number($('lsigma').value); if (v > 0) director.track.cfg.sigma = v; };
// ---------------------------------------------------------------- game-style hand throw
// Release point (x, y, height), power (release speed), left/right and elevation angles; the
// yellow dashed path previews the flight (drag + bounce). The throw itself is the same synthetic
// LiDAR stream as before (hold -> wind-up -> push in the hand -> free flight, noise, drop-outs),
// injected into the feed, so release detection + KF + save run exactly as with a real sensor.
const DEG = Math.PI / 180;
const TH_IDS = { thx: [(v) => `${v.toFixed(2)} m`], thy: [(v) => `${v.toFixed(2)} m`], thz: [(v) => `${v.toFixed(2)} m`],
  thsp: [(v) => `${v.toFixed(1)} m/s`], thyaw: [(v) => `${v > 0 ? 'R ' : v < 0 ? 'L ' : ''}${Math.abs(v).toFixed(1)}°`],
  thel: [(v) => `${v.toFixed(1)}°`], thpush: [(v) => `${v.toFixed(2)} s`] };
const thv = (id) => Number($(id).value);
function setTh(id, v) {
  const el = $(id);
  el.value = String(Math.min(Math.max(v, Number(el.min)), Number(el.max)));
  $(`${id}v`).textContent = TH_IDS[id][0](Number(el.value));
}
function throwSetup(speed = thv('thsp')) {
  const p0 = [thv('thx'), thv('thy'), thv('thz')];
  return { p0, v: throwVelocity(speed, thv('thyaw') * DEG, thv('thel') * DEG), speed };
}
let aim = null;
function updateAim(speed) {
  for (const id of Object.keys(TH_IDS)) $(`${id}v`).textContent = TH_IDS[id][0](thv(id));
  const { p0, v } = throwSetup(speed);
  const f = flyBall(p0, v);
  aim = { p0, pts: f.pts, cross: f.cross ? f.cross.p : null };
  let t = '', cls = 'bad', verdict;
  if (!f.cross) verdict = 'does not reach the goal (too little power / stops short)';
  else {
    const [, y, z] = f.cross.p;
    const inGoal = Math.abs(y) < GOAL.halfWidth && z < GOAL.height && !f.cross.bounced;
    if (f.cross.bounced) { verdict = 'bounces before the goal'; cls = 'warn'; }
    else if (z >= GOAL.height) verdict = 'over the crossbar';
    else if (Math.abs(y) >= GOAL.halfWidth) verdict = 'wide of the post';
    else if (inEffective(y, z)) { verdict = 'on target · in the effective save region'; cls = 'ok'; }
    else { verdict = inGoal ? 'on target · outside the effective save region (harder)' : 'on target'; cls = 'warn'; }
    t += `save plane  y=${y.toFixed(2)} m  z=${z.toFixed(2)} m  after ${f.cross.t.toFixed(2)} s  speed ${Math.hypot(...f.cross.v).toFixed(1)} m/s\n`;
  }
  t = `<span class="${cls}">${verdict}</span>\n` + t + `release velocity (${v.map((x) => x.toFixed(1)).join(', ')}) m/s`;
  $('aimout').innerHTML = t;
  const g = document.getElementById('padaim');
  if (g) {
    g.innerHTML = f.cross && director.ballMode === 'live'
      ? `<g stroke="#ffd23f" stroke-width="2.5"><line x1="${PX(f.cross.p[1]) - 6}" y1="${PZ(f.cross.p[2]) - 6}" x2="${PX(f.cross.p[1]) + 6}" y2="${PZ(f.cross.p[2]) + 6}"/><line x1="${PX(f.cross.p[1]) - 6}" y1="${PZ(f.cross.p[2]) + 6}" x2="${PX(f.cross.p[1]) + 6}" y2="${PZ(f.cross.p[2]) - 6}"/></g>`
      : '';
  }
}
for (const id of Object.keys(TH_IDS)) $(id).addEventListener('input', () => updateAim());

/** Aim at the pad target with the current power; add power until it can reach. */
function autoAim() {
  const p0 = [thv('thx'), thv('thy'), thv('thz')];
  let sp = thv('thsp'), a = aimAt(p0, sp, target.y, target.z);
  while (!a.ok && sp < 14) { sp = Math.min(sp + 0.5, 14); a = aimAt(p0, sp, target.y, target.z); }
  if (sp !== thv('thsp')) setTh('thsp', sp);
  setTh('thyaw', a.yaw / DEG);
  setTh('thel', a.elev / DEG);
  updateAim();
  if (!a.ok) log('That target cannot be reached from this release point (power at maximum); using the closest angles');
}

function doThrow(speed = thv('thsp')) {
  if (director.ballMode !== 'live') return;
  const { p0, v } = throwSetup(speed);
  const rate = Number($('thrate').value);
  const th = syntheticThrow(rng, { rate, sigma: director.track.cfg.sigma, x: p0[0], y: p0[1], zRelease: p0[2], vRelease: v,
    push: thv('thpush'), hold: 0.4 + 0.2 * rng.uniform() });
  const t0 = sim.time + 0.05;
  for (const m of th.meas) director.feed.pushSim(t0 + m.t, m.p);
  const c = aim && aim.cross;
  log(`Hand throw: power ${speed.toFixed(1)} m/s, yaw ${thv('thyaw').toFixed(1)}°, elevation ${thv('thel').toFixed(1)}°, release (${p0.map((x) => x.toFixed(2)).join(', ')})` +
    (c ? `, expected at the save plane y=${c[1].toFixed(2)} z=${c[2].toFixed(2)}` : '') + `; LiDAR ${rate} Hz, σ ${(director.track.cfg.sigma * 100).toFixed(1)} cm, release at +${th.release.t.toFixed(2)} s`);
}

// power charge: hold T (or the button) -> the bar fills 3 -> 14 m/s in 1.1 s, release throws
const charge = { on: false, t0: 0 };
const chargeSpeed = () => 3 + 11 * Math.min((performance.now() - charge.t0) / 1100, 1);
function startCharge() { if (director.ballMode !== 'live' || charge.on) return; charge.on = true; charge.t0 = performance.now(); }
function endCharge() {
  if (!charge.on) return;
  charge.on = false;
  const held = performance.now() - charge.t0;
  if (held > 180) setTh('thsp', chargeSpeed()); // tap = current power, hold = charged power
  updateAim();
  doThrow();
}
function updatePower() {
  const sp = charge.on ? chargeSpeed() : thv('thsp');
  $('powerfill').style.width = `${(100 * (sp - 3)) / 11}%`;
  $('powertxt').textContent = charge.on ? `charging ${sp.toFixed(1)} m/s` : `power ${sp.toFixed(1)} m/s`;
  if (charge.on) updateAim(sp);
}
$('simthrow').addEventListener('pointerdown', startCharge);
$('simthrow').addEventListener('pointerup', endCharge);
$('simthrow').addEventListener('pointerleave', () => { if (charge.on) endCharge(); });
$('autoaim').onclick = autoAim;
$('randthrow').onclick = () => {
  setTh('thx', rng.range(3, 5.5)); setTh('thy', rng.range(-1, 1)); setTh('thz', rng.range(1.0, 1.7));
  setTh('thsp', rng.range(6, 10));
  target = sampleEffective(rng);
  drawPad();
  autoAim();
};
function throwKeys(e) {
  const step = e.shiftKey ? 5 : 1;
  if (e.key === 't' || e.key === 'T') { if (!e.repeat) startCharge(); return true; }
  const k = { ArrowLeft: ['thyaw', -step], ArrowRight: ['thyaw', step], ArrowUp: ['thel', step], ArrowDown: ['thel', -step] }[e.key];
  if (!k) return false;
  e.preventDefault();
  setTh(k[0], thv(k[0]) + k[1]);
  updateAim();
  return true;
}
window.addEventListener('keyup', (e) => { if ((e.key === 't' || e.key === 'T') && director.ballMode === 'live') endCharge(); });
updateAim();

const PHASE_TXT = { idle: 'no data', search: 'not in free flight (in hand / bounce)', flight: 'in flight (KF tracking)', done: 'past the goal' };
function updateLive() {
  if (director.ballMode !== 'live') return;
  const tr = director.track, v = tr.view(sim.time), f = director.feed;
  const hz = live.recv.length > 1 ? (1000 * (live.recv.length - 1)) / (live.recv.at(-1) - live.recv[0]) : 0;
  const fresh = live.recv.length && performance.now() - live.recv.at(-1) < 1000;
  let t = `link   ${live.connected ? 'SSE connected' : 'SSE not connected'}${live.err ? ` (${live.err})` : ''}  received ${live.n} msgs${fresh ? ` · ${hz.toFixed(1)} Hz` : ''}\n`;
  t += `phase  ${PHASE_TXT[tr.phase]}  (queue ${f.q.length}, dropped ${f.dropped})\n`;
  const r = v.release;
  if (r) {
    t += `release  first flight point ${(sim.time - r.t).toFixed(2)} s ago, detected after ${((r.tDetect - r.t) * 1000).toFixed(0)} ms\n`;
    t += `       ${r.handPts} in-hand points dropped, fit χ²/dof ${(r.chi2 / r.dof).toFixed(2)}, v=(${r.v.map((x) => x.toFixed(1)).join(', ')})\n`;
  }
  if (v.kf && v.kf.ic) {
    const ic = v.kf.ic;
    t += `KF     intercept y=${ic.plane[1].toFixed(2)} z=${ic.plane[2].toFixed(2)} t*=${ic.t.toFixed(2)} s  σ=(${ic.sigma[0].toFixed(2)}, ${ic.sigma[1].toFixed(2)})\n`;
    if (v.naive && v.naive.ic) {
      const n = v.naive.ic;
      t += `base   in-hand not dropped y=${n.plane[1].toFixed(2)} z=${n.plane[2].toFixed(2)}  off by ${(100 * Math.hypot(n.plane[1] - ic.plane[1], n.plane[2] - ic.plane[2])).toFixed(0)} cm\n`;
    }
  }
  t += `stats  points ${tr.stats.points} · in hand ${tr.stats.hand} · flight ${tr.stats.flight} · outliers ${tr.stats.outliers} · releases ${tr.stats.releases} · manoeuvres ${tr.stats.manoeuvres}`;
  $('livestat').textContent = t;
}

// ------------------------------------------------------------------ HUD / stats
const STATE_STEP = { armed: 'armed', save: 'save', getup: 'getup', recover: 'getup', walk: 'walk', arming: 'arming', down: 'getup' };
let bannerT = 0;
let shownRecord = null;
function updateUi(ms) {
  const st = director.state;
  for (const el of document.querySelectorAll('.step')) el.classList.toggle('on', el.dataset.s === STATE_STEP[st]);
  // outcome banner
  if (director.shotRecord && director.shotRecord.outcome && director.shotRecord !== shownRecord) {
    shownRecord = director.shotRecord;
    const b = $('banner');
    b.className = `show ${director.lastOutcome}`;
    b.textContent = { save: 'SAVE', goal: 'GOAL', wide: 'WIDE', blocked: 'BLOCKED' }[director.lastOutcome];
    bannerT = performance.now();
    const t = director.shotRecord.shot.target;
    marks.push({ y: t[1], z: t[2], o: director.lastOutcome });
    drawPad();
  }
  if (bannerT && performance.now() - bannerT > 2200) { $('banner').className = ''; bannerT = 0; }
  // detail line
  let d = '';
  const p = sim.rootPos();
  if (st === 'armed' && director.ballMode === 'live') d = director.stateT >= director.cfg.armedMinS ? 'Ready pose · waiting for a real throw (live)' : 'Ready pose · warming up the policy history…';
  else if (st === 'armed') d = director.canShoot() ? 'Ready pose · waiting for a shot (Space / click the goal)' : 'Ready pose · warming up the policy history…';
  else if (st === 'save') {
    const i = gk.kfIntercept;
    d = gk.launched && !gk.saveDone ? `Kalman prediction (trunk frame) y*=${i[0].toFixed(2)} z*=${i[1].toFixed(2)} t*=${i[2].toFixed(2)} s` : 'save policy finishing…';
  } else if (st === 'getup' || st === 'recover') {
    d = `motion matching → ${getup.clipName ?? ''}  start frame ${getup.f ?? ''}  progress ${(100 * getup.progress()).toFixed(0)}%  attempt ${getup.attempts}`;
  } else if (st === 'walk') {
    const e = director.homeError();
    d = `walking home: distance ${e.dist.toFixed(2)} m  heading error ${(e.yaw * 57.3).toFixed(1)}°  command v=(${omni.cmd.map((v) => v.toFixed(2)).join(', ')})  MM jumps ${omni.jumps}`;
  } else if (st === 'arming') d = 'moving into the ready pose…';
  else if (st === 'down') d = 'get-up failed repeatedly, press Reset';
  $('detail').textContent = d;
  // stats
  const s = director.stats;
  const cell = (v, l) => `<div><b>${v}</b><span>${l}</span></div>`;
  const rate = s.shots ? `${Math.round((100 * (s.saves + s.blocked)) / Math.max(1, s.saves + s.blocked + s.goals + s.wide))}%` : '–';
  const arr = director.lastArrival;
  if (SIMPLE) $('stats').innerHTML = cell(s.shots, 'Shots') + cell(s.saves + s.blocked, 'Saved') + cell(s.goals, 'Goals');
  else $('stats').innerHTML = cell(s.shots, 'shots') + cell(s.saves, 'saves') + cell(s.goals, 'goals') +
    cell(s.blocked + s.wide, 'blocked/wide') + cell(rate, 'no-goal rate') + cell(`${s.getups}/${s.getupAttempts}`, 'get-ups ok/tries') +
    cell(s.walks, 'walks home') + cell(arr ? (arr.kinematic ? 'moved' : `${(arr.dist * 100).toFixed(0)} cm`) : '–', 'last home error') +
    cell(arr ? `${(arr.yaw * 57.3).toFixed(1)}°` : '–', 'last heading error');
  $('info').textContent =
    `state    ${st}  (${director.stateT.toFixed(1)} s)\n` +
    `policy   ${{ armed: 'goalkeeper (pinned)', save: 'goalkeeper', getup: 'getup tracker', recover: '—', walk: 'walk tracker', arming: '—', down: '—' }[st]}\n` +
    `physics  ${sim.physicsMode === 'goalkeeper' ? 'elliptic, impratio 10' : 'pyramidal, impratio 1'}\n` +
    `trunk    x=${p[0].toFixed(2)} y=${p[1].toFixed(2)} z=${p[2].toFixed(2)} yaw=${(yawOf(sim.rootQuat()) * 57.3).toFixed(0)}°\n` +
    `sim      t=${sim.time.toFixed(1)} s  step ${ms.toFixed(1)} ms  speed ${speed}×${paused ? ' (paused)' : ''}`;
  if (!queued) $('queued').textContent = '';
}

// URL options: ?auto=1 (continuous random shots), ?speed=2, ?cam=side
const params = new URLSearchParams(location.search);
if (params.get('auto') === '1') $('auto').click();
if (params.get('speed')) $('speed').querySelector(`[data-v="${params.get('speed')}"]`)?.click();
if (params.get('live') === '1') setBallSource('live');
if (params.get('cam')) $('cam').querySelector(`[data-v="${params.get('cam')}"]`)?.click();

// ------------------------------------------------------------------ observation view
const f2 = (v, n = 2) => (v >= 0 ? ' ' : '') + v.toFixed(n);
const vec = (a, n = 2) => `(${Array.from(a).map((v) => f2(v, n)).join(',')})`;
const maxAbs = (a) => Math.max(...Array.from(a).map(Math.abs));

/** Ball part of the goalkeeper observation while the shot is live, else null. */
function ballObs() {
  if (director.ballMode === 'live') {
    // live: always show what the sensor sees (also while the robot is not ready)
    const v = director.track.view(sim.time);
    const recent = v.pts.filter((p) => p.t > sim.time - 4);
    if (!recent.length) return null;
    const kf = v.kf, ic = kf && kf.ic && kf.ic.t > 0 ? kf.ic : null;
    const nv = $('naiveshow').checked && v.naive && v.naive.ic && v.naive.ic.t > 0 ? v.naive : null;
    return {
      meas: recent.filter((p) => p.tag === 'flight').map((p) => p.p),
      hand: recent.filter((p) => p.tag !== 'flight').map((p) => p.p),
      kfPos: kf ? kf.pos : null,
      kfPlane: ic ? ic.plane : null, sigmaYZ: ic ? ic.sigma : [0, 0],
      arc: ic ? kf.arc : null,
      naive: nv ? { plane: nv.ic.plane, sigmaYZ: nv.ic.sigma, arc: nv.arc } : null,
    };
  }
  if (director.state !== 'save' || !gk.launched || !gk.kfReady) return null;
  const s = gk.kfSigma;
  return { meas: gk.measHist, kfPos: Array.from(gk.kfMu.subarray(0, 3)), kfPlane: gk.saveDone ? null : gk.kfPlane, sigmaYZ: [s[0], s[1]] };
}

function updateObs(bo) {
  const st = director.state;
  let t = '';
  if (st === 'armed' || st === 'save' || st === 'arming') {
    const fr = gk.obs; // 780 = 7 terms x 10 frames, newest frame last within each term
    const term = (k, w) => { let o = 0; for (let i = 0; i < k; i++) o += [3, 3, 22, 22, 22, 3, 3][i] * 10; return fr.subarray(o + 9 * w, o + 10 * w); };
    t += '<span class="h">Ball (the policy only sees the Kalman filter output)</span>\n';
    if (!gk.launched) t += '  no ball yet: kf_intercept = kf_sigma = 0\n';
    else {
      if (gk.ext) t += '  source: external sensor; the KF is initialised and updated with post-release points only\n';
      t += gk.ext ? `  position meas. σ ${gk.measSigma.toFixed(3)} m (LiDAR, ${gk.measHist.length} flight points used)\n` : gk.measHist.length
        ? `  position meas. σ  ${gk.measSigma.toFixed(3)} m  (every 20 ms, ${gk.measHist.length} so far; more accurate as the ball gets closer)\n`
        : '  just launched: no measurement yet, the KF only has the launch point + velocity prior\n';
      t += `  KF position  ${vec(gk.kfMu.subarray(0, 3))} m\n`;
      t += `  KF velocity  ${vec(gk.kfMu.subarray(3, 6), 1)} m/s\n`;
      t += `  intercept (trunk frame) y*=${f2(gk.kfIntercept[0])} z*=${f2(gk.kfIntercept[1])} t*=${gk.kfIntercept[2].toFixed(2)} s\n`;
      t += `  σ(y*,z*,t*) (${gk.kfSigma.map((v) => v.toFixed(3)).join(', ')})\n`;
      const tg = director.shotRecord?.shot.target;
      t += `  same prediction, world frame y=${f2(gk.kfPlane[1])} z=${f2(gk.kfPlane[2])} (blue ellipse)\n`;
      if (tg && !gk.ext) t += `  for reference: true aim y=${f2(tg[1])} z=${f2(tg[2])} (red ring, not visible to the policy)\n`;
    }
    t += '<span class="h">Proprioception (10-frame history per term)</span>\n';
    t += `  IMU angular velocity  ${vec(term(0, 3))} rad/s\n`;
    t += `  gravity direction     ${vec(term(1, 3))}\n`;
    t += `  joint pos - ready (22)  max|·| ${maxAbs(term(2, 22)).toFixed(2)} rad\n`;
    t += `  joint vel (22)          max|·| ${maxAbs(term(3, 22)).toFixed(2)} rad/s\n`;
    t += `  last action (22)        max|·| ${maxAbs(term(4, 22)).toFixed(2)}\n`;
    if (gk.launched && gk.imuP) {
      const p = sim.rootPos();
      const d = Math.hypot(gk.imuP[0] - p[0], gk.imuP[1] - p[1], gk.imuP[2] - p[2]);
      t += `  IMU-integrated trunk pose vs truth  ${(d * 100).toFixed(1)} cm (used to map the intercept to the trunk frame)\n`;
    }
    if (st === 'armed') t += '  (armed: robot pinned, as in the training idle phase)';
  } else if (st === 'getup' || st === 'walk' || st === 'recover') {
    const tr = st === 'walk' ? app.director.walkTracker : app.director.getupTracker;
    const r = tr.rep;
    t += `<span class="h">Robot state rep_state (54-D, ${st === 'walk' ? 'walk' : 'getup'} tracker)</span>\n`;
    t += `  trunk height z  ${r[0].toFixed(3)} m\n`;
    t += `  gravity (trunk)  ${vec(r.subarray(1, 4))}\n`;
    t += `  linear vel (trunk)  ${vec(r.subarray(4, 7))} m/s\n`;
    t += `  angular vel (trunk)  ${vec(r.subarray(7, 10))} rad/s\n`;
    t += `  joint pos / vel 22+22\n`;
    t += '<span class="h">Goal: reference window from motion matching</span>\n';
    t += '  joint pos + vel of the next 10 frames (0.1 s apart, 440-D)\n';
    t += '  + reference trunk orientation relative to the robot (60-D)\n';
    t += st === 'walk' ? `  current reference frame ${omni.f}, command (vf,vl,w) ${vec(omni.cmd)}` : `  current reference frame ${getup.f} (${getup.clipName})`;
  }
  $('obs').innerHTML = t;
  // pad overlay: predicted intercept + 1-sigma ellipse
  const g = document.getElementById('padkf');
  if (g) {
    g.innerHTML = bo && bo.kfPlane
      ? `<ellipse cx="${PX(bo.kfPlane[1])}" cy="${PZ(bo.kfPlane[2])}" rx="${Math.max(bo.sigmaYZ[0] * 100, 1.5)}" ry="${Math.max(bo.sigmaYZ[1] * 100, 1.5)}" fill="rgba(41,182,255,0.25)" stroke="#29b6ff" stroke-width="1.5"/><circle cx="${PX(bo.kfPlane[1])}" cy="${PZ(bo.kfPlane[2])}" r="3" fill="#29b6ff"/>`
      : '';
    if (bo && bo.naive) g.innerHTML += `<ellipse cx="${PX(bo.naive.plane[1])}" cy="${PZ(bo.naive.plane[2])}" rx="${Math.max(bo.naive.sigmaYZ[0] * 100, 1.5)}" ry="${Math.max(bo.naive.sigmaYZ[1] * 100, 1.5)}" fill="none" stroke="#c0c6cf" stroke-dasharray="3 2" stroke-width="1.2"/>`;
  }
}

// ------------------------------------------------------------------ main loop
let last = performance.now();
let acc = 0;
let stepMs = 0;
async function loop() {
  for (;;) {
    const now = performance.now();
    const dt = Math.min((now - last) / 1000, 0.1);
    last = now;
    if (!paused) acc += dt * speed;
    const t0 = performance.now();
    let n = 0;
    while (acc >= sim.controlDt) {
      if (auto && !queued && director.canShoot() && director.stateT > 1.0) queued = makeShot(true);
      if (queued && director.canShoot()) { director.requestShot(queued); queued = null; }
      const s0 = performance.now();
      await director.tick();
      stepMs = 0.9 * stepMs + 0.1 * (performance.now() - s0);
      acc -= sim.controlDt;
      n++;
      if (performance.now() - t0 > 45) { acc = 0; break; } // cannot keep up: drop time, stay responsive
    }
    const st = director.state;
    let ghost = null;
    if ($('ghost').checked) {
      if (st === 'getup') ghost = getup.refQpos(sim);
      else if (st === 'walk') ghost = omni.refQpos(sim);
    }
    renderer.setGhost(ghost);
    const flying = st === 'save' && gk.launched && !gk.saveDone;
    const p = sim.rootPos();
    renderer.update({
      target: st === 'save' && director.shotRecord && !gk.saveDone && !gk.ext ? director.shotRecord.shot.target : null,
      kf: null,
      path: st === 'walk' ? [[p[0], p[1]], director.cfg.home] : null,
    });
    const bo = $('kfshow').checked ? ballObs() : null;
    renderer.setBallObs(bo);
    if (director.ballMode === 'live') {
      const lp = director.track.latest();
      const busy = director.feed.q.length > 0 || (lp && sim.time - lp.t < 1.0);
      renderer.setAim(busy && !charge.on ? null : aim);
      updatePower();
    } else renderer.setAim(null);
    updateUi(stepMs);
    updateObs(bo);
    updateLive();
    if (liveTools && director.ballMode === 'live') liveTools.tick();
    await new Promise((r) => requestAnimationFrame(r));
  }
}
loop();
void solveShot; void SHOT_CFG;
