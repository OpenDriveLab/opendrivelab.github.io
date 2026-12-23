// index.html: a G1 kicks (RoboNaldo), the K1 saves, gets up and walks back.
// URL options: ?auto=1  ?dist=8  ?kind=air|ground|any  ?speed=1  ?cam=duel|kicker|keeper|save  ?simple=1 (reduced panel, project page)
import * as ort from 'onnxruntime-web';
import loadMujoco from '@mujoco/mujoco';
import { buildApp } from './app.js';
import { maybeGunzip } from './assets.js';
import { attachG1 } from './g1.js';
import { Duel, duelAssets, PENALTY, MOUTH } from './duel.js';
import { DuelRenderer } from './duel_render.js';
import { showSpeed, fillSlider } from './ui.js';
import { GOAL, TRAINED, EFFECTIVE } from './field.js';

const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);
const SIMPLE = params.get('simple') === '1';
if (SIMPLE) { document.body.classList.add('simple'); $('switch').href += '?simple=1'; }
ort.env.wasm.wasmPaths = new URL('../vendor/ort/', import.meta.url).href;
ort.env.wasm.numThreads = self.crossOriginIsolated ? Math.min(4, navigator.hardwareConcurrency || 1) : 1;

let loaded = 0;
const TOTAL = 114496784;
async function loadBytes(p) {
  const res = await fetch(p);
  if (!res.ok) throw new Error(`${p}: HTTP ${res.status}`);
  const show = () => {
    const tot = Math.max(TOTAL, loaded);
    $('loadbar').style.width = `${(100 * loaded) / tot}%`;
    $('loaddetail').textContent = `${p}  (${(loaded / 1e6).toFixed(0)} / ${(tot / 1e6).toFixed(0)} MB)`;
  };
  const parts = [];
  for (const r = res.body.getReader(); ;) {
    const { done, value } = await r.read();
    if (done) break;
    parts.push(value); loaded += value.length; show();
  }
  return maybeGunzip(await new Blob(parts).arrayBuffer());
}
function log(msg) {
  const div = document.createElement('div');
  if (/SAVED|kept out by the body/.test(msg)) div.className = 'save';
  if (/GOAL/.test(msg)) div.className = 'goal';
  div.textContent = msg;
  $('log').appendChild(div);
  while ($('log').childNodes.length > 200) $('log').firstChild.remove();
  $('log').scrollTop = $('log').scrollHeight;
}

let app, duel, renderer;
try {
  const progress = (m) => { $('loadmsg').textContent = `Loading ${m}…`; };
  progress('MuJoCo WASM');
  const mj = await loadMujoco();
  app = await buildApp({ mj, ort, loadBytes: duelAssets(loadBytes), log, progress, seed: (Date.now() & 0xffff) + 1 });
  progress('G1');
  const g1 = await attachG1(app.sim, ort, loadBytes);
  const bank = JSON.parse(new TextDecoder().decode(await loadBytes('assets/g1_bank.json')));
  duel = new Duel({ g1, director: app.director, bank, cfg: { dist: Math.max(Number(params.get('dist')) || 8, PENALTY), kind: params.get('kind') || 'air' } });
  renderer = new DuelRenderer($('view'), app.sim, duel, await loadBytes('assets/g1_visual.bin'));
} catch (e) {
  $('loadmsg').textContent = `Loading failed: ${e.message || e}`;
  throw e;
}
$('loading').style.display = 'none';
const { sim, director, gk } = app;

// ------------------------------------------------------------------ target pad (seen from the G1: K1's +y is on the right)
const PX = (y) => 160 + y * 100, PZ = (z) => 178 - z * 100;
let aimed = false, noKick = false, target = null, auto = false, wanted = false, speed = 1, kicked = null; // kicked: the target of the last kick
const marks = [];
function drawPad(kf = null) {
  const c = duel.kick?.cross;
  const box = (r, a) => `<rect x="${PX(r.y[0])}" y="${PZ(r.z[1])}" width="${(r.y[1] - r.y[0]) * 100}" height="${(r.z[1] - r.z[0]) * 100}" ${a}/>`;
  let s = `<line x1="0" y1="178" x2="320" y2="178" stroke="#e8e8e8" stroke-width="1.5"/>`;
  s += box({ y: [-GOAL.halfWidth, GOAL.halfWidth], z: [0, GOAL.height] }, 'fill="rgba(255,255,255,0.05)" stroke="#fff" stroke-width="4"');
  s += box(TRAINED, 'fill="none" stroke="#8a96a3" stroke-dasharray="3 4"');
  for (const r of EFFECTIVE) s += box(r, 'fill="rgba(200,255,0,0.12)"');
  for (const m of marks.slice(-30)) s += `<circle cx="${PX(m.y)}" cy="${PZ(m.z)}" r="4" fill="${{ save: '#3ddc84', blocked: '#9be7b8', goal: '#ff5a5f' }[m.o] || '#b0b0b0'}" opacity="0.85"/>`;
  if (target) { // what was clicked (yellow cross); the ring is where the chosen kick really goes
    const x = PX(target.y), y = PZ(target.z);
    s += `<path d="M${x - 14} ${y}H${x + 14}M${x} ${y - 14}V${y + 14}" stroke="#ffd23f" stroke-width="2"/>`;
  }
  if (c) s += `<circle cx="${PX(c.y)}" cy="${PZ(c.z)}" r="10" fill="none" stroke="#ff5050" stroke-width="2"/>`;
  if (kf) s += `<ellipse cx="${PX(kf.p[1])}" cy="${PZ(kf.p[2])}" rx="${Math.max(kf.s[0] * 100, 2)}" ry="${Math.max(kf.s[1] * 100, 2)}" fill="rgba(41,182,255,0.25)" stroke="#29b6ff" stroke-width="1.5"/>`;
  if (!aimed) s += `<g pointer-events="none"><rect x="85" y="6" width="150" height="24" rx="12" fill="#c8ff00"/><text x="160" y="23" text-anchor="middle" font-size="14" font-weight="700" fill="#000">${SIMPLE ? 'Click to shoot' : 'Click to aim'}</text></g>`;
  $('pad').innerHTML = s;
}

// ------------------------------------------------------------------ kick choice
function choose(t) {
  target = t;
  if (duel.phase !== 'ready') { // applied when the next kick is set up
    showDist();
    $('plan').textContent = 'Set for the next kick, once K1 is back in place.';
    return;
  }
  const k = duel.pick(t ? { ...t } : { effective: false });
  noKick = !k;
  if (k) duel.setKick(k);
  showPlan();
}
function showDist() {
  const d = $('dist'), D = duel.cfg.dist;
  $('distv').textContent = `${D.toFixed(1)} m`;
  $('distv').title = `ball to K1; ${(D - GOAL.x).toFixed(1)} m to the goal line`;
  d.value = D;
  fillSlider(d);
}
function showPlan() {
  const D = duel.cfg.dist;
  showDist();
  const c = duel.kick.cross, v = Math.hypot(...duel.kick.v);
  $('plan').textContent = !noKick ? `This kick: ${v.toFixed(1)} m/s, ${c.t.toFixed(2)} s to the goal.`
    : `No such kick reaches the goal from ${D.toFixed(1)} m. Change the distance or the ball type.`;
  drawPad();
}
// pointerdown, not click: the pad is redrawn every frame, so press and release never hit the same SVG element
$('pad').onpointerdown = (ev) => {
  aimed = true;
  const r = $('pad').getBoundingClientRect();
  const y = (((ev.clientX - r.left) / r.width) * 320 - 160) / 100, z = (178 - ((ev.clientY - r.top) / r.height) * 190) / 100;
  const cl = (v, [a, b]) => Math.min(Math.max(v, a), b);
  choose({ y: cl(y, MOUTH.y), z: cl(z, MOUTH.z) }); // anywhere in the goal
  if (SIMPLE) wanted = true; // embedded: click = shoot, as on k1.html
};
$('dist').value = duel.cfg.dist;
for (const x of $('kind').children) x.classList.toggle('on', x.dataset.v === duel.cfg.kind);
$('dist').oninput = () => {
  duel.cfg.dist = Number($('dist').value);
  choose(target);
  renderer.setCamera(renderer.camMode);
};
for (const b of document.querySelectorAll('.ticks button')) b.onclick = () => { $('dist').value = b.dataset.d; $('dist').oninput(); };
$('kick').onclick = () => { wanted = true; };
$('random').onclick = () => { choose(null); };
$('auto').onclick = () => { auto = !auto; $('auto').classList.toggle('on', auto); if (auto) target = null; };
$('viewReset').onclick = () => { wanted = false; duel.reset(); duel.lastKick = null; choose(target); };
const seg = (id, f) => { for (const b of $(id).children) b.onclick = () => { for (const x of $(id).children) x.classList.toggle('on', x === b); f(b.dataset.v); }; };
seg('cam', (v) => renderer.setCamera(v));
seg('speed', (v) => { speed = Number(v); });
seg('kind', (v) => { duel.cfg.kind = v; choose(target); });
window.onkeydown = (e) => {
  const id = { Space: 'kick', KeyR: 'random', KeyA: 'auto', Backspace: 'viewReset' }[e.code];
  if (id) { e.preventDefault(); $(id).click(); }
};
for (const k of ['cam', 'speed']) if (params.get(k)) $(k).querySelector(`[data-v="${params.get(k)}"]`)?.click();
if (params.get('auto') === '1') $('auto').click();
choose(null);

// ------------------------------------------------------------------ UI per frame
let shown = null, bannerT = 0, nHist = 0;
const f2 = (v) => (v >= 0 ? ' ' : '') + v.toFixed(2);
function updateUi() {
  const st = director.state;
  const stage = duel.phase === 'kick' ? 'kick' : { save: 'save', getup: 'getup', recover: 'getup', walk: 'walk' }[st] || 'ready';
  for (const e of document.querySelectorAll('.step')) e.classList.toggle('on', e.dataset.s === stage);
  for (const k of ['shots', 'saves', 'goals']) $(`s_${k}`).textContent = director.stats[k];
  const o = st === 'save' ? director.lastOutcome : null;
  if (o && o !== shown) { $('banner').textContent = { save: 'SAVED!', blocked: 'BLOCKED!', goal: 'GOAL', wide: 'WIDE' }[o]; $('banner').className = `show ${o}`; bannerT = performance.now(); }
  shown = o;
  if (performance.now() - bannerT > 2500) $('banner').classList.remove('show');
  while (nHist < director.history.length) { const h = director.history[nHist++]; marks.push({ y: h.shot.target[1], z: h.shot.target[2], o: h.outcome }); }
  $('kick').disabled = duel.phase !== 'ready' || noKick;
  const flying = st === 'save' && gk.launched && !gk.saveDone;
  const g = duel.lastKick;
  showSpeed($('speedo'), g && duel.phase !== 'kick' ? g.speed : null);
  if (flying) {
    const c = g.cross;
    $('info').textContent = `predicted  y=${f2(gk.kfPlane[1])}  z=${f2(gk.kfPlane[2])} m\nstd. dev.  y=${f2(gk.kfSigma[0])}  z=${f2(gk.kfSigma[1])} m\nactual     y=${f2(c.y)}  z=${f2(c.z)} m (hidden from it)\ntime left  ${f2(gk.kfIntercept[2])} s`;
  } else if (stage === 'ready' || stage === 'kick') $('info').textContent = 'No ball yet: its ball input is 0';
  drawPad(flying ? { p: gk.kfPlane, s: gk.kfSigma } : null);
}

// ------------------------------------------------------------------ main loop
async function step() {
  if (duel.idle() && auto && target === kicked) target = null; // auto: random again after a clicked shot
  if (duel.idle()) { duel.setKick(duel.kick); choose(target); }
  if (!noKick && (wanted || (auto && director.stateT > 0.8)) && duel.start()) { wanted = false; kicked = target; }
  await duel.tick();
}
function draw() {
  const save = director.state === 'save' && gk.launched, p = sim.rootPos();
  renderer.setBallObs($('kfshow').checked && save && gk.kfReady && !gk.saveDone
    ? { meas: gk.measHist, kfPos: Array.from(gk.kfMu.subarray(0, 3)), kfPlane: gk.kfPlane, sigmaYZ: gk.kfSigma } : null);
  renderer.update({
    target: save && !gk.saveDone ? director.shotRecord.shot.target : null,
    path: director.state === 'walk' ? [[p[0], p[1]], director.cfg.home] : null,
  });
  updateUi();
}
async function loop() {
  let last = performance.now(), acc = 0;
  for (;;) {
    const now = performance.now();
    acc += Math.min((now - last) / 1000, 0.1) * speed;
    last = now;
    while (acc >= sim.controlDt) {
      await step();
      acc -= sim.controlDt;
      if (performance.now() - now > 45) { acc = 0; break; } // cannot keep up: drop time, stay responsive
    }
    draw();
    await new Promise((r) => requestAnimationFrame(r));
  }
}
window.duelApp = { app, duel, renderer, step, draw };
if (params.get('manual') !== '1') loop(); // ?manual=1: stepped from outside (tools/g1/duel_capture.mjs)
