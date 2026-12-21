// three.js view of the MuJoCo model: robot visual meshes, ball, plus decoration that is not part
// of the physics (the HKU pitch, assets/hku_field.glb from tools/build_hku_glb.py: field, fences, buildings,
// HKU signs; our PVC goal + net, target / Kalman-prediction markers, the MM reference "ghost" posed by a
// second MjData through mj_kinematics).
// MuJoCo is z-up; everything MuJoCo-space lives under `this.mj` (rotated -90 deg about x).

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

import { GOAL } from './field.js';
import { maybeGunzip } from './assets.js';

const v3 = (p) => new THREE.Vector3(p[0], p[2], -p[1]); // MuJoCo -> three

export class Renderer {
  constructor(container, sim) {
    this.sim = sim;
    this.container = container;
    const r = (this.renderer = new THREE.WebGLRenderer({ antialias: true }));
    r.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    r.shadowMap.enabled = true;
    r.shadowMap.type = THREE.PCFSoftShadowMap;
    r.outputColorSpace = THREE.SRGBColorSpace;
    r.toneMapping = THREE.ACESFilmicToneMapping;
    r.toneMappingExposure = 1.0;
    container.appendChild(r.domElement);

    const scene = (this.scene = new THREE.Scene());
    scene.background = this._skyTexture();          // clear day
    scene.fog = new THREE.Fog(0xcfdcec, 140, 420);  // slight haze on the far campus
    this.camera = new THREE.PerspectiveCamera(42, 1, 0.05, 600);
    this.controls = new OrbitControls(this.camera, r.domElement);
    this.controls.enableDamping = true;
    this.controls.target.copy(v3([0.4, 0, 0.45]));
    this.camMode = 'broadcast';
    this.setCamera('broadcast');

    // daylight: sky / ground fill + an afternoon sun from the shooter's right that casts the shadows
    scene.add(new THREE.HemisphereLight(0xdfe9ff, 0x4a6a3a, 1.1));
    const sun = new THREE.DirectionalLight(0xfff4e2, 2.0);
    sun.position.copy(v3([9, -7, 14]));
    sun.target.position.copy(v3([0.4, 0, 0.3]));
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    const sc = sun.shadow.camera;
    sc.left = -6; sc.right = 6; sc.top = 6; sc.bottom = -6; sc.near = 1; sc.far = 40;
    sun.shadow.bias = -0.0004;
    scene.add(sun);
    scene.add(sun.target);

    this.mj = new THREE.Group();
    this.mj.rotation.x = -Math.PI / 2;
    scene.add(this.mj);

    this._buildField();
    this._buildGoal();
    this.geoms = this._buildGeoms(this.mj, false);
    this.ghostData = null;
    this.ghost = null;
    this._buildMarkers();
    this.resize();
    window.addEventListener('resize', () => this.resize());
  }

  resize() {
    const w = this.container.clientWidth, h = this.container.clientHeight;
    this.renderer.setSize(w, h);
    this.camera.aspect = w / Math.max(h, 1);
    this.camera.updateProjectionMatrix();
  }

  // ------------------------------------------------------------------ scene building
  /** Equirectangular clear-day sky (same colours as the video's HKU scene), pale grey below the horizon. */
  _skyTexture() {
    const W = 1024, H = 512;
    const c = document.createElement('canvas');
    c.width = W; c.height = H;
    const g = c.getContext('2d');
    const grad = g.createLinearGradient(0, 0, 0, H / 2);
    grad.addColorStop(0, '#73a1e6'); grad.addColorStop(0.7, '#a9c4ec'); grad.addColorStop(1, '#ccdbef');
    g.fillStyle = grad;
    g.fillRect(0, 0, W, H / 2);
    g.fillStyle = '#969896';
    g.fillRect(0, H / 2, W, H / 2);
    const tex = new THREE.CanvasTexture(c);
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.mapping = THREE.EquirectangularReflectionMapping;
    return tex;
  }

  /** Cylinder between two MuJoCo points. */
  _tube(a, b, r, mat, shadow = true) {
    const A = v3(a), B = v3(b);
    const m = new THREE.Mesh(new THREE.CylinderGeometry(r, r, A.distanceTo(B), 12), mat);
    m.position.copy(A).add(B).multiplyScalar(0.5);
    m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), B.clone().sub(A).normalize());
    m.castShadow = shadow;
    this.scene.add(m);
    return m;
  }

  _buildField() {
    // plain ground under everything until (or if never) the pitch model arrives
    const ground = new THREE.Mesh(new THREE.PlaneGeometry(600, 600), new THREE.MeshLambertMaterial({ color: 0x8f938f }));
    ground.rotation.x = -Math.PI / 2;
    ground.position.y = -0.2;
    this.scene.add(ground);
    // HKU pitch, already in the field frame (z up). The textures hold baked lighting, so they are drawn unlit
    // and without tone mapping; only the turf is lit, to receive the robot's shadow.
    // Fetched by hand (not GLTFLoader.load) because the hosted page stores it gzip-compressed.
    const pitchFailed = () => {
      console.info('assets/hku_field.glb not available: drawing a plain pitch instead');
      this._plainPitch();
    };
    fetch('assets/hku_field.glb')
      .then((r) => { if (!r.ok) throw new Error(`HTTP ${r.status}`); return r.arrayBuffer(); })
      .then(maybeGunzip)
      .then((buf) => new GLTFLoader().parseAsync(buf, 'assets/'))
      .then((gltf) => {
        gltf.scene.traverse((o) => {
          if (!o.isMesh) return;
          const old = o.material;
          if (o.name.startsWith('baked_turf_field')) {
            o.geometry.computeVertexNormals();
            o.material = new THREE.MeshLambertMaterial({ map: old.map, color: 0xffffff, side: THREE.DoubleSide });   // the OBJ winding faces down
            o.receiveShadow = true;
          } else {
            o.material = new THREE.MeshBasicMaterial({ map: old.map, color: old.map ? 0xffffff : old.color, toneMapped: false });
          }
          if (o.material.map) o.material.map.anisotropy = 8;
          old.dispose();
        });
        this.mj.add(gltf.scene);
      }).catch(pitchFailed);
    // home marker
    const home = new THREE.Mesh(new THREE.RingGeometry(0.16, 0.2, 40), new THREE.MeshBasicMaterial({ color: 0xc8ff00, transparent: true, opacity: 0.85 }));
    home.rotation.x = -Math.PI / 2;
    home.position.copy(v3([0, 0, 0.006]));
    this.scene.add(home);
    const arrow = new THREE.Mesh(new THREE.ConeGeometry(0.06, 0.16, 3), new THREE.MeshBasicMaterial({ color: 0xc8ff00 }));
    arrow.rotation.z = -Math.PI / 2;
    arrow.position.copy(v3([0.3, 0, 0.01]));
    this.scene.add(arrow);
  }

  /** Fallback when hku_field.glb is missing: green turf with white lines (goal line at GOAL.x, play towards +x). */
  _plainPitch() {
    const turf = new THREE.Mesh(new THREE.PlaneGeometry(70, 50), new THREE.MeshLambertMaterial({ color: 0x3f7f3a }));
    turf.rotation.x = -Math.PI / 2;
    turf.position.copy(v3([GOAL.x + 30, 0, -0.002]));
    turf.receiveShadow = true;
    this.scene.add(turf);
    const x0 = GOAL.x, L = 50, W = 34, z = 0.001;
    const lines = [
      [[x0, -W / 2], [x0, W / 2]], [[x0, -W / 2], [x0 + L, -W / 2]], [[x0, W / 2], [x0 + L, W / 2]],   // goal line, touch lines
      [[x0 + L, -W / 2], [x0 + L, W / 2]],                                                                // halfway line
      [[x0, -9.16], [x0 + 5.5, -9.16]], [[x0 + 5.5, -9.16], [x0 + 5.5, 9.16]], [[x0 + 5.5, 9.16], [x0, 9.16]],   // goal area
      [[x0, -20.16], [x0 + 16.5, -20.16]], [[x0 + 16.5, -20.16], [x0 + 16.5, 20.16]], [[x0 + 16.5, 20.16], [x0, 20.16]],
    ];
    const pts = [];
    for (const [p, q] of lines) pts.push(v3([p[0], p[1], z]), v3([q[0], q[1], z]));
    const seg = new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineBasicMaterial({ color: 0xffffff }));
    this.scene.add(seg);
  }

  _buildGoal() {
    // PVC-pipe goal as on the real set: frame, ground bars, slanted back supports, diamond net, LiDAR on the bar
    const { x, halfWidth: hw, height: h, depth: d } = GOAL;
    const post = new THREE.MeshStandardMaterial({ color: 0xf2f2f0, roughness: 0.35, metalness: 0.05 });
    const r = 0.035, back = x - d;
    for (const s of [-1, 1]) {
      this._tube([x, s * hw, 0], [x, s * hw, h], r, post);
      this._tube([x, s * hw, r], [back, s * hw, r], r, post);
      this._tube([x, s * hw, h], [back, s * hw, r], r * 0.8, post);
      const knee = new THREE.Mesh(new THREE.SphereGeometry(r * 1.25, 16, 12), post);
      knee.position.copy(v3([x, s * hw, h]));
      this.scene.add(knee);
    }
    this._tube([x, -hw, h], [x, hw, h], r, post);
    this._tube([back, -hw, r], [back, hw, r], r, post);
    const pts = [], step = 0.13;
    const top = [x, h], bot = [back, r], L = Math.hypot(top[0] - bot[0], top[1] - bot[1]);
    const P = (u, v) => [top[0] + (bot[0] - top[0]) * (v / L), u, top[1] + (bot[1] - top[1]) * (v / L)];
    for (let c = -hw - L; c <= hw + 1e-6; c += step) {
      for (const sg of [1, -1]) {
        const v0 = Math.max(0, -hw - c), v1 = Math.min(L, hw - c);
        if (v1 - v0 > 0.02) pts.push(P(sg * (c + v0), v0), P(sg * (c + v1), v1));
      }
    }
    for (const s of [-hw, hw]) {
      for (let xx = x - step; xx > back; xx -= step) pts.push([xx, s, r], [xx, s, h + ((r - h) * (x - xx)) / d]);
      for (let z = step; z < h; z += step) pts.push([x, s, z], [x - (d * (h - z)) / (h - r), s, z]);
    }
    const geo = new THREE.BufferGeometry().setFromPoints(pts.map(v3));
    this.scene.add(new THREE.LineSegments(geo, new THREE.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.6 })));
    const lidar = new THREE.Mesh(new THREE.CylinderGeometry(0.055, 0.055, 0.1, 20), new THREE.MeshStandardMaterial({ color: 0x0d0d10, roughness: 0.3, metalness: 0.4 }));
    lidar.position.copy(v3([x, 0, h + r + 0.05]));
    this.scene.add(lidar);
  }

  _buildGeoms(parent, ghost) {
    const m = this.sim.model;
    const out = [];
    const types = m.geom_type, groups = m.geom_group, sizes = m.geom_size, rgba = m.geom_rgba, dataid = m.geom_dataid;
    const meta = this.sim.meta;
    const ballGeom = (() => { for (let g = 0; g < m.ngeom; g++) if (m.geom_bodyid[g] === meta.ball_body) return g; return -1; })();
    const meshCache = new Map();
    const ghostMat = new THREE.MeshStandardMaterial({ color: 0x46e07a, transparent: true, opacity: 0.28, depthWrite: false, roughness: 0.6 });
    for (let g = 0; g < m.ngeom; g++) {
      const isBall = g === ballGeom;
      if (ghost && isBall) continue;
      if (!isBall && groups[g] !== 1) continue; // visual meshes only (group 1)
      let geo;
      const t = types[g];
      if (t === 7) {
        const id = dataid[g];
        if (!meshCache.has(id)) meshCache.set(id, this._meshGeometry(id));
        geo = meshCache.get(id);
      } else if (t === 2) geo = new THREE.SphereGeometry(sizes[3 * g], 32, 24);
      else if (t === 6) geo = new THREE.BoxGeometry(2 * sizes[3 * g], 2 * sizes[3 * g + 1], 2 * sizes[3 * g + 2]);
      else continue;
      let mat;
      if (ghost) mat = ghostMat;
      else if (isBall) mat = new THREE.MeshStandardMaterial({ map: this._ballTexture(), roughness: 0.5 });
      else {
        const col = new THREE.Color(rgba[4 * g], rgba[4 * g + 1], rgba[4 * g + 2]);
        const name = this.sim.mj.mj_id2name ? '' : '';
        void name;
        mat = new THREE.MeshStandardMaterial({ color: col.multiplyScalar(0.95), roughness: 0.45, metalness: 0.15 });
      }
      const mesh = new THREE.Mesh(geo, mat);
      mesh.matrixAutoUpdate = false;
      mesh.castShadow = !ghost;
      mesh.receiveShadow = !ghost;
      parent.add(mesh);
      out.push({ g, mesh });
    }
    return out;
  }

  _meshGeometry(id) {
    const m = this.sim.model;
    const va = m.mesh_vertadr[id], vn = m.mesh_vertnum[id];
    const fa = m.mesh_faceadr[id], fn = m.mesh_facenum[id];
    const pos = new Float32Array(m.mesh_vert.subarray(3 * va, 3 * (va + vn)));
    const idx = new Uint32Array(m.mesh_face.subarray(3 * fa, 3 * (fa + fn)));
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    geo.setIndex(new THREE.BufferAttribute(idx, 1));
    geo.computeVertexNormals();
    return geo;
  }

  _ballTexture() {
    const c = document.createElement('canvas');
    c.width = 512; c.height = 256;
    const g = c.getContext('2d');
    g.fillStyle = '#f7f7f7';
    g.fillRect(0, 0, 512, 256);
    g.fillStyle = '#1b1b1b';
    const pent = (cx, cy, r) => {
      g.beginPath();
      for (let i = 0; i < 5; i++) {
        const a = -Math.PI / 2 + (i * 2 * Math.PI) / 5;
        g.lineTo(cx + r * Math.cos(a), cy + r * Math.sin(a));
      }
      g.closePath();
      g.fill();
    };
    for (let i = 0; i < 6; i++) { pent(i * 86 + 40, 70, 22); pent(i * 86 + 83, 180, 22); }
    pent(256, 10, 30); pent(256, 250, 30);
    const tex = new THREE.CanvasTexture(c);
    tex.colorSpace = THREE.SRGBColorSpace;
    return tex;
  }

  _buildObsMarkers() {
    // noisy ball measurements fed to the Kalman filter (red dots)
    this.measN = 80;
    this.meas = new THREE.InstancedMesh(new THREE.SphereGeometry(0.015, 8, 6),
      new THREE.MeshBasicMaterial({ color: 0xff4d4d }), this.measN);
    this.meas.count = 0;
    this.meas.frustumCulled = false;
    this.scene.add(this.meas);
    // KF estimate of the ball (blue translucent sphere, ball-sized)
    this.kfBall = new THREE.Mesh(new THREE.SphereGeometry(0.11, 20, 14),
      new THREE.MeshBasicMaterial({ color: 0x29b6ff, transparent: true, opacity: 0.35, depthWrite: false }));
    this.kfBall.visible = false;
    this.scene.add(this.kfBall);
    // 1-sigma ellipse of the predicted intercept on the save plane (y, z)
    const pts = [];
    for (let i = 0; i <= 64; i++) { const a = (i / 64) * 2 * Math.PI; pts.push(new THREE.Vector3(Math.cos(a), Math.sin(a), 0)); }
    this.kfEllipse = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts),
      new THREE.LineBasicMaterial({ color: 0x29b6ff }));
    this.kfEllipse.visible = false;
    this.scene.add(this.kfEllipse);
    // live sensor: points rejected as "still in the hand" (orange), predicted arcs, and the
    // comparison filter that was fed the hand phase (grey)
    this.handN = 160;
    this.hand = new THREE.InstancedMesh(new THREE.SphereGeometry(0.013, 8, 6),
      new THREE.MeshBasicMaterial({ color: 0xffa02e }), this.handN);
    this.hand.count = 0;
    this.hand.frustumCulled = false;
    this.scene.add(this.hand);
    const arcLine = (color, dashed) => {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(64 * 3), 3));
      const mat = dashed ? new THREE.LineDashedMaterial({ color, dashSize: 0.06, gapSize: 0.05 }) : new THREE.LineBasicMaterial({ color });
      const l = new THREE.Line(geo, mat);
      l.frustumCulled = false;
      l.visible = false;
      this.scene.add(l);
      return l;
    };
    this.kfArc = arcLine(0x29b6ff, false);
    this.naiveArc = arcLine(0xc0c6cf, true);
    this.naiveEllipse = new THREE.Line(this.kfEllipse.geometry, new THREE.LineDashedMaterial({ color: 0xc0c6cf, dashSize: 0.04, gapSize: 0.03 }));
    this.naiveEllipse.computeLineDistances();
    this.naiveEllipse.visible = false;
    this.scene.add(this.naiveEllipse);
  }

  _buildAim() {
    // game-style throw preview: dashed yellow flight path, release point (ball ghost + pole + ground
    // ring) and where the ball crosses the save plane
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(400 * 3), 3));
    this.aimLine = new THREE.Line(geo, new THREE.LineDashedMaterial({ color: 0xc8ff00, dashSize: 0.1, gapSize: 0.07 }));
    this.aimLine.frustumCulled = false;
    this.aim = new THREE.Group();
    this.aimBall = new THREE.Mesh(new THREE.SphereGeometry(0.11, 20, 14),
      new THREE.MeshBasicMaterial({ color: 0xc8ff00, transparent: true, opacity: 0.45, depthWrite: false }));
    this.aimPole = new THREE.Mesh(new THREE.CylinderGeometry(0.008, 0.008, 1, 6), new THREE.MeshBasicMaterial({ color: 0xc8ff00 }));
    this.aimRing = new THREE.Mesh(new THREE.RingGeometry(0.22, 0.27, 40), new THREE.MeshBasicMaterial({ color: 0xc8ff00, transparent: true, opacity: 0.8, side: THREE.DoubleSide }));
    this.aimRing.rotation.x = -Math.PI / 2;
    this.aimCross = new THREE.Mesh(new THREE.TorusGeometry(0.09, 0.012, 8, 32), new THREE.MeshBasicMaterial({ color: 0xc8ff00 }));
    this.aimCross.rotation.y = Math.PI / 2;
    this.aim.add(this.aimLine, this.aimBall, this.aimPole, this.aimRing, this.aimCross);
    this.aim.visible = false;
    this.scene.add(this.aim);
  }

  /** aim: {p0, pts, cross: [x,y,z] | null} or null (hide). */
  setAim(aim) {
    if (!this.aim) this._buildAim();
    if (!aim) { this.aim.visible = false; return; }
    this.aim.visible = true;
    const a = this.aimLine.geometry.attributes.position.array;
    const n = Math.min(aim.pts.length, 400);
    for (let i = 0; i < n; i++) { const t = v3(aim.pts[i]); a[3 * i] = t.x; a[3 * i + 1] = t.y; a[3 * i + 2] = t.z; }
    this.aimLine.geometry.attributes.position.needsUpdate = true;
    this.aimLine.geometry.setDrawRange(0, n);
    this.aimLine.computeLineDistances();
    const p0 = aim.p0;
    this.aimBall.position.copy(v3(p0));
    this.aimPole.position.copy(v3([p0[0], p0[1], p0[2] / 2]));
    this.aimPole.scale.set(1, Math.max(p0[2], 0.01), 1);
    this.aimRing.position.copy(v3([p0[0], p0[1], 0.006]));
    this.aimCross.visible = !!aim.cross;
    if (aim.cross) this.aimCross.position.copy(v3(aim.cross));
  }

  _setArc(line, pts) {
    if (!pts || pts.length < 2) { line.visible = false; return; }
    const a = line.geometry.attributes.position.array;
    const n = Math.min(pts.length, 64);
    for (let i = 0; i < 64; i++) { const t = v3(pts[Math.min(i, n - 1)]); a[3 * i] = t.x; a[3 * i + 1] = t.y; a[3 * i + 2] = t.z; }
    line.geometry.attributes.position.needsUpdate = true;
    line.geometry.setDrawRange(0, n);
    if (line.material.isLineDashedMaterial) line.computeLineDistances();
    line.visible = true;
  }

  _setEllipse(e, plane, sig) {
    if (!plane) { e.visible = false; return; }
    e.visible = true;
    e.position.copy(v3(plane));
    e.rotation.set(0, Math.PI / 2, 0);
    e.scale.set(Math.max(sig[0], 0.01), Math.max(sig[1], 0.01), 1);
  }

  /**
   * obs: {meas: [[x,y,z]...], kfPos, kfPlane, sigmaYZ: [sy, sz]} or null; live sensor extras:
   * hand: [[x,y,z]...] (rejected), arc: [[x,y,z]...] (KF prediction to the plane),
   * naive: {plane, sigmaYZ, arc} (comparison filter fed the hand phase).
   */
  setBallObs(obs) {
    const m4 = new THREE.Matrix4();
    const hand = (obs && obs.hand) ? obs.hand.slice(-this.handN) : [];
    hand.forEach((p, i) => { m4.makeTranslation(v3(p)); this.hand.setMatrixAt(i, m4); });
    this.hand.count = hand.length;
    this.hand.instanceMatrix.needsUpdate = true;
    this._setArc(this.kfArc, obs && obs.arc);
    this._setArc(this.naiveArc, obs && obs.naive && obs.naive.arc);
    this._setEllipse(this.naiveEllipse, obs && obs.naive && obs.naive.plane, obs && obs.naive && obs.naive.sigmaYZ);
    if (!obs) { this.meas.count = 0; this.kfBall.visible = false; this.kfEllipse.visible = false; return; }
    const m = new THREE.Matrix4();
    const pts = obs.meas.slice(-this.measN);
    pts.forEach((p, i) => { m.makeTranslation(v3(p)); this.meas.setMatrixAt(i, m); });
    this.meas.count = pts.length;
    this.meas.instanceMatrix.needsUpdate = true;
    if (obs.kfPos) { this.kfBall.visible = true; this.kfBall.position.copy(v3(obs.kfPos)); } else this.kfBall.visible = false;
    if (obs.kfPlane) {
      // ellipse lies in the world y-z plane (MuJoCo) = three's (-z, y) plane
      this.kfEllipse.visible = true;
      this.kfEllipse.position.copy(v3(obs.kfPlane));
      this.kfEllipse.rotation.set(0, Math.PI / 2, 0);
      this.kfEllipse.scale.set(Math.max(obs.sigmaYZ[0], 0.01), Math.max(obs.sigmaYZ[1], 0.01), 1);
    } else this.kfEllipse.visible = false;
  }

  _buildMarkers() {
    this._buildObsMarkers();
    // chosen target on the save plane
    this.target = new THREE.Mesh(new THREE.TorusGeometry(0.12, 0.012, 8, 40),
      new THREE.MeshBasicMaterial({ color: 0xff5050 }));
    this.target.visible = false;
    this.scene.add(this.target);
    // Kalman-filter predicted intercept
    this.kf = new THREE.Mesh(new THREE.SphereGeometry(0.05, 16, 12),
      new THREE.MeshBasicMaterial({ color: 0x29b6ff, transparent: true, opacity: 0.8 }));
    this.kf.visible = false;
    this.scene.add(this.kf);
    // ball trail
    this.trailN = 90;
    this.trail = [];
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(this.trailN * 3), 3));
    this.trailLine = new THREE.Line(geo, new THREE.LineBasicMaterial({ color: 0xfff2a8, transparent: true, opacity: 0.8 }));
    this.trailLine.frustumCulled = false;
    this.scene.add(this.trailLine);
    // walk goal path (robot -> home)
    const pg = new THREE.BufferGeometry();
    pg.setAttribute('position', new THREE.BufferAttribute(new Float32Array(6), 3));
    this.pathLine = new THREE.Line(pg, new THREE.LineDashedMaterial({ color: 0xc8ff00, dashSize: 0.08, gapSize: 0.06 }));
    this.pathLine.frustumCulled = false;
    this.pathLine.visible = false;
    this.scene.add(this.pathLine);
  }

  // ------------------------------------------------------------------ per frame
  _sync(list, data) {
    const xp = data.geom_xpos, xm = data.geom_xmat;
    for (const { g, mesh } of list) {
      const p = 3 * g, r = 9 * g;
      mesh.matrix.set(
        xm[r], xm[r + 1], xm[r + 2], xp[p],
        xm[r + 3], xm[r + 4], xm[r + 5], xp[p + 1],
        xm[r + 6], xm[r + 7], xm[r + 8], xp[p + 2],
        0, 0, 0, 1,
      );
      mesh.matrixWorldNeedsUpdate = true;
    }
  }

  /** Pose the reference ghost (qpos for the full model) or hide it (null). */
  setGhost(qpos) {
    if (!qpos) { if (this.ghost) this.ghost.visible = false; return; }
    const mj = this.sim.mj;
    if (!this.ghostData) {
      this.ghostData = new mj.MjData(this.sim.model);
      this.ghost = new THREE.Group();
      this.ghostGeoms = this._buildGeoms(this.ghost, true);
      this.mj.add(this.ghost);
    }
    const q = this.ghostData.qpos;
    for (let i = 0; i < qpos.length; i++) q[i] = qpos[i];
    mj.mj_kinematics(this.sim.model, this.ghostData);
    this._sync(this.ghostGeoms, this.ghostData);
    this.ghost.visible = true;
  }

  update({ target = null, kf = null, path = null } = {}) {
    this._sync(this.geoms, this.sim.data);
    if (target) { this.target.visible = true; this.target.position.copy(v3(target)); this.target.rotation.y = Math.PI / 2; }
    else this.target.visible = false;
    if (kf) { this.kf.visible = true; this.kf.position.copy(v3(kf)); } else this.kf.visible = false;
    // trail
    const b = this.sim.ballPos();
    const moving = Math.hypot(...this.sim.ballVel()) > 0.5;
    const lastP = this.trail[this.trail.length - 1];
    if (lastP && Math.hypot(b[0] - lastP[0], b[1] - lastP[1], b[2] - lastP[2]) > 0.5) this.trail.length = 0; // teleported
    if (moving) this.trail.push(b); else if (this.trail.length) this.trail.shift();
    if (this.trail.length > this.trailN) this.trail.shift();
    const arr = this.trailLine.geometry.attributes.position.array;
    for (let i = 0; i < this.trailN; i++) {
      const p = this.trail[Math.min(i, this.trail.length - 1)] || b;
      const t = v3(p);
      arr[3 * i] = t.x; arr[3 * i + 1] = t.y; arr[3 * i + 2] = t.z;
    }
    this.trailLine.geometry.attributes.position.needsUpdate = true;
    this.trailLine.visible = this.trail.length > 1;
    if (path) {
      const a = this.pathLine.geometry.attributes.position.array;
      const A = v3([path[0][0], path[0][1], 0.01]), B = v3([path[1][0], path[1][1], 0.01]);
      a.set([A.x, A.y, A.z, B.x, B.y, B.z]);
      this.pathLine.geometry.attributes.position.needsUpdate = true;
      this.pathLine.computeLineDistances();
      this.pathLine.visible = true;
    } else this.pathLine.visible = false;
    // camera
    const root = this.sim.rootPos();
    if (this.camMode === 'follow') {
      const t = v3([root[0], root[1], Math.max(root[2], 0.3)]);
      const d = t.clone().sub(this.controls.target);
      this.controls.target.add(d.multiplyScalar(0.08));
      this.camera.position.add(d);
    }
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }

  setCamera(mode) {
    this.camMode = mode;
    const presets = {
      broadcast: { pos: [4.4, -2.2, 1.9], at: [-0.1, 0, 0.5] },
      shooter: { pos: [5.5, 0, 1.3], at: [0, 0, 0.6] },
      goal: { pos: [-2.6, 0.6, 1.5], at: [1.5, 0, 0.4] },
      side: { pos: [0.6, 4.2, 1.3], at: [0.3, 0, 0.45] },
      follow: { pos: [2.6, -2.4, 1.6], at: [0, 0, 0.4] },
      wide: { pos: [2.3, -5.6, 2.1], at: [2.0, 0, 0.6] },   // robot + thrower (live sensor)
    };
    const p = presets[mode];
    if (!p) return;
    const root = this.sim ? this.sim.rootPos() : [0, 0, 0];
    const off = mode === 'follow' ? [root[0], root[1], 0] : [0, 0, 0];
    this.camera.position.copy(v3([p.pos[0] + off[0], p.pos[1] + off[1], p.pos[2]]));
    this.controls.target.copy(v3([p.at[0] + off[0], p.at[1] + off[1], p.at[2]]));
    this.controls.update();
  }
}
