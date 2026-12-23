// Renderer (render.js) + the Unitree G1's visual meshes (kept out of the physics model).
import * as THREE from 'three';
import { Renderer } from './render.js';
import { quatMul, matVec, quatToMat } from './math.js';

export class DuelRenderer extends Renderer {
  constructor(container, sim, duel, visualBytes) {
    super(container, sim);
    this.duel = duel;
    this.g1 = new THREE.Group();
    this.mj.add(this.g1);
    this.g1Geoms = this._buildG1(duel.g1.meta.visual, visualBytes);
    // shadows over the whole K1 - G1 stretch
    this.scene.traverse((o) => {
      if (!o.isDirectionalLight) return;
      const c = o.shadow.camera;
      c.left = -11; c.right = 11; c.top = 11; c.bottom = -11;
      o.shadow.mapSize.set(4096, 4096);
      c.updateProjectionMatrix();
    });
    this.setCamera('duel');
  }

  _buildG1(visual, bytes) {
    const geos = visual.meshes.map(({ v, nv, f, nf }) => {
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(bytes, v, 3 * nv), 3));
      g.setIndex(new THREE.BufferAttribute(new Uint32Array(bytes, f, 3 * nf), 1));
      g.computeVertexNormals();
      return g;
    });
    return visual.geoms.map((e) => {
      const dark = e.rgb[0] < 0.5;
      const mesh = new THREE.Mesh(geos[e.mesh], new THREE.MeshStandardMaterial({ color: dark ? 0x1b1d20 : 0xc9ccd1, roughness: 0.42, metalness: 0.25 }));
      mesh.castShadow = true; mesh.receiveShadow = true;
      this.g1.add(mesh);
      return { ...e, node: mesh };
    });
  }

  update(opts) {
    const d = this.duel.g1.data;
    for (const { body: b, pos, quat, node } of this.g1Geoms) {
      const q = [d.xquat[4 * b], d.xquat[4 * b + 1], d.xquat[4 * b + 2], d.xquat[4 * b + 3]];
      const o = matVec(quatToMat(q), pos), w = quatMul(q, quat);
      node.position.set(d.xpos[3 * b] + o[0], d.xpos[3 * b + 1] + o[1], d.xpos[3 * b + 2] + o[2]);
      node.quaternion.set(w[1], w[2], w[3], w[0]);
    }
    super.update(opts);
  }

  setCamera(mode) {
    const D = this.duel ? this.duel.cfg.dist : 8;
    const mjv = (p) => new THREE.Vector3(p[0], p[2], -p[1]);
    // side-on, goal and G1 (D + 3.6 m) both in view; the camera stays inside the fence and widens its lens instead
    const base = 42, need = D / 2 + 1.8;
    const far = Math.min(need / (Math.tan((base * Math.PI) / 360) * this.camera.aspect) + 1.2, 13);
    this.camera.fov = mode === 'duel' ? Math.max(base, (360 / Math.PI) * Math.atan(need / (far - 1.2) / this.camera.aspect)) : base;
    this.camera.updateProjectionMatrix();
    const presets = {
      duel: { pos: [D / 2 + 1.2, -far, 1.6 + far * 0.12], at: [D / 2 + 0.35, 0, 0.7] },
      kicker: { pos: [D + 4.2, 1.5, 1.9], at: [D * 0.35, 0, 0.6] },
      keeper: { pos: [-2.9, 0.7, 1.7], at: [D * 0.6, 0, 0.45] },
      save: { pos: [3.9, -2.4, 1.5], at: [0, 0, 0.5] },
    };
    const p = presets[mode];
    if (!p) { super.setCamera(mode); return; }
    this.camMode = mode;
    this.camera.position.copy(mjv(p.pos));
    this.controls.target.copy(mjv(p.at));
    this.controls.update();
  }
}
