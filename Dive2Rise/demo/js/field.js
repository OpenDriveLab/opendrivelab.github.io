// Field geometry shared by the director (outcome), the renderer and the UI (MuJoCo frame, metres).
// The robot's home is the origin facing +x; shots come from +x. The save plane of the training
// task is x = 0.1; shots were sampled with |y| <= 1.35, z in [0.25, 1.30] at that plane.
export const GOAL = { x: -0.6, halfWidth: 1.4, height: 1.4, depth: 0.6, tube: 0.035 }; // tube: pipe radius. Read by tools/build_scene.py too: rebuild both .mjb after a change
export const TRAINED = { y: [-1.35, 1.35], z: [0.25, 1.30], flight: [0.65, 1.5] };

// Effective save region of the oneshot2 policy (grid evaluation of the training task, 8 shots
// per point, all three speed bands): z <= 0.9 m saves 0.88-1.00 at every |y| <= 1.3 m; at z = 1.1 m
// only |y| <= 0.7 m stays at 0.8-1.0 (the far corners drop to 0-0.6); z = 1.3 m is 0.38-0.55.
// Two rectangles: the low band over the full width, the high band in the middle.
export const EFFECTIVE = [
  { y: [-1.3, 1.3], z: [0.25, 0.9] },
  { y: [-0.7, 0.7], z: [0.9, 1.1] },
];

export function inEffective(y, z) {
  return EFFECTIVE.some((r) => y >= r.y[0] && y <= r.y[1] && z >= r.z[0] && z <= r.z[1]);
}

/** Nearest point of the effective region. */
export function clampEffective(y, z) {
  let best = null, bd = Infinity;
  for (const r of EFFECTIVE) {
    const cy = Math.min(Math.max(y, r.y[0]), r.y[1]);
    const cz = Math.min(Math.max(z, r.z[0]), r.z[1]);
    const d = (cy - y) ** 2 + (cz - z) ** 2;
    if (d < bd) { bd = d; best = { y: cy, z: cz }; }
  }
  return best;
}

/** Uniform sample over the effective region (area-weighted). */
export function sampleEffective(rng) {
  const area = EFFECTIVE.map((r) => (r.y[1] - r.y[0]) * (r.z[1] - r.z[0]));
  let u = rng.uniform() * area.reduce((a, b) => a + b, 0);
  let r = EFFECTIVE[EFFECTIVE.length - 1];
  for (let i = 0; i < EFFECTIVE.length; i++) { if (u < area[i]) { r = EFFECTIVE[i]; break; } u -= area[i]; }
  return { y: rng.range(r.y[0], r.y[1]), z: rng.range(r.z[0], r.z[1]) };
}
