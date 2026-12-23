// Goal frame + net, one geometry for physics and drawing (render.js). The frame is real MuJoCo geoms
// (tools/build_scene.py: add_goal, built from GOAL in field.js); the net is handled here, once per physics
// step: three flat panels (slanted back, two side triangles) that take the ball's speed along their normal.
import { GOAL } from './field.js';

const { x, halfWidth: hw, height: h, depth: d, tube: r } = GOAL, back = x - d;

/** Pipes [from, to, radius]; build_scene.py: add_goal makes the same ones. */
export const FRAME = [[[x, -hw, h], [x, hw, h], r], [[back, -hw, r], [back, hw, r], r]];
for (const s of [-hw, hw]) FRAME.push([[x, s, 0], [x, s, h], r], [[x, s, r], [back, s, r], r], [[x, s, h], [back, s, r], 0.8 * r]);

const L = Math.hypot(d, h - r);
// back panel: normal n, any point p; inside(q) = the point q of the plane lies on the net
const PANELS = [
  { n: [(h - r) / L, 0, -d / L], p: [x, 0, h], inside: (q) => Math.abs(q[1]) <= hw && q[2] >= 0 && q[2] <= h },
  ...[-hw, hw].map((s) => ({ n: [0, 1, 0], p: [x, s, 0], inside: (q) => q[0] <= x && q[2] >= 0 && q[2] <= r + ((h - r) * (q[0] - back)) / d })),
];
const NET = { restitution: 0.05, friction: 0.4, drag: 3 }; // drag: 1/s, once the ball has been in the net

const dist = (n, p, q) => n[0] * (q[0] - p[0]) + n[1] * (q[1] - p[1]) + n[2] * (q[2] - p[2]);

/**
 * Ball (radius R) against the net after one physics step from `prev` to `pos`; works from both sides.
 * Returns the corrected { pos, vel } or null when the ball does not touch the net.
 */
export function netContact(prev, pos, vel, R) {
  if (pos[0] > x + R || pos[0] < back - 3 || pos[2] > h + R) return null; // nowhere near
  let hit = false;
  pos = pos.slice(); vel = vel.slice();
  for (const { n, p, inside } of PANELS) {
    const s0 = dist(n, p, prev), side = s0 >= 0 ? 1 : -1, s = side * dist(n, p, pos);
    if (s >= R) continue;
    // where the ball meets the plane: the crossing point if its centre went through, else its projection
    const a = s < 0 ? Math.abs(s0) / (Math.abs(s0) - s) : 1;
    const c = [0, 1, 2].map((i) => prev[i] + a * (pos[i] - prev[i])), sc = dist(n, p, c);
    if (!inside(c.map((v, i) => v - sc * n[i]))) continue;
    hit = true;
    for (let i = 0; i < 3; i++) pos[i] += side * (R - s) * n[i];
    const vn = side * (vel[0] * n[0] + vel[1] * n[1] + vel[2] * n[2]);
    if (vn >= 0) continue;
    const t = vel.map((v, i) => v - side * vn * n[i]), vt = Math.hypot(...t);
    const k = vt > 1e-9 ? Math.max(0, 1 - (NET.friction * -vn) / vt) : 0;
    vel = t.map((v, i) => k * v - side * NET.restitution * vn * n[i]);
  }
  return hit ? { pos, vel } : null;
}

/** The loose net lies on a ball in the goal: speed factor for one step of dt (1 = ball not in the goal). */
export function netDrag(q, dt) {
  const inGoal = q[0] < x && q[0] > back && Math.abs(q[1]) < hw && q[2] < h + ((r - h) * (x - q[0])) / d;
  return inGoal ? Math.exp(-NET.drag * dt) : 1;
}

/** Ball touches a pipe of the frame. */
export function onFrame(q, R) {
  return FRAME.some(([a, b, rad]) => {
    const u = b.map((v, i) => v - a[i]), w = q.map((v, i) => v - a[i]);
    const t = Math.min(Math.max((u[0] * w[0] + u[1] * w[1] + u[2] * w[2]) / (u[0] ** 2 + u[1] ** 2 + u[2] ** 2), 0), 1);
    return Math.hypot(...w.map((v, i) => v - t * u[i])) < R + rad;
  });
}
