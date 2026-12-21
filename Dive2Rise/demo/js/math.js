// Small vector / quaternion helpers. Quaternions are [w, x, y, z] (MuJoCo / mjlab order).

export const PI = Math.PI;

export function wrap(a) {
  return ((a + PI) % (2 * PI) + 2 * PI) % (2 * PI) - PI;
}

export function clamp(x, lo, hi) {
  return x < lo ? lo : x > hi ? hi : x;
}

export function quatMul(a, b) {
  const [w1, x1, y1, z1] = a;
  const [w2, x2, y2, z2] = b;
  return [
    w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
    w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
    w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
  ];
}

export function quatConj(q) {
  return [q[0], -q[1], -q[2], -q[3]];
}

export function quatNormalize(q) {
  const n = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

/** Row-major 3x3 rotation matrix (body -> world) of a unit quaternion. */
export function quatToMat(q) {
  const [w, x, y, z] = q;
  return [
    1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
    2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
    2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
  ];
}

/** R v (R row-major 3x3). */
export function matVec(R, v) {
  return [
    R[0] * v[0] + R[1] * v[1] + R[2] * v[2],
    R[3] * v[0] + R[4] * v[1] + R[5] * v[2],
    R[6] * v[0] + R[7] * v[1] + R[8] * v[2],
  ];
}

/** R^T v. */
export function matTVec(R, v) {
  return [
    R[0] * v[0] + R[3] * v[1] + R[6] * v[2],
    R[1] * v[0] + R[4] * v[1] + R[7] * v[2],
    R[2] * v[0] + R[5] * v[1] + R[8] * v[2],
  ];
}

export function matMul(A, B) {
  const C = new Array(9);
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      C[i * 3 + j] = A[i * 3] * B[j] + A[i * 3 + 1] * B[3 + j] + A[i * 3 + 2] * B[6 + j];
    }
  }
  return C;
}

export function matT(A) {
  return [A[0], A[3], A[6], A[1], A[4], A[7], A[2], A[5], A[8]];
}

export function quatRotate(q, v) {
  return matVec(quatToMat(q), v);
}

export function quatRotateInv(q, v) {
  return matTVec(quatToMat(q), v);
}

/** Yaw of a quaternion (ZYX convention), as mm_k1.yaw_of. */
export function yawOf(q) {
  const [w, x, y, z] = q;
  return Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
}

export function quatZ(a) {
  return [Math.cos(a / 2), 0, 0, Math.sin(a / 2)];
}

/** Rodrigues: rotation vector -> row-major 3x3. */
export function rotvecToMat(v) {
  const th = Math.max(Math.hypot(v[0], v[1], v[2]), 1e-9);
  const [x, y, z] = [v[0] / th, v[1] / th, v[2] / th];
  const s = Math.sin(th);
  const c = 1 - Math.cos(th);
  const K = [0, -z, y, z, 0, -x, -y, x, 0];
  const KK = matMul(K, K);
  const out = new Array(9);
  for (let i = 0; i < 9; i++) out[i] = (i % 4 === 0 ? 1 : 0) + s * K[i] + c * KK[i];
  return out;
}

/** Nearest rotation matrix (polar decomposition by Newton iterations; replaces the SVD). */
export function orthonormalize(R) {
  let X = R.slice();
  for (let it = 0; it < 3; it++) {
    const Xi = matInv3(matT(X));
    for (let i = 0; i < 9; i++) X[i] = 0.5 * (X[i] + Xi[i]);
  }
  return X;
}

export function matInv3(m) {
  const [a, b, c, d, e, f, g, h, i] = m;
  const A = e * i - f * h, B = -(d * i - f * g), C = d * h - e * g;
  const det = a * A + b * B + c * C;
  const inv = 1 / det;
  return [
    A * inv, -(b * i - c * h) * inv, (b * f - c * e) * inv,
    B * inv, (a * i - c * g) * inv, -(a * f - c * d) * inv,
    C * inv, -(a * h - b * g) * inv, (a * e - b * d) * inv,
  ];
}

/** Seeded PRNG (mulberry32) with a Box-Muller normal sampler. */
export class Rng {
  constructor(seed = 1) {
    this.s = seed >>> 0;
    this.spare = null;
  }
  uniform() {
    let t = (this.s = (this.s + 0x6d2b79f5) >>> 0);
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }
  range(lo, hi) {
    return lo + (hi - lo) * this.uniform();
  }
  normal() {
    if (this.spare !== null) {
      const s = this.spare;
      this.spare = null;
      return s;
    }
    let u = 0;
    while (u <= 1e-12) u = this.uniform();
    const v = this.uniform();
    const r = Math.sqrt(-2 * Math.log(u));
    this.spare = r * Math.sin(2 * PI * v);
    return r * Math.cos(2 * PI * v);
  }
}
