// Minimal vector/rotation helpers. World frame: +X up the stairs, +Y to the left, +Z up.
// Units are metres and radians everywhere in core.

export type Vec3 = [number, number, number];
/** Rotation stored as its three column vectors (the local X, Y, Z axes). */
export type Rot = [Vec3, Vec3, Vec3];
export interface Frame { p: Vec3; r: Rot }

export const DEG = Math.PI / 180;

export const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const scale = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
export const dot = (a: Vec3, b: Vec3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a: Vec3, b: Vec3): Vec3 => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
export const norm = (a: Vec3) => Math.hypot(a[0], a[1], a[2]);
export const unit = (a: Vec3): Vec3 => scale(a, 1 / norm(a));
export const dist = (a: Vec3, b: Vec3) => norm(sub(a, b));
export const lerp = (a: number, b: number, t: number) => a + (b - a) * t;
export const lerp3 = (a: Vec3, b: Vec3, t: number): Vec3 =>
  [lerp(a[0], b[0], t), lerp(a[1], b[1], t), lerp(a[2], b[2], t)];

export const IDENTITY: Rot = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];

/** Local direction to world. */
export const rotate = (r: Rot, v: Vec3): Vec3 =>
  add(add(scale(r[0], v[0]), scale(r[1], v[1])), scale(r[2], v[2]));
/** World direction to local. */
export const unrotate = (r: Rot, v: Vec3): Vec3 => [dot(r[0], v), dot(r[1], v), dot(r[2], v)];

/** Rz(yaw) * Ry(pitch) * Rx(roll) */
export function rotFromYpr(yaw: number, pitch: number, roll: number): Rot {
  const [cy, sy, cp, sp, cr, sr] =
    [Math.cos(yaw), Math.sin(yaw), Math.cos(pitch), Math.sin(pitch), Math.cos(roll), Math.sin(roll)];
  return [
    [cy * cp, sy * cp, -sp],
    [cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr],
    [cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr],
  ];
}

/** A right-handed rotation whose Y axis is the given direction (capsules and cylinders lie along Y). */
export function rotWithY(dir: Vec3): Rot {
  const y = unit(dir);
  const x = unit(cross(y, Math.abs(y[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0]));
  return [x, y, cross(x, y)];
}

export interface Quat { x: number; y: number; z: number; w: number }

export function toQuat([a, b, c]: Rot): Quat {
  const trace = a[0] + b[1] + c[2];
  if (trace > 0) {
    const s = Math.sqrt(trace + 1) * 2;
    return { w: s / 4, x: (b[2] - c[1]) / s, y: (c[0] - a[2]) / s, z: (a[1] - b[0]) / s };
  }
  if (a[0] > b[1] && a[0] > c[2]) {
    const s = Math.sqrt(1 + a[0] - b[1] - c[2]) * 2;
    return { w: (b[2] - c[1]) / s, x: s / 4, y: (b[0] + a[1]) / s, z: (c[0] + a[2]) / s };
  }
  if (b[1] > c[2]) {
    const s = Math.sqrt(1 + b[1] - a[0] - c[2]) * 2;
    return { w: (c[0] - a[2]) / s, x: (b[0] + a[1]) / s, y: s / 4, z: (c[1] + b[2]) / s };
  }
  const s = Math.sqrt(1 + c[2] - a[0] - b[1]) * 2;
  return { w: (a[1] - b[0]) / s, x: (c[0] + a[2]) / s, y: (c[1] + b[2]) / s, z: s / 4 };
}

/** Wrap to (-pi, pi]. */
export function wrap(a: number): number {
  const w = a % (2 * Math.PI);
  return w > Math.PI ? w - 2 * Math.PI : w <= -Math.PI ? w + 2 * Math.PI : w;
}
/** The angle equivalent to `a` that is nearest to `ref`. */
export const nearest = (a: number, ref: number) => ref + wrap(a - ref);
