import { IDENTITY, type Vec3 } from './math';
import { capsuleBetween, type Solid } from './parts';

/** Straight flight. Riser k's face is at x = (k-1) * run; the last riser leads to a landing. */
export interface StairSpec {
  risers: number;
  rise: number;
  run: number;
  width: number;
  /** How far each tread overhangs the riser below it. */
  nosing: number;
  treadThickness: number;
  wallLeft: boolean;
  wallRight: boolean;
  railLeft: boolean;
  railRight: boolean;
  /** Rail centre above the line of nosings. */
  railHeight: number;
  /** Rail centre to the edge of the stairs. */
  railInset: number;
}

export const INCH = 0.0254;

export const defaultStairs = (): StairSpec => ({
  risers: 7,
  rise: 7.75 * INCH,
  run: 10 * INCH,
  width: 36 * INCH,
  nosing: 1 * INCH,
  treadThickness: 0.03,
  wallLeft: true,
  wallRight: false,
  railLeft: true,
  railRight: false,
  railHeight: 36 * INCH,
  railInset: 0.07,
});

export interface Obstacle extends Solid {
  name: string;
  kind: 'floor' | 'tread' | 'riser' | 'wall' | 'rail' | 'box';
}

const LANDING_DEPTH = 1.5;
const FLOOR_BEFORE = 2.5;

const box = (min: Vec3, max: Vec3): Solid => ({
  shape: { type: 'box', half: [(max[0] - min[0]) / 2, (max[1] - min[1]) / 2, (max[2] - min[2]) / 2] },
  frame: { p: [(max[0] + min[0]) / 2, (max[1] + min[1]) / 2, (max[2] + min[2]) / 2], r: IDENTITY },
});

export function buildStairs(s: StairSpec): Obstacle[] {
  const w = s.width / 2;
  const end = (s.risers - 1) * s.run + LANDING_DEPTH;
  const out: Obstacle[] = [
    { name: 'floor', kind: 'floor', ...box([-FLOOR_BEFORE, -2, -0.1], [end, 2, 0]) },
  ];
  for (let k = 1; k <= s.risers; k++) {
    const front = (k - 1) * s.run;
    const back = k === s.risers ? end : k * s.run;
    const top = k * s.rise;
    const name = k === s.risers ? 'landing' : `step ${k}`;
    out.push({ name, kind: 'tread', ...box([front - s.nosing, -w, top - s.treadThickness], [back, w, top]) });
    out.push({ name: `${name} riser`, kind: 'riser', ...box([front, -w, 0], [back, w, top - s.treadThickness]) });
  }
  const wallTop = s.risers * s.rise + 2;
  if (s.wallLeft) out.push({ name: 'left wall', kind: 'wall', ...box([-FLOOR_BEFORE, w, 0], [end, w + 0.05, wallTop]) });
  if (s.wallRight) out.push({ name: 'right wall', kind: 'wall', ...box([-FLOOR_BEFORE, -w - 0.05, 0], [end, -w, wallTop]) });
  const rail = (name: string, y: number) => out.push({
    name,
    kind: 'rail',
    ...capsuleBetween(
      [-s.nosing, y, s.rise + s.railHeight],
      [(s.risers - 1) * s.run - s.nosing, y, s.risers * s.rise + s.railHeight],
      0.02,
    ),
  });
  if (s.railLeft) rail('left rail', w - s.railInset);
  if (s.railRight) rail('right rail', -w + s.railInset);
  return out;
}

/**
 * The same stairs with `extra` more steps below and above, and no floor: for drawing a climb that never ends.
 * Every step of the original flight is where it was.
 */
export function endlessStairs(s: StairSpec, extra: number): Obstacle[] {
  return buildStairs({ ...s, risers: s.risers + 2 * extra }).filter((o) => o.kind !== 'floor').map((o) => ({
    ...o, frame: { ...o.frame, p: [o.frame.p[0] - extra * s.run, o.frame.p[1], o.frame.p[2] - extra * s.rise] },
  }));
}

/** Height of the surface under (x, y). Beside the stairs that is the lower floor. */
export function heightAt(s: StairSpec, x: number, y: number): number {
  if (Math.abs(y) > s.width / 2) return 0;
  return s.rise * Math.max(0, Math.min(s.risers, Math.floor((x + s.nosing) / s.run) + 1));
}

/** Middle of the part of tread k that is not overhung by the step above. */
export const treadCentre = (s: StairSpec, k: number) => (k - 0.5) * s.run - s.nosing;
