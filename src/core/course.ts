/** A place to drive: one flight of stairs between two floors, boxes lying on the floors, and the path to follow. */
import type { Vec2 } from './gait';
import { IDENTITY, type Rot, type Vec3 } from './math';
import { capsuleBetween, type Solid } from './parts';
import type { Obstacle, StairSpec } from './stairs';
import type { World } from './validate';

/** A box on the floor. `depth` is its size along its own forward direction, which `yaw` turns from +X. */
export interface Box { x: number; y: number; depth: number; width: number; height: number; yaw: number }

export interface Course {
  stairs: StairSpec;
  boxes: Box[];
  /** Points the middle of the robot should pass, in order, seen from above. */
  path: Vec2[];
}

export const RAIL_RADIUS = 0.02;
/** How far the floors reach before and beyond the stairs, and to each side. */
export const FLOOR = { before: 6, beyond: 5, side: 3 };

const box = (min: Vec3, max: Vec3): Solid => ({
  shape: { type: 'box', half: [(max[0] - min[0]) / 2, (max[1] - min[1]) / 2, (max[2] - min[2]) / 2] },
  frame: { p: [(max[0] + min[0]) / 2, (max[1] + min[1]) / 2, (max[2] + min[2]) / 2], r: IDENTITY },
});

/** Where the top floor begins. */
export const topEdge = (s: StairSpec) => (s.risers - 1) * s.run - s.nosing;

/** Height of the floor or stairs under (x, y), ignoring boxes. */
export function groundAt(s: StairSpec, x: number, y: number): number {
  if (x >= topEdge(s)) return s.risers * s.rise;
  if (x < -s.nosing || Math.abs(y) > s.width / 2) return 0;
  return s.rise * (Math.floor((x + s.nosing) / s.run + 1e-9) + 1);
}

/** (x, y) seen from a box: along its depth and its width, from its middle. */
export function inBox(b: Pick<Box, 'x' | 'y' | 'yaw'>, x: number, y: number): Vec2 {
  const [dx, dy, c, s] = [x - b.x, y - b.y, Math.cos(b.yaw), Math.sin(b.yaw)];
  return [dx * c + dy * s, dy * c - dx * s];
}

export function makeCourse({ stairs: s, boxes }: Pick<Course, 'stairs' | 'boxes'>): World {
  const w = s.width / 2;
  const top = s.risers * s.rise;
  const edge = (s.risers - 1) * s.run;
  const end = edge + FLOOR.beyond;
  const out: Obstacle[] = [
    { name: 'floor', kind: 'floor', ...box([-FLOOR.before, -FLOOR.side, -0.1], [edge, FLOOR.side, 0]) },
    { name: 'top floor', kind: 'floor', ...box([edge - s.nosing, -FLOOR.side, top - s.treadThickness], [end, FLOOR.side, top]) },
    { name: 'top riser', kind: 'riser', ...box([edge, -FLOOR.side, 0], [end, FLOOR.side, top - s.treadThickness]) },
  ];
  for (let k = 1; k < s.risers; k++) {
    const front = (k - 1) * s.run;
    out.push({ name: `step ${k}`, kind: 'tread', ...box([front - s.nosing, -w, k * s.rise - s.treadThickness], [k * s.run, w, k * s.rise]) });
    out.push({ name: `step ${k} riser`, kind: 'riser', ...box([front, -w, 0], [k * s.run, w, k * s.rise - s.treadThickness]) });
  }
  // Walls run beside the steps only, so the robot can come from the side.
  const wall = (name: string, y: number) => out.push({ name, kind: 'wall', ...box([0, y, 0], [edge - s.nosing, y + 0.05, top + 1]) });
  if (s.wallLeft) wall('left wall', w);
  if (s.wallRight) wall('right wall', -w - 0.05);
  const rail = (name: string, y: number) => out.push({
    name, kind: 'rail',
    ...capsuleBetween([-s.nosing, y, s.rise + s.railHeight], [edge - s.nosing, y, top + s.railHeight], RAIL_RADIUS),
  });
  if (s.railLeft) rail('left rail', w - s.railInset);
  if (s.railRight) rail('right rail', -w + s.railInset);
  boxes.forEach((b, i) => {
    const [c, n] = [Math.cos(b.yaw), Math.sin(b.yaw)];
    const r: Rot = b.yaw ? [[c, n, 0], [-n, c, 0], [0, 0, 1]] : IDENTITY;
    out.push({
      name: `box ${i + 1}`, kind: 'box', shape: { type: 'box', half: [b.depth / 2, b.width / 2, b.height / 2] },
      frame: { p: [b.x, b.y, groundAt(s, b.x, b.y) + b.height / 2], r },
    });
  });
  return {
    stairs: s,
    obstacles: out,
    heightAt: (x, y) => groundAt(s, x, y) + boxes.reduce((most, b) => {
      const [u, v] = inBox(b, x, y);
      return Math.abs(u) <= b.depth / 2 && Math.abs(v) <= b.width / 2 ? Math.max(most, b.height) : most;
    }, 0),
  };
}
