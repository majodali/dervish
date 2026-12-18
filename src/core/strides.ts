/**
 * Tuned pirouettes for one robot, from which the planner makes the motion for any terrain.
 *
 * The arms are level and the shins vertical, so the height of the steps hardly matters to how the legs are
 * laid out seen from above: only the distance from one foothold to the next does. Each stride here was tuned
 * for one such distance, and those in between are blended.
 */
import type { RobotDesign } from './design';
import type { GaitParams } from './gait';
import { lerp } from './math';

export interface Stride {
  /** Distance from one foothold to the next. */
  run: number;
  gait: GaitParams;
}
export interface StrideSet {
  design: RobotDesign;
  /** For steps: wheels use the whole tread. */
  steps: Stride[];
  /** For stepping over something up to `depth` deep: strides for the three footholds before it and the three after, `run` apart. */
  over: { depth: number; run: number; strides: GaitParams[] };
}

/** Blend two objects of numbers with the same structure. */
export function blend<T>(a: T, b: T, f: number): T {
  if (f === 0 || a === b) return a;
  if (typeof a === 'number') return lerp(a, b as number, f) as T;
  if (Array.isArray(a)) return a.map((v, i) => blend(v, (b as unknown[])[i], f)) as T;
  if (a && typeof a === 'object') {
    return Object.fromEntries(Object.entries(a).map(([k, v]) => [k, blend(v, (b as Record<string, unknown>)[k], f)])) as T;
  }
  return a;
}

/** The stride for a distance between footholds, or the nearest there is. */
export function strideFor(strides: Stride[], run: number): GaitParams {
  const last = strides.length - 1;
  if (run <= strides[0].run) return strides[0].gait;
  if (run >= strides[last].run) return strides[last].gait;
  const i = strides.findIndex((s) => s.run >= run);
  const [a, b] = [strides[i - 1], strides[i]];
  return blend(a.gait, b.gait, (run - a.run) / (b.run - a.run));
}

/** Shortest and longest distance between footholds. */
export const strideRange = (strides: Stride[]): [number, number] => [strides[0].run, strides[strides.length - 1].run];
