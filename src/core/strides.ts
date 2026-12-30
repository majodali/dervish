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
  /** If given, single obstacles (boxes, platforms, a lone step) are stepped through rather than pirouetted over. */
  through?: ThroughParams;
  /** How to step through stairs, lifting every wheel at every riser: if given, the planner tries it as well as the pirouette
   *  and keeps whichever is quicker (see makePlan). */
  deep?: ThroughParams;
  /** Step through stairs with `deep`, rather than pirouetting: for trying one way only. */
  throughStairs?: boolean;
}

/**
 * Stepping through: the robot rolls with its wheels spread, and each leg lifts its wheel over the edge as it arrives,
 * the other two balancing. Turning the robot sets the order and spacing in which the wheels arrive.
 */
export interface ThroughParams {
  /** Distance from the middle of the robot to each wheel, seen from above. */
  radius: number;
  /** Turn of the robot from its rolling pose as the first wheel meets the obstacle, and how far it turns for each metre after. */
  yaw: number;
  turn: number;
  /** How far the hub goes while a wheel is in the air. */
  swing: number;
  /** Of the extra distance a lifted wheel goes beyond the hub, the share made up by dropping back before lifting. */
  lag: number;
  /** Room between the wheel and the obstacle as it lifts and once it lands. */
  before: number;
  after: number;
  /** Distance over which a wheel drops back before lifting, and catches up after landing. */
  gather: number;
  /** How far the two wheels down move round, apart, while the third is in the air: 1 puts the line between them through the hub. */
  spread: number;
  share: number;
  /** How far the lifted wheel comes in towards the hub, at the middle of its swing. */
  tuck: number;
  /** Height the wheel passes above the obstacle. */
  clear: number;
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
