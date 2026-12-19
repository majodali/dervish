/** A complete, self-contained design: robot, stairs and climb. Nothing is looked up from defaults later. */
import { defaultDesign, type RobotDesign } from './design';
import { defaultGait, type GaitParams } from './gait';
import { defaultStairs, type StairSpec } from './stairs';

/** Most points a wheel path may have in the air, or on the tread. */
export const MAX_POINTS = 16;

export interface Solution {
  version: 1;
  design: RobotDesign;
  stairs: StairSpec;
  gait: GaitParams;
}

/** True if b has the same structure as a, with finite numbers wherever a has numbers. */
function sameShape(a: unknown, b: unknown): boolean {
  if (typeof a !== 'object' || a === null) {
    return typeof a === typeof b && (typeof b !== 'number' || Number.isFinite(b));
  }
  if (typeof b !== 'object' || b === null || Array.isArray(a) !== Array.isArray(b)) return false;
  if (Array.isArray(a) && a.length !== (b as unknown[]).length) return false;
  return Object.entries(a).every(([k, v]) => sameShape(v, (b as Record<string, unknown>)[k]));
}

export function isSolution(value: unknown): value is Solution {
  const { hub: _, air, ground, ...gait } = defaultGait();
  if (!sameShape({ version: 1, design: defaultDesign(), stairs: defaultStairs(), gait }, value)) return false;
  const solution = value as Solution;
  // Wheel paths may have any number of points.
  const { air: inAir, ground: onTread } = solution.gait;
  const points = (list: unknown, like: number[], least: number) => Array.isArray(list) && list.length >= least && list.length <= MAX_POINTS
    && list.every((p) => sameShape(like, p));
  if (!points(inAir, air[0], 1) || !points(onTread, ground[0], 3)) return false;
  return solution.version === 1 && ['folding', 'sliding'].includes(solution.design.leg)
    && Array.isArray(solution.gait.hub) && solution.gait.hub.length === inAir.length + onTread.length
    && solution.gait.hub.every((p) => Array.isArray(p) && p.length === 3 && p.every((v) => v === null || Number.isFinite(v)));
}

/** Adds whatever `value` lacks, at any depth. */
function fill(defaults: object, value: object): object {
  const out: Record<string, unknown> = { ...value };
  for (const [k, v] of Object.entries(defaults)) {
    if (!(k in out)) out[k] = v;
    else if (v && typeof v === 'object' && !Array.isArray(v) && out[k] && typeof out[k] === 'object') out[k] = fill(v, out[k] as object);
  }
  return out;
}

/**
 * A solution read from outside, or null. Older ones lack the choice of leg, so it is added.
 * Those from before the hub had its own path, when the centre of mass had one instead, can't be read.
 */
export function parseSolution(value: unknown): Solution | null {
  const { gait, design } = (value ?? {}) as Partial<Solution>;
  if (!gait || typeof gait !== 'object' || !design || typeof design !== 'object') return null;
  const { leg, shinTubes, elbowRadius, carriageRadius, housingHeight, limits: { elbow, slide }, mass } = defaultDesign();
  const upgraded = {
    ...(value as object), gait, design: fill({ leg, shinTubes, elbowRadius, carriageRadius, housingHeight, limits: { elbow, slide }, mass: { elbow: mass.elbow, carriage: mass.carriage } }, design),
  };
  return isSolution(upgraded) ? upgraded : null;
}

/** Equal contents, whatever order the keys are in. */
export function sameContents(a: unknown, b: unknown): boolean {
  if (typeof a !== 'object' || typeof b !== 'object' || a === null || b === null) return a === b;
  const [x, y] = [a as Record<string, unknown>, b as Record<string, unknown>];
  const keys = Object.keys(x);
  return keys.length === Object.keys(y).length && keys.every((k) => k in y && sameContents(x[k], y[k]));
}

/** Names become file names, so keep them simple. Returns what is wrong, or null. */
export function nameProblem(name: string): string | null {
  if (!name) return 'Enter a name first';
  if (!/^[A-Za-z0-9][A-Za-z0-9 _-]{0,59}$/.test(name) || name.endsWith(' ')) {
    return 'Use up to 60 letters, digits, spaces, hyphens and underscores, starting with a letter or digit';
  }
  if (/^(con|prn|aux|nul|com\d|lpt\d)$/i.test(name)) return 'Windows reserves that name';
  return null;
}
