/** A complete, self-contained design: robot, stairs and climb. Nothing is looked up from defaults later. */
import { defaultDesign, type RobotDesign } from './design';
import { defaultGait, freeHub, type GaitParams } from './gait';
import { defaultStairs, type StairSpec } from './stairs';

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
  const { hub, ...gait } = defaultGait();
  if (!sameShape({ version: 1, design: defaultDesign(), stairs: defaultStairs(), gait }, value)) return false;
  const solution = value as Solution;
  return solution.version === 1 && Array.isArray(solution.gait.hub) && solution.gait.hub.length === hub.length
    && solution.gait.hub.every((p) => Array.isArray(p) && p.length === 3 && p.every((v) => v === null || Number.isFinite(v)));
}

/** A solution read from outside, or null. Those saved before the hub's path could be edited get a free one. */
export function parseSolution(value: unknown): Solution | null {
  const gait = (value as Partial<Solution> | null)?.gait;
  const upgraded = gait && typeof gait === 'object' && !('hub' in gait)
    ? { ...(value as Solution), gait: { ...(gait as GaitParams), hub: freeHub() } } : value;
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
