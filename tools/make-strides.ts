/**
 * Collects tuned climbs into the set of strides the planner uses (src/core/strides.json).
 *
 *   npm run strides -- folder-of-solutions
 *
 * Files called step*.json were tuned with --flush, all for the same robot. over.json, if there is one, came from `npm run tune-over`;
 * otherwise the strides for stepping over things stay as they are.
 */
import { existsSync, readFileSync, readdirSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { parseSolution, sameContents } from '../src/core/solution';
import type { Stride, StrideSet } from '../src/core/strides';

const folder = process.argv[2];
if (!folder) throw new Error('Give the folder that holds the tuned climbs');
/** The rise the planner's lifts are measured for; see LIFT in plan.ts. */
const LIFT = 0.19685;

const steps = readdirSync(folder).filter((f) => f.startsWith('step') && f.endsWith('.json')).map((f) => {
  const solution = parseSolution(JSON.parse(readFileSync(join(folder, f), 'utf8')));
  if (!solution) throw new Error(`${f} is not a complete solution`);
  return solution;
}).sort((a, b) => a.stairs.run - b.stairs.run);
const { design } = steps[0];
if (steps.some((s) => !sameContents(s.design, design))) throw new Error('These are for different robots');
const tidy = (v: number) => +v.toFixed(4);
const strides: Stride[] = steps.map(({ stairs, gait }) => ({
  run: stairs.run,
  gait: { ...gait, air: gait.air.map(([ahead, left, up]) => [ahead, left, tidy(ahead + ((up - ahead) * stairs.rise) / LIFT)]) },
}));
const FILE = 'src/core/strides.json';
const made = join(folder, 'over.json');
const over = existsSync(made) ? JSON.parse(readFileSync(made, 'utf8')) : JSON.parse(readFileSync(FILE, 'utf8')).over;
const set: StrideSet = { design, steps: strides, over };
writeFileSync(FILE, `${JSON.stringify(set)}\n`);
console.log(`Steps ${set.steps.map((s) => s.run).join(', ')}; stepping over ${set.over.depth}`);
