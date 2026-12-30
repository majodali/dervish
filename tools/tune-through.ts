/**
 * Tunes one version of stepping through single obstacles: up onto a platform and off it, and over a bar.
 *
 *   npm run tune-through -- --version=rolling|stopping|turning --out=through.json [--from=through.json] [--seed=1] [--evals=1500] [--sigma=0.15] [--courses=first]
 *
 * "rolling" keeps going while each wheel is in the air, "stopping" all but stops for each, and "turning" also turns as it goes,
 * so that the turn sets when each wheel arrives.
 */
import { readFileSync, writeFileSync } from 'node:fs';
import type { Course } from '../src/core/course';
import { COURSES as NAMED } from '../src/core/courses';
import { limitedJoints } from '../src/core/kinematics';
import { DEG } from '../src/core/math';
import { planOnce as makePlan } from '../src/core/plan';
import { defaultStairs } from '../src/core/stairs';
import { strides } from '../src/core/stride-set';
import type { ThroughParams } from '../src/core/strides';
import { initCollision } from '../src/core/validate';
import { minimise, mulberry32 } from './cmaes';

const arg = (name: string) => process.argv.find((a) => a.startsWith(`--${name}=`))?.split('=')[1];
const number = (name: string, fallback: number) => Number(arg(name) ?? fallback);
await initCollision();
const version = arg('version') ?? 'rolling';
const out = arg('out');
if (!out) throw new Error('Give a file to save to with --out=');
const from = arg('from');

const start: ThroughParams = from ? JSON.parse(readFileSync(from, 'utf8')) : {
  radius: 0.33, yaw: 30 * DEG, turn: version === 'turning' ? 0.5 : 0, swing: version === 'stopping' ? 0.02 : 0.15, lag: 0.5,
  before: 0.03, after: 0.03, gather: 0.25, spread: 1, share: 1, tuck: 0, clear: 0.03,
};
const p: ThroughParams = { ...start };
const ranges: [keyof ThroughParams, number, number][] = [
  ['radius', 0.24, 0.45], ['yaw', 0, 60 * DEG], ['lag', 0, 1], ['before', 0.01, 0.08], ['after', 0.01, 0.08],
  ['gather', 0.08, 0.4], ['spread', 0, 1.5], ['share', 0, 1], ['tuck', 0, 0.15], ['clear', 0.015, 0.06],
];
if (version !== 'stopping') ranges.push(['swing', 0.06, 0.3]);
if (version === 'turning') ranges.push(['turn', -3, 3]);
const clamp01 = (v: number) => Math.max(0, Math.min(1, v));
const apply = (x: number[]) => ranges.forEach(([k, lo, hi], i) => { p[k] = lo + (hi - lo) * clamp01(x[i]); });

const stairs = { ...defaultStairs(), wallRight: true, risers: 4 };
const platform = (height: number, yaw = 0): Course => ({ stairs, boxes: [{ x: -3.1, y: 0, depth: 1.4, width: 1.4, height, yaw }], path: [[-5.4, 0], [-0.9, 0]] });
// The first round (research/results/through/tuning) used only the first four; the second, from the best of those, all of them.
// --courses=deep: stairs with treads deeper than the pirouette suits, up and down, stepped through at every riser.
const deep = (run: number, up: boolean): Course => {
  const s = { ...defaultStairs(), run, risers: 3 };
  const top = (s.risers - 1) * s.run;
  return { stairs: s, boxes: [], path: up ? [[-2, 0], [top + 2, 0]] : [[top + 2, 0], [-2, 0]] };
};
const COURSES: Course[] = arg('courses') === 'deep' ? [0.4, 0.6, 1.0].flatMap((run) => [deep(run, true), deep(run, false)]) : [
  platform(0.1), platform(0.19685), platform(0.15, 0.35),
  { stairs, boxes: [{ x: -2, y: 0, depth: 0.05, width: 1.2, height: 0.1, yaw: 0 }], path: [[-3.6, 0], [-0.6, 0]] },
  ...(arg('courses') === 'first' ? [] : [NAMED['Over a door sill'], NAMED['Over something at an angle'], NAMED['Over a low platform']] as Course[]),
];
const GAP = 0.014;
const JOINT_MARGIN = 6 * DEG;
/** Seconds of the plan worth as much as one pose in a hundred with a problem. */
const TIME = 0.02;

function cost(x: number[], report?: (r: string) => void): number {
  apply(x);
  let total = 0;
  const notes: string[] = [];
  const set = arg('courses') === 'deep' ? { ...strides, deep: p, throughStairs: true } : { ...strides, through: p };
  for (const course of COURSES) {
    const plan = makePlan(course, set);
    if (plan.problems.length) { total += 50; notes.push('refused'); continue; }
    const n = plan.poses.length;
    let bad = 0, lack = 0;
    for (const { problems, gap, off, state } of plan.poses) {
      if (problems.length) bad++;
      if (gap !== null) lack += Math.max(0, 1 - gap / GAP);
      lack += Math.max(0, off - 0.003) / 0.01;
      for (const j of state.legs) for (const { name, value, range: [lo, hi] } of limitedJoints(strides.design, j)) {
        if (name !== 'slide') lack += Math.max(0, 1 - Math.min(value - lo, hi - value) / JOINT_MARGIN);
      }
    }
    const time = plan.poses[n - 1].time;
    total += (100 * bad) / n + (20 * lack) / n + TIME * 100 * time / 10;
    notes.push(`${bad}/${n} bad, ${time.toFixed(1)} s`);
  }
  report?.(notes.join('; '));
  return total;
}

const random = mulberry32(number('seed', 1));
const x0 = ranges.map(([k, lo, hi]) => clamp01(((start[k] as number) - lo) / (hi - lo)));
let evals = 0;
const best = minimise((x) => {
  const c = cost(x);
  if (++evals % 100 === 0) console.log(`${evals} evaluations: ${c.toFixed(2)}`);
  return c;
}, x0, { sigma: number('sigma', 0.15), evaluations: number('evals', 1500), random, population: 14 });
apply(best.x);
const round = Object.fromEntries(Object.entries(p).map(([k, v]) => [k, +v.toFixed(4)]));
writeFileSync(out, `${JSON.stringify(round)}\n`);
cost(best.x, (r) => console.log(`${version}: cost ${best.cost.toFixed(2)} | ${r}\n${JSON.stringify(round)}`));
