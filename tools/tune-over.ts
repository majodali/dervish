/**
 * Tunes the strides for stepping over something: three footholds before it and three after.
 *
 *   npm run tune-over -- --depth=0.1 --out=over.json [--from=over.json] [--run=0.229] [--height=0.12] [--seed=1] [--evals=20000] [--sigma=0.04] [--samples=48]
 *
 * Starts from the strides for steps, or from an earlier result for something less deep, whose robot and steps must be
 * those in src/core/strides.json.
 */
import { readFileSync, writeFileSync } from 'node:fs';
import { balance, centreOfMass } from '../src/core/balance';
import type { GaitParams } from '../src/core/gait';
import { footPose, limitedJoints } from '../src/core/kinematics';
import { DEG, wrap } from '../src/core/math';
import { planOver } from '../src/core/plan';
import { strides } from '../src/core/stride-set';
import { strideFor, type StrideSet } from '../src/core/strides';
import { initCollision } from '../src/core/validate';
import { minimise, mulberry32 } from './cmaes';

const arg = (name: string) => process.argv.find((a) => a.startsWith(`--${name}=`))?.split('=')[1];
const number = (name: string, fallback: number) => Number(arg(name) ?? fallback);
await initCollision();

const from = arg('from');
const out = arg('out');
if (!out) throw new Error('Give a file to save to with --out=');
const start = from ? (JSON.parse(readFileSync(from, 'utf8')) as StrideSet['over']) : null;
const run = number('run', start?.run ?? 0.229);
const over: StrideSet['over'] = {
  depth: number('depth', 0.1), run,
  strides: start?.strides ?? Array.from({ length: 6 }, () => structuredClone(strideFor(strides.steps, run))),
};
const set: StrideSet = { ...strides, over };
const d = set.design;
const height = number('height', 0.12);

interface Variable { get: () => number; set: (v: number) => void; min: number; max: number }
const variables: Variable[] = [];
function vary(target: object, key: string | number, min: number, max: number) {
  const t = target as Record<string | number, number>;
  variables.push({ get: () => t[key], set: (v) => { t[key] = v; }, min, max });
}
over.strides.forEach((g, i) => {
  for (const p of g.ground) {
    vary(p, 0, -0.16, 0.16);
    vary(p, 1, -0.42, 0.42);
  }
  vary(g, 'hubX', 0.8, 1.8);
  vary(g, 'turn', 4, 6);
  vary(g, 'turnSin', -0.9, 0.9);
  vary(g, 'turnCos', -0.9, 0.9);
  if (i > 2) return;
  g.air.forEach((p, k) => {
    vary(p, 0, -0.2 + 0.8 * k, 1.4 + 0.8 * k);
    vary(p, 1, -0.45, 0.45);
  });
});
const clamp01 = (v: number) => Math.max(0, Math.min(1, v));
function apply(x: number[]) {
  variables.forEach((v, i) => v.set(v.min + (v.max - v.min) * clamp01(x[i])));
  // A swing blends the strides it leaves and lands on, so one path in the air is enough for both.
  for (const i of [0, 1, 2]) over.strides[i + 3].air = structuredClone(over.strides[i].air);
}

const GAP = 0.014;
/** Metres sideways for each metre forward. */
const SLOPES = [0, 1, -1];
const JOINT_MARGIN = 6 * DEG;
/** Fastest joints may move without a penalty, per step. */
const BRISK = { yaw: 500 * DEG, elbow: 550 * DEG, slide: 2.2, steer: 1800 * DEG };

function cost(x: number[], perStep: number, report?: (worst: Record<string, number>) => void): number {
  apply(x);
  const worst: Record<string, number> = {};
  let sum = 0;
  // Drifting sideways turns the wheels, so cross at an angle both ways too.
  const runs = SLOPES.map((slope) => planOver(set, height, perStep, slope, GAP));
  const count = runs.reduce((total, poses) => total + poses.length, 0);
  const note = (key: string, lack: number) => {
    if (lack <= 0) return;
    worst[key] = Math.max(worst[key] ?? 0, lack);
    sum += lack / count;
  };
  for (const poses of runs) poses.forEach(({ state, feet, gap }, i) => {
    if (gap !== null) note('gap', 1 - gap / GAP);
    const down = feet.filter((f) => f.planted);
    for (const f of down) note('on the box', (over.depth / 2 + d.wheelWidth / 2 - Math.abs(f.point[0] + 2)) / 0.02);
    const { support, offset } = balance(centreOfMass(d, state), down.map((f) => f.point));
    if (support === 'tipping') note('balance', 1 + offset / 0.02);
    state.legs.forEach((j, leg) => {
      const at = footPose(d, state, leg).point;
      const miss = Math.hypot(...at.map((v, k) => v - feet[leg].point[k]));
      if (miss > 1e-4) note('reach', 1 + miss / 0.02);
      for (const { name, value, range: [min, max] } of limitedJoints(d, j)) {
        if (name !== 'slide') note(name, 1 - Math.min(value - min, max - value) / JOINT_MARGIN);
      }
      if (!i) return;
      const was = poses[i - 1].state.legs[leg];
      for (const name of ['yaw', 'elbow', 'slide', 'steer'] as const) {
        const rate = Math.abs(name === 'slide' ? j.slide - was.slide : wrap(j[name] - was[name])) * perStep;
        note(`${name} speed`, rate / BRISK[name] - 1);
      }
    });
  });
  report?.(worst);
  const outside = x.reduce((total, v) => total + Math.max(0, -v, v - 1) ** 2, 0);
  return Object.values(worst).reduce((total, v) => total + (v * v) / (1 + v / 10), 0) + 20 * sum + 10 * outside;
}

/** Poses checked per step. With too few, the search learns to hide fast moves and collisions between them. */
const SAMPLES = number('samples', 48);
const random = mulberry32(number('seed', 1));
const best = minimise((x) => cost(x, SAMPLES), variables.map((v) => clamp01((v.get() - v.min) / (v.max - v.min))), {
  sigma: number('sigma', 0.04), evaluations: number('evals', 20000), random, population: 22,
});
const round = (v: unknown): unknown => (typeof v === 'number' ? +v.toFixed(4) : Array.isArray(v) ? v.map(round)
  : v && typeof v === 'object' ? Object.fromEntries(Object.entries(v).map(([k, w]) => [k, round(w)])) : v);
apply(best.x);
over.strides = over.strides.map((g) => round(g) as GaitParams);
set.over = over;
let lack = {};
cost(best.x, 100, (w) => { lack = round(w) as object; });
/** Lower things leave the same motion lower, so check those too. */
const bad = [0.005, 0.05, height, 0.15].flatMap((h) => [0, 0.5, -0.5, 1, -1, 1.5, -1.5].flatMap((slope) =>
  planOver(set, h, 200, slope).filter((p) => p.problems.length).map((p) => `${h} m high, slope ${slope}: ${p.problems[0]}`)));
writeFileSync(out, `${JSON.stringify({ depth: over.depth, run, strides: over.strides })}\n`);
console.log(`depth ${over.depth} run ${run}: cost ${best.cost.toFixed(3)} lack ${JSON.stringify(lack)}\n  ${bad.length ? `NOT VALID: ${bad.length} poses, ${[...new Set(bad)].slice(0, 4).join('; ')}` : 'VALID'}`);
