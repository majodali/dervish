// Stepping through single obstacles: does a version plan cleanly, how long does it take, and (DRIVE=n) do the rules drive it?
// through <params.json or a version: rolling, stopping, turning> ; COURSES=names (comma-separated) to pick test courses
import { readFileSync } from 'node:fs';
import { COURSES } from '../src/core/courses';
import { PlanDriver } from '../src/core/driver';
import { DEG } from '../src/core/math';
import { defaultSettings } from '../src/core/motors';
import { PhysicsSim } from '../src/core/physics-sim';
import { makePlan } from '../src/core/plan';
import { defaultStairs } from '../src/core/stairs';
import { strides } from '../src/core/stride-set';
import type { ThroughParams } from '../src/core/strides';
import { initCollision } from '../src/core/validate';
import { mulberry32 } from '../tools/cmaes';
await initCollision();

export const VERSIONS: Record<string, ThroughParams> = {
  rolling: { radius: 0.33, yaw: 30 * DEG, turn: 0, swing: 0.25, lag: 0.5, before: 0.03, after: 0.03, gather: 0.25, spread: 1, share: 1, tuck: 0, clear: 0.03 },
  stopping: { radius: 0.33, yaw: 30 * DEG, turn: 0, swing: 0.02, lag: 0.5, before: 0.03, after: 0.03, gather: 0.25, spread: 1, share: 1, tuck: 0, clear: 0.03 },
  turning: { radius: 0.33, yaw: 30 * DEG, turn: 0.6, swing: 0.25, lag: 0.5, before: 0.03, after: 0.03, gather: 0.25, spread: 1, share: 1, tuck: 0, clear: 0.03 },
};
const arg = process.argv[2] ?? 'rolling';
// 'pirouette' plans as before, for comparison.
const through: ThroughParams | undefined = arg === 'pirouette' ? undefined : VERSIONS[arg] ?? JSON.parse(readFileSync(arg, 'utf8'));
if (through && process.env.YAW) through.yaw = Number(process.env.YAW) * DEG;
const set = { ...strides, through };
const stairs = { ...defaultStairs(), wallRight: true, risers: 4 };
const box = (b: object, path: number[][]) => ({ stairs, boxes: [{ x: -2, y: 0, depth: 0.05, width: 1, height: 0.05, yaw: 30 * DEG, ...b }], path });
const platform = (height: number, yaw = 0) => box({ x: -3.1, depth: 1.4, width: 1.4, height, yaw }, [[-5.4, 0], [-0.9, 0]]);
export const TESTS: Record<string, unknown> = {
  sill: COURSES['Over a door sill'], angle: COURSES['Over something at an angle'], platform: COURSES['Over a low platform'],
  'step 50': platform(0.05), 'step 100': platform(0.1), 'step 150': platform(0.15), 'step 197': platform(0.19685), 'step 150 @20': platform(0.15, 0.35),
  'bar 100': box({ depth: 0.05, width: 1.2, height: 0.1 }, [[-3.6, 0], [-0.6, 0]]),
};
const names = process.env.COURSES?.split(',') ?? Object.keys(TESTS);
const drives = Number(process.env.DRIVE ?? 0);
for (const name of names) {
  const course = TESTS[name] as never, plan = makePlan(course, set);
  const bad = plan.poses.filter((p) => p.problems.length), why = new Map<string, number>();
  for (const p of bad) for (const x of new Set(p.problems)) { const k = x.replace(/\d+ mm/, 'n mm').replace(/Leg [ABC]/, 'Leg'); why.set(k, (why.get(k) ?? 0) + 1); }
  const time = plan.poses.at(-1)?.time ?? 0;
  let line = `${name.padEnd(14)} ${plan.problems.length ? 'REFUSED ' + plan.problems[0] : `${bad.length} bad of ${plan.poses.length}, ${time.toFixed(1)} s`}`;
  if (why.size) line += ' | ' + [...why].sort((a, b) => b[1] - a[1]).slice(0, 3).map(([k, n]) => `${k} x${n}`).join('; ');
  if (drives && !plan.problems.length) {
    const random = mulberry32(Number(process.env.SEED ?? 1)), s = defaultSettings(), ends: string[] = [];
    let arrived = 0, took = 0;
    for (let i = 0; i < drives; i++) {
      const at = 0.5 + random(), angle = 2 * Math.PI * random(), size = 0.02 * random();
      const driver = new PlanDriver(strides.design, s, plan, true), sim = new PhysicsSim(strides.design, course, plan.poses[0].state, s.motors);
      let pushed = false, t = 0;
      for (; t < 90 && !driver.finished && !sim.fallen; t += 1 / 120) {
        if (!pushed && driver.s >= at) { pushed = true; sim.push([size * Math.cos(angle), size * Math.sin(angle), 0]); }
        sim.step(driver.act(sim.senses(), 1 / 120), 1 / 120);
      }
      if (driver.finished && !sim.fallen) { arrived++; took += t; } else ends.push(`${sim.fallen ? 'fell' : 'stuck'} ${driver.s.toFixed(2)}`);
      sim.free();
    }
    line += ` | drove ${arrived}/${drives}${arrived ? ` in ${(took / arrived).toFixed(1)} s` : ''}${ends.length ? ` (${ends.slice(0, 4).join(', ')})` : ''}`;
  }
  console.log(line);
}
