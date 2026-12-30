// Does the robot, with weight, get up and down stairs of every tread depth? Each drive has its own slight nudge.
// treads [count] [tread depths in metres, comma-separated] [up or down, default both]; SEED gives other nudges, and STEP tries
// tuned strides (files, comma-separated) in place of the ones in use for the same depths. DEEP=params.json lets the planner
// step through stairs too, where that is quicker; WAY=pirouette or WAY=through plans only that way.
import { readFileSync } from 'node:fs';
import { COURSES } from '../src/core/courses';
import { PlanDriver } from '../src/core/driver';
import { defaultSettings } from '../src/core/motors';
import { PhysicsSim } from '../src/core/physics-sim';
import { makePlan, planOnce } from '../src/core/plan';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';
import { mulberry32 } from '../tools/cmaes';
await initCollision();
for (const path of process.env.STEP?.split(',') ?? []) {
  const { gait, stairs: { run } } = JSON.parse(readFileSync(path, 'utf8')), had = strides.steps.findIndex((s) => Math.abs(s.run - run) < 1e-6);
  strides.steps.splice(had < 0 ? strides.steps.findIndex((s) => s.run > run) : had, had < 0 ? 0 : 1, { run, gait });
}
const count = Number(process.argv[2] ?? 12), runs = (process.argv[3] ?? '0.2286,0.235,0.241,0.2475,0.254,0.267,0.28,0.305,0.33').split(',').map(Number), dt = 1 / 120;
for (const run of runs) for (const way of process.argv[4] ? [process.argv[4]] : ['up', 'down']) {
  const random = mulberry32(Number(process.env.SEED ?? 1)), s = defaultSettings();
  // Low steps where treads are deep, as on real stairs.
  const stairs = { ...COURSES['Up the stairs'].stairs, run, rise: run > 0.3 ? 0.1524 : 0.19685 }, path = [[-2, 0], [(stairs.risers - 1) * run + 2, 0]];
  const course = { stairs, boxes: [], path: way === 'up' ? path : path.reverse() } as never, ends: string[] = [];
  const set = process.env.DEEP ? { ...strides, deep: JSON.parse(readFileSync(process.env.DEEP, 'utf8')) } : strides;
  const plan = process.env.WAY ? planOnce(course, { ...set, throughStairs: process.env.WAY === 'through' }) : makePlan(course, set);
  if (plan.problems.length) { console.log(`${(run * 1000).toFixed(0)} mm ${way}: no plan (${plan.problems[0]})`); continue; }
  const planned = plan.poses[plan.poses.length - 1].time, times: number[] = [];
  let arrived = 0;
  for (let i = 0; i < count; i++) {
    const at = 0.5 + random(), angle = 2 * Math.PI * random(), size = 0.02 * random();
    const driver = new PlanDriver(strides.design, s, plan, true), sim = new PhysicsSim(strides.design, course, plan.poses[0].state, s.motors);
    let pushed = false;
    let t = 0;
    for (; t < planned + 30 && !driver.finished && !sim.fallen; t += dt) {
      if (!pushed && driver.s >= at) { pushed = true; sim.push([size * Math.cos(angle), size * Math.sin(angle), 0]); }
      sim.step(driver.act(sim.senses(), dt), dt);
    }
    if (driver.finished && !sim.fallen) { arrived++; times.push(t); } else ends.push(`${sim.fallen ? 'fell' : 'stuck'} ${driver.s.toFixed(2)}`);
    sim.free();
  }
  const mean = times.length ? times.reduce((a, b) => a + b, 0) / times.length : 0;
  console.log(`${(run * 1000).toFixed(0)} mm ${way}, ${plan.manoeuvres.join(' then ')}, planned ${planned.toFixed(1)} s: ${arrived} of ${count}, ${mean.toFixed(1)} s${ends.length ? ` (${ends.join(', ')})` : ''}`);
}
