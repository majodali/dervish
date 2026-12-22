// How well does a robot of other dimensions drive its tuned stride on the usual 10" stairs? The stride is used for every tread, as in
// tools/drive-check.ts, with the same spare range for balancing.
// variant file.json climbs|descents count  (SEED gives other nudges)   or   variant file.json shoves  (SEED: 15 shoves each way, as research/shoves.ts)
import { readFileSync } from 'node:fs';
import { COURSES } from '../src/core/courses';
import { PlanDriver } from '../src/core/driver';
import { DEG } from '../src/core/math';
import { defaultSettings } from '../src/core/motors';
import { PhysicsSim } from '../src/core/physics-sim';
import { makePlan } from '../src/core/plan';
import { parseSolution } from '../src/core/solution';
import { strides } from '../src/core/stride-set';
import type { StrideSet } from '../src/core/strides';
import { initCollision } from '../src/core/validate';
import { mulberry32 } from '../tools/cmaes';
await initCollision();
const [path, mode, many] = process.argv.slice(2);
const { design, gait } = parseSolution(JSON.parse(readFileSync(path, 'utf8')))!;
const wider = ([a, b]: [number, number], by: number): [number, number] => [a - by, b + by];
const robot = { ...design, limits: { ...design.limits, slide: wider(design.limits.slide, 0.03), yaw: wider(design.limits.yaw, 10 * DEG) } };
const set: StrideSet = { ...strides, design: robot, steps: strides.steps.map((s) => ({ run: s.run, gait })) };
const random = mulberry32(Number(process.env.SEED ?? 1)), s = defaultSettings(), dt = 1 / 120;
const drive = (name: string, at: number, push: [number, number, number]) => {
  const course = COURSES[name as never] as never, plan = makePlan(course, set);
  const driver = new PlanDriver(robot, s, plan, true), sim = new PhysicsSim(robot, course, plan.poses[0].state, s.motors);
  let pushed = false;
  for (let t = 0; t < 60 && !driver.finished && !sim.fallen; t += dt) {
    if (!pushed && driver.s >= at) { pushed = true; sim.push(push); }
    sim.step(driver.act(sim.senses(), dt), dt);
  }
  const ok = driver.finished && !sim.fallen, end = ok ? '' : `${sim.fallen ? 'fell' : 'stuck'} ${driver.s.toFixed(2)}`;
  sim.free();
  return end;
};
const ends: string[] = [];
let count = 0;
if (mode === 'shoves') {
  for (let i = 0; i < 15; i++) {
    const at = 0.9 + 2.8 * random(), angle = 2 * Math.PI * random(), size = 0.05 + 0.1 * random(), turn = 0.4 * (random() - 0.5);
    for (const name of ['Up the stairs', 'Down the stairs']) { count++; const e = drive(name, at, [size * Math.cos(angle), size * Math.sin(angle), turn]); if (e) ends.push(`${name.split(' ')[0].toLowerCase()} ${e}`); }
  }
} else {
  for (let i = 0; i < Number(many ?? 12); i++) {
    const at = 0.5 + random(), angle = 2 * Math.PI * random(), size = 0.02 * random();
    count++; const e = drive(mode === 'climbs' ? 'Up the stairs' : 'Down the stairs', at, [size * Math.cos(angle), size * Math.sin(angle), 0]); if (e) ends.push(e);
  }
}
console.log(`${mode}: ${count - ends.length} of ${count}${ends.length ? ` (${ends.join(', ')})` : ''}`);
