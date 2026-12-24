// How well does a robot of other dimensions drive its tuned stride on the usual 10" stairs? The stride is used for every tread, as in
// tools/drive-check.ts, with the same spare range for balancing.
// variant file.json climbs|descents count  (SEED gives other nudges)   or   variant file.json shoves  (SEED: 15 shoves each way, as research/shoves.ts)
// Also prints the mean time of the drives that arrive, and how hard each motor worked in them. LINK as in research/shoves.ts.
import { readFileSync } from 'node:fs';
import { COURSES } from '../src/core/courses';
import { PlanDriver } from '../src/core/driver';
import { DEG } from '../src/core/math';
import { defaultSettings } from '../src/core/motors';
import { PhysicsSim, type Links } from '../src/core/physics-sim';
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
const links: Links = Object.fromEntries((process.env.LINK ?? '').split(',').filter(Boolean).map((part) => {
  const [name, stiffness, play, rotor] = part.split(':'); const slide = name === 'slide';
  return [name, { stiffness: Number(stiffness) * (slide ? 1000 : 1), play: Number(play) * (slide ? 0.001 : Math.PI / 180), rotor: Number(rotor) }];
}));
const names = ['yaw', 'elbow', 'slide', 'steer', 'drive'] as const;
const loads: Record<string, number[]> = Object.fromEntries(names.map((n) => [n, []]));
const times: number[] = [];
const random = mulberry32(Number(process.env.SEED ?? 1)), s = defaultSettings(), dt = 1 / 120;
const drive = (name: string, at: number, push: [number, number, number]) => {
  const course = COURSES[name as never] as never, plan = makePlan(course, set);
  const driver = new PlanDriver(robot, s, plan, true), sim = new PhysicsSim(robot, course, plan.poses[0].state, s.motors, undefined, links);
  let pushed = false, t = 0;
  const mine: Record<string, number[]> = Object.fromEntries(names.map((n) => [n, []]));
  for (; t < 60 && !driver.finished && !sim.fallen; t += dt) {
    if (!pushed && driver.s >= at) { pushed = true; sim.push(push); }
    sim.step(driver.act(sim.senses(), dt), dt);
    for (const e of sim.efforts) for (const n of names) mine[n].push(Math.abs(e[n]));
  }
  const ok = driver.finished && !sim.fallen;
  if (ok) { times.push(t); for (const n of names) loads[n].push(...mine[n]); }
  const end = ok ? '' : `${sim.fallen ? 'fell' : 'stuck'} ${driver.s.toFixed(2)}`;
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
const q = (a: number[], f: number) => { const b = Float64Array.from(a).sort(); return b[Math.floor(f * (b.length - 1))] ?? NaN; };
if (times.length) console.log(`  time ${(times.reduce((a, b) => a + b, 0) / times.length).toFixed(1)} s | ${names.map((n) => `${n} rms ${Math.sqrt(loads[n].reduce((a, b) => a + b * b, 0) / loads[n].length).toFixed(2)} 99% ${q(loads[n], 0.99).toFixed(2)} peak ${q(loads[n], 1).toFixed(1)}`).join(' | ')}`);
