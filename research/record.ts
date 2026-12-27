// Records test drives for the test viewer (tests.html): the robot's motion 30 times a second, what it was doing, any
// shove, and how it ended. One drive per call, so that many can run at once:
//   record <set> <index>     writes public/tests/<set>/<index>.json, unless it is there already
//   record <set> count       prints how many drives the set has
//   record index             gathers what the drives ended as into public/tests/index.json
// Sets: shoves (30 shoves as research/shoves.ts, SEED 7), courses (every course, plain and nudged), and two of the motor
// layouts in research/results/layouts with the same 30 shoves (as variant ... shoves, SEED 101), and the first 30 again with
// arms and shin that bend (flex-draft).
import { existsSync, mkdirSync, readFileSync, readdirSync, renameSync, writeFileSync } from 'node:fs';
import { COURSES, type CourseName } from '../src/core/courses';
import { PlanDriver } from '../src/core/driver';
import { DEG, type Vec3 } from '../src/core/math';
import { defaultSettings } from '../src/core/motors';
import { TODAYS_LAYOUT, type MotorLayout } from '../src/core/parts';
import { DRAFT_FLEX, type Flex } from '../src/core/flex';
import { PhysicsSim, type Links } from '../src/core/physics-sim';
import { makePlan } from '../src/core/plan';
import { parseSolution } from '../src/core/solution';
import { strides } from '../src/core/stride-set';
import type { StrideSet } from '../src/core/strides';
import { initCollision } from '../src/core/validate';
import { mulberry32 } from '../tools/cmaes';

const OUT = 'public/tests';
const DT = 1 / 120;
/** Ticks between frames: 30 a second. */
const EVERY = 4;

interface Drive { course: CourseName; title: string; push?: { at: number; v: Vec3 } }
interface TestSet { title: string; about: string; set: StrideSet; layout: MotorLayout; longest: number; drives: Drive[]; flex?: Flex; links?: Links; steady?: number; smoothing?: number }

function shoveList(seed: number) {
  const random = mulberry32(seed);
  return Array.from({ length: 15 }, () => {
    const at = 0.9 + 2.8 * random(), angle = 2 * Math.PI * random(), size = 0.05 + 0.1 * random(), turn = 0.4 * (random() - 0.5);
    return { at, angle, size, turn };
  });
}
const shoves = (seed: number): Drive[] => shoveList(seed).flatMap(({ at, angle, size, turn }, i) => (['Up the stairs', 'Down the stairs'] as CourseName[]).map((course) => ({
  course, title: `${course.split(' ')[0]} ${i + 1}: shoved at ${(size).toFixed(2)} m/s, ${Math.round(((angle / DEG) % 360))}°`,
  push: { at, v: [size * Math.cos(angle), size * Math.sin(angle), turn] as Vec3 },
})));

function layoutSet(name: string, layout: MotorLayout, title: string): TestSet {
  const { design, gait } = parseSolution(JSON.parse(readFileSync(`research/results/layouts/tuning/${name}.json`, 'utf8')))!;
  const wider = ([a, b]: [number, number], by: number): [number, number] => [a - by, b + by];
  const robot = { ...design, limits: { ...design.limits, slide: wider(design.limits.slide, 0.03), yaw: wider(design.limits.yaw, 10 * DEG) } };
  return { title, about: `Stride ${name} on 10" stairs, 30 shoves (SEED 101), as research/variant.ts`, layout, longest: 60,
    set: { ...strides, design: robot, steps: strides.steps.map((s) => ({ run: s.run, gait })) }, drives: shoves(101) };
}

function sets(): Record<string, TestSet> {
  const random = mulberry32(1);
  const courses: Drive[] = (Object.keys(COURSES) as CourseName[]).flatMap((course) => {
    const at = 0.5 + random(), angle = 2 * Math.PI * random(), size = 0.02 * random();
    return [{ course, title: course }, { course, title: `${course}, nudged`, push: { at, v: [size * Math.cos(angle), size * Math.sin(angle), 0] as Vec3 } }];
  });
  return {
    shoves: { title: 'Shoved on the stairs', about: 'Today\'s robot and strides, 15 shoves each way (research/shoves.ts, SEED 7)', set: strides, layout: TODAYS_LAYOUT, longest: 45, drives: shoves(7) },
    courses: { title: 'Every course', about: 'Today\'s robot and strides, each course plain and with a small nudge', set: strides, layout: TODAYS_LAYOUT, longest: 90, drives: courses },
    'layout-today': layoutSet('shin-end_steer-wheel_1', { shin: 'end', steer: 'wheel' }, 'Motors as today, one stride for all'),
    'layout-hub': layoutSet('shin-hub_steer-hub_1', { shin: 'hub', steer: 'hub' }, 'Shin and steering motors at the hub'),
    'flex-draft': { title: 'Shoved, with arms and shin that bend', about: 'As "Shoved on the stairs", but the drafted arms (60 x 30 x 2 aluminium) and shin (30 x 30 x 2) bend and twist, and the bearings tilt (flex.ts). The driver pushes back on rocking at 2000 N per m/s and smooths its gyro over 20 ms', set: strides, layout: TODAYS_LAYOUT, longest: 45, drives: shoves(7), flex: DRAFT_FLEX, steady: 2000, smoothing: 0.02 },
  };
}

const r4 = (x: number) => Math.round(x * 1e4) / 1e4;
const r2 = (x: number) => Math.round(x * 100) / 100;

function record(name: string, index: number) {
  const ts = sets()[name], drive = ts.drives[index];
  const file = `${OUT}/${name}/${index}.json`;
  if (existsSync(file)) return;
  const course = COURSES[drive.course], s = defaultSettings(), plan = makePlan(course, ts.set);
  const robot = ts.set.design, driver = new PlanDriver(robot, s, plan, true);
  if (ts.steady) driver.steady = ts.steady;
  if (ts.smoothing) driver.smoothing = ts.smoothing;
  const sim = new PhysicsSim(robot, course, plan.poses[0].state, s.motors, undefined, ts.links, ts.flex);
  const frames: number[][] = [], doing: [number, string][] = [];
  let pushed = !drive.push, pushT: number | null = null, t = 0, tick = 0;
  const peak = { yaw: 0, elbow: 0, slide: 0, steer: 0, drive: 0 };
  const frame = () => {
    const b = sim.state.body;
    frames.push([r4(t), ...b.p.map(r4), r4(b.yaw), r4(b.pitch), r4(b.roll), ...sim.state.legs.flatMap((l, k) => {
      const e = sim.efforts[k];
      return [r4(l.yaw), r4(l.elbow), r4(l.slide), r4(l.steer), r4(sim.legs[k].rolled), sim.touching[k] ? 1 : 0, r2(e.yaw), r2(e.elbow), r2(e.slide), r2(e.steer), r2(e.drive)];
    })]);
  };
  frame();
  while (t < ts.longest && !driver.finished && !sim.fallen) {
    if (!pushed && driver.s >= drive.push!.at) { pushed = true; pushT = r4(t); sim.push(drive.push!.v); }
    sim.step(driver.act(sim.senses(), DT), DT);
    t += DT;
    tick++;
    for (const e of sim.efforts) for (const k of Object.keys(peak) as (keyof typeof peak)[]) peak[k] = Math.max(peak[k], Math.abs(e[k]));
    if (doing.at(-1)?.[1] !== driver.doing) doing.push([r4(t), driver.doing]);
    if (tick % EVERY === 0) frame();
  }
  if (tick % EVERY !== 0) frame();
  const end = driver.finished && !sim.fallen ? 'arrived' : sim.fallen ? 'fell' : 'stuck';
  const out = { set: name, index, title: drive.title, course: drive.course, end, time: r2(t), along: r2(driver.s), length: r2(plan.length),
    push: drive.push && { ...drive.push, t: pushT }, peak: Object.fromEntries(Object.entries(peak).map(([k, v]) => [k, r2(v)])), doing, frames };
  sim.free();
  mkdirSync(`${OUT}/${name}`, { recursive: true });
  writeFileSync(file + '.part', JSON.stringify(out));
  renameSync(file + '.part', file);
}

function index() {
  const all = sets();
  const out = Object.entries(all).map(([name, ts]) => {
    const drives = ts.drives.map((_, i) => {
      const f = `${OUT}/${name}/${i}.json`;
      if (!existsSync(f)) return null;
      const { title, course, end, time, along, length, push, peak } = JSON.parse(readFileSync(f, 'utf8'));
      return { index: i, title, course, end, time, along, length, push, peak };
    }).filter(Boolean);
    return { name, title: ts.title, about: ts.about, layout: ts.layout, design: ts.set.design, flexing: !!ts.flex, drives };
  });
  writeFileSync(`${OUT}/index.json`, JSON.stringify(out));
  for (const s of out) console.log(`${s.name}: ${s.drives.filter((d: any) => d.end === 'arrived').length} of ${s.drives.length} arrived`);
}

await initCollision();
const [a, b] = process.argv.slice(2);
if (a === 'index') index();
else if (b === 'count') console.log(sets()[a].drives.length);
else record(a, Number(b));
