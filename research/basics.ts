/**
 * Drives a learned driver through the basic exercises in Rapier, which it never trained in, and measures how steady it is, as
 * training/basics.py test does in MuJoCo. Uses the exercises held back for testing (training/models/basics-test.json).
 *   POLICY=policy.json [STAGES=stand,roll] [SENSE=perfect] [SHOVE=0] [FLEX=draft] [SEED=0] [PART=0/8] node basics.mjs
 * SEED gives other shoves. PART runs one share of the exercises; each prints a line of JSON per exercise, or without PART, a summary.
 */
import { readFileSync } from 'node:fs';
import { makeCourse } from '../src/core/course';
import { courseOf, type Exercise } from '../src/core/exercises';
import { parseFlex } from '../src/core/flex';
import { ZERO_JOINTS } from '../src/core/kinematics';
import { LearnedFollower, type Policy } from '../src/core/learned';
import { wrap } from '../src/core/math';
import { STRENGTH, defaultSettings } from '../src/core/motors';
import { PhysicsSim } from '../src/core/physics-sim';
import { ERRORLESS, REALISTIC, Sensors } from '../src/core/sensing';
import { strides } from '../src/core/stride-set';
import { mayCollide, robotParts } from '../src/core/parts';
import { contact, initCollision } from '../src/core/validate';

await initCollision();
await PhysicsSim.init?.();
const policy = JSON.parse(readFileSync(process.env.POLICY ?? 'training/policies/basics.json', 'utf8')) as Policy;
const seed = Number(process.env.SEED ?? 0);
const file = JSON.parse(readFileSync(process.env.EXERCISES ?? 'training/models/basics-test.json', 'utf8'));
const stages = process.env.STAGES?.split(',') ?? (file.stages as string[]);
const [part, parts] = (process.env.PART ?? '0/1').split('/').map(Number);
const flex = parseFlex(process.env.FLEX), most = Number(process.env.SHOVE ?? 0.15), d = strides.design;
type Lane = Omit<Exercise, 'reference'> & Exercise['reference'] & { at: [number, number] };
const lanes = (file.lanes as Lane[]).filter((l) => stages.includes(l.stage)).filter((_, i) => i % parts === part);

const rows: { stage: string; name: string; why: string; steps: number; shaking: number; tipping: number; pace: number; leave: number; leaving: number; far: number; strain: number; bumps: Record<string, number>; bumped: string }[] = [];
lanes.forEach((lane, index) => {
  const ref = { rate: lane.rate, from: lane.from, frames: lane.frames.map((f) => ({ ...f, p: [f.p[0] - lane.at[0], f.p[1] - lane.at[1], f.p[2]] as [number, number, number] })) };
  const course = courseOf(lane), first = ref.frames[0], dt = 1 / ref.rate;
  const start = { body: { p: first.p, yaw: first.yaw, pitch: 0, roll: 0 }, legs: first.joints.map(([yaw, elbow, slide, steer]) => ({ ...ZERO_JOINTS, yaw, elbow, slide, steer })) };
  const sim = new PhysicsSim(d, course, start, defaultSettings().motors, undefined, undefined, flex);
  // Exercises begin on the move: a shove gives the robot the hub's speed, and the wheels' motors catch up in a few steps.
  const v = [0, 1].map((k) => (ref.frames[1].p[k] - first.p[k]) * ref.rate);
  if (Math.hypot(...v) > 0.01) sim.push([v[0], v[1], 0]);
  const eyes = new Sensors(process.env.SENSE === 'perfect' ? ERRORLESS : REALISTIC, 1000 * part + index + 100000 * seed);
  const driver = new LearnedFollower(d, policy, ref, makeCourse(course).heightAt, lane.exit);
  const row = { stage: lane.stage as string, name: lane.name, why: '', steps: 0, shaking: 0, tipping: 0, pace: 0, leave: 0, leaving: 0, far: 0, strain: 0, bumps: {} as Record<string, number>, bumped: '' };
  let last: number[] | null = null, a = (index * 7919 + part + 1000003 * seed) >>> 0;
  const random = () => { a = (Math.imul(a, 1664525) + 1013904223) >>> 0; return a / 4294967296; };
  let shove = 0.8 + 2 * random();
  for (let k = 0; k <= Math.min(ref.frames.length - 3, lane.exit.frame + 290); k++) {
    if (most > 0 && k * dt >= shove) {
      const size = most * random(), way = 2 * Math.PI * random();
      sim.push([size * Math.cos(way), size * Math.sin(way), random() - 0.5]);
      shove += 1.5 + 2.5 * random();
      last = null;
    }
    sim.step(driver.act(eyes.read(sim.senses(), dt, sim.pressing)), dt);
    const { body, velocity, tipping } = sim.senses(), want = ref.frames[k + 1], next = ref.frames[k + 2];
    const planned = [0, 1].map((i) => (next.p[i] - want.p[i]) * ref.rate), was = [0, 1].map((i) => (want.p[i] - ref.frames[k].p[i]) * ref.rate);
    if (last && k > 30) row.shaking += [0, 1].reduce((s, i) => s + ((velocity[i] - last![i] - (planned[i] - was[i])) * ref.rate) ** 2, 0);
    last = [...velocity];
    row.steps++;
    row.tipping += tipping[0] ** 2 + tipping[1] ** 2;
    row.pace += (velocity[0] - planned[0]) ** 2 + (velocity[1] - planned[1]) ** 2;
    const away = Math.hypot(body.p[0] - want.p[0], body.p[1] - want.p[1]);
    row.far = Math.max(row.far, away);
    if (sim.efforts.some((e) => Math.abs(e.yaw) >= 0.95 * STRENGTH.yaw || Math.abs(e.elbow) >= 0.95 * STRENGTH.elbow)) row.strain++;
    if (Math.abs(k - lane.exit.frame) <= 15) { row.leaving++; row.leave += Math.hypot(velocity[0] - lane.exit.velocity[0], velocity[1] - lane.exit.velocity[1]); }
    // Knocks against anything but the ground under a tyre: training ends a run at the first, so they are counted apart.
    for (const b of sim.bumps()) {
      row.bumped ||= `${b.part} on ${touched(course, sim.state, b.leg, b.part)} at ${(k * dt).toFixed(1)} s`;
      row.bumps[b.part] = Math.max(row.bumps[b.part] ?? 0, Math.round(b.force));
    }
    if (Math.max(Math.abs(body.pitch), Math.abs(body.roll)) > 0.5) row.why = 'fell';
    else if (away > 0.25 || Math.abs(wrap(want.yaw - body.yaw)) > 0.5) row.why = 'lost its place';
    else if (sim.pressing.some((p, leg) => p > 5 && want.lift[leg] > 0.03)) row.why = 'put a wheel down early';
    if (row.why) { row.why += ` at ${(k * dt).toFixed(1)} s`; break; }
  }
  sim.free();
  rows.push(row);
  if (process.env.PART) console.log(JSON.stringify(row));
});
if (!process.env.PART) console.log(summary(rows));

/** What a part that knocked against something is nearest to: the surroundings or another part of the robot. */
function touched(course: ReturnType<typeof courseOf>, state: PhysicsSim['state'], leg: number, part: string): string {
  const all = robotParts(d, state), around = makeCourse(course).obstacles;
  const near = all.filter((a) => a.leg === leg && a.link === part).flatMap((a) => [...around, ...all.filter((b) => b.leg !== leg && mayCollide(a, b))].map((o) => ({ name: o.name, gap: contact(a, o, 0.05)?.distance ?? 1 })));
  const nearest = near.reduce((a, b) => (b.gap < a.gap ? b : a), { name: 'something', gap: 1 });
  return nearest.name;
}

function summary(all: typeof rows): string {
  return stages.map((s) => {
    const r = all.filter((x) => x.stage === s), sum = (f: (x: (typeof rows)[number]) => number) => r.reduce((t, x) => t + f(x), 0), n = Math.max(1, sum((x) => x.steps));
    return `  ${s.padEnd(14)}${r.filter((x) => !x.why).length} of ${r.length}, ${r.filter((x) => !x.why && !x.bumped).length} without touching anything; shaking ${Math.sqrt(sum((x) => x.shaking) / n).toFixed(2)} m/s2, rocking ${(Math.sqrt(sum((x) => x.tipping) / n) * 57.3).toFixed(1)} deg/s, `
      + `speed off by ${(1000 * Math.sqrt(sum((x) => x.pace) / n)).toFixed(0)} mm/s, leaving ${((1000 * sum((x) => x.leave)) / Math.max(1, sum((x) => x.leaving))).toFixed(0)} mm/s off, at most ${(1000 * (r.map((x) => x.far).sort((p, q) => p - q)[r.length >> 1] ?? 0)).toFixed(0)} mm away, `
      + `arms strained ${((100 * sum((x) => x.strain)) / n).toFixed(1)}%${r.some((x) => x.why) ? `; ${r.filter((x) => x.why).map((x) => `${x.name.split(',')[0]}: ${x.why}`).join('; ')}` : ''}`;
  }).join('\n');
}
