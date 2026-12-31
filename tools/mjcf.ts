/**
 * Writes the robot and a course as a MuJoCo model (MJCF), from the same design and parts the Rapier simulation uses, so
 * the two can't drift apart. Run: npm run mjcf. Writes training/models/<course>.xml for each course named (all by default)
 * and training/models/robot.json, which tells the Python side the joints, their starting values and the motors.
 *
 * Built as physics-sim.ts builds it: every body starts unturned, at the first pose of the course's plan, with the same masses
 * and inertias (rods with what sits at their far end; the fork a quarter of the wheel). Joints read as `LegJoints` do: the
 * slide is the distance down from the arm to the axle. Robot parts collide with the course but not with each other, as in
 * Rapier for now. With `flex`, the carriage hangs from the forearm on three joints, as in physics-sim.ts: it drops, and the
 * shin tilts about x and then y. They have no springs of their own: training/dervish/flex.py pulls them back as hard as beam
 * theory says the arms and shin would, for the pose at that moment, as physics-sim.ts's flexes() does.
 */
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { COURSES } from '../src/core/courses';
import { makeCourse, type Course } from '../src/core/course';
import { DRAFT_FLEX } from '../src/core/flex';
import { mountAngle, type RobotState } from '../src/core/kinematics';
import { balancePose } from '../src/core/learned';
import { STRENGTH, defaultSettings } from '../src/core/motors';
import { HOLD } from '../src/core/physics-sim';
import { makePlan } from '../src/core/plan';
import { PIROUETTE, reference } from '../src/core/reference';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';
import { LANE, LANES, SEEN, SPOTS, places, settleYard, yardPlans, type Which } from '../src/core/yard';
import { AHEAD, mjcf } from './model';

await initCollision();
const slug = (s: string) => s.toLowerCase().replace(/[^a-z0-9]+/g, '-').replace(/^-|-$/g, '');
const wanted = process.argv.slice(2);
const names = (wanted.length ? wanted : Object.keys(COURSES)) as (keyof typeof COURSES)[];
mkdirSync('training/models', { recursive: true });
const settings = defaultSettings();
const starts: Record<string, RobotState> = {};
for (const name of names) {
  const course = COURSES[name];
  if (!course) throw new Error(`No course called ${name}`);
  const plan = makePlan(course as never, strides);
  const state = plan.poses[0].state;
  starts[slug(name)] = state;
  writeFileSync(`training/models/${slug(name)}.xml`, mjcf(strides.design, state, course as never, name));
  writeFileSync(`training/models/${slug(name)}-flex.xml`, mjcf(strides.design, state, course as never, `${name}, flexible`, true));
}
// Balancing on two wheels on a bare floor: where the first climb up the stairs has a wheel highest, moved to the middle of
// the floor and kept still.
const { state: at, lifted, pose } = balancePose(strides.design, makePlan(COURSES['Up the stairs'] as never, strides));
const balance: RobotState = { body: { ...at.body, p: [0, 0, at.body.p[2]] }, legs: at.legs };
writeFileSync('training/models/balance.xml', mjcf(strides.design, balance, null, 'balancing on two wheels'));
writeFileSync('training/models/balance-flex.xml', mjcf(strides.design, balance, null, 'balancing on two wheels, flexible', true));
writeFileSync('training/models/robot.json', JSON.stringify({
  note: 'Made by tools/mjcf.ts; don\'t edit.',
  legs: strides.design.legs,
  joints: ['yaw', 'elbow', 'slide', 'steer', 'drive'],
  wheelRadius: strides.design.wheelRadius,
  hubRadius: strides.design.hubRadius,
  hold: HOLD, strength: STRENGTH, ahead: AHEAD, speeds: settings.motors, limits: strides.design.limits,
  mass: strides.design.mass,
  // For working out arm speeds from where the wheels roll (learned.ts, training/dervish/balance.py).
  kinematics: { hipRadius: strides.design.hipRadius, thigh: strides.design.thigh, forearm: strides.design.forearm, mounts: strides.design.legs === 3 ? [0, 1, 2].map((k) => mountAngle(strides.design, k)) : [] },
  totalMass: (() => { const m = strides.design.mass; return m.hub + strides.design.legs * (m.thigh + m.elbow + m.forearm + m.carriage + m.shin + m.wheel); })(),
  starts,
  balance: { state: balance, lifted, pose },
  // The drafted arms and shin (flex.ts): bending stiffness up and down and twisting stiffness, N m²; bearings and guide, N m/rad
  // and play, rad; damping as a share of critical.
  flex: { arm: { up: DRAFT_FLEX.arm.up, twist: DRAFT_FLEX.arm.twist }, shin: { up: DRAFT_FLEX.shin.up }, joint: DRAFT_FLEX.joint, guide: DRAFT_FLEX.guide, damping: DRAFT_FLEX.damping },
}, null, 1));
// The pirouette on the floor as a trained driver follows it (reference.ts), from a little before the first wheel lifts to
// a little after the last comes down. Training starts each robot somewhere along it, from the plan's state there.
if (names.includes('Pirouette on the floor' as never)) {
  const plan = makePlan(COURSES['Pirouette on the floor'] as never, strides);
  const r = reference(plan, PIROUETTE[0], PIROUETTE[1]);
  const round = (x: unknown): unknown => (typeof x === 'number' ? Number(x.toPrecision(7)) : Array.isArray(x) ? x.map(round) : x && typeof x === 'object' ? Object.fromEntries(Object.entries(x).map(([k, v]) => [k, round(v)])) : x);
  writeFileSync('training/models/pirouette.json', JSON.stringify(round({ note: 'Made by tools/mjcf.ts from the plan for "Pirouette on the floor"; don\'t edit.', course: 'pirouette-on-the-floor', ...r })));
}
// The yard (src/core/yard.ts): every place's obstacles on one floor, each lane's reference, and the ground's height in each
// place. Stepping through uses the version in src/core/through.json.
const through = JSON.parse(readFileSync('src/core/through.json', 'utf8'));
/** Writes one yard: the training yard as yard.*, the test yard as yard-test.*. */
function writeYard(which: Which, name: string): string {
  settleYard(strides, through, which);
  const lanes = yardPlans(strides, through);
  const yardStart = lanes[0].plan.poses[0].state;
  const shift = (frames: typeof lanes[0]['reference']['frames'], y: number) => frames.map((f) => ({ ...f, p: [f.p[0], f.p[1] + y, f.p[2]] }));
  const placeCourses: Course[] = Array.from({ length: places() }, (_, i) => LANES.find((l) => l.place === i)!.course);
  writeFileSync(`training/models/${name}.xml`, mjcf(strides.design, yardStart, placeCourses, which === 'train' ? 'the training yard' : 'the test yard'));
  writeFileSync(`training/models/${name}-flex.xml`, mjcf(strides.design, yardStart, placeCourses, which === 'train' ? 'the training yard, flexible' : 'the test yard, flexible', true));
  {
    const meta = JSON.parse(readFileSync('training/models/robot.json', 'utf8'));
    meta.starts[name] = yardStart;
    writeFileSync('training/models/robot.json', JSON.stringify(meta, null, 1));
  }
  // The ground's height in each place, in its own frame, every HEIGHT_STEP from HEIGHT_FROM: millimetres as 16-bit integers,
  // place by place, x by x, y by y.
  const HEIGHT_STEP = 0.02, HEIGHT_FROM: [number, number] = [-7, -3], HEIGHT_SIZE: [number, number] = [600, 300];
  {
    const grid = new Uint16Array(placeCourses.length * HEIGHT_SIZE[0] * HEIGHT_SIZE[1]);
    let k = 0;
    for (const c of placeCourses) {
      const world = makeCourse(c);
      for (let i = 0; i < HEIGHT_SIZE[0]; i++) for (let j = 0; j < HEIGHT_SIZE[1]; j++) {
        grid[k++] = Math.round(1000 * Math.max(0, world.heightAt!(HEIGHT_FROM[0] + i * HEIGHT_STEP, HEIGHT_FROM[1] + j * HEIGHT_STEP)));
      }
    }
    writeFileSync(`training/models/${name}-heights.bin`, new Uint8Array(grid.buffer));
  }
  const roundAll = (x: unknown): unknown => (typeof x === 'number' ? Number(x.toPrecision(7)) : Array.isArray(x) ? x.map(roundAll) : x && typeof x === 'object' ? Object.fromEntries(Object.entries(x).map(([k, v]) => [k, roundAll(v)])) : x);
  writeFileSync(`training/models/${name}.json`, JSON.stringify(roundAll({
    note: 'Made by tools/mjcf.ts from src/core/yard.ts; don\'t edit.', through, laneWidth: LANE,
    heights: { file: `${name}-heights.bin`, from: HEIGHT_FROM, step: HEIGHT_STEP, size: HEIGHT_SIZE, places: placeCourses.length, spots: SPOTS, seen: SEEN },
    lanes: LANES.map((lane, i) => ({ name: lane.name, through: lane.through, place: lane.place, ...lanes[i].reference, frames: shift(lanes[i].reference.frames, lane.place * LANE) })),
  })));
  return `${name}: ${LANES.length} lanes in ${placeCourses.length} places, ${lanes.reduce((n, l) => n + l.reference.frames.length, 0)} frames`;
}
const yards = [writeYard('test', 'yard-test'), writeYard('train', 'yard')];
console.log(`wrote ${names.length} models and the yards (${yards.join('; ')}) to training/models`);
