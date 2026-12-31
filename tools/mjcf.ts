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
import { mkdirSync, writeFileSync } from 'node:fs';
import { COURSES } from '../src/core/courses';
import { makeCourse, type Box, type Course } from '../src/core/course';
import { defaultStairs } from '../src/core/stairs';
import { LANE, LANES, SEEN, SPOTS, places, settleYard, yardPlans, type Which } from '../src/core/yard';
import { readFileSync } from 'node:fs';
import type { RobotDesign } from '../src/core/design';
import { legPoints, mountAngle, type RobotState } from '../src/core/kinematics';
import { add, scale, sub, type Rot, type Vec3 } from '../src/core/math';
import { STRENGTH, defaultSettings } from '../src/core/motors';
import { robotParts, type Part } from '../src/core/parts';
import { HOLD } from '../src/core/physics-sim';
import { makePlan } from '../src/core/plan';
import { strides } from '../src/core/stride-set';
import { GRAVITY } from '../src/core/dynamics';
import { initCollision } from '../src/core/validate';
import { balancePose } from '../src/core/learned';
import { DRAFT_FLEX } from '../src/core/flex';
import { PIROUETTE, reference } from '../src/core/reference';

// As in physics-sim.ts.
const TICK = 1 / 960;
const FRICTION = 0.8;
const STEER_ROTOR = 0.003;
const AHEAD = { yaw: 0.15, elbow: 0.15, slide: 0.03, steer: 0.5, drive: 0.5 };

const f = (v: number) => (Math.abs(v) < 1e-12 ? '0' : Number(v.toPrecision(9)).toString());
const v3 = (v: Vec3) => v.map(f).join(' ');

/** Quaternion (w x y z) of a frame whose axes, in world terms, are r[0], r[1], r[2]. */
function quat(r: Rot): [number, number, number, number] {
  const [[m00, m10, m20], [m01, m11, m21], [m02, m12, m22]] = r;
  const t = m00 + m11 + m22;
  if (t > 0) { const s = Math.sqrt(t + 1) * 2; return [0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s]; }
  if (m00 > m11 && m00 > m22) { const s = Math.sqrt(1 + m00 - m11 - m22) * 2; return [(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s]; }
  if (m11 > m22) { const s = Math.sqrt(1 + m11 - m00 - m22) * 2; return [(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s]; }
  const s = Math.sqrt(1 + m22 - m00 - m11) * 2; return [(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s];
}

/** Inertia of a body, world-aligned: `across` about any axis square to `axis`, `along` about it. */
function inertia(axis: Vec3, across: number, along: number): string {
  const n = Math.hypot(...axis), u = axis.map((x) => x / n);
  const I = (i: number, j: number) => (i === j ? across : 0) + (along - across) * u[i] * u[j];
  return [I(0, 0), I(1, 1), I(2, 2), I(0, 1), I(0, 2), I(1, 2)].map(f).join(' ');
}

/** A rod from `a` to `b` with extra mass at `b`, as physics-sim.ts's rod(). */
function rod(a: Vec3, b: Vec3, m: number, end: number, radius: number) {
  const along = sub(b, a), length = Math.hypot(...along);
  const centre = (m / 2 + end) / (m + end);
  const bend = (m * length ** 2) / 12 + length ** 2 * (m * (0.5 - centre) ** 2 + end * (1 - centre) ** 2);
  const twist = ((m + end) * radius ** 2) / 2;
  return `<inertial pos="${v3(scale(along, centre))}" mass="${f(m + end)}" fullinertia="${inertia(along, bend + twist / 2, twist)}"/>`;
}

const named: Record<string, number> = {};
/** A solid as a geom, placed relative to the body at `origin`. */
function geom(part: Part | { shape: Part['shape']; frame: Part['frame']; name: string }, origin: Vec3, extra = ''): string {
  const { shape, frame } = part;
  const p = sub(frame.p, origin);
  const name = `name="${part.name.replace(/ /g, '_')}_${(named[part.name] = (named[part.name] ?? 0) + 1)}"`;
  if (shape.type === 'capsule' || shape.type === 'cylinder') {
    const h = scale(frame.r[1], shape.half);
    return `<geom ${name} type="${shape.type}" fromto="${v3(sub(p, h))} ${v3(add(p, h))}" size="${f(shape.radius)}" ${extra}/>`;
  }
  if (shape.type === 'box') return `<geom ${name} type="box" pos="${v3(p)}" quat="${quat(frame.r).map(f).join(' ')}" size="${v3(shape.half)}" ${extra}/>`;
  throw new Error('wheels are meshes');
}

/** A tyre rounded across its whole width, as Rapier's round cylinder, as points of its convex hull. */
function tyre(d: RobotDesign, axle: Vec3): string {
  const a = axle.map((x) => x / Math.hypot(...axle)) as Vec3;
  const e1 = Math.abs(a[2]) < 0.9 ? [a[1], -a[0], 0] : [0, a[2], -a[1]];
  const n1 = Math.hypot(...e1), u = e1.map((x) => x / n1) as Vec3;
  const w: Vec3 = [a[1] * u[2] - a[2] * u[1], a[2] * u[0] - a[0] * u[2], a[0] * u[1] - a[1] * u[0]];
  const half = d.wheelWidth / 2, core = d.wheelRadius - half, pts: number[] = [];
  for (let i = 0; i < 48; i++) {
    const t = (2 * Math.PI * i) / 48, radial = add(scale(u, Math.cos(t)), scale(w, Math.sin(t)));
    for (let k = 0; k <= 8; k++) {
      const phi = -Math.PI / 2 + (Math.PI * k) / 8;
      pts.push(...add(scale(radial, core + half * Math.cos(phi)), scale(a, half * Math.sin(phi))));
    }
  }
  return pts.map(f).join(' ');
}

/** `course`: what to stand on; null for a bare floor, as for learning to balance, or boxes on a bare floor, as in the yard. */
export function mjcf(d: RobotDesign, state: RobotState, course: Parameters<typeof makeCourse>[0] | Box[] | Course[] | null, title: string, flex = false): string {
  for (const k of Object.keys(named)) delete named[k];
  const parts = robotParts(d, state);
  const { mass } = d;
  const p = state.body.p;
  const hubAcross = (mass.hub * (3 * d.hubRadius ** 2 + d.hubHeight ** 2)) / 12;
  const robot = 'contype="2" conaffinity="1"';
  const meshes: string[] = [];
  const legs = state.legs.map((j, leg) => {
    const q = legPoints(d, state, leg);
    const mine = parts.filter((x) => x.leg === leg);
    const on = (link: Part['link'], origin: Vec3) => mine.filter((x) => x.link === link && x.shape.type !== 'wheel').map((x) => geom(x, origin, robot)).join('\n');
    const m = mass.wheel, r2 = d.wheelRadius ** 2;
    meshes.push(`<mesh name="tyre${leg}" vertex="${tyre(d, q.axleDir)}"/>`);
    return `
    <body name="thigh${leg}" pos="${v3(sub(q.hip, p))}">
      <joint name="yaw${leg}" type="hinge" axis="0 0 1" ref="${f(j.yaw)}"/>
      ${rod(q.hip, q.knee, mass.thigh, mass.elbow, d.linkRadius)}
      ${on('thigh', q.hip)}
      <body name="forearm${leg}" pos="${v3(sub(q.knee, q.hip))}">
        <joint name="elbow${leg}" type="hinge" axis="0 0 1" ref="${f(j.elbow)}"/>
        ${rod(q.knee, q.ankle, mass.forearm, flex ? 0 : mass.carriage, d.linkRadius)}
        ${on('forearm', q.knee)}${flex ? `
        <body name="carriage${leg}" pos="${v3(sub(q.ankle, q.knee))}">
          <joint name="drop${leg}" type="slide" axis="0 0 1"/>
          <inertial pos="0 0 0" mass="${f(mass.carriage)}" diaginertia="0.0015 0.0015 0.0015"/>` : ''}
        <body name="shin${leg}" pos="${flex ? '0 0 0' : v3(sub(q.ankle, q.knee))}">${flex ? `
          <joint name="tiltx${leg}" type="hinge" axis="1 0 0"/>
          <joint name="tilty${leg}" type="hinge" axis="0 1 0"/>` : ''}
          <joint name="slide${leg}" type="slide" axis="0 0 -1" ref="${f(j.slide)}"/>
          ${rod(q.ankle, q.axle, mass.shin, 0, d.shinRadius)}
          ${on('shin', q.ankle)}
          <body name="fork${leg}" pos="${v3(sub(q.axle, q.ankle))}">
            <joint name="steer${leg}" type="hinge" axis="0 0 1" ref="${f(j.steer)}" armature="${f(STEER_ROTOR)}"/>
            <inertial pos="0 0 0" mass="${f(m / 4)}" diaginertia="${f((m / 8) * r2)} ${f((m / 8) * r2)} ${f((m / 8) * r2)}"/>
            ${on('fork', q.axle)}
            <body name="wheel${leg}" pos="0 0 0">
              <joint name="drive${leg}" type="hinge" axis="${v3(q.axleDir)}"/>
              <inertial pos="0 0 0" mass="${f((3 * m) / 4)}" fullinertia="${inertia(q.axleDir, ((3 * m * r2) / 16) * (1 + 1e-6), (3 * m * r2) / 8)}"/>
              <geom name="tyre${leg}" type="mesh" mesh="tyre${leg}" ${robot}/>
            </body>
          </body>
        </body>${flex ? `
        </body>` : ''}
      </body>
    </body>`;
  });
  const ground = 'contype="1" conaffinity="2"';
  const world = course === null ? `<geom name="floor" type="plane" size="6 6 0.1" ${ground}/>`
    : Array.isArray(course) && course.length && 'stairs' in course[0] ? [`<geom name="floor" type="plane" size="8 ${Math.ceil(course.length * LANE + 10)} 0.1" ${ground}/>`,
      // The yard: each place's obstacles, but the floor, which the plane stands for, moved LANE further left than the last.
      ...(course as Course[]).flatMap((c, i) => makeCourse(c).obstacles.filter((o) => o.name !== 'floor' && o.shape.type !== 'wheel').map((o) => geom(o, [0, -i * LANE, 0], ground)))].join('\n    ')
    : Array.isArray(course) ? [`<geom name="floor" type="plane" size="8 ${Math.ceil(Math.max(40, ...(course as Box[]).map((b) => Math.abs(b.y) + 10)))} 0.1" ${ground}/>`, ...makeCourse({ stairs: defaultStairs(), boxes: course as Box[] }).obstacles
      .filter((o) => o.kind === 'box').map((o) => geom(o, [0, 0, 0], ground))].join('\n    ')
    : makeCourse(course).obstacles.filter((o) => o.shape.type !== 'wheel')
      .map((o) => geom(o, [0, 0, 0], 'contype="1" conaffinity="2"')).join('\n    ');
  return `<mujoco model="dervish: ${title}">
  <!-- Made by tools/mjcf.ts from the design in src/core; don't edit. -->
  <compiler angle="radian" inertiafromgeom="false" autolimits="true"/>
  <option timestep="${f(TICK)}" gravity="0 0 ${f(-GRAVITY)}" integrator="implicitfast" cone="pyramidal"/>
  <default>
    <!-- Pyramidal friction and stiff contacts: with MuJoCo's defaults, the standing robot creeps sideways by a millimetre a second. -->
    <geom density="0" friction="${FRICTION} 0.005 0.0001" solref="0.005 1" rgba="0.75 0.75 0.8 1"/>
    <joint damping="0" armature="0"/>
  </default>
  <asset>
    ${meshes.join('\n    ')}
  </asset>
  <worldbody>
    <light pos="0 0 4" dir="0 0 -1" directional="true"/>
    ${world}
    <body name="hub" pos="${v3(p)}">
      <freejoint name="hub"/>
      <inertial pos="0 0 0" mass="${f(mass.hub)}" diaginertia="${f(hubAcross)} ${f(hubAcross)} ${f((mass.hub * d.hubRadius ** 2) / 2)}"/>
      ${parts.filter((x) => x.leg < 0).map((x) => geom(x, p, robot)).join('\n      ')}${legs.join('')}
    </body>
  </worldbody>
  <!-- The motor law (physics-sim.ts): the part that pushes against speed is here, so that MuJoCo works it out implicitly.
       Applied once a step, it sets the light hub and arms shaking: the hub turns easily, and all three arms push on it. -->
  <actuator>
${state.legs.map((_, leg) => (['yaw', 'elbow', 'slide', 'steer', 'drive'] as const).map((n) => `    <general name="${n}${leg}" joint="${n}${leg}" gainprm="1" biastype="affine" biasprm="0 0 ${f(-HOLD[n][0])}" forcerange="${f(-STRENGTH[n])} ${f(STRENGTH[n])}"/>`).join('\n')).join('\n')}
  </actuator>
</mujoco>
`;
}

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
