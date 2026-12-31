/**
 * Basic exercises for a learned driver, simplest first: stand, roll, turn, shift weight, lift a wheel and put it down again,
 * step one wheel up or down a single step, and cross nothing at all as the planner crosses obstacles: pirouetting, and stepping
 * through. Each has a speed and direction for the hub to enter and to leave with, so that
 * exercises run into each other and stopping is only one way to end. Written as motions in time, not paths: the wheels keep
 * their places in a formation that travels, and the hub moves within it as balance needs (momentum.ts, as the planner does).
 *
 * tools/basics.ts writes them for training (training/models/basics.*).
 */
import { balancedBody } from './balance';
import { inBox, makeCourse, type Box, type Course, topEdge } from './course';
import type { RobotDesign } from './design';
import { loadsAt } from './dynamics';
import { ZERO_JOINTS, footPose, reachWithin, type BodyPose, type FootPose, type LegJoints, type RobotState } from './kinematics';
import { wrap } from './math';
import { massHeight, misses, shiftsFor, type Moment } from './momentum';
import { defaultSettings } from './motors';
import { makePlan, planAt, rollingLegs, type Plan } from './plan';
import { reference as referenceOf, stretch, type Frame, type Reference } from './reference';
import { between } from './smooth';
import { defaultStairs, type StairSpec } from './stairs';
import { strides } from './stride-set';
import type { ThroughParams } from './strides';
import through from './through.json';
import { validate } from './validate';

type Vec2 = [number, number];
export const STAGES = ['stand', 'roll', 'turn', 'shift', 'lift', 'place', 'roll and lift', 'step up', 'step down', 'pirouette', 'step through', 'cross a bar', 'cross a platform', 'pirouette back', 'up stairs', 'down stairs'] as const;
type Crossing = 'pirouette' | 'step through' | 'cross a bar' | 'cross a platform';
const CROSSINGS: readonly Stage[] = ['pirouette', 'step through', 'cross a bar', 'cross a platform'];
export type Stage = (typeof STAGES)[number];

/** Where the robot should be going when an exercise ends: the hub's speed (m/s, in the world's axes) and turning (rad/s). */
export interface Exit { frame: number; velocity: Vec2; turning: number; /** How fast its direction of travel turns, rad/s: as fast as it does, round a bend. */ bending: number }
export interface Exercise { name: string; stage: Stage; boxes: Box[]; /** A flight of stairs, starting at x = 0. */ stairs?: StairSpec; reference: Reference; exit: Exit }

const RATE = 120;
/** Every exercise carries on as it leaves for this long, s, so that its end is never the end of a run. */
export const CARRY_ON = 2.5;
/** Where exercises happen: the middle of the floor before the stairs. */
const MIDDLE: Vec2 = [-3, 0];
/** Wheels keep this far from a step's edge, m, on either side of it. */
const EDGE = 0.08;
/** Seconds to lean back to the middle after a wheel has landed. */
const BACK = 1.1;
/** Furthest from square that standing wheels point to the line between them while the third is up, rad. */
const SQUARE = 0.5;
/** The course an exercise's boxes stand on: a bare floor. */
export const floorWith = (boxes: Box[]): Course => ({ stairs: { ...defaultStairs(), risers: 0, wallLeft: false, wallRight: false, railLeft: false, railRight: false }, boxes, path: [] });
/** The course an exercise happens on. */
export const courseOf = (x: Pick<Exercise, 'boxes' | 'stairs'>): Course => ({ ...floorWith(x.boxes), ...(x.stairs && { stairs: x.stairs }) });

/** From 0 to 1 with no speed or acceleration at either end. */
const quint = (t: number) => { const x = Math.max(0, Math.min(1, t)); return x * x * x * (10 - 15 * x + 6 * x * x); };

interface Lift {
  leg: number;
  /** Seconds at which it leaves the ground, is up, starts down and lands. */
  at: [number, number, number, number];
  /** How far above the higher of where it stood and where it lands. */
  height: number;
  /** Where it lands from where it stood, in the formation's own axes, and how much higher. */
  move: Vec2;
  rise: number;
}
interface Motion {
  /** Seconds, without what follows. */
  length: number;
  yaw: number;
  /** Speed (m/s) and direction (rad, in the world) entering and leaving, and when the change happens. */
  speed: [number, number];
  way: [number, number];
  change: [number, number];
  /** Turning: rad for each metre travelled; or on the spot, rad/s entering and leaving. */
  bend: number;
  /** Its direction of travel turns with it, round a bend; otherwise it turns as it rolls straight on. */
  round?: boolean;
  spin?: [number, number];
  /** Wheel places in the formation, and heights they start at. */
  places: Vec2[];
  heights: number[];
  /** Hub moved off the middle, in the formation's axes: there by the first time, and back from the second. */
  shift?: { by: Vec2; at: [number, number, number, number] };
  lift?: Lift;
  boxes: Box[];
}

const turned = (a: number, [x, y]: Vec2): Vec2 => [Math.cos(a) * x - Math.sin(a) * y, Math.sin(a) * x + Math.cos(a) * y];

/** Works out a motion frame by frame; null if the robot couldn't do it. */
function solve(d: RobotDesign, m: Motion): { reference: Reference; exit: Exit } | null {
  const dt = 1 / RATE, n = Math.round((m.length + CARRY_ON) * RATE) + 1;
  const low = d.wheelRadius + d.limits.slide[0];
  let [x, y] = [0, 0], yaw = m.yaw;
  const bodies: BodyPose[] = [], feet: (FootPose & { planted: boolean })[][] = [];
  let last: number[] | null = null;
  const speeds: { v: Vec2; w: number }[] = [];
  for (let i = 0; i < n; i++) {
    const t = i * dt, f = quint((t - m.change[0]) / (m.change[1] - m.change[0]));
    const v = m.speed[0] + (m.speed[1] - m.speed[0]) * f, way = m.way[0] + wrap(m.way[1] - m.way[0]) * f + (m.round ? yaw - m.yaw : 0);
    const w = m.spin ? m.spin[0] + (m.spin[1] - m.spin[0]) * f : m.bend * v;
    const go: Vec2 = m.spin ? [0, 0] : [Math.cos(way), Math.sin(way)];
    const curl = m.spin ? Math.sign(m.spin[0] + m.spin[1]) : m.bend;
    const l = m.lift, up = l && t > l.at[0] && t < l.at[3];
    const moved = l ? quint((t - l.at[0]) / (l.at[3] - l.at[0])) : 0;
    const now = m.places.map((p, leg) => {
      const mine = l && leg === l.leg;
      const at = turned(yaw, mine ? [p[0] + l.move[0] * moved, p[1] + l.move[1] * moved] : p);
      // Along the way it rolls, whichever way round is nearer to how it was.
      let heading = Math.atan2(go[1] + curl * at[0], go[0] - curl * at[1]);
      if (last) heading = last[leg] + wrap(heading - last[leg]);
      let z = m.heights[leg];
      if (mine) {
        const from = z, to = z + l.rise, top = Math.max(from, to) + l.height;
        z = t <= l.at[0] ? from : t >= l.at[3] ? to : t < l.at[1] ? from + (top - from) * quint((t - l.at[0]) / (l.at[1] - l.at[0]))
          : t < l.at[2] ? top : top + (to - top) * quint((t - l.at[2]) / (l.at[3] - l.at[2]));
      }
      return { point: [x + at[0], y + at[1], z] as [number, number, number], heading, planted: !(mine && up) };
    });
    last = now.map((q) => q.heading);
    const s = m.shift, lean = s ? quint((t - s.at[0]) / (s.at[1] - s.at[0])) - quint((t - s.at[2]) / (s.at[3] - s.at[2])) : 0;
    const off = s ? turned(yaw, [s.by[0] * lean, s.by[1] * lean]) : [0, 0];
    bodies.push({ p: [x + off[0], y + off[1], 0], yaw, pitch: 0, roll: 0 });
    feet.push(now);
    speeds.push({ v: [v * go[0], v * go[1]], w });
    x += v * go[0] * dt;
    y += v * go[1] * dt;
    yaw += w * dt;
  }
  // The middle of the way travelled goes to the middle of the floor; boxes are placed the same.
  const wanted = feet.map((f) => f.reduce((s, q) => s + (q.planted ? q.point[2] : 0), 0) / f.filter((q) => q.planted).length + low + 0.06);
  const floor = feet.map((f) => Math.max(...f.map((q) => q.point[2])) + low + 0.012);
  const ceiling = feet.map((f) => Math.min(...f.map((q) => q.point[2])) + d.wheelRadius + d.limits.slide[1] - 0.02);
  between(floor, ceiling, 50, wanted).forEach((z, i) => { bodies[i].p[2] = z; });

  const times = bodies.map((_, i) => i * dt);
  const rest = rollingLegs(d);
  let states: RobotState[] = [];
  let miss = 0;
  const pose = () => {
    let legs: LegJoints[] = rest;
    miss = 0;
    states = bodies.map((body, i) => {
      legs = feet[i].map((q, leg) => { const r = reachWithin(d, body, leg, q, legs[leg], Infinity); miss = Math.max(miss, r.miss); return r.joints; });
      return { body: { ...body, p: [...body.p] as [number, number, number] }, legs };
    });
  };
  const downAt = (i: number) => feet[i].flatMap((q, leg) => (q.planted ? [leg] : []));
  if (m.lift) {
    // Lean over the two wheels that stay down, unhurried, so as to be there and still when the third leaves the ground; and
    // back after it lands. Momentum is put right below; left to that alone, the hub would go at the last moment, in a jerk.
    const [a, b] = [m.lift.at[0], m.lift.at[3]].map((t) => Math.round(t * RATE)), every = 10;
    const down = [0, 1, 2].filter((leg) => leg !== m.lift!.leg), leans: Vec2[] = [];
    let near: Vec2 = [0, 0], legs: LegJoints[] = rest;
    for (let i = a; i < b + every; i += every) {
      const k = Math.min(i, b), body = { ...bodies[k], p: [bodies[k].p[0] + near[0], bodies[k].p[1] + near[1], bodies[k].p[2]] as [number, number, number] };
      const solved = feet[k].map((q, leg) => reachWithin(d, body, leg, q, legs[leg], Infinity));
      const over = balancedBody(d, { body, legs: solved.map((q) => q.joints) }, down);
      if (!over) return null;
      legs = solved.map((q) => q.joints);
      near = [over.p[0] - bodies[k].p[0], over.p[1] - bodies[k].p[1]];
      leans.push(turned(-bodies[k].yaw, near));
    }
    bodies.forEach((body, i) => {
      const at = (Math.max(a, Math.min(b, i)) - a) / every, j = Math.min(leans.length - 1, Math.floor(at)), g = at - j, next = leans[Math.min(leans.length - 1, j + 1)];
      const share = i < a ? quint((i / RATE - 0.1) / (m.lift!.at[0] - 0.15)) : i > b ? 1 - quint((i / RATE - m.lift!.at[3] - 0.05) / BACK) : 1;
      const [ox, oy] = turned(body.yaw, [(leans[j][0] * (1 - g) + next[0] * g) * share, (leans[j][1] * (1 - g) + next[1] * g) * share]);
      body.p[0] += ox;
      body.p[1] += oy;
    });
  }
  pose();
  if (miss > 1e-3) return null;
  for (let round = 0; ; round++) {
    const moments = states.map((state, i): Moment => ({ state, down: downAt(i) }));
    const off = misses(d, moments, times);
    if (round === 5) {
      if (off.some((o) => o && Math.abs(o.by) > 0.006)) return null;
      break;
    }
    if (round && off.every((o) => !o || Math.abs(o.by) < 0.001)) break;
    const shifts = shiftsFor(off, times, moments.map((q) => massHeight(d, q)));
    bodies.forEach((b, i) => { b.p[0] += shifts[i][0]; b.p[1] += shifts[i][1]; });
    pose();
    if (miss > 1e-3) return null;
  }
  const world = makeCourse(floorWith(m.boxes));
  for (let i = 0; i < n; i += 8) {
    const report = validate(d, world, states[i], 0.01);
    if (report.violations.length || feet[i].some((q, leg) => q.planted && !report.wheels[leg].planted)) return null;
  }
  // Turning a wheel about to leave the plan's floor, or a joint too fast, isn't a basic exercise.
  const most = [2, 2, 0.8, 9];
  const frames: Frame[] = [];
  const l = m.lift;
  for (let i = 0; i < n; i++) {
    const j = Math.max(1, Math.min(n - 2, i));
    const { legs: load, grip } = loadsAt(d, [states[j - 1], states[j], states[j + 1]], [dt, dt], downAt(j));
    if (grip > 0.45) return null;
    const joints = states[i].legs.map((q) => [q.yaw, q.elbow, q.slide, q.steer]);
    const [a, b] = i < n - 1 ? [i, i + 1] : [i - 1, i];
    const rate = states[a].legs.map((q, leg) => { const r = states[b].legs[leg]; return [r.yaw - q.yaw, r.elbow - q.elbow, r.slide - q.slide, wrap(r.steer - q.steer)].map((v) => v / dt); });
    if (rate.some((r) => r.some((v, k) => Math.abs(v) > most[k]))) return null;
    frames.push({
      t: i * dt, p: states[i].body.p, yaw: states[i].body.yaw, joints,
      speeds: rate.map((r, leg) => {
        const [q, s] = [feet[a][leg], feet[b][leg]];
        return [...r, q.planted && s.planted ? ((s.point[0] - q.point[0]) * Math.cos(q.heading) + (s.point[1] - q.point[1]) * Math.sin(q.heading)) / dt : 0];
      }),
      effort: load.map((e) => [e.yaw, e.elbow, e.slide, e.drive]),
      planted: feet[i].map((q) => q.planted),
      lift: feet[i].map((q, leg) => (q.planted || !l ? 0 : Math.max(0, q.point[2] - Math.max(m.heights[leg], m.heights[leg] + l.rise)))),
    });
  }
  const end = Math.round(m.length * RATE);
  return { reference: { rate: RATE, from: 0, frames }, exit: { frame: end, velocity: speeds[end].v, turning: speeds[end].w, bending: m.round ? speeds[end].w : 0 } };
}

/** The same small seeded generator as yard.ts. */
function random(seed: number): () => number {
  let a = seed;
  return () => {
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/** Draws `count` exercises of a stage that the robot can do. */
/** The planner's own way of crossing something, on a bare floor (it steps over a mat 1 mm thick, which is left out): the arms swing
 *  fast on two wheels while it travels and turns. Some are slower than it would go. Or a real bar or platform, at any angle up to 30°. */
function crossing(stage: Crossing, u: (a: number, b: number) => number, some: (p: number) => boolean): Exercise | null {
  const settings = defaultSettings(), calm = some(0.3) ? 1 : u(0.45, 1), way = u(-Math.PI, Math.PI), reach = u(1.5, 1.8), aside = u(-0.15, 0.15);
  settings.speed = u(0.25, 0.5);
  for (const k of ['yaw', 'elbow', 'slide', 'steer'] as const) settings.motors[k] *= calm;
  const real = stage === 'cross a bar' || stage === 'cross a platform';
  const box = { x: MIDDLE[0], y: MIDDLE[1], depth: 0.06, width: 1.6, height: 0.001, yaw: way + u(-0.5, 0.5) };
  if (stage === 'cross a bar') Object.assign(box, { depth: u(0.03, 0.12), height: u(0.02, 0.15) });
  if (stage === 'cross a platform') Object.assign(box, { depth: u(0.9, 1.6), width: u(1.4, 2), height: u(0.04, 0.19) });
  const far = reach + (real ? box.depth / 2 : 0), stepping = stage === 'step through' || (real && some(0.6));
  const end = (by: number, off: number): Vec2 => [MIDDLE[0] + by * Math.cos(way) - off * Math.sin(way), MIDDLE[1] + by * Math.sin(way) + off * Math.cos(way)];
  const set = stepping ? { ...strides, through: through as ThroughParams } : strides;
  const plan = makePlan({ ...floorWith([box]), path: [end(-far, aside), end(far, -aside)] }, set, settings);
  const as = { pirouette: 'pirouette', 'step through': 'stepping through', 'cross a bar': null, 'cross a platform': null }[stage];
  if (plan.problems.length || !plan.stepping.length || plan.poses.some((p) => p.problems.length) || (as && !plan.manoeuvres.every((m) => m === as))) return null;
  // Until it has stopped, or leaving while it still rolls.
  const [from, stopped] = stretch(plan), after = planAt(plan, plan.stepping[plan.stepping.length - 1][1]).time;
  const reference = referenceOf(plan, from, some(0.4) ? stopped : Math.min(stopped, after + u(1.5, 3)));
  const exit = exitOf(reference), going = Math.hypot(...exit.velocity);
  const what = { pirouette: 'Pirouette', 'step through': 'Step through', 'cross a bar': `Over a ${(1000 * box.height).toFixed(0)} mm bar, ${plan.manoeuvres[0]},`, 'cross a platform': `Over a ${(1000 * box.height).toFixed(0)} mm platform, ${plan.manoeuvres[0]},` }[stage];
  return { name: `${what} at ${Math.round(100 * calm)}% speed, leaving at ${going.toFixed(2)} m/s`, stage, boxes: real ? [box] : [], reference, exit };
}

/** Flights shared by the exercises of a set, as each has many parts to collide with: rises of 100 to 200 mm, treads of 229 to 330 mm,
 *  two to eight risers, 0.8 to 1.2 m wide, walls on either side or none. `set` tells those for training from those for testing. */
const FLIGHTS = 40;
function flight(set: number, i: number): StairSpec {
  const r = random(set * 7919 + 31 * i + 5), u = (a: number, b: number) => a + (b - a) * r();
  for (let k = 0; k < 5; k++) r();
  return { ...defaultStairs(), rise: u(0.1, 0.2), run: u(0.229, 0.33), risers: 2 + Math.floor(u(0, 7)), width: u(0.8, 1.2), wallLeft: r() < 0.5, wallRight: r() < 0.5 };
}

/** A whole flight, up or down, coming from a little to one side, some slower than the planner would go. */
function climb(stage: 'up stairs' | 'down stairs', stairs: StairSpec, u: (a: number, b: number) => number, some: (p: number) => boolean): Exercise | null {
  const settings = defaultSettings(), calm = some(0.3) ? 1 : u(0.45, 1);
  settings.speed = u(0.25, 0.5);
  for (const k of ['yaw', 'elbow', 'slide', 'steer'] as const) settings.motors[k] *= calm;
  const path: Vec2[] = [[-2, u(-0.3, 0.3)], [topEdge(stairs) + 2, u(-0.3, 0.3)]];
  if (stage === 'down stairs') path.reverse();
  const plan = makePlan({ stairs, boxes: [], path }, strides, settings);
  if (plan.problems.length || !plan.stepping.length || plan.poses.some((p) => p.problems.length)) return null;
  const [from, stopped] = stretch(plan), after = planAt(plan, plan.stepping[plan.stepping.length - 1][1]).time;
  const reference = referenceOf(plan, from, some(0.4) ? stopped : Math.min(stopped, after + u(1.5, 3))), exit = exitOf(reference);
  const name = `${stage === 'up stairs' ? 'Up' : 'Down'} ${stairs.risers} steps of ${(1000 * stairs.rise).toFixed(0)} by ${(1000 * stairs.run).toFixed(0)} mm at ${Math.round(100 * calm)}% speed, leaving at ${Math.hypot(...exit.velocity).toFixed(2)} m/s`;
  return { name, stage, boxes: [], stairs, reference, exit };
}

export function exercises(d: RobotDesign, stage: Stage, count: number, seed: number): Exercise[] {
  const r = random(seed * 101 + STAGES.indexOf(stage));
  const u = (a: number, b: number) => a + (b - a) * r();
  const some = (p: number) => r() < p;
  const out: Exercise[] = [];
  if (stage === 'up stairs' || stage === 'down stairs') {
    while (out.length < count) { const x = climb(stage, flight(seed % 100, Math.floor(u(0, FLIGHTS))), u, some); if (x) out.push(x); }
    return out;
  }
  if (stage === 'pirouette back') {
    while (out.length < count) {
      const x = crossing('pirouette', u, some);
      if (!x) continue;
      const reference = backwards(x.reference, Math.floor(u(0, 3))), exit = exitOf(reference);
      out.push({ ...x, stage, reference, exit, name: `${x.name.replace('Pirouette', 'Pirouette back').split(', leaving')[0]}, leaving at ${Math.hypot(...exit.velocity).toFixed(2)} m/s` });
    }
    return out;
  }
  if (CROSSINGS.includes(stage)) {
    while (out.length < count) { const x = crossing(stage as Crossing, u, some); if (x) out.push(x); }
    return out;
  }
  for (let tries = 0; out.length < count; tries++) {
    if (tries > count * 400) throw new Error(`${stage}: only ${out.length} of ${count} could be done`);
    const yaw = u(-Math.PI, Math.PI), way = u(-Math.PI, Math.PI);
    const stood = { body: { p: [0, 0, 0], yaw: 0, pitch: 0, roll: 0 } as BodyPose, legs: rollingLegs(d) };
    const places = [0, 1, 2].map((leg): Vec2 => {
      const [x, y] = footPose(d, stood, leg).point, far = Math.hypot(x, y) + u(-0.03, 0.05), a = Math.atan2(y, x) + u(-0.12, 0.12);
      return [far * Math.cos(a), far * Math.sin(a)];
    });
    const slow = () => u(0.08, 0.5);
    const m: Motion = { length: 3, yaw, speed: [0, 0], way: [way, way], change: [0.5, 2], bend: 0, places, heights: [0, 0, 0], boxes: [] };
    let name = '';
    if (stage === 'roll') {
      // Setting off, stopping, changing speed, and changing direction without stopping.
      const kind = Math.floor(r() * 5);
      m.speed = kind === 0 ? [0, slow()] : kind === 1 ? [slow(), 0] : [slow(), slow()];
      if (kind >= 3) m.way = [way, way + u(-1.6, 1.6)];
      m.length = u(2, 3.5);
      m.change = [0.4, m.length - 0.3];
      name = ['Set off', 'Stop', 'Change speed', 'Change direction', 'Change direction'][kind];
    } else if (stage === 'turn') {
      m.length = u(2, 3.5);
      m.change = [0.4, m.length - 0.3];
      if (some(0.4)) {
        const [a, b] = [u(0.2, 0.9), u(0.2, 0.9)], s = some(0.5) ? 1 : -1, kind = Math.floor(r() * 3);
        m.spin = [kind === 0 ? 0 : a * s, kind === 1 ? 0 : b * s];
        name = 'Turn on the spot';
      } else {
        m.bend = u(0.3, 1.3) * (some(0.5) ? 1 : -1);
        m.speed = some(0.3) ? [0, slow()] : some(0.3) ? [slow(), 0] : [slow(), slow()];
        m.round = some(0.5);
        name = m.round ? 'Round a bend' : 'Turn, rolling straight on';
      }
    } else if (stage === 'shift') {
      const v = some(0.4) ? 0 : u(0.05, 0.35), a = u(-Math.PI, Math.PI), far = u(0.03, 0.09), t = u(0.7, 1.2);
      m.speed = [v, some(0.5) ? v : u(0, 0.35)];
      m.shift = { by: [far * Math.cos(a), far * Math.sin(a)], at: [0.4, 0.4 + t, 0.8 + t, 0.8 + 2 * t] };
      m.length = 1.2 + 2 * t;
      m.change = [0.4, m.length - 0.2];
      name = v ? 'Shift weight, rolling' : 'Shift weight';
    } else if (stage !== 'stand') {
      // Rolling steps are harder to find, so their share is set by how many there are, not by the draw.
      const rolling = stage === 'roll and lift' || ((stage === 'step up' || stage === 'step down') && out.length % 5 >= 2);
      const leg = Math.floor(r() * 3);
      // The two wheels that stay down stand nearly in line with the hub, one to each side: from an even spread, the hub would
      // have to move further to balance on them than the third leg can follow.
      const out0 = (2 * Math.PI * leg) / 3, line = u(1.55, 1.75);
      const stepping = stage === 'step up' || stage === 'step down';
      places[(leg + 1) % 3] = turned(out0 + line, [u(0.34, 0.42), 0]);
      places[(leg + 2) % 3] = turned(out0 - u(1.55, 1.75), [u(0.34, 0.42), 0]);
      // Close in, the arm folds to one side, so the wheel has more room on the other.
      places[leg] = turned(out0 + (stepping ? u(-0.6, 0.05) : u(-0.3, 0.2)), [stepping ? u(0.27, 0.33) : u(0.25, 0.37), 0]);
      const ready = u(1, 1.6), up = u(0.45, 0.7), hold = stage === 'lift' ? u(0, 2.5) : u(0, 0.8), down = u(0.45, 0.7);
      m.lift = { leg, at: [ready, ready + up, ready + up + hold, ready + up + hold + down], height: u(0.04, 0.12), move: [0, 0], rise: 0 };
      m.length = m.lift.at[3] + BACK + 0.2;
      // The two wheels must point nearly square to the line between them, to roll back under the robot when it tips. Pointing
      // along the line, they can't, and no driver learned to stay up: with 24 tries at each of 20 lifts, none under 70° passed.
      const square = yaw + out0 + (some(0.5) ? Math.PI : 0) + u(-SQUARE, SQUARE);
      m.way = [square, square];
      if (rolling) {
        const fast = stage === 'roll and lift' ? 0.3 : 0.15;
        m.speed = [some(0.25) ? 0 : u(0.04, fast), some(0.25) ? 0 : u(0.04, fast)];
        m.change = [0.3, m.length - 0.2];
        if (stage === 'roll and lift' && some(0.5)) m.way = [square, yaw + out0 + (Math.cos(square - yaw - out0) < 0 ? Math.PI : 0) + u(-SQUARE, SQUARE)];
      }
      if (stage === 'place' || (stage === 'roll and lift' && some(0.6))) {
        const a = u(-Math.PI, Math.PI), far = u(0.04, 0.16);
        m.lift.move = [far * Math.cos(a), far * Math.sin(a)];
      }
      name = rolling ? 'Lift a wheel, rolling' : stage === 'lift' ? 'Lift and hold' : 'Put a wheel somewhere else';
      if (stage === 'step up' || stage === 'step down') {
        // The step's edge, met at any angle up to 50° from straight out along the leg. `inwards`: the high side is towards the hub.
        const high = u(0.03, 0.19), p = places[leg], angle = Math.atan2(p[1], p[0]) + u(-0.87, 0.87);
        const inwards = some(0.5), far = u(0.165, 0.18);
        const outwards: Vec2 = [Math.cos(angle), Math.sin(angle)];
        // Stepping towards the hub, the wheel starts far out; away from it, close in.
        const back = (stage === 'step up') === inwards;
        const start: Vec2 = [p[0] + (outwards[0] * far * (back ? 1 : -1)) / 2, p[1] + (outwards[1] * far * (back ? 1 : -1)) / 2];
        places[leg] = start;
        const sign = back ? -1 : 1;
        m.lift.move = [outwards[0] * far * sign, outwards[1] * far * sign];
        m.lift.rise = stage === 'step up' ? high : -high;
        m.lift.height = u(0.04, 0.08);
                const edge: Vec2 = turned(yaw, p);
        const up2 = turned(yaw, inwards ? [-outwards[0], -outwards[1]] : outwards), depth = 1.6, width = 3;
        m.boxes = [{ x: edge[0] + (up2[0] * depth) / 2, y: edge[1] + (up2[1] * depth) / 2, depth, width, height: high, yaw: Math.atan2(up2[1], up2[0]) }];
        // The other wheels stand on the high side if the hub does.
        m.heights = [0, 1, 2].map((k) => (k === leg ? (stage === 'step down' ? high : 0) : inwards ? high : 0));
        name = `${stage === 'step up' ? 'One wheel up' : 'One wheel down'} ${Math.round(high * 1000)} mm, ${inwards ? 'the others on top' : 'the others below'}${rolling ? ', rolling' : ''}`;
      }
    } else name = 'Stand';
    const solved = solve(d, m);
    if (!solved) continue;
    // Moves it all to the middle of the floor, by where the hub is halfway.
    const { reference, exit } = solved, half = reference.frames[Math.floor(reference.frames.length / 2)].p;
    const by: Vec2 = [MIDDLE[0] - half[0], MIDDLE[1] - half[1]];
    const boxes = m.boxes.map((b) => ({ ...b, x: b.x + by[0], y: b.y + by[1] }));
    for (const f of reference.frames) f.p = [f.p[0] + by[0], f.p[1] + by[1], f.p[2]];
    if (boxes.some((b) => reference.frames.some((f) => f.joints.some((_, leg) => {
      const joints = f.joints[leg], legs = [0, 1, 2].map(() => ({ ...ZERO_JOINTS }));
      legs[leg] = { ...ZERO_JOINTS, yaw: joints[0], elbow: joints[1], slide: joints[2], steer: joints[3] };
      const [px, py] = footPose(d, { body: { p: f.p, yaw: f.yaw, pitch: 0, roll: 0 }, legs }, leg).point, [a, c] = inBox(b, px, py);
      return f.planted[leg] && (Math.abs(Math.abs(a) - b.depth / 2) < EDGE || Math.abs(Math.abs(c) - b.width / 2) < EDGE);
    })))) continue;
    const going = Math.hypot(...exit.velocity);
    out.push({ name: `${name}, leaving at ${going.toFixed(2)} m/s${Math.abs(exit.turning) > 0.01 ? ` and ${exit.turning.toFixed(2)} rad/s` : ''}`, stage, boxes, reference, exit });
  }
  return out;
}

/** A stretch of a plan run backwards in time, and with leg `n` in leg 0's part. The planner climbs down so: turning the other way, the
 *  legs in the other order, and every wheel pointing the other way so that it rolls the same way round. Accelerations are the same both
 *  ways, so it balances as well, with the same efforts. */
export function backwards({ rate, from, frames }: Reference, n: number): Reference {
  const last = frames.length - 1, legs = <T>(x: T[]) => x.map((_, leg) => x[(leg + n) % 3]);
  // Half a turn for each wheel, whichever way keeps its fork nearer the middle.
  const half = [0, 1, 2].map((leg) => { const all = frames.map((f) => f.joints[leg][3]); return Math.min(...all) + Math.max(...all) > 0 ? -Math.PI : Math.PI; });
  return { rate, from, frames: frames.map((_, i) => {
    const f = frames[last - i], before = frames[Math.max(0, last - i - 1)];
    return { ...f, t: frames[i].t, yaw: f.yaw + (2 * Math.PI * n) / 3, joints: legs(f.joints.map(([a, b, c, steer], leg) => [a, b, c, steer + half[leg]])),
      speeds: legs(before.speeds).map((q) => q.map((v, k) => (k === 4 ? v : -v))),
      effort: legs(f.effort).map(([a, b, c, drive]) => [a, b, c, -drive]), planted: legs(f.planted), lift: legs(f.lift) };
  }) };
}

/** What a stretch of any plan ends with, for a driver that sees its goal: going on as it is then. */
export function exitOf({ frames, rate }: Reference): Exit {
  const [a, b] = frames.slice(-2);
  return { frame: frames.length - 1, velocity: [(b.p[0] - a.p[0]) * rate, (b.p[1] - a.p[1]) * rate], turning: (b.yaw - a.yaw) * rate, bending: 0 };
}

/** An exercise as a plan, for drawing it: its poses against time instead of distance. */
export function planOf(d: RobotDesign, x: Exercise): Plan {
  const { frames, rate } = x.reference, stepping: [number, number][] = [];
  const poses = frames.map((f, k) => {
    const up = !f.planted.every(Boolean), before = stepping[stepping.length - 1];
    if (up && before && before[1] === (k - 1) / rate) before[1] = k / rate;
    else if (up) stepping.push([k / rate, k / rate]);
    const legs = f.joints.map(([yaw, elbow, slide, steer]) => ({ ...ZERO_JOINTS, yaw, elbow, slide, steer }));
    const state: RobotState = { body: { p: f.p, yaw: f.yaw, pitch: 0, roll: 0 }, legs };
    const feet = f.planted.map((planted, leg) => ({ ...footPose(d, state, leg), planted, from: 0, to: 0, done: 1 }));
    return { s: k / rate, time: k / rate, state, feet, problems: [], gap: null, off: 0, loads: [] };
  });
  return { poses, speeds: poses.map(() => 1), length: (frames.length - 1) / rate, problems: [], stepping, wanted: [], manoeuvres: [] };
}
