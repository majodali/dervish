/**
 * Works out how to follow a path across floors, stairs and boxes.
 *
 * On a clear floor all three wheels stay down and the robot rolls. Wherever the height changes, or there is
 * something to step over, it pirouettes: the terrain is cut into footholds, strips that run across the path,
 * and each leg in turn swings from one to the third one on. Floors, steps and box tops all count as footholds,
 * so getting on and off stairs, and steps of different sizes, need nothing special.
 *
 * Moving the whole robot sideways changes nothing but the wheels' headings, so it can climb at an angle by
 * drifting sideways as it goes. The path bends only as far as walls and tread ends require.
 *
 * Going down is going up in reverse, so a platform is two crossings: up one side, and the reverse of up the other.
 */
import { centreOfMass } from './balance';
import { aboveHub } from './climb';
import { RAIL_RADIUS, groundAt, inBox, makeCourse, topEdge, type Box, type Course } from './course';
import { legName, type RobotDesign } from './design';
import { loadsAt, type LegLoad } from './dynamics';
import { MISS_TOLERANCE, curve, hermite, hubOffset, knotTimes, type GaitParams, type Vec2 } from './gait';
import { ZERO_JOINTS, footPose, legPoints, limitedJoints, reachWithin, type BodyPose, type FootPose, type LegJoints, type RobotState } from './kinematics';
import { DEG, lerp, wrap, type Vec3 } from './math';
import { massHeight, misses, paces, shiftsFor, speedsFor, timesAt, type Moment } from './momentum';
import { defaultSettings, type DriveSettings } from './motors';
import { between, ease, smooth } from './smooth';
import { blend, strideFor, strideRange, type StrideSet, type ThroughParams } from './strides';
import { defaultStairs } from './stairs';
import { validate, type World } from './validate';

/** What a wheel stands on: the number of risers climbed to reach it, or BOX plus the box's index. */
export type SurfaceId = number;
export const BOX = 1000;

export interface PlanFoot extends FootPose {
  planted: boolean;
  /** The surfaces it is on or moving between, and how far it has gone from the first to the second, 0 to 1. */
  from: SurfaceId;
  to: SurfaceId;
  done: number;
}
export interface PlanPose {
  /** Distance along the path. */
  s: number;
  /** Seconds from the start, if nothing goes wrong. */
  time: number;
  state: RobotState;
  feet: PlanFoot[];
  /** Why this pose is impossible; empty if it isn't. */
  problems: string[];
  /** Smallest gap, or null if over 60 mm. */
  gap: number | null;
  /** How far off balance it is at the speed planned, metres. */
  off: number;
  /** The ground's push on each wheel, and what every motor must give. */
  loads: LegLoad[];
}
export interface Plan {
  poses: PlanPose[];
  /** Speed along the path at each pose. */
  speeds: number[];
  length: number;
  /** Anything that stops the path being followed at all, in plain words. */
  problems: string[];
  /** Stretches of the path covered by stepping, as distances. */
  stepping: [number, number][];
  /** The path asked for, with its corners rounded. */
  wanted: Vec2[];
  /** How each crossing is made, in order. */
  manoeuvres: ('pirouette' | 'stepping through')[];
}

/** Distance between samples while rolling, and samples per step while stepping. */
const ROLL_STEP = 0.005;
const PER_STEP = 60;
/** Highest box the robot may step onto or over. */
const TALLEST = 0.2;
/**
 * The strides were tuned for steps this high. Wheels lift just as far above lower ones, which can only leave more room.
 */
const LIFT = 0.19685;
/** Wheels in the air pass at least this far above what is below them, at each point of their path. */
const LIFT_CLEAR = 0.05;
/**
 * A wheel comes down the last bit at a slope, never skimming: touching early would knock the robot. It is this far above its
 * landing place until it is about LAND_WITHIN from it, seen from above. Further away than LAND_FROM it may be lower, by
 * LAND_RISE for each metre, as it is still on its way up.
 */
const LAND_ABOVE = 0.012;
const LAND_WITHIN = 0.03;
const LAND_FROM = 0.1;
const LAND_RISE = 1.5;
/** When stepping over something, the wheel is over its landing place, this far above the thing, at this share of its swing. */
const DROP_FROM = 0.88;
const DROP_CLEAR = 0.025;
/** Robot parts keep this far from walls, and wheels from the ends of treads. */
const SIDE_CLEAR = 0.015;
/** Where the stairs are wide enough, this far instead; and this far under a rail, or as far to its side as if it were in the way. */
const SIDE_WANTED = 0.045;
const UNDER_RAIL = 0.02;
const UNDER_RAIL_WANTED = 0.06;
/** Half the width of the rolling robot. */
const ROLL_RADIUS = 0.36;
/** Usual distance between footholds where the terrain leaves a choice. */
const USUAL_RUN = 0.28;
/**
 * Smallest top of a box the robot may go up onto: room to finish the pirouette up, stand, and begin the one down,
 * and width for the rolling robot.
 */
const PLATFORM_DEPTH = 1.2;
const PLATFORM_WIDTH = 0.8;
/** Obstacles at least this far apart have room to finish one pirouette, roll, and begin the next. */
const ROOM_TO_ROLL = 1.5;
/** Shortest roll between two pirouettes, for the legs to change places. */
const SHORTEST_ROLL = 0.2;
/** Furthest from square to cross anything. */
const MOST_OBLIQUE = 65 * DEG;
/** Further from square than this, wheels stand at more of an angle to what they step over, so it may only be this share as deep. */
const OBLIQUE = 40 * DEG;
const OBLIQUE_SHARE = 0.7;
/** Further off balance than this, a plan is called impossible. Less than this, the driver can put right. */
const OFF_BALANCE = 0.01;
/** Samples to smooth the hub's height over. */
const HEIGHT_WINDOW = 30;
/** Distance over which the legs move between rolling and stepping. */
const GATHER = 0.5;

const mm = (v: number) => `${Math.round(v * 1000)} mm`;

/** The path through the waypoints with its corners rounded, in steps of ROLL_STEP. */
export function smoothPath(points: Vec2[]): Vec2[] {
  const out: Vec2[] = [];
  let carry = 0;
  for (let i = 1; i < points.length; i++) {
    const [a, b] = [points[i - 1], points[i]];
    const length = Math.hypot(b[0] - a[0], b[1] - a[1]);
    for (; carry < length; carry += ROLL_STEP) out.push([lerp(a[0], b[0], carry / length), lerp(a[1], b[1], carry / length)]);
    carry -= length;
  }
  if (!out.length) return out;
  const n = Math.min(Math.round(0.25 / ROLL_STEP), Math.floor((out.length - 1) / 2));
  const [x, y] = [0, 1].map((k) => smooth(smooth(out.map((p) => p[k]), n), n));
  return x.map((v, i) => [v, y[i]]);
}

// ---- Terrain along a crossing ----

/** A level stretch, in the crossing's own frame: x along it, y to the left. */
interface Level { from: number; to: number; z: number; id: SurfaceId; /** Ends of the surface to each side. */ right: number; left: number }
/** Something to step over, between two levels. */
interface Ridge { at: number; from: number; to: number; top: number }
interface Crossing {
  origin: Vec2;
  yaw: number;
  /** +1 if the path goes along the crossing's x, -1 if against it. */
  direction: 1 | -1;
  levels: Level[];
  ridges: Ridge[];
  hasStairs: boolean;
}
interface Foothold { x: number; level: Level; stride: GaitParams }

const toLocal = (c: Crossing, [x, y]: Vec2) => inBox({ x: c.origin[0], y: c.origin[1], yaw: c.yaw }, x, y);
const toWorld = (c: Crossing, x: number, y: number): Vec2 => [
  c.origin[0] + x * Math.cos(c.yaw) - y * Math.sin(c.yaw), c.origin[1] + x * Math.sin(c.yaw) + y * Math.cos(c.yaw),
];

function stairsCrossing({ stairs: s }: Course, direction: 1 | -1): Crossing {
  const w = s.width / 2;
  const levels: Level[] = [{ from: -Infinity, to: -s.nosing, z: 0, id: 0, right: -Infinity, left: Infinity }];
  for (let k = 1; k < s.risers; k++) {
    levels.push({ from: (k - 1) * s.run - s.nosing, to: k * s.run - s.nosing, z: k * s.rise, id: k, right: -w, left: w });
  }
  levels.push({ from: topEdge(s), to: Infinity, z: s.risers * s.rise, id: s.risers, right: -Infinity, left: Infinity });
  return { origin: [0, 0], yaw: 0, direction, levels, ridges: [], hasStairs: true };
}

/** Adds something to step over to a crossing. */
function addBox(c: Crossing, course: Course, index: number, set: StrideSet): string[] {
  const b = course.boxes[index];
  const name = `Box ${index + 1}`;
  const problems: string[] = [];
  const turned = wrap(b.yaw - c.yaw);
  const quarter = Math.round(turned / (Math.PI / 2));
  if (Math.abs(turned - quarter * (Math.PI / 2)) > 3 * DEG) problems.push(`${name} is too close to another obstacle to cross both at different angles`);
  const depth = quarter % 2 ? b.width : b.depth;
  const [x] = toLocal(c, [b.x, b.y]);
  const [from, to] = [x - depth / 2, x + depth / 2];
  const i = c.levels.findIndex((l) => from >= l.from && to <= l.to);
  if (i < 0) return [`${name} is on the edge of a step`];
  const under = c.levels[i];
  if (b.height > TALLEST) problems.push(`${name} is ${mm(b.height)} high; the robot can step over ${mm(TALLEST)}`);
  if (depth > set.over.depth) problems.push(`${name} is too close to another obstacle to step onto`);
  c.levels.splice(i, 1, { ...under, to: x }, { ...under, from: x });
  c.ridges.push({ at: x, from, to, top: under.z + b.height });
  return problems;
}

/**
 * Cuts the levels into footholds. `first` is the last one before anything changes, and `last` the last one before
 * the final level. Footholds keep clear of anything to be stepped over, so the legs reach further just there.
 */
function footholds(c: Crossing, set: StrideSet, problems: string[]): { holds: Foothold[]; first: number; last: number } {
  const [least, most] = strideRange(set.steps);
  /** Where footholds can start on a level, given that it begins or ends at x. */
  const clearOf = (x: number, side: 1 | -1) => (c.ridges.some((r) => r.at === x) ? x + (side * set.over.depth) / 2 : x);
  /** However many footholds bring their spacing closest to the usual, staying in range if possible. */
  const divide = (length: number, usual: number) => {
    const off = (run: number) => Math.abs(run - usual) + 100 * Math.max(0, least - 1e-6 - run, run - most - 1e-6);
    const run = Array.from({ length: 24 }, (_, i) => length / (i + 1)).reduce((a, b) => (off(b) < off(a) ? b : a));
    return { count: Math.round(length / run), run, fits: run >= least - 1e-6 && run <= most + 1e-6 };
  };
  const finite = c.levels.slice(1, -1).map((level) => {
    const [from, to] = [clearOf(level.from, 1), clearOf(level.to, -1)];
    const length = to - from;
    // Next to something to step over, three footholds have the spacing its strides were made for, if there is room.
    const beside = [level.from, level.to].map((x) => (c.ridges.some((r) => r.at === x) ? 3 : 0));
    const rest = divide(length - (beside[0] + beside[1]) * set.over.run, USUAL_RUN);
    if (beside[0] + beside[1] && rest.run > 0 && rest.fits) {
      const runs = [...Array<number>(beside[0]).fill(set.over.run), ...Array<number>(rest.count).fill(rest.run), ...Array<number>(beside[1]).fill(set.over.run)];
      return { level, from, runs };
    }
    const even = divide(length, beside[0] + beside[1] ? set.over.run : USUAL_RUN);
    if (!even.fits) problems.push(`A level stretch ${mm(length)} deep doesn't divide into footholds of ${mm(least)} to ${mm(most)}`);
    return { level, from, runs: Array<number>(even.count).fill(even.run) };
  });
  const make = (level: Level, x: number, run: number): Foothold => ({ x, level, stride: strideFor(set.steps, run) });
  // The end levels go on for ever; this many footholds is more than any leg needs.
  const ENDS = 9;
  const end = (level: Level, x: number, side: 1 | -1, next?: number) => {
    const run = c.ridges.some((r) => r.at === x) ? set.over.run : next ?? USUAL_RUN;
    return Array.from({ length: ENDS }, (_, i) => make(level, clearOf(x, side) + side * (i + 0.5) * run, run));
  };
  const top = c.levels[c.levels.length - 1];
  const holds = [
    ...end(c.levels[0], c.levels[0].to, -1, finite[0]?.runs[0]).reverse(),
    ...finite.flatMap(({ level, from, runs }) => {
      let x = from;
      return runs.map((run) => make(level, (x += run) - run / 2, run));
    }),
    ...end(top, top.from, 1, finite[finite.length - 1]?.runs.at(-1)),
  ];
  // Beside something to step over, use the strides made for it.
  for (const { at } of c.ridges) {
    const after = holds.findIndex((h) => h.x > at);
    set.over.strides.forEach((stride, i) => {
      const hold = holds[after - 3 + i];
      if (hold.level === holds[i < 3 ? after - 1 : after].level) hold.stride = stride;
    });
  }
  return { holds, first: ENDS - 1, last: holds.length - ENDS - 1 };
}

// ---- Pirouetting across ----

interface Draft { s: number; body: BodyPose; feet: PlanFoot[] }

/** Any height that all shins can reach from: seen from above, the arms don't depend on it. */
const armsFor = (d: RobotDesign, body: BodyPose, feet: FootPose[]): LegJoints[] =>
  feet.map((f, leg) => reachWithin(d, { ...body, p: [body.p[0], body.p[1], f.point[2] + d.wheelRadius + d.limits.slide[0] + 0.1] }, leg, f, null, Infinity).joints);

/** How far left of a stride's own line the middle of its wheels' sweep is. That, not the hub, is what must fit between walls and rails. */
function middleOf({ air, ground }: GaitParams): number {
  const lefts = [...air.map(([, left]) => left), ...ground.map(([, left]) => left)];
  return (Math.min(...lefts) + Math.max(...lefts)) / 2;
}

/**
 * The pirouette over a crossing, with the middle of the wheels' sweep on the line y = 0. Heights of the hub come later.
 * As in `gait.ts`, except that footholds may be unevenly spaced and at any height.
 */
function pirouette(d: RobotDesign, c: Crossing, set: StrideSet, problems: string[], perStep = PER_STEP): Draft[] {
  const { holds, first, last } = footholds(c, set, problems);
  const hold = (k: number) => holds[Math.max(0, Math.min(holds.length - 1, k))];
  const swing = hold(0).stride.swing;
  /** A property of the footholds at a position counted in footholds. */
  const along = (u: number, of: (h: Foothold) => number) => {
    const k = Math.floor(u);
    return lerp(of(hold(k)), of(hold(k + 1)), u - k);
  };
  const xAt = (u: number) => along(u, (h) => h.x);
  const wobble = new Map(holds.map((h) => [h.stride, [0, 1].map((axis) => hubOffset(h.stride, axis))]));

  // From all three wheels before the first change to all three beyond the last.
  const begin = first - 2 - 0.3;
  const finish = last + swing + 0.2;

  /** Highest thing under a wheel near x. */
  const topNear = (x: number) => Math.max(
    ...c.levels.filter((l) => l.to > x - d.wheelRadius && l.from < x + d.wheelRadius).map((l) => l.z),
    ...c.ridges.filter((r) => r.to > x - d.wheelRadius && r.from < x + d.wheelRadius).map((r) => r.top),
  );

  const legs = [0, 1, 2].map((leg) => {
    const times: number[] = [];
    const xs: number[] = [];
    const ys: number[] = [];
    const lifts = new Map<number, (t: number) => number>();
    // m counts steps, and is also the foothold the leg leaves in that step.
    for (let m = Math.floor((begin + leg) / 3) * 3 - leg - 3; m < finish + 4; m += 3) {
      const [from, to] = [hold(m), hold(m + 3)];
      const g = blend(from.stride, to.stride, 0.5);
      const knots = knotTimes(g);
      const zs = [from.level.z];
      g.air.forEach(([ahead, left, up], i) => {
        const x = xAt(m + ahead);
        times.push(m + knots.air[i]);
        xs.push(x);
        ys.push(left - middleOf(g));
        zs.push(Math.max(along(m + ahead, (h) => h.level.z) + (up - ahead) * LIFT, topNear(x) + LIFT_CLEAR));
      });
      const zTimes = [0, ...knots.air];
      // Onto a step, a wheel comes in level, over the edge. Beside something it has just stepped over, it must come down from above.
      const lands: Vec2 = [to.x + to.stride.ground[0][0], to.stride.ground[0][1] - middleOf(to.stride)];
      const beside = c.ridges.find((r) => r.at < lands[0] && r.at > lands[0] - 0.3)?.top;
      if (beside !== undefined) {
        const t = swing * DROP_FROM;
        zs[zs.length - 1] = Math.max(zs[zs.length - 1], beside + LIFT_CLEAR);
        zs.push(beside + DROP_CLEAR);
        zTimes.push(t);
        times.push(m + t);
        xs.push(lands[0]);
        ys.push(lerp(ys[ys.length - 1], lands[1], 0.9));
      }
      zs.push(to.level.z);
      zTimes.push(swing);
      const slopes = zs.map((_, i) => (i === 0 || i === zs.length - 1 ? 0 : (zs[i + 1] - zs[i - 1]) / (zTimes[i + 1] - zTimes[i - 1])));
      const lift = curve(zTimes, zs, slopes);
      lifts.set(m, (t) => lift(t - m));
      to.stride.ground.forEach(([ahead, left], i) => {
        times.push(m + knots.ground[i]);
        xs.push(to.x + ahead);
        ys.push(left - middleOf(to.stride));
      });
    }
    const [x, y] = [curve(times, xs), curve(times, ys)];
    return (t: number): PlanFoot => {
      const m = Math.floor((t + leg) / 3 + 1e-9) * 3 - leg;
      const [from, to] = [hold(m).level, hold(m + 3).level];
      const leaving = t - m < 1e-9;
      const planted = leaving || t - m >= swing - 1e-9;
      const on = leaving ? from : to;
      const [px, py] = [x(t), y(t)];
      let z = on.z;
      if (!planted) {
        const left = Math.hypot(px - x(m + swing), py - y(m + swing));
        z = Math.max(lifts.get(m)!(t), to.z + LAND_ABOVE * Math.tanh(left / LAND_WITHIN) - LAND_RISE * Math.max(0, left - LAND_FROM));
      }
      return {
        point: [px, py, z],
        heading: 0,
        planted,
        from: planted ? on.id : from.id,
        to: on.id,
        done: planted ? 1 : ease((t - m) / swing),
      };
    };
  });

  const n = Math.round((finish - begin) * perStep);
  const times = Array.from({ length: n + 1 }, (_, i) => begin + ((finish - begin) * i) / n);
  const drafts = times.map((t): Draft => {
    // How far ahead of the swinging leg's foothold the hub is, how far it has turned, and so on, as the footholds around it say.
    const near = t + 1.28;
    const at = (of: (h: Foothold) => number) => along(near, of);
    const u = t + at((h) => h.stride.hubX);
    const phase = t - Math.floor(t);
    const turn = at((h) => h.stride.turn + h.stride.turnSin * Math.sin(2 * Math.PI * t) + h.stride.turnCos * Math.cos(2 * Math.PI * t));
    const x = xAt(u);
    const offset = (axis: number) => at((h) => wobble.get(h.stride)![axis](phase));
    return {
      s: x,
      body: { p: [x + offset(0) * (xAt(u + 0.5) - xAt(u - 0.5)), offset(1) + at((h) => h.stride.hubY - middleOf(h.stride)), 0], yaw: turn + 120 * DEG * t, pitch: 0, roll: 0 },
      feet: legs.map((foot) => foot(t)),
    };
  });
  balanceOnTwo(d, drafts, times);
  return drafts;
}

/** While only two wheels are down, shift the hub, by the least that works, to keep the centre of mass over the line between them. */
function balanceOnTwo(d: RobotDesign, drafts: Draft[], times: number[]) {
  const solved = drafts.map(({ body, feet }): Vec2 | null => {
    const down = feet.filter((f) => f.planted);
    if (down.length !== 2) return null;
    const [a, b] = down.map((f) => f.point);
    const length = Math.hypot(b[0] - a[0], b[1] - a[1]);
    const [nx, ny] = [(a[1] - b[1]) / length, (b[0] - a[0]) / length];
    let by = 0;
    for (let i = 0; i < 30; i++) {
      const moved: BodyPose = { ...body, p: [body.p[0] + by * nx, body.p[1] + by * ny, 0] };
      const com = centreOfMass(d, { body: moved, legs: armsFor(d, moved, feet) });
      const off = (com[0] - a[0]) * nx + (com[1] - a[1]) * ny;
      if (Math.abs(off) < 1e-5) break;
      by -= off / 0.77; // Planted wheels stay behind, so the mass moves less than the hub.
    }
    return [by * nx, by * ny];
  });
  // With three wheels down, go smoothly from one shift to the next. The ends have none.
  const last = drafts.length - 1;
  const speed = (i: number, j: number): Vec2 => {
    const [p, q] = [solved[i], solved[j]];
    return p && q ? [(q[0] - p[0]) / (times[j] - times[i]), (q[1] - p[1]) / (times[j] - times[i])] : [0, 0];
  };
  drafts.forEach(({ body }, i) => {
    let shift = solved[i];
    if (!shift) {
      let [a, b] = [i, i];
      while (a > 0 && !solved[a]) a--;
      while (b < last && !solved[b]) b++;
      const [from, to] = [solved[a] ?? [0, 0], solved[b] ?? [0, 0]];
      const [leaving, arriving] = [a > 0 ? speed(a - 1, a) : [0, 0], b < last ? speed(b, b + 1) : [0, 0]];
      const span = times[b] - times[a];
      shift = [0, 1].map((k) => hermite((times[i] - times[a]) / span, from[k], leaving[k] * span, to[k], arriving[k] * span)) as Vec2;
    }
    body.p = [body.p[0] + shift[0], body.p[1] + shift[1], 0];
  });
}

// ---- Stepping through ----

/** Somewhere a wheel can't stand, between one level and the next: a step's edge, or something to step over. */
interface Zone { from: number; to: number; top: number }

function zonesOf(c: Crossing): Zone[] {
  const zones: Zone[] = [];
  for (let i = 1; i < c.levels.length; i++) {
    const [a, b] = [c.levels[i - 1], c.levels[i]];
    if (Math.abs(a.z - b.z) > 1e-6) zones.push({ from: a.to, to: b.from, top: Math.max(a.z, b.z) });
  }
  for (const r of c.ridges) zones.push({ from: r.from, to: r.to, top: r.top });
  return zones.sort((p, q) => p.from - q.from);
}

/** Where each wheel is, seen from above, when the robot rolls: angles from the body's heading. */
function rollingAngles(d: RobotDesign): number[] {
  const legs = rollingLegs(d);
  const body: BodyPose = { p: [0, 0, 0.4], yaw: 0, pitch: 0, roll: 0 };
  return legs.map((_, leg) => {
    const [x, y] = footPose(d, { body, legs }, leg).point;
    return Math.atan2(y, x);
  });
}

/** One wheel's time in the air: from hub position a to b, from x0 on one level to x1 on the next, over a zone. */
interface Swing { a: number; b: number; x0: number; x1: number; from: Level; to: Level; zone: Zone; before: number; after: number }

/**
 * Stepping through a crossing: the hub goes straight along it, at y = 0, and each wheel in turn lifts over every edge as it
 * comes to it, while the other two stay down. Heights of the hub come later.
 */
function stepThrough(d: RobotDesign, c: Crossing, p: ThroughParams, problems: string[]): Draft[] {
  const zones = zonesOf(c);
  const angles = rollingAngles(d);
  const levelAt = (x: number) => c.levels.find((l) => x >= l.from && x < l.to) ?? c.levels[x < 0 ? 0 : c.levels.length - 1];
  const first = zones[0]?.from ?? 0;
  const yawAt = (s: number) => p.yaw + p.turn * (s - first);
  /** Where a wheel would be with the robot rolling and the hub at s. */
  const base = (leg: number, s: number): Vec2 => {
    const a = yawAt(s) + angles[leg];
    return [s + p.radius * Math.cos(a), p.radius * Math.sin(a)];
  };
  /** The hub position at which a wheel would be at x. */
  const hubFor = (leg: number, x: number) => {
    let [lo, hi] = [x - 2 * p.radius - 1, x + 2 * p.radius + 1];
    for (let i = 0; i < 50; i++) {
      const mid = (lo + hi) / 2;
      if (base(leg, mid)[0] < x) lo = mid;
      else hi = mid;
    }
    return (lo + hi) / 2;
  };

  const swings = [0, 1, 2].map((leg) => zones.map((zone): Swing => {
    const x0 = zone.from - d.wheelRadius - p.before;
    const x1 = zone.to + d.wheelRadius + p.after;
    // The wheel goes x1 - x0 while the hub goes p.swing; it drops back first by a share of the difference, then makes up the rest.
    let a = hubFor(leg, x0);
    for (let i = 0; i < 6; i++) {
      const extra = x1 - x0 - (base(leg, a + p.swing)[0] - base(leg, a)[0]);
      a = hubFor(leg, x0 + p.lag * extra);
    }
    const b = a + p.swing;
    return { a, b, x0, x1, from: levelAt(x0), to: levelAt(x1), zone, before: x0 - base(leg, a)[0], after: x1 - base(leg, b)[0] };
  }));
  // Only one wheel in the air at a time: where two would be, as on deep stairs, the later waits until the first is down, held
  // back at its edge meanwhile.
  const order = swings.flat().sort((p, q) => p.a - q.a);
  for (let i = 1; i < order.length; i++) {
    const w = order[i], leg = swings.findIndex((l) => l.includes(w));
    const down = Math.max(...order.slice(0, i).map((o) => o.b));
    if (w.a < down) {
      w.a = down;
      w.b = down + p.swing;
      w.before = w.x0 - base(leg, w.a)[0];
      w.after = w.x1 - base(leg, w.b)[0];
      order.sort((p2, q) => p2.a - q.a);
    }
  }
  for (const leg of swings) for (let i = 1; i < leg.length; i++) {
    if (leg[i].a < leg[i - 1].b + 0.02) problems.push('A wheel would have to lift again before it has landed: the edges are too close together');
  }
  const all = swings.flat();
  const begin = Math.min(...all.map((w) => w.a)) - p.gather - 0.05;
  const end = Math.max(...all.map((w) => w.b)) + p.gather + 0.05;

  // Hub positions to sample: every ROLL_STEP, and at least 60 times while a wheel is in the air. The spacing changes gradually
  // between the two, as the timing needs: it is limited by the slowest of the samples near each.
  const spacing = (s: number) => Math.min(ROLL_STEP, ...all.map((w) => (w.b - w.a) / 60 + 0.1 * Math.max(0, w.a - s, s - w.b)));
  const hubs: number[] = [];
  for (let s = begin; s < end; s += spacing(s)) hubs.push(s);
  hubs.push(end);

  /** How much a swing has begun or not yet ended, 0 to 1, as the hub goes from gathering for it to letting go after it. */
  const during = (w: Swing, s: number) => (s < w.a ? ease((s - (w.a - p.gather)) / p.gather) : s > w.b ? 1 - ease((s - w.b) / p.gather) : 1);
  /** Where a wheel on the ground is: dropping back before it lifts and catching up after it lands, and moving round to balance the robot while another is in the air. */
  const planted = (leg: number, s: number): Vec2 => {
    let dx = 0;
    for (const w of swings[leg]) {
      if (s <= w.a && s > w.a - p.gather) dx += w.before * ease((s - (w.a - p.gather)) / p.gather);
      if (s >= w.b && s < w.b + p.gather) dx += w.after * (1 - ease((s - w.b) / p.gather));
    }
    // While another wheel is in the air, the two down move round towards it, until the line between them is `spread` of the way
    // to passing through the hub: 60 degrees between them, `share` of it by the one going clockwise. The elbows fold one way, so
    // a wheel has much further to go clockwise before its arm reaches the end of its swing.
    let turn = 0;
    const mine = yawAt(s) + angles[leg];
    swings.forEach((other, j) => {
      if (j === leg) return;
      const toward = Math.sign(wrap(yawAt(s) + angles[j] - mine));
      for (const w of other) turn += toward * p.spread * 60 * DEG * (toward < 0 ? p.share : 1 - p.share) * during(w, s);
    });
    return [s + dx + p.radius * Math.cos(mine + turn), p.radius * Math.sin(mine + turn)];
  };

  /** A wheel on the ground keeps as far from the edges as it was when it lifted or landed: softly, so as not to jerk. */
  const keepOff = (leg: number, s: number, [x, y]: Vec2): Vec2 => {
    const soft = 0.005;
    const after = swings[leg].filter((w) => w.b <= s + 1e-9).at(-1);
    const before = swings[leg].find((w) => w.a >= s - 1e-9);
    if (after) x = after.x1 + soft * Math.log1p(Math.exp((x - after.x1) / soft));
    if (before) x = before.x0 - soft * Math.log1p(Math.exp((before.x0 - x) / soft));
    return [x, y];
  };

  const foot = (leg: number, s: number): PlanFoot => {
    const swing = swings[leg].find((w) => s > w.a && s < w.b);
    if (!swing) {
      const [x, y] = keepOff(leg, s, planted(leg, s));
      const level = levelAt(x);
      return { point: [x, y, level.z], heading: 0, planted: true, from: level.id, to: level.id, done: 1 };
    }
    const { a, b, from, to, zone } = swing;
    const [start, finish] = [keepOff(leg, a, planted(leg, a)), keepOff(leg, b, planted(leg, b))];
    const rate = (s: number, h: number) => [0, 1].map((k) => (keepOff(leg, s + h, planted(leg, s + h))[k] - keepOff(leg, s, planted(leg, s))[k]) / h);
    const [leaving, arriving] = [rate(a - 1e-4, 1e-4), rate(b, 1e-4)];
    const along = (q: number, k: number) => hermite(q, start[k], leaving[k] * (b - a), finish[k], arriving[k] * (b - a));
    const f = (s - a) / (b - a);
    const tuck = p.tuck * Math.sin(Math.PI * f);
    const angle = Math.atan2(along(f, 1), along(f, 0) - s);
    const [x, y] = [along(f, 0) - tuck * Math.cos(angle), along(f, 1) - tuck * Math.sin(angle)];
    // Clear of the zone wherever the wheel is over it, then down at a slope onto the level beyond.
    let [f1, f2] = [0.3, 0.7];
    for (let q = 0; q <= 1; q += 0.01) if (along(q, 0) < zone.from - d.wheelRadius) f1 = q;
    for (let q = 1; q >= 0; q -= 0.01) if (along(q, 0) > zone.to + d.wheelRadius) f2 = q;
    f1 = Math.max(0.05, Math.min(f1, 0.45));
    f2 = Math.min(0.95, Math.max(f2, f1 + 0.1));
    const high = zone.top + p.clear;
    const lift = curve([0, f1, f2, 1], [from.z, high, high, to.z], [0, 0, 0, 0]);
    const left = Math.hypot(finish[0] - x, finish[1] - y);
    const z = Math.max(lift(f), to.z + LAND_ABOVE * Math.tanh(left / LAND_WITHIN) - LAND_RISE * Math.max(0, left - LAND_FROM));
    return { point: [x, y, z], heading: 0, planted: false, from: from.id, to: to.id, done: ease(f) };
  };

  const drafts = hubs.map((s): Draft => ({
    s,
    body: { p: [s, 0, 0], yaw: yawAt(s), pitch: 0, roll: 0 },
    feet: [0, 1, 2].map((leg) => foot(leg, s)),
  }));
  balanceOnTwo(d, drafts, hubs);
  return drafts;
}

/** The hub's height at each sample: as straight a line as the shins allow. `window` is how many samples to smooth over. */
function hubHeights(d: RobotDesign, drafts: Draft[], window: number): number[] {
  const SPARE = 0.008;
  const [least, most] = d.limits.slide;
  const axles = drafts.map(({ feet }) => feet.map((f) => f.point[2] + d.wheelRadius));
  const low = axles.map((h) => Math.max(...h) + least + SPARE);
  const high = axles.map((h) => Math.min(...h) + most - SPARE);
  for (const i of [0, drafts.length - 1]) low[i] = axles[i][0] + rollSlide(d);
  return between(low, high, window);
}

/** How far to each side the robot may go at each sample: with the room it would like where there is enough, and otherwise as much of that as fits. */
function sideLimits(d: RobotDesign, c: Crossing, course: Course, drafts: Draft[]): { low: number[]; high: number[] } {
  const least = clearing(d, c, course, drafts, SIDE_CLEAR, UNDER_RAIL);
  const wanted = clearing(d, c, course, drafts, SIDE_WANTED, UNDER_RAIL_WANTED);
  // One share for the whole crossing, so that the limits don't jump. It must hold for a line that hardly moves sideways.
  const width = ({ low, high }: typeof least) => Math.min(...high) - Math.max(...low);
  const [tight, wide] = [width(least), width(wanted)];
  const share = wide >= 0 ? 1 : tight <= 0 ? 0 : tight / (tight - wide);
  const mix = (a: number[], b: number[]) => a.map((v, i) => lerp(v, b[i], share));
  return { low: mix(least.low, wanted.low), high: mix(least.high, wanted.high) };
}

/** How far to each side the robot may go at each sample, to clear walls and rails by `aside` and keep its wheels on the treads. */
function clearing(d: RobotDesign, c: Crossing, { stairs: s }: Course, drafts: Draft[], aside: number, under: number): { low: number[]; high: number[] } {
  const low: number[] = [];
  const high: number[] = [];
  const heights = hubHeights(d, drafts, HEIGHT_WINDOW);
  for (const [i, { body, feet }] of drafts.entries()) {
    let [lo, hi] = [-50, 50];
    const state: RobotState = { body, legs: armsFor(d, body, feet) };
    const top = heights[i] + aboveHub(d, state).height + d.hubHeight / 2;
    feet.forEach((f, leg) => {
      const level = f.planted && c.levels.find((l) => l.id === f.to && f.point[0] >= l.from - 1e-6 && f.point[0] <= l.to + 1e-6);
      if (level) {
        lo = Math.max(lo, level.right + aside - f.point[1]);
        hi = Math.min(hi, level.left - aside - f.point[1]);
      }
      if (!c.hasStairs) return;
      const p = legPoints(d, state, leg);
      for (const [q, r] of [[p.knee, Math.max(d.linkRadius, d.elbowRadius)], [p.ankle, Math.max(d.linkRadius, d.carriageRadius)], [p.axle, d.wheelRadius], [body.p, d.hubRadius]] as const) {
        if (q[0] < -d.wheelRadius || q[0] > topEdge(s) + d.wheelRadius) continue;
        const room = s.width / 2 - r - aside;
        if (s.wallLeft) hi = Math.min(hi, room - q[1]);
        if (s.wallRight) lo = Math.max(lo, -room - q[1]);
      }
      // A rail is in the way only where it is no higher than the shin, as it is low down on the stairs.
      const [x, y] = p.ankle;
      const along = Math.max(-s.nosing, Math.min(topEdge(s), x));
      const rail = s.railHeight + s.rise * (1 + (along + s.nosing) / s.run) - RAIL_RADIUS;
      const near = RAIL_RADIUS + Math.max(d.shinRadius, d.carriageRadius) + aside;
      // It ends level with the first and last edges.
      if (Math.abs(x - along) > near || top + under < rail) return;
      const room = s.width / 2 - s.railInset - near;
      if (s.railLeft) hi = Math.min(hi, room - y);
      if (s.railRight) lo = Math.max(lo, -room - y);
    });
    low.push(lo);
    high.push(hi);
  }
  return { low, high };
}

// ---- Rolling ----

const rollSlide = (d: RobotDesign) => d.limits.slide[0] + 0.06;

/** How the legs stand while the robot rolls: wheels evenly spread and the hub low. */
export function rollingLegs(d: RobotDesign): LegJoints[] {
  const elbow = -75 * DEG;
  const yaw = Math.atan2(d.forearm * Math.sin(-elbow), d.thigh + d.forearm * Math.cos(elbow));
  return Array.from({ length: d.legs }, () => ({ ...ZERO_JOINTS, yaw, elbow, slide: rollSlide(d) }));
}

/** The same pose with each leg taking the place of the n-th next one, and the body turned to match. */
const relabel = ({ s, body, feet }: Draft, n: number, turns: number): Draft => ({
  s, body: { ...body, yaw: body.yaw + 120 * DEG * n + 2 * Math.PI * turns }, feet: feet.map((_, leg) => feet[(leg + n) % 3]),
});

/** Roll along `points` from one pose to another. At the ends of the whole path, where there is none, stand ready to roll. */
function roll(d: RobotDesign, points: Vec2[], z: number, id: SurfaceId, before: Draft | null, after: Draft | null): Draft[] {
  const along = [0];
  for (let i = 1; i < points.length; i++) along.push(along[i - 1] + Math.hypot(points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1]));
  const length = along[along.length - 1];
  const rest = rollingLegs(d);
  const [a, b] = [before, after].map((pose) => pose && armsFor(d, pose.body, pose.feet));
  const [yawA, yawB] = [(before ?? after)?.body.yaw ?? 0, (after ?? before)?.body.yaw ?? 0];
  // Pirouettes begin and end a little off the path, or further where walls keep them from it.
  const off = (pose: Draft | null, i: number): Vec2 => (pose ? [pose.body.p[0] - points[i][0], pose.body.p[1] - points[i][1]] : [0, 0]);
  const [offA, offB] = [off(before, 0), off(after, points.length - 1)];
  const gather = Math.min(GATHER, length / 2);
  const fade = Math.min(1, length);
  return points.map((p, i): Draft => {
    const left = length - along[i];
    const [x, y] = [0, 1].map((k) => p[k] + offA[k] * (1 - ease(along[i] / fade)) + offB[k] * (1 - ease(left / fade)));
    const [pose, f] = along[i] < length / 2 ? [a, 1 - ease(along[i] / gather)] : [b, 1 - ease(left / gather)];
    const legs = rest.map((r, leg) => (pose ? { ...r, yaw: lerp(r.yaw, pose[leg].yaw, f), elbow: lerp(r.elbow, pose[leg].elbow, f) } : r));
    const body: BodyPose = { p: [x, y, z + d.wheelRadius + rollSlide(d)], yaw: lerp(yawA, yawB, ease(along[i] / length)), pitch: 0, roll: 0 };
    return { s: along[i], body, feet: legs.map((_, leg) => ({ ...footPose(d, { body, legs }, leg), planted: true, from: id, to: id, done: 1 })) };
  });
}

// ---- The whole path ----

/** Wheels on the ground point along their way; in the air they turn to how they will land. */
function setHeadings(drafts: Draft[]) {
  const last = drafts.length - 1;
  for (let leg = 0; leg < 3; leg++) {
    const at = (i: number) => drafts[i].feet[leg];
    let before: number | null = null;
    let lifted = 0;
    for (let i = 0; i <= last; i++) {
      if (!at(i).planted) continue;
      const [a, b] = [i > 0 && at(i - 1).planted ? i - 1 : i, i < last && at(i + 1).planted ? i + 1 : i];
      const [dx, dy] = [at(b).point[0] - at(a).point[0], at(b).point[1] - at(a).point[1]];
      const way = Math.atan2(dy, dx);
      // A wheel rolls equally well backwards, so it never needs to turn more than 90 degrees.
      const heading: number = Math.hypot(dx, dy) < 1e-6 ? before ?? 0 : before === null ? way : before + wrap(2 * (way - before)) / 2;
      if (before !== null) for (let j = lifted + 1; j < i; j++) at(j).heading = lerp(before, heading, ease((j - lifted) / (i - lifted)));
      at(i).heading = before = heading;
      lifted = i;
    }
  }
}

/**
 * Which way to step over a box: square to one of its sides. The side the path meets most squarely is best, unless
 * the robot could only cross the other way, as with a long thin thing on the floor met at a shallow angle.
 */
function acrossBox(b: Box, way: number, set: StrideSet): { yaw: number; depth: number; most: number } {
  const options = [0, 1, 2, 3].map((k) => {
    const yaw = b.yaw + k * (Math.PI / 2);
    const angle = Math.abs(wrap(way - yaw));
    return { yaw, depth: k % 2 ? b.width : b.depth, angle, most: set.over.depth * (angle > OBLIQUE ? OBLIQUE_SHARE : 1) + 1e-9 };
  }).filter((o) => o.angle < MOST_OBLIQUE).sort((p, q) => p.angle - q.angle);
  const thin = Math.min(b.depth, b.width) < PLATFORM_WIDTH;
  // If nothing fits, say why for the likeliest way: over its short side, unless it's big enough to stand on.
  return options.find((o) => o.depth <= o.most) ?? (thin ? options.reduce((p, q) => (q.depth < p.depth ? q : p)) : options[0]);
}

/** Up onto a box or down off it, through the side the path crosses between two points. Null, with a reason, if it can't be done. */
function boxEdge(b: Box, index: number, outside: Vec2, inside: Vec2, up: boolean, z: number, ground: SurfaceId, problems: string[]): (() => Crossing) | null {
  const [u, v] = inBox(b, ...outside);
  const across = Math.abs(u) > b.depth / 2;
  // The crossing's x points in, over the side.
  const yaw = b.yaw + (across ? (u > 0 ? Math.PI : 0) : v > 0 ? -Math.PI / 2 : Math.PI / 2);
  const [depth, width] = across ? [b.depth, b.width] : [b.width, b.depth];
  const way = Math.atan2(inside[1] - outside[1], inside[0] - outside[0]);
  if (Math.abs(wrap(way - yaw)) > MOST_OBLIQUE) {
    problems.push(`The path meets the side of box ${index + 1} at too shallow an angle`);
    return null;
  }
  return () => ({
    origin: [b.x, b.y], yaw, direction: up ? 1 : -1, ridges: [], hasStairs: false,
    levels: [
      { from: -Infinity, to: -depth / 2, z, id: ground, right: -Infinity, left: Infinity },
      { from: -depth / 2, to: Infinity, z: z + b.height, id: BOX + index, right: -width / 2, left: width / 2 },
    ],
  });
}

/** The crossings the path needs, in order. */
function findCrossings(course: Course, path: Vec2[], set: StrideSet, problems: string[]): Crossing[] {
  const { stairs } = course;
  const middle = topEdge(stairs) / 2;
  /** Where along the path, the half-length of the obstacle, and the box if it is one. */
  const found: { at: number; half: number; box: number | null; platform?: boolean; make: () => Crossing }[] = [];
  for (let i = 1; i < path.length; i++) {
    const [was, is] = [path[i - 1][0] >= middle, path[i][0] >= middle];
    if (was !== is) found.push({ at: i, half: middle, box: null, make: () => stairsCrossing(course, is ? 1 : -1) });
  }
  course.boxes.forEach((b, index) => {
    const away = path.map((p) => {
      const [u, v] = inBox(b, ...p);
      return Math.hypot(Math.max(0, Math.abs(u) - b.depth / 2), Math.max(0, Math.abs(v) - b.width / 2));
    });
    const least = Math.min(...away);
    if (least > ROLL_RADIUS) return;
    // Where the path is level with the middle of the box.
    const from = path.map(([x, y]) => Math.hypot(x - b.x, y - b.y));
    const at = from.indexOf(Math.min(...from));
    const [p, q] = [path[Math.max(0, at - 1)], path[Math.min(path.length - 1, at + 1)]];
    const way = Math.atan2(q[1] - p[1], q[0] - p[0]);
    const { yaw, depth, most } = acrossBox(b, way, set);
    const z = groundAt(stairs, b.x, b.y);
    if (depth > most) {
      const name = `Box ${index + 1}`;
      const inside = path.map((p) => {
        const [u, v] = inBox(b, ...p);
        return Math.abs(u) <= b.depth / 2 && Math.abs(v) <= b.width / 2;
      });
      if (b.height > TALLEST) problems.push(`${name} is ${mm(b.height)} high; the robot can step up ${mm(TALLEST)}`);
      else if (depth < PLATFORM_DEPTH) problems.push(`${name} is ${mm(depth)} deep: too deep to step over (${mm(most)}${most < set.over.depth ? ' at this angle' : ''}) and too short to stand on (${mm(PLATFORM_DEPTH)}); go round`);
      else if (Math.min(b.depth, b.width) < PLATFORM_WIDTH) problems.push(`${name} is only ${mm(Math.min(b.depth, b.width))} wide, too narrow to stand on (${mm(PLATFORM_WIDTH)}); go round`);
      else if (!inside.includes(true)) problems.push(`The path passes too close to box ${index + 1}; go over it, or further round`);
      else if (inside[0] || inside[inside.length - 1]) problems.push(`The path must start and end off box ${index + 1}`);
      else {
        const edges: { at: number; make: () => Crossing }[] = [];
        for (let i = 1; i < path.length; i++) {
          if (inside[i] === inside[i - 1]) continue;
          const [out, into] = inside[i] ? [path[i - 1], path[i]] : [path[i], path[i - 1]];
          const make = boxEdge(b, index, out, into, inside[i], z, z > 0 ? stairs.risers : 0, problems);
          if (make) edges.push({ at: i, make });
        }
        // Stepping through, a platform crossed from one side to the opposite one is a single crossing: up, along and down.
        const [up, down] = edges.map((e) => e.make());
        if (set.through && edges.length === 2 && Math.abs(wrap(up.yaw - down.yaw - Math.PI)) < 1e-6) {
          const top = up.levels[1];
          const across = Math.abs(wrap(up.yaw - b.yaw)) < 1e-6 || Math.abs(wrap(up.yaw - b.yaw - Math.PI)) < 1e-6 ? b.depth : b.width;
          top.to = across / 2;
          up.levels.push({ ...up.levels[0], from: across / 2, to: Infinity });
          found.push({ at: edges[0].at, box: index, platform: true, half: 0, make: () => up });
        } else for (const e of edges) found.push({ at: e.at, box: index, platform: true, half: 0, make: e.make });
      }
      return;
    }
    found.push({
      at, box: index, half: 0,
      make: () => ({
        origin: [b.x, b.y], yaw, direction: 1, ridges: [], hasStairs: false,
        levels: [{ from: -Infinity, to: Infinity, z, id: z > 0 ? stairs.risers : 0, right: -Infinity, left: Infinity }],
      }),
    });
  });
  found.sort((a, b) => a.at - b.at);

  // Those too close together to roll in between become one.
  const groups: (typeof found)[] = [];
  for (const f of found) {
    const group = groups[groups.length - 1];
    const last = group?.[group.length - 1];
    if (last && !(f.platform && last.platform && f.box === last.box) && (f.at - last.at) * ROLL_STEP < last.half + f.half + ROOM_TO_ROLL) group.push(f);
    else groups.push([f]);
  }
  return groups.map((group) => {
    const platform = group.find((f) => f.platform);
    if (platform) {
      if (group.length > 1) problems.push(`Box ${platform.box! + 1} is too close to another obstacle to step onto`);
      return platform.make();
    }
    const crossing = (group.find((f) => f.box === null) ?? group[0]).make();
    for (const { box } of group) if (box !== null) problems.push(...addBox(crossing, course, box, set));
    return crossing;
  });
}

const feetDown = ({ feet }: { feet: PlanFoot[] }) => feet.flatMap((f, leg) => (f.planted ? [leg] : []));

/** Times the motion, and shifts the hub so that the robot doesn't topple at that speed. Sets headings too. */
function balanceMoving(d: RobotDesign, drafts: Draft[], { speed, acceleration, motors }: DriveSettings) {
  const s = drafts.map((p) => p.s);
  const least = s.slice(1).map((v, i) => Math.max(1e-4, v - s[i]) / speed);
  const rounds = 4;
  for (let round = 0; ; round++) {
    setHeadings(drafts);
    let legs: (LegJoints | null)[] = drafts[0].feet.map(() => null);
    const moments = drafts.map(({ body, feet }): Moment => {
      legs = feet.map((f, leg) => reachWithin(d, body, leg, f, legs[leg], Infinity).joints);
      return { state: { body, legs: legs as LegJoints[] }, down: feetDown({ feet }) };
    });
    const speeds = speedsFor(s, paces(d, moments.map((m) => m.state), motors, least), acceleration);
    const times = timesAt(s, speeds);
    const off = misses(d, moments, times);
    if (round === rounds) return { speeds, times, off: off.map((m) => (m ? Math.abs(m.by) : 0)) };
    const shifts = shiftsFor(off, times, moments.map((m) => massHeight(d, m)));
    drafts.forEach(({ body }, i) => { body.p = [body.p[0] + shifts[i][0], body.p[1] + shifts[i][1], body.p[2]]; });
  }
}

/** Gives a sketched motion its heights, headings and joint angles, and checks every pose. `window` is how many samples to smooth heights over, and `search` how far to look for near misses. */
function solve(d: RobotDesign, drafts: Draft[], world: World, settings: DriveSettings, window = HEIGHT_WINDOW, search?: number): { poses: PlanPose[]; speeds: number[] } {
  const heights = hubHeights(d, drafts, window);
  drafts.forEach(({ body }, i) => { body.p = [body.p[0], body.p[1], heights[i]]; });
  const { speeds, times, off } = balanceMoving(d, drafts, settings);

  const poses: PlanPose[] = [];
  let legs: (LegJoints | null)[] = drafts[0].feet.map(() => null);
  drafts.forEach(({ s, body, feet }, i) => {
    const solved = feet.map((f, leg) => reachWithin(d, body, leg, f, legs[leg], Infinity));
    const state: RobotState = { body, legs: solved.map((v) => v.joints) };
    legs = state.legs;
    const report = validate(d, world, state, search);
    const wrong = report.violations.map((v) => v.message);
    solved.forEach(({ joints, miss }, leg) => {
      if (miss > MISS_TOLERANCE) {
        const at = limitedJoints(d, joints).find(({ value, range }) => range.some((v) => Math.abs(v - value) < 1e-6));
        wrong.push(`Leg ${legName(leg)} can't reach${at ? `: ${at.name} at its limit` : ''}`);
      } else if (feet[leg].planted && !report.wheels[leg].planted) wrong.push(`Leg ${legName(leg)} wheel has nothing to stand on`);
    });
    if (feet.filter((f) => f.planted).length < 2) wrong.push('Fewer than two wheels would be down');
    if (off[i] > OFF_BALANCE) wrong.push(`The robot would begin to topple: ${mm(off[i])} off balance`);
    poses.push({ s, time: times[i], off: off[i], loads: [], state, feet, problems: wrong, gap: report.closest?.distance ?? null });
  });
  poses.forEach((pose, i) => {
    const [a, b, c] = [i - 1, i, i + 1].map((k) => poses[Math.max(1, Math.min(poses.length - 2, k))]);
    if (a === b || b === c) return;
    pose.loads = loadsAt(d, [a.state, b.state, c.state], [b.time - a.time, c.time - b.time], feetDown(b)).legs;
  });
  // The first and last poses are those next to them, standing still.
  for (const i of [1, 0]) poses[i].loads = poses[2].loads;
  for (const i of [2, 1]) poses[poses.length - i].loads = poses[poses.length - 3].loads;
  return { poses, speeds };
}

/** Stepping over something on a clear floor, for tuning the strides that do it. `slope` is how far it drifts to the side for each metre forward. */
export function planOver(set: StrideSet, height: number, perStep: number, slope = 0, search?: number): PlanPose[] {
  const course: Course = { stairs: defaultStairs(), boxes: [{ x: -2, y: 0, depth: set.over.depth, width: 3, height, yaw: 0 }], path: [] };
  const crossing: Crossing = {
    origin: [-2, 0], yaw: 0, direction: 1, ridges: [], hasStairs: false,
    levels: [{ from: -Infinity, to: Infinity, z: 0, id: 0, right: -Infinity, left: Infinity }],
  };
  addBox(crossing, course, 0, set);
  const drafts = pirouette(set.design, crossing, set, [], perStep);
  for (const { s, body, feet } of drafts) {
    for (const p of [body.p, ...feet.map((f) => f.point)]) {
      p[0] -= 2;
      p[1] += slope * s;
    }
  }
  const world = makeCourse(course);
  // The stairs are out of reach, so there's no need to check against them.
  world.obstacles = world.obstacles.filter((o) => o.kind === 'floor' || o.kind === 'box');
  return solve(set.design, drafts, world, defaultSettings(), Math.round(perStep / 2), search).poses;
}

/**
 * The plan for a course. Where the strides say how to step through stairs (`deep`), the stairs are planned both ways, by
 * pirouetting and by stepping through every riser, and the quicker that works is kept.
 */
export function makePlan(course: Course, set: StrideSet, settings = defaultSettings()): Plan {
  const pirouetting = planOnce(course, { ...set, throughStairs: false }, settings);
  if (!set.deep || !pirouetting.manoeuvres.length || !findsStairs(course)) return pirouetting;
  const stepping = planOnce(course, { ...set, throughStairs: true }, settings);
  const time = (p: Plan) => (p.problems.length || !p.poses.length ? Infinity : p.poses[p.poses.length - 1].time);
  return time(stepping) < time(pirouetting) ? stepping : pirouetting;
}

/** Whether the path goes up or down the stairs. */
function findsStairs({ stairs, path }: Course): boolean {
  const middle = topEdge(stairs) / 2;
  return path.some((p, i) => i > 0 && (path[i - 1][0] >= middle) !== (p[0] >= middle));
}

/** One plan, each crossing made as the strides say, without trying the other way up stairs. */
export function planOnce(course: Course, set: StrideSet, settings = defaultSettings()): Plan {
  const d = set.design;
  const problems: string[] = [];
  const path = smoothPath(course.path);
  const plan: Plan = { poses: [], speeds: [], length: 0, problems, stepping: [], wanted: path, manoeuvres: [] };
  if (path.length < 2) {
    problems.push('The path is too short');
    return plan;
  }
  const drafts: Draft[] = [];
  const append = (part: Draft[]) => {
    const offset = plan.length - part[0].s;
    // The first pose repeats the last one of the part before.
    for (const p of drafts.length ? part.slice(1) : part) drafts.push({ ...p, s: p.s + offset });
    plan.length = drafts[drafts.length - 1].s;
  };
  /** The level rolled on at a point of the path; `on` is the level the crossing just made ended on. */
  const floorAt = (i: number, on?: Level): [number, SurfaceId] => {
    const z = groundAt(course.stairs, ...path[i]);
    return on && on.id >= BOX ? [on.z, on.id] : [z, z > 0 ? course.stairs.risers : 0];
  };

  let previous: Draft | null = null;
  let from = 0;
  let on: Level | undefined;
  for (const c of findCrossings(course, path, set, problems)) {
    const steps = c.hasStairs
      ? (set.throughStairs && set.deep ? stepThrough(d, c, set.deep, problems) : pirouette(d, c, set, problems))
      : (set.through ? stepThrough(d, c, set.through, problems) : pirouette(d, c, set, problems));
    plan.manoeuvres.push((c.hasStairs ? set.throughStairs && set.deep : set.through) ? 'stepping through' : 'pirouette');
    if (c.direction < 0) steps.reverse();
    // Where the path enters and leaves, and how far to the side it is on the way across.
    const local = path.map((p) => toLocal(c, p));
    const ahead = (i: number) => c.direction * local[i][0];
    let start = from;
    while (start < path.length && ahead(start) < c.direction * steps[0].s) start++;
    let end = start;
    while (end < path.length && ahead(end) < c.direction * steps[steps.length - 1].s) end++;
    const what = c.hasStairs ? 'the stairs' : 'the box';
    if (start === from || (from && (start - from) * ROLL_STEP < SHORTEST_ROLL)) problems.push(from ? `There is too little room before ${what}` : `The path must start further from ${what}`);
    else if (end >= path.length) problems.push(`The path must go on further past ${what}`);
    if (problems.length) return plan;
    let j = start;
    const wanted = steps.map(({ s }) => {
      while (j < end && ahead(j) < c.direction * s) j++;
      const [p, q] = [local[j - 1], local[j]];
      return lerp(p[1], q[1], Math.max(0, Math.min(1, (s - p[0]) / (q[0] - p[0] || 1))));
    });
    const { low, high } = sideLimits(d, c, course, steps);
    const side = between(low, high, 24, wanted);
    let s = 0;
    const placed = steps.map(({ body, feet, s: x }, i): Draft => {
      if (i) s += Math.hypot(x - steps[i - 1].s, side[i] - side[i - 1]);
      const put = ([px, py, pz]: Vec3): Vec3 => [...toWorld(c, px, py + side[i]), pz];
      return { s, body: { ...body, p: put(body.p), yaw: body.yaw + c.yaw }, feet: feet.map((f) => ({ ...f, point: put(f.point) })) };
    });
    // The legs are alike, so start with whichever needs the body to turn least.
    const yaw = placed[0].body.yaw;
    const before: number = previous ? previous.body.yaw : yaw;
    const turned = [0, 1, 2].map((n) => {
      const turns = Math.round((before - yaw - 120 * DEG * n) / (2 * Math.PI));
      return { n, turns, change: Math.abs(yaw + 120 * DEG * n + 2 * Math.PI * turns - before) };
    }).reduce((a, b) => (b.change < a.change - 1e-9 ? b : a));
    const ready = placed.map((p) => relabel(p, turned.n, turned.turns));
    append(roll(d, path.slice(from, start + 1), ...floorAt(from, on), previous, ready[0]));
    const enters = plan.length;
    append(ready);
    plan.stepping.push([enters, plan.length]);
    previous = ready[ready.length - 1];
    from = end;
    on = c.direction > 0 ? c.levels[c.levels.length - 1] : c.levels[0];
  }
  append(roll(d, path.slice(from), ...floorAt(path.length - 1), previous, null));

  return { ...plan, ...solve(d, drafts, makeCourse(course), settings) };
}

/** The plan at any distance along it. */
export function planAt(plan: Plan, s: number): PlanPose {
  const { poses } = plan;
  let [lo, hi] = [0, poses.length - 1];
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (poses[mid].s <= s) lo = mid;
    else hi = mid;
  }
  const [a, b] = [poses[lo], poses[hi]];
  const f = b.s > a.s ? Math.max(0, Math.min(1, (s - a.s) / (b.s - a.s))) : 0;
  const near = f < 0.5 ? a : b;
  return {
    s: lerp(a.s, b.s, f), time: lerp(a.time, b.time, f), problems: near.problems, gap: near.gap, off: near.off, loads: blend(a.loads, b.loads, f), state: blend(a.state, b.state, f),
    feet: a.feet.map((p, leg) => {
      const q = b.feet[leg];
      const planted = p.planted && q.planted;
      const air = p.planted ? q : p;
      const done = planted ? 1 : lerp(p.planted ? 0 : p.done, q.planted ? 1 : q.done, f);
      return { ...air, point: blend(p.point, q.point, f), heading: lerp(p.heading, q.heading, f), planted, done };
    }),
  };
}
