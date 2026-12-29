/**
 * The training yard: lanes side by side, one obstacle in each, for learning to follow several manoeuvres at once. MuJoCo
 * runs one model for every robot, so all the lanes are in it; each robot starts in its own lane and never meets the others.
 * tools/mjcf.ts writes the model and each lane's reference (training/models/yard.xml and yard.json).
 */
import { COURSES } from './courses';
import type { Course } from './course';
import { makePlan, planAt, type Plan } from './plan';
import { PIROUETTE, reference, type Reference } from './reference';
import { defaultStairs } from './stairs';
import type { StrideSet, ThroughParams } from './strides';

/** Distance between lanes, m. */
export const LANE = 4;

export interface Lane { name: string; course: Course; through: boolean }

const stairs = { ...defaultStairs(), wallRight: true, risers: 4 };
const platform = (height: number, yaw = 0): Course => ({ stairs, boxes: [{ x: -3.1, y: 0, depth: 1.4, width: 1.4, height, yaw }], path: [[-5.4, 0], [-0.9, 0]] });
const bar = (height: number, depth = 0.05): Course => ({ stairs, boxes: [{ x: -2, y: 0, depth, width: 1.2, height, yaw: 0 }], path: [[-3.6, 0], [-0.6, 0]] });

const HAND: Lane[] = [
  { name: 'Pirouette on the floor', course: COURSES['Pirouette on the floor'], through: false },
  { name: 'Up and off 50 mm', course: platform(0.05), through: true },
  { name: 'Up and off 100 mm', course: platform(0.1), through: true },
  { name: 'Up and off 150 mm', course: platform(0.15), through: true },
  { name: 'Up and off 197 mm', course: platform(0.19685), through: true },
  { name: 'Up and off 150 mm at 20°', course: platform(0.15, 0.35), through: true },
  { name: 'Over a 100 mm bar', course: bar(0.1), through: true },
  { name: 'Over a 40 mm sill', course: bar(0.04, 0.06), through: true },
];

/** How many more lanes, each with an obstacle drawn at random, so the driver learns more than eight courses by heart. */
export const VARIED = 24;

/** A small seeded generator (mulberry32), so the yard is the same every time it is written. */
function random(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/** Obstacles drawn at random: platforms 40 to 200 mm high and bars 20 to 120 mm, turned up to about 30° and approached
 *  at up to about 10° off square. The courses in courses.ts are kept out, to test on. Only those the planner can step
 *  through cleanly are kept. */
function varied(n: number): Lane[] {
  const r = random(7);
  const u = (lo: number, hi: number) => lo + (hi - lo) * r();
  const out: Lane[] = [];
  while (out.length < n) {
    const yaw = u(-0.55, 0.55), side = u(-0.35, 0.35), drift = u(-0.4, 0.4);
    const course: Course = r() < 0.55
      ? (() => {
          const height = u(0.04, 0.2), size = u(1.1, 1.6);
          return { stairs, boxes: [{ x: -3.1, y: 0, depth: size, width: size, height, yaw }], path: [[-5.4, side], [-0.9, side + drift]] };
        })()
      : (() => {
          const height = u(0.02, 0.12), depth = u(0.03, 0.1);
          return { stairs, boxes: [{ x: -2, y: 0, depth, width: 1.2, height, yaw }], path: [[-3.6, side], [-0.6, side + drift * 0.7]] };
        })();
    const b = course.boxes[0];
    const name = `${b.depth > 0.5 ? 'Platform' : 'Bar'} ${Math.round(b.height * 1000)} mm, turned ${Math.round((yaw * 180) / Math.PI)}°`;
    out.push({ name, course, through: true });
  }
  return out;
}

/** The hand-made lanes first, then the varied ones that plan cleanly (checked once, when the yard is first asked for). */
export const LANES: Lane[] = [...HAND, ...varied(VARIED * 2)];

/** Keeps the first VARIED of the random lanes that the given strides and stepping plan cleanly, dropping the rest. */
export function settleYard(set: StrideSet, through: ThroughParams): void {
  const keep: Lane[] = [];
  for (const lane of LANES.slice(HAND.length)) {
    if (keep.length === VARIED) break;
    const plan = makePlan(lane.course, { ...set, through });
    if (!plan.problems.length && plan.stepping.length) keep.push(lane);
  }
  LANES.splice(HAND.length, LANES.length - HAND.length, ...keep);
}

/** A lane's course, moved to its place in the yard. */
export function inYard(i: number): Course {
  const { course } = LANES[i];
  const y = i * LANE;
  return { ...course, boxes: course.boxes.map((b) => ({ ...b, y: b.y + y })), path: course.path.map(([px, py]) => [px, py + y]) };
}

/** Each lane's plan, on its own course (not moved into the yard: the planner's floor, like Rapier's, is only 6 m wide), and the
 *  stretch of it learned: from a second before it first steps to a second after it last does. Moved into the yard, every
 *  point of a lane's plan is LANE times its number further to the left. */
export function yardPlans(set: StrideSet, through: ThroughParams): { plan: Plan; reference: Reference }[] {
  return LANES.map((_, i) => yardPlan(i, set, through));
}

export function yardPlan(i: number, set: StrideSet, through: ThroughParams): { plan: Plan; reference: Reference } {
  {
    const lane = LANES[i];
    const plan = makePlan(lane.course, lane.through ? { ...set, through } : set);
    if (plan.problems.length) throw new Error(`${lane.name}: ${plan.problems[0]}`);
    if (!lane.through) return { plan, reference: reference(plan, PIROUETTE[0], PIROUETTE[1]) };
    const at = (s: number) => planAt(plan, s).time;
    const end = plan.poses[plan.poses.length - 1].time;
    const from = Math.max(0, at(plan.stepping[0][0]) - 1);
    const to = Math.min(end, at(plan.stepping[plan.stepping.length - 1][1]) + 1);
    return { plan, reference: reference(plan, from, to) };
  }
}
