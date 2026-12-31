/**
 * The training yard: places side by side, each with an obstacle or a flight of stairs, and lanes through them, each a path
 * with its own plan. MuJoCo runs one model for every robot, so every place is in it; each robot starts in a lane and never
 * meets the others. A flight of stairs serves two lanes, up and down. tools/mjcf.ts writes the model, each lane's reference
 * and a map of the ground's height (training/models/yard.xml, yard.json and yard-heights.bin).
 */
import { COURSES } from './courses';
import type { Course } from './course';
import { makePlan, type Plan } from './plan';
import { PIROUETTE, reference, stretch, type Reference } from './reference';
import { defaultStairs } from './stairs';
import type { StrideSet, ThroughParams } from './strides';
import { topEdge } from './course';

/** Distance between places, m: the floors beside a flight of stairs reach 3 m to each side. */
export const LANE = 6;

/** A lane: a course (its place's obstacles and the lane's own path), and whether single obstacles are stepped through. */
export interface Lane { name: string; course: Course; through: boolean; place: number }

const stairs = { ...defaultStairs(), wallRight: true, risers: 4 };
const platform = (height: number, yaw = 0): Course => ({ stairs, boxes: [{ x: -3.1, y: 0, depth: 1.4, width: 1.4, height, yaw }], path: [[-5.4, 0], [-0.9, 0]] });
const bar = (height: number, depth = 0.05): Course => ({ stairs, boxes: [{ x: -2, y: 0, depth, width: 1.2, height, yaw: 0 }], path: [[-3.6, 0], [-0.6, 0]] });

type Draft = Omit<Lane, 'place'> & { place?: number };
const HAND: Draft[] = [
  { name: 'Pirouette on the floor', course: COURSES['Pirouette on the floor'], through: false },
  { name: 'Up and off 50 mm', course: platform(0.05), through: true },
  { name: 'Up and off 100 mm', course: platform(0.1), through: true },
  { name: 'Up and off 150 mm', course: platform(0.15), through: true },
  { name: 'Up and off 197 mm', course: platform(0.19685), through: true },
  { name: 'Up and off 150 mm at 20°', course: platform(0.15, 0.35), through: true },
  { name: 'Over a 100 mm bar', course: bar(0.1), through: true },
  { name: 'Over a 40 mm sill', course: bar(0.04, 0.06), through: true },
];

/** How many random obstacles, and random flights of stairs, besides the hand-made lanes. */
export const VARIED = 64;
export const FLIGHTS = 48;
/** The test yard: random obstacles and flights drawn with other seeds and never trained on, to measure how well a driver
 *  copes with courses it hasn't seen. It has no hand-made lanes. */
export const TEST_VARIED = 24;
export const TEST_FLIGHTS = 16;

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
 *  at up to about 10° off square. The courses in courses.ts are kept out, to test on. */
function obstacles(n: number, seed = 7): Draft[] {
  const r = random(seed);
  const u = (lo: number, hi: number) => lo + (hi - lo) * r();
  const out: Draft[] = [];
  while (out.length < n) {
    const yaw = u(-0.55, 0.55), side = u(-0.4, 0.4), drift = u(-0.55, 0.55);
    const course: Course = r() < 0.55
      ? (() => {
          const height = u(0.04, 0.2), size = u(1.1, 1.6);
          return { stairs, boxes: [{ x: -3.1, y: 0, depth: size, width: size, height, yaw }], path: [[-5.4, side], [-0.9, side + drift]] };
        })()
      : (() => {
          const height = u(0.02, 0.12), depth = u(0.03, 0.1);
          return { stairs, boxes: [{ x: -2, y: 0, depth, width: u(0.9, 1.3), height, yaw }], path: [[-3.6, side], [-0.6, side + drift]] };
        })();
    const b = course.boxes[0];
    out.push({ name: `${b.depth > 0.5 ? 'Platform' : 'Bar'} ${Math.round(b.height * 1000)} mm, turned ${Math.round((yaw * 180) / Math.PI)}°`, course, through: true });
  }
  return out;
}

/** Flights of stairs drawn at random: rises of 100 to 200 mm, treads of 229 to 330 mm, two to eight risers, 0.8 to 1.2 m
 *  wide, walls on either side or none; each climbed and descended, coming from a little to one side. */
function flights(n: number, seed = 11): Draft[][] {
  const r = random(seed);
  const u = (lo: number, hi: number) => lo + (hi - lo) * r();
  const out: Draft[][] = [];
  while (out.length < n) {
    const s = { ...defaultStairs(), rise: u(0.1, 0.2), run: u(0.229, 0.33), risers: 2 + Math.floor(r() * 7), width: u(0.8, 1.2), wallLeft: r() < 0.5, wallRight: r() < 0.5 };
    const top = topEdge(s);
    const name = `${s.risers} steps of ${Math.round(s.rise * 1000)} by ${Math.round(s.run * 1000)} mm`;
    const [a, b, c, e] = [u(-0.3, 0.3), u(-0.3, 0.3), u(-0.3, 0.3), u(-0.3, 0.3)];
    out.push([
      { name: `Up ${name}`, course: { stairs: s, boxes: [], path: [[-2, a], [top + 2, b]] }, through: true },
      { name: `Down ${name}`, course: { stairs: s, boxes: [], path: [[top + 2, c], [-2, e]] }, through: true },
    ]);
  }
  return out;
}

/** Every lane, each with its place: the hand-made ones, then candidates for the random ones (twice as many as wanted;
 *  settleYard keeps those that plan cleanly). */
export const LANES: Lane[] = [];
/** Which yard LANES holds: the training yard, or the test yard (see TEST_VARIED). */
export type Which = 'train' | 'test';
const YARDS = {
  train: { hand: HAND, varied: VARIED, flights: FLIGHTS, obstacles: obstacles(VARIED * 2), pairs: flights(FLIGHTS * 2) },
  test: { hand: [] as Draft[], varied: TEST_VARIED, flights: TEST_FLIGHTS, obstacles: obstacles(TEST_VARIED * 2, 107), pairs: flights(TEST_FLIGHTS * 2, 111) },
};
function place(groups: Draft[][]) {
  LANES.length = 0;
  groups.forEach((group, i) => group.forEach((lane) => LANES.push({ ...lane, place: i })));
}
place([...HAND.map((l) => [l]), ...YARDS.train.obstacles.slice(0, VARIED).map((l) => [l]), ...YARDS.train.pairs.slice(0, FLIGHTS)]);

/** How many places the yard has. */
export const places = () => Math.max(...LANES.map((l) => l.place)) + 1;

/** Keeps the first random obstacles and flights that the given strides and stepping plan cleanly, with no pose that has a
 *  problem (every lane of a flight). */
export function settleYard(set: StrideSet, through: ThroughParams, which: Which = 'train'): void {
  const y = YARDS[which];
  const clean = (l: Draft) => {
    const plan = makePlan(l.course, l.through ? { ...set, through } : set);
    return !plan.problems.length && plan.stepping.length > 0 && plan.poses.every((p) => !p.problems.length);
  };
  const obs = y.obstacles.filter(clean).slice(0, y.varied).map((l) => [l]);
  const fl = y.pairs.filter((g) => g.every(clean)).slice(0, y.flights);
  place([...y.hand.map((l) => [l]), ...obs, ...fl]);
}

/** A course moved to a place in the yard. */
export function moved(course: Course, place: number): Course {
  const y = place * LANE;
  return { ...course, boxes: course.boxes.map((b) => ({ ...b, y: b.y + y })), path: course.path.map(([px, py]) => [px, py + y]) };
}

/** A lane's course, moved to its place in the yard. Stairs can't be moved: mjcf.ts places their obstacles itself. */
export function inYard(i: number): Course {
  return moved(LANES[i].course, LANES[i].place);
}

/** Each lane's plan, on its own course (not moved into the yard: the planner's floor, like Rapier's, is only 6 m wide), and the
 *  stretch of it learned: from a second before it first steps until it has stopped (`stretch`). Moved into the yard, every
 *  point of a lane's plan is LANE times its place further to the left. */
export function yardPlans(set: StrideSet, through: ThroughParams): { plan: Plan; reference: Reference }[] {
  return LANES.map((_, i) => yardPlan(i, set, through));
}

export function yardPlan(i: number, set: StrideSet, through: ThroughParams): { plan: Plan; reference: Reference } {
  const lane = LANES[i];
  const plan = makePlan(lane.course, lane.through ? { ...set, through } : set);
  if (plan.problems.length) throw new Error(`${lane.name}: ${plan.problems[0]}`);
  if (lane.name === 'Pirouette on the floor') return { plan, reference: reference(plan, PIROUETTE[0], PIROUETTE[1]) };
  return { plan, reference: reference(plan, ...stretch(plan)) };
}

/** Where the ground's height is sampled around each wheel, in the body's frame (x ahead, y left), m. */
export const SPOTS: [number, number][] = [-0.08, 0, 0.08].flatMap((x) => [-0.08, 0, 0.08].map((y): [number, number] => [x, y]));
/** Heights sensed are clipped to this far above or below the wheel's bottom, m. */
export const SEEN = 0.3;
