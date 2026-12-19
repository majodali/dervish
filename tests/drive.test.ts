import { beforeAll, describe, expect, it } from 'vitest';
import { groundAt, makeCourse, topEdge, type Box, type Course } from '../src/core/course';
import { COURSES } from '../src/core/courses';
import { PlanDriver } from '../src/core/driver';
import { defaultSettings } from '../src/core/motors';
import { footPose } from '../src/core/kinematics';
import type { Vec3 } from '../src/core/math';
import { makePlan } from '../src/core/plan';
import { RobotSim } from '../src/core/robot-sim';
import { between, taut } from '../src/core/smooth';
import { defaultStairs, type StairSpec } from '../src/core/stairs';
import { strides } from '../src/core/stride-set';
import { initCollision, validate } from '../src/core/validate';

beforeAll(initCollision);

const stairs = (change: Partial<StairSpec> = {}): StairSpec => ({ ...defaultStairs(), wallRight: true, risers: 4, ...change });
const straight = (s: StairSpec): Course => ({ stairs: s, boxes: [], path: [[-1.6, 0], [topEdge(s) + 1.6, 0]] });
const box = (change: Partial<Box> = {}): Box => ({ x: -2, y: 0, depth: 0.05, width: 1, height: 0.05, yaw: 0, ...change });

const impossible = (course: Course) => {
  const plan = makePlan(course, strides);
  return [...plan.problems, ...plan.poses.flatMap((p) => p.problems)];
};

describe('smoothing', () => {
  const low = [0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0];
  const high = low.map((v, i) => (i > 7 && i < 10 ? 0.2 : v + 1.5));

  it('pulls a line tight between limits', () => {
    const line = taut(low, high);
    line.forEach((v, i) => {
      expect(v).toBeGreaterThanOrEqual(low[i] - 1e-9);
      expect(v).toBeLessThanOrEqual(high[i] + 1e-9);
    });
    expect(line[2]).toBeCloseTo(0.5);
    expect([line[0], line[11]]).toEqual([0, 0]);
  });

  it('keeps within the limits when smoothed', () => {
    const wide = (v: number[]) => v.flatMap((x) => Array<number>(20).fill(x));
    const [lo, hi] = [wide(low), wide(high)];
    for (const line of [between(lo, hi, 8), between(lo, hi, 8, lo.map(() => 9))]) {
      line.forEach((v, i) => {
        expect(v).toBeGreaterThanOrEqual(lo[i] - 1e-9);
        expect(v).toBeLessThanOrEqual(hi[i] + 1e-9);
      });
    }
  });
});

describe('planning', { timeout: 30_000 }, () => {
  it.each(Object.keys(COURSES) as (keyof typeof COURSES)[])('finds a way through: %s', (name) => {
    expect(impossible(COURSES[name] as Course)).toEqual([]);
  });

  it.each([[0.05, 0.254], [0.1, 0.23], [0.14, 0.35], [0.17, 0.305], [0.19685, 0.28], [0.19685, 0.229], [0.19685, 0.33]])('climbs steps %d m high and %d m deep', (rise, run) => {
    expect(impossible(straight(stairs({ rise, run })))).toEqual([]);
  });

  it('moves smoothly: no wheel, joint or hub jumps', () => {
    const { poses } = makePlan(COURSES['Around the house'] as Course, strides);
    for (let i = 1; i < poses.length; i++) {
      const [a, b] = [poses[i - 1], poses[i]];
      expect(b.s).toBeGreaterThanOrEqual(a.s);
      expect(Math.hypot(...b.state.body.p.map((v, k) => v - a.state.body.p[k]))).toBeLessThan(0.025);
      b.state.legs.forEach((j, leg) => {
        expect(Math.abs(j.yaw - a.state.legs[leg].yaw)).toBeLessThan(0.25);
        expect(Math.abs(j.elbow - a.state.legs[leg].elbow)).toBeLessThan(0.25);
        expect(Math.abs(j.slide - a.state.legs[leg].slide)).toBeLessThan(0.06);
      });
    }
  });

  it('rolls straight past a box that is out of the way', () => {
    const plan = makePlan({ stairs: stairs(), boxes: [box({ y: 1.5 })], path: [[-3.6, 0], [-0.6, 0]] }, strides);
    expect(plan.problems).toEqual([]);
    expect(plan.stepping).toEqual([]);
  });

  it('says why it refuses', () => {
    const over = (change: Partial<Box>) => impossible({ stairs: stairs(), boxes: [box(change)], path: [[-3.6, 0], [-0.6, 0]] }).join();
    expect(over({ depth: 0.18 })).toMatch('too deep to step over');
    expect(over({ depth: 0.6 })).toMatch('too short to stand on');
    expect(over({ height: 0.24 })).toMatch('240 mm high');
    expect(impossible({ stairs: stairs(), boxes: [], path: [[-2, 0], [0.4, 0]] }).join()).toMatch('further past the stairs');
    expect(impossible({ stairs: stairs(), boxes: [], path: [[-0.3, 0], [3, 0]] }).join()).toMatch('start further');
  });

  it('crosses a long thin box square to its long side, even when that is not the nearest way', () => {
    const course = (yaw: number): Course => ({ stairs: stairs(), boxes: [box({ depth: 0.03, width: 1, yaw })], path: [[-3.6, 0], [-0.6, 0]] });
    expect(impossible(course(0.95))).toEqual([]);
    expect(impossible(course(1.5)).join()).toMatch('too short to stand on');
  });

  it('steps over deeper things when it meets them squarely', () => {
    const course = (depth: number, yaw: number): Course => ({ stairs: stairs(), boxes: [box({ x: -2.6, depth, width: 2.2, height: 0.15, yaw })], path: [[-4.6, 0], [-0.6, 0]] });
    for (const [depth, yaw] of [[0.1, 0], [0.1, 0.65], [0.07, -0.95]]) expect(impossible(course(depth, yaw))).toEqual([]);
    expect(impossible(course(0.09, 0.95)).join()).toMatch('too deep to step over (70 mm at this angle)');
  });

  it('goes up onto a platform and down again', () => {
    for (const depth of [1.2, 1.6]) {
      const plan = makePlan({ stairs: stairs(), boxes: [box({ x: -3, depth, width: 1.5, height: 0.19, yaw: 0.2 })], path: [[-5.2, 0], [-0.8, 0]] }, strides);
      expect([...plan.problems, ...plan.poses.flatMap((p) => p.problems)]).toEqual([]);
      expect(plan.stepping).toHaveLength(2);
    }
  });
});

// Each of these simulates whole drives, which takes a while on a busy computer.
describe('driving', { timeout: 30_000 }, () => {
  /** Drive a course in simulation and report what went wrong. */
  function drive(course: Course, { higher = 0, pushes = [] as { at: number; by: Vec3 }[] } = {}) {
    const settings = defaultSettings();
    const driver = new PlanDriver(strides.design, settings, makePlan(course, strides));
    const real = { ...course, stairs: { ...course.stairs, rise: course.stairs.rise + higher } };
    const sim = new RobotSim(strides.design, real, driver.plan.poses[0].state, settings.motors);
    const problems = new Set<string>();
    const left = [...pushes];
    let furthest = 0;
    let t = 0;
    for (let i = 0; !driver.finished && t < 90; i++, t += 1 / 120) {
      if (left.length && driver.s >= left[0].at) sim.push(left.shift()!.by);
      sim.step(driver.act(sim.senses(), 1 / 120), 1 / 120);
      furthest = Math.max(furthest, Math.hypot(driver.expected.p[0] - sim.state.body.p[0], driver.expected.p[1] - sim.state.body.p[1]));
      if (i % 6 === 0) for (const v of validate(strides.design, sim.world, sim.state, 0.002).violations) problems.add(v.message);
    }
    const end = driver.plan.poses[driver.plan.poses.length - 1].state.body.p;
    const { p } = sim.state.body;
    return { arrived: driver.finished, problems: [...problems], furthest, off: Math.hypot(p[0] - end[0], p[1] - end[1], p[2] - end[2]), driver, sim };
  }

  it('climbs stairs and stays close to its plan', () => {
    const run = drive(straight(stairs()));
    expect(run.arrived).toBe(true);
    expect(run.problems).toEqual([]);
    expect(run.furthest).toBeLessThan(0.012);
    expect(run.off).toBeLessThan(0.005);
  });

  it('copes with steps that are higher or lower than they look', () => {
    for (const higher of [0.004, -0.004]) {
      const run = drive(straight(stairs({ rise: 0.18 })), { higher });
      expect(run.arrived).toBe(true);
      expect(run.problems).toEqual([]);
      // It has learned how far off the top floor is.
      expect(run.driver.learned.get(4)).toBeCloseTo(4 * higher, 3);
    }
  });

  it('recovers from being pushed, on the floor and on the stairs', () => {
    // Much further than this and two legs can touch.
    const by: Vec3 = [0.016, -0.016, 0.032];
    const run = drive(straight(stairs()), { pushes: [0.3, 1.7, 2.1].map((at) => ({ at, by })) });
    expect(run.furthest).toBeGreaterThan(0.016);
    expect(run.arrived).toBe(true);
    expect(run.problems).toEqual([]);
    expect(run.off).toBeLessThan(0.005);
  });
});

describe('the simulated robot', () => {
  it('goes nowhere without commands, and wheels stay put when it is pushed', () => {
    const { motors } = defaultSettings();
    const course = straight(stairs());
    const sim = new RobotSim(strides.design, course, makePlan(course, strides).poses[0].state, motors);
    const still = { yaw: 0, elbow: 0, slide: 0, steer: 0, drive: 0, load: true, effort: { yaw: 0, elbow: 0, slide: 0, drive: 0 } };
    const before = structuredClone(sim.state);
    for (let i = 0; i < 20; i++) sim.step([still, still, still], 0.01);
    expect(Math.hypot(...sim.state.body.p.map((v, i) => v - before.body.p[i]))).toBeLessThan(1e-9);
    const feet = [0, 1, 2].map((leg) => footPose(strides.design, sim.state, leg).point);
    sim.push([0.03, 0.01, 0.05]);
    expect(sim.state.body.p[0] - before.body.p[0]).toBeCloseTo(0.03);
    feet.forEach((f, leg) => footPose(strides.design, sim.state, leg).point.forEach((v, i) => expect(v).toBeCloseTo(f[i], 4)));
  });
});

describe('courses', () => {
  it('knows the height of floors, steps and turned boxes', () => {
    const s = stairs();
    expect([-1, 0, 0.3, topEdge(s) + 0.01].map((x) => groundAt(s, x, 0) / s.rise)).toEqual([0, 1, 2, 4]);
    expect(groundAt(s, 0.3, 1)).toBe(0);
    const world = makeCourse({ stairs: s, boxes: [box({ depth: 0.1, width: 1, height: 0.07, yaw: Math.PI / 2 })] });
    expect(world.heightAt!(-1.6, 0)).toBeCloseTo(0.07);
    expect(world.heightAt!(-2, 0.2)).toBe(0);
  });
});
