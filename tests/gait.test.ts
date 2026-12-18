import { readFileSync } from 'node:fs';
import { beforeAll, describe, expect, test } from 'vitest';
import { centreOfMass } from '../src/core/balance';
import { analyseClimb, climbProblems } from '../src/core/climb';
import { defaultDesign } from '../src/core/design';
import { MAX_TURN_RATE, buildGait, defaultGait, freeHub, hubTimes, knotTimes, type GaitParams } from '../src/core/gait';
import { ankleAngle, footPose, reachWithin, type LegJoints } from '../src/core/kinematics';
import { DEG, dist } from '../src/core/math';
import { parseSolution } from '../src/core/solution';
import { heightAt, treadCentre } from '../src/core/stairs';
import { initCollision, makeWorld, validate } from '../src/core/validate';

// The base solution that climbs, checked between walls: the tightest standard case.
const { design, stairs, gait: params } = parseSolution(JSON.parse(readFileSync('solutions/base/Pirouette climb.json', 'utf8')))!;
const world = makeWorld({ ...stairs, wallLeft: true, wallRight: true });
const gait = buildGait(design, world.stairs, params);
const times = (perStep: number) => Array.from({ length: gait.length * perStep + 1 }, (_, i) => i / perStep);

beforeAll(initCollision);

describe('pirouette climb', () => {
  test('is possible throughout, on stairs with walls on both sides', () => {
    const bad: string[] = [];
    for (const t of times(200)) {
      const { problems } = climbProblems(design, world, gait, t, 0.002);
      if (problems.length) bad.push(`${t}: ${problems.join('; ')}`);
    }
    expect(bad).toEqual([]);
  });

  test('the solved pose puts the centre of mass on its planned path, which repeats every step', () => {
    for (const t of times(40)) {
      const { state } = gait.pose(t);
      expect(dist(centreOfMass(design, state), gait.com(t))).toBeLessThan(2e-5);
    }
    const [a, b] = [gait.com(0.3), gait.com(1.3)];
    expect(b[0] - a[0]).toBeCloseTo(world.stairs.run, 9);
    expect(b[1] - a[1]).toBeCloseTo(0, 9);
    expect(b[2] - a[2]).toBeCloseTo(world.stairs.rise, 9);
  });

  test('without added sway, forward and upward speed are constant', () => {
    const still = buildGait(design, world.stairs, { ...params, swayX: [0, 0, 0, 0], swayZ: [0, 0, 0, 0] });
    for (const t of times(10)) {
      expect(still.com(t)[0] - still.com(0)[0]).toBeCloseTo(t * world.stairs.run, 9);
      expect(still.com(t)[2] - still.com(0)[2]).toBeCloseTo(t * world.stairs.rise, 9);
    }
  });

  test('the wheel path passes through its editable points', () => {
    const { air, ground } = knotTimes(params);
    const origin = treadCentre(world.stairs, 0);
    const { run, rise } = world.stairs;
    air.forEach((t, i) => {
      const [x, y, z] = params.air[i];
      expect(dist(gait.feet(t)[0].point, [origin + x * run, y, z * rise])).toBeLessThan(1e-9);
    });
    ground.slice(0, -1).forEach((t, i) => {
      const [x, y] = params.ground[i];
      expect(dist(gait.feet(t)[0].point, [origin + 3 * run + x, y, 3 * rise])).toBeLessThan(1e-9);
    });
  });

  test('planted wheels never slip sideways or leave their tread', () => {
    const dt = 1e-4;
    for (const t of times(50).slice(0, -1)) {
      const [now, next] = [gait.feet(t), gait.feet(t + dt)];
      now.forEach((f, leg) => {
        if (!f.planted || !next[leg].planted) return;
        const [dx, dy] = [next[leg].point[0] - f.point[0], next[leg].point[1] - f.point[1]];
        const heading = (f.heading + next[leg].heading) / 2;
        const slip = Math.abs(-dx * Math.sin(heading) + dy * Math.cos(heading));
        // Under 2% of the distance rolled, ignoring moments when the wheel is all but stopped.
        expect(slip).toBeLessThan(Math.max(1e-6, 0.02 * Math.hypot(dx, dy)));
        expect(f.point[2]).toBeCloseTo(heightAt(world.stairs, f.point[0], f.point[1]), 9);
      });
    }
  });

  test('alternates two-wheel balance and three-wheel stability', () => {
    for (const t of times(20)) {
      const phase = t % 1;
      const atSwitch = Math.min(phase, 1 - phase, Math.abs(phase - params.swing)) < 0.02;
      if (atSwitch) continue;
      const r = validate(design, world, gait.pose(t).state);
      expect(r.balance.support).toBe(phase < params.swing ? 'balanced' : 'stable');
    }
  });

  test('every wheel takes every third tread and the body turns 120 degrees per step', () => {
    const [a, b] = [gait.pose(0.2).state, gait.pose(3.2).state];
    expect(b.body.yaw - a.body.yaw).toBeCloseTo(360 * DEG, 6);
    for (let leg = 0; leg < 3; leg++) {
      const [p, q] = [footPose(design, a, leg).point, footPose(design, b, leg).point];
      expect(q[0] - p[0]).toBeCloseTo(3 * world.stairs.run, 6);
      expect(q[2] - p[2]).toBeCloseTo(3 * world.stairs.rise, 6);
    }
  });

  test('the analysis finds problems when the design cannot do it', () => {
    expect(analyseClimb(design, world, gait).samples.every((s) => s.problems.length === 0)).toBe(true);
    const stubby = { ...design, forearm: 0.15 };
    const r = analyseClimb(stubby, world, buildGait(stubby, world.stairs, params));
    expect(r.samples.some((s) => s.problems.some((p) => p.includes('misses its path')))).toBe(true);
  });
});

describe('steady climb', () => {
  const solution = parseSolution(JSON.parse(readFileSync('solutions/base/Steady climb.json', 'utf8')))!;
  const between = makeWorld({ ...solution.stairs, wallLeft: true, wallRight: true });
  const steady = buildGait(solution.design, solution.stairs, solution.gait);

  test('is possible throughout, on stairs with walls on both sides', () => {
    const bad = times(200).flatMap((t) => climbProblems(solution.design, between, steady, t, 0.002).problems.map((p) => `${t}: ${p}`));
    expect(bad).toEqual([]);
  });

  test('its centre of mass, measured from the poses, stays within 3 mm of a straight line at constant speed', () => {
    const { run, rise } = solution.stairs;
    const off = times(100).map((t) => {
      const [x, y, z] = centreOfMass(solution.design, steady.pose(t).state);
      return [x - t * run, y, z - t * rise];
    });
    for (const axis of [0, 1, 2]) {
      const along = off.map((o) => o[axis]);
      expect(Math.max(...along) - Math.min(...along)).toBeLessThan(0.003);
    }
  });
});

/** A climb the legs can't follow: the solver must still behave. */
const sketchDesign = defaultDesign();
const sketch: GaitParams = {
  ...defaultGait(), swing: 0.5, comX: 1.27, comZ: 0.75, turn: 4, turnSin: 0, turnCos: 0,
  ground: [[0, -0.28], [0, 0.15], [0, 0.25], [0, 0], [0, -0.25], [0, -0.28]],
  air: [[0.5, -0.3, 1.5], [1.5, -0.35, 2.5], [2.5, -0.33, 3.3]],
};
const JOINTS = ['yaw', 'hip', 'knee'] as const;

describe('solving with joint limits', () => {
  test('joints stay within their limits and never jump, even when the path is out of reach', () => {
    const hard = buildGait(sketchDesign, world.stairs, sketch);
    const perStep = 500;
    let previous: LegJoints[] | null = null;
    let missed = 0;
    let beyond = -Infinity; // furthest past any limit
    let jump = 0;
    for (const t of times(perStep)) {
      const { state, misses } = hard.pose(t);
      missed = Math.max(missed, ...misses);
      state.legs.forEach((j, leg) => {
        const angles = { yaw: j.yaw, hip: j.hip, knee: j.knee, ankle: ankleAngle(j) };
        for (const name of ['yaw', 'hip', 'knee', 'ankle'] as const) {
          const [min, max] = sketchDesign.limits[name];
          beyond = Math.max(beyond, min - angles[name], angles[name] - max);
        }
        if (previous) for (const n of JOINTS) jump = Math.max(jump, Math.abs(j[n] - previous[leg][n]));
      });
      previous = state.legs;
    }
    expect(beyond).toBeLessThan(1e-9);
    // The speed cap is an average over each of the solver's intervals, so allow twice it here.
    expect(jump).toBeLessThan((2 * MAX_TURN_RATE) / perStep);
    expect(missed).toBeGreaterThan(0.01);
  });

  test('a leg that cannot reach gets as close as any allowed pose', () => {
    const d = sketchDesign;
    const body = { p: [0, 0, 0.6] as [number, number, number], yaw: 0, pitch: 0, roll: 0 };
    const { yaw, hip, knee, ankle } = d.limits;
    const steps = (a: number, b: number) => Array.from({ length: 41 }, (_, i) => a + ((b - a) * i) / 40);
    const poses = steps(...yaw).flatMap((y) => steps(...hip).flatMap((h) => steps(...knee).flatMap((k) => {
      const j = { yaw: y, hip: h, knee: k, steer: 0 };
      return ankleAngle(j) < ankle[0] || ankleAngle(j) > ankle[1] ? [] : [j];
    })));
    // Steering doesn't move the wheel's lowest point while the body is level.
    const reached = poses.map((j) => footPose(d, { body, legs: [j, j, j] }, 0).point);
    for (const point of [[1.2, 0, 0], [0.1, 0.1, 0.5], [-0.6, 0.2, 0], [0.3, -0.7, 0.9], [-0.1, 0, 0.1], [0.12, 0, -0.5]] as [number, number, number][]) {
      const { joints, miss } = reachWithin(d, body, 0, { point, heading: 0.4 }, null, Infinity);
      expect(dist(footPose(d, { body, legs: [joints, joints, joints] }, 0).point, point)).toBeCloseTo(miss, 9);
      expect(miss).toBeLessThanOrEqual(Math.min(...reached.map((p) => dist(p, point))) + 1e-9);
    }
  });
});

describe('fixed hub points', () => {
  const at = (p: GaitParams, k: number) => {
    const t = hubTimes(p)[k];
    const { p: hub } = buildGait(sketchDesign, world.stairs, p).pose(t).state.body;
    return [(hub[0] - treadCentre(world.stairs, 0)) / world.stairs.run - t, hub[1], hub[2] - world.stairs.rise * t];
  };
  const pinned = (k: number, axis: number, value: number): GaitParams => {
    const hub = freeHub();
    hub[k][axis] = value;
    return { ...sketch, hub };
  };

  test('the hub passes through them', () => {
    for (const [k, axis, value] of [[0, 2, 0.8], [2, 2, 0.7], [1, 0, 1.4], [3, 1, -0.05]]) {
      expect(at(pinned(k, axis, value), k)[axis], `point ${k} axis ${axis}`).toBeCloseTo(value, 3);
    }
  });

  test('fixing a point where it already is changes nothing', () => {
    const free = at(sketch, 2);
    for (const axis of [0, 1, 2]) at(pinned(2, axis, free[axis]), 2).forEach((v, i) => expect(v).toBeCloseTo(free[i], 3));
  });

  test('reports a point it cannot hold because a leg flips there', () => {
    const p = pinned(2, 1, 0.05);
    const { hubError } = buildGait(sketchDesign, world.stairs, p);
    expect(hubError).toBeGreaterThan(0.001);
    expect(Math.abs(at(p, 2)[1] - 0.05)).toBeLessThan(hubError + 1e-4);
  });

  test('fixing sideways position with three wheels down leaves two-wheel balance alone', () => {
    const [free, fixed] = [sketch, pinned(2, 1, 0.1)].map((p) => buildGait(sketchDesign, world.stairs, p));
    for (const t of [0.05, 0.2, 0.45]) expect(dist(free.com(t), fixed.com(t))).toBeLessThan(1e-9);
    expect(dist(free.com(0.67), fixed.com(0.67))).toBeGreaterThan(0.01);
  });
});
