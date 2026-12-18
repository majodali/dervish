import { readFileSync } from 'node:fs';
import { beforeAll, describe, expect, test } from 'vitest';
import { centreOfMass } from '../src/core/balance';
import { analyseClimb, climbProblems, pathGap } from '../src/core/climb';
import { defaultDesign, type RobotDesign } from '../src/core/design';
import { MAX_TURN_RATE, buildGait, defaultGait, freeHub, hubTimes, knotTimes, legCycle, withPathPoints, type GaitParams } from '../src/core/gait';
import { SLIDE_PER_RADIAN, ZERO_JOINTS, ankleAngle, footPose, legJoints, legPoints, limitedJoints, reachWithin, shinAbove, solvePose, type LegJoints } from '../src/core/kinematics';
import { DEG, dist, wrap, type Vec3 } from '../src/core/math';
import { parseSolution } from '../src/core/solution';
import { makePreset } from '../src/core/presets';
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

  test('on two wheels the centre of mass is over the line between them, and the motion repeats every step', () => {
    for (const t of times(40)) {
      if (t % 1 > params.swing) continue;
      const com = centreOfMass(design, gait.pose(t).state);
      const [a, b] = gait.feet(t).filter((_, leg) => legCycle(leg, t).phase >= 1).map((f) => f.point);
      const off = ((com[0] - a[0]) * (b[1] - a[1]) - (com[1] - a[1]) * (b[0] - a[0])) / Math.hypot(b[0] - a[0], b[1] - a[1]);
      expect(Math.abs(off), `${t}`).toBeLessThan(2e-5);
    }
    const [a, b] = [0.3, 1.3].map((t) => gait.pose(t).state.body.p);
    expect(dist(b, [a[0] + world.stairs.run, a[1], a[2] + world.stairs.rise])).toBeLessThan(1e-9);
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

  test('its centre of mass stays within 20 mm of a straight line at constant speed', () => {
    const { run, rise } = solution.stairs;
    const off = times(100).map((t) => {
      const [x, y, z] = centreOfMass(solution.design, steady.pose(t).state);
      return [x - t * run, y, z - t * rise];
    });
    for (const axis of [0, 1, 2]) {
      const along = off.map((o) => o[axis]);
      expect(Math.max(...along) - Math.min(...along)).toBeLessThan(0.02);
    }
  });
});

describe.each(['Sliding climb', 'Sliding climb high hub', 'Sliding climb steady hub'])('%s', (name) => {
  const solution = parseSolution(JSON.parse(readFileSync(`solutions/base/${name}.json`, 'utf8')))!;
  const between = makeWorld({ ...solution.stairs, wallLeft: true, wallRight: true });
  const sliding = buildGait(solution.design, solution.stairs, solution.gait);

  test('is possible throughout, on stairs with walls on both sides', () => {
    // The odd time is one where a wheel exactly on its tread was once taken to be off it.
    const bad = [...times(200), 2.2255].flatMap((t) => climbProblems(solution.design, between, sliding, t, 0.002).problems.map((p) => `${t}: ${p}`));
    expect(bad).toEqual([]);
  });
});

test('the steady hub climb keeps the hub within 20 mm of a straight line, and yaw within 80 degrees', () => {
  const s = parseSolution(JSON.parse(readFileSync('solutions/base/Sliding climb steady hub.json', 'utf8')))!;
  const between = makeWorld({ ...s.stairs, wallLeft: true, wallRight: true });
  const { hubSway, joints } = analyseClimb(s.design, between, buildGait(s.design, s.stairs, s.gait));
  expect(Math.max(...hubSway)).toBeLessThan(0.02);
  expect(Math.max(-joints.yaw!.min, joints.yaw!.max)).toBeLessThan(80 * DEG);
});

/** A climb the legs can't follow: the solver must still behave. */
const sketchDesign = defaultDesign();
const sketch: GaitParams = {
  ...defaultGait(), swing: 0.5, hubX: 1.27, hubY: 0, hubZ: 0.95, turn: 4, turnSin: 0, turnCos: 0,
  ground: [[0, -0.28], [0, 0.15], [0, 0.25], [0, 0], [0, -0.25], [0, -0.28]],
  air: [[0.5, -0.3, 1.5], [1.5, -0.35, 2.5], [2.5, -0.33, 3.3]],
};
const slider: RobotDesign = {
  ...defaultDesign(), leg: 'sliding', limits: { ...defaultDesign().limits, elbow: [-20 * DEG, 150 * DEG], slide: [0.15, 0.6] },
};

describe('solving with joint limits', () => {
  test.each([sketchDesign, slider])('$leg joints stay within their limits and never jump, even when the path is out of reach', (d) => {
    const hard = buildGait(d, world.stairs, sketch);
    const perStep = 500;
    let previous: LegJoints[] | null = null;
    let missed = 0;
    let beyond = -Infinity; // furthest past any limit
    let jump = 0;
    for (const t of times(perStep)) {
      const { state, misses } = hard.pose(t);
      missed = Math.max(missed, ...misses);
      state.legs.forEach((j, leg) => {
        for (const { value, range: [min, max] } of limitedJoints(d, j)) beyond = Math.max(beyond, min - value, value - max);
        if (previous) {
          for (const n of legJoints(d)) jump = Math.max(jump, Math.abs(j[n] - previous[leg][n]) / (n === 'slide' ? SLIDE_PER_RADIAN : 1));
        }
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
      const j = { ...ZERO_JOINTS, yaw: y, hip: h, knee: k };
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

describe('sliding leg', () => {
  const body = { p: [0, 0, 0.6] as Vec3, yaw: 0, pitch: 0, roll: 0 };
  const point = (j: LegJoints) => footPose(slider, { body, legs: [j, j, j] }, 0).point;

  test('gets as close as any allowed pose', () => {
    const { yaw, elbow, slide } = slider.limits;
    const steps = (a: number, b: number) => Array.from({ length: 61 }, (_, i) => a + ((b - a) * i) / 60);
    const reached = steps(...yaw).flatMap((y) => steps(...elbow).flatMap((e) => steps(...slide).map((l) => point({ ...ZERO_JOINTS, yaw: y, elbow: e, slide: l }))));
    for (const target of [[0.5, 0.2, 0.1], [1.2, 0, 0], [0.13, 0.02, 0.2], [-0.6, 0.2, 0], [0.3, -0.7, 0.9], [0.4, -0.3, -0.5]] as Vec3[]) {
      const { joints, miss } = reachWithin(slider, body, 0, { point: target, heading: 0.4 }, null, Infinity);
      expect(dist(point(joints), target)).toBeCloseTo(miss, 9);
      expect(miss).toBeLessThanOrEqual(reached.reduce((least, p) => Math.min(least, dist(p, target)), Infinity) + 1e-9);
    }
  });

  test('the arm stays level, the shin vertical, and both bends of the elbow reach the same place', () => {
    const feet = [0, 1, 2].map((i) => ({ point: [0.45 * Math.cos(2.1 * i), 0.45 * Math.sin(2.1 * i), 0.1 * i] as Vec3, heading: i }));
    const either = { ...slider, limits: { ...slider.limits, elbow: [-150 * DEG, 150 * DEG] as [number, number] } };
    for (const elbow of [1, -1]) {
      const s = solvePose(either, body, feet, [0, 1, 2].map(() => ({ ...ZERO_JOINTS, elbow })))!;
      feet.forEach((f, leg) => {
        const p = legPoints(either, s, leg);
        expect(dist(p.foot.point, f.point)).toBeLessThan(1e-9);
        expect(wrap(p.foot.heading - f.heading)).toBeCloseTo(0, 9);
        expect([p.hip[2], p.knee[2], p.ankle[2]]).toEqual([0.6, 0.6, 0.6]);
        expect(Math.hypot(p.shinTop[0] - p.axle[0], p.shinTop[1] - p.axle[1])).toBeLessThan(1e-9);
        expect(Math.sign(s.legs[leg].elbow)).toBe(elbow);
      });
    }
  });

  test('stands on a flat floor with elbows bent the way their limits allow', () => {
    for (const elbow of [[5 * DEG, 150 * DEG], [-150 * DEG, -5 * DEG]] as [number, number][]) {
      const d: RobotDesign = { ...slider, thigh: 0.26, forearm: 0.26, limits: { ...slider.limits, elbow } };
      const r = validate(d, world, makePreset(d, world.stairs, params, 'Flat floor')!);
      expect(r.violations).toEqual([]);
      expect(r.balance.support).toBe('stable');
    }
  });

  test('shin tubes are long enough for the travel, and more of them stand less tall', () => {
    const [least, most] = slider.limits.slide;
    const tall = [1, 2, 3, 4].map((shinTubes) => shinAbove({ ...slider, shinTubes }, least));
    expect(tall[0]).toBeGreaterThan(most - least);
    for (let i = 1; i < tall.length; i++) expect(tall[i]).toBeLessThan(tall[i - 1]);
  });
});

describe('number of path points', () => {
  const path = (p: GaitParams) => {
    const g = buildGait(design, world.stairs, p);
    return Array.from({ length: 300 }, (_, i) => g.feet(i / 100)[0].point);
  };
  const furthest = (a: Vec3[], b: Vec3[]) => Math.max(...a.map((p, i) => dist(p, b[i])));

  test('asking for the same number changes nothing', () => {
    expect(furthest(path(params), path(withPathPoints(params, world.stairs, params.air.length, params.ground.length)))).toBeLessThan(1e-9);
  });

  test('doubling the points keeps the shape closely', () => {
    const more = withPathPoints(params, world.stairs, 2 * params.air.length + 1, 2 * params.ground.length - 1);
    expect(furthest(path(params), path(more))).toBeLessThan(0.02);
    expect(parseSolution({ version: 1, design, stairs, gait: more })).not.toBeNull();
  });

  test('moving one of many points disturbs less of the path', () => {
    const changed = (p: GaitParams, i: number) => {
      const moved = structuredClone(p);
      moved.air[i][1] += 0.05;
      const [a, b] = [path(p), path(moved)];
      return a.filter((q, k) => dist(q, b[k]) > 1e-6).length;
    };
    const more = withPathPoints(params, world.stairs, 7, params.ground.length);
    expect(changed(more, 3)).toBeLessThan(0.7 * changed(params, 1));
  });
});

describe('wheel path clearance', () => {
  test('a verified climb has a clear path; lowering the swing makes it hit the stairs', () => {
    const worst = (p: GaitParams) => {
      const g = buildGait(design, world.stairs, p);
      return Math.min(...Array.from({ length: 600 }, (_, i) => pathGap(design, world, g.feet(i / 200)[0], 0.02) ?? 1));
    };
    expect(worst(params)).toBeGreaterThan(0);
    const low = structuredClone(params);
    low.air.forEach((a) => { a[2] -= 0.8; });
    expect(worst(low)).toBeLessThan(-0.01);
  });

  test('agrees with the full check of the robot', () => {
    const low = structuredClone(params);
    low.air.forEach((a) => { a[2] -= 0.8; });
    const g = buildGait(design, world.stairs, low);
    for (const t of times(40)) {
      const { report } = climbProblems(design, world, g, t, 0.002);
      const { misses } = g.pose(t);
      g.feet(t).forEach((f, leg) => {
        if (misses[leg] > 1e-4) return;
        const name = `leg ${'ABC'[leg]} wheel`;
        const full = report.violations.some((v) => v.kind === 'collision' && v.parts.length === 1 && v.parts[0] === name && v.depth! > 0.001);
        if (full) expect(pathGap(design, world, f, 0.002) ?? 1, `${name} at ${t}`).toBeLessThan(0);
      });
    }
  });
});

describe('sliding shin limits', () => {
  test('limits that just contain the travel do not change the motion', () => {
    const build = (slide: [number, number]) => buildGait({ ...slider, limits: { ...slider.limits, slide } }, world.stairs, params);
    const free = build([0.02, 1.5]);
    const used = times(60).flatMap((t) => free.pose(t).state.legs.map((j) => j.slide));
    const snug = build([Math.min(...used) - 0.001, Math.max(...used) + 0.001]);
    for (const t of times(60)) expect(dist(snug.pose(t).state.body.p, free.pose(t).state.body.p)).toBeLessThan(1e-9);
  });
});

describe('hub path', () => {
  const { run, rise } = world.stairs;
  const straight = { ...params, hub: freeHub(params.hub.length) };
  const make = (p: GaitParams) => buildGait(design, world.stairs, p);
  const hubAt = (p: GaitParams, t: number) => make(p).pose(t).state.body.p;

  test('has as many points as the wheel path, all within one step and evenly spaced', () => {
    const more = withPathPoints(params, world.stairs, 5, 9);
    for (const p of [params, more]) {
      expect(p.hub).toHaveLength(p.air.length + p.ground.length);
      hubTimes(p).forEach((t, k) => expect(t).toBeCloseTo(k / p.hub.length, 12));
    }
  });

  test('with no points fixed and balancing off, the hub moves in a straight line at constant speed', () => {
    const g = make({ ...straight, balance: false });
    const start = g.pose(0).state.body.p;
    for (const t of times(30)) expect(dist(g.pose(t).state.body.p, [start[0] + t * run, start[1], start[2] + t * rise])).toBeLessThan(1e-9);
  });

  test('with balancing off the hub passes through every fixed point, whatever the centre of mass does', () => {
    const p = { ...structuredClone(params), balance: false };
    p.hub[2] = [0.1, 0.05, -0.03];
    hubTimes(p).forEach((t, k) => {
      const [x, y, z] = p.hub[k] as Vec3;
      const want: Vec3 = [treadCentre(world.stairs, 0) + (p.hubX + t + x) * run, p.hubY + y, p.hubZ + t * rise + z];
      expect(dist(hubAt(p, t), want)).toBeLessThan(1e-9);
    });
    expect(make(p).balanceShift()).toBe(0);
  });

  test('balancing only ever shifts the hub level, without jumps', () => {
    const g = make(straight);
    let before: Vec3 | null = null;
    for (const t of times(1000)) {
      const [hub, path] = [g.pose(t).state.body.p, g.hubPath(t)];
      expect(hub[2]).toBeCloseTo(path[2], 12);
      const shift: Vec3 = [hub[0] - path[0], hub[1] - path[1], 0];
      if (before) expect(dist(shift, before), `${t}`).toBeLessThan(0.003);
      before = shift;
    }
  });

  test('changing the number of points keeps the shape closely', () => {
    const more = make(withPathPoints(params, world.stairs, 7, 11));
    for (const t of times(30)) expect(dist(gait.hubPath(t), more.hubPath(t))).toBeLessThan(0.02);
  });
});
