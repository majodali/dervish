import { beforeAll, describe, expect, test } from 'vitest';
import { balance, balancedBody } from '../src/core/balance';
import { footPose, legPoints, solvePose, type RobotState } from '../src/core/kinematics';
import { DEG, IDENTITY, dist, rotFromYpr, rotWithY, rotate, toQuat, wrap, type Rot, type Vec3 } from '../src/core/math';
import { applyMove } from '../src/core/motion';
import { capsuleBetween, type Solid } from '../src/core/parts';
import { buildStairs, defaultStairs, endlessStairs, heightAt, treadCentre } from '../src/core/stairs';
import { contact, initCollision, lowerBound, makeWorld, validate } from '../src/core/validate';
import { POSES, benchDesign, makePose } from './poses';

const design = benchDesign();
const world = makeWorld(defaultStairs());
const { rise, run, nosing } = world.stairs;
const preset = (name: (typeof POSES)[number]): RobotState => {
  const s = makePose(design, world.stairs, name);
  if (!s) throw new Error(`${name} is unreachable`);
  return s;
};
const problems = (s: RobotState, d = design) => validate(d, world, s).violations.map((v) => v.message);

beforeAll(initCollision);

describe('math', () => {
  test('quaternions agree with rotation matrices in every branch', () => {
    const rots: Rot[] = [
      IDENTITY, rotFromYpr(0.4, 0.3, -0.2), rotFromYpr(3.1, 0, 0), rotFromYpr(0, 0, 3.1), rotFromYpr(0, 3.1, 0),
      rotWithY([0, 0, -1]), rotWithY([1, 2, 3]),
    ];
    const v: Vec3 = [0.3, -0.5, 0.8];
    for (const r of rots) {
      const q = toQuat(r);
      // v' = v + 2w(q x v) + 2 q x (q x v)
      const c = (a: Vec3, b: Vec3): Vec3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
      const u: Vec3 = [q.x, q.y, q.z];
      const uv = c(u, v);
      const uuv = c(u, uv);
      const viaQuat = v.map((x, i) => x + 2 * (q.w * uv[i] + uuv[i])) as Vec3;
      expect(dist(viaQuat, rotate(r, v))).toBeLessThan(1e-9);
    }
  });
});

describe('kinematics', () => {
  test('inverse then forward kinematics returns the requested wheel pose, with the body leaning', () => {
    const feet = [[0.35, 0.1, -0.4], [-0.2, 0.3, -0.5], [-0.1, -0.35, -0.2]].map((p, i) => ({
      point: p as Vec3, heading: 1.3 - i,
    }));
    const s = solvePose(design, { p: [0.02, 0.01, 0.05], yaw: 0.3, pitch: 0.12, roll: -0.2 }, feet)!;
    feet.forEach((f, i) => {
      const actual = footPose(design, s, i);
      expect(dist(actual.point, f.point)).toBeLessThan(1e-9);
      expect(wrap(actual.heading - f.heading)).toBeCloseTo(0, 9);
    });
  });

  test('links keep their lengths and the shin stays parallel to the hub axis', () => {
    const s = preset('Stairs: three wheels');
    s.body = { ...s.body, roll: 0.2 };
    const p = legPoints(design, s, 1);
    expect(dist(p.hip, p.knee)).toBeCloseTo(design.thigh, 9);
    expect(dist(p.knee, p.ankle)).toBeCloseTo(design.forearm, 9);
    expect(dist(p.ankle, p.axle)).toBeCloseTo(design.shin, 9);
    p.up.forEach((u, i) => expect(p.ankle[i] - p.axle[i]).toBeCloseTo(u * design.shin, 9));
  });

  test('an unreachable wheel is reported, not approximated', () => {
    const feet = [0, 1, 2].map(() => ({ point: [3, 0, 0] as Vec3, heading: 0 }));
    expect(solvePose(design, { p: [0, 0, 0.5], yaw: 0, pitch: 0, roll: 0 }, feet)).toBeNull();
  });
});

describe('collision queries', () => {
  const cube: Solid = { shape: { type: 'box', half: [0.5, 0.5, 0.5] }, frame: { p: [0, 0, 0], r: IDENTITY } };

  // Rapier works in single precision and reads about 0.1 mm long.
  test('match hand-calculated distances to 0.5 mm', () => {
    const a = capsuleBetween([-0.1, 0, 0.6], [0.1, 0, 0.6], 0.02);
    expect(contact(a, cube, 1)!.distance).toBeCloseTo(0.08, 3);
    const b = capsuleBetween([0, -0.1, 0.7], [0, 0.1, 0.7], 0.03);
    expect(contact(a, b, 1)!.distance).toBeCloseTo(0.05, 3);
  });

  test('the quick bound never exceeds the real distance', () => {
    let seed = 1;
    const random = (a: number, b: number) => {
      seed = (seed * 16807) % 2147483647;
      return a + ((b - a) * seed) / 2147483647;
    };
    const point = (): Vec3 => [random(-0.6, 0.6), random(-0.6, 0.6), random(-0.6, 0.6)];
    for (let i = 0; i < 3000; i++) {
      const a = capsuleBetween(point(), point(), random(0.01, 0.04));
      // Parallel capsules are a special case in the bound.
      const shift = point();
      const b = i % 5 === 0 ? { ...a, frame: { ...a.frame, p: a.frame.p.map((v, k) => v + shift[k]) as Vec3 } } : capsuleBetween(point(), point(), 0.02);
      const box: Solid = { shape: { type: 'box', half: [random(0.05, 0.3), random(0.05, 0.3), 0.02] }, frame: { p: point(), r: IDENTITY } };
      for (const other of [b, box]) {
        const bound = lowerBound(a, other);
        // Asking for everything within the bound must find nothing closer than it.
        const real = contact(a, other, 5)!.distance;
        expect(bound).toBeLessThanOrEqual(Math.max(real, 0) + 1e-6);
      }
    }
  });

  test('a cambered wheel touches exactly at its computed lowest point', () => {
    const s = preset('Flat floor');
    for (const roll of [0, 0.1, 0.25]) {
      const leaning: RobotState = { ...s, body: { ...s.body, roll } };
      const { axle, axleDir, foot } = legPoints(design, leaning, 0);
      const wheel: Solid = {
        shape: { type: 'wheel', radius: design.wheelRadius, width: design.wheelWidth },
        frame: { p: axle, r: rotWithY(axleDir) },
      };
      const floor: Solid = { shape: cube.shape, frame: { p: [axle[0], axle[1], foot.point[2] - 0.5], r: IDENTITY } };
      expect(Math.abs(contact(wheel, floor, 0.1)!.distance)).toBeLessThan(3e-4);
    }
  });
});

describe('stairs', () => {
  test('heights account for nosing, landing and the open side', () => {
    expect(heightAt(world.stairs, -nosing - 0.001, 0)).toBe(0);
    expect(heightAt(world.stairs, -nosing + 0.001, 0)).toBeCloseTo(rise);
    expect(heightAt(world.stairs, treadCentre(world.stairs, 4), 0)).toBeCloseTo(4 * rise);
    expect(heightAt(world.stairs, 2.5, 0)).toBeCloseTo(7 * rise);
    expect(heightAt(world.stairs, 0.5, -0.6)).toBe(0);
  });
});

describe('presets', () => {
  test.each(POSES)('%s is possible and supported', (name) => {
    const s = preset(name);
    const r = validate(design, world, s);
    expect(problems(s)).toEqual([]);
    const two = name.includes('two-wheel');
    expect(r.wheels.filter((w) => w.planted)).toHaveLength(two ? 2 : 3);
    expect(r.balance.support).toBe(two ? 'balanced' : 'stable');
  });
});

describe('validation catches impossible poses', () => {
  test('wheel sunk into a tread', () => {
    const s = preset('Flat floor');
    s.body = { ...s.body, p: [s.body.p[0], 0, s.body.p[2] - 0.01] };
    const hit = validate(design, world, s).violations.find((v) => v.message === 'leg A wheel hits floor');
    expect(hit?.depth).toBeCloseTo(0.01, 3);
  });

  test('legs passing through each other', () => {
    const s = preset('Flat floor');
    const wide = { ...design, limits: { ...design.limits, yaw: [-3, 3] as [number, number] } };
    s.legs = s.legs.map((j, i) => ({ ...j, hip: 0, knee: 0, yaw: [80 * DEG, -80 * DEG, 0][i] }));
    expect(problems(s, wide).some((m) => /leg A .* hits leg B/.test(m))).toBe(true);
  });

  test('joint past its limit', () => {
    const s = preset('Flat floor');
    s.legs[1] = { ...s.legs[1], yaw: 90 * DEG };
    expect(problems(s)).toContain('Leg B yaw at 90° (limit 80°)');
  });

  test('a wheel hanging off the edge of a step is not planted', () => {
    const s = preset('Stairs: three wheels');
    const feet = s.legs.map((_, i) => footPose(design, s, i));
    feet[0].point[0] = 3 * run - nosing - 0.005; // lowest point just past the nosing of step 4
    const wheel = validate(design, world, solvePose(design, s.body, feet, s.legs)!).wheels[0];
    expect(wheel.planted).toBe(false);
    expect(wheel.gap).toBeCloseTo(rise, 6);
  });
});

describe('moves', () => {
  test('a wheel stops at the riser instead of passing through it', () => {
    const s = preset('Stairs: three wheels');
    const from = footPose(design, s, 0);
    const target = { ...from, point: [from.point[0] + 0.2, from.point[1], from.point[2]] as Vec3 };
    const r = applyMove(design, world, s, { type: 'foot', leg: 0, foot: target });
    expect(r.blocked).toMatch(/leg A .*step 5/);
    expect(problems(r.state)).toEqual([]);
    expect(validate(design, world, r.state).closest!.distance).toBeLessThan(0.001);
  });

  test('a wheel lowered too far lands on the tread and can then roll along it', () => {
    const s = preset('Stairs: two-wheel balance');
    const from = footPose(design, s, 2);
    const down = { ...from, point: [from.point[0], from.point[1], from.point[2] - 0.2] as Vec3 };
    const landed = applyMove(design, world, s, { type: 'foot', leg: 2, foot: down });
    expect(landed.blocked).toBe('leg C wheel hits step 4');
    expect(validate(design, world, landed.state).wheels[2].planted).toBe(true);

    const at = footPose(design, landed.state, 2);
    const along = { ...at, point: [at.point[0], at.point[1] - 0.05, at.point[2]] as Vec3 };
    const rolled = applyMove(design, world, landed.state, { type: 'foot', leg: 2, foot: along });
    expect(rolled.blocked).toBeNull();
    expect(dist(footPose(design, rolled.state, 2).point, along.point)).toBeLessThan(1e-6);
  });

  test('moving the body with wheels held leaves every wheel in place', () => {
    const s = preset('Flat floor');
    const body = { ...s.body, p: [s.body.p[0] + 0.02, s.body.p[1], s.body.p[2] + 0.01] as Vec3, yaw: s.body.yaw + 0.1, roll: 0.05 };
    const r = applyMove(design, world, s, { type: 'body', body, hold: true });
    expect(r.blocked).toBeNull();
    s.legs.forEach((_, i) => expect(dist(footPose(design, r.state, i).point, footPose(design, s, i).point)).toBeLessThan(1e-9));
  });

  test('joints stop at their limits', () => {
    const r = applyMove(design, world, preset('Flat floor'), { type: 'joint', leg: 0, joint: 'yaw', value: 2 });
    expect(r.blocked).toMatch(/Leg A yaw/);
    expect(r.state.legs[0].yaw / DEG).toBeCloseTo(80, 1);
  });

  test('a long move split into step budgets ends in the same place', () => {
    const s = preset('Flat floor');
    const body = { ...s.body, p: [s.body.p[0] - 0.3, 0, s.body.p[2]] as Vec3 };
    const move = { type: 'body', body, hold: false } as const;
    let r = applyMove(design, world, s, move, { maxSteps: 10 });
    expect(r.done).toBe(false);
    while (!r.done) r = applyMove(design, world, r.state, move, { maxSteps: 10 });
    expect(dist(r.state.body.p, body.p)).toBeLessThan(1e-9);
  });
});

describe('balance', () => {
  const tri: Vec3[] = [[0, 0, 0], [1, 0, 0], [0, 1, 0]];
  test('classifies support', () => {
    expect(balance([0.2, 0.2, 1], tri)).toMatchObject({ support: 'stable', offset: 0.2 });
    expect(balance([-0.1, 0.5, 1], tri)).toMatchObject({ support: 'tipping', offset: 0.1 });
    expect(balance([0.5, 0.001, 1], tri.slice(0, 2)).support).toBe('balanced');
    expect(balance([0, 0, 1], []).support).toBe('airborne');
  });

  test('three wheels in a straight line give no support triangle', () => {
    expect(balance([0.5, 0.1, 1], [[0, 0, 0], [0.5, 0, 0.2], [1, 0, 0.4]]).support).toBe('tipping');
  });

  test('balancing recentres a shifted body', () => {
    const s = preset('Stairs: three wheels');
    const shifted = applyMove(design, world, s, {
      type: 'body', hold: true, body: { ...s.body, p: [s.body.p[0] + 0.03, s.body.p[1] - 0.03, s.body.p[2]] },
    }).state;
    expect(dist(balancedBody(design, shifted, [0, 1, 2])!.p, s.body.p)).toBeLessThan(1e-3);
  });
});

describe('endless stairs', () => {
  test('look the same from any step, and include the real ones', () => {
    const spec = { ...defaultStairs(), railLeft: false };
    const corners = (list: ReturnType<typeof buildStairs>) => list.filter((o) => o.kind === 'tread' && o.shape.type === 'box').map((o) => {
      const { half } = o.shape as { half: Vec3 };
      return [o.frame.p[0] - half[0], o.frame.p[2] + half[2]]; // front edge of the top
    });
    const endless = corners(endlessStairs(spec, 10));
    expect(endless).toHaveLength(spec.risers + 20);
    endless.slice(1).forEach(([x, z], i) => {
      expect(x - endless[i][0]).toBeCloseTo(spec.run, 9);
      expect(z - endless[i][1]).toBeCloseTo(spec.rise, 9);
    });
    corners(buildStairs(spec)).forEach(([x, z], i) => {
      expect(endless[i + 10][0]).toBeCloseTo(x, 9);
      expect(endless[i + 10][1]).toBeCloseTo(z, 9);
    });
  });
});
