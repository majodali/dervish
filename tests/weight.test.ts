import { beforeAll, describe, expect, it, vi } from 'vitest';
import { centreOfMass } from '../src/core/balance';
import { gains } from '../src/core/balancer';
import { COURSES } from '../src/core/courses';
import { loadsAt, pointMasses, toppling, weight } from '../src/core/dynamics';
import { defaultSettings } from '../src/core/motors';
import { shiftsFor } from '../src/core/momentum';
import { PlanDriver } from '../src/core/driver';
import { PhysicsSim } from '../src/core/physics-sim';
import { makePlan, planAt, rollingLegs } from '../src/core/plan';
import type { RobotState } from '../src/core/kinematics';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';

beforeAll(initCollision);

const d = strides.design;
/** Standing on the floor, away from everything, at `x`. */
const standing = (x = -2, y = 0): RobotState => {
  const legs = rollingLegs(d);
  return { body: { p: [x, y, d.wheelRadius + legs[0].slide], yaw: 0.4, pitch: 0, roll: 0 }, legs };
};
const still = [standing(), standing(), standing()];

describe('weight and momentum', () => {
  it('point masses weigh and balance the same as the robot', () => {
    const masses = pointMasses(d, standing());
    const total = masses.reduce((sum, q) => sum + q.m, 0);
    expect(total * 9.81).toBeCloseTo(weight(d), 6);
    const com = centreOfMass(d, standing());
    [0, 1, 2].forEach((i) => expect(masses.reduce((sum, q) => sum + q.m * q.p[i], 0) / total).toBeCloseTo(com[i], 6));
  });

  it('shares the weight equally when standing evenly, with no effort from the level arms', () => {
    const { legs, off } = loadsAt(d, still, [0.1, 0.1], [0, 1, 2]);
    expect(off).toBe(0);
    for (const leg of legs) {
      expect(leg.ground[2]).toBeCloseTo(weight(d) / 3, 2);
      expect(Math.abs(leg.yaw)).toBeLessThan(0.01);
      expect(Math.abs(leg.elbow)).toBeLessThan(0.01);
      expect(leg.slide).toBeCloseTo(weight(d) / 3 - (d.mass.shin + d.mass.wheel) * 9.81, 2);
    }
  });

  it('needs the ground to push behind it when it speeds up', () => {
    const [a, dt] = [1, 0.1];
    const moving = [-dt, 0, dt].map((t) => standing(-2 + (a * t * t) / 2));
    const { body } = moving[1];
    const at = (states: RobotState[]) => toppling(d, states, [dt, dt], [0, 1]);
    const [rest, fast] = [at(still), at(moving)];
    // Pushed back by height * acceleration / gravity.
    const height = centreOfMass(d, moving[1])[2];
    expect(body.p[0]).toBeCloseTo(-2);
    expect(fast.by - rest.by).toBeCloseTo((-height * a / 9.81) * fast.to[0], 3);
  });

  it('finds shifts that cancel an imbalance, momentum of the shift included', () => {
    const n = 60;
    const times = Array.from({ length: n }, (_, i) => i * 0.03);
    const off = times.map((_, i) => (i > 20 && i < 40 ? { by: 0.02, n: [1, 0] as [number, number] } : null));
    const shifts = shiftsFor(off, times, times.map(() => 0.6));
    for (let i = 22; i < 39; i++) {
      const bend = (shifts[i + 1][0] - 2 * shifts[i][0] + shifts[i - 1][0]) / 0.03 ** 2;
      expect(0.77 * (shifts[i][0] - (0.6 / 9.81) * bend)).toBeCloseTo(-0.02, 3);
    }
    expect(Math.hypot(...shifts[0])).toBeLessThan(1e-4);
  });
});

describe('balancing on two wheels', () => {
  it('comes back upright, and to its place, however the mass is spread', () => {
    for (let spread = 0.4; spread < 2; spread += 0.05) {
      const K = gains(spread);
      let [lean, rate, astray, speed, asked] = [0.03, 0, 0.02, 0, 0];
      for (let i = 0; i < 120 * 6; i++) {
        const push = -(K[0] * lean + K[1] * rate + K[2] * astray + K[3] * speed + K[4] * asked);
        const faster = (asked - speed) / 0.025;
        lean += rate / 120;
        rate += ((9.81 * lean - faster) / spread) / 120;
        astray += speed / 120;
        speed += faster / 120;
        asked += push / 120;
      }
      expect(Math.abs(lean), `lean, spread ${spread}`).toBeLessThan(1e-3);
      expect(Math.abs(astray), `place, spread ${spread}`).toBeLessThan(5e-3);
    }
  });
});

describe('gains kept for later', () => {
  it('do not depend on what was asked for before', async () => {
    const fresh = async (asked: number[]) => {
      vi.resetModules();
      const { gains: g } = await import('../src/core/balancer');
      return asked.map(g)[asked.length - 1];
    };
    expect(await fresh([0.604, 0.6])).toEqual(await fresh([0.6]));
    expect(await fresh([0.596, 0.604])).toEqual(await fresh([0.604]));
  });
});

describe('landing on a step', () => {
  const plan = () => makePlan(COURSES['Up the stairs'] as never, strides);

  it('brings every wheel down at a slope, without skimming', () => {
    const { poses } = plan();
    let landings = 0;
    for (const leg of [0, 1, 2]) poses.forEach(({ feet }, i) => {
      if (!i || !feet[leg].planted || poses[i - 1].feet[leg].planted) return;
      landings++;
      const [x, y, z] = feet[leg].point;
      for (let j = i - 1; !poses[j].feet[leg].planted; j--) {
        const [a, b, c] = poses[j].feet[leg].point;
        const left = Math.hypot(a - x, b - y);
        if (left > 0.06) break;
        if (left > 0.02) expect(c - z, `leg ${leg}, ${(left * 1000).toFixed(0)} mm before landing at ${poses[i].s.toFixed(2)} m`).toBeGreaterThan(0.006);
      }
    });
    expect(landings).toBeGreaterThan(6);
  });

  it('waits when a wheel that has landed bounces off again', () => {
    const p = plan();
    const driver = new PlanDriver(d, defaultSettings(), p, true);
    /** Follows the plan perfectly, but for what the wheels feel. */
    const follow = (touches: (leg: number) => boolean, lift = 0) => {
      const { state, feet } = planAt(p, driver.s);
      const legs = state.legs.map((j, leg) => (touches(leg) ? j : { ...j, slide: j.slide - lift }));
      driver.act({ body: state.body, legs, touching: feet.map((f, leg) => f.planted && touches(leg)), velocity: [0, 0, 0], tipping: [0, 0] }, 1 / 120);
    };
    let was = planAt(p, 0).feet;
    let landed = -1;
    for (let i = 0; i < 120 * 30 && landed < 0; i++) {
      follow(() => true);
      const { feet } = planAt(p, driver.s);
      landed = feet.findIndex((f, leg) => f.planted && !was[leg].planted);
      was = feet;
    }
    expect(landed).toBeGreaterThanOrEqual(0);
    for (let i = 0; i < 3; i++) follow(() => true);
    expect(driver.speed).toBeGreaterThan(0.05);
    // Going light without leaving the ground is no reason to stop.
    for (let i = 0; i < 12; i++) follow((leg) => leg !== landed);
    expect(driver.speed).toBeGreaterThan(0.05);
    for (let i = 0; i < 24; i++) follow((leg) => leg !== landed, 0.01);
    expect(driver.speed).toBe(0);
    for (let i = 0; i < 24; i++) follow(() => true);
    expect(driver.speed).toBeGreaterThan(0.05);
  });

  it("doesn't slow for a wheel pointing the wrong way if it is about to lift", () => {
    const p = plan();
    const at = p.poses.findIndex((q, i) => i > 0 && q.feet.some((f, leg) => !f.planted && p.poses[i - 1].feet[leg].planted));
    const lifting = p.poses[at].feet.findIndex((f) => !f.planted);
    const from = p.poses.find((q) => q.time > p.poses[at].time - 0.25)!.s;
    /** The speed just before the first wheel lifts, with the wheel of this leg turned half a radian too far. */
    const speedWith = (wrong: number) => {
      const driver = new PlanDriver(d, defaultSettings(), p, true);
      const follow = (turned: number) => {
        const { state, feet } = planAt(p, driver.s);
        const legs = state.legs.map((j, leg) => (leg === turned ? { ...j, steer: j.steer + 0.5 } : j));
        driver.act({ body: state.body, legs, touching: feet.map((f) => f.planted), velocity: [0, 0, 0], tipping: [0, 0] }, 1 / 120);
      };
      for (let i = 0; i < 120 * 30 && driver.s < from; i++) follow(-1);
      expect(driver.s).toBeGreaterThanOrEqual(from);
      for (let i = 0; i < 10; i++) follow(wrong);
      return driver.speed;
    };
    const right = speedWith(-1);
    expect(speedWith(lifting)).toBeCloseTo(right, 3);
    expect(speedWith((lifting + 1) % 3)).toBeLessThan(0.8 * right);
  });
});

describe('the robot with weight', () => {
  const none = { yaw: 0, elbow: 0, slide: 0, steer: 0, drive: 0, load: true, effort: { yaw: 0, elbow: 0, slide: 0, drive: 0 } };

  it('stands still under its own weight', () => {
    const sim = new PhysicsSim(d, COURSES['Up the stairs'] as never, standing(), defaultSettings().motors);
    for (let i = 0; i < 90; i++) sim.step([none, none, none], 1 / 120);
    for (const n of sim.pressing) expect(n).toBeCloseTo(weight(d) / 3, 0);
    expect(Math.hypot(...sim.state.body.p.map((v, i) => v - standing().body.p[i]))).toBeLessThan(0.004);
    expect(sim.fallen).toBe(false);
    sim.free();
  });

  it('turns its joints as told, and shoves move it', () => {
    const sim = new PhysicsSim(d, COURSES['Up the stairs'] as never, standing(), defaultSettings().motors);
    const turn = { ...none, yaw: 0.5 };
    for (let i = 0; i < 60; i++) sim.step([turn, turn, turn], 1 / 120);
    expect(sim.state.legs[0].yaw - standing().legs[0].yaw).toBeCloseTo(0.25, 1);
    // All the arms swinging one way turn the body the other.
    expect(sim.state.body.yaw).toBeLessThan(0.3);
    sim.push([0.3, 0, 0]);
    let fastest = 0;
    for (let i = 0; i < 24; i++) {
      sim.step([none, none, none], 1 / 120);
      fastest = Math.max(fastest, sim.velocity[0]);
    }
    expect(fastest).toBeGreaterThan(0.05);
    sim.free();
  });

  // Going up is not dependable yet, so there is no test for it.
  it('drives itself down the stairs without falling', { timeout: 120_000 }, () => {
    const settings = defaultSettings();
    const course = COURSES['Down the stairs'] as never;
    const plan = makePlan(course, strides);
    const driver = new PlanDriver(d, settings, plan, true);
    const sim = new PhysicsSim(d, course, plan.poses[0].state, settings.motors);
    for (let i = 0; i < 120 * 40 && !driver.finished && !sim.fallen; i++) sim.step(driver.act(sim.senses(), 1 / 120), 1 / 120);
    expect(sim.fallen).toBe(false);
    expect(driver.finished).toBe(true);
    const end = plan.poses[plan.poses.length - 1].state.body.p;
    expect(Math.hypot(sim.state.body.p[0] - end[0], sim.state.body.p[1] - end[1])).toBeLessThan(0.05);
    sim.free();
  });
});
