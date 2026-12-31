import { beforeAll, describe, expect, it } from 'vitest';
import { LearnedFollower, follow, run, type Policy } from '../src/core/learned';
import { COURSES } from '../src/core/courses';
import { makePlan } from '../src/core/plan';
import { PIROUETTE, reference } from '../src/core/reference';
import { wrap } from '../src/core/math';
import { initCollision } from '../src/core/validate';
import type { Reference } from '../src/core/reference';
import { legPoints, type RobotState } from '../src/core/kinematics';
import { strides } from '../src/core/stride-set';
import { makeCourse } from '../src/core/course';
import { floorWith } from '../src/core/exercises';
import recorded from './fixtures/follower.json';

const d = strides.design;
const legs = [
  { yaw: -0.65, hip: 0, knee: 0, elbow: -1.32, slide: 0.49, steer: 3.19 },
  { yaw: -1.1, hip: 0, knee: 0, elbow: -2.22, slide: 0.71, steer: 3.25 },
  { yaw: 1.26, hip: 0, knee: 0, elbow: -2.23, slide: 0.71, steer: -0.72 },
];
const policy: Policy = {
  mean: [0, 0], std: [1, 2], layers: [{ w: [[1, -1], [0.5, 0.5]], b: [0, -1] }, { w: [[1, 1]], b: [0.25] }],
  activation: 'elu', scale: [0.1, 0.1, 0.1, 4, 0.5], hubScale: [0.3, 0.3, 0.5], liftedArms: 0.3, rate: 120,
};

describe('learned driver', () => {
  it('runs the network: scaled input, ELU between layers', () => {
    // Input (1, 2) scales to (1, 1); layer 1 gives (0, 0); ELU (0, 0); layer 2 gives 0.25.
    expect(run(policy, [1, 2])[0]).toBeCloseTo(0.25, 12);
  });

  it('moves a standing leg\'s arms so that its wheel stays where it rolls, as the hub moves', () => {
    const a = new Array(18).fill(0);
    a[5 * 1 + 4] = 1; // leg 1 rolls at 0.5 m/s
    a[15] = 0.5; // the hub goes ahead at 0.15 m/s
    a[17] = -0.4; // and turns at -0.2 rad/s
    const c = follow(d, policy, legs, 0, a);
    // Move the joints for a moment; in the hub's axes the axle must move as rolling, less the hub's own motion, does.
    const h = 1e-6;
    const at = (j: RobotState['legs']) => legPoints(d, { body: { p: [0, 0, 0], yaw: 0, pitch: 0, roll: 0 }, legs: j }, 1);
    const before = at(legs);
    const after = at(legs.map((j, k) => ({ ...j, yaw: j.yaw + c[k].yaw * h, elbow: j.elbow + c[k].elbow * h })));
    const v = [0, 1].map((i) => (after.axle[i] - before.axle[i]) / h);
    // Rolling is along axle x up; the hub's turning w carries a point at (px, py) along w x p = w (-py, px).
    const rolling = [before.axleDir[1], -before.axleDir[0]].map((x) => x * 0.5);
    const [px, py] = before.axle;
    const w = -0.2;
    expect(v[0]).toBeCloseTo(rolling[0] - 0.15 - w * -py, 5);
    expect(v[1]).toBeCloseTo(rolling[1] - 0 - w * px, 5);
    // The lifted leg's arms only do what they are told, and the drive is the rim speed.
    expect(c[0].yaw).toBe(0);
    expect(c[1].drive).toBeCloseTo(0.5, 12);
  });

  describe('following a plan', () => {
    let ref: Reference;
    beforeAll(async () => {
      await initCollision();
      ref = reference(makePlan(COURSES['Pirouette on the floor'] as never, strides), PIROUETTE[0], PIROUETTE[1]);
    });

    it('gives speeds that carry each joint to the next frame', () => {
      const dt = 1 / ref.rate;
      for (const k of [0, 250, 500, 750, 1000]) {
        const [now, next] = [ref.frames[k], ref.frames[k + 1]];
        now.joints.forEach((j, leg) => j.forEach((v, i) => {
          const to = next.joints[leg][i];
          expect(v + now.speeds[leg][i] * dt - (i === 3 ? v + wrap(to - v) : to)).toBeCloseTo(0, 9);
        }));
      }
      // Some wheel is in the air for some of it, and all are down at the ends.
      expect(ref.frames.some((f) => f.planted.filter(Boolean).length === 2)).toBe(true);
      expect(ref.frames[0].planted.every(Boolean) && ref.frames[ref.frames.length - 1].planted.every(Boolean)).toBe(true);
    });

    it('senses the ground around each wheel when its policy takes it', () => {
      const n = 69 + 27;
      const zero: Policy = { ...policy, mean: new Array(n).fill(0), std: new Array(n).fill(1), layers: [{ w: new Array(18).fill(0).map(() => new Array(n).fill(0)), b: new Array(18).fill(0) }] };
      const f = new LearnedFollower(d, zero, ref, (x) => (x > 100 ? 1 : 0.05));
      const start = ref.frames[0];
      const legs = start.joints.map(([yaw, elbow, slide, steer]) => ({ yaw, hip: 0, knee: 0, elbow, slide, steer }));
      const body = { p: start.p, yaw: start.yaw, pitch: 0, roll: 0 };
      const seen = f.observe({ body, legs, touching: [true, true, true], velocity: [0, 0, 0], tipping: [0, 0] });
      expect(seen.length).toBe(n);
      // Each wheel's bottom is where the plan has it; the ground everywhere near is 50 mm higher than the floor.
      const bottoms = [0, 1, 2].map((leg) => legPoints(d, { body, legs } as RobotState, leg).foot.point[2]);
      seen.slice(69).forEach((h, i) => expect(h).toBeCloseTo(Math.min(0.3, 0.05 - bottoms[Math.floor(i / 9)]), 9));
      expect(() => new LearnedFollower(d, zero, ref).observe({ body, legs, touching: [true, true, true], velocity: [0, 0, 0], tipping: [0, 0] })).toThrow();
    });

    it('asks for just the plan when the policy adds nothing', () => {
      const zero: Policy = { ...policy, mean: new Array(69).fill(0), std: new Array(69).fill(1), layers: [{ w: new Array(18).fill(0).map(() => new Array(69).fill(0)), b: new Array(18).fill(0) }] };
      const f = new LearnedFollower(d, zero, ref);
      const start = ref.frames[0];
      const legs = start.joints.map(([yaw, elbow, slide, steer]) => ({ yaw, hip: 0, knee: 0, elbow, slide, steer }));
      const c = f.act({ body: { p: start.p, yaw: start.yaw, pitch: 0, roll: 0 }, legs, touching: [true, true, true], velocity: [0, 0, 0], tipping: [0, 0] });
      c.forEach((leg, k) => {
        const s = start.speeds[k];
        expect([leg.yaw, leg.elbow, leg.slide, leg.steer, leg.drive]).toEqual(s);
        expect(leg.effort.slide).toBe(start.effort[k][2]);
      });
      expect(f.frame).toBe(1);
    });
  });

  // Written by training/fixture.py. A driver given other inputs here than it trained with would fail for no visible reason.
  it.each(recorded.map((r) => [r.stage, r] as const))('sees what it saw in training: %s', (_, r) => {
    const n = r.obs.length;
    const p: Policy = { ...policy, sees: 'ahead', mean: new Array(n).fill(0), std: new Array(n).fill(1) };
    const frames: Reference['frames'] = new Array(r.count);
    for (const [k, f] of Object.entries(r.frames)) frames[Number(k)] = f as unknown as Reference['frames'][number];
    const legs = r.joints.map(([yaw, elbow, slide, steer]) => ({ yaw, hip: 0, knee: 0, elbow, slide, steer }));
    const height = makeCourse(floorWith(r.boxes as never)).heightAt!;
    const see = (ground: (x: number, y: number) => number) => {
      const f = new LearnedFollower(d, p, { rate: r.rate, from: 0, frames } as unknown as Reference, ground, r.exit as never);
      f.frame = r.frame;
      // What it remembers: the last two body readings, which wheels touch, and its last actions.
      Object.assign(f, { history: [r.obs.slice(7, 14), r.obs.slice(14, 21)], actions: r.obs.slice(36, 54) });
      return f.observe({ body: r.body as never, legs, touching: r.obs.slice(33, 36).map(Boolean) as never, velocity: r.velocity as never, tipping: r.tipping as never, effort: r.effort as never });
    };
    // Training reads the ground from a grid, so within a cell of an edge it sees a height between the two levels.
    const near = (pick: (...h: number[]) => number) => (x: number, y: number) =>
      pick(...[-1, 0, 1].flatMap((i) => [-1, 0, 1].map((j) => height(x + i * r.groundStep, y + j * r.groundStep))));
    const [low, high] = [see(near(Math.min)), see(near(Math.max))];
    expect(low.length).toBe(n);
    const off = r.obs.map((v, i) => [i, v, low[i], high[i]]).filter(([, v, a, b]) => v < a - 2e-3 || v > b + 2e-3);
    expect(off).toEqual([]);
  });
});
