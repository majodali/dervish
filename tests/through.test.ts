import { beforeAll, describe, expect, it } from 'vitest';
import { makePlan, planOnce } from '../src/core/plan';
import { COURSES } from '../src/core/courses';
import deep from '../research/results/deep/tuning/rolling_1.json';
import { reference } from '../src/core/reference';
import { strides } from '../src/core/stride-set';
import type { ThroughParams } from '../src/core/strides';
import through from '../src/core/through.json';
import { LANES } from '../src/core/yard';
import { initCollision } from '../src/core/validate';

beforeAll(async () => { await initCollision(); });

const set = { ...strides, through: through as ThroughParams };
const lane = (name: string) => LANES.findIndex((l) => l.name === name);

describe('stepping through', () => {
  const course = LANES[lane('Up and off 150 mm')].course;
  const box = course.boxes[0];
  const plan = () => makePlan(course, set);

  it('plans a platform cleanly, without pirouetting', () => {
    const p = plan();
    expect(p.problems).toEqual([]);
    expect(p.poses.filter((q) => q.problems.length)).toEqual([]);
    // One crossing: up, along the top and down again, rather than two pirouettes.
    expect(p.stepping.length).toBe(1);
  });

  it('keeps at least two wheels down, and lifts each wheel once onto the box and once off it', () => {
    const p = plan();
    expect(Math.min(...p.poses.map((q) => q.feet.filter((f) => f.planted).length))).toBeGreaterThanOrEqual(2);
    for (let leg = 0; leg < 3; leg++) {
      let lifts = 0;
      p.poses.forEach((q, i) => { if (i && p.poses[i - 1].feet[leg].planted && !q.feet[leg].planted) lifts++; });
      expect(lifts).toBe(2);
    }
  });

  it('brings the wheels to each edge one at a time', () => {
    const p = plan();
    const lifts: number[] = [];
    p.poses.forEach((q, i) => q.feet.forEach((f, leg) => { if (i && p.poses[i - 1].feet[leg].planted && !f.planted) lifts.push(q.time); }));
    lifts.sort((a, b) => a - b);
    const gaps = lifts.slice(1).map((t, i) => t - lifts[i]);
    expect(Math.min(...gaps)).toBeGreaterThan(0.3);
  });

  it('never stands a wheel on the edge of the box', () => {
    const p = plan();
    const [c, s] = [Math.cos(box.yaw), Math.sin(box.yaw)];
    for (const q of p.poses) for (const f of q.feet) {
      if (!f.planted) continue;
      const along = (f.point[0] - box.x) * c + (f.point[1] - box.y) * s;
      expect(Math.abs(Math.abs(along) - box.depth / 2)).toBeGreaterThan(strides.design.wheelRadius);
    }
  });

  it('says a wheel standing on the box is down, not lifted, in the reference', () => {
    const p = plan();
    const r = reference(p, 0, p.poses[p.poses.length - 1].time);
    const onTop = r.frames.filter((f) => f.planted.some((down, leg) => down && f.lift[leg] === 0) && f.p[2] > 0);
    expect(onTop.length).toBeGreaterThan(0);
    for (const f of r.frames) f.lift.forEach((v, leg) => { if (f.planted[leg]) expect(v).toBe(0); else expect(v).toBeGreaterThanOrEqual(0); });
    // Over the edge, a lifted wheel is well clear of where it left and where it lands.
    expect(Math.max(...r.frames.flatMap((f) => f.lift))).toBeGreaterThan(0.01);
  });

  it('still pirouettes without it', () => {
    const p = makePlan(course, strides);
    expect(p.stepping.length).toBe(2);
  });
});

describe('stairs', () => {
  const flight = (run: number) => {
    const stairs = { ...COURSES['Up the stairs'].stairs, run, risers: 3 };
    return { stairs, boxes: [], path: [[-2, 0], [2 * run + 2, 0]] as [number, number][] };
  };

  it('stepping through deep stairs keeps two wheels down: a wheel waits at its edge until the one in the air has landed', () => {
    const p = planOnce(flight(0.6), { ...strides, deep: deep as ThroughParams, throughStairs: true });
    expect(p.problems).toEqual([]);
    expect(p.manoeuvres).toEqual(['stepping through']);
    expect(Math.min(...p.poses.map((q) => q.feet.filter((f) => f.planted).length))).toBeGreaterThanOrEqual(2);
  });

  it('keeps the quicker way up stairs that works, and pirouettes up ordinary ones', () => {
    const set = { ...strides, deep: deep as ThroughParams };
    const usual = makePlan(flight(0.254), set);
    expect(usual.manoeuvres).toEqual(['pirouette']);
    const course = flight(1.0);
    const time = (p: ReturnType<typeof makePlan>) => (p.problems.length ? Infinity : p.poses[p.poses.length - 1].time);
    const both = [planOnce(course, { ...set, throughStairs: false }), planOnce(course, { ...set, throughStairs: true })].map(time);
    expect(time(makePlan(course, set))).toBe(Math.min(...both));
  }, 60000);
});
