import { describe, expect, it } from 'vitest';
import { makeCourse, topEdge } from '../src/core/course';
import { footPose, legPoints } from '../src/core/kinematics';
import { shinSolids } from '../src/core/parts';
import { makePlan } from '../src/core/plan';
import { defaultStairs } from '../src/core/stairs';
import { strides } from '../src/core/stride-set';
import { initCollision, legRoom } from '../src/core/validate';

const d = strides.design;
await initCollision();

describe('room on stairs', () => {
  const stairs = { ...defaultStairs(), risers: 4, rise: 0.15, run: 0.244, width: 1.1, wallLeft: false };
  const course = { stairs, boxes: [], path: [[-2, 0], [topEdge(stairs) + 2, 0]] as [number, number][] };
  const poses = makePlan(course, strides).poses.filter((p) => p.feet.some((f) => !f.planted));

  it('keeps every leg away from handrails where the stairs are wide enough', () => {
    const world = makeCourse(course), rails = { ...world, obstacles: world.obstacles.filter((o) => o.kind === 'rail') };
    expect(Math.min(...poses.filter((_, i) => i % 3 === 0).flatMap((p) => legRoom(d, rails, p.state)))).toBeGreaterThan(0.025);
  });
});

describe('the telescoping shin', () => {
  const plan = makePlan({ stairs: defaultStairs(), boxes: [], path: [[-2, 0], [topEdge(defaultStairs()) + 2, 0]] }, strides);
  const long = plan.poses.reduce((a, b) => (b.state.legs[0].slide > a.state.legs[0].slide ? b : a)).state;

  // Simulations once carried the housing and the outer tube down with the wheel, where they hit steps and rails.
  it('leaves its housing and outer tube at the end of the arm however far it reaches', () => {
    const { ankle } = legPoints(d, long, 0), { arm, wheel } = shinSolids(d, long, 0);
    expect(arm[0].frame.p[2]).toBeCloseTo(ankle[2], 6);
    for (const s of arm) expect(s.frame.p[2] - (s.shape as { half: number }).half).toBeGreaterThan(ankle[2] - 0.2);
    for (const s of wheel) expect(s.frame.p[2] - (s.shape as { half: number }).half - footPose(d, long, 0).point[2]).toBeLessThan(0.15);
  });

  it('has no gap between its tubes when it is longest', () => {
    const { arm, wheel, between } = shinSolids(d, long, 0);
    const spans = [...arm.slice(1), ...between.map((b) => b.solid), ...wheel].map(({ frame, shape }) => [frame.p[2] - (shape as { half: number }).half, frame.p[2] + (shape as { half: number }).half]).sort((a, b) => b[1] - a[1]);
    for (let i = 1; i < spans.length; i++) expect(spans[i][1]).toBeGreaterThan(spans[i - 1][0]);
  });
});
