/**
 * Writes the planner's crossings of single obstacles and flights, evenly spaced along the path, for research/steady.py to start from.
 *   node steady-cases.mjs out.json
 */
import { writeFileSync } from 'node:fs';
import { topEdge, type Box } from '../src/core/course';
import { floorWith } from '../src/core/exercises';
import { makePlan, planAt } from '../src/core/plan';
import { strides } from '../src/core/stride-set';
import type { ThroughParams } from '../src/core/strides';
import through from '../src/core/through.json';
import { initCollision } from '../src/core/validate';

await initCollision();
const STEP = 0.006, MORE = 0.25;
const d = strides.design, bare = floorWith([]).stairs, out: unknown[] = [];
/** `solids`: what rises above the floor, each from one x to another, and its top. */
function add(name: string, kind: string, course: Parameters<typeof makePlan>[0], solids: [number, number, number][], step = false) {
  const plan = makePlan(course, step ? { ...strides, through: through as ThroughParams } : strides);
  const bad = plan.poses.filter((p) => p.problems.length).length;
  if (plan.problems.length || !plan.stepping.length) { console.log(name, 'not planned:', plan.problems.join('; ')); return; }
  const a = Math.max(0, plan.stepping[0][0] - MORE), b = Math.min(plan.length, plan.stepping[plan.stepping.length - 1][1] + MORE);
  const at = Array.from({ length: Math.round((b - a) / STEP) + 1 }, (_, i) => planAt(plan, a + i * STEP));
  out.push({ name, kind, course, solids, seconds: at[at.length - 1].time - at[0].time, time: at.map((p) => p.time), hub: at.map((p) => p.state.body.p), yaw: at.map((p) => p.state.body.yaw),
    joints: at.map((p) => p.state.legs.map((l) => [l.yaw, l.elbow, l.slide])), heading: at.map((p) => p.feet.map((f) => f.heading)), feet: at.map((p) => p.feet.map((f) => f.point)), planted: at.map((p) => p.feet.map((f) => f.planted)) });
  console.log(name, `${at.length} samples, ${(at[at.length - 1].time - at[0].time).toFixed(1)} s, ${bad} bad poses`);
}
const box = (x: number, depth: number, height: number): Box => ({ x, y: 0, depth, width: 3, height, yaw: 0 });
for (const step of [false, true]) {
  const how = step ? 'through' : 'pirouette';
  add(`floor, ${how}`, how, { ...floorWith([box(-3, 0.06, 0.001)]), path: [[-5, 0], [-1, 0]] }, [], step);
  for (const h of [0.05, 0.1, 0.15]) add(`bar ${h * 1000} mm, ${how}`, how, { ...floorWith([box(-3, 0.06, h)]), path: [[-5, 0], [-1, 0]] }, [[-3.03, -2.97, h]], step);
}
for (const h of [0.1, 0.19]) add(`platform ${h * 1000} mm, through`, 'through', { ...floorWith([box(-3, 1.4, h)]), path: [[-5.5, 0], [-0.6, 0]] }, [[-3.7, -2.3, h]], true);
const flight = (risers: number, run: number, rise: number) => {
  const s = { ...bare, risers, run, rise, width: 3 };
  add(`${risers} riser${risers > 1 ? 's' : ''} ${Math.round(rise * 1000)} by ${Math.round(run * 1000)} mm`, 'stairs', { stairs: s, boxes: [], path: [[-2.2, 0], [topEdge(s) + 2.2, 0]] },
    Array.from({ length: risers }, (_, k): [number, number, number] => [k * run - s.nosing, 99, (k + 1) * rise]));
};
for (const rise of [0.1, 0.19]) flight(1, 0.28, rise);
for (const rise of [0.1, 0.19]) flight(2, 0.28, rise);
for (const [rise, run] of [[0.1, 0.254], [0.15, 0.254], [0.19685, 0.254], [0.19685, 0.229], [0.19685, 0.28], [0.15, 0.305], [0.15, 0.33], [0.15, 0.6]]) flight(4, run, rise);
const { hipRadius, thigh, forearm, wheelRadius, wheelWidth, hubRadius, hubHeight, mass, limits } = d;
writeFileSync(process.argv[2], JSON.stringify({ design: { hipRadius, thigh, forearm, wheelRadius, wheelWidth, hubRadius, hubHeight, mass, limits }, cases: out }));
