import { readFileSync } from 'node:fs';
import { topEdge } from '../src/core/course';
import { COURSES } from '../src/core/courses';
import { PlanDriver } from '../src/core/driver';
import { defaultSettings } from '../src/core/motors';
import { makePlan } from '../src/core/plan';
import { RobotSim } from '../src/core/robot-sim';
import { defaultStairs } from '../src/core/stairs';
import { initCollision, validate } from '../src/core/validate';
await initCollision();
const set = JSON.parse(readFileSync(process.argv[2], 'utf8')), s = defaultSettings();
const stairs = { ...defaultStairs(), wallRight: true, risers: 4 }, course: any = { stairs, boxes: [], path: [[-1.6, 0], [topEdge(stairs) + 1.6, 0]] };
const plan = makePlan(course, set);
const g = plan.poses.filter((p) => p.gap !== null).sort((a, b) => a.gap! - b.gap!)[0];
console.log(process.argv[2].split('/').pop(), 'tightest planned gap', (g.gap! * 1000).toFixed(1), 'mm at s', g.s.toFixed(2), (({ closest: c }) => c && `${c.a} to ${c.b}`)(validate(set.design, (new RobotSim(set.design, course, g.state, s.motors) as any).world, g.state)));
const pushes = [0.3, 1.7, 2.1];
for (const scale of [1, 0.8, 0.6]) {
  const dr = new PlanDriver(set.design, s, plan), sim: any = new RobotSim(set.design, course, plan.poses[0].state, s.motors); const todo = [...pushes]; const hit: Record<string, number[]> = {};
  for (let i = 0; i < 120 * 60 && !dr.finished; i++) {
    if (todo.length && dr.s >= todo[0]) { todo.shift(); sim.push([0.02, -0.02, 0.04].map((v) => v * scale)); }
    sim.step(dr.act(sim.senses(), 1 / 120), 1 / 120);
    for (const v of validate(set.design, sim.world, sim.state).violations) { const h = hit[v.message] ??= [0, 0, 0]; h[0] = Math.max(h[0], v.depth ?? 0); h[1] = dr.s; h[2]++; }
  }
  console.log('  push x', scale, dr.finished ? 'arrived' : 'stuck', Object.entries(hit).map(([k, [d, at, n]]) => `${k} ${(d * 1000).toFixed(1)} mm at s ${at.toFixed(2)}, ${n} steps`).join('; ') || 'no contact');
}
const { poses, stepping } = makePlan(COURSES['Around the house'] as never, set);
let most = [0, 0]; for (let i = 1; i < poses.length; i++) { const j = Math.hypot(...poses[i].state.body.p.map((v, k) => v - poses[i - 1].state.body.p[k])); if (j > most[0]) most = [j, poses[i].s]; }
console.log('  house: biggest hub move', (most[0] * 1000).toFixed(2), 'mm at s', most[1].toFixed(2), 'stepping', stepping.map((x) => x.map((v) => v.toFixed(1)).join('-')).join(', '));
