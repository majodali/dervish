// How hard and how fast each motor works over a whole clean drive.
import { readFileSync } from 'node:fs';
import { COURSES } from '../src/core/courses';
import { PlanDriver } from '../src/core/driver';
import { defaultSettings } from '../src/core/motors';
import { PhysicsSim } from '../src/core/physics-sim';
import { makePlan } from '../src/core/plan';
import { initCollision } from '../src/core/validate';
await initCollision();
const set = JSON.parse(readFileSync(process.env.SET!, 'utf8'));
const course: any = COURSES[process.argv[2] as never];
const plan = makePlan(course, set); const s = defaultSettings();
const dr = new PlanDriver(set.design, s, plan, true);
const sim: any = new PhysicsSim(set.design, course, plan.poses[0].state, s.motors);
const names = ['yaw', 'elbow', 'slide', 'steer', 'drive'] as const;
const push: any = {}, fast: any = {}, power: any = {}; for (const n of names) { push[n] = []; fast[n] = []; power[n] = []; }
const total: number[] = []; let was: any = null, t = 0;
for (; t < 60 && !dr.finished && !sim.fallen; t += 1 / 120) {
  sim.step(dr.act(sim.senses(), 1 / 120), 1 / 120);
  if (dr.s < 1) continue; // only once it is on its way
  const now = structuredClone(sim.state.legs); let sum = 0;
  sim.efforts.forEach((e: any, l: number) => names.forEach((n) => {
    push[n].push(Math.abs(e[n]));
    if (was && n !== 'drive') { const v = (now[l][n] - was[l][n]) * 120; fast[n].push(Math.abs(v)); power[n].push(e[n] * v); sum += Math.abs(e[n] * v); }
  }));
  if (was) total.push(sum); was = now;
}
const q = (a: number[], f: number) => a.length ? [...a].sort((x, y) => x - y)[Math.floor(f * (a.length - 1))] : NaN;
const rms = (a: number[]) => Math.sqrt(a.reduce((x, v) => x + v * v, 0) / a.length);
console.log(process.argv[2], sim.fallen ? 'FELL' : dr.finished ? 'arrived' : 'stuck', t.toFixed(1), 's');
for (const n of names) console.log(n.padEnd(6), 'effort rms', rms(push[n]).toFixed(2), '95%', q(push[n], .95).toFixed(2), 'peak', q(push[n], 1).toFixed(2), '| speed 95%', q(fast[n], .95).toFixed(2), 'peak', q(fast[n], 1).toFixed(2), '| power peak', q(power[n].map(Math.abs), 1).toFixed(0));
console.log('arms, shins and steering together, W: mean', (total.reduce((a, b) => a + b, 0) / total.length).toFixed(0), 'peak', q(total, 1).toFixed(0));
