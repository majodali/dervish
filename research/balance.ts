/**
 * Runs the learned balancer (training/policies/balance.json) in Rapier, which it never trained in: on two wheels on the floor
 * for 10 s, shoved now and then as in training, sensing as a real robot would.
 *
 *   npm run research -- balance
 *
 * Environment: RUNS (default 50), SENSE (as shoves.ts; default real; perfect for none), SHOVE (largest, m/s; default 0.15), SEED,
 * POLICY (another policy file), SHOW=1 to print each second. FLEX=draft (or a variation, see parseFlex) for arms and shin that
 * give, STIFF to make them that many times as stiff, PLAY for that much play in the bearings and guide, degrees.
 */
import { readFileSync } from 'node:fs';
import { COURSES } from '../src/core/courses';
import { LearnedBalancer, balancePose, type Policy } from '../src/core/learned';
import { STRENGTH, defaultSettings } from '../src/core/motors';
import { PhysicsSim } from '../src/core/physics-sim';
import { makePlan } from '../src/core/plan';
import { ERRORLESS, Sensors, parseSensing } from '../src/core/sensing';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';
import { parseFlex, scaleFlex } from '../src/core/flex';

await initCollision();
const policy = JSON.parse(readFileSync(process.env.POLICY ?? 'training/policies/balance.json', 'utf8')) as Policy;
const d = strides.design;
const course = COURSES['Up the stairs'];
const { state: at, lifted } = balancePose(d, makePlan(course as never, strides));
// Two metres before the stairs, on the floor.
const start = { body: { ...at.body, p: [-2, 0, at.body.p[2]] as [number, number, number] }, legs: at.legs };
const runs = Number(process.env.RUNS ?? 50);
const sensing = process.env.SENSE === 'perfect' ? ERRORLESS : parseSensing(process.env.SENSE || 'real')!;
const most = Number(process.env.SHOVE ?? 0.15);
const seed = Number(process.env.SEED ?? 1);
const dt = 1 / policy.rate;
const drafted = parseFlex(process.env.FLEX);
const flex = drafted && scaleFlex(drafted, Number(process.env.STIFF ?? 1), process.env.PLAY ? (Number(process.env.PLAY) * Math.PI) / 180 : undefined);

let a = seed >>> 0;
const random = () => {
  a = (a + 0x6d2b79f5) | 0;
  let t = Math.imul(a ^ (a >>> 15), 1 | a);
  t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
  return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
};

let up = 0;
const furthest: number[] = [];
/** Control steps in which an arm motor gives at least 95% of its strength, and all steps. */
let straining = 0, steps = 0;
const rms = { yaw: 0, elbow: 0, slide: 0, steer: 0, drive: 0 };
for (let run = 0; run < runs; run++) {
  const sim = new PhysicsSim(d, course, start, defaultSettings().motors, undefined, undefined, flex);
  const eyes = new Sensors(sensing, seed * 1000 + run);
  const driver = new LearnedBalancer(d, policy, start, lifted);
  let next = 0.5 + 2.5 * random();
  let far = 0;
  let outcome = 'up';
  for (let t = 0; t < 10; t += dt) {
    if (most > 0 && t >= next) {
      const size = most * random(), angle = 2 * Math.PI * random(), turn = -0.5 + random();
      sim.push([size * Math.cos(angle), size * Math.sin(angle), turn]);
      next = t + 1.5 + 2.5 * random();
    }
    sim.step(driver.act(eyes.read(sim.senses(), dt, sim.pressing)), dt);
    steps++;
    if (sim.efforts.some((e) => Math.abs(e.yaw) >= 0.95 * STRENGTH.yaw || Math.abs(e.elbow) >= 0.95 * STRENGTH.elbow)) straining++;
    for (const e of sim.efforts) for (const k of Object.keys(rms) as (keyof typeof rms)[]) rms[k] += (e[k] / STRENGTH[k]) ** 2;
    const { body } = sim.senses();
    far = Math.max(far, Math.hypot(body.p[0] - start.body.p[0], body.p[1] - start.body.p[1]));
    if (process.env.SHOW && Math.abs(t - Math.round(t)) < dt / 2) console.log(`  ${t.toFixed(1)} s tilt ${(body.pitch * 57.3).toFixed(1)} ${(body.roll * 57.3).toFixed(1)} press ${sim.pressing.map((p) => p.toFixed(0)).join(' ')}`);
    if (Math.max(Math.abs(body.pitch), Math.abs(body.roll)) > 0.5) { outcome = `fell at ${t.toFixed(2)} s`; break; }
    if (sim.pressing[lifted] > 1) { outcome = `put its wheel down at ${t.toFixed(2)} s`; break; }
  }
  if (outcome === 'up') up++;
  furthest.push(far);
  if (runs <= 20 || outcome !== 'up') console.log(`run ${run + 1}: ${outcome}, furthest ${(far * 1000).toFixed(0)} mm`);
}
furthest.sort((x, y) => x - y);
console.log(`arm motors at 95% of their strength or more ${((100 * straining) / steps).toFixed(1)}% of the time; rms effort as a share of strength: ${Object.entries(rms).map(([k, v]) => `${k} ${Math.sqrt(v / steps / 3).toFixed(2)}`).join(', ')}`);
console.log(`stayed up ${up} of ${runs}; furthest from home: median ${(furthest[runs >> 1] * 1000).toFixed(0)} mm, worst ${(furthest[runs - 1] * 1000).toFixed(0)} mm`);
