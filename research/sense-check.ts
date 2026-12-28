// One drive up the stairs, unshoved, with the driver sensing through SENSE; prints how it goes.
import { COURSES } from '../src/core/courses';
import { PlanDriver } from '../src/core/driver';
import { defaultSettings } from '../src/core/motors';
import { PhysicsSim } from '../src/core/physics-sim';
import { makePlan } from '../src/core/plan';
import { Sensors, parseSensing } from '../src/core/sensing';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';
await initCollision();
const sensing = parseSensing(process.env.SENSE);
const course = COURSES[(process.env.COURSE ?? 'Up the stairs') as never] as any;
const plan = makePlan(course, strides), s = defaultSettings(), dt = 1 / 120;
const dr = new PlanDriver(strides.design, s, plan, true);
const sim = new PhysicsSim(strides.design, course, plan.poses[0].state, s.motors);
const eyes = sensing && new Sensors(sensing, 1);
let t = 0, next = 0; let prev: any = null; const LATE = (process.env.LATE ?? '').split(',').filter(Boolean);
for (; t < 45 && !dr.finished && !sim.fallen; t += dt) {
  const real = sim.senses(); let seen: any = eyes ? eyes.read(real, dt, sim.pressing) : real; if (LATE.length) { const p = prev ?? real; seen = { ...real }; for (const k of LATE) { if (k === 'p' || k === 'yaw' || k === 'pitch' || k === 'roll') seen.body = { ...seen.body, [k]: (p as any).body[k] }; else seen[k] = (p as any)[k]; } } prev = real;
  sim.step(dr.act(seen, dt), dt);
  if (t >= next) {
    next += 0.25; if (process.env.QUIET) continue;
    const e = seen.body.p.map((v, i) => 1000 * (v - real.body.p[i]));
    console.log(t.toFixed(2), 's', dr.s.toFixed(3), 'tilt', (57.3 * real.body.pitch).toFixed(1), (57.3 * real.body.roll).toFixed(1), 'err mm', e.map((v) => v.toFixed(1)).join(' '), 'touch', real.touching.map(Number).join(''), seen.touching.map(Number).join(''), dr.doing);
  }
}
console.log(dr.finished ? 'ARRIVED' : sim.fallen ? 'FELL' : 'STUCK', t.toFixed(2));
sim.free();
