// How far do the arms and shin give with the robot standing, and does the simulation stay steady? FLEX as in research/shoves.ts.
// Stands on the flat for 3 s, rigid and flexing, and prints how far each wheel's axle sits from where the rigid robot's does.
import { COURSES } from '../src/core/courses';
import { parseFlex } from '../src/core/flex';
import { defaultSettings } from '../src/core/motors';
import { PhysicsSim } from '../src/core/physics-sim';
import { makePlan } from '../src/core/plan';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';
await initCollision();
const flex = parseFlex(process.env.FLEX ?? 'draft');
const s = defaultSettings(), course = COURSES['Up the stairs' as never] as never, plan = makePlan(course, strides), dt = 1 / 120;
const still = (sim: PhysicsSim) => sim.state.legs.map(() => ({ yaw: 0, elbow: 0, slide: 0, steer: 0, drive: 0, effort: { yaw: 0, elbow: 0, slide: 0, drive: 0 } }));
const run = (f: typeof flex) => {
  const sim: any = new PhysicsSim(strides.design, course, plan.poses[0].state, s.motors, undefined, {}, f);
  const z: number[] = [];
  for (let t = 0; t < 3; t += dt) { sim.step(still(sim), dt); z.push(sim.state.body.p[2]); }
  const axles = sim.legs.map((l: any) => { const w = l.wheel.translation(); return [w.x, w.y, w.z]; });
  const hub = sim.state.body.p, joints = sim.state.legs;
  const late = z.slice(-120); const wobble = Math.max(...late) - Math.min(...late);
  sim.free();
  return { axles, hub, joints, wobble };
};
const [rigid, bent] = [run(undefined), run(flex)];
console.log('flex', JSON.stringify(flex));
console.log(`hub height rigid ${(rigid.hub[2] * 1000).toFixed(2)} mm, flexing ${(bent.hub[2] * 1000).toFixed(2)} mm; wobble in the last second ${(bent.wobble * 1e3).toFixed(3)} mm`);
rigid.axles.forEach((a: number[], k: number) => {
  const b = bent.axles[k];
  console.log(`leg ${k}: axle moved ${a.map((x, i) => ((b[i] - x) * 1000).toFixed(2)).join(', ')} mm; slide reads ${(rigid.joints[k].slide * 1000).toFixed(1)} vs ${(bent.joints[k].slide * 1000).toFixed(1)} mm`);
});
