// Stands the robot still for 3 s in Rapier and prints, as JSON, where it settles: for training/stand.py to compare with MuJoCo.
import { COURSES } from '../src/core/courses';
import { defaultSettings } from '../src/core/motors';
import { PhysicsSim } from '../src/core/physics-sim';
import { makePlan } from '../src/core/plan';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';
import { parseFlex } from '../src/core/flex';
await initCollision();
const s = defaultSettings(), course = COURSES['Up the stairs' as never] as never, plan = makePlan(course, strides), dt = 1 / 120;
// FLEX=draft (or a variation, see parseFlex) for arms and shin that give.
const sim: any = new PhysicsSim(strides.design, course, plan.poses[0].state, s.motors, undefined, undefined, parseFlex(process.env.FLEX));
const still = sim.state.legs.map(() => ({ yaw: 0, elbow: 0, slide: 0, steer: 0, drive: 0, effort: { yaw: 0, elbow: 0, slide: 0, drive: 0 } }));
const z: number[] = [];
for (let t = 0; t < 3; t += dt) { sim.step(still, dt); z.push(sim.state.body.p[2]); }
const late = z.slice(-120);
console.log(JSON.stringify({
  hub: sim.state.body.p, axles: sim.legs.map((l: any) => { const w = l.wheel.translation(); return [w.x, w.y, w.z]; }),
  slides: sim.state.legs.map((l: any) => l.slide), pressing: sim.pressing, wobble: Math.max(...late) - Math.min(...late),
}));
sim.free();
