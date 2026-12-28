// The same 30 shoved drives for a robot with one joint's motors stronger or weaker.
import { COURSES } from '../src/core/courses';
import { PlanDriver } from '../src/core/driver';
import { STRENGTH, defaultSettings } from '../src/core/motors';
import { parseFlex } from '../src/core/flex';
import { Sensors, parseSensing } from '../src/core/sensing';
import { PhysicsSim, type Links } from '../src/core/physics-sim';
import { makePlan } from '../src/core/plan';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';
import { mulberry32 } from '../tools/cmaes';
await initCollision();
const M = process.env.MASSES ? process.env.MASSES.split(',').map(Number) : undefined; if (M) { const m = strides.design.mass, [carriage, shin, wheel] = M; m.hub += 3 * (m.carriage + m.shin + m.wheel - carriage - shin - wheel); Object.assign(m, { carriage, shin, wheel }); }
import { readFileSync } from 'node:fs';
if (process.env.STEP) { const g = JSON.parse(readFileSync(process.env.STEP, 'utf8')).gait, at = strides.steps.find((x: any) => Math.abs(x.run - 0.254) < 1e-6)!; at.gait = g; }
// LINK=slide:200:1:1,steer:30:2:0.003 joins the shin and steering motors by links: N/mm, mm of play and kg of rotor; N m/rad, degrees and kg m².
const links: Links = Object.fromEntries((process.env.LINK ?? '').split(',').filter(Boolean).map((part) => {
  const [name, stiffness, play, rotor] = part.split(':'); const slide = name === 'slide';
  return [name, { stiffness: Number(stiffness) * (slide ? 1000 : 1), play: Number(play) * (slide ? 0.001 : Math.PI / 180), rotor: Number(rotor) }];
}));
// FLEX=draft (or see parseFlex) lets the arms and shin bend.
const flex = parseFlex(process.env.FLEX);
// SENSE=real (or see parseSensing) makes the driver sense as a real robot would: late, noisy, and lost by a few millimetres.
const sensing = parseSensing(process.env.SENSE);
const [joint, times] = [process.argv[2], Number(process.argv[3])], names = ['yaw', 'elbow', 'slide', 'steer', 'drive'] as const;
const strength: any = { ...STRENGTH }; for (const n of names) if (joint === n || joint === 'all') strength[n] *= times;
const s = defaultSettings(), random = mulberry32(Number(process.env.SEED ?? 7)), dt = 1 / Number(process.env.RATE ?? 120), out: string[] = []; let arrived = [0, 0];
const E: any = {}, V: any = {}, P: any = {}; for (const n of names) { E[n] = []; V[n] = []; P[n] = []; }
const ways = ['Up the stairs', 'Down the stairs'].map((c) => ({ course: COURSES[c as never] as never, plan: makePlan(COURSES[c as never] as never, strides) }));
for (let i = 0; i < Number(process.env.COUNT ?? 15); i++) {
  const at = 0.9 + 2.8 * random(), angle = 2 * Math.PI * random(), size = 0.05 + 0.1 * random(), turn = 0.4 * (random() - 0.5);
  ways.forEach(({ course, plan: known }, w) => {
    const eyes = sensing && new Sensors(sensing, Number(process.env.SEED ?? 7) * 1000 + 2 * i + w, process.env.LATE ? process.env.LATE.split(',') as never : undefined);
    const plan = eyes && sensing!.stairs ? makePlan({ ...(course as any), stairs: eyes.seen((course as any).stairs) }, strides) : known;
    const dr = new PlanDriver(strides.design, s, plan, true); if (process.env.STEADY) dr.steady = Number(process.env.STEADY); if (process.env.SMOOTH) dr.smoothing = Number(process.env.SMOOTH);
    const sim: any = new PhysicsSim(strides.design, course, plan.poses[0].state, s.motors, strength, links, flex);
    let pushed = false, t = 0, was: any = null; const e: any = {}, v: any = {}; for (const n of names) { e[n] = []; v[n] = []; }
    for (; t < 45 && !dr.finished && !sim.fallen; t += dt) {
      if (!pushed && dr.s >= at) { pushed = true; sim.push([size * Math.cos(angle), size * Math.sin(angle), turn]); }
      sim.step(dr.act(eyes ? eyes.read(sim.senses(), dt, sim.pressing) : sim.senses(), dt), dt); if (dr.s < 0.5) continue;
      const now = sim.state.legs.map((l: any, k: number) => ({ yaw: l.yaw, elbow: l.elbow, slide: l.slide, steer: l.steer, drive: sim.legs[k].rolled }));
      if (was) sim.efforts.forEach((f: any, k: number) => names.forEach((n) => { e[n].push(f[n]); v[n].push((now[k][n] - was[k][n]) / dt); })); was = now;
    }
    const ok = dr.finished && !sim.fallen; if (ok) { arrived[w]++; for (const n of names) e[n].forEach((f: number, j: number) => { E[n].push(Math.abs(f)); V[n].push(Math.abs(v[n][j])); P[n].push(Math.abs(f * v[n][j])); }); }
    out.push(ok ? '1' : '0'); sim.free();
  });
}
const q = (a: number[], f: number) => { const b = Float64Array.from(a).sort(); return b[Math.floor(f * (b.length - 1))]; };
console.log(`${M ? `masses ${M} ` : ''}${joint} x${times}: ${arrived[0] + arrived[1]} of 30 (up ${arrived[0]}, down ${arrived[1]}) ${out.join('')}`);
for (const n of names) if (E[n].length) console.log(`   ${n.padEnd(6)} limit ${strength[n].toFixed(1)} | effort rms ${Math.sqrt(E[n].reduce((a: number, b: number) => a + b * b, 0) / E[n].length).toFixed(2)} 99% ${q(E[n], .99).toFixed(2)} peak ${q(E[n], 1).toFixed(1)} at limit ${(100 * E[n].filter((f: number) => f > 0.995 * strength[n]).length / E[n].length).toFixed(2)}% | speed 99% ${q(V[n], .99).toFixed(2)} peak ${q(V[n], 1).toFixed(1)} | power 99% ${q(P[n], .99).toFixed(1)} W`);
