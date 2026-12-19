import { COURSES } from '../src/core/courses';
import { defaultSettings } from '../src/core/motors';
import { makePlan } from '../src/core/plan';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';
await initCollision();
const names = ['yaw', 'elbow', 'slide', 'steer'] as const;
// carriage: at the arm's end, not lifted. shin and wheel: lifted. Weight taken off goes to the hub.
const masses: Record<string, [number, number, number]> = { 'as now': [0.8, 0.5, 0.8], 'shin motor to hub': [0.3, 0.5, 0.8], 'lifted part 0.5 kg lighter': [0.8, 0.3, 0.5], 'both': [0.3, 0.3, 0.5] };
for (const c of ['Up the stairs', 'Down the stairs']) for (const [label, [carriage, shin, wheel]] of Object.entries(masses)) for (const fast of label === 'as now' || label === 'both' ? [1.5, 2.25, 3] : [1.5]) {
  const set: any = structuredClone(strides), m = set.design.mass; m.hub += 3 * (m.carriage + m.shin + m.wheel - carriage - shin - wheel); Object.assign(m, { carriage, shin, wheel });
  const s = defaultSettings(); s.motors.slide = fast; const plan = makePlan(COURSES[c as never] as never, set, s), P = plan.poses;
  const [a, b] = plan.stepping[0], on = P.map((p, i) => [p, i] as const).filter(([p, i]) => i > 0 && p.s > a && p.s < b);
  const peak: any = { yaw: 0, elbow: 0, slide: 0, drive: 0 }, sq: any = { yaw: 0, elbow: 0, slide: 0 }; let time = 0; const limited: any = { yaw: 0, elbow: 0, slide: 0, steer: 0, other: 0 };
  const air = { v: 0, f: 0 }, ground = { v: 0, f: 0 };
  for (const [p, i] of on) { const was = P[i - 1], dt = p.time - was.time; time += dt; let most = ['other', 0] as [string, number];
    p.state.legs.forEach((j, k) => { for (const n of names) { const v = Math.abs(j[n] - was.state.legs[k][n]) / dt, share = v / (s.motors[n] * 0.5); if (share > most[1]) most = [n, share]; if (n === 'slide') { const at = p.feet[k].planted ? ground : air; at.v = Math.max(at.v, v); at.f = Math.max(at.f, Math.abs(p.loads[k].slide)); } }
      for (const n of ['yaw', 'elbow', 'slide', 'drive'] as const) { peak[n] = Math.max(peak[n], Math.abs(p.loads[k][n])); if (n !== 'drive') sq[n] += dt * p.loads[k][n] ** 2 / 3; } });
    limited[most[1] > 0.9 ? most[0] : 'other'] += dt; }
  const f = (v: number, d = 1) => v.toFixed(d);
  console.log(`${c.slice(0, 4)} | ${label}, shin up to ${fast} m/s | stairs ${f(time)} s, bad ${P.filter((p) => p.problems.length).length} | hip rms ${f(Math.sqrt(sq.yaw / time), 2)} peak ${f(peak.yaw)}, elbow rms ${f(Math.sqrt(sq.elbow / time), 2)} peak ${f(peak.elbow)}, drive ${f(peak.drive)} | shin in air ${f(air.v, 2)} m/s ${f(air.f, 0)} N, on ground ${f(ground.v, 2)} m/s ${f(ground.f, 0)} N | time held back by ${Object.entries(limited).map(([k, v]) => `${k} ${f(100 * (v as number) / time, 0)}%`).join(' ')}`);
}
