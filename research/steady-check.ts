/**
 * Checks what research/steady.py found: every pose with the planner's collision checks, and then the learned driver following it in
 * Rapier, though it never practised such motions. Also measures the planner's own crossing of the same thing.
 *   [TRIES=4] [SPEEDS=0.12,0.2] node steady-check.mjs cases.json results.json [names, separated by ;]
 */
import { readFileSync } from 'node:fs';
import { makeCourse, type Course } from '../src/core/course';
import { loadsAt } from '../src/core/dynamics';
import { exitOf } from '../src/core/exercises';
import { hermite } from '../src/core/gait';
import { ZERO_JOINTS, type RobotState } from '../src/core/kinematics';
import { LearnedFollower, type Policy } from '../src/core/learned';
import { wrap, type Vec3 } from '../src/core/math';
import { STRENGTH, defaultSettings } from '../src/core/motors';
import { PhysicsSim } from '../src/core/physics-sim';
import type { Frame, Reference } from '../src/core/reference';
import { REALISTIC, Sensors } from '../src/core/sensing';
import { strides } from '../src/core/stride-set';
import { initCollision, validate } from '../src/core/validate';

await initCollision();
await PhysicsSim.init?.();
const RATE = 120, d = strides.design, policy = JSON.parse(readFileSync(process.env.POLICY ?? 'training/policies/basics.json', 'utf8')) as Policy;
interface Motion { time: number[]; hub: Vec3[]; yaw: number[]; arms: number[][][]; steer: number[][]; z: number[][]; planted: boolean[][] }
interface Case { name: string; course: Course; time: number[]; hub: Vec3[]; yaw: number[]; joints: number[][][]; heading: number[][]; feet: Vec3[][]; planted: boolean[][] }
const cases = (JSON.parse(readFileSync(process.argv[2], 'utf8')) as { cases: Case[] }).cases;
const found = JSON.parse(readFileSync(process.argv[3], 'utf8')) as { name: string; speed: number; ok: boolean; rms: number; motion: Motion }[];

/** A smooth curve (a natural cubic spline) through values at uneven times: straight lines between them would jolt the arms at each. */
function spline(t: number[], v: number[]): (at: number) => number {
  const n = t.length, m = new Float64Array(n), c = new Float64Array(n), h = t.slice(1).map((x, i) => x - t[i]);
  for (let i = 1; i < n - 1; i++) {
    const w = 2 * (h[i - 1] + h[i]) - h[i - 1] * c[i - 1];
    c[i] = h[i] / w;
    m[i] = (6 * ((v[i + 1] - v[i]) / h[i] - (v[i] - v[i - 1]) / h[i - 1]) - h[i - 1] * m[i - 1]) / w;
  }
  for (let i = n - 2; i > 0; i--) m[i] -= c[i] * m[i + 1];
  let k = 0;
  return (at) => {
    while (k < n - 2 && t[k + 1] < at) k++;
    while (k > 0 && t[k] > at) k--;
    const a = t[k + 1] - at, b = at - t[k], g = h[k];
    return (m[k] * a ** 3 + m[k + 1] * b ** 3) / (6 * g) + (v[k] / g - (m[k] * g) / 6) * a + (v[k + 1] / g - (m[k + 1] * g) / 6) * b;
  };
}

function frames(m: Motion): { ref: Reference; states: RobotState[] } {
  const end = m.time[m.time.length - 1], n = Math.floor(end * RATE), states: RobotState[] = [], planted: boolean[][] = [], z: number[][] = [];
  const along = (v: number[]) => spline(m.time, v), legs = [0, 1, 2];
  const hub = legs.map((a) => along(m.hub.map((p) => p[a]))), turn = along(m.yaw), arms = legs.map((l) => [0, 1].map((j) => along(m.arms.map((q) => q[l][j])))), steer = legs.map((l) => along(m.steer.map((q) => q[l])));
  let k = 0;
  for (let i = 0; i <= n; i++) {
    const t = i / RATE;
    while (k < m.time.length - 2 && m.time[k + 1] < t) k++;
    const f = (t - m.time[k]) / (m.time[k + 1] - m.time[k]);
    const yaw = turn(t), p = hub.map((f) => f(t)) as Vec3;
    const slope = (j: number, l: number) => (m.planted[j][l] || !j || j === m.time.length - 1 ? 0 : (m.z[j + 1][l] - m.z[j - 1][l]) / (m.time[j + 1] - m.time[j - 1])), g = m.time[k + 1] - m.time[k];
    z.push(legs.map((l) => hermite(f, m.z[k][l], slope(k, l) * g, m.z[k + 1][l], slope(k + 1, l) * g)));
    states.push({ body: { p, yaw, pitch: 0, roll: 0 }, legs: [0, 1, 2].map((l) => {
      const [a, e] = arms[l].map((f) => f(t));
      return { ...ZERO_JOINTS, yaw: a, elbow: e, slide: p[2] - z[i][l] - d.wheelRadius, steer: steer[l](t) - yaw - (2 * Math.PI * l) / 3 - a - e };
    }) });
    planted.push(m.planted[f < 0.5 ? k : k + 1]);
  }
  const list = states.map((s, i): Frame => {
    const j = Math.max(1, Math.min(n - 1, i)), down = [0, 1, 2].filter((l) => planted[j][l]), i1 = Math.min(n, i + 1), i0 = i1 - 1;
    const q = (x: RobotState) => x.legs.map((l) => [l.yaw, l.elbow, l.slide, l.steer]);
    const [a, b] = [q(states[i0]), q(states[i1])], feet = (x: RobotState, l: number) => { const A = x.body.yaw + (2 * Math.PI * l) / 3, g = x.legs[l], B = A + g.yaw, C = B + g.elbow;
      return [x.body.p[0] + d.hipRadius * Math.cos(A) + d.thigh * Math.cos(B) + d.forearm * Math.cos(C), x.body.p[1] + d.hipRadius * Math.sin(A) + d.thigh * Math.sin(B) + d.forearm * Math.sin(C), C + g.steer]; };
    return { t: i / RATE, p: s.body.p, yaw: s.body.yaw, joints: q(s), planted: planted[i], lift: [0, 1, 2].map((l) => (planted[i][l] ? 0 : z[i][l])),
      speeds: a.map((v, l) => { const [x, y] = [feet(states[i0], l), feet(states[i1], l)]; return [...v.map((w, c) => (c === 3 ? wrap(b[l][c] - w) : b[l][c] - w) * RATE), planted[i][l] ? ((y[0] - x[0]) * Math.cos(x[2]) + (y[1] - x[1]) * Math.sin(x[2])) * RATE : 0]; }),
      effort: loadsAt(d, [states[j - 1], states[j], states[j + 1]], [1 / RATE, 1 / RATE], down).legs.map((l) => [l.yaw, l.elbow, l.slide, l.drive]) };
  });
  // Heights above the higher of where a lifted wheel left and where it lands.
  for (let l = 0; l < 3; l++) for (let i = 0; i <= n; i++) if (!planted[i][l]) {
    let [a, b] = [i, i];
    while (a > 0 && !planted[a][l]) a--;
    while (b < n && !planted[b][l]) b++;
    list[i].lift[l] = Math.max(0, z[i][l] - Math.max(z[a][l], z[b][l]));
  }
  return { ref: { rate: RATE, from: 0, frames: list }, states };
}
/** Hub acceleration over a tenth of a second, rms and peak. */
function shake(p: number[][]) {
  const H = 6, ks = Array.from({ length: 13 }, (_, i) => i - H), m2 = 14, w = ks.map((k) => k * k - m2), by = ks.reduce((s, k, i) => s + w[i] * k * k, 0);
  const a = p.slice(H, -H).map((_, i) => Math.hypot(...[0, 1, 2].map((c) => (2 * RATE * RATE * ks.reduce((s, k, j) => s + w[j] * p[i + H + k][c], 0)) / by)));
  return { rms: Math.sqrt(a.reduce((s, v) => s + v * v, 0) / a.length), peak: a.reduce((s, v) => Math.max(s, v), 0), calm: a.filter((v) => v < 0.1).length / a.length };
}
function check(name: string, course: Course, m: Motion, label: string) {
  const { ref, states } = frames(m), world = makeCourse(course), hits = new Map<string, number>();
  for (let i = 0; i < states.length; i += 4) for (const v of validate(d, world, states[i], 0.01).violations) if ((v.depth ?? 1) > 0.002) hits.set(v.message, Math.max(hits.get(v.message) ?? 0, v.depth ?? 0));
  const most = (k: number) => { const v = ref.frames.map((f) => Math.max(...f.effort.map((e) => Math.abs(e[k])))).sort((a, b) => a - b); return [v[Math.floor(v.length * 0.99)], v[v.length - 1]].map((x) => x.toFixed(1)).join('/'); };
  const s = shake(ref.frames.map((f) => f.p));
  let line = `${name} ${label}: plan ${s.rms.toFixed(3)} rms ${s.peak.toFixed(2)} peak calm ${(100 * s.calm).toFixed(0)}%; arms need (99%/most) ${most(0)} of ${STRENGTH.yaw}, ${most(1)} of ${STRENGTH.elbow} N m; `;
  line += hits.size ? `touches: ${[...hits].map(([k, v]) => `${k} ${(1000 * v).toFixed(0)} mm`).slice(0, 4).join(', ')}` : 'no touches';
  let through = 0; const shakes: number[] = [], calms: number[] = [], why: string[] = [];
  const TRIES = Number(process.env.TRIES ?? 4);
  for (let t = 0; t < TRIES; t++) {
    const sim = new PhysicsSim(d, course, states[0], defaultSettings().motors), eyes = new Sensors(REALISTIC, 50 + t), driver = new LearnedFollower(d, policy, ref, world.heightAt, exitOf(ref));
    const v = [0, 1].map((k) => (ref.frames[1].p[k] - ref.frames[0].p[k]) * RATE), p: number[][] = [];
    sim.push([v[0], v[1], 0]);
    let bad = '';
    for (let k = 0; k < ref.frames.length - 3 && !bad; k++) {
      sim.step(driver.act(eyes.read(sim.senses(), 1 / RATE, sim.pressing)), 1 / RATE);
      const b = sim.senses().body, w = ref.frames[k + 1].p;
      p.push([...b.p]);
      if (sim.fallen) bad = `fell ${(k / RATE).toFixed(1)}`;
      else if (Math.hypot(b.p[0] - w[0], b.p[1] - w[1]) > 0.25) bad = `lost ${(k / RATE).toFixed(1)}`;
    }
    sim.free();
    if (bad) why.push(bad); else { through++; const q = shake(p.slice(30)); shakes.push(q.rms); calms.push(q.calm); }
  }
  const mean = (x: number[]) => x.reduce((a, b) => a + b, 0) / x.length;
  console.log(`${line}; driven ${through}/${TRIES}${through ? `, ${mean(shakes).toFixed(2)} rms, calm ${(100 * mean(calms)).toFixed(0)}%` : ''}${why.length ? ` (${why.join(', ')} of ${(ref.frames.length / RATE).toFixed(1)} s)` : ''}`);
}
for (const c of cases.filter((x) => !process.argv[4] || process.argv[4].split(';').includes(x.name))) {
  if (process.env.PLANNED !== '0') check(c.name, c.course, { time: c.time.map((t) => t - c.time[0]), hub: c.hub, yaw: c.yaw, arms: c.joints.map((j) => j.map((q) => q.slice(0, 2))), steer: c.heading, z: c.feet.map((f) => f.map((p) => p[2])), planted: c.planted }, `as planned, ${((c.hub[c.hub.length - 1][0] - c.hub[0][0]) / (c.time[c.time.length - 1] - c.time[0])).toFixed(2)} m/s`);
  for (const r of found.filter((x) => x.name === c.name && x.ok && (!process.env.SPEEDS || process.env.SPEEDS.split(',').map(Number).includes(x.speed)))) check(c.name, c.course, r.motion, `steady, ${r.speed.toFixed(2)} m/s`);
}
