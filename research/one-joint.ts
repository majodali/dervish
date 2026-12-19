// Can a leg with ONE horizontal joint do the pirouette? Seen from above only; heights are left to the sliding shin.
import { minimise, mulberry32 } from '../tools/cmaes';
import { readFileSync, writeFileSync } from 'node:fs';
import { aboveHub } from '../src/core/climb';
import { footing } from '../src/core/balancer';
import { loadsAt, weight } from '../src/core/dynamics';
import { footPose } from '../src/core/kinematics';
import { misses, paces } from '../src/core/momentum';
import { defaultSettings } from '../src/core/motors';
import { defaultStairs } from '../src/core/stairs';
import { initCollision, makeWorld, validate } from '../src/core/validate';
const [kind, width, seeds, from] = [process.argv[2], Number(process.argv[3]), Number(process.argv[4]), Number(process.argv[5] ?? 1)];
const two = kind.startsWith('two'), RUN = Number(process.argv[6] ?? 0.254), N = 40, LIMIT = kind.includes('free') ? Infinity : Math.PI / 2;
const STEP_S = 1.85, H = 0.6, G = 9.81, T = 2 * Math.PI, ONTO = RUN / 2 - 0.017, SIDE = width / 2 - 0.015;
// Parameters, all scaled to about 0..1
type P = { get(lo: number, hi: number): number };
const reader = (x: number[]): P => { let i = 0; return { get: (lo, hi) => lo + (hi - lo) * Math.max(0, Math.min(1, x[i++])) }; };
const series = (p: P, n: number, size: number) => { const c = Array.from({ length: 2 * n }, (_, k) => p.get(-size, size) / (1 + (k >> 1))); return (a: number) => c.reduce((s, v, k) => s + v * (k % 2 ? Math.cos(a * ((k >> 1) + 1)) : Math.sin(a * ((k >> 1) + 1))), 0); };
type V = [number, number];
const seg = (p: V, a: V, b: V) => { const [dx, dy] = [b[0] - a[0], b[1] - a[1]]; const t = Math.max(0, Math.min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy + 1e-12))); return Math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy); };
const cross = (a: V, b: V, c: V) => (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
const apart = (a: V, b: V, c: V, d: V) => (cross(a, b, c) * cross(a, b, d) < 0 && cross(c, d, a) * cross(c, d, b) < 0 ? 0 : Math.min(seg(a, c, d), seg(b, c, d), seg(c, a, b), seg(d, a, b)));
function cost(x: number[], report?: (o: object) => void) {
  const p = reader(x);
  const h = two ? 0.05 : p.get(0.05, 0.35), R1 = two ? 0.2216 : p.get(0.12, 0.6), R2 = 0.2446;
  const swing = p.get(0.4, 0.75), c = p.get(-0.5, 2), y0 = p.get(-0.15, 0.15), start = p.get(0, T), mid = p.get(-1.3, 1.3), bend0 = p.get(-2.4, -0.2);
  const hx = series(p, 2, 0.12), hy = series(p, 2, 0.12), turn = series(p, 1, 0.8), yaw = series(p, 6, 1.5), bend = series(p, 6, 1.5);
  const worst: Record<string, number> = {}; let sum = 0;
  const note = (k: string, lack: number) => { if (lack > 0) { worst[k] = Math.max(worst[k] ?? 0, lack); sum += lack / N; } };
  const hub = (t: number): V => [RUN * t + hx(T * t), y0 + hy(T * t)];
  const pose = (t: number) => { // leg 0 at t, in the frame of the hub's centre
    const a = start + (T / 3) * t + turn(T * t), q = mid + yaw((T / 3) * t), e = two ? bend0 + bend((T / 3) * t) : 0;
    const hip: V = [h * Math.cos(a), h * Math.sin(a)], knee: V = [hip[0] + R1 * Math.cos(a + q), hip[1] + R1 * Math.sin(a + q)];
    return { q, e, hip, knee, foot: (two ? [knee[0] + R2 * Math.cos(a + q + e), knee[1] + R2 * Math.sin(a + q + e)] : knee) as V };
  };
  const legs = Array.from({ length: 3 * N }, (_, i) => pose(i / N));
  const coms: V[] = [];
  for (let i = 0; i < N; i++) {
    const b = hub(i / N); let m = 6, s: V = [0, 0];
    for (let k = 0; k < 3; k++) { const l = legs[i + k * N]; for (const [w, q] of [[0.5, l.hip], [0.5, l.knee], [2.1, l.foot]] as [number, V][]) { m += w; s = [s[0] + w * q[0], s[1] + w * q[1]]; } }
    coms.push([b[0] + s[0] / m, b[1] + s[1] / m]);
  }
  let fastest = 0, hardest = 0; const dt = STEP_S / N;
  const world = (i: number): V => { const j = ((i % (3 * N)) + 3 * N) % (3 * N), b = hub(i / N); return [b[0] + legs[j].foot[0], b[1] + legs[j].foot[1]]; };
  for (let i = 0; i < 3 * N; i++) {
    const l = legs[i], n = legs[(i + 1) % (3 * N)], b = hub(i / N), F: V = [b[0] + l.foot[0], b[1] + l.foot[1]], phase = i / N;
    if (phase < 3 - swing + 0.05 || phase > 2.95) { const at = F[0] - c - (phase > 2.95 ? 3 * RUN : 0); note('off its tread', (Math.abs(at) - ONTO) / 0.02); }
    for (const [q, r] of [[l.foot, 0.03], [l.knee, 0.03], [l.foot, phase < 3 - swing ? 0.02 : 0.06]] as [V, number][]) note('hits a wall', (Math.abs(b[1] + q[1]) + r - SIDE) / 0.02);
    note('hip limit', (Math.abs(l.q) - LIMIT) / 0.15); if (two) note('elbow limit', Math.max(-2.618 - l.e, l.e + 0.087) / 0.15);
    const rate = Math.max(Math.abs(n.q - l.q), Math.abs(n.e - l.e)) * N; fastest = Math.max(fastest, rate); note('joint speed', rate / 9 - 1);
    // The arm's motors must throw the 2.1 kg at the end of the leg forwards; taken about the mount, with the arm's own length.
    { const [f0, f1, f2] = [world(i - 1), world(i), world(i + 1)], ax = [0, 1].map((k) => 2.1 * (f0[k] - 2 * f1[k] + f2[k]) / dt ** 2);
      if (phase >= 3 - swing) { const arm = [f1[0] - b[0] - l.hip[0], f1[1] - b[1] - l.hip[1]], torque = Math.abs(arm[0] * ax[1] - arm[1] * ax[0]); hardest = Math.max(hardest, torque); note('hip torque', torque / 8 - 1); if (Math.hypot(...ax) > 25) note('swing force', Math.hypot(...ax) / 25 - 1); } }
    note('shin hits hub', (h + 0.045 + 0.03 + 0.015 - Math.hypot(...l.foot)) / 0.02);
  }
  for (let i = 0; i < N; i++) {
    const L = [0, 1, 2].map((k) => legs[i + k * N]);
    for (let a = 0; a < 3; a++) for (let d = a + 1; d < 3; d++) { const A = two ? [[L[a].hip, L[a].knee], [L[a].knee, L[a].foot]] : [[L[a].hip, L[a].foot]], B = two ? [[L[d].hip, L[d].knee], [L[d].knee, L[d].foot]] : [[L[d].hip, L[d].foot]];
      for (const u of A) for (const v of B) note('legs touch', (0.06 + 0.015 - apart(u[0], u[1], v[0], v[1])) / 0.02); }
    const before = coms[(i + N - 1) % N], after = coms[(i + 1) % N], at = coms[i];
    const acc = [0, 1].map((k) => ((i === N - 1 && k === 0 ? after[0] + RUN : after[k]) - 2 * at[k] + (i === 0 && k === 0 ? before[0] - RUN : before[k])) / dt ** 2);
    const z: V = [at[0] - (H / G) * acc[0], at[1] - (H / G) * acc[1]], b = hub(i / N);
    const down = [0, 1, 2].filter((k) => i / N + k < 3 - swing).map((k) => [b[0] + L[k].foot[0], b[1] + L[k].foot[1]] as V);
    if (down.length === 2) { const [u, v] = down, len = Math.hypot(v[0] - u[0], v[1] - u[1]); note('balance', Math.abs(cross(u, v, z)) / len / 0.004 - 1); const f = ((z[0] - u[0]) * (v[0] - u[0]) + (z[1] - u[1]) * (v[1] - u[1])) / len ** 2; note('light wheel', (0.18 - Math.min(f, 1 - f)) / 0.06); }
    else if (down.length === 3) { const s = Math.sign(cross(down[0], down[1], down[2])); for (let k = 0; k < 3; k++) { const [u, v] = [down[k], down[(k + 1) % 3]]; note('balance', (0.005 - s * cross(u, v, z) / Math.hypot(v[0] - u[0], v[1] - u[1])) / 0.02); } }
  }
  if (process.env.SHOW && report) for (let i = 0; i < 3 * N; i += 5) { const l = legs[i], b = hub(i / N); console.log((i / N).toFixed(2), 'hub', b.map((v) => v.toFixed(3)).join(' '), 'foot', (b[0] + l.foot[0] - c).toFixed(3), (b[1] + l.foot[1]).toFixed(3), 'q', (l.q * 57.3).toFixed(0), 'e', (l.e * 57.3).toFixed(0), 'turn', ((start + (T / 3) * (i / N) + turn(T * i / N)) * 57.3).toFixed(0)); }
  const reach = Math.max(...legs.map((l) => Math.hypot(...l.foot)));
  report?.({ h, arm: R1, swing, worst: Object.fromEntries(Object.entries(worst).map(([k, v]) => [k, +v.toFixed(2)])), fastest: Math.round(fastest * 57.3), torque: hardest, reach, yaw: [Math.min(...legs.map((l) => l.q)), Math.max(...legs.map((l) => l.q))].map((v) => Math.round(v * 57.3)) });
  return Object.values(worst).reduce((t, v) => t + v * v / (1 + v / 10), 0) + 5 * sum + 0.002 * fastest + x.reduce((t, v) => t + 10 * Math.max(0, -v, v - 1) ** 2, 0);
}

// ---- The same motion in 3D, judged by the project's own checks ----
await initCollision();
const { motors } = defaultSettings(), stairs = { ...defaultStairs(), run: RUN, wallLeft: true, wallRight: true }, world = makeWorld(stairs);
for (const { kind: k, shape, frame } of world.obstacles as any[]) if (k === 'riser' && shape.type === 'box') { shape.half[0] += stairs.nosing / 2; frame.p[0] -= stairs.nosing / 2; }
const base = JSON.parse(readFileSync(W() + '/dim/c_h30_3_2.json', 'utf8')).design;
function W() { return process.env.W!; }
const M = 48, B = 4, smooth = (v: number) => { v = Math.max(0, Math.min(1, v)); return v * v * (3 - 2 * v); };
const FLAT = 32, EXTRA = 6; // the sketch's parameters, then: hub height, lift start/end, drop start/end, height of the lift
function real(x: number[], report?: (o: object) => void): number {
  const p = reader(x), h = p.get(0.05, 0.35), R = p.get(0.12, 0.6), swing = p.get(0.4, 0.75), c = p.get(-0.5, 2), y0 = p.get(-0.15, 0.15), start = p.get(0, T), mid = p.get(-1.3, 1.3); p.get(0, 1);
  const hx = series(p, 2, 0.12), hy = series(p, 2, 0.12), turn = series(p, 1, 0.8), yaw = series(p, 6, 1.5);
  const q = reader(x.slice(FLAT)), tall = q.get(0.5, 1.1), up = q.get(0.2, 0.9), down = q.get(0.4, 1), above = q.get(0, 0.15), soon = q.get(0, 0.15), early = q.get(0, 0.15);
  const d = structuredClone(base); Object.assign(d, { hipRadius: h, hubRadius: Math.max(0.08, h + 0.045), thigh: R / 2, forearm: R / 2, elbowRadius: 0 }); d.mass.elbow = 0; d.limits.elbow = [-0.2, 0.2]; d.limits.yaw = [-LIMIT, LIMIT]; d.limits.slide = [0.02, 1.5];
  const { rise } = stairs, x0 = (B - 0.5) * RUN - stairs.nosing / 2 - c;
  const worst: Record<string, number> = {}, note = (k: string, lack: number) => { if (Number.isNaN(lack)) lack = 9; worst[k] = Math.max(worst[k] ?? 0, lack); };
  // One leg's whole path, three steps long.
  const path = Array.from({ length: 3 * M + 1 }, (_, i) => {
    const t = i / M, a = start + (T / 3) * t + turn(T * t), y = mid + yaw((T / 3) * t), off = [h * Math.cos(a) + R * Math.cos(a + y), h * Math.sin(a) + R * Math.sin(a + y)];
    const planted = t < 3 - swing - 1e-9 || i === 3 * M, f = (t - (3 - swing)) / swing;
    const top = 3 * rise + above, z = planted ? (i === 3 * M ? 3 * rise : 0) : f < up ? top * smooth((f - soon * up) / (up * (1 - soon))) : f > Math.max(up, down) ? top - above * smooth((f - Math.max(up, down)) / (1 - Math.max(up, down) + 1e-6)) : top;
    return { x: x0 + RUN * t + hx(T * t) + off[0], y: y0 + hy(T * t) + off[1], z: z + B * rise, yaw: y, turn: a, planted, heading: 0, steer: 0 };
  }); void early;
  // Wheels point along their way on the ground, and turn in the air to how they will land.
  let was: number | null = null; const last = 3 * M;
  for (let i = 0; i <= last; i++) { const a = path[Math.max(0, i - 1)], b = path[Math.min(last, i + 1)]; if (!path[i].planted || i === last) continue; const A = a.planted ? a : path[i], C = b.planted && i + 1 < last ? b : path[i]; let w = Math.atan2(C.y - A.y, C.x - A.x); if (was !== null) w -= Math.PI * Math.round((w - was) / Math.PI); path[i].heading = was = w; }
  const lift = path.findIndex((f) => !f.planted) - 1, land = path[0].heading + Math.PI * Math.round((path[lift].heading - path[0].heading) / Math.PI);
  for (let i = lift + 1; i <= last; i++) path[i].heading = path[lift].heading + (land - path[lift].heading) * smooth((i - lift) / (last - lift));
  for (const f of path) f.steer = f.heading - f.turn - f.yaw;
  const hubAt = (i: number) => { const t = i / M; return [x0 + RUN * t + hx(T * t), y0 + hy(T * t), B * rise + rise * (t - 1) + tall] as [number, number, number]; };
  const states = Array.from({ length: M + 1 }, (_, i) => ({
    body: { p: hubAt(i), yaw: start + (T / 3) * (i / M) + turn(T * i / M), pitch: 0, roll: 0 },
    legs: [0, 1, 2].map((k) => { const f = path[i + k * M]; return { yaw: f.yaw, hip: 0, knee: 0, ankle: 0, elbow: 0, slide: hubAt(i)[2] - (f.z - k * rise) - d.wheelRadius, steer: f.steer }; }),
  })) as any[];
  const slides = states.flatMap((s) => s.legs.map((l: any) => l.slide)); d.limits.slide = [Math.min(...slides) - 0.01, Math.max(...slides) + 0.01];
  const crown = 0.06 + 0.055; note('shin too short', 1 + (crown - d.limits.slide[0]) / 0.02);
  for (const f of path) note('hip limit', 1 - (LIMIT - Math.abs(f.yaw)) / 0.14);
  const seconds = paces(d, states, motors, Array(M).fill(0.5 / M), true), total = seconds.reduce((a, b) => a + b, 0), times = [0]; for (const v of seconds) times.push(times[times.length - 1] + v);
  // Extend by one sample each way: a step later is the same pose a step on, with legs taking each other's places.
  const moved = (s: any, n: number) => ({ body: { ...s.body, p: [s.body.p[0] + n * RUN, s.body.p[1], s.body.p[2] + n * rise], yaw: s.body.yaw + n * T / 3 }, legs: [0, 1, 2].map((k) => s.legs[(k + n + 3) % 3]) });
  const all = [moved(states[M - 1], -1), ...states.slice(0, M), moved(states[0], 1)], at = [-seconds[M - 1], ...times.slice(0, M + 1)];
  const feetDown = (i: number) => [0, 1, 2].filter((k) => path[i + k * M].planted);
  const moments = all.map((state, j) => ({ state, down: feetDown((j - 1 + M) % M) }));
  const off = misses(d, moments, at); let off2 = 0;
  for (const m of off) if (m) { const v = Math.abs(m.by); off2 = Math.max(off2, v); note('balance', v / 0.004 - 0.75); if (m.along) note('light wheel', Math.abs(m.along.by) / 0.03); }
  const peak: Record<string, number> = { yaw: 0, slide: 0, drive: 0, slideSpeed: 0 };
  for (let j = 1; j <= M; j++) {
    const loads = loadsAt(d, [all[j - 1], all[j], all[j + 1]], [at[j] - at[j - 1], at[j + 1] - at[j]], moments[j].down);
    for (const l of loads.legs) { peak.yaw = Math.max(peak.yaw, Math.abs(l.yaw)); peak.slide = Math.max(peak.slide, Math.abs(l.slide)); peak.drive = Math.max(peak.drive, Math.abs(l.drive)); }
    note('grip', (loads.grip - 0.4) / 0.2);
    for (let k = 0; k < 3; k++) peak.slideSpeed = Math.max(peak.slideSpeed, Math.abs(all[j + 1].legs[k].slide - all[j].legs[k].slide) / (at[j + 1] - at[j]));
    if (moments[j].down.length === 2) { const ft = moments[j].down.map((k) => footPose(d, all[j], k)); const { leverage } = footing(d, all[j], ft.map((f) => f.point), ft.map((f) => f.heading)); note('leverage', (0.5 - Math.abs(leverage[0]) - Math.abs(leverage[1])) / 0.2); }
  }
  note('arm load', (peak.yaw / 6 - 1) * 2);
  const hits: Record<string, number> = {}; const G = 0.02;
  for (let i = 0; i < M; i++) {
    const s = states[i], r = validate(d, world, s, G);
    for (const v of r.violations) if (v.depth) { note('gap', 1 + v.depth / G); hits[v.message] = Math.max(hits[v.message] ?? 0, Math.round(v.depth * 1000)); }
    if (r.closest) note('gap', 1 - r.closest.distance / G);
    for (const k of feetDown(i)) { if (!r.wheels[k].planted) { const f = path[i + k * M]; note('tread', 1 + Math.abs(f.x - x0 - c) / 0.02 * 0.2); } note('off its tread', (Math.abs(path[i + k * M].x - x0 - c) - ONTO) / 0.02); }
  }
  report?.({ total: total, travel: d.limits.slide[1] - d.limits.slide[0], slide: d.limits.slide, h, arm: R, swing, above: aboveHub(d, states[0]).height, kg: weight(d) / 9.81, peak, offBalance: off2, worst: Object.fromEntries(Object.entries(worst).filter(([, v]) => v > 0)), hits });
  return Object.values(worst).reduce((t, v) => { const c = Math.max(0, v) ** 2; return t + c / (1 + c / 60); }, 0) + total + x.reduce((t, v) => t + 10 * Math.max(0, -v, v - 1) ** 2, 0);
}
for (let seed = from; seed < from + seeds; seed++) {
  const random = mulberry32(seed); let best = { x: Array.from({ length: FLAT }, () => 0.5 + 0.5 * (random() - 0.5)), cost: Infinity };
  for (const [sigma, evaluations] of [[0.25, 20000], [0.08, 18000]]) { const r = minimise((x) => cost(x), best.x, { sigma, evaluations, random, population: 32 }); if (r.cost < best.cost) best = r; }
  if (best.cost > 0.6) { console.log(`seed ${seed}: sketch ${best.cost.toFixed(2)}, not carried on`); continue; }
  const two = { x: [...best.x, 0.5, 0.6, 0.6, 0.4, 0.2, 0.2], cost: Infinity }; let found = two; const sketch = best.cost;
  for (const [sigma, evaluations] of [[0.06, Number(process.env.EVALS ?? 9000)], [0.02, Number(process.env.EVALS ?? 9000) / 2]]) { const r = minimise((x) => real(x), found.x, { sigma, evaluations, random, population: 26 }); if (r.cost < found.cost) found = r; }
  real(found.x, (o) => { console.log(`seed ${seed}: sketch ${sketch.toFixed(2)}, 3D ${found.cost.toFixed(2)} ${JSON.stringify(o, (_, v) => (typeof v === 'number' ? +v.toFixed(3) : v))}`); });
  writeFileSync(`${W()}/joint/real_${kind}_${seed}.json`, JSON.stringify({ x: found.x, cost: found.cost }));
}
