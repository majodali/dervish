/**
 * How steady the hub is, in the plans and as the learned driver carries them out in Rapier, unshoved. The upper body wants it to go
 * straight at a constant speed, so this measures its acceleration over a tenth of a second (from its position; the plan's and the
 * robot's alike), from just before the first wheel lifts until just after the last lands, or all along if none does.
 *   STAGE="up stairs" [COUNT=12] [SEED=7000] [POLICY=policy.json] [SENSE=perfect] [FLEX=draft] node steady.mjs
 * Prints a line of JSON for each exercise.
 */
import { readFileSync } from 'node:fs';
import { makeCourse } from '../src/core/course';
import { courseOf, exercises, type Stage } from '../src/core/exercises';
import { parseFlex } from '../src/core/flex';
import { ZERO_JOINTS } from '../src/core/kinematics';
import { LearnedFollower, type Policy } from '../src/core/learned';
import { defaultSettings } from '../src/core/motors';
import { PhysicsSim } from '../src/core/physics-sim';
import { ERRORLESS, REALISTIC, Sensors } from '../src/core/sensing';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';

await initCollision();
await PhysicsSim.init?.();
const d = strides.design, RATE = 120;
/** Half the window an acceleration is fitted over, frames; slower than this counts as calm, m/s2. */
const HALF = 6, CALM = 0.1;
const policy = JSON.parse(readFileSync(process.env.POLICY ?? 'training/policies/basics.json', 'utf8')) as Policy;
const stage = process.env.STAGE as Stage, count = Number(process.env.COUNT ?? 12), seed = Number(process.env.SEED ?? 7000);

/** Acceleration at each sample: of the parabola that fits best around it. */
function bend(x: number[]): number[] {
  const ks = Array.from({ length: 2 * HALF + 1 }, (_, i) => i - HALF), m2 = ks.reduce((s, k) => s + k * k, 0) / ks.length;
  const w = ks.map((k) => k * k - m2), by = ks.reduce((s, k, i) => s + w[i] * k * k, 0);
  return x.map((_, i) => (i < HALF || i >= x.length - HALF ? 0 : (2 * RATE * RATE * w.reduce((s, v, j) => s + v * x[i + ks[j]], 0)) / by));
}
export function steadiness(p: number[][], yaw: number[], [a, b]: [number, number]) {
  const [ax, ay, az, turn] = [0, 1, 2].map((k) => bend(p.map((q) => q[k]))).concat([bend(yaw)]);
  const [from, to] = [Math.max(HALF, a), Math.min(p.length - HALF - 1, b)], n = Math.max(1, to - from + 1);
  const at = Array.from({ length: n }, (_, i) => from + i), flat = at.map((i) => Math.hypot(ax[i], ay[i])), up = at.map((i) => Math.abs(az[i]));
  const rms = (v: number[]) => Math.sqrt(v.reduce((s, x) => s + x * x, 0) / n), most = (v: number[]) => v.reduce((s, x) => Math.max(s, x), 0);
  // How far it strays to either side of a straight line from where it is at the start to where it is at the end, and its speeds.
  const [s, e] = [p[from], p[to]], length = Math.hypot(e[0] - s[0], e[1] - s[1]);
  const side = at.map((i) => (length > 0.3 ? ((p[i][0] - s[0]) * (e[1] - s[1]) - (p[i][1] - s[1]) * (e[0] - s[0])) / length : 0));
  const speed = at.map((i) => Math.hypot(p[i + 3][0] - p[i - 3][0], p[i + 3][1] - p[i - 3][1]) * RATE / 6).sort((x, y) => x - y);
  return { flat: rms(flat), flatMost: most(flat), up: rms(up), upMost: most(up), turn: rms(at.map((i) => turn[i])), calm: at.filter((_, j) => Math.hypot(flat[j], up[j]) < CALM).length / n,
    wander: length > 0.3 ? most(side) - Math.min(...side) : null, slow: speed[Math.floor(n * 0.05)], fast: speed[Math.floor(n * 0.95)], mean: speed.reduce((x, y) => x + y, 0) / n, seconds: n / RATE };
}

exercises(d, stage, count, seed).forEach((x, index) => {
  const ref = x.reference, { frames } = ref, course = courseOf(x), first = frames[0];
  const lifted = frames.flatMap((f, i) => (f.planted.every(Boolean) ? [] : [i]));
  const span: [number, number] = lifted.length ? [lifted[0] - 30, lifted[lifted.length - 1] + 30] : [0, x.exit.frame];
  const row: Record<string, unknown> = { stage, name: x.name, plan: steadiness(frames.map((f) => f.p), frames.map((f) => f.yaw), span) };
  const start = { body: { p: first.p, yaw: first.yaw, pitch: 0, roll: 0 }, legs: first.joints.map(([yaw, elbow, slide, steer]) => ({ ...ZERO_JOINTS, yaw, elbow, slide, steer })) };
  const sim = new PhysicsSim(d, course, start, defaultSettings().motors, undefined, undefined, parseFlex(process.env.FLEX));
  const v = [0, 1].map((k) => (frames[1].p[k] - first.p[k]) * ref.rate);
  if (Math.hypot(...v) > 0.01) sim.push([v[0], v[1], 0]);
  const eyes = new Sensors(process.env.SENSE === 'perfect' ? ERRORLESS : REALISTIC, 31 * seed + index), driver = new LearnedFollower(d, policy, ref, makeCourse(course).heightAt, x.exit);
  const p: number[][] = [], yaw: number[] = [];
  for (let k = 0; k <= Math.min(frames.length - 3, span[1] + HALF); k++) {
    const { body } = sim.senses();
    p.push([...body.p]);
    yaw.push(yaw.length ? yaw[yaw.length - 1] + Math.atan2(Math.sin(body.yaw - yaw[yaw.length - 1]), Math.cos(body.yaw - yaw[yaw.length - 1])) : body.yaw);
    if (sim.fallen) { row.fell = k / RATE; break; }
    sim.step(driver.act(eyes.read(sim.senses(), 1 / RATE, sim.pressing)), 1 / RATE);
  }
  // The start, with its push, isn't the driver's doing.
  row.driven = steadiness(p, yaw, [Math.max(span[0], 30), Math.min(span[1], p.length - 1)]);
  sim.free();
  console.log(JSON.stringify(row));
});
