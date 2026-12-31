/**
 * Runs the learned follower (training/policies/yard.json) in Rapier, which it never trained in, on "Pirouette on the
 * floor": from shortly before the first wheel lifts to shortly after the last lands, shoved now and then as in training. Then
 * the rule-based driver, from the same moment of the plan with the same shoves, for comparison.
 *
 *   npm run research -- pirouette
 *
 * With COURSE=<name>, a course from courses.ts stepped through, which the yard's policy never trained on.
 * With LANE=<number>, the same for that lane of the training yard (src/core/yard.ts, stepping through as src/core/through.json
 * says).
 *
 * Environment: RUNS (default 30), SENSE (`real` by default; `perfect` for none) for the learned driver, RULES_SENSE (`perfect`
 * by default) for the rules, SHOVE (largest, m/s; 0.15), SEED, POLICY, FLEX=draft (and STIFF, PLAY) for arms and shin that
 * bend, STEADY and SMOOTH for the rules as in shoves.ts (with bending parts they want STEADY=2000 SMOOTH=0.02), WHO=learned or rules for only one (RULES=0 is WHO=learned), SHOW=1 to print each second.
 */
import { readFileSync } from 'node:fs';
import { COURSES } from '../src/core/courses';
import { PlanDriver } from '../src/core/driver';
import { parseFlex, scaleFlex } from '../src/core/flex';
import { exitOf } from '../src/core/exercises';
import { LearnedFollower, type Policy } from '../src/core/learned';
import { STRENGTH, defaultSettings } from '../src/core/motors';
import { PhysicsSim } from '../src/core/physics-sim';
import { makePlan, planAt } from '../src/core/plan';
import { PIROUETTE, reference, sAt, stretch } from '../src/core/reference';
import { ERRORLESS, Sensors, parseSensing } from '../src/core/sensing';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';
import { wrap } from '../src/core/math';
import { LANES, settleYard, yardPlan } from '../src/core/yard';
import { makeCourse, type Course } from '../src/core/course';

await initCollision();
const who = (process.env.WHO ?? (process.env.RULES === '0' ? 'learned' : 'both')) as 'learned' | 'rules' | 'both';
const lane = process.env.LANE === undefined ? null : Number(process.env.LANE);
/** COURSE=<name>: a course from courses.ts the learned driver never trained on, stepping through. */
const named = process.env.COURSE as keyof typeof COURSES | undefined;
const policy = who === 'rules' ? (null as unknown as Policy) : (JSON.parse(readFileSync(process.env.POLICY ?? 'training/policies/yard.json', 'utf8')) as Policy);
const d = strides.design;
if (lane !== null) settleYard(strides, JSON.parse(readFileSync('src/core/through.json', 'utf8')));
const course = named ? COURSES[named] : lane === null ? COURSES['Pirouette on the floor'] : LANES[lane].course;
const settings = defaultSettings();
const through = JSON.parse(readFileSync('src/core/through.json', 'utf8'));
const { plan, reference: ref } = named ? steppingThrough(course as never) : lane === null
  ? (() => { const p = makePlan(course as never, strides); return { plan: p, reference: reference(p, PIROUETTE[0], PIROUETTE[1]) }; })()
  : yardPlan(lane, strides, through);
/** A course stepped through, from a second before the first step until it has stopped, as in the yard. */
function steppingThrough(c: Course) {
  const p = makePlan(c, { ...strides, through });
  if (p.problems.length) throw new Error(p.problems[0]);
  const at = (s: number) => planAt(p, s).time;
  const [from, stopped] = stretch(p);
  // CUT=1: end a second after the last step, still rolling, as before 30 December 2026.
  return { plan: p, reference: reference(p, from, process.env.CUT ? Math.min(stopped - 0.5, at(p.stepping[p.stepping.length - 1][1]) + 1) : stopped) };
}
const window = [ref.from, ref.from + (ref.frames.length - 1) / ref.rate];
const [s0, s1] = window.map((t) => sAt(plan, t));
const start = planAt(plan, s0).state;
const runs = Number(process.env.RUNS ?? 30);
const sense = (v: string | undefined, fallback: string) => ((v ?? fallback) === 'perfect' ? ERRORLESS : parseSensing(v ?? fallback)!);
const learnedSensing = sense(process.env.SENSE, 'real'), rulesSensing = sense(process.env.RULES_SENSE, 'perfect');
const most = Number(process.env.SHOVE ?? 0.15);
const seed = Number(process.env.SEED ?? 1);
const drafted = parseFlex(process.env.FLEX);
const flex = drafted && scaleFlex(drafted, Number(process.env.STIFF ?? 1), process.env.PLAY ? (Number(process.env.PLAY) * Math.PI) / 180 : undefined);
const dt = 1 / ref.rate;

function shoves(run: number) {
  let a = (seed * 7919 + run) >>> 0;
  const random = () => {
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  const out: { at: number; push: [number, number, number] }[] = [];
  for (let t = 0.5 + 2.5 * random(); t < 20; t += 1.5 + 2.5 * random()) {
    const size = most * random(), angle = 2 * Math.PI * random(), turn = -0.5 + random();
    out.push({ at: t, push: [size * Math.cos(angle), size * Math.sin(angle), turn] });
  }
  return most > 0 ? out : [];
}

interface Outcome { ok: boolean; why: string; far: number; time: number; strain: number; steps: number; rms: number; shook: number; bumped: string }

function drive(run: number, who: 'learned' | 'rules'): Outcome {
  const sim = new PhysicsSim(d, course, start, settings.motors, undefined, undefined, flex);
  const eyes = new Sensors(who === 'learned' ? learnedSensing : rulesSensing, seed * 1000 + run);
  const learned = who === 'learned' ? new LearnedFollower(d, policy, ref, makeCourse(process.env.SENSE_NO_STAIRS ? { ...(course as Course), stairs: { ...(course as Course).stairs, risers: 0 } } : course as Course).heightAt, exitOf(ref)) : null;
  const rules = who === 'rules' ? new PlanDriver(d, settings, plan, true) : null;
  if (rules) {
    if (process.env.STEADY) rules.steady = Number(process.env.STEADY);
    if (process.env.SMOOTH) rules.smoothing = Number(process.env.SMOOTH);
    rules.s = s0;
    (rules as any).last = (rules as any).target(s0);
  }
  const pushes = shoves(run);
  let far = 0, strain = 0, steps = 0, rms = 0, shook = 0, shakes = 0, why = '', bumped = '';
  let before: number[] | null = null;
  let t = 0;
  const limit = (window[1] - window[0]) + (rules ? 6 : 0);
  while (t < limit) {
    if (pushes.length && t >= pushes[0].at) sim.push(pushes.shift()!.push);
    const seen = eyes.read(sim.senses(), dt, sim.pressing);
    if (learned && process.env.DUMP && process.env.DUMP.split(',').map(Number).includes(learned.frame)) {
      const o = (learned as any).observe(seen) as number[];
      const z = o.map((x, i) => (x - policy.mean[i]) / policy.std[i]);
      console.log(`  dump frame ${learned.frame}: big ${z.map((v, i) => [i, v] as const).filter(([, v]) => Math.abs(v) > 3).map(([i, v]) => i + ':' + v.toFixed(1)).join(' ')}`);
      console.log(`    ground ${[0, 1, 2].map((l) => o.slice(69 + 9 * l, 78 + 9 * l).map((x) => (x * 1000).toFixed(0)).join(' ')).join(' | ')}`);
    }
    const k = learned ? learned.frame : 0;
    sim.step(learned ? learned.act(seen) : rules!.act(seen, dt), dt);
    t += dt;
    steps++;
    if (sim.efforts.some((e) => Math.abs(e.yaw) >= 0.95 * STRENGTH.yaw || Math.abs(e.elbow) >= 0.95 * STRENGTH.elbow)) strain++;
    for (const e of sim.efforts) rms += (e.yaw / STRENGTH.yaw) ** 2 / 2 + (e.elbow / STRENGTH.elbow) ** 2 / 2;
    const { body, velocity } = sim.senses();
    if (learned && k > 0 && k + 2 < ref.frames.length) {
      // The hub's acceleration, other than the plan's.
      const [a, b, c] = [k, k + 1, k + 2].map((i) => ref.frames[i].p);
      if (before) { shook += [0, 1].reduce((s, i) => s + ((velocity[i] - before![i]) * ref.rate - (c[i] - 2 * b[i] + a[i]) * ref.rate ** 2) ** 2, 0); shakes++; }
      before = [...velocity];
    }
    const want = learned ? ref.frames[Math.min(k + 1, ref.frames.length - 1)] : { p: rules!.expected.p, yaw: rules!.expected.yaw, lift: planAt(plan, rules!.s).feet.map((f) => (f.planted ? 0 : 1)) };
    const away = Math.hypot(body.p[0] - want.p[0], body.p[1] - want.p[1]);
    far = Math.max(far, away);
    if (process.env.SHOW_FROM && t >= Number(process.env.SHOW_FROM)) console.log(`  ${t.toFixed(3)} frame ${k} hub ${body.p.map((x) => x.toFixed(3))} want ${want.p.map((x) => x.toFixed(3))} yaw ${body.yaw.toFixed(3)} want ${want.yaw.toFixed(3)} press ${sim.pressing.map((p) => p.toFixed(0)).join(' ')}`);
    if (process.env.SHOW && Math.abs(t - Math.round(t)) < dt / 2) console.log(`  ${who} ${t.toFixed(1)} s away ${(away * 1000).toFixed(0)} mm tilt ${(body.pitch * 57.3).toFixed(1)} ${(body.roll * 57.3).toFixed(1)} press ${sim.pressing.map((p) => p.toFixed(0)).join(' ')}`);
    const knock = sim.bumps()[0];
    if (knock) bumped ||= `${knock.part} at ${t.toFixed(1)} s`;
    if (Math.max(Math.abs(body.pitch), Math.abs(body.roll)) > 0.5) { why = `fell at ${t.toFixed(2)} s`; break; }
    if (learned && sim.pressing.some((p, leg) => p > 5 && want.lift[leg] > 0.03)) { why = `put a wheel down early at ${t.toFixed(2)} s`; break; }
    if (learned && (away > 0.25 || Math.abs(wrap(want.yaw - body.yaw)) > 0.5)) { why = `lost its place at ${t.toFixed(2)} s`; break; }
    if (learned?.finished || (rules && rules.s >= s1)) break;
  }
  if (!why && rules && rules.s < s1) why = 'too slow';
  if (!why && !sim.pressing.every((p) => p > 1)) why = 'not on three wheels at the end';
  sim.free();
  return { ok: !why, why, far, time: t, strain, steps, rms, shook: shook / Math.max(1, shakes), bumped };
}

if (named) console.log(`${named}, never trained on: ${window[0].toFixed(1)} to ${window[1].toFixed(1)} s of its plan`);
if (lane !== null) console.log(`${LANES[lane].name}: ${window[0].toFixed(1)} to ${window[1].toFixed(1)} s of its plan`);
for (const driver of who === 'both' ? ['learned', 'rules'] as const : [who]) {
  const results: Outcome[] = [];
  for (let run = 0; run < runs; run++) {
    const r = drive(run, driver);
    results.push(r);
    if (!r.ok || runs <= 10) console.log(`${driver} run ${run + 1}: ${r.ok ? 'through' : r.why}, furthest from the plan ${(r.far * 1000).toFixed(0)} mm`);
  }
  const ok = results.filter((r) => r.ok);
  const far = results.map((r) => r.far).sort((a, b) => a - b);
  const steps = results.reduce((s, r) => s + r.steps, 0);
  console.log(`${driver}: got through ${ok.length} of ${runs}, ${ok.filter((r) => !r.bumped).length} without touching anything; furthest from the plan's hub: median ${(far[runs >> 1] * 1000).toFixed(0)} mm, worst ${(far[runs - 1] * 1000).toFixed(0)} mm; `
    + `time ${(ok.reduce((s, r) => s + r.time, 0) / Math.max(1, ok.length)).toFixed(2)} s; arms at 95% of strength ${((100 * results.reduce((s, r) => s + r.strain, 0)) / steps).toFixed(1)}% of the time, `
    + `${driver === 'learned' ? `shaking ${Math.sqrt(results.reduce((s, r) => s + r.shook, 0) / runs).toFixed(2)} m/s2, ` : ''}rms ${Math.sqrt(results.reduce((s, r) => s + r.rms, 0) / steps / 3).toFixed(2)}`);
}
