// fuzz.mts seed count: random courses, planned and (every third) driven with pushes and height errors
import { mulberry32 } from '../tools/cmaes';
import { strides as set } from '../src/core/stride-set';
import { defaultStairs } from '../src/core/stairs';
import { topEdge, type Course } from '../src/core/course';
import { makePlan } from '../src/core/plan';
import { PlanDriver } from '../src/core/driver';
import { defaultSettings } from '../src/core/motors';
import { RobotSim } from '../src/core/robot-sim';
import { initCollision, validate } from '../src/core/validate';
await initCollision();
const seed = Number(process.argv[2]), count = Number(process.argv[3]);
const tally: Record<string, number> = {};
const add = (k: string) => { tally[k] = (tally[k] ?? 0) + 1; };
for (let i = 0; i < count; i++) {
  const r = mulberry32(seed * 1000 + i); const u = (a: number, b: number) => a + (b - a) * r();
  const kinds = (process.argv[4] ?? 'stairs,over,platform,both').split(','); const kind = kinds[Math.floor(u(0, kinds.length))];
  const stairs = { ...defaultStairs(), rise: u(0.05, 0.19685), run: u(set.steps[0].run, set.steps.at(-1)!.run), risers: Math.floor(u(2, 9)), width: u(0.9144, 2.2), wallRight: r() < 0.5, wallLeft: r() < 0.5, railRight: r() < 0.5, railLeft: r() < 0.5 };
  const top = topEdge(stairs); const w = Math.max(0, stairs.width / 2 - 0.36);
  const longest = set.over.depth;
  const course: Course = { stairs, boxes: [], path: [] };
  const a1 = u(-1, 1), a2 = u(-1, 1);
  if (kind === 'stairs' || kind === 'both') course.path = [[-2.4, u(-w, w) + 1.5 * a1], [-0.7, u(-w, w)], [top + 0.7, u(-w, w)], [top + 2.6, u(-w, w) + 1.5 * a2]];
  if (kind === 'over') { course.boxes = [{ x: -2, y: u(-0.3, 0.3), depth: u(0.01, longest), width: u(0.1, 1.5), height: u(0.01, 0.15), yaw: u(-1.5, 1.5) }]; course.path = [[-3.7, u(-1, 1)], [-0.4, u(-1, 1)]]; }
  if (kind === 'platform') { course.boxes = [{ x: -3, y: 0, depth: u(1.1, 2), width: u(1.2, 2), height: u(0.02, 0.19), yaw: u(-0.5, 0.5) }]; course.path = [[-5.4, u(-0.3, 0.3)], [-0.6, u(-0.3, 0.3)]]; }
  if (kind === 'both') course.boxes = [{ x: top + 2, y: u(-0.5, 0.5), depth: u(0.02, longest), width: u(0.3, 1.2), height: u(0.02, 0.12), yaw: u(-1, 1) }];
  if (kind === 'both') course.path.push([top + 3.7, u(-1, 1)]);
  if (r() < 0.5) course.path.reverse();
  const plan = makePlan(course, set);
  const bad = plan.poses.filter((p) => p.problems.length);
  const tag = JSON.stringify(course);
  if (plan.problems.length) { add(`${kind} refused`); console.log(kind, seed, i, 'REFUSED', plan.problems[0]); continue; }
  if (bad.length) { add(`${kind} plan bad`); console.log(kind, seed, i, `BAD ${bad.length}/${plan.poses.length}`, [...new Set(bad.flatMap((b) => b.problems))].slice(0, 3).join(' | '), `gap ${Math.round(1000 * Math.min(...plan.poses.map((p) => p.gap ?? 0.06)))}`, tag); continue; }
  add(`${kind} plan ok`);
  if (i % 3) continue;
  const st = defaultSettings(); const driver = new PlanDriver(set.design, st, plan);
  const sim = new RobotSim(set.design, { ...course, stairs: { ...stairs, rise: stairs.rise + (stairs.rise < 0.19 ? u(-0.005, 0.005) : 0) } }, plan.poses[0].state, st.motors);
  let t = 0, n = 0; const hits = new Set<string>(); let next = u(0.5, 2); let pushed = 0;
  for (; !driver.finished && t < 120; t += 1 / 120) {
    if (i % 2 === 0 && driver.s > next) { next += u(0.5, 1.5); pushed++; const a = u(0, 6.28); sim.push([0.025 * Math.cos(a), 0.025 * Math.sin(a), u(-0.05, 0.05)]); }
    sim.step(driver.act(sim.senses(), 1 / 120), 1 / 120);
    if (n++ % 6 === 0) for (const v of validate(set.design, sim.world, sim.state, 0.002).violations) hits.add(v.message);
  }
  const what = `${pushed ? 'pushed ' : ''}drive`;
  if (!driver.finished) { add(`${what} STUCK`); console.log(kind, seed, i, 'STUCK', driver.s.toFixed(2), driver.doing, tag); }
  else if (hits.size) { add(`${what} hits`); console.log(kind, seed, i, what, 'HITS', [...hits].slice(0, 3).join(' | ')); }
  else add(`${what} ok`);
}
console.log('TALLY', JSON.stringify(tally));
