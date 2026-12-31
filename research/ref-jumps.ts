// Where a course's stepping reference jumps: hub moves between frames far larger than its speed allows.
import { readFileSync } from 'node:fs';
import { COURSES } from '../src/core/courses';
import { makePlan, planAt } from '../src/core/plan';
import { reference } from '../src/core/reference';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';
await initCollision();
const through = JSON.parse(readFileSync('src/core/through.json', 'utf8'));
for (const name of (process.env.COURSES ?? 'Over a door sill').split(',')) {
  const p = makePlan(COURSES[name as keyof typeof COURSES] as never, { ...strides, through });
  const at = (s: number) => planAt(p, s).time;
  const end = p.poses[p.poses.length - 1].time;
  const from = Math.max(0, at(p.stepping[0][0]) - 1), to = Math.min(end, at(p.stepping[p.stepping.length - 1][1]) + 1);
  const r = reference(p, from, to);
  const jumps: string[] = [];
  for (let k = 1; k < r.frames.length; k++) {
    const a = r.frames[k - 1].p, b = r.frames[k].p;
    const v = Math.hypot(b[0] - a[0], b[1] - a[1]) * r.rate;
    if (v > 1) jumps.push(`frame ${k} (${(from + k / r.rate).toFixed(2)} s): ${v.toFixed(2)} m/s, ${a.map((x) => x.toFixed(3))} -> ${b.map((x) => x.toFixed(3))}`);
  }
  console.log(`${name}: plan ends ${end.toFixed(2)} s, window ${from.toFixed(2)}-${to.toFixed(2)}, ${r.frames.length} frames; last stepping ends at ${at(p.stepping[p.stepping.length - 1][1]).toFixed(2)}\n  ${jumps.slice(0, 6).join('\n  ') || 'no jumps'}`);
}
