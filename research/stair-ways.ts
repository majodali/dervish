// Which ways up and down stairs plan cleanly, and how long they take, by tread depth: the pirouette, and stepping through
// every riser. stair-ways [rise in m] ; THROUGH=params.json for other stepping-through settings.
import { readFileSync } from 'node:fs';
import { COURSES } from '../src/core/courses';
import { planOnce } from '../src/core/plan';
import { strides } from '../src/core/stride-set';
import { topEdge } from '../src/core/course';
import { initCollision } from '../src/core/validate';
await initCollision();
const rise = Number(process.argv[2] ?? 0.18);
const through = JSON.parse(readFileSync(process.env.THROUGH ?? 'src/core/through.json', 'utf8'));
const base = COURSES['Up the stairs'].stairs;
for (const run of (process.env.RUNS ?? '0.229,0.254,0.28,0.33,0.4,0.5,0.6,0.8,1.0,1.2').split(',').map(Number)) {
  const stairs = { ...base, rise, run };
  const top = topEdge(stairs);
  const row = [`run ${Math.round(run * 1000)} mm`];
  for (const way of ['up', 'down']) {
    const path: [number, number][] = way === 'up' ? [[-2, 0], [top + 2, 0]] : [[top + 2, 0], [-2, 0]];
    for (const [name, set] of [['pirouette', strides], ['through', { ...strides, through, deep: through, throughStairs: true }]] as const) {
      const p = planOnce({ stairs, boxes: [], path }, set);
      const t = p.poses.length ? p.poses[p.poses.length - 1].time : 0;
      row.push(`${way} ${name}: ${p.problems.length ? 'NO (' + p.problems[0].slice(0, 70) + ')' : t.toFixed(1) + ' s'}`);
    }
  }
  console.log(row.join(' | '));
}
