// What goes wrong when stepping through stairs: the problems in a plan's poses, counted. stair-problems <params.json> <run> [up|down]
import { readFileSync } from 'node:fs';
import { COURSES } from '../src/core/courses';
import { planOnce } from '../src/core/plan';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';
await initCollision();
const deep = JSON.parse(readFileSync(process.argv[2], 'utf8'));
const run = Number(process.argv[3] ?? 0.4);
const stairs = { ...COURSES['Up the stairs'].stairs, run, risers: 3 };
const top = (stairs.risers - 1) * run;
const path: [number, number][] = process.argv[4] === 'down' ? [[top + 2, 0], [-2, 0]] : [[-2, 0], [top + 2, 0]];
const plan = planOnce({ stairs, boxes: [], path }, { ...strides, deep, throughStairs: true });
const counts = new Map<string, number>();
for (const p of plan.poses) for (const q of p.problems) { const k = q.replace(/[0-9.]+ ?(mm|°)/g, 'N$1'); counts.set(k, (counts.get(k) ?? 0) + 1); }
console.log(plan.problems, plan.poses.length, [...counts].sort((a, b) => b[1] - a[1]).slice(0, 8));
