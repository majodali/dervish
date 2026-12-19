import { readFileSync } from 'node:fs';
import { COURSES } from '../src/core/courses';
import { makePlan } from '../src/core/plan';
import { defaultStairs } from '../src/core/stairs';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';
await initCollision();
const set: any = { ...strides, over: JSON.parse(readFileSync(process.argv[2], 'utf8')) }, stairs = { ...defaultStairs(), wallRight: true, risers: 4 };
const box = (b: object, path: number[][]) => ({ stairs, boxes: [{ x: -2, y: 0, depth: 0.05, width: 1, height: 0.05, yaw: 0, ...b }], path });
const A = [[-3.6, 0], [-0.6, 0]], D = [[-4.6, 0], [-0.6, 0]], deep = (depth: number, yaw: number) => box({ x: -2.6, depth, width: 2.2, height: 0.15, yaw }, D);
const all: [string, any][] = [['sill', COURSES['Over a door sill']], ['angle', COURSES['Over something at an angle']], ['house', COURSES['Around the house']], ['thin', box({ depth: 0.03, yaw: 0.95 }, A)], ['deep100', deep(0.1, 0)], ['deep100@37', deep(0.1, 0.65)], ['deep70@54', deep(0.07, -0.95)],
  ['50x50', deep(0.05, 0)], ['50@20', deep(0.05, 0.35)], ['50@-20', deep(0.05, -0.35)], ['100@-37', deep(0.1, -0.65)]];
let total = 0; const why = new Map<string, number>();
const parts = all.map(([name, c]) => { const p = makePlan(c, set), bad = p.poses.filter((q) => q.problems.length); total += bad.length + p.problems.length * 100; for (const q of bad) for (const x of new Set(q.problems)) { const k = `${name}: ${x.replace(/\d+ mm/, 'n mm').replace(/Leg [ABC]/, 'Leg').replace(/leg [ABC]/g, 'leg')}`; why.set(k, (why.get(k) ?? 0) + 1); } return `${name} ${p.problems.length ? 'REFUSED ' : ''}${bad.length}`; });
console.log(`${String(total).padStart(5)} ${process.argv[2].split('/').pop()} | ${parts.join(', ')} | ${[...why].sort((a, b) => b[1] - a[1]).slice(0, 4).map(([k, n]) => `${k} x${n}`).join('; ')}`);
