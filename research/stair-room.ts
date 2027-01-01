/**
 * Where plans for stairs have least room: for each flight, the nearest each kind of part comes to each kind of surface, up and down.
 *   npm run research -- stair-room [set.json] [run,run,...] [rise,rise,...]
 */
import { readFileSync } from 'node:fs';
import { makeCourse, topEdge } from '../src/core/course';
import { footPose, type RobotState } from '../src/core/kinematics';
import { makePlan } from '../src/core/plan';
import { defaultSettings } from '../src/core/motors';
import { defaultStairs } from '../src/core/stairs';
import { strides } from '../src/core/stride-set';
import type { StrideSet } from '../src/core/strides';
import { robotParts } from '../src/core/parts';
import { SEARCH, contact, initCollision, restsOn, standsOn, type World } from '../src/core/validate';
await initCollision();
const [file, runs = '0.229,0.241,0.254,0.28,0.305,0.33', rises = '0.1,0.15,0.19685'] = process.argv.slice(2);
const set: StrideSet = file && file !== '-' ? JSON.parse(readFileSync(file, 'utf8')) : strides;
for (const run of runs.split(',').map(Number)) for (const rise of rises.split(',').map(Number)) {
  const stairs = { ...defaultStairs(), risers: 5, run, rise, wallLeft: false, wallRight: false, railLeft: false, railRight: false };
  const course = { stairs, boxes: [], path: [[-2, 0], [topEdge(stairs) + 2, 0]] as [number, number][] };
  const plan = makePlan(course, set, defaultSettings()), world = makeCourse(course);
  const least = new Map<string, { gap: number; n: number; at: string }>();
  let under10 = 0, under20 = 0, stepping = 0;
  for (const p of plan.poses) {
    if (!p.feet || p.feet.every((f) => f.planted)) continue;
    stepping++;
    let pose = 1;
    for (let leg = 0; leg < 3; leg++) {
      // One leg at a time, so that one leg's nearness doesn't hide another's.
      const c = nearest(p.state, leg, world);
      if (!c) continue;
      pose = Math.min(pose, c.distance);
      const f = p.feet[leg], key = `${c.part} to ${c.other}, ${f.planted ? 'standing' : 'in the air'}`;
      const l = least.get(key) ?? { gap: 1, n: 0, at: '' };
      if (c.distance < 0.02) l.n++;
      if (c.distance < l.gap) { l.gap = c.distance; l.at = f.planted ? '' : `at ${f.done.toFixed(2)} of its swing`; }
      least.set(key, l);
    }
    if (pose < 0.01) under10++;
    if (pose < 0.02) under20++;
  }
  console.log(`${(1000 * rise).toFixed(0)} by ${(1000 * run).toFixed(0)}: ${plan.problems[0] ?? 'ok'}; under 10 mm ${((100 * under10) / stepping).toFixed(0)}%, under 20 mm ${((100 * under20) / stepping).toFixed(0)}% of stepping`);
  for (const [k, l] of [...least].sort((a, b) => a[1].gap - b[1].gap).slice(0, 5)) console.log(`   ${(1000 * l.gap).toFixed(1)} mm ${k} ${l.at} (${((100 * l.n) / stepping).toFixed(0)}% under 20)`);
}
/** The nearest that leg comes to the stairs, other than its wheel to what it stands on, as legRoom measures it. */
function nearest(state: RobotState, leg: number, world: World) {
  let best: { part: string; other: string; distance: number } | null = null;
  const foot = footPose(set.design, state, leg).point;
  for (const a of robotParts(set.design, state)) if (a.leg === leg) for (const o of world.obstacles) {
    if (a.link === 'wheel' && restsOn(o, foot) !== null) continue;
    const c = contact(a, o, SEARCH);
    if (c && !(a.link === 'wheel' && standsOn(o, foot, c)) && (!best || c.distance < best.distance)) best = { part: a.link, other: o.kind, distance: c.distance };
  }
  return best;
}
