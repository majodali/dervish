/**
 * Writes the basic exercises (src/core/exercises.ts) for training: training/models/basics.*, and basics-test.* drawn with
 * another seed and never trained on. Run: npm run basics, after npm run mjcf (it adds to robot.json).
 * What it draws stays in training/models/.basics-*; with KEEP=1 it uses those again and draws only what is missing. Only right if
 * src/core/exercises.ts hasn't changed since for those stages.
 * It also writes <name>-room.bin: how much room each leg has at each frame, mm, from ROOM_STEP frames to the next the least of the two.
 * With DRAW=1 it only draws, and leaves the files training reads as they were, for when a run is about to load them.
 * With a stage's number, `train` or `test`, and a chunk's number, it only works out those exercises, for the run that asked.
 */
import { spawn } from 'node:child_process';
import { closeSync, existsSync, openSync, readFileSync, writeFileSync, writeSync } from 'node:fs';
import { makeCourse } from '../src/core/course';
import { STAGES, courseOf, exercises, floorWith, type Exercise } from '../src/core/exercises';
import { ZERO_JOINTS } from '../src/core/kinematics';
import { strides } from '../src/core/stride-set';
import { initCollision, legRoom } from '../src/core/validate';
import { SEEN, SPOTS } from '../src/core/yard';
import { mjcf } from './model';

// With 24 of each to learn from, a driver memorised them: it put a wheel elsewhere 63% of the time in those, 25% in new ones.
const COUNTS = { train: [4, 120, 120, 80, 120, 120, 120, 80, 80, 240, 60, 160, 120, 240, 160, 160], test: [2, 10, 10, 8, 10, 10, 12, 16, 16, 10, 10, 12, 12, 10, 12, 12] };
/** Exercises drawn by one process, from a seed of its own, and how many processes run at once. */
const CHUNK = 20, AT_ONCE = 12;
/** Metres between the middles of places next to each other. */
const APART = [16, 8];
const SEEDS = { train: 1, test: 2 };
type Which = keyof typeof COUNTS;
const part = (which: Which, stage: number, chunk: number) => `training/models/.basics-${which}-${stage}-${chunk}.json`;
const roomOf = (which: Which, stage: number, chunk: number) => part(which, stage, chunk).replace('.json', '-room.bin');
const ROOM_STEP = 6;
const chunks = (which: Which, stage: number) => Array.from({ length: Math.ceil(COUNTS[which][stage] / CHUNK) }, (_, i) => i);
const round = (x: unknown): unknown => (typeof x === 'number' ? Number(x.toPrecision(7)) : Array.isArray(x) ? x.map(round)
  : x && typeof x === 'object' ? Object.fromEntries(Object.entries(x).map(([k, v]) => [k, round(v)])) : x);

await initCollision();
const [stage, only, chunk] = process.argv.slice(2);
if (stage !== undefined) {
  const which = only as Which, k = Number(stage), c = Number(chunk);
  const count = Math.min(CHUNK, COUNTS[which][k] - c * CHUNK);
  if (!process.env.KEEP || !existsSync(part(which, k, c))) writeFileSync(part(which, k, c), JSON.stringify(round(exercises(strides.design, STAGES[k], count, SEEDS[which] + 100 * c))));
  writeFileSync(roomOf(which, k, c), new Uint8Array((JSON.parse(readFileSync(part(which, k, c), 'utf8')) as Exercise[]).flatMap(roomAlong)));
} else {
  // Steps first: they take longest.
  const jobs = (['train', 'test'] as const).flatMap((which) => STAGES.flatMap((_, i) => chunks(which, i).map((c) => [which, i, c] as const))).sort((p, q) => q[1] - p[1]);
  const worker = async () => {
    for (let job = jobs.shift(); job; job = jobs.shift()) {
      const [which, i, c] = job;
      if (process.env.KEEP && existsSync(part(which, i, c)) && existsSync(roomOf(which, i, c))) continue;
      await new Promise<void>((done, fail) => {
        spawn(process.execPath, [process.argv[1], String(i), which, String(c)], { stdio: 'inherit' }).on('exit', (code) => (code ? fail(new Error(`${which} ${STAGES[i]} failed`)) : done()));
      });
    }
  };
  await Promise.all(Array.from({ length: AT_ONCE }, worker));
  if (!process.env.DRAW) for (const which of ['train', 'test'] as const) write(which, which === 'train' ? 'basics' : 'basics-test');
}

/** Room for each leg at each frame, mm, leg by leg within a frame. */
function roomAlong(x: Exercise): number[] {
  const { frames } = x.reference, most = 60;
  if (!x.boxes.length && !x.stairs) return new Array(3 * frames.length).fill(most);
  const world = makeCourse(courseOf(x));
  const at = (i: number) => {
    const f = frames[Math.min(i, frames.length - 1)];
    return legRoom(strides.design, world, { body: { p: f.p, yaw: f.yaw, pitch: 0, roll: 0 }, legs: f.joints.map(([yaw, elbow, slide, steer]) => ({ ...ZERO_JOINTS, yaw, elbow, slide, steer })) }).map((m) => Math.min(most, Math.round(1000 * m)));
  };
  const some = Array.from({ length: Math.ceil(frames.length / ROOM_STEP) + 1 }, (_, i) => at(i * ROOM_STEP));
  return frames.flatMap((_, i) => { const k = Math.floor(i / ROOM_STEP); return some[k].map((m, leg) => Math.min(m, some[k + 1][leg])); });
}

function write(which: Which, name: string) {
  const all = STAGES.flatMap((_, i) => chunks(which, i).flatMap((c) => { const x = JSON.parse(readFileSync(part(which, i, c), 'utf8')) as Exercise[]; return x; }));
  // Exercises on the bare floor share the first place, and those on the same flight of stairs share one; each step has its own.
  const from = [-6, -3];
  let next = 1;
  const courses = [floorWith([])], climbed = new Map<string, number>();
  const place = all.map((x) => {
    const same = x.stairs && climbed.get(JSON.stringify(x.stairs));
    if (same || !(x.boxes.length || x.stairs)) return same ?? 0;
    if (x.stairs) climbed.set(JSON.stringify(x.stairs), next);
    courses.push(courseOf(x));
    return next++;
  });
  // In a square around the origin. In a row, 441 places reached 2.6 km, where 32-bit numbers are a quarter of a millimetre apart.
  const across = Math.ceil(Math.sqrt(courses.length)), middle = (across - 1) / 2;
  const at = (i: number): [number, number] => [(Math.floor(i / across) - middle) * APART[0], ((i % across) - middle) * APART[1]];
  const f = all[0].reference.frames[0];
  const start = { body: { p: [f.p[0] + at(0)[0], f.p[1] + at(0)[1], f.p[2]] as [number, number, number], yaw: f.yaw, pitch: 0, roll: 0 }, legs: f.joints.map(([yaw, elbow, slide, steer]) => ({ ...ZERO_JOINTS, yaw, elbow, slide, steer })) };
  writeFileSync(`training/models/${name}.xml`, mjcf(strides.design, start, courses, 'basic exercises', false, at));
  writeFileSync(`training/models/${name}-flex.xml`, mjcf(strides.design, start, courses, 'basic exercises, flexible', true, at));
  const meta = JSON.parse(readFileSync('training/models/robot.json', 'utf8'));
  meta.starts[name] = start;
  writeFileSync('training/models/robot.json', JSON.stringify(meta, null, 1));
  const step = 0.02, size = [700, 300], grid = new Uint16Array(courses.length * size[0] * size[1]);
  let k = 0;
  for (const c of courses) {
    const { heightAt } = makeCourse(c);
    for (let i = 0; i < size[0]; i++) for (let j = 0; j < size[1]; j++) grid[k++] = Math.round(1000 * Math.max(0, heightAt!(from[0] + i * step, from[1] + j * step)));
  }
  writeFileSync(`training/models/${name}-heights.bin`, new Uint8Array(grid.buffer));
  writeFileSync(`training/models/${name}-room.bin`, Buffer.concat(STAGES.flatMap((_, i) => chunks(which, i).map((c) => readFileSync(roomOf(which, i, c))))));
  // Written an exercise at a time: all together it is longer than a string can be.
  const file = openSync(`training/models/${name}.json`, 'w');
  const head = JSON.stringify({
    note: 'Made by tools/basics.ts from src/core/exercises.ts; don\'t edit.', stages: STAGES,
    heights: { file: `${name}-heights.bin`, from, step, size, places: courses.length, spots: SPOTS, seen: SEEN },
  });
  writeSync(file, `${head.slice(0, -1)},"lanes":[`);
  all.forEach((x, i) => writeSync(file, (i ? ',' : '') + JSON.stringify({ name: x.name, stage: x.stage, place: place[i], at: at(place[i]), exit: x.exit, boxes: x.boxes, stairs: x.stairs, ...x.reference,
    frames: x.reference.frames.map((q) => ({ ...q, p: [q.p[0] + at(place[i])[0], q.p[1] + at(place[i])[1], q.p[2]] })) })));
  writeSync(file, ']}');
  closeSync(file);
  console.log(`${name}: ${all.length} exercises in ${courses.length} places, ${all.reduce((n, x) => n + x.reference.frames.length, 0)} frames`);
}
