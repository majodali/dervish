/**
 * Searches for a wheel path (and optionally robot dimensions) that climbs with the most margin.
 *
 *   npm run tune -- [options]
 *     --dims            also search leg lengths and hip radius
 *     --from=file.json  start from a solution in solutions/base or solutions/saved
 *     --out=file.json   save the result as a new solution
 *     --sway=1          prefer less sway of the centre of mass (cost per metre, peak to peak)
 *     --hub-sway=1      prefer less sway of the hub (cost per metre, peak to peak)
 *     --compact=1       prefer shorter legs (cost per metre of thigh + forearm + shin, or the shin's travel if it slides)
 *     --above=1         prefer legs that stay low (cost per metre above the top of the hub)
 *     --leg=sliding     change the type of leg; --tubes=3 sets how many tubes a sliding shin has
 *     --elbow=-1        bend sliding legs the other way
 *     --ankle-min=-60   change the ankle's lower limit, degrees
 *     --yaw-max=100     change the yaw limit, degrees each way
 *     --air=5 --ground=9  describe the wheel path by this many points
 *     --run=0.28        tune for this tread depth, metres
 *     --carriage=0.8 --elbow-mass=0.5 --thigh-mass=0.5 --forearm-mass=0.4  masses, kg
 *     --same-robot      change only the motion: dimensions, limits and the two-wheel share stay as they are
 *     --fit-shin        with --same-robot, still fit a sliding shin's travel to the climb, for arms of a new length
 *     --flush           treat the space under each nosing as solid, so the motion also suits lower steps
 *     --rise=0.1 --stand=0.229 --ridge=0.1  tune for this rise, keeping wheels to the middle `stand` metres of each
 *                       tread, with a ridge this high between treads
 *     --housing=0.03    room for bearings and motors: radius of a cylinder at the elbow and around the shin, metres
 *     --hip-min=0.05 --hub-rim=0.045  least radius of the leg mounts, and how far the hub reaches beyond them, metres
 *     --level           keep the hub rising steadily, as the planner does
 *     --effort=6        arm torque to stay under, N m; also keeps wheels pressing, gripping and able to balance the robot
 *     --pace=1          prefer quick climbing (cost per second per step, at the speeds the driver allows its motors)
 *     --gap=0.015       clearance to aim for, metres
 *     --seed=1 --evals=20000
 *     --tries=3         searches to make, at most, until one gives a stride that can be driven (see below)
 *     --no-drive        accept the first result without driving it
 *
 * A sliding robot tuned with --level is driven ten times up and ten times down the stairs, with weight, before its stride
 * is accepted. If fewer than eight arrive either way, the search starts again with other random numbers. If no search gives
 * a stride that can be driven, nothing is saved.
 * Not with --stand or --ridge, which are not for plain stairs.
 */
import { existsSync, readFileSync, writeFileSync } from 'node:fs';
import { centreOfMass } from '../src/core/balance';
import { aboveHub, climbProblems, pathGap } from '../src/core/climb';
import { footing } from '../src/core/balancer';
import { defaultDesign, type RobotDesign } from '../src/core/design';
import { MISS_TOLERANCE, buildGait, defaultGait, hubOffset, hubTimes, withPathPoints, type GaitParams, type HubPoint, type Vec2 } from '../src/core/gait';
import { loadsAt, weight } from '../src/core/dynamics';
import { SLIDE_PER_RADIAN, crownHeight, legJoints, limitedJoints } from '../src/core/kinematics';
import { DEG, IDENTITY, wrap, type Vec3 } from '../src/core/math';
import { defaultSettings } from '../src/core/motors';
import { parseSolution, type Solution } from '../src/core/solution';
import { defaultStairs } from '../src/core/stairs';
import { initCollision, makeWorld, validate } from '../src/core/validate';
import { minimise, mulberry32 } from './cmaes';
import { tryDriving } from './drive-check';

const arg = (name: string) => process.argv.find((a) => a.startsWith(`--${name}=`))?.split('=')[1];
const number = (name: string, fallback: number) => Number(arg(name) ?? fallback);
const swayWeight = number('sway', 0);
const hubSwayWeight = number('hub-sway', 0);
const compact = number('compact', 0);
const above = number('above', 0);
const seed = number('seed', 1);

await initCollision();
const from = arg('from');
function readSolution(path: string): Solution {
  const value = parseSolution(JSON.parse(readFileSync(path, 'utf8')));
  if (!value) throw new Error(`${path} is not a complete solution`);
  return value;
}
const saved = from ? readSolution(from) : null;
const out = arg('out');
if (out && existsSync(out)) throw new Error(`${out} already exists; choose another name`);
// Tune against the tightest case: walls on both sides.
const stairs = { ...(saved ? saved.stairs : defaultStairs()), wallLeft: true, wallRight: true };
/** Change only the motion, for a robot that already exists. */
const sameRobot = process.argv.includes('--same-robot');
const oldRun = stairs.run;
stairs.run = number('run', stairs.run);
const oldRise = stairs.rise;
stairs.rise = number('rise', stairs.rise);
/** Depth of each tread that wheels may use. */
const usable = (run: number) => Math.min(run, number('stand', run));
const world = makeWorld(stairs);
if (process.argv.includes('--flush')) {
  for (const { kind, shape, frame } of world.obstacles) {
    if (kind !== 'riser' || shape.type !== 'box') continue;
    shape.half[0] += stairs.nosing / 2;
    frame.p[0] -= stairs.nosing / 2;
  }
}
if (arg('ridge')) {
  for (let k = 1; k <= stairs.risers; k++) {
    const height = stairs.rise + number('ridge', 0);
    world.obstacles.push({
      name: `ridge ${k}`, kind: 'riser',
      shape: { type: 'box', half: [(stairs.run - usable(stairs.run)) / 2, stairs.width / 2, height / 2] },
      frame: { p: [(k - 1) * stairs.run - stairs.nosing, 0, (k - 1) * stairs.rise + height / 2], r: IDENTITY },
    });
  }
}
const d: RobotDesign = saved ? saved.design : defaultDesign();
if (arg('leg')) d.leg = arg('leg') as RobotDesign['leg'];
const sliding = d.leg === 'sliding';
d.shinTubes = number('tubes', d.shinTubes);
d.elbowRadius = number('housing', d.elbowRadius);
d.carriageRadius = number('housing', d.carriageRadius);
const { motors } = defaultSettings();
d.mass = {
  ...d.mass, carriage: number('carriage', d.mass.carriage), elbow: number('elbow-mass', d.mass.elbow),
  thigh: number('thigh-mass', d.mass.thigh), forearm: number('forearm-mass', d.mass.forearm),
};
if (number('elbow', 1) < 0) d.limits.elbow = [-d.limits.elbow[1], -d.limits.elbow[0]];
/** A sliding shin's travel is whatever the climb needs, so search without limits and measure it. */
const SLIDE_FREE: RobotDesign['limits']['slide'] = [0.02, 1.5];
/** The axle can't come closer to the arm than this: wheel, fork, and a little shin. */
const SLIDE_LEAST = crownHeight(d) + Math.max(d.linkRadius, d.carriageRadius ? d.housingHeight / 2 : 0) + 0.01;
const SLIDE_SPARE = 0.01;
const rough = saved ? saved.gait : defaultGait();
/** How far from the middle of a tread a wheel may stand. */
const ONTO = (run: number) => usable(run) / 2 - 0.017;
const reached = Math.max(...rough.ground.map((p) => Math.abs(p[0])));
if (reached > ONTO(stairs.run) || stairs.run !== oldRun) for (const p of rough.ground) p[0] *= ONTO(stairs.run) / Math.max(reached, ONTO(oldRun));
if (stairs.rise !== oldRise) {
  // Lift as far above the steps as before, and keep the hub at the same height above them.
  for (const p of rough.air) p[2] = p[0] + ((p[2] - p[0]) * oldRise) / stairs.rise;
  rough.hubZ += 1.5 * (stairs.rise - oldRise);
}
const g = withPathPoints(rough, stairs, number('air', rough.air.length), number('ground', rough.ground.length));
if (arg('ankle-min')) d.limits.ankle[0] = number('ankle-min', 0) * DEG;
if (arg('yaw-max')) d.limits.yaw = [-number('yaw-max', 0) * DEG, number('yaw-max', 0) * DEG];

// ---- Search variables: where each lives, and its range ----

interface Variable { get: () => number; set: (v: number) => void; min: number; max: number }
const variables: Variable[] = [];
/** Adds object[key] (or array[index]) to the search. */
function vary(target: object, key: string | number, min: number, max: number) {
  const t = target as Record<string | number, number>;
  variables.push({ get: () => t[key], set: (v) => { t[key] = v; }, min, max });
}

if (!sameRobot) vary(g, 'swing', 0.3, 0.92);
vary(g, 'hubX', 0.6, 2.1);
vary(g, 'hubY', -0.2, 0.2);
vary(g, 'hubZ', 0.4, 1.9);
for (const p of g.ground) {
  vary(p, 0, -ONTO(stairs.run), ONTO(stairs.run));
  vary(p, 1, -0.42, 0.42);
}
g.air.forEach((p, i) => {
  const q = (i + 1) / (g.air.length + 1) - 0.25; // ranges follow the climb from tread to tread
  vary(p, 0, -0.4 + 3.2 * q, 2 + 2.8 * q);
  vary(p, 1, -0.45, 0.3);
  vary(p, 2, 0.25 + 3.5 * q, 3 + 2.6 * q);
});
/**
 * Changes to the hub's points, in metres: once-per-step sine and cosine, then twice-per-step, for each
 * direction. That keeps the hub's motion smooth, with the same freedom however many points it has.
 */
const hubWave = [0, 1, 2].map(() => [0, 0, 0, 0]);
/** The planner keeps the hub rising steadily, so a search for its strides should too. */
const level = process.argv.includes('--level');
if (level) for (const p of g.hub) p[2] = 0;
for (const wave of level ? hubWave.slice(0, 2) : hubWave) wave.forEach((_, i) => vary(wave, i, i < 2 ? -0.15 : -0.06, i < 2 ? 0.15 : 0.06));
const hubStart = structuredClone(g);
/** The hub's path before the search, at any moment of the step. */
const hubBefore = [0, 1, 2].map((axis) => hubOffset(hubStart, axis));
vary(g, 'turn', 2.2, 6);
vary(g, 'turnSin', -0.8, 0.8);
vary(g, 'turnCos', -0.8, 0.8);
if (process.argv.includes('--dims')) {
  vary(d, 'hipRadius', number('hip-min', 0.04), 0.16);
  vary(d, 'thigh', sliding ? 0.08 : 0.15, 0.6);
  vary(d, 'forearm', sliding ? 0.1 : 0.2, 0.7);
  if (!sliding) vary(d, 'shin', 0.15, 0.5);
}

const clamp01 = (v: number) => Math.max(0, Math.min(1, v));
function apply(x: number[]) {
  variables.forEach((v, i) => v.set(v.min + (v.max - v.min) * clamp01(x[i])));
  if (!sameRobot) d.hubRadius = Math.max(0.08, d.hipRadius + number('hub-rim', 0));
  g.hub = hubTimes(g).map((t) => hubWave.map(([s1, c1, s2, c2], axis) => {
    const a = 2 * Math.PI * t;
    const wave = s1 * Math.sin(a) + c1 * Math.cos(a) + s2 * Math.sin(2 * a) + c2 * Math.cos(2 * a);
    return hubBefore[axis](t) + wave / (axis === 0 ? stairs.run : 1);
  }) as HubPoint);
}

// ---- Cost ----

const SAMPLES = 60;
/** Collisions are slower to check, so a search from scratch does so every third sample; refining checks them all. */
const COLLISION_EVERY = from ? 1 : 3;
/** Points checked along one wheel's three-step path. */
const PATH_SAMPLES = 240;
const JOINT_MARGIN = 8 * DEG;
const GAP_MARGIN = number('gap', 0.015);

/** 0 when every margin is met; worst cases dominate. Also prefers gentle joint motion. */
function cost(x: number[], report?: (line: string) => void): number {
  apply(x);
  const fitShin = sliding && (!sameRobot || process.argv.includes('--fit-shin'));
  if (fitShin) d.limits.slide = SLIDE_FREE;
  const gait = buildGait(d, stairs, g, motors);
  if (fitShin) {
    const used = Array.from({ length: SAMPLES + 1 }, (_, i) => gait.pose(2 + i / SAMPLES).state.legs.map((j) => j.slide)).flat();
    // The motion stays the same within these limits; they set the length of the shin's tubes.
    d.limits.slide = [Math.min(...used) - SLIDE_SPARE, Math.max(...used) + SLIDE_SPARE];
  }
  const worst: Record<string, number> = {};
  const note = (key: string, lack: number) => { worst[key] = Math.max(worst[key] ?? 0, lack); };
  const outside = x.reduce((sum, v) => sum + Math.max(0, -v, v - 1) ** 2, 0);

  let previous = gait.pose(2).state;
  const moving = [...legJoints(d), 'steer'] as const;
  const peak: Record<string, number> = Object.fromEntries(moving.map((name) => [name, 0]));
  let height = 0;
  const { seconds, off, gaps } = gait.moving();
  const states = [];
  for (let i = 0; i <= SAMPLES; i++) {
    const { state, misses } = gait.pose(2 + i / SAMPLES);
    if (Math.max(...misses) > MISS_TOLERANCE) note('reach', 1 + Math.max(...misses) / 0.02);
    state.legs.forEach((j, leg) => {
      for (const { name, value, range: [min, max] } of limitedJoints(d, j)) {
        if (name !== 'slide') note(name, 1 - Math.min(value - min, max - value) / JOINT_MARGIN);
      }
      for (const name of moving) peak[name] = Math.max(peak[name], Math.abs(wrap(j[name] - previous.legs[leg][name])) * SAMPLES);
    });
    height = Math.max(height, aboveHub(d, state).height);
    previous = state;
    states.push(state);
  }
  if (fitShin) note('slide', 1 + (SLIDE_LEAST - d.limits.slide[0]) / 0.02);
  // The wheel's own path against the stairs and walls. Unlike the full check this works however badly
  // the legs fit, and it looks closely enough to see a wheel clip a step in passing.
  let clash = 0;
  for (let i = 0; i < PATH_SAMPLES; i++) {
    const gap = pathGap(d, world, gait.feet(3 + (3 * i) / PATH_SAMPLES)[0], GAP_MARGIN);
    if (gap === null) continue;
    note('path', 1 - gap / GAP_MARGIN);
    clash += Math.max(0, -gap) / PATH_SAMPLES;
  }
  note('path overlap', clash / 0.002);
  for (const name of legJoints(d)) {
    note(`${name} speed`, name === 'slide' ? peak.slide - 3 : (peak[name] / DEG - 800) / 300);
  }
  note('steer speed', (peak.steer / DEG - 1500) / 1000);

  // Whether it would topple needs no collision check.
  if (off > 0.003) note('balance', off / 0.003);
  const strong = number('effort', 0);
  if (strong) {
    for (let i = 0; i < SAMPLES; i++) {
      const trio = [i ? states[i - 1] : gait.pose(2 - 1 / SAMPLES).state, states[i], states[i + 1]];
      const feet = gait.feet(2 + i / SAMPLES);
      const down = feet.flatMap((f, leg) => (f.planted ? [leg] : []));
      const loads = loadsAt(d, trio, [gaps[(i + SAMPLES - 1) % SAMPLES], gaps[i]], down);
      for (const leg of loads.legs) note('arm load', (Math.max(Math.abs(leg.yaw), Math.abs(leg.elbow)) / strong - 1) * 2);
      note('grip', (loads.grip - 0.4) / 0.2);
      if (down.length !== 2) continue;
      // A wheel that hardly presses is soon off the ground, and the robot can't balance on one.
      for (const leg of down) note('light wheel', (0.18 - loads.legs[leg].ground[2] / weight(d)) / 0.06);
      const { leverage } = footing(d, states[i], down.map((leg) => feet[leg].point), down.map((leg) => feet[leg].heading));
      note('leverage', (0.5 - Math.abs(leverage[0]) - Math.abs(leverage[1])) / 0.2);
    }
  }
  const path = states.map((state) => centreOfMass(d, state));
  /** Departure from steady straight-line travel, peak to peak: forward, sideways, up. */
  const swayOf = (points: Vec3[]) => [0, 1, 2].map((axis) => {
    const off = points.map((p, i) => p[axis] - [stairs.run, 0, stairs.rise][axis] * (i / SAMPLES));
    return Math.max(...off) - Math.min(...off);
  });
  const sway = swayOf(path);
  const hubSway = swayOf(states.map((state) => state.body.p));
  // Collision-type costs level off below 30 each. Together they stay under the 100 charged for not
  // being checked at all, so a pose the legs can reach always scores better than one they can't.
  const total = () => Object.entries(worst).reduce((sum, [key, v]) => {
    const c = Math.max(0, v) ** 2;
    return sum + (['gap', 'balance', 'tread', 'path', 'path overlap'].includes(key) ? c / (1 + c / 30) : c);
  }, 0);
  const speed = legJoints(d).reduce((sum, name) => sum + (name === 'slide' ? peak.slide / SLIDE_PER_RADIAN : peak[name]), 0) / (3 * 360 * DEG);
  const vertical = sliding ? d.limits.slide[1] - d.limits.slide[0] : d.shin;
  const preference = 0.02 * speed ** 2 + swayWeight * Math.hypot(...sway) + hubSwayWeight * Math.hypot(...hubSway)
    + compact * (d.thigh + d.forearm + vertical) + number('pace', 0) * seconds + above * height + 10 * outside;

  // Leave the slow collision checks until the legs roughly reach.
  const reachable = total() <= 12;
  const hits: Record<string, number> = {};
  if (reachable || report) {
    states.forEach((state, i) => {
      if (i % COLLISION_EVERY) return;
      const r = validate(d, world, state, GAP_MARGIN);
      for (const v of r.violations) {
        if (!v.depth) continue;
        note('gap', 1 + v.depth / GAP_MARGIN);
        hits[v.message] = Math.max(hits[v.message] ?? 0, Math.round(v.depth * 1000));
      }
      if (r.closest) note('gap', 1 - r.closest.distance / GAP_MARGIN);
      gait.feet(2 + i / SAMPLES).forEach((f, leg) => {
        if (f.planted && !r.wheels[leg].planted) note('tread', 2);
      });
    });
  }
  if (report) {
    const round = (o: object) => JSON.stringify(o, (_, v) => (typeof v === 'number' ? +v.toFixed(2) : v));
    report(`lack (0 = full margin, >1 = impossible): ${round(worst)}`);
    report(`peak joint speeds, deg/step: ${Object.entries(peak).map(([k, v]) => (k === 'slide' ? `slide ${(v * 1000).toFixed(0)} mm` : `${k} ${(v / DEG).toFixed(0)}`)).join(', ')}`);
    report(`quickest step: ${seconds.toFixed(2)} s`);
    report(`sway, mm (forward / side / up): mass ${sway.map((v) => Math.round(v * 1000)).join(' / ')}, hub ${hubSway.map((v) => Math.round(v * 1000)).join(' / ')}`);
    report(`legs, mm: hip radius ${Math.round(d.hipRadius * 1000)}, ${[d.thigh, d.forearm, vertical].map((v) => Math.round(v * 1000)).join(' + ')}${sliding ? ` travel (${d.limits.slide.map((v) => Math.round(v * 1000)).join(' to ')})` : ''}; up to ${Math.round(height * 1000)} above the hub, two-wheel share ${g.swing.toFixed(2)}`);
    if (Object.keys(hits).length) report(`overlaps, mm: ${JSON.stringify(hits)}`);
  }
  return total() + preference + (reachable ? 0 : 100);
}

// ---- Run ----

const random = mulberry32(seed);
const start = variables.map((v) => clamp01((v.get() - v.min) / (v.max - v.min) + (from ? 0 : 0.2 * (random() - 0.5))));
const tidy = (v: number) => +v.toFixed(4);
const FINE = 400;
const drives = sliding && level && !arg('stand') && !arg('ridge') && !process.argv.includes('--no-drive');
const tries = drives ? Math.max(1, number('tries', 3)) : 1;

/** One search, checked finely. */
function search(attempt: number): Solution {
  const best = minimise(cost, start, {
    sigma: number('sigma', from ? 0.05 : 0.12), evaluations: number('evals', 20000), random, population: from ? 20 : 32,
  });
  const lines: string[] = [];
  cost(best.x, (l) => lines.push(l)); // also leaves g and d at the best values
  console.log([`seed ${seed}${tries > 1 ? `, try ${attempt}` : ''}: cost ${best.cost.toFixed(4)}`, ...lines].join('\n  '));

  const gait: GaitParams = {
    swing: tidy(g.swing),
    ground: g.ground.map((p) => p.map(tidy) as Vec2),
    air: g.air.map((p) => p.map(tidy) as Vec3),
    hubX: tidy(g.hubX),
    hubY: tidy(g.hubY),
    hubZ: tidy(g.hubZ),
    balance: g.balance,
    turn: tidy(g.turn),
    turnSin: tidy(g.turnSin),
    turnCos: tidy(g.turnCos),
    hub: g.hub.map((p) => p.map((v) => tidy(v!)) as HubPoint),
  };
  for (const key of ['hubRadius', 'hipRadius', 'thigh', 'forearm', 'shin'] as const) d[key] = tidy(d[key]);
  d.limits.slide = d.limits.slide.map(tidy) as RobotDesign['limits']['slide'];
  // The search samples one step sparsely; check the whole climb finely before believing it.
  const finalGait = buildGait(d, stairs, gait, motors);
  const bad: string[] = [];
  for (let i = 0; i <= finalGait.length * FINE; i++) {
    // Its check on balance is for standing still.
    const problems = climbProblems(d, world, finalGait, i / FINE, 0.002).problems.filter((p) => !p.startsWith('Centre of mass'));
    if (problems.length) bad.push(`step ${(i / FINE).toFixed(3)}: ${problems[0]}`);
  }
  if (finalGait.moving().off > 0.003) bad.push('it would topple');
  console.log(bad.length
    ? `  NOT VALID: ${((100 * bad.length) / (finalGait.length * FINE)).toFixed(1)}% of the climb is impossible; ${bad[0]}`
    : `  VALID: checked at ${FINE} points per step`);
  return structuredClone({ version: 1, design: d, stairs, gait });
}

let solution: Solution | null = null;
for (let attempt = 1; attempt <= tries && !solution; attempt++) {
  const found = search(attempt);
  const { good, result } = drives ? tryDriving(found) : { good: true, result: '' };
  if (drives) console.log(`  ${good ? 'DRIVES' : 'REJECTED'}: arrived ${result} the stairs`);
  if (good) solution = found;
}
if (!solution) {
  console.error(`None of ${tries} strides could be driven, so nothing was saved`);
  process.exitCode = 1;
} else if (out) writeFileSync(out, `${JSON.stringify(solution, null, 2)}\n`);
