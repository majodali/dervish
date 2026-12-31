/** The drive page: a simulated robot follows a path across floors, stairs and boxes, steered by a `Driver`. */
import GUI, { type Controller } from 'lil-gui';
import { centreOfMass } from '../core/balance';
import { groundAt, makeCourse, topEdge, type Box, type Course } from '../core/course';
import { COURSES } from '../core/courses';
import { LANES } from '../core/yard';
import { PlanDriver } from '../core/driver';
import { STRENGTH, defaultSettings } from '../core/motors';
import { footPose } from '../core/kinematics';
import { DEG, sub, type Vec3 } from '../core/math';
import { TODAYS_LAYOUT, motorParts, robotParts, type MotorLayout } from '../core/parts';
import { PhysicsSim } from '../core/physics-sim';
import { planAt, type Plan } from '../core/plan';
import { RobotSim } from '../core/robot-sim';
import { strides } from '../core/stride-set';
import { initCollision, validate, type Report } from '../core/validate';
import { LearnedBalancer, LearnedFollower, balancePose, type Policy } from '../core/learned';
import { PIROUETTE, reference, sAt, stretch } from '../core/reference';
import { makePlan } from '../core/plan';
import { REALISTIC, Sensors } from '../core/sensing';
import { DRAFT_FLEX } from '../core/flex';
import type { RobotState } from '../core/kinematics';
import trained from '../../training/policies/balance.json';
import following from '../../training/policies/yard.json';
import general from '../../training/policies/general.json';
import basics from '../../training/policies/basics.json';
import { STAGES, courseOf, floorWith, type Exercise, type Stage } from '../core/exercises';
import { BAD_COLOUR, LEG_COLOURS, SceneView } from './scene';

await initCollision();

const design = strides.design;
const settings = defaultSettings();
const PLAN_COLOUR = '#2b3138';
const STEP_COLOUR = '#1d6fd1';
const WANTED_COLOUR = '#9aa5b1';
const BOX_POINT = '#b5532a';
/** How far a loaded tyre may press into the ground before it counts as a collision, metres. */
const TYRE_GIVE = 0.0015;
/** Control steps per second. */
const RATE = 120;

/** The courses, and the training yard's hand-made lanes (src/core/yard.ts), which the learned driver knows. */
const YARD = LANES.slice(1, 8).map((l) => ({ name: `Training yard: ${l.name[0].toLowerCase()}${l.name.slice(1)}`, course: l.course }));
/** The basic exercises the newest driver learns first (src/core/exercises.ts), drawn afresh when chosen. */
const BASICS = Object.fromEntries(STAGES.map((s) => [`Basics: ${s}`, s])) as Record<string, Stage>;
const PLACES: Record<string, Course> = { ...(COURSES as Record<string, Course>), ...Object.fromEntries(YARD.map((y) => [y.name, y.course])),
  ...Object.fromEntries(Object.keys(BASICS).map((name) => [name, floorWith([])])) };
const options = { course: 'Up the stairs', follow: true, com: true, clearance: true, trails: true, error: 0, push: 0.15, pace: 1, weight: true, motors: true, seeThrough: true, learned: false, pirouette: false, flex: false, through: false };
/** Where the shin and steering motors are drawn. The simulated robot's weights don't change with it. */
const layout: MotorLayout = { ...TODAYS_LAYOUT };
/** What the robot sees. The real steps may differ a little. */
const course: Course = structuredClone(PLACES[options.course]);
let plan: Plan | null = null;
/** The basic exercise it is doing, if any, and which one to draw next. */
let exercise: Exercise | null = null;
let drawn = 5000 + Math.floor(Math.random() * 1e5);
let driver: PlanDriver | null = null;
let sim: RobotSim | PhysicsSim | null = null;
let report: Report | null = null;
let going = false;
let time = 0;
/** Worst seen on this run. */
let worst = { gap: Infinity, lean: 0, efforts: { yaw: 0, elbow: 0, slide: 0, steer: 0, drive: 0 }, problems: new Set<string>() };
let trails: Vec3[][] = [];
let selected: number | null = null;
/** The learned balancer (training/balance.py) and what it senses, when it is driving instead of the rules. */
let learned: { driver: LearnedBalancer | LearnedFollower; eyes: Sensors; home: Vec3 } | null = null;
let trainedPose: RobotState | null = null;
let trainedLift = 0;
/** How far the hub is from where the learned follower's plan has it now. */
function offPlan(f: LearnedFollower, p: Vec3): number {
  const at = f.ref.frames[Math.min(f.frame, f.ref.frames.length - 1)];
  return Math.hypot(at.p[0] - p[0], at.p[1] - p[1]);
}
/** The pose the balancer learned in, at the start of the path. */
function balanceStart(): RobotState {
  if (!trainedPose) ({ state: trainedPose, lifted: trainedLift } = balancePose(design, makePlan(COURSES['Up the stairs'] as Course, strides)));
  const [x, y] = course.path[0];
  const { body, legs } = trainedPose;
  return { body: { ...body, p: [x, y, groundAt(course.stairs, x, y) + body.p[2]] }, legs };
}

const view = new SceneView(document.querySelector('#view')!);
const statusPanel = document.querySelector('#status')!;

// ---- Planning, in the background ----

const worker = new Worker(new URL('./plan-worker.ts', import.meta.url), { type: 'module' });
let asked = 0;
let planning = false;
let replanAgain = false;

function replan() {
  showCourse();
  // One plan at a time; changes made meanwhile are planned next.
  if (planning) {
    replanAgain = true;
    return;
  }
  planning = true;
  const stage = BASICS[options.course];
  worker.postMessage({ id: ++asked, course, settings, through: options.through, ...(stage && { basic: { stage, seed: drawn } }) });
  renderStatus();
}
worker.onmessage = ({ data }: MessageEvent<{ id: number; plan: Plan; exercise?: Exercise }>) => {
  planning = false;
  if (replanAgain) {
    replanAgain = false;
    replan();
    return;
  }
  plan = data.plan;
  exercise = data.exercise ?? null;
  if (exercise) {
    Object.assign(course, { boxes: exercise.boxes, stairs: courseOf(exercise).stairs });
    showCourse();
  }
  restart();
};

/** The stairs as they really are. */
const reality = (): Course => ({ ...course, stairs: { ...course.stairs, rise: course.stairs.rise + options.error / 1000 } });

function restart() {
  trails = [[], [], []];
  time = 0;
  worst = { gap: Infinity, lean: 0, efforts: { yaw: 0, elbow: 0, slide: 0, steer: 0, drive: 0 }, problems: new Set() };
  if (sim instanceof PhysicsSim) sim.free();
  sim = null;
  if (plan?.poses.length) {
    driver = new PlanDriver(design, settings, plan, options.weight);
    learned = null;
    if (exercise) {
      const { reference: ref, exit } = exercise, start = plan.poses[0].state, heavy = new PhysicsSim(design, course, start, settings.motors, undefined, undefined, options.flex ? DRAFT_FLEX : undefined);
      // Many exercises begin on the move.
      const v = [0, 1].map((k) => (ref.frames[1].p[k] - ref.frames[0].p[k]) * ref.rate);
      if (Math.hypot(...v) > 0.01) heavy.push([v[0], v[1], 0]);
      sim = heavy;
      learned = { driver: new LearnedFollower(design, basics as unknown as Policy, ref, makeCourse(course).heightAt, exit), eyes: new Sensors(REALISTIC, Math.floor(Math.random() * 1e6)), home: start.body.p };
    } else if (options.pirouette && options.weight && learnable()) {
      // The learned driver (training/pirouette.py --yard) follows the plan from a second before it first steps until it has
      // stopped; the step 7 driver only to a second after the last step, as it learned to; the floor pirouette from shortly
      // before the first wheel lifts.
      const floor = options.course === 'Pirouette on the floor' && !options.through;
      const at = (s: number) => planAt(plan!, s).time;
      const [from, to] = floor ? PIROUETTE : !known() ? stretch(plan) : [Math.max(0, at(plan.stepping[0][0]) - 1), Math.min(plan.poses[plan.poses.length - 1].time, at(plan.stepping[plan.stepping.length - 1][1]) + 1)];
      const start = planAt(plan, sAt(plan, from)).state;
      sim = new PhysicsSim(design, reality(), start, settings.motors, undefined, undefined, options.flex ? DRAFT_FLEX : undefined);
      const ref = reference(plan, from, to);
      learned = { driver: new LearnedFollower(design, (known() ? following : general) as unknown as Policy, ref, makeCourse(reality()).heightAt), eyes: new Sensors(REALISTIC, Math.floor(Math.random() * 1e6)), home: start.body.p };
    } else if (options.learned && options.weight) {
      const start = balanceStart();
      sim = new PhysicsSim(design, reality(), start, settings.motors, undefined, undefined, options.flex ? DRAFT_FLEX : undefined);
      learned = { driver: new LearnedBalancer(design, trained as unknown as Policy, start, trainedLift), eyes: new Sensors(REALISTIC, Math.floor(Math.random() * 1e6)), home: start.body.p };
    } else if (options.weight) sim = new PhysicsSim(design, reality(), plan.poses[0].state, settings.motors, undefined, undefined, options.flex ? DRAFT_FLEX : undefined);
    else sim = new RobotSim(design, reality(), plan.poses[0].state, settings.motors);
    view.lookAt(sim.state.body.p);
  } else {
    driver = null;
    going = false;
  }
  showCourse();
  showGoing();
  drawStrip();
  refresh();
}

function go(on: boolean) {
  if (on && (driver?.finished || fallen())) restart();
  going = on && driver !== null;
  showGoing();
}

const fallen = () => sim instanceof PhysicsSim && sim.fallen;

/** The learned driver knows the floor pirouette, and stepping through single obstacles; not stairs. */
/** Whether the learned driver knows this course as it stands: the floor pirouette, or a training-yard lane stepped through,
 *  unchanged. It hasn't learned to generalise to other obstacles yet (docs/progress.md, step 7). */
const same = (a: Course, b: Course) => JSON.stringify(a) === JSON.stringify(b);
// The step 7 driver (yard.json) knows its eight lanes by heart and drives them best. Anywhere else that the plan steps, the
// step 8 driver (general.json), which senses the ground near its wheels and was trained on random courses, takes over.
const known = () => plan !== null && plan.stepping.length > 0 && (options.through
  ? YARD.some((y) => same(course, y.course))
  : options.course === 'Pirouette on the floor' && same(course, PLACES[options.course]));
const learnable = () => plan !== null && plan.stepping.length > 0;

function push() {
  if (!sim || !driver || driver.finished || fallen()) return;
  const way = Math.random() * 2 * Math.PI;
  // A shove gives a robot with weight some speed; one without just moves.
  const far = options.weight ? options.push : options.push / 5;
  sim.push([far * Math.cos(way), far * Math.sin(way), (Math.random() - 0.5) * (options.weight ? 0 : 10) * DEG]);
  refresh();
}

// ---- The course: stairs, boxes, path ----

function showCourse() {
  view.setStairs(makeCourse(reality()).obstacles);
  const level = (x: number, y: number) => groundAt(course.stairs, x, y);
  view.setPoints([
    ...course.path.map(([x, y]) => ({ p: [x, y, level(x, y) + 0.02] as Vec3, colour: WANTED_COLOUR })),
    ...course.boxes.map((b) => ({ p: [b.x, b.y, level(b.x, b.y) + b.height + 0.03] as Vec3, colour: BOX_POINT })),
  ].map((p, i) => (i === selected ? { ...p, colour: '#111111' } : p)), selected);
  drawPaths();
}

function drawPaths() {
  const line = (points: Vec3[], colour: string, marks?: (string | null)[]) => ({ points, colour, marks });
  const paths = [];
  if (plan) {
    paths.push(line(plan.wanted.map(([x, y]) => [x, y, groundAt(course.stairs, x, y) + 0.004]), WANTED_COLOUR));
    paths.push(line(plan.poses.map((p) => p.state.body.p), PLAN_COLOUR, plan.poses.map((p) => (
      p.problems.length ? BAD_COLOUR : plan!.stepping.some(([a, b]) => p.s >= a && p.s <= b) ? STEP_COLOUR : null))));
  }
  if (options.trails) trails.forEach((points, leg) => { if (points.length > 1) paths.push(line(points, LEG_COLOURS[leg])); });
  view.setPaths(paths);
}

function select(index: number | null) {
  selected = index;
  if (index === null) view.gizmo.detach();
  else {
    view.gizmo.setMode('translate');
    view.gizmo.showZ = false;
    view.handle.rotation.set(0, 0, 0);
    syncHandle();
    view.gizmo.attach(view.handle);
  }
  showBoxControls();
  showCourse();
}

const boxIndex = () => (selected !== null && selected >= course.path.length ? selected - course.path.length : null);
const chosenBox = (): Box | null => course.boxes[boxIndex() ?? -1] ?? null;

function syncHandle() {
  if (selected === null) return;
  const box = chosenBox();
  const [x, y] = box ? [box.x, box.y] : course.path[selected];
  view.handle.position.set(x, y, groundAt(course.stairs, x, y) + (box ? box.height + 0.03 : 0.02));
}

view.onSelect = (s) => select(s !== null && typeof s === 'object' ? s.point : null);
view.gizmo.addEventListener('objectChange', () => {
  if (selected === null) return;
  const { x, y } = view.handle.position;
  const box = chosenBox();
  if (box) Object.assign(box, { x, y });
  else course.path[selected] = [x, y];
  showCourse();
});
view.gizmo.addEventListener('dragging-changed', (e) => {
  if (e.value) return;
  syncHandle();
  replan();
});

// ---- Controls ----

const gui = new GUI({ title: 'Dervish: drive', width: 320 });
const boxControls: Controller[] = [];
let boxFolder: GUI;

function showBoxControls() {
  boxFolder.show(chosenBox() !== null);
  for (const c of boxControls) c.updateDisplay();
}

/** Where the top floor began when the course was last changed. */
let edge = topEdge(course.stairs);
/** Points and boxes on the top floor move with it. */
function keepBeyond() {
  const by = topEdge(course.stairs) - edge;
  for (const p of course.path) if (p[0] >= edge) p[0] += by;
  for (const b of course.boxes) if (b.x >= edge) b.x += by;
  edge += by;
}

function buildPanel() {
  gui.add(options, 'course', Object.keys(PLACES)).name('Course').onChange((name: string) => {
    select(null);
    Object.assign(course, structuredClone(PLACES[name]));
    edge = topEdge(course.stairs);
    for (const c of gui.controllersRecursive()) c.updateDisplay();
    going = false;
    replan();
  });

  const driving = gui.addFolder('Driving');
  driving.add(settings, 'speed', 0.05, 1, 0.01).name('Top speed (m/s)').onFinishChange(replan);
  driving.add({ next: () => { if (!exercise) return; drawn++; going = false; replan(); } }, 'next').name('Basics: draw another like it');
  driving.add(options, 'pace', 0.1, 2, 0.1).name('Playback speed');
  driving.add(options, 'weight').name('Weight and momentum').onChange(restart);
  driving.add(options, 'through').name('Step through single obstacles').onChange(replan);
  driving.add(options, 'learned').name('Learned: balance on two wheels').onChange(restart);
  driving.add(options, 'pirouette').name('Learned: follow the plan').onChange((on: boolean) => {
    if (on && !learnable()) {
      options.course = options.through ? YARD[2].name : 'Pirouette on the floor';
      Object.assign(course, structuredClone(PLACES[options.course]));
      edge = topEdge(course.stairs);
      for (const c of gui.controllersRecursive()) c.updateDisplay();
      going = false;
      replan();
    } else restart();
  });
  driving.add(options, 'flex').name('Arms and shin bend (drafted parts)').onChange(restart);
  driving.add(options, 'push', 0.02, 0.6, 0.01).name('Push (m/s)');
  driving.add({ push }, 'push').name('Push the robot (P)');
  driving.add(options, 'error', -10, 10, 0.5).name('Steps really higher by (mm)').onFinishChange(restart);

  const way = gui.addFolder('Path and boxes');
  way.add({ add: () => {
    const [a, b] = course.path.slice(-2);
    const at = boxIndex() === null && selected !== null && selected < course.path.length - 1 ? selected : course.path.length - 2;
    const [p, q] = [course.path[at] ?? a, course.path[at + 1] ?? b];
    course.path.splice(at + 1, 0, [(p[0] + q[0]) / 2, (p[1] + q[1]) / 2]);
    select(at + 1);
    replan();
  } }, 'add').name('Add a path point');
  way.add({ add: () => {
    course.boxes.push({ x: -2, y: 0, depth: 0.05, width: 0.8, height: 0.05, yaw: 0 });
    select(course.path.length + course.boxes.length - 1);
    replan();
  } }, 'add').name('Add a box');
  way.add({ remove: () => {
    const box = boxIndex();
    if (box !== null) course.boxes.splice(box, 1);
    else if (selected !== null && course.path.length > 2) course.path.splice(selected, 1);
    else return;
    select(null);
    replan();
  } }, 'remove').name('Remove the selected one');
  way.add({ reverse: () => {
    course.path.reverse();
    select(null);
    replan();
  } }, 'reverse').name('Reverse the path');
  boxFolder = way.addFolder('Selected box');
  const size = (key: keyof Box, label: string, unit: number, min: number, max: number, step: number) => {
    const proxy = {
      get value() { return (chosenBox()?.[key] ?? 0) / unit; },
      set value(v: number) { const box = chosenBox(); if (box) box[key] = v * unit; },
    };
    boxControls.push(boxFolder.add(proxy, 'value', min, max, step).decimals(0).name(label).onChange(showCourse).onFinishChange(replan));
  };
  size('depth', 'Depth (mm)', 0.001, 10, 1500, 1);
  size('width', 'Width (mm)', 0.001, 50, 3000, 1);
  size('height', 'Height (mm)', 0.001, 5, 250, 1);
  size('yaw', 'Turned (°)', DEG, -90, 90, 1);

  const flight = gui.addFolder('Stairs');
  const keys = [['rise', 'Rise', 50, 200, 0.5], ['run', 'Tread depth', 200, 600, 1], ['width', 'Width', 600, 3000, 1], ['nosing', 'Nosing', 0, 40, 1]] as const;
  for (const [key, label, min, max, step] of keys) {
    // The course's stairs object is replaced along with the course, so look it up each time.
    const proxy = { get value() { return course.stairs[key] * 1000; }, set value(v: number) { course.stairs[key] = v / 1000; } };
    flight.add(proxy, 'value', min, max, step).decimals(1).name(`${label} (mm)`).onFinishChange(() => {
      keepBeyond();
      replan();
    });
  }
  const risers = { get value() { return course.stairs.risers; }, set value(v: number) { course.stairs.risers = v; } };
  flight.add(risers, 'value', 2, 14, 1).name('Risers').onFinishChange(() => {
    keepBeyond();
    replan();
  });
  for (const [key, label] of [['wallLeft', 'Left wall'], ['wallRight', 'Right wall'], ['railLeft', 'Left rail'], ['railRight', 'Right rail']] as const) {
    const proxy = { get on() { return course.stairs[key]; }, set on(v: boolean) { course.stairs[key] = v; } };
    flight.add(proxy, 'on').name(label).onChange(replan);
  }
  flight.close();

  const display = gui.addFolder('Display');
  display.add(options, 'follow').name('Camera follows');
  display.add(options, 'trails').name('Wheel trails').onChange(drawPaths);
  display.add(options, 'com').name('Centre of mass').onChange(refresh);
  display.add(options, 'clearance').name('Closest gap').onChange(refresh);
  display.add(options, 'motors').name('Motors').onChange(refresh);
  display.add(options, 'seeThrough').name('See into the hub').onChange(refresh);
  display.add(layout, 'shin', { 'End of the arm': 'end', Elbow: 'elbow', Hub: 'hub' }).name('Shin motor at').onChange(refresh);
  display.add(layout, 'steer', { Wheel: 'wheel', 'Top of the shin': 'top', Elbow: 'elbow', Hub: 'hub' }).name('Steering motor at').onChange(refresh);
  display.close();
  showBoxControls();
}

// ---- Progress bar ----

const button = (text: string, act: () => void) => {
  const b = document.createElement('button');
  b.textContent = text;
  b.onclick = () => {
    act();
    b.blur(); // so that Space doesn't press it again
  };
  return b;
};
const goButton = button('Go', () => go(!going));
const strip = document.createElement('canvas');
const marker = document.createElement('i');
const clock = document.createElement('output');
function buildProgress() {
  const bar = document.createElement('div');
  bar.className = 'progress';
  strip.title = 'Grey: rolling. Blue: stepping. Red: impossible.';
  bar.append(strip, marker);
  document.querySelector('#timeline')!.append(goButton, button('Restart', () => { restart(); go(true); }), button('Push', push), bar, clock);
}
const showGoing = () => { goButton.textContent = going ? 'Stop' : 'Go'; };

function drawStrip() {
  strip.width = 600;
  strip.height = 1;
  const ctx = strip.getContext('2d')!;
  ctx.fillStyle = '#b4bdc8';
  ctx.fillRect(0, 0, strip.width, 1);
  if (!plan?.length) return;
  const x = (s: number) => (s / plan!.length) * strip.width;
  ctx.fillStyle = STEP_COLOUR;
  for (const [a, b] of plan.stepping) ctx.fillRect(x(a), 0, x(b) - x(a), 1);
  ctx.fillStyle = BAD_COLOUR;
  for (const p of plan.poses) if (p.problems.length) ctx.fillRect(Math.floor(x(p.s)), 0, 2, 1);
}

// ---- Status ----

const mm = (m: number) => `${(m * 1000).toFixed(0)} mm`;

function renderStatus() {
  const el = (tag: string, text = '', className = '') => {
    const e = document.createElement(tag);
    e.textContent = text;
    e.className = className;
    return e;
  };
  const list = (items: string[]) => {
    const ul = el('ul');
    ul.append(...items.slice(0, 6).map((t) => el('li', t)));
    return ul;
  };
  statusPanel.replaceChildren();
  const add = (...e: HTMLElement[]) => statusPanel.append(...e);
  if (planning) add(el('p', 'Planning…', 'note'));
  if (!plan) return;
  const impossible = plan.poses.filter((p) => p.problems.length);
  if (plan.problems.length) add(el('h1', "Can't follow this path", 'bad'), list(plan.problems));
  else if (impossible.length) {
    add(el('h1', `Plan is impossible for ${Math.ceil((100 * impossible.length) / plan.poses.length)}%`, 'bad'), list([...new Set(impossible.flatMap((p) => p.problems))]));
  } else add(el('h1', 'Plan is possible throughout', 'ok'));
  if (!driver || !sim || !report) return;

  const { balance, closest, violations } = report;
  const off = {
    stable: `Stable, ${mm(balance.offset)} inside the wheels`, balanced: 'Balanced on two wheels',
    tipping: `${mm(balance.offset)} off balance`, airborne: 'No wheels on the ground',
  }[balance.support];
  const felt = [...driver.learned].filter(([id, by]) => id > 0 && Math.abs(by) > 2e-4);
  const planned = driver.expected;
  const [vx, vy] = sim.velocity;
  const heavy = sim instanceof PhysicsSim ? sim : null;
  if (fallen()) add(el('h1', 'It fell over', 'bad'));
  const strongest = (['yaw', 'elbow', 'slide', 'steer', 'drive'] as const).map((k) => `${k} ${worst.efforts[k].toFixed(k === 'slide' ? 0 : 1)} of ${STRENGTH[k]}`);
  const rows: [string, string][] = [
    ...(exercise ? [['Exercise', exercise.name] as [string, string]] : []),
    ['Doing', learned?.driver instanceof LearnedFollower ? `${learned.driver.doing}, as it learned to, sensing as a real robot would`
      : learned ? 'Balancing on two wheels, as it learned to, sensing as a real robot would' : driver.doing],
    ...(plan?.manoeuvres?.length ? [['Crossing by', plan.manoeuvres.join(', then ')] as [string, string]] : []),
    ['Speed', `${Math.hypot(vx, vy).toFixed(2)} m/s`],
    learned?.driver instanceof LearnedFollower ? ['Off the plan', mm(offPlan(learned.driver, sim.state.body.p))]
      : learned ? ['From where it started', mm(Math.hypot(learned.home[0] - sim.state.body.p[0], learned.home[1] - sim.state.body.p[1]))]
      : ['Off its path', mm(Math.hypot(planned.p[0] - sim.state.body.p[0], planned.p[1] - sim.state.body.p[1]))],
    ...(heavy ? [
      ['Leaning', `${(leaning() / DEG).toFixed(1)}°, at most ${(worst.lean / DEG).toFixed(1)}°`],
      ['Load on wheels', heavy.pressing.map((n, leg) => `${'ABC'[leg]} ${n.toFixed(0)}`).join(', ') + ' N'],
      ['Hardest pull', `${strongest.join(', ')} (N m; slide N)`],
    ] as [string, string][] : [['Balance', off] as [string, string]]),
    ['Wheels', sim.touching.map((t, leg) => `${'ABC'[leg]} ${t ? 'down' : 'up'}`).join(', ')],
    ['Wheel drag', `${mm(sim.slip)}/s`],
    ['Closest gap', closest ? `${mm(closest.distance)}: ${closest.a} to ${closest.b}` : 'Over 60 mm'],
    ['Tightest so far', Number.isFinite(worst.gap) ? mm(worst.gap) : 'Over 60 mm'],
    ...(felt.length ? [['Steps felt', `Last one ${mm(Math.abs(felt[felt.length - 1][1]))} ${felt[felt.length - 1][1] > 0 ? 'higher' : 'lower'} than seen`] as [string, string]] : []),
  ];
  const table = el('table');
  for (const [label, value] of rows) {
    const row = el('tr');
    row.append(el('th', label), el('td', value));
    table.append(row);
  }
  add(table);
  if (violations.length) add(el('h2', 'Now'), list(violations.map((v) => v.message)));
  else if (worst.problems.size) add(el('h2', 'Earlier on this run'), list([...worst.problems]));
}

const leaning = () => (sim ? Math.hypot(sim.state.body.pitch, sim.state.body.roll) : 0);

function refresh() {
  if (sim && driver) {
    report = validate(design, sim.world, sim.state);
    // Under weight, tyres press in a little.
    if (sim instanceof PhysicsSim) report.violations = report.violations.filter((v) => !(v.depth! < TYRE_GIVE && v.parts.length === 1 && v.parts[0].endsWith('wheel')));
    if (report.closest) worst.gap = Math.min(worst.gap, report.closest.distance);
    for (const v of report.violations) worst.problems.add(v.message);
    view.seeThroughHub = options.motors && options.seeThrough;
    view.setRobot(robotParts(design, sim.state), report, options);
    view.setMotors(options.motors ? motorParts(design, sim.state, layout) : []);
    const along = exercise && learned?.driver instanceof LearnedFollower ? learned.driver.frame / exercise.reference.rate : driver.s;
    marker.style.left = `${(100 * along) / Math.max(1e-9, driver.plan.length)}%`;
    clock.textContent = `${time.toFixed(1)} s`;
  }
  renderStatus();
}

window.addEventListener('keydown', (e) => {
  if (e.target instanceof HTMLInputElement || e.ctrlKey || e.metaKey || e.altKey) return;
  const key = e.key.toLowerCase();
  if (key === ' ') {
    e.preventDefault();
    go(!going);
  } else if (key === 'p') push();
  else if (key === 'escape') select(null);
});

buildPanel();
buildProgress();
replan();
// For scripted renderings.
Object.assign(globalThis, { dervish: { view, options, layout, refresh, go, restart, get sim() { return sim; }, get driver() { return driver; } } });

let lastFrame = performance.now();
let owed = 0;
function frame(now = performance.now()) {
  const elapsed = Math.min(0.1, (now - lastFrame) / 1000);
  lastFrame = now;
  if (going && sim && driver) {
    const before = sim.state.body.p;
    owed += elapsed * options.pace;
    for (; owed >= 1 / RATE; owed -= 1 / RATE) {
      const commands = learned && sim instanceof PhysicsSim ? learned.driver.act(learned.eyes.read(sim.senses(), 1 / RATE, sim.pressing)) : driver.act(sim.senses(), 1 / RATE);
      sim.step(commands, 1 / RATE);
      time += 1 / RATE;
      worst.lean = Math.max(worst.lean, leaning());
      if (sim instanceof PhysicsSim) for (const e of sim.efforts) for (const k of Object.keys(e) as (keyof typeof e)[]) worst.efforts[k] = Math.max(worst.efforts[k], Math.abs(e[k]));
      if (fallen()) break;
    }
    sim.state.legs.forEach((_, leg) => trails[leg].push(footPose(design, sim!.state, leg).point));
    if (options.follow) view.follow(sub(sim.state.body.p, before));
    const com = centreOfMass(design, sim.state);
    view.lightAt([com[0], com[1], com[2] - 0.7]);
    if (options.trails) drawPaths();
    if (driver.finished || fallen() || (learned?.driver instanceof LearnedFollower && learned.driver.finished)) go(false);
    refresh();
  }
  view.render();
  requestAnimationFrame(frame);
}
frame();
