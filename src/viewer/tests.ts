/** The test page: replays recorded test drives (made by research/record.ts) with their motors, successes and failures. */
import { COURSES, type CourseName } from '../core/courses';
import { makeCourse } from '../core/course';
import type { RobotDesign } from '../core/design';
import { ZERO_JOINTS, footPose, type RobotState } from '../core/kinematics';
import { add, scale, type Vec3 } from '../core/math';
import { STRENGTH } from '../core/motors';
import { motorParts, robotParts, type MotorLayout } from '../core/parts';
import { initCollision, validate, type World } from '../core/validate';
import { BAD_COLOUR, LEG_COLOURS, MOTOR_COLOURS, SceneView } from './scene';

await initCollision();

interface Summary { index: number; title: string; course: CourseName; end: 'arrived' | 'fell' | 'stuck'; time: number; along: number; length: number; push?: { at: number; v: Vec3; t: number | null }; peak: Record<string, number> }
interface TestSet { name: string; title: string; about: string; layout: MotorLayout; design: RobotDesign; drives: Summary[] }
interface Recording extends Summary { doing: [number, string][]; frames: number[][] }

const MOTORS = ['yaw', 'elbow', 'slide', 'steer', 'drive'] as const;
const NAMES = { yaw: 'Hip', elbow: 'Elbow', slide: 'Shin', steer: 'Steering', drive: 'Wheel' };
const ENDS = { arrived: 'Arrived', fell: 'Fell over', stuck: 'Got stuck' };
/** Numbers per leg in a frame, after the 7 of time and body. */
const PER_LEG = 11;
const SHOVE_SHOWN = 1.5;

const view = new SceneView(document.querySelector('#view')!);
view.seeThroughHub = true;
const listPanel = document.querySelector('#tests')!;
const statusPanel = document.querySelector('#status')!;
const options = { motors: true, follow: true, trails: true, pace: 1, failedOnly: false, com: true };

let sets: TestSet[] = [];
let current: { set: TestSet; rec: Recording; world: World; trails: Vec3[][] } | null = null;
let time = 0;
let playing = false;
let lastBody: Vec3 | null = null;

const el = <K extends keyof HTMLElementTagNameMap>(tag: K, text = '', className = '') => {
  const e = document.createElement(tag);
  e.textContent = text;
  e.className = className;
  return e;
};

function stateAt(f: number[], legs: number): RobotState {
  return {
    body: { p: [f[1], f[2], f[3]], yaw: f[4], pitch: f[5], roll: f[6] },
    legs: Array.from({ length: legs }, (_, k) => {
      const o = 7 + k * PER_LEG;
      return { ...ZERO_JOINTS, yaw: f[o], elbow: f[o + 1], slide: f[o + 2], steer: f[o + 3] };
    }),
  };
}

const frameIndex = (rec: Recording, t: number) => {
  // Frames are evenly spaced, but find it properly in case they aren't.
  let lo = 0, hi = rec.frames.length - 1;
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (rec.frames[mid][0] <= t) lo = mid;
    else hi = mid - 1;
  }
  return lo;
};

// ---- The list of tests ----

function buildList() {
  listPanel.replaceChildren();
  const head = el('div', '', 'head');
  const box = el('input');
  box.type = 'checkbox';
  box.checked = options.failedOnly;
  box.onchange = () => { options.failedOnly = box.checked; buildList(); };
  const label = el('label', ' Only failures');
  label.prepend(box);
  head.append(el('h1', 'Test drives'), label);
  listPanel.append(head);
  for (const set of sets) {
    const ok = set.drives.filter((d) => d.end === 'arrived').length;
    const group = el('details');
    group.open = current?.set === set || sets.length < 3;
    const summary = el('summary');
    summary.append(el('b', set.title), el('span', ` ${ok} of ${set.drives.length} arrived`, ok === set.drives.length ? 'ok' : 'bad'));
    group.append(summary, el('p', set.about, 'about'));
    const ul = el('ul');
    for (const d of set.drives) {
      if (options.failedOnly && d.end === 'arrived') continue;
      const li = el('li', '', d.end === 'arrived' ? 'ok' : 'bad');
      li.append(el('span', d.end === 'arrived' ? '✓' : '✗', 'mark'), el('span', d.title), el('small', d.end === 'arrived' ? ` ${d.time.toFixed(0)} s` : ` ${ENDS[d.end].toLowerCase()} ${(100 * d.along / d.length).toFixed(0)}% along`));
      if (current?.set === set && current.rec.index === d.index) li.classList.add('chosen');
      li.onclick = () => { location.hash = `${set.name}/${d.index}`; };
      ul.append(li);
    }
    group.append(ul);
    listPanel.append(group);
  }
}

async function open(name: string, index: number) {
  const set = sets.find((s) => s.name === name);
  if (!set) return;
  const rec: Recording = await (await fetch(`/tests/${name}/${index}.json`)).json();
  const course = COURSES[rec.course];
  const world = makeCourse(course);
  const legs = set.design.legs;
  const trails = Array.from({ length: legs }, (_, k) => rec.frames.map((f) => footPose(set.design, stateAt(f, legs), k).point));
  current = { set, rec, world, trails };
  view.setStairs(world.obstacles);
  time = 0;
  lastBody = null;
  view.lookAt(stateAt(rec.frames[0], legs).body.p);
  slider.max = String(rec.frames.at(-1)![0]);
  drawStrip();
  buildList();
  show();
  play(true);
}

// ---- Showing one moment ----

function show() {
  if (!current) return;
  const { set, rec, world, trails } = current;
  const i = frameIndex(rec, time);
  const f = rec.frames[i];
  const state = stateAt(f, set.design.legs);
  if (options.follow && lastBody) view.follow([state.body.p[0] - lastBody[0], state.body.p[1] - lastBody[1], state.body.p[2] - lastBody[2]]);
  lastBody = state.body.p;
  view.lightAt([state.body.p[0], state.body.p[1], state.body.p[2] - 0.7]);
  const report = validate(set.design, world, state);
  report.violations = report.violations.filter((v) => !(v.depth! < 0.0015 && v.parts.length === 1 && v.parts[0].endsWith('wheel')));
  view.setRobot(robotParts(set.design, state), report, { com: options.com, clearance: false });
  view.setMotors(options.motors ? motorParts(set.design, state, set.layout) : []);

  const paths: Parameters<typeof view.setPaths>[0] = [];
  if (options.trails) trails.forEach((points, k) => paths.push({ points: points.slice(0, i + 1), colour: LEG_COLOURS[k] }));
  const p = rec.push;
  if (p?.t != null && time >= p.t && time < p.t + SHOVE_SHOWN) {
    const from = add(state.body.p, [0, 0, 0.12]);
    paths.push({ points: [from, add(from, scale([p.v[0], p.v[1], 0], 4))], colour: BAD_COLOUR });
  }
  view.setPaths(paths);
  slider.value = String(time);
  clock.textContent = `${time.toFixed(1)} of ${rec.frames.at(-1)![0].toFixed(1)} s`;
  renderStatus(f, state);
}

function renderStatus(f: number[], state: RobotState) {
  const { set, rec } = current!;
  statusPanel.replaceChildren();
  const end = rec.frames.at(-1)![0];
  statusPanel.append(el('p', set.title, 'solution'), el('h1', rec.title));
  statusPanel.append(el('h1', `${ENDS[rec.end]}${rec.end === 'arrived' ? ` in ${rec.time.toFixed(1)} s` : ` after ${rec.time.toFixed(1)} s, ${(100 * rec.along / rec.length).toFixed(0)}% of the way`}`, rec.end === 'arrived' ? 'ok' : 'bad'));
  const doing = [...rec.doing].reverse().find(([t]) => t <= time)?.[1] ?? 'Starting';
  const legs = set.design.legs;
  const lean = Math.hypot(state.body.pitch, state.body.roll) * 180 / Math.PI;
  const rows: [string, string][] = [
    ['Doing', time >= end && rec.end !== 'arrived' ? ENDS[rec.end] : doing],
    ['Leaning', `${lean.toFixed(1)}°`],
    ['Wheels', Array.from({ length: legs }, (_, k) => `${'ABC'[k]} ${f[7 + k * PER_LEG + 5] ? 'down' : 'up'}`).join(', ')],
  ];
  if (rec.push) rows.push(['Shove', `${Math.hypot(rec.push.v[0], rec.push.v[1]).toFixed(2)} m/s${rec.push.t == null ? ', never reached' : ` at ${rec.push.t.toFixed(1)} s`}`]);
  const table = el('table');
  for (const [k, v] of rows) { const tr = el('tr'); tr.append(el('th', k), el('td', v)); table.append(tr); }
  statusPanel.append(table, el('h2', 'Motors now, hardest leg (peak this drive)'));
  const loads = el('table');
  MOTORS.forEach((m, j) => {
    const now = Math.max(...Array.from({ length: legs }, (_, k) => Math.abs(f[7 + k * PER_LEG + 6 + j])));
    const unit = m === 'slide' ? 'N' : 'N·m';
    const tr = el('tr');
    const bar = el('i', '', 'bar');
    bar.style.width = `${Math.min(100, (100 * now) / STRENGTH[m])}%`;
    if (now > 0.98 * STRENGTH[m]) bar.classList.add('full');
    const cell = el('td');
    cell.append(el('span', `${now.toFixed(m === 'slide' ? 0 : 1)} ${unit} (${rec.peak[m].toFixed(m === 'slide' ? 0 : 1)})`), bar);
    tr.append(el('th', NAMES[m]), cell);
    loads.append(tr);
  });
  statusPanel.append(loads);
  const key = el('p', '', 'key');
  for (const [name, colour] of [['shin motor', MOTOR_COLOURS.shin], ['steering motor', MOTOR_COLOURS.steer], ['hip, elbow and wheel motors', MOTOR_COLOURS.hip], ['belts or cables', MOTOR_COLOURS.link]]) {
    const sw = el('i', '', 'swatch');
    sw.style.background = colour;
    key.append(sw, el('span', name));
  }
  statusPanel.append(key);
}

// ---- Timeline ----

const button = (text: string, act: () => void) => {
  const b = el('button', text);
  b.onclick = () => { act(); b.blur(); };
  return b;
};
const playButton = button('Play', () => play(!playing));
const slider = el('input');
slider.type = 'range';
slider.min = '0';
slider.step = 'any';
slider.oninput = () => { time = Number(slider.value); show(); };
const strip = el('canvas');
const clock = el('output');
const speed = el('select');
for (const v of [0.25, 0.5, 1, 2, 4]) { const o = el('option', `${v}×`); o.value = String(v); o.selected = v === 1; speed.append(o); }
speed.onchange = () => { options.pace = Number(speed.value); speed.blur(); };

function buildTimeline() {
  const track = el('div', '', 'track');
  track.append(slider, strip);
  const toggles = el('span', '', 'toggles');
  for (const [key, label] of [['motors', 'Motors'], ['trails', 'Trails'], ['follow', 'Follow']] as const) {
    const box = el('input');
    box.type = 'checkbox';
    box.checked = options[key];
    box.onchange = () => { options[key] = box.checked; box.blur(); show(); };
    const l = el('label', ` ${label}`);
    l.prepend(box);
    toggles.append(l);
  }
  document.querySelector('#timeline')!.append(playButton, button('Restart', () => { time = 0; lastBody = null; if (current) view.lookAt(stateAt(current.rec.frames[0], current.set.design.legs).body.p); play(true); }), track, speed, clock, toggles);
}

/** Grey while driving; red where it shoved; dark red at the end of a failure. */
function drawStrip() {
  if (!current) return;
  const { rec } = current;
  strip.width = 600;
  strip.height = 1;
  const ctx = strip.getContext('2d')!;
  const end = rec.frames.at(-1)![0];
  ctx.fillStyle = rec.end === 'arrived' ? '#9fd3b0' : '#b4bdc8';
  ctx.fillRect(0, 0, 600, 1);
  if (rec.push?.t != null) { ctx.fillStyle = BAD_COLOUR; ctx.fillRect(Math.floor((600 * rec.push.t) / end), 0, 6, 1); }
  if (rec.end !== 'arrived') { ctx.fillStyle = '#7a1010'; ctx.fillRect(594, 0, 6, 1); }
}

function play(on: boolean) {
  if (on && current && time >= current.rec.frames.at(-1)![0]) { time = 0; lastBody = null; }
  playing = on && current !== null;
  playButton.textContent = playing ? 'Pause' : 'Play';
}

window.addEventListener('keydown', (e) => {
  if (e.target instanceof HTMLInputElement && e.target.type !== 'range') return;
  if (e.key === ' ') { e.preventDefault(); play(!playing); }
  if (e.key === 'ArrowRight' || e.key === 'ArrowLeft') { time = Math.max(0, time + (e.key === 'ArrowRight' ? 1 : -1)); show(); }
});
window.addEventListener('hashchange', () => fromHash());
function fromHash() {
  const [name, index] = decodeURIComponent(location.hash.slice(1)).split('/');
  if (name && index !== undefined) void open(name, Number(index));
}

buildTimeline();
try {
  sets = await (await fetch('/tests/index.json')).json();
} catch {
  statusPanel.append(el('h1', 'No recordings yet', 'bad'), el('p', 'Make them with research/record.ts; see research/README.md.'));
}
buildList();
if (location.hash) fromHash();
else {
  const first = sets.flatMap((s) => s.drives.filter((d) => d.end !== 'arrived').map((d) => `${s.name}/${d.index}`))[0] ?? (sets[0] && `${sets[0].name}/0`);
  if (first) location.hash = first;
}

let lastFrame = performance.now();
function frame(now = performance.now()) {
  const elapsed = Math.min(0.1, (now - lastFrame) / 1000);
  lastFrame = now;
  if (playing && current) {
    const end = current.rec.frames.at(-1)![0];
    time = Math.min(end, time + elapsed * options.pace);
    show();
    if (time >= end) play(false);
  }
  view.render();
  requestAnimationFrame(frame);
}
frame();
// For scripted renderings.
Object.assign(globalThis, { dervish: { view, options, show, play, open, seek: (t: number) => { time = t; lastBody = null; show(); }, get current() { return current; } } });
