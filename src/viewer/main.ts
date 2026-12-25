import GUI, { type Controller } from 'lil-gui';
import * as THREE from 'three';
import { balancedBody, centreOfMass } from '../core/balance';
import { legName, motorCount, type LegType, type Range } from '../core/design';
import { analyseClimb, climbProblems, type ClimbAnalysis } from '../core/climb';
import { buildGait, freeHub, hubTimes, knotTimes, withPathPoints, type Gait } from '../core/gait';
import { footPose, showJoint, solvePose, type BodyPose, type JointName, type LimitName, type RobotState } from '../core/kinematics';
import { DEG, add, nearest, sub, wrap, type Vec3 } from '../core/math';
import { applyMove, type Move } from '../core/motion';
import { motorParts, robotParts } from '../core/parts';
import { PRESETS, makePreset, type PresetName } from '../core/presets';
import { endlessStairs, treadCentre } from '../core/stairs';
import { MAX_POINTS, nameProblem, type Solution } from '../core/solution';
import { SEARCH, initCollision, makeWorld, validate, type Report } from '../core/validate';
import { Library } from './library';
import { BAD_COLOUR, LEG_COLOURS, SceneView, type Selection } from './scene';
import { Timeline, type Playing } from './timeline';

await initCollision();

const library = new Library();
const unusable = await library.load();
/** The working state. These objects are edited in place by the controls. */
const { design, stairs, gait: gaitParams } = library.open(library.current);
const working = (): Solution => ({ version: 1, design, stairs, gait: gaitParams });
const options = { holdWheels: true, block: true, com: true, clearance: true, paths: true, follow: true, escalator: false, secondsPerStep: 2, edit: 'None', motors: true };

let world = makeWorld(stairs);
/** The starting pose to return to when the stairs change; null means the climb. */
let presetName: PresetName | null = null;
let gait: Gait = buildGait(design, stairs, gaitParams);
let climb: ClimbAnalysis | null = null;
let climbTime = 0;
/** The robot has been moved by hand since the climb last set its pose. */
let posed = false;
let playing: Playing = null;
let state: RobotState = gait.pose(0).state;
let report: Report;
let pending: Move | null = null;
let selection: Selection = null;
let notice = '';

const view = new SceneView(document.querySelector('#view')!);
const timeline = new Timeline(document.querySelector('#timeline')!);
const statusPanel = document.querySelector('#status')!;
const gui = new GUI({ title: 'Dervish', width: 320 });

// ---- Moves: the newest request wins, and each frame carries out part of it ----

const STEPS_PER_FRAME = 24;

function request(move: Move) {
  play(null);
  posed = true;
  pending = move;
  notice = '';
}

function advance() {
  if (!pending) return;
  const result = applyMove(design, world, state, pending, { enforce: options.block, maxSteps: STEPS_PER_FRAME });
  state = result.state;
  notice = result.blocked ?? '';
  if (result.done) pending = null;
  refresh();
}

// ---- Climbing ----

/**
 * Escalator mode repeats these three steps for ever. After three steps every leg is back in the same pose,
 * three steps higher, so on stairs that look endless, going back while the camera does too can't be seen.
 */
const LOOP = { start: 1, steps: 3 };
/** Steps drawn beyond each end of the real stairs in escalator mode. */
const EXTRA_STEPS = 40;

/** Steady travel along the stairs over this many steps. */
const alongStairs = (steps: number): Vec3 => [steps * stairs.run, 0, steps * stairs.rise];
const showStairs = () => view.setStairs(options.escalator ? endlessStairs(stairs, EXTRA_STEPS) : world.obstacles);

let escalatorControl: Controller;

function setEscalator(on: boolean) {
  options.escalator = on;
  escalatorControl.updateDisplay();
  showStairs();
  if (!on) view.lightAt([0, 0, 0]);
  // A pose set by hand, or on the floor, has no place on the endless stairs.
  const fromClimb = presetName === null && !posed;
  if (on || fromClimb) showClimb(climbTime, false);
  if (on && !fromClimb) view.lookAt(state.body.p);
  if (on && !playing) play('up');
  drawPaths(climb);
}

function play(p: Playing) {
  playing = p;
  timeline.setPlaying(p);
  if (options.escalator) return;
  if (p === 'up' && climbTime >= gait.length) climbTime = 0;
  if (p === 'down' && climbTime <= 0) climbTime = gait.length;
}

function showClimb(t: number, follow = options.follow || options.escalator) {
  const target = Math.max(0, Math.min(gait.length, t));
  const steps = target - climbTime;
  climbTime = target;
  posed = false;
  pending = null;
  presetName = null;
  const before = state.body.p;
  state = gait.pose(climbTime).state;
  notice = '';
  // On the escalator the camera keeps a steady pace, so only the robot's own movement shows.
  if (follow) view.follow(options.escalator ? alongStairs(steps) : sub(state.body.p, before));
  view.lightAt(options.escalator ? alongStairs(climbTime - LOOP.start) : [0, 0, 0]);
  timeline.setTime(climbTime, options.escalator);
  refresh();
}

const ANALYSIS_RATE = 30;
let analysisTimer = 0;

/** The robot can't do this part, but the wheel's own path is clear. */
const STUCK_COLOUR = '#f0a020';

/**
 * Draw every wheel's path. Once analysed, it is red where the wheel itself would hit something, and
 * amber where the climb is impossible for another reason.
 */
function drawPaths(analysed: ClimbAnalysis | null) {
  const perSample = 2;
  const endless = options.escalator;
  const first = endless ? LOOP.start * ANALYSIS_RATE * perSample : 0;
  const count = (endless ? LOOP.steps : gait.length) * ANALYSIS_RATE * perSample + 1;
  const times = Array.from({ length: count }, (_, i) => (first + i) / (ANALYSIS_RATE * perSample));
  const marks = (leg: number | null) => (analysed ? times.map((_, i) => {
    const { problems, pathHits } = analysed.samples[Math.round((first + i) / perSample)];
    return leg !== null && pathHits[leg] ? BAD_COLOUR : problems.length ? STUCK_COLOUR : null;
  }) : undefined);
  const edited = editedLeg();
  const editingHub = options.edit === 'Hub';
  const feet = times.map((t) => gait.feet(t));
  const poses = times.map((t) => gait.pose(t));
  const paths: Parameters<typeof view.setPaths>[0] = options.paths ? [
    ...LEG_COLOURS.slice(0, design.legs).map((colour, leg) => ({
      colour, points: feet.map((f) => f[leg].point), marks: !editingHub && (edited === null || edited === leg) ? marks(leg) : undefined,
    })),
    { colour: '#7a1fa2', points: poses.map((p) => centreOfMass(design, p.state)) },
    ...(editingHub ? [
      { colour: HUB_PATH, points: poses.map((p) => p.state.body.p), marks: marks(null) },
      ...(gait.balanceShift() > 1e-3 ? [{ colour: FREE_POINT, points: times.map(gait.hubPath) }] : []),
    ] : []),
  ] : [];
  const repeats = endless ? Math.floor(EXTRA_STEPS / LOOP.steps) : 0;
  view.setPaths(paths.map(({ colour, points, marks }) => {
    const copies = Array.from({ length: 2 * repeats + 1 }, (_, i) => alongStairs((i - repeats) * LOOP.steps));
    return { colour, points: copies.flatMap((by) => points.map((p) => add(p, by))), marks: marks && copies.flatMap(() => marks) };
  }));
}

/** Rebuild the motion after a change; the full check waits until changes pause. */
function rebuildClimb() {
  library.edit(working());
  refreshSolutions();
  gait = buildGait(design, stairs, gaitParams);
  drawPaths(null);
  showPoints();
  clearTimeout(analysisTimer);
  analysisTimer = window.setTimeout(() => {
    climb = analyseClimb(design, world, gait, ANALYSIS_RATE);
    drawPaths(climb);
    timeline.setClimb(gait.length, climb.samples);
    timeline.setTime(climbTime, options.escalator);
    renderStatus();
  }, 150);
}

// ---- Editing the paths of a wheel and the hub ----

const HUB_PATH = '#2b3138';
const FREE_POINT = '#9aa5b1';
const editedLeg = () => (/^Leg /.test(options.edit) ? options.edit.charCodeAt(4) - 65 : null);
/** The step in which the hub's points are shown: the middle one of leg A's cycle. */
const HUB_STEP = 1;
const hubPointTimes = () => hubTimes(gaitParams).map((t) => HUB_STEP + t);

/** When the path being edited passes each of its points. */
function editTimes(): number[] {
  const leg = editedLeg();
  return options.edit === 'Hub' ? hubPointTimes() : leg === null ? [] : pointTimes(leg);
}
/** Where they are now. The hub's are on the path it is asked to follow, before any shift to balance. */
function editPoint(index: number): Vec3 {
  const t = editTimes()[index];
  const leg = editedLeg();
  return leg === null ? gait.hubPath(t) : gait.feet(t)[leg].point;
}

/** Hub points are stored as offsets from steady travel, so each repeats on every step. */
const hubBase = (index: number): Vec3 => {
  const t = hubPointTimes()[index];
  return [treadCentre(stairs, 0) + (gaitParams.hubX + t) * stairs.run, gaitParams.hubY, gaitParams.hubZ + t * stairs.rise];
};
function fixHub(index: number, axis: number, position: number | null) {
  const value = position === null ? null : (position - hubBase(index)[axis]) / (axis === 0 ? stairs.run : 1);
  gaitParams.hub[index][axis] = value;
}

/** Move a hub point along one axis. If nothing was fixed there, fix the rest where they are, so only this stretch moves. */
function moveHub(index: number, axis: number, position: number) {
  if (gaitParams.hub.every((p) => p[axis] === null)) for (const p of gaitParams.hub) p[axis] = 0;
  fixHub(index, axis, position);
}

/** Every leg follows the same path. This is when the edited leg starts its first complete cycle. */
const cycleStart = (leg: number) => (3 - leg) % 3;

/** Times of the path's points, air then ground, for the cycle being edited. */
function pointTimes(leg: number): number[] {
  const { air, ground } = knotTimes(gaitParams);
  return [...air, ...ground].map((u) => cycleStart(leg) + u);
}

function showPoints() {
  const selected = selectedPoint();
  const leg = editedLeg();
  view.setPoints(editTimes().map((_, i) => ({
    p: editPoint(i),
    colour: i === selected ? '#111111' : leg !== null ? LEG_COLOURS[leg]
      : gaitParams.hub[i].some((v) => v !== null) ? '#d0021b' : FREE_POINT,
  })), selected);
}

function movePoint(index: number, [x, y, z]: Vec3) {
  const leg = editedLeg();
  if (leg === null) {
    // Dragging fixes only the directions it moves the hub in; the others stay as they were.
    const now = dragStart ?? editPoint(index);
    [x, y, z].forEach((v, axis) => { if (Math.abs(v - now[axis]) > 1e-5) moveHub(index, axis, v); });
    rebuildClimb();
    showClimb(editTimes()[index], false);
    return;
  }
  const tread = cycleStart(leg);
  const forward = x - treadCentre(stairs, tread);
  if (index < gaitParams.air.length) gaitParams.air[index] = [forward / stairs.run, y, z / stairs.rise - tread];
  else gaitParams.ground[index - gaitParams.air.length] = [forward - 3 * stairs.run, y];
  rebuildClimb();
  showClimb(pointTimes(leg)[index], false);
}

const selectedPoint = () => (selection !== null && typeof selection === 'object' ? selection.point : null);
/** Where the dragged point was when the drag began. */
let dragStart: Vec3 | null = null;

/** Bring the point-count sliders up to date. */
const pointCounts: (() => void)[] = [];

let history: string[] = [];
let lastEdit = 0;

/** The current drag has already been remembered. */
let dragRemembered = false;

/** Call before changing the gait. A whole drag, or slider changes in quick succession, undo together. */
function remember() {
  const now = performance.now();
  if (view.gizmo.dragging ? !dragRemembered : now - lastEdit > 600) history.push(JSON.stringify(gaitParams));
  dragRemembered = view.gizmo.dragging;
  lastEdit = now;
}

function undo() {
  const last = history.pop();
  if (!last) return;
  lastEdit = 0;
  Object.assign(gaitParams, JSON.parse(last));
  gaitChanged();
}

function gaitChanged() {
  rebuildClimb();
  showClimb(climbTime, false);
  for (const update of pointCounts) update();
  for (const c of gui.controllersRecursive()) c.updateDisplay();
}

// ---- Solutions ----

function showSolution(solution: Solution) {
  select(null);
  play(null);
  // The mass sliders are tied to this object, so keep it and change its contents.
  const mass = Object.assign(design.mass, solution.design.mass);
  Object.assign(design, solution.design, { mass });
  Object.assign(stairs, solution.stairs);
  Object.assign(gaitParams, solution.gait);
  history = [];
  lastEdit = 0;
  climb = null;
  world = makeWorld(stairs);
  showStairs();
  showLegControls();
  gaitChanged();
  view.lookAt(state.body.p);
}

const naming = { open: library.current, newName: '' };
let refreshSolutions = () => {};

/** Run a save or delete, showing the reason if it is refused. */
async function attempt(action: () => Promise<void>, done: string) {
  try {
    await action();
    notice = '';
    solutionNote = done;
  } catch (e) {
    solutionNote = e instanceof Error ? e.message : String(e);
  }
  refreshSolutions();
  renderStatus();
}
let solutionNote = unusable.length ? `Couldn't read: ${unusable.join(', ')}` : '';

const solutionActions = {
  save: () => attempt(() => library.save(working()), 'Saved'),
  saveAs: () => attempt(async () => {
    const name = naming.newName.trim();
    const problem = nameProblem(name);
    if (problem) throw new Error(problem);
    await library.saveAs(name, working());
    naming.newName = '';
  }, 'Saved as a new solution'),
  revert: () => {
    showSolution(library.revert());
    solutionNote = 'Unsaved edits discarded';
    renderStatus();
  },
  remove: () => {
    if (!window.confirm(`Delete "${library.current}"? Its file moves to solutions/trash.`)) return;
    void attempt(async () => {
      await library.remove();
      showSolution(library.open(library.names()[0]));
    }, 'Deleted');
  },
};

function addSolutionControls() {
  const folder = gui.addFolder('Solutions');
  let chooser = folder.add(naming, 'open', []);
  const name = folder.add(naming, 'newName').name('New name');
  folder.add(solutionActions, 'saveAs').name('Save as new solution');
  const save = folder.add(solutionActions, 'save').name('Save');
  const revert = folder.add(solutionActions, 'revert').name('Discard unsaved edits');
  const remove = folder.add(solutionActions, 'remove').name('Delete');
  let shown = '';
  refreshSolutions = () => {
    const labels = Object.fromEntries(library.names().map((n) =>
      [`${library.isBase(n) ? 'Base: ' : ''}${n}${library.isEdited(n) ? ' (edited)' : ''}`, n]));
    naming.open = library.current;
    const key = JSON.stringify([labels, library.current]);
    if (key !== shown) {
      shown = key;
      chooser = chooser.options(labels).name('Open').onChange((n: string) => {
        solutionNote = '';
        showSolution(library.open(n));
      });
    }
    name.updateDisplay();
    save.enable(!library.isBase() && library.isEdited());
    revert.enable(library.isEdited());
    remove.enable(!library.isBase());
  };
}

timeline.onPlay = play;
timeline.onSeek = (t) => {
  play(null);
  showClimb(t);
};

// ---- Drag handles ----

function select(s: Selection) {
  selection = s;
  if (s !== null && typeof s === 'object') {
    view.gizmo.setMode('translate');
    play(null);
    showClimb(editTimes()[s.point], false);
  }
  if (s === null) view.gizmo.detach();
  else view.gizmo.attach(view.handle);
  updateGizmoAxes();
  syncHandle();
  showPoints();
}

function updateGizmoAxes() {
  // A wheel can only turn about the vertical; its tilt follows the body.
  const wheelTurn = view.gizmo.mode === 'rotate' && typeof selection === 'number';
  view.gizmo.showX = view.gizmo.showY = !wheelTurn;
  view.gizmo.showE = !wheelTurn;
  // Points on the tread stay on it.
  const point = selectedPoint();
  view.gizmo.showZ = !(editedLeg() !== null && point !== null && point >= gaitParams.air.length);
}

/** Put the handle back on the selected item (it runs ahead when a move is blocked). */
function syncHandle() {
  if (selection === null || view.gizmo.dragging) return;
  if (selection === 'body') {
    const { p, yaw, pitch, roll } = state.body;
    view.handle.position.set(...p);
    view.handle.rotation.set(roll, pitch, yaw, 'ZYX');
  } else if (typeof selection === 'object') {
    view.handle.position.set(...editPoint(selection.point));
    view.handle.rotation.set(0, 0, 0);
  } else {
    const foot = footPose(design, state, selection);
    view.handle.position.set(...foot.point);
    view.handle.rotation.set(0, 0, foot.heading, 'ZYX');
  }
}

view.onSelect = select;
view.gizmo.addEventListener('objectChange', () => {
  const { position: p, quaternion } = view.handle;
  const e = new THREE.Euler().setFromQuaternion(quaternion, 'ZYX');
  if (selection === 'body') {
    request({ type: 'body', body: { p: [p.x, p.y, p.z], yaw: e.z, pitch: e.y, roll: e.x }, hold: options.holdWheels });
  } else if (selection !== null && typeof selection === 'object') {
    remember();
    movePoint(selection.point, [p.x, p.y, p.z]);
  } else if (selection !== null) {
    request({ type: 'foot', leg: selection, foot: { point: [p.x, p.y, p.z], heading: e.z } });
  }
});
view.gizmo.addEventListener('dragging-changed', (e) => {
  const point = selectedPoint();
  dragRemembered = false;
  lastEdit = 0;
  dragStart = e.value && point !== null ? editPoint(point) : null;
  if (!e.value) syncHandle();
});

window.addEventListener('keydown', (e) => {
  if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'z' && !(e.target instanceof HTMLInputElement)) {
    e.preventDefault();
    return undo();
  }
  if (e.target instanceof HTMLInputElement || e.ctrlKey || e.metaKey || e.altKey) return;
  const key = e.key.toLowerCase();
  if (key === 't') view.gizmo.setMode('translate');
  else if (key === 'r' && (selection === null || typeof selection !== 'object')) view.gizmo.setMode('rotate');
  else if (key === 'escape') return select(null);
  else if (key === ' ') {
    e.preventDefault();
    return play(playing ? null : 'up');
  }
  updateGizmoAxes();
});

// ---- Control panel ----

/** Controls that only one type of leg has. */
const legControls: { control: Controller; leg: LegType }[] = [];
const onlyFor = (leg: LegType, control: Controller) => legControls.push({ control, leg });
const showLegControls = () => legControls.forEach(({ control, leg }) => control.show(design.leg === leg));

/** Controls showing the pose, refreshed whenever it changes. */
const poseControls: Controller[] = [];

/** A slider whose value lives in `state`, so it stops where the robot stops. */
function poseSlider(folder: GUI, label: string, [min, max]: Range, step: number, get: () => number, set: (v: number) => void) {
  const proxy = { get value() { return get(); }, set value(v: number) { set(v); } };
  const control = folder.add(proxy, 'value', min, max, step).decimals(1).name(label);
  poseControls.push(control);
  return control;
}

function loadPreset(name: PresetName) {
  const next = makePreset(design, stairs, gaitParams, name);
  play(null);
  pending = null;
  if (next) {
    if (options.escalator) setEscalator(false);
    presetName = name;
    state = next;
    notice = '';
    view.lookAt(state.body.p);
  } else {
    notice = `This design can't reach the "${name}" pose`;
  }
  refresh();
}

function balanceBody() {
  const planted = report.wheels.flatMap((w, i) => (w.planted ? [i] : []));
  const body = balancedBody(design, state, planted);
  if (body) {
    request({ type: 'body', body, hold: true });
  } else {
    notice = planted.length ? "Can't reach a balanced position" : 'No wheels are on the ground';
    refresh();
  }
}

/** After a dimension change, keep the wheels where they were if the legs still reach. */
function changeDesign(change: () => void) {
  const feet = state.legs.map((_, i) => footPose(design, state, i));
  change();
  rebuildClimb();
  if (presetName === null) return showClimb(climbTime);
  pending = null;
  const next = solvePose(design, state.body, feet, state.legs);
  if (next) state = next;
  notice = next ? '' : 'The legs no longer reach their previous positions';
  refresh();
}

/** Fix or free each direction of one hub point. */
function addHubControls(folder: GUI) {
  /** Null while a wheel's path is being edited: its points are numbered separately. */
  const chosen = () => (options.edit === 'Hub' ? selectedPoint() : null);
  const point = () => chosen() ?? 0;
  const change = (edit: () => void) => {
    remember();
    edit();
    gaitChanged();
  };
  const chooser = {
    get value() { return point() + 1; },
    set value(v: number) { if (options.edit === 'Hub') select({ point: Math.min(v, gaitParams.hub.length) - 1 }); },
  };
  const pointSlider = folder.add(chooser, 'value', 1, gaitParams.hub.length, 1).name('Point');
  poseControls.push(pointSlider);
  pointCounts.push(() => pointSlider.max(gaitParams.hub.length));
  const ranges: Range[] = [[-500, 2500], [-450, 450], [200, 2000]];
  ['Forward', 'Left', 'Height'].forEach((label, axis) => {
    const isFixed = () => chosen() !== null && gaitParams.hub[point()][axis] !== null;
    const fixed = {
      get value() { return isFixed(); },
      set value(on: boolean) {
        if (chosen() !== null) change(() => fixHub(point(), axis, on ? editPoint(point())[axis] : null));
      },
    };
    const position = {
      get value() { return options.edit === 'Hub' ? editPoint(point())[axis] * 1000 : 0; },
      set value(v: number) {
        if (chosen() !== null) change(() => moveHub(point(), axis, v / 1000));
      },
    };
    poseControls.push(
      folder.add(fixed, 'value').name(`Fix ${label.toLowerCase()}`),
      folder.add(position, 'value', ...ranges[axis], 1).decimals(1).name(`${label} (mm)`),
    );
  });
  folder.add({ free: () => change(() => { gaitParams.hub = freeHub(gaitParams.hub.length); }) }, 'free').name('Straighten hub path');
}

function buildPanel() {
  addSolutionControls();
  const poses = gui.addFolder('Pose');
  for (const name of PRESETS) poses.add({ load: () => loadPreset(name) }, 'load').name(name);
  poses.add({ balanceBody }, 'balanceBody').name('Balance body over wheels');
  poses.add(options, 'block').name('Block impossible moves');
  poses.add(options, 'holdWheels').name('Hold wheels when body moves');

  const body = gui.addFolder('Body');
  const moveBody = (change: Partial<BodyPose>) =>
    request({ type: 'body', body: { ...state.body, ...change }, hold: options.holdWheels });
  const ranges: Range[] = [[-2000, 3000], [-450, 450], [0, 2500]];
  ['Forward (mm)', 'Left (mm)', 'Height (mm)'].forEach((label, axis) => {
    poseSlider(body, label, ranges[axis], 1, () => state.body.p[axis] * 1000, (v) => {
      const p: BodyPose['p'] = [...state.body.p];
      p[axis] = v / 1000;
      moveBody({ p });
    });
  });
  poseSlider(body, 'Turn (°)', [-180, 180], 0.5, () => wrap(state.body.yaw) / DEG, (v) => moveBody({ yaw: v * DEG }));
  poseSlider(body, 'Pitch (°)', [-30, 30], 0.5, () => state.body.pitch / DEG, (v) => moveBody({ pitch: v * DEG }));
  poseSlider(body, 'Roll (°)', [-30, 30], 0.5, () => state.body.roll / DEG, (v) => moveBody({ roll: v * DEG }));

  body.close();

  for (let leg = 0; leg < design.legs; leg++) {
    const folder = gui.addFolder(`Leg ${legName(leg)} joints`);
    folder.onOpenClose((f) => { if (!f._closed) select(leg); });
    const joint = (label: string, name: JointName, range: Range) =>
      poseSlider(folder, label, [range[0] / DEG, range[1] / DEG], 0.5, () => state.legs[leg][name] / DEG,
        (v) => request({ type: 'joint', leg, joint: name, value: v * DEG }));
    // Wider than the design's limits, which are editable; moves stop at the limit.
    joint('Yaw (°)', 'yaw', [-120 * DEG, 120 * DEG]);
    onlyFor('folding', joint('Hip (°)', 'hip', [-120 * DEG, 180 * DEG]));
    onlyFor('folding', joint('Knee (°)', 'knee', [-180 * DEG, 0]));
    onlyFor('sliding', joint('Elbow (°)', 'elbow', [-170 * DEG, 170 * DEG]));
    onlyFor('sliding', poseSlider(folder, 'Slide (mm)', [0, 1200], 1, () => state.legs[leg].slide * 1000,
      (v) => request({ type: 'joint', leg, joint: 'slide', value: v / 1000 })));
    poseSlider(folder, 'Steer (°)', [-180, 180], 0.5, () => wrap(state.legs[leg].steer) / DEG, (v) => {
      const current = state.legs[leg].steer;
      request({ type: 'joint', leg, joint: 'steer', value: nearest(v * DEG, current) });
    });
    folder.close();
  }

  type NumericKey<T> = { [K in keyof T]: T[K] extends number ? K : never }[keyof T];
  const mmSlider = <T extends object>(
    folder: GUI, target: T, key: NumericKey<T>, label: string, min: number, max: number, apply: (change: () => void) => void, step = 1,
  ) => {
    const numbers = target as Record<NumericKey<T>, number>;
    const proxy = {
      get value() { return numbers[key] * 1000; },
      set value(v: number) { apply(() => { numbers[key] = v / 1000; }); },
    };
    return folder.add(proxy, 'value', min, max, step).decimals(1).name(`${label} (mm)`);
  };

  const motion = gui.addFolder('Climbing motion');
  motion.add(options, 'edit', ['None', ...Array.from({ length: design.legs }, (_, i) => `Leg ${legName(i)} wheel`), 'Hub']).name('Edit path of')
    .onChange(() => {
      hubFolder.show(options.edit === 'Hub');
      select(options.edit === 'None' ? null : { point: 0 });
      drawPaths(climb);
    });
  const hubFolder = motion.addFolder('Hub point');
  addHubControls(hubFolder);
  hubFolder.hide();
  for (const [key, label, least] of [['air', 'Points in the air', 1], ['ground', 'Points on the tread', 3]] as const) {
    const proxy = {
      get value() { return gaitParams[key].length; },
      set value(n: number) {
        if (n === gaitParams[key].length) return;
        remember();
        const count = { air: gaitParams.air.length, ground: gaitParams.ground.length, [key]: n };
        Object.assign(gaitParams, withPathPoints(gaitParams, stairs, count.air, count.ground));
        gaitChanged();
        if (options.edit !== 'None') select({ point: 0 });
      },
    };
    // Each change resamples the path, so wait for the slider to be released rather than wear it down on the way.
    const draft = { value: proxy.value };
    const control = motion.add(draft, 'value', least, MAX_POINTS, 1).name(label).onFinishChange((n: number) => { proxy.value = n; });
    pointCounts.push(() => { draft.value = proxy.value; control.updateDisplay(); });
  }
  motion.add({ undo }, 'undo').name('Undo (Ctrl+Z)');
  motion.add(options, 'secondsPerStep', 0.5, 10, 0.1).name('Seconds per step');
  const gaitSlider = <T extends object>(
    folder: GUI, target: () => T, key: keyof T, label: string, unit: number, min: number, max: number, step: number,
  ) => {
    const values = () => target() as Record<keyof T, number>;
    const proxy = {
      get value() { return values()[key] / unit; },
      set value(v: number) {
        remember();
        values()[key] = v * unit;
        rebuildClimb();
        showClimb(climbTime, false);
      },
    };
    folder.add(proxy, 'value', min, max, step).decimals(step < 0.1 ? 2 : 1).name(label);
  };
  const whole = () => gaitParams;
  gaitSlider(motion, whole, 'swing', 'Two-wheel share (%)', 0.01, 20, 95, 1);
  gaitSlider(motion, whole, 'hubZ', 'Hub height (mm)', 0.001, 300, 2000, 1);
  gaitSlider(motion, whole, 'hubX', 'Hub ahead (runs)', 1, 0.5, 2.5, 0.01);
  gaitSlider(motion, whole, 'hubY', 'Hub left (mm)', 0.001, -300, 300, 1);
  const balancing = {
    get value() { return gaitParams.balance; },
    set value(on: boolean) { remember(); gaitParams.balance = on; gaitChanged(); },
  };
  motion.add(balancing, 'value').name('Balance on two wheels');
  gaitSlider(motion, whole, 'turn', 'Body heading at start (°)', DEG, 90, 360, 1);
  gaitSlider(motion, whole, 'turnSin', 'Turn wobble, sine (°)', DEG, -60, 60, 1);
  gaitSlider(motion, whole, 'turnCos', 'Turn wobble, cosine (°)', DEG, -60, 60, 1);
  const limits = gui.addFolder('Joint limits (°)');
  const limit = (joint: LimitName, end: 0 | 1, min: number, max: number, only?: LegType) => {
    const unit = joint === 'slide' ? 0.001 : DEG;
    const proxy = {
      get value() { return design.limits[joint][end] / unit; },
      set value(v: number) { design.limits[joint][end] = v * unit; },
    };
    const control = limits.add(proxy, 'value', min, max, 1).decimals(0).name(`${joint} ${end ? 'max' : 'min'}${joint === 'slide' ? ' (mm)' : ''}`)
      .onChange(() => changeDesign(() => {}));
    if (only) onlyFor(only, control);
  };
  limit('yaw', 0, -170, 0);
  limit('yaw', 1, 0, 170);
  limit('hip', 0, -120, 0, 'folding');
  limit('hip', 1, 0, 180, 'folding');
  limit('knee', 0, -180, 0, 'folding');
  limit('ankle', 0, -90, 0, 'folding');
  limit('ankle', 1, 0, 180, 'folding');
  limit('elbow', 0, -170, 170, 'sliding');
  limit('elbow', 1, -170, 170, 'sliding');
  limit('slide', 0, 60, 500, 'sliding');
  limit('slide', 1, 200, 1200, 'sliding');
  limits.close();

  const size = gui.addFolder('Robot dimensions');
  size.add(design, 'leg', { 'Folding (hip and knee)': 'folding', 'Flat arm, sliding shin': 'sliding' }).name('Leg type').onChange(() => {
    showLegControls();
    changeDesign(() => {});
  });
  onlyFor('sliding', size.add(design, 'shinTubes', 1, 5, 1).name('Shin tubes').onChange(() => changeDesign(() => {})));
  mmSlider(size, design, 'hubRadius', 'Hub radius', 40, 250, changeDesign);
  mmSlider(size, design, 'hubHeight', 'Hub height', 30, 300, changeDesign);
  mmSlider(size, design, 'hipRadius', 'Leg mount radius', 30, 250, changeDesign);
  mmSlider(size, design, 'thigh', 'Thigh or inner arm', 100, 600, changeDesign);
  mmSlider(size, design, 'forearm', 'Forearm or outer arm', 100, 600, changeDesign);
  onlyFor('folding', mmSlider(size, design, 'shin', 'Shin', 120, 600, changeDesign));
  mmSlider(size, design, 'linkRadius', 'Link radius', 8, 40, changeDesign);
  mmSlider(size, design, 'shinRadius', 'Shin radius', 6, 30, changeDesign);
  mmSlider(size, design, 'wheelRadius', 'Wheel radius', 25, 120, changeDesign);
  mmSlider(size, design, 'wheelWidth', 'Wheel width', 10, 48, changeDesign);
  size.close();

  const mass = gui.addFolder('Mass estimates (kg)');
  for (const key of ['hub', 'thigh', 'forearm', 'shin', 'wheel'] as const) {
    mass.add(design.mass, key, 0.1, key === 'hub' ? 20 : 4, 0.1).onChange(() => changeDesign(() => {}));
  }
  mass.close();

  const flight = gui.addFolder('Stairs');
  const changeStairs = (change: () => void) => {
    change();
    world = makeWorld(stairs);
    showStairs();
    rebuildClimb();
    if (presetName === null) return showClimb(climbTime);
    // The old pose rarely fits new stairs, so start the current pose again.
    pending = null;
    const next = makePreset(design, stairs, gaitParams, presetName);
    if (next) state = next;
    notice = next ? '' : `This design can't reach the "${presetName}" pose on these stairs`;
    refresh();
  };
  mmSlider(flight, stairs, 'rise', 'Rise', 100, 230, changeStairs, 0.5);
  mmSlider(flight, stairs, 'run', 'Run', 200, 400, changeStairs);
  mmSlider(flight, stairs, 'nosing', 'Nosing', 0, 40, changeStairs);
  mmSlider(flight, stairs, 'width', 'Width', 600, 1500, changeStairs);
  mmSlider(flight, stairs, 'railHeight', 'Rail height', 700, 1100, changeStairs);
  mmSlider(flight, stairs, 'railInset', 'Rail inset', 30, 150, changeStairs);
  for (const [key, label] of [
    ['wallLeft', 'Left wall'], ['wallRight', 'Right wall'], ['railLeft', 'Left rail'], ['railRight', 'Right rail'],
  ] as const) {
    flight.add(stairs, key).name(label).onChange(() => changeStairs(() => {}));
  }
  flight.close();

  const display = gui.addFolder('Display');
  escalatorControl = display.add({ get on() { return options.escalator; }, set on(v: boolean) { setEscalator(v); } }, 'on').name('Escalator (endless climb)');
  display.add(options, 'paths').name('Wheel paths').onChange(rebuildClimb);
  display.add(options, 'follow').name('Camera follows climb');
  display.add(options, 'com').name('Centre of mass').onChange(refresh);
  display.add(options, 'clearance').name('Closest gap').onChange(refresh);
  display.add(options, 'motors').name('Motors (today\'s layout)').onChange(refresh);
  display.close();
  showLegControls();
}

// ---- Status panel ----

const mm = (m: number) => `${(m * 1000).toFixed(0)} mm`;

function statusRows(): [string, string][] {
  const { balance, wheels, closest } = report;
  const balanceText = {
    stable: `Stable, ${mm(balance.offset)} inside the wheels`,
    balanced: 'Balanced on the line between wheels',
    tipping: `Would tip: ${mm(balance.offset)} off support`,
    airborne: 'No wheels on the ground',
  }[balance.support];
  return [
    ['Balance', balanceText],
    ...wheels.map((w, i): [string, string] => [
      `Wheel ${legName(i)}`, w.planted ? 'On the ground' : w.gap >= 0 ? `${mm(w.gap)} above surface` : `${mm(-w.gap)} below surface`,
    ]),
    ['Closest gap', closest ? `${mm(closest.distance)}: ${closest.a} to ${closest.b}` : `Over ${mm(SEARCH)}`],
    ['Motors', `${motorCount(design)} (${motorCount(design) / design.legs} per leg)`],
  ];
}

function climbRows(climb: ClimbAnalysis): [string, string][] {
  const bad = climb.samples.filter((s) => s.problems.length);
  const demands = Object.entries(climb.joints).filter(([name]) => name !== 'steer').map(([name, { min, max, speed }]): [string, string] =>
    [name[0].toUpperCase() + name.slice(1), `${showJoint(name, min)} to ${showJoint(name, max)}, peak ${showJoint(name, speed)}/step`]);
  const hits = climb.samples.filter((c) => c.pathHits.some(Boolean)).length;
  return [
    ['Whole climb', bad.length
      ? `Impossible for ${((100 * bad.length) / climb.samples.length).toFixed(0)}%; first at step ${bad[0].t.toFixed(2)}: ${bad[0].problems[0]}`
      : 'Possible throughout'],
    ...(hits ? [['Wheel path', `Hits the stairs or a wall for ${((100 * hits) / climb.samples.length).toFixed(0)}% (red on the path)`] as [string, string]] : []),
    ['Tightest gap', climb.closest
      ? `${mm(climb.closest.distance)} at step ${climb.closest.t.toFixed(2)}: ${climb.closest.a} to ${climb.closest.b}` : `Over ${mm(SEARCH)}`],
    ...demands,
    ['Legs above hub', climb.legsAbove > 0.001
      ? `Up to ${mm(climb.legsAbove)}${Number.isFinite(climb.clearAbove) ? `; clear within ${mm(Math.max(0, climb.clearAbove))} of its axis` : ''}` : 'None'],
    ['Width used', `${mm(climb.left)} left, ${mm(-climb.right)} right of middle`],
    ['Wheel travel', `${mm(climb.wheelTravel)} per step`],
    ...(gaitParams.balance ? [['Balance shift', `Moves the hub up to ${mm(gait.balanceShift())} off its path`] as [string, string]] : []),
    ['Mass sway', `${climb.sway.map((v) => (v * 1000).toFixed(0)).join(' / ')} mm forward / side / up`],
    ['Hub sway', `${climb.hubSway.map((v) => (v * 1000).toFixed(0)).join(' / ')} mm`],
  ];
}

function renderStatus() {
  const el = (tag: string, text = '', className = '') => {
    const e = document.createElement(tag);
    e.textContent = text;
    e.className = className;
    return e;
  };
  const ok = report.violations.length === 0;
  const tableOf = (rows: [string, string][]) => {
    const table = el('table');
    for (const [label, value] of rows) {
      const row = el('tr');
      row.append(el('th', label), el('td', value));
      table.append(row);
    }
    return table;
  };
  const suffix = library.isEdited() ? ' (edited, not saved)' : library.isBase() ? ' (base, read-only)' : '';
  statusPanel.replaceChildren(el('p', library.current + suffix, 'solution'));
  if (solutionNote) statusPanel.append(el('p', solutionNote, 'note'));
  statusPanel.append(el('h1', ok ? 'Pose is possible' : 'Pose is impossible', ok ? 'ok' : 'bad'));
  if (!ok) {
    const list = el('ul');
    list.append(...report.violations.slice(0, 8).map((v) => el('li', v.depth === undefined ? v.message : `${v.message} (${mm(v.depth)} overlap)`)));
    if (report.violations.length > 8) list.append(el('li', `and ${report.violations.length - 8} more`));
    statusPanel.append(list);
  }
  statusPanel.append(tableOf(statusRows()));
  if (notice) statusPanel.append(el('p', `Stopped: ${notice}`, 'blocked'));
  if (climb) statusPanel.append(el('h2', 'Climb summary'), tableOf(climbRows(climb)));
}

function refresh() {
  // On the climb, a leg that can't follow its path counts as a problem too.
  report = presetName === null && !posed ? climbProblems(design, world, gait, climbTime).report : validate(design, world, state);
  view.seeThroughHub = options.motors;
  view.setRobot(robotParts(design, state), report, options);
  view.setMotors(options.motors ? motorParts(design, state) : []);
  for (const c of poseControls) c.updateDisplay();
  renderStatus();
  syncHandle();
}

buildPanel();
showStairs();
view.lookAt(state.body.p);
rebuildClimb();
showClimb(0);

let lastFrame = performance.now();
function frame(now = performance.now()) {
  const elapsed = Math.min(0.1, (now - lastFrame) / 1000);
  lastFrame = now;
  if (playing) {
    let next = climbTime + (playing === 'up' ? elapsed : -elapsed) / options.secondsPerStep;
    if (options.escalator) {
      if (playing === 'up' && next >= LOOP.start + LOOP.steps) next -= LOOP.steps;
      if (playing === 'down' && next < LOOP.start) next += LOOP.steps;
    } else if (next <= 0 || next >= gait.length) play(null);
    showClimb(next);
  }
  advance();
  view.render();
  requestAnimationFrame(frame);
}
frame();
