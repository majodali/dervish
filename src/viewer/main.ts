import GUI, { type Controller } from 'lil-gui';
import * as THREE from 'three';
import { balancedBody } from '../core/balance';
import { defaultDesign, legName, motorCount, type Range } from '../core/design';
import { footPose, solvePose, type BodyPose, type JointName, type RobotState } from '../core/kinematics';
import { DEG, nearest, wrap } from '../core/math';
import { applyMove, type Move } from '../core/motion';
import { robotParts } from '../core/parts';
import { PRESETS, makePreset, type PresetName } from '../core/presets';
import { defaultStairs } from '../core/stairs';
import { SEARCH, initCollision, makeWorld, validate, type Report } from '../core/validate';
import { SceneView, type Selection } from './scene';

await initCollision();

const design = defaultDesign();
const stairs = defaultStairs();
const options = { holdWheels: true, block: true, com: true, clearance: true };

let world = makeWorld(stairs);
let presetName: PresetName = 'Stairs: three wheels';
let state: RobotState = makePreset(design, stairs, presetName)!;
let report: Report;
let pending: Move | null = null;
let selection: Selection = null;
let notice = '';

const view = new SceneView(document.querySelector('#view')!);
const statusPanel = document.querySelector('#status')!;
const gui = new GUI({ title: 'Dervish', width: 320 });

// ---- Moves: the newest request wins, and each frame carries out part of it ----

const STEPS_PER_FRAME = 24;

function request(move: Move) {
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

// ---- Drag handles ----

function select(s: Selection) {
  selection = s;
  if (s === null) view.gizmo.detach();
  else view.gizmo.attach(view.handle);
  updateGizmoAxes();
  syncHandle();
}

function updateGizmoAxes() {
  // A wheel can only turn about the vertical; its tilt follows the body.
  const wheelTurn = view.gizmo.mode === 'rotate' && typeof selection === 'number';
  view.gizmo.showX = view.gizmo.showY = !wheelTurn;
  view.gizmo.showE = !wheelTurn;
}

/** Put the handle back on the selected item (it runs ahead when a move is blocked). */
function syncHandle() {
  if (selection === null || view.gizmo.dragging) return;
  if (selection === 'body') {
    const { p, yaw, pitch, roll } = state.body;
    view.handle.position.set(...p);
    view.handle.rotation.set(roll, pitch, yaw, 'ZYX');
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
  } else if (selection !== null) {
    request({ type: 'foot', leg: selection, foot: { point: [p.x, p.y, p.z], heading: e.z } });
  }
});
view.gizmo.addEventListener('dragging-changed', (e) => { if (!e.value) syncHandle(); });

window.addEventListener('keydown', (e) => {
  if (e.target instanceof HTMLInputElement || e.ctrlKey || e.metaKey || e.altKey) return;
  const key = e.key.toLowerCase();
  if (key === 't') view.gizmo.setMode('translate');
  else if (key === 'r') view.gizmo.setMode('rotate');
  else if (key === 'escape') return select(null);
  updateGizmoAxes();
});

// ---- Control panel ----

/** Controls showing the pose, refreshed whenever it changes. */
const poseControls: Controller[] = [];

/** A slider whose value lives in `state`, so it stops where the robot stops. */
function poseSlider(folder: GUI, label: string, [min, max]: Range, step: number, get: () => number, set: (v: number) => void) {
  const proxy = { get value() { return get(); }, set value(v: number) { set(v); } };
  poseControls.push(folder.add(proxy, 'value', min, max, step).decimals(1).name(label));
}

function loadPreset(name: PresetName) {
  const next = makePreset(design, stairs, name);
  pending = null;
  if (next) {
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
  pending = null;
  const next = solvePose(design, state.body, feet, state.legs);
  if (next) state = next;
  notice = next ? '' : 'The legs no longer reach their previous positions';
  refresh();
}

function buildPanel() {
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

  for (let leg = 0; leg < design.legs; leg++) {
    const folder = gui.addFolder(`Leg ${legName(leg)} joints`);
    folder.onOpenClose((f) => { if (!f._closed) select(leg); });
    const joint = (label: string, name: JointName, range: Range) => {
      poseSlider(folder, label, [range[0] / DEG, range[1] / DEG], 0.5, () => state.legs[leg][name] / DEG,
        (v) => request({ type: 'joint', leg, joint: name, value: v * DEG }));
    };
    // Wider than the design's limits, which are editable; moves stop at the limit.
    joint('Yaw (°)', 'yaw', [-120 * DEG, 120 * DEG]);
    joint('Hip (°)', 'hip', [-120 * DEG, 180 * DEG]);
    joint('Knee (°)', 'knee', [-180 * DEG, 0]);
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
    folder.add(proxy, 'value', min, max, step).decimals(1).name(`${label} (mm)`);
  };

  const size = gui.addFolder('Robot dimensions');
  mmSlider(size, design, 'hubRadius', 'Hub radius', 40, 250, changeDesign);
  mmSlider(size, design, 'hubHeight', 'Hub height', 30, 300, changeDesign);
  mmSlider(size, design, 'hipRadius', 'Leg mount radius', 30, 250, changeDesign);
  mmSlider(size, design, 'thigh', 'Thigh', 100, 600, changeDesign);
  mmSlider(size, design, 'forearm', 'Forearm', 100, 600, changeDesign);
  mmSlider(size, design, 'shin', 'Shin', 120, 600, changeDesign);
  mmSlider(size, design, 'linkRadius', 'Link radius', 8, 40, changeDesign);
  mmSlider(size, design, 'shinRadius', 'Shin radius', 6, 30, changeDesign);
  mmSlider(size, design, 'wheelRadius', 'Wheel radius', 25, 120, changeDesign);
  mmSlider(size, design, 'wheelWidth', 'Wheel width', 10, 48, changeDesign);
  size.close();

  const limits = gui.addFolder('Joint limits (°)');
  const limit = (joint: keyof typeof design.limits, end: 0 | 1, min: number, max: number) => {
    const proxy = {
      get value() { return design.limits[joint][end] / DEG; },
      set value(v: number) { design.limits[joint][end] = v * DEG; },
    };
    limits.add(proxy, 'value', min, max, 1).decimals(0).name(`${joint} ${end ? 'max' : 'min'}`).onChange(refresh);
  };
  limit('yaw', 0, -120, 0);
  limit('yaw', 1, 0, 120);
  limit('hip', 0, -120, 0);
  limit('hip', 1, 0, 180);
  limit('knee', 0, -180, 0);
  limit('ankle', 0, -90, 0);
  limit('ankle', 1, 0, 180);
  limits.close();

  const mass = gui.addFolder('Mass estimates (kg)');
  for (const key of ['hub', 'thigh', 'forearm', 'shin', 'wheel'] as const) {
    mass.add(design.mass, key, 0.1, key === 'hub' ? 20 : 4, 0.1).onChange(refresh);
  }
  mass.close();

  const flight = gui.addFolder('Stairs');
  const changeStairs = (change: () => void) => {
    change();
    world = makeWorld(stairs);
    view.setStairs(world.obstacles);
    // The old pose rarely fits new stairs, so start the current pose again.
    pending = null;
    const next = makePreset(design, stairs, presetName);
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
  display.add(options, 'com').name('Centre of mass').onChange(refresh);
  display.add(options, 'clearance').name('Closest gap').onChange(refresh);
  display.close();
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

function renderStatus() {
  const el = (tag: string, text = '', className = '') => {
    const e = document.createElement(tag);
    e.textContent = text;
    e.className = className;
    return e;
  };
  const ok = report.violations.length === 0;
  const table = el('table');
  for (const [label, value] of statusRows()) {
    const row = el('tr');
    row.append(el('th', label), el('td', value));
    table.append(row);
  }
  statusPanel.replaceChildren(el('h1', ok ? 'Pose is possible' : 'Pose is impossible', ok ? 'ok' : 'bad'));
  if (!ok) {
    const list = el('ul');
    list.append(...report.violations.slice(0, 8).map((v) => el('li', v.depth === undefined ? v.message : `${v.message} (${mm(v.depth)} overlap)`)));
    if (report.violations.length > 8) list.append(el('li', `and ${report.violations.length - 8} more`));
    statusPanel.append(list);
  }
  statusPanel.append(table);
  if (notice) statusPanel.append(el('p', `Stopped: ${notice}`, 'blocked'));
}

function refresh() {
  report = validate(design, world, state);
  view.setRobot(robotParts(design, state), report, options);
  for (const c of poseControls) c.updateDisplay();
  renderStatus();
  syncHandle();
}

buildPanel();
view.setStairs(world.obstacles);
loadPreset(presetName);

function frame() {
  advance();
  view.render();
  requestAnimationFrame(frame);
}
frame();
