/**
 * The pirouette climb for a three-legged robot.
 *
 * Time t is measured in steps climbed. During step n one leg swings from tread n to tread n+3 while
 * the other two stand on treads n+1 and n+2; then all three stand until the next step begins. Every
 * leg does the same thing one step apart, so one wheel path describes the whole climb.
 *
 * The wheel path is the input: points on the tread and in the air. Everything else follows from it:
 *  - steering: a planted wheel always points along its path, so it never slips sideways;
 *  - sideways position of the centre of mass: with two wheels down it must be over the line between
 *    them. Forward and upward it moves at constant velocity (plus optional sway);
 *  - hub position and joint angles. Joints never pass their limits or turn faster than MAX_TURN_RATE;
 *    a leg that can't follow its path gets as close as it can.
 * Points of the hub's path can also be fixed, in any direction; the centre of mass then moves to suit.
 * The body turns steadily, 120 degrees per step, with an optional wobble.
 *
 * Descending is the same motion run backwards.
 */
import { centreOfMass } from './balance';
import type { RobotDesign } from './design';
import { footPose, legJoints, reachWithin, type BodyPose, type FootPose, type LegJoints, type RobotState } from './kinematics';
import { DEG, add, dist, lerp, norm, scale, sub, wrap, type Vec3 } from './math';
import { treadCentre, type StairSpec } from './stairs';

export type Vec2 = [number, number];
/** Once-per-step sine and cosine, then twice-per-step, in metres. */
export type Harmonics = [number, number, number, number];

/** A point of the hub's path: forward, left, up. Null where it is left to follow from the rest. */
export type HubPoint = [number | null, number | null, number | null];

/** Distances are metres unless given in stair runs or rises; times are fractions of a step. */
export interface GaitParams {
  /** Share of each step spent on two wheels. */
  swing: number;
  /**
   * Wheel path on the tread, equally spaced in time from landing to lift-off:
   * forward from the middle of the tread, and left from the middle of the stairs.
   */
  ground: Vec2[];
  /** Wheel path in the air, equally spaced in time: forward (runs) and up (rises) from the tread it left, and left. */
  air: Vec3[];
  /** Centre of mass at t = 0, from the middle of tread 0: forward (runs) and up. */
  comX: number;
  comZ: number;
  swayX: Harmonics;
  swayZ: Harmonics;
  /** Body heading at t = 0 (radians), and a once-per-step wobble added to the steady turn. */
  turn: number;
  turnSin: number;
  turnCos: number;
  /**
   * Hub positions at the same times as the wheel's points (those in the air, then on the tread), less steady travel (one run and rise per step): forward (runs) from
   * the middle of tread 0, left and up (metres) from the middle of the stairs and the floor.
   */
  hub: HubPoint[];
}

export const freeHub = (points: number): HubPoint[] => Array.from({ length: points }, () => [null, null, null]);

/** A rough sketch to start from; the legs can't follow it. Working climbs are in solutions/base. */
export const defaultGait = (): GaitParams => ({
  swing: 0.5,
  ground: [[0, -0.28], [0, 0.15], [0, 0.25], [0, 0], [0, -0.25], [0, -0.28]],
  air: [[0.5, -0.3, 1.5], [1.5, -0.35, 2.5], [2.5, -0.33, 3.3]],
  comX: 1.27,
  comZ: 0.75,
  swayX: [0, 0, 0, 0],
  swayZ: [0, 0, 0, 0],
  turn: 4,
  turnSin: 0,
  turnCos: 0,
  hub: freeHub(9),
});

const GRID = 240;

/** Cubic through (0, a) and (1, b) with end slopes da, db. */
function hermite(t: number, a: number, da: number, b: number, db: number): number {
  const [t2, t3] = [t * t, t * t * t];
  return a * (2 * t3 - 3 * t2 + 1) + da * (t3 - 2 * t2 + t) + b * (3 * t2 - 2 * t3) + db * (t3 - t2);
}

/**
 * Smooth curve through knots at increasing times. Each slope depends only on its neighbours, so
 * moving one knot leaves distant parts of the curve alone.
 */
function curve(times: number[], values: number[], slopes?: number[]): (t: number) => number {
  const m = slopes ?? values.map((_, i) => {
    const [a, b] = [Math.max(0, i - 1), Math.min(values.length - 1, i + 1)];
    return (values[b] - values[a]) / (times[b] - times[a]);
  });
  return (t) => {
    let i = 0;
    while (i < times.length - 2 && t > times[i + 1]) i++;
    const h = times[i + 1] - times[i];
    return hermite((t - times[i]) / h, values[i], m[i] * h, values[i + 1], m[i + 1] * h);
  };
}

/** Smooth curve that repeats every step, through the given points; constant if there is only one. */
function periodic(times: number[], values: number[]): (phase: number) => number {
  if (times.length < 2) return () => values[0] ?? 0;
  return curve([-1, 0, 1].flatMap((n) => times.map((t) => t + n)), [values, values, values].flat());
}

const harmonics = (h: Harmonics, t: number) => {
  const a = 2 * Math.PI * t;
  return h[0] * Math.sin(a) + h[1] * Math.cos(a) + h[2] * Math.sin(2 * a) + h[3] * Math.cos(2 * a);
};

/** Times of the path's points, in steps since the leg lifted off: first those in the air, then on the tread. */
export function knotTimes(g: GaitParams): { air: number[]; ground: number[] } {
  return {
    air: g.air.map((_, i) => (g.swing * (i + 1)) / (g.air.length + 1)),
    ground: g.ground.map((_, i) => g.swing + ((3 - g.swing) * i) / (g.ground.length - 1)),
  };
}

/** Times of the hub's points: the same moments of a leg's three-step cycle as the wheel's points. */
export function hubTimes(g: GaitParams): number[] {
  const { air, ground } = knotTimes(g);
  return [...air, ...ground];
}

/** Hub points closer together than this, in steps, count as the same moment. */
const SAME_MOMENT = 0.05;
/** The hub repeats its motion every step, so only the time within a step matters. */
const withinStep = (t: number) => {
  const phase = t - Math.floor(t);
  return phase > 1 - 1e-9 ? 0 : phase;
};
const apart = (a: number, b: number) => {
  const gap = Math.abs(withinStep(a) - withinStep(b));
  return Math.min(gap, 1 - gap);
};
/** Other hub points at the same moment of the repeating motion as point k; only one of them can be fixed. */
export function linkedHubPoints(g: GaitParams, k: number): number[] {
  const times = hubTimes(g);
  return times.flatMap((t, i) => (i !== k && apart(t, times[k]) < SAME_MOMENT ? [i] : []));
}

/** Carry fixed hub points over to a path with points at other times: each goes to the nearest new one. */
export function moveHubPoints(hub: HubPoint[], from: number[], to: number[]): HubPoint[] {
  const next = freeHub(to.length);
  for (const axis of [0, 1, 2]) {
    const pins = hub.flatMap((p, k) => (p[axis] === null ? [] : [{ phase: withinStep(from[k]), value: p[axis] }]))
      .sort((a, b) => a.phase - b.phase);
    const path = periodic(pins.map((p) => p.phase), pins.map((p) => p.value));
    const taken: number[] = [];
    for (const pin of pins) {
      const free = to.map((_, i) => i).filter((i) => taken.every((j) => apart(to[i], to[j]) >= SAME_MOMENT));
      if (!free.length) break;
      const nearest = free.reduce((best, i) => (apart(to[i], pin.phase) < apart(to[best], pin.phase) ? i : best));
      taken.push(nearest);
      next[nearest][axis] = path(withinStep(to[nearest]));
    }
  }
  return next;
}

/** One leg's three-step cycle: swing from tread 0 to tread 3, then stand there. Relative to the middle of tread 0. */
function wheelCycle(g: GaitParams, run: number, rise: number) {
  const { air, ground } = knotTimes(g);
  const last = ground.length - 1;
  const lift: Vec2 = g.ground[last];
  // Neighbouring cycles' points are included so that speed is continuous at lift-off and landing.
  const times = [ground[last - 1] - 3, 0, ...air, ...ground, 3 + air[0]];
  const x = curve(times, [
    g.ground[last - 1][0], lift[0], ...g.air.map((a) => a[0] * run),
    ...g.ground.map((p) => 3 * run + p[0]), 3 * run + g.air[0][0] * run,
  ]);
  const y = curve(times, [g.ground[last - 1][1], lift[1], ...g.air.map((a) => a[1]), ...g.ground.map((p) => p[1]), g.air[0][1]]);
  const zTimes = [0, ...air, g.swing];
  const zValues = [0, ...g.air.map((a) => a[2] * rise), 3 * rise];
  const zSlopes = zValues.map((_, i) =>
    (i === 0 || i === zValues.length - 1 ? 0 : (zValues[i + 1] - zValues[i - 1]) / (zTimes[i + 1] - zTimes[i - 1])));
  const z = curve(zTimes, zValues, zSlopes);

  // Rolling direction along the tread. A wheel rolls equally well backwards, so only turns of up to
  // 90 degrees are ever needed between one moment and the next.
  const step = (3 - g.swing) / GRID;
  const headings: number[] = [];
  for (let i = 0; i <= GRID; i++) {
    const u = g.swing + i * step;
    const [a, b] = [Math.max(g.swing, u - step / 2), Math.min(3, u + step / 2)];
    const [dx, dy] = [x(b) - x(a), y(b) - y(a)];
    const before = headings[i - 1] ?? Math.PI / 2;
    const turn = wrap(2 * (Math.atan2(dy, dx) - before)) / 2;
    headings.push(Math.hypot(dx, dy) < 1e-7 ? before : before + turn);
  }
  const landing = headings[GRID] + wrap(2 * (headings[0] - headings[GRID])) / 2;

  return (u: number): { x: number; y: number; z: number; heading: number; planted: boolean } => {
    const planted = u >= g.swing;
    let heading: number;
    if (planted) {
      const i = Math.min(GRID - 1, Math.floor((u - g.swing) / step));
      heading = lerp(headings[i], headings[i + 1], (u - g.swing) / step - i);
    } else {
      const q = u / g.swing;
      heading = lerp(headings[GRID], landing, q * q * (3 - 2 * q));
    }
    return { x: x(u), y: y(u), z: planted ? 3 * rise : z(u), heading, planted };
  };
}

/**
 * The same wheel path described by a different number of points. The new points lie on the old path, but
 * the curve between them differs a little: by some 15 mm when doubling the points, more for odd changes.
 */
export function withPathPoints(g: GaitParams, { run, rise }: StairSpec, air: number, ground: number): GaitParams {
  const next = structuredClone(g);
  if (air === g.air.length && ground === g.ground.length) return next;
  const wheel = wheelCycle(g, run, rise);
  next.air = Array.from({ length: air }, () => [0, 0, 0]);
  next.ground = Array.from({ length: ground }, () => [0, 0]);
  const times = knotTimes(next);
  next.air = times.air.map(wheel).map((p) => [p.x / run, p.y, p.z / rise]);
  next.ground = times.ground.map(wheel).map((p) => [p.x - 3 * run, p.y]);
  next.hub = moveHubPoints(g.hub, hubTimes(g), hubTimes(next));
  return next;
}

export interface Foot extends FootPose { planted: boolean }

export interface Gait {
  /** Steps climbed from the first pose (wheels on the floor and treads 1, 2) to the last (on the landing). */
  length: number;
  feet: (t: number) => Foot[];
  com: (t: number) => Vec3;
  /** Pose at time t, and how far each wheel is from its path (0 if the leg can follow it). */
  pose: (t: number) => GaitPose;
  /** How far the hub passes from the worst of its fixed points, metres. */
  hubError: number;
}
export interface GaitPose { state: RobotState; misses: number[] }

/** Wheels closer to their path than this count as on it. */
export const MISS_TOLERANCE = 1e-4;
/** Fastest a joint may turn, radians per step climbed. */
export const MAX_TURN_RATE = 1440 * DEG;
/** Poses per step that are worked out in order, each continuing from the last. */
const TRACK = 60;

/** The cycle a leg is in at time t, and the time since it last lifted off. */
export function legCycle(leg: number, t: number): { fromTread: number; phase: number } {
  const cycle = Math.floor((t + leg) / 3);
  return { fromTread: 3 * cycle - leg, phase: t + leg - 3 * cycle };
}

export function buildGait(d: RobotDesign, stairs: StairSpec, g: GaitParams): Gait {
  if (d.legs !== 3) throw new Error('The pirouette gait needs three legs');
  const { run, rise } = stairs;
  const wheel = wheelCycle(g, run, rise);
  const origin = treadCentre(stairs, 0);

  const feet = (t: number): Foot[] => [0, 1, 2].map((leg) => {
    const { fromTread, phase } = legCycle(leg, t);
    const p = wheel(phase);
    return {
      point: [origin + fromTread * run + p.x, p.y, fromTread * rise + p.z],
      heading: p.heading,
      planted: p.planted,
    };
  });

  /** Added to the centre of mass's path to bring the hub through its fixed points. */
  let shift: [x: (phase: number) => number, y: (phase: number) => number, z: (phase: number) => number] = [() => 0, () => 0, () => 0];
  const phaseOf = (t: number) => t - Math.floor(t);

  const comX = (t: number) => (g.comX + t) * run + harmonics(g.swayX, t) + shift[0](phaseOf(t));
  /** Where the line between the two standing wheels crosses the centre of mass's forward position. */
  const onLine = (phase: number) => {
    const [a, b] = [wheel(phase + 2), wheel(phase + 1)];
    const [ax, bx] = [a.x - 2 * run, b.x - run];
    return a.y + ((b.y - a.y) * (comX(phase) - ax)) / Math.max(0.02, bx - ax);
  };
  // With three wheels down it is free to drift smoothly from one line to the next.
  const e = 1e-3;
  const drift = 1 - g.swing;
  let ends = { leave: 0, leaveSpeed: 0, arrive: 0, arriveSpeed: 0 };
  function setEnds() {
    const [leave, arrive] = [onLine(g.swing), onLine(0)];
    ends = { leave, arrive, leaveSpeed: (leave - onLine(g.swing - e)) / e, arriveSpeed: (onLine(e) - arrive) / e };
  }
  setEnds();
  const com = (t: number): Vec3 => {
    const phase = phaseOf(t);
    const y = phase <= g.swing
      ? onLine(phase)
      : hermite((phase - g.swing) / drift, ends.leave, ends.leaveSpeed * drift, ends.arrive, ends.arriveSpeed * drift);
    return [origin + comX(t), y + shift[1](phase), g.comZ + rise * t + harmonics(g.swayZ, t) + shift[2](phase)];
  };

  /**
   * Solve one moment. Without `previous`, each leg takes the best pose however far away it is.
   * Legs given in `held` keep those joint angles.
   */
  function settle(t: number, previous: RobotState | null, maxTurn: number, held?: (LegJoints | null)[]): GaitPose {
    const targets = feet(t);
    const goal = com(t);
    const yaw = g.turn + 120 * DEG * t + g.turnSin * Math.sin(2 * Math.PI * t) + g.turnCos * Math.cos(2 * Math.PI * t);
    // The hub's offset from the centre of mass changes slowly, so start from the previous one.
    const offset: Vec3 = previous ? sub(previous.body.p, centreOfMass(d, previous)) : [0, 0, 0];
    let body: BodyPose = { p: add(goal, offset), yaw, pitch: 0, roll: 0 };
    // How far the centre of mass moves when the hub does, along each axis. Planted wheels stay behind,
    // so it is less than one; each round measures it again from the last move.
    const gain: Vec3 = [0.77, 0.77, 0.77];
    let last: { body: Vec3; com: Vec3 } | null = null;
    for (let i = 0; ; i++) {
      const solved = targets.map((f, leg) => {
        const joints = held?.[leg];
        if (!joints) return reachWithin(d, body, leg, f, previous?.legs[leg] ?? null, maxTurn);
        const legs = targets.map(() => joints);
        return { joints, miss: dist(footPose(d, { body, legs }, leg).point, f.point) };
      });
      const state = { body, legs: solved.map((s) => s.joints) };
      const now = centreOfMass(d, state);
      const miss = sub(goal, now);
      if (norm(miss) < 1e-5 || i === 40) return { state, misses: solved.map((s) => s.miss) };
      for (const axis of [0, 1, 2]) {
        const moved = last ? body.p[axis] - last.body[axis] : 0;
        const measured = last && Math.abs(moved) > 1e-6 ? (now[axis] - last.com[axis]) / moved : 0;
        // Ignore nonsense from a leg switching poses, and fall back on the safe value if it goes on.
        gain[axis] = i < 15 && measured > 0.4 && measured < 1.3 ? measured : 0.77;
      }
      last = { body: body.p, com: now };
      body = { ...body, p: [0, 1, 2].map((axis) => body.p[axis] + miss[axis] / gain[axis]) as Vec3 };
    }
  }

  // Move the centre of mass until the hub passes through its fixed points.
  const when = hubTimes(g).map(withinStep);
  const fixed = g.hub.flatMap((p, k) => p.flatMap((value, axis) => (value === null ? [] : [{ k, axis, value, by: 0 }])));
  // Of points fixed at the same moment only the first is followed; hubError shows how badly others fit.
  const pins = fixed
    .filter((p, i) => !fixed.slice(0, i).some((q) => q.axis === p.axis && apart(when[p.k], when[q.k]) < SAME_MOMENT))
    .sort((p, q) => when[p.k] - when[q.k]);
  const applyPins = () => {
    const along = (axis: number) => pins.filter((p) => p.axis === axis).map((p) => ({ at: when[p.k], by: p.by, pin: true }));
    const smooth = (knots: { at: number; by: number }[]) => periodic(knots.map((k) => k.at), knots.map((k) => k.by));
    // Sideways, two-wheel balance decides. Holding the change to zero at lift-off and landing keeps a
    // point fixed on three wheels from upsetting it, unless a point is fixed at one of those moments.
    const side = along(1);
    let sideways = (_: number) => 0;
    if (side.length) {
      const still = [0, g.swing].filter((b) => side.every((p) => apart(p.at, b) >= SAME_MOMENT));
      const step = [...side, ...still.map((at) => ({ at, by: 0, pin: false }))].sort((p, q) => p.at - q.at);
      const knots = [-1, 0, 1].flatMap((n) => step.map((p) => ({ ...p, at: p.at + n })));
      const slopes = knots.map((p, i) => {
        const [before, after] = [knots[i - 1], knots[i + 1]];
        return p.pin && before && after ? (after.by - before.by) / (after.at - before.at) : 0;
      });
      sideways = curve(knots.map((p) => p.at), knots.map((p) => p.by), slopes);
    }
    shift = [smooth(along(0)), sideways, smooth(along(2))];
    setEnds();
  };
  const unit = [run, 1, 1];
  const start: Vec3 = [origin, 0, 0];
  const steady: Vec3 = [run, 0, rise];
  const errorOf = (p: (typeof fixed)[number], hub: Vec3) =>
    start[p.axis] + p.value * unit[p.axis] + steady[p.axis] * when[p.k] - hub[p.axis];
  /** Nudge the centre of mass towards fixing the hub's error at each point; returns the largest error. */
  const correct = (solve: (t: number) => GaitPose) => {
    applyPins();
    const hubs = when.map((t, k) => (pins.some((p) => p.k === k) ? solve(t).state.body.p : null));
    const errors = pins.map((p) => errorOf(p, hubs[p.k]!));
    const worst = Math.max(...errors.map(Math.abs));
    if (worst > 1e-5) pins.forEach((p, i) => { p.by += 0.7 * errors[i]; });
    return worst;
  };

  /** The same pose n steps later: each leg takes over from the next one and the body has turned a third. */
  const later = ({ state, misses }: GaitPose, n: number): GaitPose => {
    const from = (leg: number) => (((leg + n) % 3) + 3) % 3;
    const { body } = state;
    return {
      state: {
        body: { ...body, p: add(body.p, scale(steady, n)), yaw: body.yaw + 120 * DEG * n },
        legs: state.legs.map((_, leg) => state.legs[from(leg)]),
      },
      misses: misses.map((_, leg) => misses[from(leg)]),
    };
  };

  // Every step is the same, so work out one, repeating it until the legs end it as they began.
  let track: GaitPose[] | null = null;
  const solveTrack = () => {
    let first = settle(0, null, Infinity);
    for (let lap = 0; ; lap++) {
      const poses = [first];
      for (let i = 1; i <= TRACK; i++) poses.push(settle(i / TRACK, poses[i - 1].state, MAX_TURN_RATE / TRACK));
      const next = later(poses[TRACK], -1);
      const change = Math.max(...next.state.legs.flatMap((j, leg) =>
        legJoints(d).map((name) => Math.abs(j[name] - first.state.legs[leg][name]))));
      if (change < 1e-4 || lap === 9) return poses;
      first = next;
    }
  };

  const pose: Gait['pose'] = (t) => {
    track ??= solveTrack();
    const step = Math.floor(t);
    const phase = t - step;
    const i = Math.floor(phase * TRACK + 1e-6);
    const since = phase - i / TRACK;
    if (since < 1e-9) return later(track[i], step);
    const [a, b] = [track[i], track[i + 1]];
    // A leg off its path may be choosing between poses, so take it straight from one to the next.
    const f = since * TRACK;
    const held = a.state.legs.map((from, leg) => {
      if (Math.max(a.misses[leg], b.misses[leg]) <= MISS_TOLERANCE) return null;
      const to = b.state.legs[leg];
      const between = { ...from, steer: lerp(from.steer, to.steer, f) };
      for (const name of legJoints(d)) between[name] = lerp(from[name], to[name], f);
      return between;
    });
    return later(settle(phase, a.state, MAX_TURN_RATE * since, held), step);
  };

  let hubError = 0;
  if (pins.length) {
    let best = { error: Infinity, by: pins.map(() => 0) };
    /** Try the current nudges in the whole motion, remember them if they are the best yet, and improve them. */
    const attempt = () => {
      const by = pins.map((p) => p.by);
      track = null;
      const error = correct(pose);
      if (error < best.error) best = { error, by };
      return error;
    };
    // The motion may already pass through the points. If not, get close by solving each on its own,
    // which is quick, then finish with the whole motion, where a leg that can't keep up hangs differently.
    if (attempt() > 1e-4) {
      for (let pass = 0; pass < 25 && correct((t) => settle(t, null, Infinity)) > 1e-5; pass++);
      let before = Infinity;
      for (let pass = 0; pass < 8; pass++) {
        const error = attempt();
        // No longer improving: a leg switches between two poses here, and neither puts the hub on the point.
        if (error < 1e-4 || error > 0.8 * before) break;
        before = error;
      }
    }
    pins.forEach((p, i) => { p.by = best.by[i]; });
    applyPins();
    track = null;
    hubError = Math.max(best.error, ...fixed.filter((p) => !pins.includes(p)).map((p) => Math.abs(errorOf(p, pose(when[p.k]).state.body.p))));
  }

  return { length: stairs.risers - 2, feet, com, pose, hubError };
}
