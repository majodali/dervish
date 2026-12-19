/**
 * The pirouette climb for a three-legged robot.
 *
 * Time t is measured in steps climbed. During step n one leg swings from tread n to tread n+3 while
 * the other two stand on treads n+1 and n+2; then all three stand until the next step begins. Every
 * leg does the same thing one step apart, so one wheel path describes the whole climb.
 *
 * The wheel path is the input: points on the tread and in the air. Everything else follows from it:
 *  - steering: a planted wheel always points along its path, so it never slips sideways;
 *  - joint angles. Joints never pass their limits or turn faster than MAX_TURN_RATE; a leg that can't
 *    follow its path gets as close as it can.
 * The hub has a path of its own: steady travel in a straight line, plus the offsets of its points.
 * The centre of mass has no path; it is wherever the robot puts it. With two wheels down, the hub
 * shifts just enough to balance on the line between them, unless that is turned off.
 * The body turns steadily, 120 degrees per step, with an optional wobble.
 *
 * Descending is the same motion run backwards.
 */
import { centreOfMass } from './balance';
import type { RobotDesign } from './design';
import { footPose, legJoints, reachWithin, type BodyPose, type FootPose, type LegJoints, type RobotState } from './kinematics';
import { DEG, add, dist, lerp, nearest, scale, wrap, type Vec3 } from './math';
import { massHeight, misses, paces, shiftsFor, type Miss } from './momentum';
import type { MotorLimits } from './motors';
import { treadCentre, type StairSpec } from './stairs';

export type Vec2 = [number, number];
/** A point of the hub's path: forward, left, up. Null where it follows smoothly from the points around it. */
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
  /** Hub at t = 0: forward from the middle of tread 0 (runs), left from the middle of the stairs, and up from the floor. */
  hubX: number;
  hubY: number;
  hubZ: number;
  /** Shift the hub to keep the centre of mass over the line between the wheels while only two are down. */
  balance: boolean;
  /** Body heading at t = 0 (radians), and a once-per-step wobble added to the steady turn. */
  turn: number;
  turnSin: number;
  turnCos: number;
  /**
   * Offsets of the hub from steady straight-line travel, at `hubTimes`: forward (runs), left and up (metres).
   * There are as many as there are points on the wheel's path.
   */
  hub: HubPoint[];
}

export const freeHub = (points: number): HubPoint[] => Array.from({ length: points }, () => [null, null, null]);

/** A rough sketch to start from; the legs can't follow it. Working climbs are in solutions/base. */
export const defaultGait = (): GaitParams => ({
  swing: 0.5,
  ground: [[0, -0.28], [0, 0.15], [0, 0.25], [0, 0], [0, -0.25], [0, -0.28]],
  air: [[0.5, -0.3, 1.5], [1.5, -0.35, 2.5], [2.5, -0.33, 3.3]],
  hubX: 1.27,
  hubY: 0,
  hubZ: 0.95,
  balance: true,
  turn: 4,
  turnSin: 0,
  turnCos: 0,
  hub: freeHub(9),
});

const GRID = 240;

/** Cubic through (0, a) and (1, b) with end slopes da, db. */
export function hermite(t: number, a: number, da: number, b: number, db: number): number {
  const [t2, t3] = [t * t, t * t * t];
  return a * (2 * t3 - 3 * t2 + 1) + da * (t3 - 2 * t2 + t) + b * (3 * t2 - 2 * t3) + db * (t3 - t2);
}

/**
 * Smooth curve through knots at increasing times. Each slope depends only on its neighbours, so
 * moving one knot leaves distant parts of the curve alone.
 */
export function curve(times: number[], values: number[], slopes?: number[]): (t: number) => number {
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

/** Times of the path's points, in steps since the leg lifted off: first those in the air, then on the tread. */
export function knotTimes(g: GaitParams): { air: number[]; ground: number[] } {
  return {
    air: g.air.map((_, i) => (g.swing * (i + 1)) / (g.air.length + 1)),
    ground: g.ground.map((_, i) => g.swing + ((3 - g.swing) * i) / (g.ground.length - 1)),
  };
}

/** The hub repeats its motion every step, so only the time within a step matters. */
const withinStep = (t: number) => {
  const phase = t - Math.floor(t);
  return phase > 1 - 1e-9 ? 0 : phase;
};

/** Times of the hub's points: as many as the wheel's path has, evenly spaced through the hub's one-step cycle. */
export function hubTimes(g: GaitParams): number[] {
  return g.hub.map((_, i) => i / g.hub.length);
}

/** The hub's offset along an axis at any time, through its fixed points. */
export function hubOffset(g: GaitParams, axis: number): (t: number) => number {
  const fixed = hubTimes(g).flatMap((time, k) => (g.hub[k][axis] === null ? [] : [{ time, offset: g.hub[k][axis] }]));
  const path = periodic(fixed.map((p) => p.time), fixed.map((p) => p.offset));
  return (t) => path(withinStep(t));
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
  next.hub = freeHub(air + ground);
  for (const axis of [0, 1, 2]) {
    if (g.hub.every((p) => p[axis] === null)) continue;
    const offset = hubOffset(g, axis);
    hubTimes(next).forEach((t, k) => { next.hub[k][axis] = offset(t); });
  }
  return next;
}

export interface Foot extends FootPose { planted: boolean }

export interface Gait {
  /** Steps climbed from the first pose (wheels on the floor and treads 1, 2) to the last (on the landing). */
  length: number;
  feet: (t: number) => Foot[];
  /** Where the hub's points put it at time t, before any shift to balance. */
  hubPath: (t: number) => Vec3;
  /** Pose at time t, and how far each wheel is from its path (0 if the leg can follow it). */
  pose: (t: number) => GaitPose;
  /** Furthest the hub is shifted to balance, metres. */
  balanceShift: () => number;
  /** Given motors: seconds per step, and the furthest it is off balance when moving at that pace, metres. */
  moving: () => { seconds: number; off: number; /** Seconds between moments evenly spread through a step. */ gaps: number[] };
}
export interface GaitPose {
  state: RobotState;
  misses: number[];
  /** Horizontal shift of the hub from its path, to balance. */
  shift: Vec2;
}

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

/**
 * Without `motors`, balance is that of a robot standing still. With them, the climb is as quick as they allow, and the
 * hub shifts to suit that.
 */
export function buildGait(d: RobotDesign, stairs: StairSpec, g: GaitParams, motors?: MotorLimits): Gait {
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

  const offsets = [0, 1, 2].map((axis) => hubOffset(g, axis));
  const hubPath = (t: number): Vec3 => {
    const [x, y, z] = offsets.map((offset) => offset(t));
    return [origin + (g.hubX + t + x) * run, g.hubY + y, g.hubZ + t * rise + z];
  };

  /**
   * The shift while three wheels are down: smoothly from balancing on one pair to balancing on the next.
   * Found while working out the motion.
   */
  let ends = { leave: [0, 0], leaveSpeed: [0, 0], arrive: [0, 0], arriveSpeed: [0, 0] };
  const onThree = (phase: number): Vec2 => {
    const rest = 1 - g.swing;
    const [x, y] = [0, 1].map((i) =>
      hermite((phase - g.swing) / rest, ends.leave[i], ends.leaveSpeed[i] * rest, ends.arrive[i], ends.arriveSpeed[i] * rest));
    return [x, y];
  };

  /** The shift at each moment of `track`, once it has been worked out for a moving robot. */
  let shifts: Vec2[] | null = null;
  const shiftAt = (phase: number): Vec2 => {
    const at = (i: number) => shifts![((i % TRACK) + TRACK) % TRACK];
    const i = Math.floor(phase * TRACK);
    const f = phase * TRACK - i;
    return [0, 1].map((k) => {
      const [p, a, b, q] = [at(i - 1)[k], at(i)[k], at(i + 1)[k], at(i + 2)[k]];
      return hermite(f, a, (b - p) / 2, b, (q - a) / 2);
    }) as Vec2;
  };

  /**
   * Solve one moment. Without `previous`, each leg takes the best pose however far away it is.
   * Legs given in `held` keep those joint angles.
   */
  function settle(t: number, previous: GaitPose | null, maxTurn: number, held?: (LegJoints | null)[]): GaitPose {
    const targets = feet(t);
    const yaw = g.turn + 120 * DEG * t + g.turnSin * Math.sin(2 * Math.PI * t) + g.turnCos * Math.cos(2 * Math.PI * t);
    const path = hubPath(t);
    const solve = (shift: Vec2): GaitPose => {
      const body: BodyPose = { p: [path[0] + shift[0], path[1] + shift[1], path[2]], yaw, pitch: 0, roll: 0 };
      const solved = targets.map((f, leg) => {
        const joints = held?.[leg];
        if (!joints) return reachWithin(d, body, leg, f, previous?.state.legs[leg] ?? null, maxTurn);
        const legs = targets.map(() => joints);
        return { joints, miss: dist(footPose(d, { body, legs }, leg).point, f.point) };
      });
      return { state: { body, legs: solved.map((s) => s.joints) }, misses: solved.map((s) => s.miss), shift };
    };
    const phase = withinStep(t);
    if (shifts) return solve(shiftAt(phase));
    if (!g.balance) return solve([0, 0]);
    if (phase > g.swing) return solve(onThree(phase));

    // Two wheels down: the smallest shift that balances is straight across the line between them.
    const [a, b] = targets.filter((_, leg) => legCycle(leg, t).phase >= 1).map((f) => f.point);
    const length = Math.max(1e-6, Math.hypot(b[0] - a[0], b[1] - a[1]));
    const across: Vec2 = [(a[1] - b[1]) / length, (b[0] - a[0]) / length];
    let by = previous ? previous.shift[0] * across[0] + previous.shift[1] * across[1] : 0;
    // Planted wheels stay behind when the hub moves, so the centre of mass moves less than it does.
    // Each round measures by how much from the last move.
    let last: { by: number; off: number } | null = null;
    for (let i = 0; ; i++) {
      const pose = solve([by * across[0], by * across[1]]);
      const com = centreOfMass(d, pose.state);
      const off = (com[0] - a[0]) * across[0] + (com[1] - a[1]) * across[1];
      if (Math.abs(off) < 1e-5 || i === 40) return pose;
      const measured = last && Math.abs(by - last.by) > 1e-6 ? (off - last.off) / (by - last.by) : 0;
      last = { by, off };
      // Ignore nonsense from a leg switching poses, and fall back on a safe value if it goes on.
      by -= off / (i < 15 && measured > 0.4 && measured < 1.3 ? measured : 0.77);
    }
  }

  const steady: Vec3 = [run, 0, rise];
  /** The same pose n steps later: each leg takes over from the next one and the body has turned a third. */
  const later = ({ state, misses, shift }: GaitPose, n: number): GaitPose => {
    const from = (leg: number) => (((leg + n) % 3) + 3) % 3;
    const { body } = state;
    return {
      state: {
        body: { ...body, p: add(body.p, scale(steady, n)), yaw: body.yaw + 120 * DEG * n },
        legs: state.legs.map((_, leg) => state.legs[from(leg)]),
      },
      misses: misses.map((_, leg) => misses[from(leg)]),
      shift,
    };
  };

  /**
   * Legs far from their path can end a step in a different pose than they began it, every time.
   * Ease them into the pose the next step begins with, over the last part of the step.
   */
  const joinUp = (poses: GaitPose[]): GaitPose[] => {
    const goal = later(poses[0], 1);
    const apartAtEnd = goal.state.legs.map((to, leg) => legJoints(d).some((name) => Math.abs(to[name] - poses[TRACK].state.legs[leg][name]) > 1e-4));
    return poses.map((pose, i) => {
      const f = Math.max(0, 1 - (TRACK - i) / (TRACK / 4));
      if (!f) return pose;
      const legs = pose.state.legs.map((from, leg) => {
        if (!apartAtEnd[leg]) return from;
        const to = goal.state.legs[leg];
        const joints = { ...from, steer: lerp(from.steer, nearest(to.steer, from.steer), f) };
        for (const name of legJoints(d)) joints[name] = lerp(from[name], to[name], f);
        return joints;
      });
      const state = { ...pose.state, legs };
      const targets = feet(i / TRACK);
      return { ...pose, state, misses: pose.misses.map((miss, leg) => (apartAtEnd[leg] ? dist(footPose(d, state, leg).point, targets[leg].point) : miss)) };
    });
  };

  // Every step is the same, so work out one, repeating it until the legs end it as they began.
  let track: GaitPose[] | null = null;
  const solveTrack = () => {
    let first = settle(0, null, Infinity);
    for (let lap = 0; ; lap++) {
      const poses = [first];
      ends.arrive = first.shift;
      for (let i = 1; i <= TRACK; i++) {
        const last = poses[i - 1];
        // Going onto three wheels: carry on from how the shift was changing.
        if (g.balance && i / TRACK > g.swing && (i - 1) / TRACK <= g.swing) {
          const speed = (p: GaitPose, q: GaitPose, time: number) => [0, 1].map((k) => (q.shift[k] - p.shift[k]) / time);
          const leaving = settle(g.swing, last, MAX_TURN_RATE / TRACK);
          ends.leave = leaving.shift;
          ends.leaveSpeed = speed(poses[i - 2], leaving, g.swing - (i - 2) / TRACK);
          ends.arriveSpeed = speed(poses[0], poses[1], 1 / TRACK);
        }
        poses.push(settle(i / TRACK, last, MAX_TURN_RATE / TRACK));
      }
      const next = later(poses[TRACK], -1);
      const change = Math.max(
        ...next.state.legs.flatMap((j, leg) => legJoints(d).map((name) => Math.abs(j[name] - first.state.legs[leg][name]))),
        ...next.shift.map((v, k) => Math.abs(v - first.shift[k])),
      );
      if (change < 1e-4) return poses;
      if (lap === 9) return joinUp(poses);
      first = next;
    }
  };

  let pace = { seconds: 0, off: 0, gaps: [] as number[] };
  /** Shift the hub so that the robot stays balanced at full speed. */
  const solveMoving = (limits: MotorLimits): GaitPose[] => {
    let poses = solveTrack();
    shifts = poses.map((p) => p.shift);
    for (let round = 0; ; round++) {
      const gaps = paces(d, poses.map((p) => p.state), limits, Array<number>(TRACK).fill(run / TRACK / 0.5), true);
      // Three steps on end, for the sake of the middle one.
      const around = Array.from({ length: 3 * TRACK + 1 }, (_, i) => ({ step: Math.min(2, Math.floor(i / TRACK)), i: i - TRACK * Math.min(2, Math.floor(i / TRACK)) }));
      const times = [0];
      for (let i = 0; i < 3 * TRACK; i++) times.push(times[i] + gaps[i % TRACK]);
      const moments = around.map(({ step, i }) => ({
        state: later(poses[i], step - 1).state,
        down: feet(step - 1 + i / TRACK).flatMap((f, leg) => (f.planted ? [leg] : [])),
      }));
      const one = misses(d, moments, times, TRACK, 2 * TRACK).slice(TRACK, 2 * TRACK);
      pace = { seconds: times[TRACK], off: Math.max(...one.map((m) => (m ? Math.abs(m.by) : 0))), gaps };
      if (round === 3) return poses;
      const off: Miss[] = around.map((_, i) => one[i % TRACK]);
      const heights = moments.slice(0, TRACK).map((m) => massHeight(d, m));
      const more = shiftsFor(off, times, around.map((_, i) => heights[i % TRACK])).slice(TRACK, 2 * TRACK + 1);
      const now: Vec2[] = shifts;
      shifts = now.map((v, i) => [v[0] + more[i % TRACK][0], v[1] + more[i % TRACK][1]]);
      poses = solveTrack();
    }
  };
  const findTrack = () => (motors && g.balance ? solveMoving(motors) : solveTrack());

  const pose: Gait['pose'] = (t) => {
    track ??= findTrack();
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
    return later(settle(phase, a, MAX_TURN_RATE * since, held), step);
  };

  const moving = () => {
    track ??= findTrack();
    return pace;
  };
  const balanceShift = () => Math.max(...(track ??= findTrack()).map((p) => Math.hypot(...p.shift)));
  return { length: stairs.risers - 2, feet, hubPath, pose, balanceShift, moving };
}
