/**
 * Keeps a moving robot from toppling.
 *
 * Standing still on two wheels, the centre of mass must be over the line between them. Moving, what counts is where
 * the ground has to push: ahead of the centre of mass when it speeds up, behind when it slows. Shifting the hub moves
 * the centre of mass, but also takes a push of its own, so the shift at one moment depends on those before and after:
 * it is found for the whole motion at once.
 */
import type { RobotDesign } from './design';
import { centreOfMass } from './balance';
import { GRAVITY, pointMasses, toppling, type PointMass } from './dynamics';
import { footPose, legJoints, type RobotState } from './kinematics';
import type { Vec2 } from './gait';
import type { MotorLimits } from './motors';
import { smooth } from './smooth';

/** Share of their top speed the plan may use. It leaves the motors the rest to correct errors with. */
const SHARE = 0.5;
/** Samples over which the pace changes. */
const GENTLE = 8;

/** Least time to get from one pose to the next without any joint exceeding its share of its speed. */
const secondsBetween = (d: RobotDesign, from: RobotState, to: RobotState, motors: MotorLimits): number =>
  Math.max(...to.legs.flatMap((j, leg) => [...legJoints(d), 'steer' as const].map((name) =>
    Math.abs(j[name] - from.legs[leg][name]) / (motors[name as 'yaw'] * SHARE))));

/**
 * Time needed between each pose and the next, changing smoothly. `least` is the least for each gap, for other reasons.
 * If `around`, the motion repeats.
 */
export function paces(d: RobotDesign, states: RobotState[], motors: MotorLimits, least: number[], around = false): number[] {
  const n = states.length - 1;
  const raw = Array.from({ length: n }, (_, i) => Math.max(least[i], secondsBetween(d, states[i], states[i + 1], motors)) / least[i]);
  const at = (i: number) => raw[around ? ((i % n) + n) % n : Math.max(0, Math.min(n - 1, i))];
  // The slowest nearby, then averaged over as many, is never faster than any joint allows.
  const slowest = Array.from({ length: n + 2 * GENTLE }, (_, i) => {
    let most = 0;
    for (let k = -GENTLE; k <= GENTLE; k++) most = Math.max(most, at(i - GENTLE + k));
    return most;
  });
  return smooth(slowest, GENTLE).slice(GENTLE, n + GENTLE).map((v, i) => v * least[i]);
}

/**
 * The speed at each pose, given the distance `s` along the way to each and the time needed from each to the next.
 * It starts and ends at rest, and never changes faster than `acceleration`.
 */
export function speedsFor(s: number[], needed: number[], acceleration: number): number[] {
  const last = s.length - 1;
  const speeds = s.map((_, i) => Math.min(i ? (s[i] - s[i - 1]) / needed[i - 1] : Infinity, i < last ? (s[i + 1] - s[i]) / needed[i] : Infinity));
  speeds[0] = speeds[last] = 0;
  const limit = (i: number, from: number, gap: number) => { speeds[i] = Math.min(speeds[i], Math.sqrt(speeds[from] ** 2 + 2 * acceleration * gap)); };
  for (let i = 1; i <= last; i++) limit(i, i - 1, s[i] - s[i - 1]);
  for (let i = last - 1; i >= 0; i--) limit(i, i + 1, s[i + 1] - s[i]);
  return speeds;
}

/** When each pose is reached at those speeds. */
export function timesAt(s: number[], speeds: number[]): number[] {
  let t = 0;
  return s.map((v, i) => (i ? (t += (2 * (v - s[i - 1])) / Math.max(1e-3, speeds[i] + speeds[i - 1])) : 0));
}

export interface Moment { state: RobotState; down: number[] }

/** How far the mass moves when the hub does: planted wheels stay behind. */
const CARRIED = 0.77;
/** Penalties for shifting the hub, and for shifting it abruptly, against a millimetre off balance. */
const SHIFT_COST = 0.02;
const JERK_COST = 0.004;
/** Distance inside the triangle between three wheels to aim for. */
const INSIDE = 0.005;
/** Least share of the weight for either of two standing wheels. One that hardly presses soon leaves the ground, and the robot can't balance on one. */
const LEAST_SHARE = 0.18;

/** Where the push misses the wheels at each moment, as a distance and direction; null where it needn't be anywhere in particular. `along`: the same for how far it is too near one of two wheels. */
export type Miss = { by: number; n: Vec2; along?: { by: number; n: Vec2 } } | null;
export function misses(d: RobotDesign, moments: Moment[], times: number[], from = 1, to = moments.length - 1): Miss[] {
  const known: PointMass[][] = [];
  const masses = (i: number) => (known[i] ??= pointMasses(d, moments[i].state));
  return moments.map((m, i) => {
    if (i < from || i >= to) return null;
    const { by, to: n, three, second } = toppling(d, [moments[i - 1].state, m.state, moments[i + 1].state], [times[i] - times[i - 1], times[i + 1] - times[i]], m.down, [masses(i - 1), masses(i), masses(i + 1)]);
    if (second) {
      const { share, length, way } = second;
      const over = share - Math.max(LEAST_SHARE, Math.min(1 - LEAST_SHARE, share));
      return over ? { by, n, along: { by: over * length, n: way } } : { by, n };
    }
    if (!three) return { by, n };
    return by < INSIDE ? { by: by - INSIDE, n } : null;
  });
}

/**
 * The shifts of the hub that put right what `misses` found, smallest and smoothest first. The ends stay where they are.
 * `height` is the mass's height above the wheels at each moment.
 */
export function shiftsFor(off: Miss[], times: number[], height: number[]): Vec2[] {
  const n = off.length;
  const BAND = 8;
  const a = new Float64Array(2 * n * BAND);
  const b = new Float64Array(2 * n);
  /** Adds (sum of weights * unknowns - goal)^2. */
  const term = (index: number[], w: number[], goal: number) => {
    for (let i = 0; i < index.length; i++) {
      b[index[i]] += w[i] * goal;
      for (let j = 0; j < index.length; j++) if (index[j] <= index[i]) a[index[i] * BAND + index[i] - index[j]] += w[i] * w[j];
    }
  };
  for (let i = 0; i < n; i++) {
    for (const k of [0, 1]) term([2 * i + k], [i === 0 || i === n - 1 ? 100 : SHIFT_COST], 0);
    if (i === 0 || i === n - 1) continue;
    const [h1, h2] = [times[i] - times[i - 1], times[i + 1] - times[i]];
    /** The shift's acceleration from its values at the three moments. */
    const bend = [2 / (h1 * (h1 + h2)), -2 / (h1 * h2), 2 / (h2 * (h1 + h2))];
    const miss = off[i];
    if (miss) {
      const lag = height[i] / GRAVITY;
      const w = [-lag * bend[0], 1 - lag * bend[1], -lag * bend[2]].map((v) => v * CARRIED);
      for (const { by, n } of miss.along ? [miss, miss.along] : [miss]) term([-2, -1, 0, 1, 2, 3].map((k) => 2 * i + k), w.flatMap((v) => [v * n[0], v * n[1]]), -by);
    }
    if (i < n - 2) {
      const h3 = times[i + 2] - times[i + 1];
      const next = [2 / (h2 * (h2 + h3)), -2 / (h2 * h3), 2 / (h3 * (h2 + h3))];
      // A change of acceleration, spread over a tenth of a second.
      const rate = JERK_COST * 0.1 / h2 / 3;
      const w = [-bend[0], next[0] - bend[1], next[1] - bend[2], next[2]].map((v) => v * rate);
      for (const k of [0, 1]) term([-1, 0, 1, 2].map((j) => 2 * (i + j) + k), w, 0);
    }
  }
  // Solve by Cholesky decomposition; only elements near the diagonal are ever other than zero.
  const size = 2 * n;
  for (let i = 0; i < size; i++) {
    for (let j = Math.max(0, i - BAND + 1); j <= i; j++) {
      let sum = a[i * BAND + i - j];
      for (let k = Math.max(0, i - BAND + 1); k < j; k++) sum -= a[i * BAND + i - k] * a[j * BAND + j - k];
      a[i * BAND + i - j] = i === j ? Math.sqrt(Math.max(1e-12, sum)) : sum / a[j * BAND];
    }
  }
  for (let i = 0; i < size; i++) {
    for (let k = Math.max(0, i - BAND + 1); k < i; k++) b[i] -= a[i * BAND + i - k] * b[k];
    b[i] /= a[i * BAND];
  }
  for (let i = size - 1; i >= 0; i--) {
    for (let k = i + 1; k < Math.min(size, i + BAND); k++) b[i] -= a[k * BAND + k - i] * b[k];
    b[i] /= a[i * BAND];
  }
  return Array.from({ length: n }, (_, i) => [b[2 * i], b[2 * i + 1]]);
}

/** Height of the centre of mass above the standing wheels. */
export function massHeight(d: RobotDesign, { state, down }: Moment): number {
  const feet = down.map((leg) => footPose(d, state, leg).point[2]);
  return centreOfMass(d, state)[2] - feet.reduce((a, b) => a + b, 0) / Math.max(1, feet.length);
}
