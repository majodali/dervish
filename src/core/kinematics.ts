import type { RobotDesign } from './design';
import {
  add, cross, dot, nearest, rotFromYpr, rotate, scale, sub, unit, unrotate, type Rot, type Vec3,
} from './math';

export interface BodyPose { p: Vec3; yaw: number; pitch: number; roll: number }

export interface LegJoints {
  yaw: number;
  /** Thigh elevation above the hub plane. */
  hip: number;
  /** Forearm elevation relative to the thigh; always <= 0, so the knee points up. */
  knee: number;
  /** Wheel heading relative to the leg's plane. Accumulates past 360 degrees. */
  steer: number;
}
export type JointName = keyof LegJoints;
export const ZERO_JOINTS: LegJoints = { yaw: 0, hip: 0, knee: 0, steer: 0 };

export interface RobotState { body: BodyPose; legs: LegJoints[] }

/** Where a wheel meets (or would meet) a level surface, and the direction it rolls. */
export interface FootPose { point: Vec3; heading: number }

/** World positions of the points that define a leg. */
export interface LegPoints {
  hip: Vec3;
  knee: Vec3;
  ankle: Vec3;
  axle: Vec3;
  /** Unit vector along the wheel's axle. */
  axleDir: Vec3;
  /** Unit vector up the shin. */
  up: Vec3;
  foot: FootPose;
}

const mountAngle = (d: RobotDesign, leg: number) => (2 * Math.PI * leg) / d.legs;
export const bodyRot = (b: BodyPose): Rot => rotFromYpr(b.yaw, b.pitch, b.roll);

/** Angle between forearm and shin, held by the levelling linkage. 0 = straight, 180 = folded flat. */
export const ankleAngle = (j: LegJoints) => j.hip + j.knee + Math.PI / 2;

/** Vector from the axle to the wheel's lowest point. The tread is rounded across its full width. */
function axleToLowest(d: RobotDesign, axleDir: Vec3): Vec3 {
  const down: Vec3 = [0, 0, -1];
  const inPlane = unit(sub(down, scale(axleDir, dot(down, axleDir))));
  const edge = d.wheelWidth / 2;
  return add(scale(inPlane, d.wheelRadius - edge), scale(down, edge));
}

export function legPoints(d: RobotDesign, s: RobotState, leg: number): LegPoints {
  const r = bodyRot(s.body);
  const j = s.legs[leg];
  const mount = mountAngle(d, leg);
  const a = mount + j.yaw;
  const toWorld = (v: Vec3) => add(s.body.p, rotate(r, v));
  const along = (from: Vec3, length: number, elevation: number): Vec3 => add(from, [
    length * Math.cos(elevation) * Math.cos(a),
    length * Math.cos(elevation) * Math.sin(a),
    length * Math.sin(elevation),
  ]);

  const hip: Vec3 = [d.hipRadius * Math.cos(mount), d.hipRadius * Math.sin(mount), 0];
  const knee = along(hip, d.thigh, j.hip);
  const ankle = along(knee, d.forearm, j.hip + j.knee);
  const axle = toWorld(add(ankle, [0, 0, -d.shin]));
  const rollAngle = a + j.steer;
  const axleDir = rotate(r, [-Math.sin(rollAngle), Math.cos(rollAngle), 0]);
  const rolling = cross(axleDir, [0, 0, 1]);

  return {
    hip: toWorld(hip),
    knee: toWorld(knee),
    ankle: toWorld(ankle),
    axle,
    axleDir,
    up: r[2],
    foot: {
      point: add(axle, axleToLowest(d, axleDir)),
      heading: Math.atan2(rolling[1], rolling[0]),
    },
  };
}

export const footPose = (d: RobotDesign, s: RobotState, leg: number) => legPoints(d, s, leg).foot;

/** Where a wheel's axle must be, horizontally from the leg's yaw axis and vertically for its ankle, in body axes. */
function legTarget(d: RobotDesign, body: BodyPose, leg: number, foot: FootPose) {
  const r = bodyRot(body);
  const h = unrotate(r, [Math.cos(foot.heading), Math.sin(foot.heading), 0]);
  const rollAngle = Math.atan2(h[1], h[0]);
  const axleDir = rotate(r, [-Math.sin(rollAngle), Math.cos(rollAngle), 0]);
  const axle = unrotate(r, sub(sub(foot.point, axleToLowest(d, axleDir)), body.p));

  const mount = mountAngle(d, leg);
  const dx = axle[0] - d.hipRadius * Math.cos(mount);
  const dy = axle[1] - d.hipRadius * Math.sin(mount);
  return { mount, dx, dy, height: axle[2] + d.shin, rollAngle };
}

/**
 * Joint angles that put a wheel's lowest point at `foot.point`, rolling along `foot.heading`.
 * If the leg cannot reach, `shortfall` is the missing distance and the leg points at the target.
 * Joint limits are not applied here; validation does that.
 * `previous` is the leg's pose a moment earlier: yaw and steering continue smoothly from it.
 */
export function reachFor(
  d: RobotDesign, body: BodyPose, leg: number, foot: FootPose, previous: LegJoints,
): { joints: LegJoints; shortfall: number } {
  const { mount, dx, dy, height, rollAngle } = legTarget(d, body, leg, foot);
  let reach = Math.hypot(dx, dy);
  let yaw = previous.yaw;
  if (reach > 1e-9) {
    // The leg can face the wheel, or face away and tuck it back under the hub. A real leg can't
    // switch between the two, so take whichever continues from its previous yaw.
    const facing = nearest(Math.atan2(dy, dx) - mount, previous.yaw);
    const away = nearest(facing + Math.PI, previous.yaw);
    const tucked = Math.abs(away - previous.yaw) < Math.abs(facing - previous.yaw);
    yaw = tucked ? away : facing;
    if (tucked) reach = -reach;
  }

  const span = Math.hypot(reach, height);
  const shortfall = Math.max(0, span - d.thigh - d.forearm, Math.abs(d.thigh - d.forearm) - span);
  const cosKnee = (span ** 2 - d.thigh ** 2 - d.forearm ** 2) / (2 * d.thigh * d.forearm);
  const knee = -Math.acos(Math.max(-1, Math.min(1, cosKnee)));
  const hip = Math.atan2(height, reach)
    - Math.atan2(d.forearm * Math.sin(knee), d.thigh + d.forearm * Math.cos(knee));

  return {
    joints: { yaw, hip: nearest(hip, 0), knee, steer: nearest(rollAngle - mount - yaw, previous.steer) },
    shortfall,
  };
}

type Fold = [hip: number, knee: number];

/** Hip and knee angles within the limits that bring the ankle closest to (along, height); several if it can't get there. */
function foldsWithin(d: RobotDesign, along: number, height: number): Fold[] {
  const { hip: [h0, h1], knee: [k0, k1], ankle } = d.limits;
  const [s0, s1] = [ankle[0] - Math.PI / 2, ankle[1] - Math.PI / 2]; // limits of hip + knee
  const { thigh, forearm } = d;

  const cosKnee = (along ** 2 + height ** 2 - thigh ** 2 - forearm ** 2) / (2 * thigh * forearm);
  if (Math.abs(cosKnee) <= 1) {
    const knee = -Math.acos(cosKnee);
    const hip = nearest(Math.atan2(height, along)
      - Math.atan2(forearm * Math.sin(knee), thigh + forearm * Math.cos(knee)), (h0 + h1) / 2);
    const sum = hip + knee;
    if (hip >= h0 && hip <= h1 && knee >= k0 && knee <= k1 && sum >= s0 && sum <= s1) return [[hip, knee]];
  }

  // Otherwise the closest pose has some joint at a limit. Holding one at its limit, the ankle moves
  // on a circle, so the best angle for the other points at the target, or is itself at a limit.
  const folds: Fold[] = [];
  const edge = (ideal: number, lo: number, hi: number, fold: (v: number) => Fold) => {
    if (lo > hi) return;
    const v = nearest(ideal, (lo + hi) / 2);
    folds.push(fold(lo), fold(hi));
    if (v > lo && v < hi) folds.push(fold(v));
  };
  for (const knee of [k0, k1]) {
    const bend = Math.atan2(forearm * Math.sin(knee), thigh + forearm * Math.cos(knee));
    edge(Math.atan2(height, along) - bend, Math.max(h0, s0 - knee), Math.min(h1, s1 - knee), (hip) => [hip, knee]);
  }
  for (const hip of [h0, h1]) {
    const aim = Math.atan2(height - thigh * Math.sin(hip), along - thigh * Math.cos(hip));
    edge(aim - hip, Math.max(k0, s0 - hip), Math.min(k1, s1 - hip), (knee) => [hip, knee]);
  }
  for (const sum of [s0, s1]) {
    const aim = Math.atan2(height - forearm * Math.sin(sum), along - forearm * Math.cos(sum));
    edge(aim, Math.max(h0, sum - k1), Math.min(h1, sum - k0), (hip) => [hip, sum - hip]);
  }
  return folds;
}

/** Metres of miss a leg accepts rather than swing one radian further than it has time for. */
const SWING_COST = 0.05;

/**
 * As `reachFor`, but every joint stays within its limits and, given the leg's pose a moment earlier,
 * turns by at most `maxTurn`. If that can't put the wheel on its target the leg gets as close as it
 * can, and `miss` is the distance left. Steering is unlimited.
 */
export function reachWithin(
  d: RobotDesign, body: BodyPose, leg: number, foot: FootPose, previous: LegJoints | null, maxTurn: number,
): { joints: LegJoints; miss: number } {
  const { mount, dx, dy, height, rollAngle } = legTarget(d, body, leg, foot);
  const [y0, y1] = d.limits.yaw;
  const missAt = (yaw: number, hip: number, knee: number) => {
    const out = d.thigh * Math.cos(hip) + d.forearm * Math.cos(hip + knee);
    return Math.hypot(
      out * Math.cos(mount + yaw) - dx, out * Math.sin(mount + yaw) - dy,
      d.thigh * Math.sin(hip) + d.forearm * Math.sin(hip + knee) - height,
    );
  };
  const turnTo = (yaw: number, hip: number, knee: number) => (previous
    ? Math.max(Math.abs(yaw - previous.yaw), Math.abs(hip - previous.hip), Math.abs(knee - previous.knee)) : 0);

  // Face the wheel, or face away and tuck it back under the hub; failing that, a yaw limit or no change.
  const bearing = Math.atan2(dy, dx) - mount;
  const yaws = [bearing, bearing + Math.PI].map((a) => nearest(a, (y0 + y1) / 2)).filter((a) => a >= y0 && a <= y1);
  yaws.push(y0, y1);
  if (previous) yaws.push(Math.max(y0, Math.min(y1, previous.yaw)));

  let best = previous ?? { ...ZERO_JOINTS, hip: d.limits.hip[0], knee: d.limits.knee[0] };
  let bestScore = Infinity;
  for (const yaw of yaws) {
    const along = dx * Math.cos(mount + yaw) + dy * Math.sin(mount + yaw);
    for (const [hip, knee] of foldsWithin(d, along, height)) {
      const score = missAt(yaw, hip, knee) + SWING_COST * Math.max(0, turnTo(yaw, hip, knee) - maxTurn);
      if (score < bestScore) [best, bestScore] = [{ yaw, hip, knee, steer: 0 }, score];
    }
    if (bestScore < 1e-9) break;
  }

  let { yaw, hip, knee } = best;
  const turn = turnTo(yaw, hip, knee);
  if (previous && turn > maxTurn) {
    // Part of the way there. Both ends are within the limits, so everything between is too.
    const f = maxTurn / turn;
    yaw = previous.yaw + (yaw - previous.yaw) * f;
    hip = previous.hip + (hip - previous.hip) * f;
    knee = previous.knee + (knee - previous.knee) * f;
  }
  return {
    joints: { yaw, hip, knee, steer: nearest(rollAngle - mount - yaw, previous?.steer ?? 0) },
    miss: missAt(yaw, hip, knee),
  };
}

/** As `reachFor`, but null if the leg cannot reach. */
export function solveLeg(
  d: RobotDesign, body: BodyPose, leg: number, foot: FootPose, previous: LegJoints,
): LegJoints | null {
  const { joints, shortfall } = reachFor(d, body, leg, foot, previous);
  return shortfall > 0 ? null : joints;
}

/** Pose every leg at once; null if any wheel is out of reach. */
export function solvePose(
  d: RobotDesign, body: BodyPose, feet: FootPose[], previous?: LegJoints[],
): RobotState | null {
  const legs: LegJoints[] = [];
  for (let i = 0; i < d.legs; i++) {
    const j = solveLeg(d, body, i, feet[i], previous?.[i] ?? ZERO_JOINTS);
    if (!j) return null;
    legs.push(j);
  }
  return { body, legs };
}
