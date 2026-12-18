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

/**
 * Joint angles that put a wheel's lowest point at `foot.point`, rolling along `foot.heading`.
 * Returns null if the leg cannot reach. Joint limits are not applied here; validation does that.
 * `previous` keeps steering continuous across full turns.
 */
export function solveLeg(
  d: RobotDesign, body: BodyPose, leg: number, foot: FootPose, previous: LegJoints,
): LegJoints | null {
  const r = bodyRot(body);
  const h = unrotate(r, [Math.cos(foot.heading), Math.sin(foot.heading), 0]);
  const rollAngle = Math.atan2(h[1], h[0]);
  const axleDir = rotate(r, [-Math.sin(rollAngle), Math.cos(rollAngle), 0]);
  const axle = unrotate(r, sub(sub(foot.point, axleToLowest(d, axleDir)), body.p));

  const mount = mountAngle(d, leg);
  const dx = axle[0] - d.hipRadius * Math.cos(mount);
  const dy = axle[1] - d.hipRadius * Math.sin(mount);
  let reach = Math.hypot(dx, dy);
  let yaw = reach < 1e-9 ? previous.yaw : nearest(Math.atan2(dy, dx) - mount, 0);
  if (Math.abs(yaw) > Math.PI / 2) {
    // The wheel is behind its hip: keep the leg facing outwards and tuck it under the hub.
    yaw -= Math.sign(yaw) * Math.PI;
    reach = -reach;
  }

  const height = axle[2] + d.shin;
  const cosKnee = (reach ** 2 + height ** 2 - d.thigh ** 2 - d.forearm ** 2) / (2 * d.thigh * d.forearm);
  if (cosKnee > 1 || cosKnee < -1) return null;
  const knee = -Math.acos(cosKnee);
  const hip = Math.atan2(height, reach)
    - Math.atan2(d.forearm * Math.sin(knee), d.thigh + d.forearm * Math.cos(knee));

  return {
    yaw,
    hip: nearest(hip, 0),
    knee,
    steer: nearest(rollAngle - mount - yaw, previous.steer),
  };
}

/** Pose every leg at once; null if any wheel is out of reach. */
export function solvePose(
  d: RobotDesign, body: BodyPose, feet: FootPose[], previous?: LegJoints[],
): RobotState | null {
  const legs: LegJoints[] = [];
  for (let i = 0; i < d.legs; i++) {
    const j = solveLeg(d, body, i, feet[i], previous?.[i] ?? { yaw: 0, hip: 0, knee: 0, steer: 0 });
    if (!j) return null;
    legs.push(j);
  }
  return { body, legs };
}
