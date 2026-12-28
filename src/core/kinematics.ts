import type { Range, RobotDesign } from './design';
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
  /** Sliding leg: outer arm's direction relative to the inner arm's, about the vertical. */
  elbow: number;
  /** Sliding leg: distance from the arm down to the axle, metres. */
  slide: number;
  /** Wheel heading relative to the leg's plane, or to the outer arm. Accumulates past 360 degrees. */
  steer: number;
}
export type JointName = keyof LegJoints;
export const ZERO_JOINTS: LegJoints = { yaw: 0, hip: 0, knee: 0, elbow: 0, slide: 0, steer: 0 };

/** Joints that move each type of leg, steering aside. */
const POSITIONED = { folding: ['yaw', 'hip', 'knee'], sliding: ['yaw', 'elbow', 'slide'] } as const;
export const legJoints = (d: RobotDesign) => POSITIONED[d.leg];

export type LimitName = keyof RobotDesign['limits'];
/** Every limited quantity of a leg. */
export function limitedJoints(d: RobotDesign, j: LegJoints): { name: LimitName; value: number; range: Range; part: string }[] {
  const { limits } = d;
  return d.leg === 'sliding'
    ? [
      { name: 'yaw', value: j.yaw, range: limits.yaw, part: 'thigh' },
      { name: 'elbow', value: j.elbow, range: limits.elbow, part: 'forearm' },
      { name: 'slide', value: j.slide, range: limits.slide, part: 'shin' },
    ]
    : [
      { name: 'yaw', value: j.yaw, range: limits.yaw, part: 'thigh' },
      { name: 'hip', value: j.hip, range: limits.hip, part: 'thigh' },
      { name: 'knee', value: j.knee, range: limits.knee, part: 'forearm' },
      { name: 'ankle', value: ankleAngle(j), range: limits.ankle, part: 'shin' },
    ];
}
/** A joint's position for people to read. */
export const showJoint = (name: string, v: number) =>
  (name === 'slide' ? `${(v * 1000).toFixed(0)} mm` : `${((v * 180) / Math.PI).toFixed(0)}°`);

export interface RobotState { body: BodyPose; legs: LegJoints[] }

/** Where a wheel meets (or would meet) a level surface, and the direction it rolls. */
export interface FootPose { point: Vec3; heading: number }

/** World positions of the points that define a leg. */
export interface LegPoints {
  hip: Vec3;
  knee: Vec3;
  ankle: Vec3;
  /** Top of the shin: the ankle, or for a sliding leg some way above the arm. */
  shinTop: Vec3;
  axle: Vec3;
  /** Unit vector along the wheel's axle. */
  axleDir: Vec3;
  /** Unit vector up the shin. */
  up: Vec3;
  foot: FootPose;
}

export const mountAngle = (d: RobotDesign, leg: number) => (2 * Math.PI * leg) / d.legs;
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

/** Wheel axle to the top of the fork, where the shin's tube begins. */
export const FORK_GAP = 0.004;
export const crownHeight = (d: RobotDesign) => d.wheelRadius + FORK_GAP + d.shinRadius;
/** Length of tube that stays inside the next one, or inside the arm. */
const TUBE_OVERLAP = 0.04;

/** Length of each tube of a telescoping shin: enough for its share of the travel. */
export const tubeLength = (d: RobotDesign) =>
  (d.limits.slide[1] - d.limits.slide[0]) / Math.max(1, d.shinTubes - 1) + TUBE_OVERLAP;

/** How far a sliding shin sticks up above the arm's centre line. */
export function shinAbove(d: RobotDesign, slide: number): number {
  const [least, most] = d.limits.slide;
  if (d.shinTubes === 1) return most - slide + TUBE_OVERLAP;
  // Fully retracted, the outer tube reaches down to the fork.
  return Math.max(TUBE_OVERLAP, tubeLength(d) - (least - crownHeight(d)));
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
  const sliding = d.leg === 'sliding';
  const outer = a + j.elbow;
  const knee = along(hip, d.thigh, sliding ? 0 : j.hip);
  const ankle: Vec3 = sliding
    ? add(knee, [d.forearm * Math.cos(outer), d.forearm * Math.sin(outer), 0])
    : along(knee, d.forearm, j.hip + j.knee);
  const axle = toWorld(add(ankle, [0, 0, -(sliding ? j.slide : d.shin)]));
  const rollAngle = (sliding ? outer : a) + j.steer;
  const axleDir = rotate(r, [-Math.sin(rollAngle), Math.cos(rollAngle), 0]);
  const rolling = cross(axleDir, [0, 0, 1]);

  return {
    hip: toWorld(hip),
    knee: toWorld(knee),
    ankle: toWorld(ankle),
    shinTop: toWorld(sliding ? add(ankle, [0, 0, shinAbove(d, j.slide)]) : ankle),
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
  if (d.leg === 'sliding') {
    const span = Math.hypot(dx, dy);
    const shortfall = Math.max(0, span - d.thigh - d.forearm, Math.abs(d.thigh - d.forearm) - span);
    const [a, b] = armsTo(d, dx, dy, mount, previous.yaw);
    // Continue from the previous pose, but never choose a bend the elbow can't make over one it can.
    const [least, most] = d.limits.elbow;
    const change = (arm: Arm) => Math.abs(arm[0] - previous.yaw) + Math.abs(arm[1] - previous.elbow)
      + (arm[1] < least - 1e-9 || arm[1] > most + 1e-9 ? 100 : 0);
    const [yaw, elbow] = change(a) <= change(b) ? a : b;
    const steer = nearest(rollAngle - mount - yaw - elbow, previous.steer);
    return { joints: { ...ZERO_JOINTS, yaw, elbow, slide: d.shin - height, steer }, shortfall };
  }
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
    joints: { ...ZERO_JOINTS, yaw, hip: nearest(hip, 0), knee, steer: nearest(rollAngle - mount - yaw, previous.steer) },
    shortfall,
  };
}

type Arm = [yaw: number, elbow: number];

/** The two ways a level arm can reach (dx, dy) from its yaw axis, or point at it if too far or near. */
function armsTo(d: RobotDesign, dx: number, dy: number, mount: number, near: number): [Arm, Arm] {
  const cosElbow = (dx ** 2 + dy ** 2 - d.thigh ** 2 - d.forearm ** 2) / (2 * d.thigh * d.forearm);
  const bend = Math.acos(Math.max(-1, Math.min(1, cosElbow)));
  const arm = (elbow: number): Arm => [
    nearest(Math.atan2(dy, dx) - mount - Math.atan2(d.forearm * Math.sin(elbow), d.thigh + d.forearm * Math.cos(elbow)), near), elbow,
  ];
  return [arm(bend), arm(-bend)];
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

/** Arm angles within the limits that come closest to (dx, dy), for when it can't be reached. */
function armsWithin(d: RobotDesign, dx: number, dy: number, mount: number): Arm[] {
  const { yaw: [y0, y1], elbow: [e0, e1] } = d.limits;
  const [tx, ty] = [dx * Math.cos(mount) + dy * Math.sin(mount), dy * Math.cos(mount) - dx * Math.sin(mount)];
  const arms: Arm[] = [];
  const edge = (ideal: number, lo: number, hi: number, arm: (v: number) => Arm) => {
    const v = nearest(ideal, (lo + hi) / 2);
    arms.push(arm(lo), arm(hi));
    if (v > lo && v < hi) arms.push(arm(v));
  };
  for (const yaw of [y0, y1]) {
    edge(Math.atan2(ty - d.thigh * Math.sin(yaw), tx - d.thigh * Math.cos(yaw)) - yaw, e0, e1, (elbow) => [yaw, elbow]);
  }
  for (const elbow of e0 < 0 && e1 > 0 ? [e0, 0, e1] : [e0, e1]) {
    const bend = Math.atan2(d.forearm * Math.sin(elbow), d.thigh + d.forearm * Math.cos(elbow));
    edge(Math.atan2(ty, tx) - bend, y0, y1, (yaw) => [yaw, elbow]);
  }
  return arms;
}

/** Sliding this far counts as turning one radian, for the speed cap. */
export const SLIDE_PER_RADIAN = 0.2;

/** `reachWithin` for a sliding leg. */
function slideWithin(
  d: RobotDesign, { mount, dx, dy, height, rollAngle }: ReturnType<typeof legTarget>, previous: LegJoints | null, maxTurn: number,
): { joints: LegJoints; miss: number } {
  const { yaw: [y0, y1], elbow: [e0, e1], slide: [s0, s1] } = d.limits;
  const wanted = d.shin - height;
  const missAt = (yaw: number, elbow: number, slide: number) => Math.hypot(
    d.thigh * Math.cos(mount + yaw) + d.forearm * Math.cos(mount + yaw + elbow) - dx,
    d.thigh * Math.sin(mount + yaw) + d.forearm * Math.sin(mount + yaw + elbow) - dy,
    slide - wanted,
  );
  const turnTo = (yaw: number, elbow: number, slide: number) => (previous
    ? Math.max(Math.abs(yaw - previous.yaw), Math.abs(elbow - previous.elbow), Math.abs(slide - previous.slide) / SLIDE_PER_RADIAN) : 0);

  let slide = Math.max(s0, Math.min(s1, wanted));
  const arms = armsTo(d, dx, dy, mount, (y0 + y1) / 2)
    .filter(([y, e]) => y >= y0 && y <= y1 && e >= e0 && e <= e1 && missAt(y, e, wanted) < 1e-9);
  if (!arms.some(([y, e]) => turnTo(y, e, previous?.slide ?? 0) <= maxTurn)) {
    arms.push(...armsWithin(d, dx, dy, mount));
    if (previous) arms.push([previous.yaw, previous.elbow]);
  }
  let best = arms[0];
  let bestScore = Infinity;
  for (const [y, e] of arms) {
    const score = missAt(y, e, slide) + SWING_COST * Math.max(0, turnTo(y, e, previous?.slide ?? 0) - maxTurn);
    if (score < bestScore) [best, bestScore] = [[y, e], score];
  }
  let [yaw, elbow] = best;
  if (previous) {
    // The slide and the arm move independently, so each is held back only by its own speed.
    const turn = turnTo(yaw, elbow, previous.slide);
    const f = turn > maxTurn ? maxTurn / turn : 1;
    yaw = previous.yaw + (yaw - previous.yaw) * f;
    elbow = previous.elbow + (elbow - previous.elbow) * f;
    const most = maxTurn * SLIDE_PER_RADIAN;
    slide = Math.max(previous.slide - most, Math.min(previous.slide + most, slide));
  }
  return {
    joints: { ...ZERO_JOINTS, yaw, elbow, slide, steer: nearest(rollAngle - mount - yaw - elbow, previous?.steer ?? 0) },
    miss: missAt(yaw, elbow, slide),
  };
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
  const target = legTarget(d, body, leg, foot);
  if (d.leg === 'sliding') return slideWithin(d, target, previous, maxTurn);
  const { mount, dx, dy, height, rollAngle } = target;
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
      if (score < bestScore) [best, bestScore] = [{ ...ZERO_JOINTS, yaw, hip, knee }, score];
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
    joints: { ...ZERO_JOINTS, yaw, hip, knee, steer: nearest(rollAngle - mount - yaw, previous?.steer ?? 0) },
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
