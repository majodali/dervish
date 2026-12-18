import type { RobotDesign } from './design';
import {
  footPose, solveLeg, solvePose, type BodyPose, type FootPose, type JointName, type RobotState,
} from './kinematics';
import { DEG, dist, lerp, lerp3, nearest } from './math';
import { heightAt } from './stairs';
import { validate, type World } from './validate';

export type Move =
  | { type: 'joint'; leg: number; joint: JointName; value: number }
  | { type: 'foot'; leg: number; foot: FootPose }
  /** `hold` keeps the wheels where they are in the world; otherwise the legs travel rigidly. */
  | { type: 'body'; body: BodyPose; hold: boolean };

export interface MoveResult {
  state: RobotState;
  /** False if the step budget ran out; call again with the same move to continue. */
  done: boolean;
  /** Why the move stopped short, or null. */
  blocked: string | null;
}

const STEP_DISTANCE = 0.004;
const STEP_ANGLE = 0.5 * DEG;
/** A wheel moved to within this height of a surface settles onto it. */
const SETTLE = 0.0015;
const OUT_OF_REACH = 'Out of reach';

/** The pose a fraction t of the way through a move, or null if a wheel is out of reach. */
function poseAt(d: RobotDesign, world: World, s: RobotState, move: Move, t: number): RobotState | null {
  switch (move.type) {
    case 'joint': {
      const value = lerp(s.legs[move.leg][move.joint], move.value, t);
      return { ...s, legs: s.legs.map((j, i) => (i === move.leg ? { ...j, [move.joint]: value } : j)) };
    }
    case 'foot': {
      const from = footPose(d, s, move.leg);
      const point = lerp3(from.point, move.foot.point, t);
      const ground = heightAt(world.stairs, point[0], point[1]);
      if (Math.abs(point[2] - ground) < SETTLE) point[2] = ground;
      const heading = lerp(from.heading, nearest(move.foot.heading, from.heading), t);
      const solved = solveLeg(d, s.body, move.leg, { point, heading }, s.legs[move.leg]);
      return solved && { ...s, legs: s.legs.map((j, i) => (i === move.leg ? solved : j)) };
    }
    case 'body': {
      const [a, b] = [s.body, move.body];
      const body: BodyPose = {
        p: lerp3(a.p, b.p, t),
        yaw: lerp(a.yaw, nearest(b.yaw, a.yaw), t),
        pitch: lerp(a.pitch, b.pitch, t),
        roll: lerp(a.roll, b.roll, t),
      };
      if (!move.hold) return { ...s, body };
      return solvePose(d, body, s.legs.map((_, i) => footPose(d, s, i)), s.legs);
    }
  }
}

function stepCount(d: RobotDesign, s: RobotState, move: Move): number {
  const steps = (distance: number, ...angles: number[]) =>
    Math.max(1, Math.ceil(Math.max(distance / STEP_DISTANCE, ...angles.map((a) => Math.abs(a) / STEP_ANGLE))));
  switch (move.type) {
    case 'joint':
    {
      const change = Math.abs(move.value - s.legs[move.leg][move.joint]);
      return move.joint === 'slide' ? steps(change) : steps(0, change);
    }
    case 'foot': {
      const from = footPose(d, s, move.leg);
      return steps(dist(from.point, move.foot.point), nearest(move.foot.heading, from.heading) - from.heading);
    }
    case 'body': {
      const [a, b] = [s.body, move.body];
      return steps(dist(a.p, b.p), nearest(b.yaw, a.yaw) - a.yaw, b.pitch - a.pitch, b.roll - a.roll);
    }
  }
}

/**
 * Carry out a move in small steps, stopping at the first impossible pose.
 * If the starting pose is already impossible (say, after a design change), moves are not
 * restricted, so that it can be fixed.
 */
export function applyMove(
  d: RobotDesign, world: World, start: RobotState, move: Move,
  { enforce = true, maxSteps = Infinity } = {},
): MoveResult {
  const problem = (s: RobotState | null) =>
    (s ? validate(d, world, s, 0.002).violations[0]?.message ?? null : OUT_OF_REACH);

  if (!enforce || problem(start)) {
    const end = poseAt(d, world, start, move, 1);
    return { state: end ?? start, done: true, blocked: end ? null : OUT_OF_REACH };
  }

  const n = stepCount(d, start, move);
  let good = start;
  for (let i = 1; i <= Math.min(n, maxSteps); i++) {
    const next = poseAt(d, world, start, move, i / n);
    let reason = problem(next);
    if (!reason) {
      good = next!;
      continue;
    }
    // Close in on the point of contact.
    let [lo, hi] = [(i - 1) / n, i / n];
    for (let k = 0; k < 8; k++) {
      const mid = (lo + hi) / 2;
      const pose = poseAt(d, world, start, move, mid);
      const midProblem = problem(pose);
      if (midProblem) {
        hi = mid;
        reason = midProblem;
      } else {
        lo = mid;
        good = pose!;
      }
    }
    return { state: good, done: true, blocked: reason };
  }
  return { state: good, done: n <= maxSteps, blocked: null };
}
