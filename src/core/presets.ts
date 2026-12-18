import { balancedBody } from './balance';
import type { RobotDesign } from './design';
import { solvePose, type BodyPose, type FootPose, type RobotState } from './kinematics';
import { DEG, type Vec3 } from './math';
import { heightAt, treadCentre, type StairSpec } from './stairs';

export const PRESETS = ['Flat floor', 'Stairs: three wheels', 'Stairs: two-wheel balance'] as const;
export type PresetName = (typeof PRESETS)[number];

/** Hub height above the middle wheel's surface. */
const RIDE_HEIGHT = 0.45;
/** The flat-floor pose sits this far before the first riser. */
const FLOOR_X = -0.9;

/** Starting poses for a three-legged robot, or null if this design can't reach the pose. */
export function makePreset(d: RobotDesign, stairs: StairSpec, name: PresetName): RobotState | null {
  if (d.legs !== 3) return null;
  const on = (x: number, y: number, lift = 0): Vec3 => [x, y, heightAt(stairs, x, y) + lift];
  const mid = treadCentre(stairs, 3);
  const { run, rise } = stairs;
  const alongTread = 90 * DEG;

  let feet: FootPose[];
  let planted = [0, 1, 2];
  let body: BodyPose;
  if (name === 'Flat floor') {
    feet = [0, 120, 240].map((a) => ({
      point: on(FLOOR_X + 0.3 * Math.cos(a * DEG), 0.3 * Math.sin(a * DEG)), heading: 0,
    }));
    body = { p: [FLOOR_X, 0, RIDE_HEIGHT], yaw: 0, pitch: 0, roll: 0 };
  } else if (name === 'Stairs: three wheels') {
    // Legs A, B, C on steps 4, 3, 2. The middle wheel is to the left, giving a support triangle.
    feet = [on(mid + run, -0.15), on(mid, 0.2), on(mid - run, -0.15)]
      .map((point) => ({ point, heading: alongTread }));
    body = { p: [mid, 0, 3 * rise + RIDE_HEIGHT + 0.04], yaw: -30 * DEG, pitch: 0, roll: 0 };
  } else {
    // Leg C has left step 2 and is passing around the right-hand side on its way to step 5.
    // The wide sideways stagger is what lets the hub sit over the line between the planted wheels.
    const x = mid + run / 2;
    feet = [on(mid + run, 0.25), on(mid, -0.25), on(x + 0.1, -0.26, 0.1)]
      .map((point) => ({ point, heading: alongTread }));
    planted = [0, 1];
    body = { p: [x, 0, 3.5 * rise + RIDE_HEIGHT], yaw: 95 * DEG, pitch: 0, roll: 0 };
  }

  const pose = solvePose(d, body, feet);
  const balanced = pose && balancedBody(d, pose, planted);
  return balanced && solvePose(d, balanced, feet, pose.legs);
}
