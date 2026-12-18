import type { RobotDesign } from './design';
import { MISS_TOLERANCE, buildGait, type GaitParams } from './gait';
import { solvePose, type RobotState } from './kinematics';
import type { Vec3 } from './math';
import type { StairSpec } from './stairs';

export const PRESETS = ['Flat floor', 'Stairs: three wheels', 'Stairs: two-wheel balance'] as const;
export type PresetName = (typeof PRESETS)[number];

/** The flat-floor pose sits this far before the first riser. */
const FLOOR_X = -0.9;

/** Starting poses for a three-legged robot, or null if this design can't reach the pose. */
export function makePreset(d: RobotDesign, stairs: StairSpec, gait: GaitParams, name: PresetName): RobotState | null {
  if (name !== 'Flat floor') {
    // Partway up the climb: the middle of a two-wheel phase, or of the three-wheel phase after it.
    const t = 1 + (name === 'Stairs: two-wheel balance' ? gait.swing / 2 : (1 + gait.swing) / 2);
    const { state, misses } = buildGait(d, stairs, gait).pose(t);
    return misses.some((m) => m > MISS_TOLERANCE) ? null : state;
  }
  const spot = (spread: number) => Array.from({ length: d.legs }, (_, i) => {
    const a = (2 * Math.PI * i) / d.legs;
    const point: Vec3 = [FLOOR_X + spread * Math.cos(a), spread * Math.sin(a), 0];
    return { point, heading: 0 };
  });
  const stand = (spread: number, height: number) =>
    solvePose(d, { p: [FLOOR_X, 0, height], yaw: 0, pitch: 0, roll: 0 }, spot(spread));
  if (d.leg === 'sliding') {
    // Elbows at a right angle or tighter, for a sensible stance width, and shins halfway.
    const reach = Math.min(Math.hypot(d.thigh, d.forearm), Math.max(0.3 - d.hipRadius, Math.abs(d.thigh - d.forearm) + 0.02));
    return stand(d.hipRadius + reach, d.wheelRadius + (d.limits.slide[0] + d.limits.slide[1]) / 2);
  }
  // Forearms vertical and thighs level, as far as that gives a sensible stance width.
  const spread = Math.max(0.25, d.hipRadius + d.thigh * 0.8);
  const thighRise = Math.sqrt(Math.max(0, d.thigh ** 2 - (spread - d.hipRadius) ** 2));
  const height = d.wheelRadius + d.shin + d.forearm - thighRise;
  return stand(spread, height);
}
