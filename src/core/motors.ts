/** What the motors can do, and how hard the robot may be driven. */
import { DEG } from './math';

/** Top speeds: radians per second, metres per second for the slide, and for the wheel's rim. */
export interface MotorLimits { yaw: number; elbow: number; slide: number; steer: number; drive: number }
export interface DriveSettings {
  /** Fastest travel, m/s. */
  speed: number;
  acceleration: number;
  motors: MotorLimits;
}
export const defaultSettings = (): DriveSettings => ({
  speed: 0.5,
  acceleration: 0.6,
  motors: { yaw: 360 * DEG, elbow: 360 * DEG, slide: 1.5, steer: 1080 * DEG, drive: 2 },
});

/** The most each motor can give: N m, and N for the slide. */
export interface MotorStrength { yaw: number; elbow: number; slide: number; steer: number; drive: number }
export const STRENGTH: MotorStrength = { yaw: 12, elbow: 10, slide: 350, steer: 2, drive: 4 };
