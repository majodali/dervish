import { DEG } from './math';

export type Range = [min: number, max: number];

/** Which mechanism every leg uses. */
export type LegType = 'folding' | 'sliding';

/**
 * Folding leg, from the hub outwards:
 *   yaw   - swings the whole leg about a vertical axis at the hub rim (angle between legs)
 *   hip   - raises/lowers the thigh
 *   knee  - folds the forearm; with the hip it sets wheel height and distance from the hub
 *   ankle - NOT a motor: a levelling linkage keeps the shin parallel to the hub's axis
 *   steer - turns the wheel about the shin, unlimited rotation
 * Sliding leg: the arm stays level and the shin sets the height.
 *   yaw   - swings the inner arm (thigh) about a vertical axis at the hub rim
 *   elbow - swings the outer arm (forearm) about a vertical axis
 *   slide - moves the shin up and down at the end of the arm
 *   steer - as above
 * Either way, wheel drive is a fifth motor, but has no effect on geometry.
 */
export interface RobotDesign {
  legs: number;
  leg: LegType;
  hubRadius: number;
  hubHeight: number;
  /** Distance from the robot's centre to each leg's yaw axis. */
  hipRadius: number;
  thigh: number;
  forearm: number;
  /** Folding leg: ankle joint to wheel axle. */
  shin: number;
  /** Sliding leg: 1 = a single rod sliding through the arm; more = telescoping tubes, the outer one fixed to the arm. */
  shinTubes: number;
  linkRadius: number;
  /** Sliding leg: room for the bearing and drive at the elbow, and for what moves the shin, as upright cylinders. 0 = none. */
  elbowRadius: number;
  carriageRadius: number;
  housingHeight: number;
  shinRadius: number;
  wheelRadius: number;
  wheelWidth: number;
  /** Radians, except slide: metres from the arm's centre line down to the axle. */
  limits: { yaw: Range; hip: Range; knee: Range; ankle: Range; elbow: Range; slide: Range };
  /** Masses (kg). Links are uniform rods, with whatever is at the elbow and at the end of the arm added there. */
  mass: { hub: number; thigh: number; forearm: number; shin: number; wheel: number; elbow: number; carriage: number };
}

export const defaultDesign = (): RobotDesign => ({
  legs: 3,
  leg: 'folding',
  hubRadius: 0.12,
  hubHeight: 0.1,
  hipRadius: 0.12,
  thigh: 0.3,
  forearm: 0.3,
  shin: 0.3,
  shinTubes: 3,
  linkRadius: 0.018,
  elbowRadius: 0,
  carriageRadius: 0,
  housingHeight: 0.05,
  shinRadius: 0.014,
  wheelRadius: 0.06,
  wheelWidth: 0.03,
  limits: {
    yaw: [-80 * DEG, 80 * DEG],
    hip: [-75 * DEG, 120 * DEG],
    knee: [-160 * DEG, 0],
    ankle: [-30 * DEG, 150 * DEG],
    elbow: [5 * DEG, 150 * DEG],
    slide: [0.12, 0.7],
  },
  mass: { hub: 6, thigh: 1, forearm: 0.6, shin: 0.5, wheel: 0.8, elbow: 0, carriage: 0 },
});

export const legName = (i: number) => String.fromCharCode(65 + i);
/** Motors per leg: yaw, hip, knee, steer, drive. */
export const motorCount = (d: RobotDesign) => d.legs * 5;
