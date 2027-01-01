import { legName, type RobotDesign } from './design';
import { FORK_GAP, bodyRot, crownHeight, legPoints, tubeLength, type RobotState } from './kinematics';
import { DEG, add, cross, dist, lerp3, unit, rotWithY, scale, sub, type Frame, type Vec3 } from './math';

/** Solids are used both for collision checks and for drawing, so what you see is what is checked. */
export type Shape =
  | { type: 'box'; half: Vec3 }
  // These three lie along their local Y axis.
  | { type: 'cylinder'; half: number; radius: number }
  | { type: 'capsule'; half: number; radius: number }
  | { type: 'wheel'; radius: number; width: number };

export interface Solid { shape: Shape; frame: Frame }

export type Link = 'hub' | 'thigh' | 'forearm' | 'shin' | 'fork' | 'wheel';

export interface Part extends Solid {
  name: string;
  link: Link;
  /** Leg index, or -1 for the hub. */
  leg: number;
}

export function capsuleBetween(a: Vec3, b: Vec3, radius: number): Solid {
  return {
    shape: { type: 'capsule', half: dist(a, b) / 2, radius },
    frame: { p: lerp3(a, b, 0.5), r: rotWithY(sub(b, a)) },
  };
}

const FORK_RADIUS = 0.007;
/** How much thicker a telescoping shin's outer tube is than its inner one. */
const TUBE_WALL = 0.004;

export function robotParts(d: RobotDesign, s: RobotState): Part[] {
  const r = bodyRot(s.body);
  const parts: Part[] = [{
    name: 'hub', link: 'hub', leg: -1,
    shape: { type: 'cylinder', half: d.hubHeight / 2, radius: d.hubRadius },
    frame: { p: s.body.p, r: [r[0], r[2], scale(r[1], -1)] },
  }];

  for (let leg = 0; leg < d.legs; leg++) {
    const pt = legPoints(d, s, leg);
    const push = (link: Link, solid: Solid) =>
      parts.push({ name: `leg ${legName(leg)} ${link}`, link, leg, ...solid });

    // The shin stops above the wheel; a single-sided fork carries the axle.
    const crown = add(pt.axle, scale(pt.up, crownHeight(d)));
    const side = scale(pt.axleDir, d.wheelWidth / 2 + FORK_GAP + FORK_RADIUS);
    push('thigh', capsuleBetween(pt.hip, pt.knee, d.linkRadius));
    push('forearm', capsuleBetween(pt.knee, pt.ankle, d.linkRadius));
    push('shin', capsuleBetween(pt.shinTop, crown, d.shinRadius));
    if (d.leg === 'sliding' && d.shinTubes > 1) {
      push('shin', capsuleBetween(pt.shinTop, add(pt.shinTop, scale(pt.up, -tubeLength(d))), d.shinRadius + TUBE_WALL));
    }
    if (d.leg === 'sliding') {
      const upright = (p: Vec3, radius: number): Solid => ({ shape: { type: 'cylinder', half: d.housingHeight / 2, radius }, frame: { p, r: rotWithY(pt.up) } });
      if (d.elbowRadius) push('forearm', upright(pt.knee, d.elbowRadius));
      if (d.carriageRadius) push('shin', upright(pt.ankle, d.carriageRadius));
    }
    push('fork', capsuleBetween(crown, add(crown, side), FORK_RADIUS));
    push('fork', capsuleBetween(add(crown, side), add(pt.axle, side), FORK_RADIUS));
    push('wheel', {
      shape: { type: 'wheel', radius: d.wheelRadius, width: d.wheelWidth },
      frame: { p: pt.axle, r: rotWithY(pt.axleDir) },
    });
  }
  return parts;
}

/**
 * The solids of a sliding leg's shin, by what they move with: the arm, the wheel, or, for the tubes between, a share of the way from the
 * one to the other. `robotParts` draws one pose, for which one rod from top to bottom will do; a simulation has to move them.
 */
export function shinSolids(d: RobotDesign, s: RobotState, leg: number): { arm: Solid[]; wheel: Solid[]; between: { share: number; solid: Solid }[] } {
  const pt = legPoints(d, s, leg), crown = add(pt.axle, scale(pt.up, crownHeight(d)));
  const carriage: Solid[] = d.carriageRadius
    ? [{ shape: { type: 'cylinder', half: d.housingHeight / 2, radius: d.carriageRadius }, frame: { p: pt.ankle, r: rotWithY(pt.up) } }] : [];
  // A single rod slides through the arm whole.
  if (d.shinTubes <= 1) return { arm: carriage, wheel: [capsuleBetween(pt.shinTop, crown, d.shinRadius)], between: [] };
  const length = tubeLength(d), down = scale(pt.up, -length);
  const outer = capsuleBetween(pt.shinTop, add(pt.shinTop, down), d.shinRadius + TUBE_WALL);
  const innerTop = add(crown, scale(pt.up, length));
  return {
    arm: [...carriage, outer], wheel: [capsuleBetween(innerTop, crown, d.shinRadius)],
    between: Array.from({ length: d.shinTubes - 2 }, (_, i) => {
      const share = (i + 1) / (d.shinTubes - 1), top = lerp3(pt.shinTop, innerTop, share);
      return { share, solid: capsuleBetween(top, add(top, down), d.shinRadius) };
    }),
  };
}

const CHAIN: Link[] = ['hub', 'thigh', 'forearm', 'shin', 'fork', 'wheel'];

/** Parts joined to each other always touch, so they are not checked against each other. */
export function mayCollide(a: Part, b: Part): boolean {
  if (a.leg !== b.leg && a.leg >= 0 && b.leg >= 0) return true;
  const [i, j] = [CHAIN.indexOf(a.link), CHAIN.indexOf(b.link)];
  if (i >= 3 && j >= 3) return false; // shin, fork and wheel are one assembly
  return Math.abs(i - j) > 1;
}

/** Where the shin's and the steering's motors sit; the hip, elbow and wheel motors always sit at their joints. */
export interface MotorLayout { shin: 'end' | 'elbow' | 'hub'; steer: 'wheel' | 'top' | 'elbow' | 'hub' }
export const TODAYS_LAYOUT: MotorLayout = { shin: 'end', steer: 'wheel' };

export type MotorKind = 'hip' | 'elbow' | 'shin' | 'steer' | 'drive' | 'link';
export interface MotorPart extends Solid { kind: MotorKind; leg: number }

/**
 * Rough sizes of the candidate motors in prototype.md, radius and length in metres: hip RobStride 02, elbow and wheel
 * RobStride 05, shin CubeMars AK60-6. No steering motor is chosen yet; this is a 0.4 kg guess.
 */
export const MOTOR_SIZE: Record<Exclude<MotorKind, 'link'>, [radius: number, length: number]> = {
  hip: [0.040, 0.045], elbow: [0.029, 0.037], shin: [0.040, 0.040], steer: [0.030, 0.040], drive: [0.029, 0.037],
};
const LINK_RADIUS = 0.0025;

/**
 * The motors of a sliding leg, and the belts or cables from motors placed away from their joints, for drawing only:
 * they are not checked for collisions.
 */
export function motorParts(d: RobotDesign, s: RobotState, layout: MotorLayout = TODAYS_LAYOUT): MotorPart[] {
  if (d.leg !== 'sliding') return [];
  const out: MotorPart[] = [];
  const r = bodyRot(s.body);
  const up = r[2];
  const motor = (kind: Exclude<MotorKind, 'link'>, leg: number, centre: Vec3, axis: Vec3) => {
    const [radius, length] = MOTOR_SIZE[kind];
    out.push({ kind, leg, shape: { type: 'cylinder', half: length / 2, radius }, frame: { p: centre, r: rotWithY(axis) } });
  };
  const route = (leg: number, points: Vec3[]) => {
    for (let i = 1; i < points.length; i++) out.push({ kind: 'link', leg, ...capsuleBetween(points[i - 1], points[i], LINK_RADIUS) });
  };
  for (let leg = 0; leg < d.legs; leg++) {
    const pt = legPoints(d, s, leg);
    const outward = unit(sub(pt.ankle, pt.knee));
    const fromCentre = unit(sub(pt.hip, s.body.p));
    const across = cross(up, fromCentre);
    const above = (p: Vec3, by: number) => add(p, scale(up, by));
    const housing = d.housingHeight / 2;
    // Six motors don't fit inside the hub with the three hip motors, so they make a deck on top, 30° either side of the
    // leg's mount. In a ring they need about 80 mm from the centre, so they overhang the hub.
    const onHub = (slot: number) => {
      const way = add(scale(fromCentre, Math.cos(slot * 30 * DEG)), scale(across, Math.sin(slot * 30 * DEG)));
      return above(add(s.body.p, scale(way, 0.082)), d.hubHeight / 2 + 0.022);
    };
    // Belts or cables follow the arms, just above them.
    const overArms = (from: Vec3[], lift: number) => from.map((p) => above(p, d.linkRadius + lift));

    motor('hip', leg, pt.hip, up);
    motor('elbow', leg, above(pt.knee, housing + MOTOR_SIZE.elbow[1] / 2), up);
    motor('drive', leg, pt.axle, pt.axleDir);

    const shinSide = add(pt.ankle, scale(outward, d.carriageRadius + MOTOR_SIZE.shin[1] / 2));
    if (layout.shin === 'end') motor('shin', leg, shinSide, outward);
    else if (layout.shin === 'elbow') {
      motor('shin', leg, above(pt.knee, -housing - MOTOR_SIZE.shin[0]), outward);
      route(leg, overArms([pt.knee, pt.ankle], 0.004));
    } else {
      motor('shin', leg, onHub(-1), up);
      route(leg, overArms([onHub(-1), pt.hip, pt.knee, pt.ankle], 0.004));
    }

    const crown = add(pt.axle, scale(pt.up, crownHeight(d)));
    if (layout.steer === 'wheel') motor('steer', leg, add(crown, scale(pt.up, MOTOR_SIZE.steer[1] / 2 + d.shinRadius)), pt.up);
    else if (layout.steer === 'top') motor('steer', leg, above(pt.ankle, housing + MOTOR_SIZE.steer[1] / 2), up);
    else if (layout.steer === 'elbow') {
      motor('steer', leg, above(pt.knee, housing + MOTOR_SIZE.elbow[1] + MOTOR_SIZE.steer[1] / 2), up);
      route(leg, overArms([pt.knee, pt.ankle], 0.012));
    } else {
      motor('steer', leg, onHub(1), up);
      route(leg, overArms([onHub(1), pt.hip, pt.knee, pt.ankle], 0.012));
    }
  }
  return out;
}
