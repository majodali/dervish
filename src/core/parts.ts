import { legName, type RobotDesign } from './design';
import { FORK_GAP, bodyRot, crownHeight, legPoints, tubeLength, type RobotState } from './kinematics';
import { add, dist, lerp3, rotWithY, scale, sub, type Frame, type Vec3 } from './math';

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

const CHAIN: Link[] = ['hub', 'thigh', 'forearm', 'shin', 'fork', 'wheel'];

/** Parts joined to each other always touch, so they are not checked against each other. */
export function mayCollide(a: Part, b: Part): boolean {
  if (a.leg !== b.leg && a.leg >= 0 && b.leg >= 0) return true;
  const [i, j] = [CHAIN.indexOf(a.link), CHAIN.indexOf(b.link)];
  if (i >= 3 && j >= 3) return false; // shin, fork and wheel are one assembly
  return Math.abs(i - j) > 1;
}
