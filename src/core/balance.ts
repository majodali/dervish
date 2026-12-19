// Static balance: is the centre of mass over the wheels? Geometry only, no dynamics.
import type { RobotDesign } from './design';
import { footPose, legPoints, solvePose, type BodyPose, type RobotState } from './kinematics';
import { add, scale, sub, type Vec3 } from './math';

export interface Balance {
  com: Vec3;
  support: 'stable' | 'balanced' | 'tipping' | 'airborne';
  /** Distance inside the support polygon (stable), or horizontal distance from the support (otherwise). */
  offset: number;
}

/** Two wheels count as balanced when the centre of mass is this close to the line between them. */
const BALANCE_TOLERANCE = 0.005;

/**
 * Links are treated as uniform rods; the fork counts as part of the wheel. The part of a sliding shin
 * above the arm is ignored: being vertical, it only affects height, which balance doesn't depend on.
 */
export function centreOfMass(d: RobotDesign, s: RobotState): Vec3 {
  const { hub, thigh, forearm, shin, wheel, elbow, carriage } = d.mass;
  let sum = scale(s.body.p, hub);
  for (let leg = 0; leg < d.legs; leg++) {
    const p = legPoints(d, s, leg);
    sum = add(sum, scale(p.hip, thigh / 2));
    sum = add(sum, scale(p.knee, (thigh + forearm) / 2 + elbow));
    sum = add(sum, scale(p.ankle, (forearm + shin) / 2 + carriage));
    sum = add(sum, scale(p.axle, shin / 2 + wheel));
  }
  return scale(sum, 1 / (hub + d.legs * (thigh + forearm + shin + wheel + elbow + carriage)));
}

/** Closest point to p on segment ab, seen from above. */
function onSegment(p: Vec3, a: Vec3, b: Vec3): Vec3 {
  const [dx, dy] = [b[0] - a[0], b[1] - a[1]];
  const len2 = dx * dx + dy * dy;
  const t = len2 < 1e-12 ? 0 : Math.max(0, Math.min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2));
  return [a[0] + t * dx, a[1] + t * dy, 0];
}

/** > 0 when o, a, b turn anticlockwise seen from above. */
const turn = (o: Vec3, a: Vec3, b: Vec3) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);

/** Convex hull seen from above, anticlockwise. */
function hull(points: Vec3[]): Vec3[] {
  if (points.length < 3) return points;
  const sorted = [...points].sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const chain = (list: Vec3[]) => {
    const h: Vec3[] = [];
    for (const q of list) {
      while (h.length >= 2 && turn(h[h.length - 2], h[h.length - 1], q) <= 1e-12) h.pop();
      h.push(q);
    }
    return h.slice(0, -1);
  };
  return [...chain(sorted), ...chain([...sorted].reverse())];
}

export function balance(com: Vec3, contacts: Vec3[]): Balance {
  if (contacts.length === 0) return { com, support: 'airborne', offset: 0 };
  const h = hull(contacts);
  const edges = h.map((a, i) => [a, h[(i + 1) % h.length]] as const);
  const offset = Math.min(...edges.map(([a, b]) => {
    const q = onSegment(com, a, b);
    return Math.hypot(com[0] - q[0], com[1] - q[1]);
  }));
  if (h.length >= 3 && edges.every(([a, b]) => turn(a, b, com) >= 0)) return { com, support: 'stable', offset };
  return { com, support: offset <= BALANCE_TOLERANCE ? 'balanced' : 'tipping', offset };
}

/**
 * Slide the body horizontally, wheels held, until the centre of mass is over its support:
 * the middle of three or more planted wheels, or the line between two.
 */
export function balancedBody(d: RobotDesign, s: RobotState, planted: number[]): BodyPose | null {
  if (planted.length === 0) return null;
  const feet = s.legs.map((_, i) => footPose(d, s, i));
  const contacts = planted.map((i) => feet[i].point);
  let current = s;
  for (let i = 0; i < 30; i++) {
    const com = centreOfMass(d, current);
    const target = contacts.length === 2
      ? onSegment(com, contacts[0], contacts[1])
      : scale(contacts.reduce(add), 1 / contacts.length);
    const [dx, dy] = sub(target, com);
    if (Math.hypot(dx, dy) < 1e-5) break;
    const next = solvePose(d, { ...current.body, p: add(current.body.p, [dx, dy, 0]) }, feet, current.legs);
    if (!next) return null;
    current = next;
  }
  return current.body;
}
