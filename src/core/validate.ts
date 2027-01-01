import RAPIER from '@dimforge/rapier3d-compat';
import { balance, centreOfMass, type Balance } from './balance';
import { legName, type RobotDesign } from './design';
import { footPose, limitedJoints, showJoint, type RobotState } from './kinematics';
import { IDENTITY, dist, dot, sub, toQuat, unrotate, type Vec3 } from './math';
import { mayCollide, robotParts, type Part, type Shape, type Solid } from './parts';
import { buildStairs, heightAt, type Obstacle, type StairSpec } from './stairs';

/** Rapier is used purely as a distance calculator; nothing is simulated. */
export const initCollision = () => RAPIER.init();

export interface World {
  stairs: StairSpec;
  obstacles: Obstacle[];
  /** Height of the surface under (x, y), where it isn't just the stairs. */
  heightAt?: (x: number, y: number) => number;
}
export const makeWorld = (stairs: StairSpec): World => ({ stairs, obstacles: buildStairs(stairs) });

export interface Violation {
  kind: 'collision' | 'limit' | 'reach';
  message: string;
  /** How far the solids overlap (collisions only). */
  depth?: number;
  /** Names of the robot parts involved. */
  parts: string[];
}

export interface Clearance { a: string; b: string; distance: number; from: Vec3; to: Vec3 }

export interface WheelContact {
  planted: boolean;
  /** Height of the wheel's lowest point above the surface directly below it. */
  gap: number;
}

export interface Report {
  violations: Violation[];
  wheels: WheelContact[];
  /** Smallest gap, ignoring wheels resting on a surface; null if nothing is within the search distance. */
  closest: Clearance | null;
  balance: Balance;
}

/** Wheels may sink this far before it counts as a collision (absorbs numerical noise). */
const SINK_TOLERANCE = 0.0005;
const PLANTED_TOLERANCE = 0.001;
/** Clearances larger than this are not measured. */
export const SEARCH = 0.06;

// ---- Distance queries ----

const shapeCache = new Map<string, RAPIER.Shape>();

function rapierShape(s: Shape): RAPIER.Shape {
  const key = Object.values(s).join();
  let shape = shapeCache.get(key);
  if (!shape) {
    if (shapeCache.size > 5000) shapeCache.clear(); // design sliders create many one-off shapes
    const thin = 1e-4; // a rounded cylinder needs some thickness
    shape = s.type === 'box' ? new RAPIER.Cuboid(...s.half)
      : s.type === 'cylinder' ? new RAPIER.Cylinder(s.half, s.radius)
      : s.type === 'capsule' ? new RAPIER.Capsule(s.half, s.radius)
      : new RAPIER.RoundCylinder(thin, s.radius - s.width / 2, s.width / 2 - thin);
    shapeCache.set(key, shape);
  }
  return shape;
}

const boundingRadius = (s: Shape) =>
  s.type === 'box' ? Math.hypot(...s.half)
    : s.type === 'cylinder' ? Math.hypot(s.half, s.radius)
    : s.type === 'capsule' ? s.half + s.radius
    : s.radius;

/** Allowance for rounding in the bounds below. */
const BOUND_SLACK = 0.0005;

const xyz = (v: Vec3) => ({ x: v[0], y: v[1], z: v[2] });

/** Distance between the centre lines of two capsules. */
function axisGap(a: Solid, b: Solid): number {
  const [ha, hb] = [(a.shape as { half: number }).half, (b.shape as { half: number }).half];
  const [u, v] = [a.frame.r[1], b.frame.r[1]];
  const w = sub(a.frame.p, b.frame.p);
  const clamp = (x: number, most: number) => Math.max(-most, Math.min(most, x));
  const [uv, uw, vw] = [dot(u, v), dot(u, w), dot(v, w)];
  const spread = 1 - uv * uv;
  // Closest points of the two lines, then pulled back onto the segments one after the other.
  let s = spread < 1e-9 ? 0 : clamp((uv * vw - uw) / spread, ha);
  const t = clamp(vw + s * uv, hb);
  s = clamp(t * uv - uw, ha);
  return Math.hypot(w[0] + s * u[0] - t * v[0], w[1] + s * u[1] - t * v[1], w[2] + s * u[2] - t * v[2]);
}

/** Lower bound on the distance from a solid to a box turned about the vertical. */
function fromTurnedBox(a: Solid, b: Solid): number {
  const { half } = b.shape as { half: Vec3 };
  const p = unrotate(b.frame.r, sub(a.frame.p, b.frame.p));
  return Math.hypot(...p.map((v, i) => Math.max(0, Math.abs(v) - half[i]))) - boundingRadius(a.shape) - BOUND_SLACK;
}

/** Cheap lower bound on the distance between two solids, so most pairs need no exact query. */
export function lowerBound(a: Solid, b: Solid): number {
  if (b.shape.type !== 'box') {
    if (a.shape.type === 'capsule' && b.shape.type === 'capsule') return axisGap(a, b) - a.shape.radius - b.shape.radius - BOUND_SLACK;
    return dist(a.frame.p, b.frame.p) - boundingRadius(a.shape) - boundingRadius(b.shape);
  }
  if (b.frame.r !== IDENTITY) return fromTurnedBox(a, b);
  // Every other box in this project is axis-aligned, so compare it with the box that just holds the other solid.
  const { half } = b.shape;
  const { shape, frame: { p, r } } = a;
  const reach = (i: number) => (shape.type === 'capsule' ? Math.abs(r[1][i]) * shape.half + shape.radius : boundingRadius(shape));
  const outside = (i: number) => Math.max(0, Math.abs(p[i] - b.frame.p[i]) - half[i] - reach(i));
  return Math.hypot(outside(0), outside(1), outside(2)) - BOUND_SLACK;
}

export interface Contact {
  distance: number;
  from: Vec3;
  to: Vec3;
  /** Outward normal of b. */
  normal: Vec3;
}

/** Signed distance between two solids, or null if they are further apart than `within`. */
export function contact(a: Solid, b: Solid, within: number): Contact | null {
  if (lowerBound(a, b) > within) return null;
  const c = rapierShape(a.shape).contactShape(
    xyz(a.frame.p), toQuat(a.frame.r), rapierShape(b.shape), xyz(b.frame.p), toQuat(b.frame.r), within,
  );
  return c && {
    distance: c.distance,
    from: [c.point1.x, c.point1.y, c.point1.z],
    to: [c.point2.x, c.point2.y, c.point2.z],
    normal: [c.normal2.x, c.normal2.y, c.normal2.z],
  };
}

/**
 * Whether a wheel near a tread or the floor is standing on it, rather than against its edge. `lowest` is the
 * wheel's lowest point. The direction of a contact is unreliable when the solids all but touch, so a wheel
 * above the surface and level with its top counts too.
 */
export function standsOn(o: Obstacle, lowest: Vec3, c: Contact): boolean {
  if (o.kind !== 'tread' && o.kind !== 'floor' && o.kind !== 'box') return false;
  if (c.normal[2] > 0.99) return true;
  if (o.shape.type !== 'box' || Math.abs(c.distance) > PLANTED_TOLERANCE) return false;
  const [x, y, z] = unrotate(o.frame.r, sub(lowest, o.frame.p));
  const [hx, hy, hz] = o.shape.half;
  return Math.abs(x) <= hx && Math.abs(y) <= hy && Math.abs(z - hz) <= PLANTED_TOLERANCE;
}

/**
 * How far above a tread, floor or box a wheel's lowest point is, if that is too little to matter and it is over the
 * surface; otherwise null. Then nothing else of the wheel can touch the solid, so this is the exact distance, which
 * a query against a large solid sometimes gets wrong.
 */
export function restsOn(o: Obstacle, lowest: Vec3): number | null {
  if ((o.kind !== 'tread' && o.kind !== 'floor' && o.kind !== 'box') || o.shape.type !== 'box') return null;
  const [x, y, z] = unrotate(o.frame.r, sub(lowest, o.frame.p));
  const [hx, hy, hz] = o.shape.half;
  return Math.abs(x) <= hx && Math.abs(y) <= hy && Math.abs(z - hz) <= PLANTED_TOLERANCE ? z - hz : null;
}

// ---- Checks ----

function limitViolations(d: RobotDesign, s: RobotState): Violation[] {
  const out: Violation[] = [];
  s.legs.forEach((j, leg) => {
    for (const { name, value, range: [min, max], part } of limitedJoints(d, j)) {
      if (value >= min - 1e-9 && value <= max + 1e-9) continue;
      out.push({
        kind: 'limit',
        message: `Leg ${legName(leg)} ${name} at ${showJoint(name, value)} (limit ${showJoint(name, value < min ? min : max)})`,
        parts: [`leg ${legName(leg)} ${part}`],
      });
    }
  });
  return out;
}

/**
 * Full check of one pose. `search` is how far to look for near misses; moves use a small value
 * because they only need to know whether the pose is possible.
 */
/** How far each leg is from the surroundings, up to `search`, other than its wheel from what it stands on. */
export function legRoom(d: RobotDesign, world: World, s: RobotState, search = SEARCH): number[] {
  const room = s.legs.map(() => search), feet = s.legs.map((_, leg) => footPose(d, s, leg).point);
  for (const a of robotParts(d, s)) {
    if (room[a.leg] === undefined) continue;
    for (const o of world.obstacles) {
      if (a.link === 'wheel' && restsOn(o, feet[a.leg]) !== null) continue;
      const c = contact(a, o, search);
      if (c && !(a.link === 'wheel' && standsOn(o, feet[a.leg], c))) room[a.leg] = Math.min(room[a.leg], Math.max(0, c.distance));
    }
  }
  return room;
}

export function validate(d: RobotDesign, world: World, s: RobotState, search = SEARCH): Report {
  const parts = robotParts(d, s);
  const violations = limitViolations(d, s);
  const feet = s.legs.map((_, leg) => footPose(d, s, leg).point);
  const wheels: WheelContact[] = feet.map((p) => ({ planted: false, gap: p[2] - (world.heightAt?.(p[0], p[1]) ?? heightAt(world.stairs, p[0], p[1])) }));
  let closest: Clearance | null = null;

  const record = (a: Part, b: { name: string }, c: Contact, involved: Part[]) => {
    if (c.distance < 0) {
      violations.push({
        kind: 'collision',
        message: `${a.name} hits ${b.name}`,
        depth: -c.distance,
        parts: involved.map((p) => p.name),
      });
    }
    if (!closest || c.distance < closest.distance) {
      closest = { a: a.name, b: b.name, distance: c.distance, from: c.from, to: c.to };
    }
  };

  parts.forEach((a, i) => {
    for (const b of parts.slice(i + 1)) {
      const c = mayCollide(a, b) && contact(a, b, search);
      if (c) record(a, b, c, [a, b]);
    }
    for (const o of world.obstacles) {
      const rests = a.link === 'wheel' ? restsOn(o, feet[a.leg]) : null;
      if (rests !== null) {
        wheels[a.leg].planted = true;
        if (rests < -SINK_TOLERANCE) violations.push({ kind: 'collision', message: `${a.name} hits ${o.name}`, depth: -rests, parts: [a.name] });
        continue;
      }
      const c = contact(a, o, search);
      if (!c) continue;
      const restingOn = a.link === 'wheel' && standsOn(o, feet[a.leg], c);
      if (!restingOn) {
        record(a, o, c, [a]);
        continue;
      }
      if (Math.abs(c.distance) <= PLANTED_TOLERANCE) wheels[a.leg].planted = true;
      if (c.distance < -SINK_TOLERANCE) {
        violations.push({ kind: 'collision', message: `${a.name} hits ${o.name}`, depth: -c.distance, parts: [a.name] });
      }
    }
  });

  const contacts = feet.filter((_, leg) => wheels[leg].planted);
  return { violations, wheels, closest, balance: balance(centreOfMass(d, s), contacts) };
}
