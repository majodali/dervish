/** Checks a whole climb and summarises what it demands of the robot. */
import { legName, type RobotDesign } from './design';
import { MISS_TOLERANCE, type Foot, type Gait } from './gait';
import { legPoints, limitedJoints, showJoint, type LegJoints, type LimitName, type RobotState } from './kinematics';
import { lerp3, rotWithY, wrap, type Vec3 } from './math';
import { robotParts, type Solid } from './parts';
import { contact, validate, type Clearance, type Violation, type World } from './validate';

export interface ClimbSample {
  t: number;
  problems: string[];
  /** For each leg: the wheel's own path hits something, so only moving the path can help. */
  pathHits: boolean[];
  /** Smallest gap, or null if everything is further apart than the search distance. */
  gap: number | null;
}

export interface Demand {
  min: number;
  max: number;
  /** Fastest movement, radians (or metres) per step climbed. */
  speed: number;
}

export interface ClimbAnalysis {
  samples: ClimbSample[];
  closest: (Clearance & { t: number }) | null;
  /** For each joint this type of leg has. */
  joints: Partial<Record<LimitName | 'steer', Demand>>;
  /** Highest any leg rises above the top of the hub. */
  legsAbove: number;
  /** Radius around the hub's axis that no leg enters above the hub; Infinity if none rises above it. */
  clearAbove: number;
  /** Furthest any part reaches to each side of the middle of the stairs. */
  left: number;
  right: number;
  /** Departure from steady straight-line travel, peak to peak: forward, sideways, up. */
  sway: Vec3;
  hubSway: Vec3;
  /** Distance each wheel rolls along the treads, per step climbed. */
  wheelTravel: number;
}

/** Which of a leg's joints are at a limit. */
function jointsAtLimit(d: RobotDesign, j: LegJoints): string[] {
  return limitedJoints(d, j).flatMap(({ name, value, range }) => {
    const at = range.find((limit) => Math.abs(limit - value) < 1e-6);
    return at === undefined ? [] : [`${name} at its ${showJoint(name, at)} limit`];
  });
}

/** Legs that can't follow their path, as violations that mark the whole leg. */
function missedWheels(d: RobotDesign, state: RobotState, misses: number[]): Violation[] {
  return misses.flatMap((miss, leg) => {
    if (miss <= MISS_TOLERANCE) return [];
    const why = jointsAtLimit(d, state.legs[leg]).join(', ') || 'it would have to move too fast';
    const size = miss < 0.001 ? 'under 1' : (miss * 1000).toFixed(0);
    return [{
      kind: 'reach' as const,
      message: `Leg ${legName(leg)} misses its path by ${size} mm: ${why}`,
      parts: robotParts(d, state).filter((p) => p.leg === leg).map((p) => p.name),
    }];
  });
}

/**
 * Gap between a wheel following its path and the stairs and walls around it, whatever the rest of the
 * robot does: negative if it hits them, null if over `search`. The surface it stands on doesn't count.
 */
export function pathGap(d: RobotDesign, world: World, foot: Foot, search: number): number | null {
  const [x, y, z] = foot.point;
  const wheel: Solid = {
    shape: { type: 'wheel', radius: d.wheelRadius, width: d.wheelWidth },
    frame: { p: [x, y, z + d.wheelRadius], r: rotWithY([-Math.sin(foot.heading), Math.cos(foot.heading), 0]) },
  };
  let gap: number | null = null;
  for (const o of world.obstacles) {
    const c = contact(wheel, o, search);
    if (!c) continue;
    // Resting on a surface, or lifting off and landing, is contact from above.
    const above = (o.kind === 'tread' || o.kind === 'floor') && c.normal[2] > 0.99;
    if (above && c.distance > -0.0005) continue;
    gap = Math.min(gap ?? Infinity, c.distance);
  }
  return gap;
}

/** Everything wrong with the climb at time t. */
export function climbProblems(d: RobotDesign, world: World, gait: Gait, t: number, search?: number) {
  const { state, misses } = gait.pose(t);
  const report = validate(d, world, state, search);
  report.violations.unshift(...missedWheels(d, state, misses));
  const problems = report.violations.map((v) => v.message);
  if (report.balance.support === 'tipping') problems.push('Centre of mass is outside the wheels');
  gait.feet(t).forEach((f, leg) => {
    if (f.planted && misses[leg] <= MISS_TOLERANCE && !report.wheels[leg].planted) problems.push(`Leg ${legName(leg)} wheel is off its tread`);
  });
  return { state, report, problems };
}

/** How far the legs rise above the top of the hub, and how close to its axis they come up there. */
export function aboveHub(d: RobotDesign, state: RobotState): { height: number; radius: number } {
  const top = state.body.p[2] + d.hubHeight / 2;
  let [height, radius] = [0, Infinity];
  state.legs.forEach((_, leg) => {
    const p = legPoints(d, state, leg);
    for (const [a, b, r] of [[p.hip, p.knee, d.linkRadius], [p.knee, p.ankle, d.linkRadius], [p.shinTop, p.axle, d.shinRadius]] as const) {
      height = Math.max(height, Math.max(a[2], b[2]) + r - top);
      for (let i = 0; i <= 10; i++) {
        const q = lerp3(a, b, i / 10);
        if (q[2] + r > top) radius = Math.min(radius, Math.hypot(q[0] - state.body.p[0], q[1] - state.body.p[1]) - r);
      }
    }
  });
  return { height, radius };
}

export function analyseClimb(d: RobotDesign, world: World, gait: Gait, samplesPerStep = 30): ClimbAnalysis {
  const n = Math.round(gait.length * samplesPerStep);
  const demand = (): Demand => ({ min: Infinity, max: -Infinity, speed: 0 });
  const joints: ClimbAnalysis['joints'] = {};
  const positions = (j: LegJoints) => [...limitedJoints(d, j), { name: 'steer' as const, value: j.steer }];
  const result: ClimbAnalysis = {
    samples: [], closest: null, joints, legsAbove: 0, clearAbove: Infinity, left: -Infinity, right: Infinity, sway: [0, 0, 0], hubSway: [0, 0, 0], wheelTravel: 0,
  };
  const comPath: Vec3[] = [];
  const hubPath: Vec3[] = [];
  const travel = [0, 0, 0];

  let previous: RobotState | undefined;
  for (let i = 0; i <= n; i++) {
    const t = i / samplesPerStep;
    const { state, report, problems } = climbProblems(d, world, gait, t);
    const pathHits = gait.feet(t).map((f) => (pathGap(d, world, f, 0.001) ?? 1) < 0);
    result.samples.push({ t, problems, pathHits, gap: report.closest?.distance ?? null });
    if (report.closest && (!result.closest || report.closest.distance < result.closest.distance)) {
      result.closest = { ...report.closest, t };
    }
    state.legs.forEach((leg, k) => {
      const before = previous && positions(previous.legs[k]);
      positions(leg).forEach(({ name, value }, i) => {
        const j = (joints[name] ??= demand());
        j.min = Math.min(j.min, value);
        j.max = Math.max(j.max, value);
        // Steering turns without limit, so only its change within a half turn means anything.
        if (before) j.speed = Math.max(j.speed, Math.abs(wrap(value - before[i].value)) * samplesPerStep);
      });
      if (previous && gait.feet(t)[k].planted) {
        const [a, b] = [legPoints(d, state, k).foot.point, legPoints(d, previous, k).foot.point];
        if (Math.abs(a[2] - b[2]) < 1e-3) travel[k] += Math.hypot(a[0] - b[0], a[1] - b[1]);
      }
    });
    for (const part of robotParts(d, state)) {
      const s = part.shape;
      const along = Math.abs(part.frame.r[1][1]); // how far the part's axis points sideways
      const across = Math.sqrt(Math.max(0, 1 - along * along));
      const extent = s.type === 'capsule' ? s.half * along + s.radius
        : s.type === 'cylinder' ? s.half * along + s.radius * across
        : s.type === 'wheel' ? (s.radius - s.width / 2) * across + s.width / 2
        : s.half[1];
      result.left = Math.max(result.left, part.frame.p[1] + extent);
      result.right = Math.min(result.right, part.frame.p[1] - extent);
    }
    const { height, radius } = aboveHub(d, state);
    result.legsAbove = Math.max(result.legsAbove, height);
    result.clearAbove = Math.min(result.clearAbove, radius);
    comPath.push(report.balance.com);
    hubPath.push(state.body.p);
    previous = state;
  }
  // The motion repeats every step, so the first and last poses give the steady travel.
  const spread = (path: Vec3[], axis: number) => {
    const off = path.map((p, i) => p[axis] - ((path[n][axis] - path[0][axis]) * i) / n);
    return Math.max(...off) - Math.min(...off);
  };
  result.sway = [spread(comPath, 0), spread(comPath, 1), spread(comPath, 2)];
  result.hubSway = [spread(hubPath, 0), spread(hubPath, 1), spread(hubPath, 2)];
  result.wheelTravel = Math.max(...travel) / gait.length;
  return result;
}
