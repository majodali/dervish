/** Checks a whole climb and summarises what it demands of the robot. */
import { legName, type RobotDesign } from './design';
import { MISS_TOLERANCE, type Gait } from './gait';
import { ankleAngle, legPoints, type LegJoints, type RobotState } from './kinematics';
import { DEG, lerp3, sub, wrap, type Vec3 } from './math';
import { robotParts } from './parts';
import { validate, type Clearance, type Violation, type World } from './validate';

export interface ClimbSample {
  t: number;
  problems: string[];
  /** Smallest gap, or null if everything is further apart than the search distance. */
  gap: number | null;
}

export interface Demand {
  min: number;
  max: number;
  /** Fastest movement, radians per step climbed. */
  speed: number;
}

export interface ClimbAnalysis {
  samples: ClimbSample[];
  closest: (Clearance & { t: number }) | null;
  joints: Record<'yaw' | 'hip' | 'knee' | 'ankle' | 'steer', Demand>;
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
  const angles = { yaw: j.yaw, hip: j.hip, knee: j.knee, ankle: ankleAngle(j) };
  return (['yaw', 'hip', 'knee', 'ankle'] as const).flatMap((name) => {
    const at = d.limits[name].find((limit) => Math.abs(limit - angles[name]) < 1e-6);
    return at === undefined ? [] : [`${name} at its ${(at / DEG).toFixed(0)}° limit`];
  });
}

/** Legs that can't follow their path, as violations that mark the whole leg. */
function missedWheels(d: RobotDesign, state: RobotState, misses: number[]): Violation[] {
  return misses.flatMap((miss, leg) => {
    if (miss <= MISS_TOLERANCE) return [];
    const why = jointsAtLimit(d, state.legs[leg]).join(', ') || 'it would have to turn too fast';
    const size = miss < 0.001 ? 'under 1' : (miss * 1000).toFixed(0);
    return [{
      kind: 'reach' as const,
      message: `Leg ${legName(leg)} misses its path by ${size} mm: ${why}`,
      parts: robotParts(d, state).filter((p) => p.leg === leg).map((p) => p.name),
    }];
  });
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

export function analyseClimb(d: RobotDesign, world: World, gait: Gait, samplesPerStep = 30): ClimbAnalysis {
  const n = Math.round(gait.length * samplesPerStep);
  const demand = (): Demand => ({ min: Infinity, max: -Infinity, speed: 0 });
  const joints = { yaw: demand(), hip: demand(), knee: demand(), ankle: demand(), steer: demand() };
  const angles = (j: LegJoints) => ({ ...j, ankle: ankleAngle(j) });
  const result: ClimbAnalysis = {
    samples: [], closest: null, joints, left: -Infinity, right: Infinity, sway: [0, 0, 0], hubSway: [0, 0, 0], wheelTravel: 0,
  };
  const start = gait.com(0);
  const end = gait.com(gait.length);
  const comPath: Vec3[] = [];
  const hubPath: Vec3[] = [];
  const travel = [0, 0, 0];

  let previous: RobotState | undefined;
  for (let i = 0; i <= n; i++) {
    const t = i / samplesPerStep;
    const { state, report, problems } = climbProblems(d, world, gait, t);
    result.samples.push({ t, problems, gap: report.closest?.distance ?? null });
    if (report.closest && (!result.closest || report.closest.distance < result.closest.distance)) {
      result.closest = { ...report.closest, t };
    }
    state.legs.forEach((leg, k) => {
      const now = angles(leg);
      const before = previous && angles(previous.legs[k]);
      for (const name of Object.keys(joints) as (keyof typeof joints)[]) {
        const j = joints[name];
        j.min = Math.min(j.min, now[name]);
        j.max = Math.max(j.max, now[name]);
        // Steering turns without limit, so only its change within a half turn means anything.
        if (before) j.speed = Math.max(j.speed, Math.abs(wrap(now[name] - before[name])) * samplesPerStep);
      }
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
    const steady = lerp3(start, end, t / gait.length);
    comPath.push(sub(gait.com(t), steady));
    hubPath.push(sub(state.body.p, steady));
    previous = state;
  }
  const spread = (path: Vec3[], axis: number) =>
    Math.max(...path.map((p) => p[axis])) - Math.min(...path.map((p) => p[axis]));
  result.sway = [spread(comPath, 0), spread(comPath, 1), spread(comPath, 2)];
  result.hubSway = [spread(hubPath, 0), spread(hubPath, 1), spread(hubPath, 2)];
  result.wheelTravel = Math.max(...travel) / gait.length;
  return result;
}
