/**
 * A plan as a trained driver follows it: where the hub and every joint should be, 120 times a second, at the plan's own
 * timing, and the motor speeds and efforts that would keep them there if nothing went wrong. The rule-based driver works the
 * same out as it goes, and adds corrections; a trained driver adds its own instead (`learned.ts`, training/dervish/follow.py).
 * Training reads it from training/models/<name>.json (tools/mjcf.ts); the browser works it out again from the plan.
 */
import { wrap, type Vec3 } from './math';
import { planAt, type Plan } from './plan';

/** One moment of the plan. Legs are in order; joints are yaw, elbow, slide, steer. */
export interface Frame {
  /** Seconds from the start of the plan. */
  t: number;
  /** Hub position, and its heading (rad, as `BodyPose.yaw`); the plan keeps the hub level. */
  p: Vec3;
  yaw: number;
  joints: number[][];
  /** Speeds that take each joint to the next frame's: yaw, elbow, slide, steer, and the wheel's rim speed (m/s, rolling
   *  as the plan carries a standing wheel; 0 in the air). */
  speeds: number[][];
  /** What the plan says each motor must give: yaw, elbow (N m), slide (N, positive pushes down), drive (N m at the wheel). */
  effort: number[][];
  planted: boolean[];
  /** Each wheel's height above the higher of where it last stood and where it will stand next, m; 0 when down. */
  lift: number[];
}

/** The stretch of "Pirouette on the floor" learned: seconds into its plan, from shortly before the first wheel lifts to
 *  shortly after the last lands. */
export const PIROUETTE: [number, number] = [3, 14];

export interface Reference { rate: number; from: number; frames: Frame[] }

/** Distance along the plan at time `t`. */
export function sAt(plan: Plan, t: number): number {
  const { poses } = plan;
  let [lo, hi] = [0, poses.length - 1];
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (poses[mid].time <= t) lo = mid;
    else hi = mid;
  }
  const [a, b] = [poses[lo], poses[hi]];
  const f = b.time > a.time ? Math.max(0, Math.min(1, (t - a.time) / (b.time - a.time))) : 0;
  return a.s + (b.s - a.s) * f;
}

/** The stretch of a stepping plan that a driver follows, in seconds: from a second before it first steps until half a second
 *  after the plan has stopped. Lanes used to end a second after the last step, still rolling, and drivers learned to drift off
 *  there: the run was over before it cost them anything. */
export function stretch(plan: Plan): [number, number] {
  const first = planAt(plan, plan.stepping[0][0]).time;
  return [Math.max(0, first - 1), plan.poses[plan.poses.length - 1].time + 0.5];
}

/** The plan from `from` to `to` seconds, `rate` frames a second. */
export function reference(plan: Plan, from: number, to: number, rate = 120): Reference {
  const dt = 1 / rate;
  const at = (t: number) => planAt(plan, sAt(plan, t));
  const frames: Frame[] = [];
  const feet: { planted: boolean; z: number }[][] = [];
  for (let i = 0; from + i * dt <= to + 1e-9; i++) {
    const t = from + i * dt;
    const [now, next] = [at(t), at(t + dt)];
    feet.push(now.feet.map((f) => ({ planted: f.planted, z: f.point[2] })));
    const joints = now.state.legs.map((l) => [l.yaw, l.elbow, l.slide, l.steer]);
    const after = next.state.legs.map((l) => [l.yaw, l.elbow, l.slide, l.steer]);
    frames.push({
      t, p: now.state.body.p, yaw: now.state.body.yaw, joints,
      speeds: joints.map((j, leg) => {
        const f = now.feet[leg];
        const [c, s] = [Math.cos(f.heading), Math.sin(f.heading)];
        const g = next.feet[leg];
        const rim = f.planted && g.planted ? ((g.point[0] - f.point[0]) * c + (g.point[1] - f.point[1]) * s) / dt : 0;
        return [...j.map((v, k) => (k === 3 ? wrap(after[leg][k] - v) : after[leg][k] - v) / dt), rim];
      }),
      effort: now.loads.map((l) => [l.yaw, l.elbow, l.slide, l.drive]),
      planted: now.feet.map((f) => f.planted),
      lift: now.feet.map((f) => (f.planted ? 0 : f.point[2])),
    });
  }
  // Heights of a lifted wheel above where it left and where it lands. Beyond the ends, the nearest frame says.
  for (let leg = 0; leg < 3; leg++) {
    const landing: number[] = [];
    let next = feet[feet.length - 1][leg].z;
    for (let i = feet.length - 1; i >= 0; i--) {
      if (feet[i][leg].planted) next = feet[i][leg].z;
      landing[i] = next;
    }
    let left = feet[0][leg].z;
    frames.forEach((f, i) => {
      if (feet[i][leg].planted) left = feet[i][leg].z;
      else f.lift[leg] = Math.max(0, feet[i][leg].z - Math.max(left, landing[i]));
    });
  }
  return { rate, from, frames };
}
