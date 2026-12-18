/**
 * Drives the robot: many times a second it compares what it senses with its plan and sets every motor's speed.
 *
 * The boundary is deliberately narrow: a driver turns `Senses` into `Commands`, and nothing else in the program
 * knows how it decides. So this rule-based one, which follows a plan made from a `Course`, can later be replaced
 * by a trained one, and the `Course` by whatever a vision system makes out.
 */
import type { RobotDesign } from './design';
import { footPose, legJoints, reachWithin, type BodyPose, type FootPose, type LegJoints, type RobotState } from './kinematics';
import { DEG, wrap, type Vec3 } from './math';
import { BOX, planAt, type Plan, type PlanPose, type SurfaceId } from './plan';

/** What the robot can sense about itself. */
export interface Senses {
  body: BodyPose;
  legs: LegJoints[];
  /** Whether each wheel is pressing on something. */
  touching: boolean[];
  /** The body's speed along its path's directions: x, y (m/s) and turning (rad/s). */
  velocity: Vec3;
}

export interface LegCommand {
  /** Joint speeds, radians (or metres for the slide) per second. */
  yaw: number;
  elbow: number;
  slide: number;
  steer: number;
  /** Speed of the wheel's rim, m/s. */
  drive: number;
  /** Carry weight: press on the ground rather than hold a position. */
  load: boolean;
}
export type Commands = LegCommand[];

export interface Driver {
  act(senses: Senses, dt: number): Commands;
}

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

/** How quickly errors are put right, per second, and the fastest it tries to. */
const GAIN = 6;
const FASTEST_FIX = 0.3;
/** The same for a wheel in the air, which has nothing to drag and further to go. */
const AIR_GAIN = 16;
const FASTEST_AIR_FIX = 1;
const STEER_GAIN = 15;
/** Errors, in metres, at which it begins to slow down, and at which it waits. */
const SLOW_AT = 0.012;
const WAIT_AT = 0.045;
/** How fast a leg feels for ground that is lower than expected. */
const FEEL_SPEED = 0.12;
/** Turning the body by a radian counts as this many metres of error. */
const TURN_ARM = 0.25;
/** Motors take about this long to respond, seconds, so commands look this far ahead. */
const LEAD = 0.022;
/** A standing wheel pointing a radian off counts as this many metres of error: it would drag. */
const STEER_ARM = 0.06;
/** Below this speed a wheel's planned heading is a better guide than its direction of travel. */
const CRAWL = 0.04;

export class PlanDriver implements Driver {
  /** Distance along the plan. */
  s = 0;
  speed = 0;
  /** What it is doing, in plain words. */
  doing = 'Ready';
  paused = false;
  /** How far the surfaces it has stood on are above where they were seen to be. */
  readonly learned = new Map<SurfaceId, number>();
  private readonly fastest: number[];
  private last: PlanPose;

  constructor(private readonly design: RobotDesign, private readonly settings: DriveSettings, readonly plan: Plan) {
    this.fastest = speedLimits(plan, design, settings);
    this.last = this.target(0);
  }

  get finished() { return this.s >= this.plan.length - 1e-4; }

  /** Where the body should be now. */
  get expected() { return this.last.state.body; }

  act(senses: Senses, dt: number): Commands {
    const d = this.design;
    const { plan, settings: { motors } } = this;
    const measured: RobotState = { body: senses.body, legs: senses.legs };
    const feet = senses.legs.map((_, leg) => footPose(d, measured, leg));

    const now = this.last;
    this.learn(feet, senses.touching);
    // A wheel that should be down but has found nothing yet: wait, and feel for the ground.
    const feeling = now.feet.map((f, leg) => f.planted && !senses.touching[leg]);

    // Body and wheels wait for each other: the further anything is from its place, the slower the plan goes on.
    const behind = Math.max(
      Math.hypot(now.state.body.p[0] - senses.body.p[0], now.state.body.p[1] - senses.body.p[1]),
      Math.abs(wrap(now.state.body.yaw - senses.body.yaw)) * TURN_ARM,
      ...now.feet.map((f, leg) => (feeling[leg] ? 0 : Math.hypot(f.point[0] - feet[leg].point[0], f.point[1] - feet[leg].point[1], f.planted ? 0 : f.point[2] - feet[leg].point[2]))),
    );
    const steered = Math.max(...now.feet.map((f, leg) => (f.planted ? Math.abs(wrap(2 * (f.heading - feet[leg].heading)) / 2) * STEER_ARM : 0)));
    const ease = Math.max(0, Math.min(1, (WAIT_AT - Math.max(behind, steered)) / (WAIT_AT - SLOW_AT)));
    const goal = this.paused || feeling.some(Boolean) ? 0 : this.limitAt(this.s) * ease;
    const change = this.settings.acceleration * dt;
    // Slowing for an error is as abrupt as it needs to be; the rest is gentle.
    this.speed = goal < this.speed && (feeling.some(Boolean) || ease < 1) ? Math.max(goal, this.speed - 4 * change) : Math.max(this.speed - change, Math.min(this.speed + change, goal));
    this.s = Math.min(plan.length, this.s + this.speed * dt);
    this.doing = this.finished ? 'Arrived' : this.paused ? 'Paused' : feeling.some(Boolean) ? 'Feeling for the step'
      : behind > SLOW_AT ? 'Recovering' : plan.stepping.some(([a, b]) => this.s >= a && this.s <= b) ? 'Stepping' : 'Rolling';

    const next = this.target(this.s);
    this.last = next;
    // The movement to ask for is the one that will be due once the motors respond.
    const soon = this.target(Math.min(plan.length, this.s + this.speed * LEAD));
    const after = this.target(Math.min(plan.length, this.s + this.speed * (LEAD + dt)));

    // Where everything should be a moment from now: moving as the plan does, and closing any error.
    const fix = (error: number[], gain = GAIN, fastest = FASTEST_FIX) => {
      const size = Math.hypot(...error);
      const rate = Math.min(gain, size > 0 ? fastest / size : 0);
      return error.map((e) => e * rate * dt);
    };
    const toward = (from: Vec3, due: Vec3, [a, b]: [Vec3, Vec3], air = false): Vec3 => {
      const correction = fix([0, 1, 2].map((i) => due[i] - from[i]), ...(air ? [AIR_GAIN, FASTEST_AIR_FIX] : []));
      return [0, 1, 2].map((i) => from[i] + (b[i] - a[i]) + correction[i]) as Vec3;
    };
    const turnError = wrap(now.state.body.yaw - senses.body.yaw);
    const body: BodyPose = {
      p: toward(senses.body.p, now.state.body.p, [soon.state.body.p, after.state.body.p]),
      yaw: senses.body.yaw + (after.state.body.yaw - soon.state.body.yaw) + Math.max(-1, Math.min(1, turnError * GAIN)) * dt,
      pitch: 0, roll: 0,
    };
    return next.feet.map((f, leg): LegCommand => {
      const at = feet[leg];
      let point = toward(at.point, now.feet[leg].point, [soon.feet[leg].point, after.feet[leg].point], !f.planted);
      // Turn the wheel at the planned rate, and towards where it should be pointing now.
      const planned = now.feet[leg].heading;
      let wrong = wrap(2 * (planned - at.heading)) / 2;
      let drive = 0;
      if (senses.touching[leg] && f.planted) {
        // A wheel can only go where it points. If it is out of place, steer towards where it needs to go.
        const going = [0, 1].map((i) => (f.point[i] - now.feet[leg].point[i]) / dt);
        const [vx, vy] = [0, 1].map((i) => going[i] + fix([0, 1].map((k) => now.feet[leg].point[k] - at.point[k]))[i] / dt);
        const trust = Math.min(1, Math.hypot(vx, vy) / CRAWL);
        wrong += (wrap(2 * (Math.atan2(vy, vx) - planned)) / 2) * trust;
        drive = ((point[0] - at.point[0]) * Math.cos(at.heading) + (point[1] - at.point[1]) * Math.sin(at.heading)) / dt;
        point = [at.point[0] + drive * Math.cos(at.heading) * dt, at.point[1] + drive * Math.sin(at.heading) * dt, at.point[2]];
      } else if (f.planted) {
        point = [point[0], point[1], at.point[2] - FEEL_SPEED * dt];
      }
      const heading = at.heading + (after.feet[leg].heading - soon.feet[leg].heading) + Math.max(-1, Math.min(1, wrong)) * STEER_GAIN * dt;
      const { joints } = reachWithin(d, body, leg, { point, heading }, senses.legs[leg], Infinity);
      const rate = (name: 'yaw' | 'elbow' | 'slide' | 'steer') => Math.max(-motors[name], Math.min(motors[name], (joints[name] - senses.legs[leg][name]) / dt));
      return {
        yaw: rate('yaw'), elbow: rate('elbow'), slide: rate('slide'), steer: rate('steer'),
        drive: Math.max(-motors.drive, Math.min(motors.drive, drive)), load: f.planted,
      };
    });
  }

  /** The plan at s, with heights corrected by what the wheels have found. */
  private target(s: number): PlanPose {
    const pose = planAt(this.plan, s);
    const raised = pose.feet.map((f) => this.error(f.from) + (this.error(f.to) - this.error(f.from)) * f.done);
    const [x, y, z] = pose.state.body.p;
    return {
      ...pose,
      state: { ...pose.state, body: { ...pose.state.body, p: [x, y, z + raised.reduce((a, b) => a + b) / raised.length] } },
      feet: pose.feet.map((f, leg) => ({ ...f, point: [f.point[0], f.point[1], f.point[2] + raised[leg]] })),
    };
  }

  /** How much higher a surface is than it looked. For steps not yet felt, the nearest felt ones tell how far off each rise is. */
  private error(id: SurfaceId): number {
    const known = this.learned.get(id);
    if (known !== undefined) return known;
    if (id >= BOX) return 0;
    const felt = [...this.learned].filter(([k]) => k < BOX).sort(([a], [b]) => Math.abs(a - id) - Math.abs(b - id));
    if (!felt.length) return 0;
    const [k, off] = felt[0];
    const other = felt.find(([j]) => j !== k);
    return other ? off + ((off - other[1]) / (k - other[0])) * (id - k) : off;
  }

  /** Note how far from its planned height each wheel found what it stands on. */
  private learn(feet: FootPose[], touching: boolean[]) {
    planAt(this.plan, this.s).feet.forEach((f, leg) => {
      if (touching[leg] && f.planted) this.learned.set(f.to, feet[leg].point[2] - f.point[2]);
    });
  }

  /** Fastest the plan allows at s, slowing in time for what is ahead. */
  private limitAt(s: number): number {
    const { poses } = this.plan;
    let [lo, hi] = [0, poses.length - 1];
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (poses[mid].s <= s) lo = mid;
      else hi = mid;
    }
    const f = poses[hi].s > poses[lo].s ? (s - poses[lo].s) / (poses[hi].s - poses[lo].s) : 0;
    return Math.max(0.01, this.fastest[lo] + (this.fastest[hi] - this.fastest[lo]) * Math.max(0, Math.min(1, f)));
  }
}

/** The fastest the robot can go at each pose of a plan without any joint exceeding its speed, braking gently in time. */
export function speedLimits({ poses }: Plan, d: RobotDesign, { speed, acceleration, motors }: DriveSettings): number[] {
  /** Leaves the motors the rest to correct errors with. */
  const SHARE = 0.5;
  const limits = poses.map(() => speed);
  for (let i = 1; i < poses.length; i++) {
    const ds = poses[i].s - poses[i - 1].s;
    poses[i].state.legs.forEach((j, leg) => {
      const was = poses[i - 1].state.legs[leg];
      for (const name of [...legJoints(d), 'steer'] as const) {
        const change = Math.abs(j[name] - was[name]);
        const most = motors[name as 'yaw'] * SHARE;
        const v = change > 1e-9 ? (most * ds) / change : Infinity;
        for (const k of [i - 1, i]) limits[k] = Math.min(limits[k], Math.max(v, 0.02));
      }
    });
  }
  if (limits.length) limits[limits.length - 1] = 0;
  for (let i = limits.length - 2; i >= 0; i--) {
    limits[i] = Math.min(limits[i], Math.sqrt(limits[i + 1] ** 2 + 2 * acceleration * (poses[i + 1].s - poses[i].s)));
  }
  return limits;
}
