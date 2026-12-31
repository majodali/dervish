/**
 * Drives the robot: many times a second it compares what it senses with its plan and sets every motor's speed.
 *
 * The boundary is deliberately narrow: a driver turns `Senses` into `Commands`, and nothing else in the program
 * knows how it decides. So this rule-based one, which follows a plan made from a `Course`, can later be replaced
 * by a trained one, and the `Course` by whatever a vision system makes out.
 */
import { Balancer, footing } from './balancer';
import type { RobotDesign } from './design';
import { bodyRot, footPose, reachWithin, type BodyPose, type FootPose, type LegJoints, type RobotState } from './kinematics';
import { wrap, type Vec3 } from './math';
import type { DriveSettings } from './motors';
import { BOX, planAt, type Plan, type PlanPose, type SurfaceId } from './plan';

/** What the robot can sense about itself. */
export interface Senses {
  body: BodyPose;
  legs: LegJoints[];
  /** Whether each wheel is pressing on something. */
  touching: boolean[];
  /** The body's speed along its path's directions: x, y (m/s) and turning (rad/s). */
  velocity: Vec3;
  /** How fast it is tipping, about the world's x and y, rad/s. */
  tipping: [number, number];
  /** How hard each leg's yaw and elbow motors are working, N m, as their controllers know from their current. */
  effort?: [number, number][];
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
  /** The torque (N m), or force for the slide (N), each motor is expected to need. */
  effort: { yaw: number; elbow: number; slide: number; drive: number };
}
export type Commands = LegCommand[];

export interface Driver {
  act(senses: Senses, dt: number): Commands;
}

/** How quickly errors are put right, per second, and the fastest it tries to. */
const GAIN = 6;
const FASTEST_FIX = 0.3;
/** The same for a wheel in the air, which has nothing to drag and further to go. */
const AIR_GAIN = 16;
const FASTEST_AIR_FIX = 1;
const STEER_GAIN = 15;
/** The same for the body's place over two standing wheels. */
const BODY_GAIN = 5;
/** How long, in seconds, it goes on as planned on two wheels while a third that is due on the ground hasn't found it. */
const PATIENCE = 0.15;
/** How long, in seconds, a wheel that has landed may lose touch, as when it bounces, before the plan waits for the robot to settle back onto it. */
const BOUNCE = 0.03;
/** How far off the ground, in metres, it has to be. Wheels often go light for a moment without leaving it, and stopping for that upsets the balance. */
const LIFTED = 0.003;
/** How much harder a standing leg pushes, N, for each m/s that its side of the robot sinks. Without it the robot rocks on its wheels. */
const STEADY = 1500;
/** Errors, in metres, at which it begins to slow down, and at which it waits. */
const SLOW_AT = 0.012;
const WAIT_AT = 0.045;
/** How fast a leg feels for ground that is lower than expected. */
const FEEL_SPEED = 0.12;
/** Turning the body by a radian counts as this many metres of error. */
const TURN_ARM = 0.25;
/** Furthest, in radians, that a wheel turns from its planned heading to get back to its place while the robot balances on it. */
const ASIDE = 0.35;
/** A wheel due to lift within this many seconds is no longer one to settle onto, or to wait for while it turns. */
const STAYS = 0.4;
/** Motors take about this long to respond, seconds, so commands look this far ahead. */
const LEAD = 0.022;
/** A standing wheel pointing a radian off counts as this many metres of error: it would drag. */
const STEER_ARM = 0.06;
/** Below this speed a wheel's planned heading is a better guide than its direction of travel. */
const CRAWL = 0.04;

/** The two wheels the robot must balance on, or null if it isn't on two. */
function pairOf({ feet }: PlanPose, touching: boolean[]): [number, number] | null {
  const down = feet.flatMap((f, leg) => (f.planted && touching[leg] ? [leg] : []));
  return down.length === 2 ? [down[0], down[1]] : null;
}

export class PlanDriver implements Driver {
  /** Distance along the plan. */
  s = 0;
  speed = 0;
  /** What it is doing, in plain words. */
  doing = 'Ready';
  paused = false;
  /** How much harder a standing leg pushes, N, for each m/s that its side of the robot sinks (see STEADY). */
  steady = STEADY;
  /** Time constant, s, of a smoothing of the sensed tipping rate, as a gyro's would be filtered; none if 0. Flexing arms
   *  make the body ring, and pushing back on every ring rocks it more. */
  smoothing = 0;
  private gyro: [number, number] = [0, 0];
  /** How far the surfaces it has stood on are above where they were seen to be. */
  readonly learned = new Map<SurfaceId, number>();
  private last: PlanPose;

  private readonly balancer = new Balancer();
  /** Whether each wheel has found the ground since it last came down. One that then goes light is about to lift. */
  private readonly landed: boolean[] = [];
  /** How long it has been feeling for the ground, seconds. */
  private felt = 0;
  /** How long a wheel that landed, and should stay down, has been lifted off the ground, seconds. */
  private hung = 0;

  /** `balances`: whether the robot has weight, so that it can topple. */
  constructor(private readonly design: RobotDesign, private readonly settings: DriveSettings, readonly plan: Plan, private readonly balances = false) {
    this.last = this.target(0);
  }

  get finished() { return this.s >= this.plan.length - 1e-4; }

  /** Where the body should be now. */
  get expected() { return this.last.state.body; }

  act(real: Senses, dt: number): Commands {
    const d = this.design;
    if (this.smoothing > 0) {
      const a = Math.min(1, dt / this.smoothing);
      this.gyro = [0, 1].map((i) => this.gyro[i] + a * (real.tipping[i] - this.gyro[i])) as [number, number];
      real = { ...real, tipping: this.gyro };
    }
    const { senses, tilt } = this.levelled(real);
    const { plan, settings: { motors } } = this;
    const measured: RobotState = { body: senses.body, legs: senses.legs };
    const feet = senses.legs.map((_, leg) => footPose(d, measured, leg));

    const now = this.last;
    this.learn(real.legs.map((_, leg) => footPose(d, { body: real.body, legs: real.legs }, leg)), senses.touching);
    // A wheel that should be down but has found nothing yet: wait, and feel for the ground.
    now.feet.forEach((f, leg) => { this.landed[leg] = f.planted && (this.landed[leg] || senses.touching[leg]); });
    const feeling = now.feet.map((f, leg) => f.planted && !this.landed[leg]);

    // Body and wheels wait for each other: the further anything is from its place, the slower the plan goes on.
    const behind = Math.max(
      Math.hypot(now.state.body.p[0] - senses.body.p[0], now.state.body.p[1] - senses.body.p[1]),
      Math.abs(wrap(now.state.body.yaw - senses.body.yaw)) * TURN_ARM,
      ...now.feet.map((f, leg) => (feeling[leg] ? 0 : Math.hypot(f.point[0] - feet[leg].point[0], f.point[1] - feet[leg].point[1], f.planted ? 0 : f.point[2] - feet[leg].point[2]))),
    );
    // A wheel about to lift hardly presses, so it drags little. Slowing for it would spoil the balance on the other two, which
    // the robot is about to need and which depends on moving as planned.
    const ahead = this.target(Math.min(plan.length, this.s + this.limitAt(this.s) * STAYS)).feet;
    const steered = Math.max(...now.feet.map((f, leg) => (f.planted && ahead[leg].planted ? Math.abs(wrap(2 * (f.heading - feet[leg].heading)) / 2) * STEER_ARM : 0)));
    // On two wheels it can't wait: its balance depends on moving as planned.
    const pair = this.balances ? pairOf(now, senses.touching) : null;
    const ease = pair ? 1 : Math.max(0, Math.min(1, (WAIT_AT - Math.max(behind, steered)) / (WAIT_AT - SLOW_AT)));
    this.felt = feeling.some(Boolean) ? this.felt + dt : 0;
    // A third wheel that has landed but lost touch is waiting for the robot to settle onto it. The plan counts on it, so it
    // must not go on: it would carry the body towards that wheel, which tips the robot the other way.
    const soonest = this.target(Math.min(plan.length, this.s + this.speed * STAYS)).feet;
    const hanging = pair ? now.feet.findIndex((f, leg) => f.planted && soonest[leg].planted && this.landed[leg] && !pair.includes(leg)) : -1;
    // Its height above its place, compared with the standing wheels', with the body as tilted as it is.
    const above = (leg: number) => footPose(d, { body: real.body, legs: real.legs }, leg).point[2] - now.feet[leg].point[2];
    const lifted = pair && hanging >= 0 ? above(hanging) - (above(pair[0]) + above(pair[1])) / 2 : 0;
    this.hung = lifted > LIFTED ? this.hung + dt : 0;
    const waiting = this.felt > (pair ? PATIENCE : 0) || this.hung > BOUNCE;
    const goal = this.paused || waiting ? 0 : this.limitAt(this.s) * ease;
    const change = this.settings.acceleration * dt;
    // Slowing for an error is as abrupt as it needs to be; the rest is gentle.
    this.speed = goal < this.speed && (waiting || ease < 1) ? Math.max(goal, this.speed - 4 * change) : Math.max(this.speed - change, Math.min(this.speed + change, goal));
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
    const p = toward(senses.body.p, now.state.body.p, [soon.state.body.p, after.state.body.p]);
    /** Extra speed each standing wheel rolls at to keep the robot up. */
    const catching = new Map<number, number>();
    /** What is left of each standing wheel's own correction, once balancing has had its way. */
    const fixing = new Map<number, number>();
    /** How far the line between the standing wheels has been moved from where it was planned. */
    let moved = [0, 0];
    if (pair) {
      const standing = pair;
      const stance = (state: RobotState, at: FootPose[]) => footing(d, state, standing.map((leg) => at[leg].point), standing.map((leg) => at[leg].heading));
      const under = stance(measured, feet);
      const { n, shares, leverage } = under;
      // The plan leans into its own acceleration, which goes with the square of the speed.
      const due = stance(now.state, now.feet).off * Math.min(1.5, this.speed / this.limitAt(this.s)) ** 2;
      const size = leverage[0] ** 2 + leverage[1] ** 2 + 1e-4;
      const ways = standing.map((leg) => [Math.cos(feet[leg].heading), Math.sin(feet[leg].heading)]);
      /** How far each wheel is short of its place, along the way it rolls. */
      const short = standing.map((leg, k) => [0, 1].reduce((sum, i) => sum + ways[k][i] * (now.feet[leg].point[i] - feet[leg].point[i]), 0));
      const astray = standing.reduce((sum, leg, k) => sum + shares[k] * [0, 1].reduce((t, i) => t + n[i] * (feet[leg].point[i] - now.feet[leg].point[i]), 0), 0);
      moved = n.map((v) => v * astray);
      const rolled = leverage[0] * short[0] + leverage[1] * short[1];
      const [wx, wy] = real.tipping;
      const side = hanging < 0 ? 0 : Math.sign([0, 1].reduce((sum, i) => sum + n[i] * (feet[hanging].point[i] - feet[standing[0]].point[i]), 0));
      const speed = this.balancer.act(under, side ? 0 : due, tilt, [wy, -wx], astray, dt, side);
      standing.forEach((leg, k) => {
        catching.set(leg, (speed * leverage[k]) / size);
        fixing.set(leg, short[k] - (rolled * leverage[k]) / size);
      });
      // The body goes with the line, keeping its planned place over it.
      const lag = fix([0, 1].map((i) => now.state.body.p[i] + n[i] * astray - senses.body.p[i]), BODY_GAIN, FASTEST_AIR_FIX);
      for (const i of [0, 1]) p[i] = senses.body.p[i] + (after.state.body.p[i] - soon.state.body.p[i]) + lag[i] + n[i] * speed * dt;
    } else this.balancer.rest();
    const body: BodyPose = {
      p,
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
        if (catching.has(leg)) {
          const [c, t] = [Math.cos(at.heading), Math.sin(at.heading)];
          const planned = (after.feet[leg].point[0] - soon.feet[leg].point[0]) * c + (after.feet[leg].point[1] - soon.feet[leg].point[1]) * t;
          drive = planned / dt + catching.get(leg)! + fix([fixing.get(leg)!])[0] / dt;
          // Out of place sideways, it turns a little as it rolls. Which way depends on which way balancing has it rolling,
          // and it must go on pointing mostly across the line between the wheels. Being moved to keep the robot up doesn't count.
          const aside = [-Math.sin(now.feet[leg].heading), Math.cos(now.feet[leg].heading)];
          const out = [0, 1].reduce((sum, i) => sum + aside[i] * (now.feet[leg].point[i] + moved[i] - at.point[i]), 0);
          const rolling = drive * Math.sign(Math.cos(at.heading - now.feet[leg].heading) || 1);
          wrong += Math.max(-ASIDE, Math.min(ASIDE, (fix([out])[0] / dt) * rolling / (rolling ** 2 + CRAWL ** 2)));
        } else {
          drive = ((point[0] - at.point[0]) * Math.cos(at.heading) + (point[1] - at.point[1]) * Math.sin(at.heading)) / dt;
          // A wheel can only go where it points. If it is out of place, steer towards where it needs to go.
          const [vx, vy] = [0, 1].map((i) => (f.point[i] - now.feet[leg].point[i] + fix([0, 1].map((k) => now.feet[leg].point[k] - at.point[k]))[i]) / dt);
          const trust = Math.min(1, Math.hypot(vx, vy) / CRAWL);
          wrong += (wrap(2 * (Math.atan2(vy, vx) - planned)) / 2) * trust;
        }
        // Pressing down on three points keeps the body level.
        const up = this.balances ? point[2] : at.point[2];
        point = [at.point[0] + drive * Math.cos(at.heading) * dt, at.point[1] + drive * Math.sin(at.heading) * dt, up];
      } else if (senses.touching[leg] && !f.planted) {
        // It has met the ground early: don't push on.
        point = [point[0], point[1], Math.max(point[2], at.point[2])];
      } else if (feeling[leg]) {
        // Only until it first touches: going on reaching for ground it has found would push the robot over.
        point = [point[0], point[1], at.point[2] - FEEL_SPEED * dt];
      }
      const heading = at.heading + (after.feet[leg].heading - soon.feet[leg].heading) + Math.max(-1, Math.min(1, wrong)) * STEER_GAIN * dt;
      const { joints } = reachWithin(d, body, leg, { point, heading }, senses.legs[leg], Infinity);
      const rate = (name: 'yaw' | 'elbow' | 'slide' | 'steer') => Math.max(-motors[name], Math.min(motors[name], (joints[name] - senses.legs[leg][name]) / dt));
      return {
        yaw: rate('yaw'), elbow: rate('elbow'), slide: rate('slide'), steer: rate('steer'),
        drive: Math.max(-motors.drive, Math.min(motors.drive, drive)), load: f.planted,
        effort: this.effortOf(leg, now, real, at),
      };
    });
  }

  /** What the plan says each motor needs, and for a standing leg's shin a push against any rocking. */
  private effortOf(leg: number, { feet, loads }: PlanPose, { body, tipping: [wx, wy], touching }: Senses, at: FootPose): LegCommand['effort'] {
    const { yaw, elbow, slide, drive } = loads[leg] ?? { yaw: 0, elbow: 0, slide: 0, drive: 0 };
    const rising = wx * (at.point[1] - body.p[1]) - wy * (at.point[0] - body.p[0]);
    const steady = this.balances && feet[leg].planted && touching[leg] ? -this.steady * rising : 0;
    return { yaw, elbow, slide: slide + steady, drive };
  }

  /**
   * What the robot would sense with its body level, standing on the same spot. Its legs are driven as if it were, since
   * the plan is for a level body; whatever the tilt does to the wheels' heights is then an error for the shins to correct.
   */
  private levelled(senses: Senses): { senses: Senses; tilt: [number, number] } {
    const { body, legs, touching } = senses;
    if (!this.balances) return { senses, tilt: [0, 0] };
    const flat: BodyPose = { ...body, pitch: 0, roll: 0 };
    const on = legs.flatMap((_, leg) => (touching[leg] ? [leg] : []));
    const moved = [0, 0, 0];
    for (const leg of on) {
      const [is, would] = [body, flat].map((b) => footPose(this.design, { body: b, legs }, leg).point);
      is.forEach((v, i) => { moved[i] += (v - would[i]) / on.length; });
    }
    const [x, y] = bodyRot(body)[2];
    return { senses: { ...senses, body: { ...flat, p: body.p.map((v, i) => v + moved[i]) as Vec3 } }, tilt: [x, y] };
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
    const { poses, speeds } = this.plan;
    let [lo, hi] = [0, poses.length - 1];
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (poses[mid].s <= s) lo = mid;
      else hi = mid;
    }
    const f = poses[hi].s > poses[lo].s ? (s - poses[lo].s) / (poses[hi].s - poses[lo].s) : 0;
    return Math.max(0.01, speeds[lo] + (speeds[hi] - speeds[lo]) * Math.max(0, Math.min(1, f)));
  }
}
