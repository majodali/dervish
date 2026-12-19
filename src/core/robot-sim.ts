/**
 * A stand-in for the real robot, to try drivers on. It obeys motor commands; it doesn't know the plan.
 *
 * Geometry only: no weight or momentum. The body goes where the standing wheels carry it, motors take a moment
 * to respond and have top speeds, wheels land on whatever is really there, and the robot can be pushed.
 */
import { makeCourse, type Course } from './course';
import type { RobotDesign } from './design';
import type { Commands, Senses } from './driver';
import { footPose, reachWithin, type LegJoints, type RobotState } from './kinematics';
import type { Vec3 } from './math';
import type { MotorLimits } from './motors';
import type { World } from './validate';

/** Time motors take to get most of the way to a new speed, seconds. */
const RESPONSE = 0.03;
const NAMES = ['yaw', 'elbow', 'slide', 'steer'] as const;

export class RobotSim {
  readonly world: World;
  touching: boolean[];
  velocity: Vec3 = [0, 0, 0];
  /** Fastest any standing wheel is being dragged against the ground, m/s. */
  slip = 0;
  private rates: { yaw: number; elbow: number; slide: number; steer: number; drive: number }[];

  constructor(private readonly design: RobotDesign, real: Pick<Course, 'stairs' | 'boxes'>, public state: RobotState, private readonly motors: MotorLimits) {
    this.world = makeCourse(real);
    this.rates = state.legs.map(() => ({ yaw: 0, elbow: 0, slide: 0, steer: 0, drive: 0 }));
    this.touching = state.legs.map((_, leg) => this.gap(leg) < 1e-3);
  }

  senses(): Senses {
    return { body: this.state.body, legs: this.state.legs, touching: [...this.touching], velocity: this.velocity, tipping: [0, 0] };
  }

  /** Height of the ground under a wheel. */
  private ground(p: Vec3) { return this.world.heightAt!(p[0], p[1]); }
  private gap(leg: number) {
    const { point } = footPose(this.design, this.state, leg);
    return point[2] - this.ground(point);
  }

  step(commands: Commands, dt: number) {
    const d = this.design;
    const { body, legs } = this.state;
    const follow = 1 - Math.exp(-dt / RESPONSE);
    const within = (v: number, most: number) => Math.max(-most, Math.min(most, v));
    commands.forEach((c, leg) => {
      const r = this.rates[leg];
      for (const name of [...NAMES, 'drive'] as const) r[name] += (within(c[name], this.motors[name]) - r[name]) * follow;
    });
    const moved = legs.map((j, leg): LegJoints => {
      const next = { ...j };
      for (const name of NAMES) next[name] += this.rates[leg][name] * dt;
      for (const name of ['yaw', 'elbow', 'slide'] as const) next[name] = Math.max(d.limits[name][0], Math.min(d.limits[name][1], next[name]));
      return next;
    });

    // The standing wheels roll along their headings while their legs move. Find the body movement that fits best.
    const standing = legs.map((_, leg) => leg).filter((leg) => this.touching[leg] && commands[leg].load);
    const wheels = standing.map((leg) => {
      const [was, is] = [footPose(d, this.state, leg), footPose(d, { body, legs: moved }, leg)];
      const roll = this.rates[leg].drive * dt;
      return {
        // From the body to the wheel, and how far the body must move for this wheel to go just where it rolls.
        x: is.point[0] - body.p[0], y: is.point[1] - body.p[1],
        dx: roll * Math.cos(was.heading) - (is.point[0] - was.point[0]),
        dy: roll * Math.sin(was.heading) - (is.point[1] - was.point[1]),
      };
    });
    let [dx, dy, turn] = [0, 0, 0];
    const n = wheels.length;
    if (n) {
      const mean = (of: (w: (typeof wheels)[number]) => number) => wheels.reduce((sum, w) => sum + of(w), 0) / n;
      const [mx, my, mdx, mdy] = [mean((w) => w.x), mean((w) => w.y), mean((w) => w.dx), mean((w) => w.dy)];
      const spread = mean((w) => (w.x - mx) ** 2 + (w.y - my) ** 2);
      turn = spread > 1e-6 ? mean((w) => (w.x - mx) * (w.dy - mdy) - (w.y - my) * (w.dx - mdx)) / spread : 0;
      [dx, dy] = [mdx + turn * my, mdy - turn * mx];
    }
    this.slip = Math.max(0, ...wheels.map((w) => Math.hypot(dx - turn * w.y - w.dx, dy + turn * w.x - w.dy) / dt));
    const rise = n ? standing.reduce((sum, leg) => sum + moved[leg].slide - legs[leg].slide, 0) / n : 0;
    this.velocity = [dx / dt, dy / dt, turn / dt];
    this.state = {
      body: { ...body, p: [body.p[0] + dx, body.p[1] + dy, body.p[2] + rise], yaw: body.yaw + turn },
      legs: moved,
    };
    this.settle(commands.map((c) => c.load));
  }

  /** Wheels that carry weight press down onto the ground; no wheel goes through it. */
  private settle(load: boolean[]) {
    const [least, most] = this.design.limits.slide;
    const legs = this.state.legs.map((j, leg) => {
      const gap = this.gap(leg);
      const standing = this.touching[leg] && load[leg] && gap < 0.02;
      if (!standing && gap > 0) {
        this.touching[leg] = false;
        return j;
      }
      this.touching[leg] = true;
      return { ...j, slide: Math.max(least, Math.min(most, j.slide + gap)) };
    });
    this.state = { ...this.state, legs };
  }

  /** Shove the body. Standing wheels stay where they are, as far as their legs allow. */
  push([dx, dy, turn]: Vec3) {
    const d = this.design;
    const { body, legs } = this.state;
    const feet = legs.map((_, leg) => footPose(d, this.state, leg));
    // As far as every standing leg can stretch.
    for (let f = 1; f > 0.05; f -= 0.1) {
      const moved = { ...body, p: [body.p[0] + dx * f, body.p[1] + dy * f, body.p[2]] as Vec3, yaw: body.yaw + turn * f };
      const reached = legs.map((j, leg) => (this.touching[leg] ? reachWithin(d, moved, leg, feet[leg], j, Infinity) : { joints: j, miss: 0 }));
      if (reached.some((r) => r.miss > 1e-4)) continue;
      this.state = { body: moved, legs: reached.map((r) => r.joints) };
      return;
    }
  }
}
