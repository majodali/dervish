/**
 * What a real robot would sense, rather than what the simulation knows. A driver reads these through the same `Senses`.
 *
 * The simulation knows exactly where the robot is, how it leans and how fast it tips, the moment it happens. A real
 * robot works these out from joint encoders, a gyro and accelerometer, the current in its shin motors, and cameras, each
 * with noise, offsets and delay. Position is the hardest: wheels and legs tell how far it has gone (odometry), which
 * drifts as wheels slip, and cameras that see the stairs pull it back now and then, late and not exactly.
 *
 * This models the errors rather than the estimator itself: what each sense gets wrong, and by about how much, after
 * the usual filtering. `ERRORLESS` gives back exactly what the simulation knows.
 */
import type { Senses } from './driver';
import type { BodyPose } from './kinematics';
import { wrap, type Vec3 } from './math';
import { STRENGTH } from './motors';

export interface Sensing {
  /** Seconds from sensing to acting, counted in whole control steps: reading sensors, working out, sending commands. Joints are
   *  not delayed: each motor's own controller holds its joint from its encoder, a thousand or more times a second. */
  delay: number;
  /** Gyro, rad/s: random noise on each reading, and a fixed offset left after calibration, different for each axis. */
  gyroNoise: number;
  gyroBias: number;
  /** Lean (pitch and roll), rad: a slowly wandering error, as from a filter that trusts the accelerometer, which feels the robot's own accelerations as tilt. */
  tiltError: number;
  /** Joint encoders: noise in radians, and in metres for the shin. */
  encoderNoise: number;
  slideNoise: number;
  /** Motor current: error in torque, as a share of the motor's strength. */
  currentNoise: number;
  /** Body speed, m/s, as worked out from wheels and legs. */
  speedNoise: number;
  /** Odometry: how far off the position estimate wanders, metres for each metre travelled, and radians of heading for each radian turned. */
  drift: number;
  turnDrift: number;
  /** Cameras: how often a fix arrives (Hz; 0 for none), how late (s), how wrong (m, rad), and how far each fix pulls the estimate towards it. */
  fixRate: number;
  fixDelay: number;
  fixNoise: number;
  fixTurnNoise: number;
  fixWeight: number;
  /** Shin motor current: force, N, at which a wheel counts as touching. Below it, it reads as in the air. */
  touchAt: number;
  /** Stairs as seen, m: how far off the top of the flight is seen, along and up. Shared out over the steps as errors in rise and run. The plan is made from what is seen. */
  stairs: number;
}

export const ERRORLESS: Sensing = {
  delay: 0, gyroNoise: 0, gyroBias: 0, tiltError: 0, encoderNoise: 0, slideNoise: 0, currentNoise: 0, speedNoise: 0, drift: 0, turnDrift: 0,
  fixRate: 0, fixDelay: 0, fixNoise: 0, fixTurnNoise: 0, fixWeight: 0, touchAt: 0, stairs: 0,
};

/**
 * Plausible for parts that are cheap and easy to get, after ordinary filtering. Each a rough figure, to be replaced by measurements:
 * - delay: about 8 ms, one control step at 120 Hz, for a CAN bus and a small computer.
 * - gyro: a MEMS IMU such as the BMI088 has about 0.014 °/s per √Hz of noise and keeps about 0.1 °/s of offset after calibration.
 * - lean: about 0.5° while moving.
 * - encoders: 14-bit magnetic, about 0.02°; the shin's on a 20 mm pinion.
 * - odometry: 2% of distance, as wheels slip and treads deflect; 2% of turning.
 * - cameras: a depth camera locating the stairs 10 times a second, 50 ms late, to 5 mm and 0.5°.
 * - contact: the shin's motor current tells a wheel is down once it carries about 10 N.
 * - stairs: the top of the flight seen to 5 mm.
 */
export const REALISTIC: Sensing = {
  delay: 1 / 120, gyroNoise: 0.003, gyroBias: 0.002, tiltError: 0.009, encoderNoise: 0.0004, slideNoise: 0.00001, currentNoise: 0.02, speedNoise: 0.02,
  drift: 0.02, turnDrift: 0.02, fixRate: 10, fixDelay: 0.05, fixNoise: 0.005, fixTurnNoise: 0.009, fixWeight: 0.3, touchAt: 10, stairs: 0.005,
};

/** Better parts and more work: control at 240 Hz (run drives at RATE=240), lean known to 0.1°, cameras 30 times a second, 30 ms late, to 3 mm. */
export const GOOD: Sensing = { ...REALISTIC, delay: 1 / 240, tiltError: 0.0017, fixRate: 30, fixDelay: 0.03, fixNoise: 0.003, fixTurnNoise: 0.005 };

/** `real` (or empty) for REALISTIC, `good` for GOOD, `none` for ERRORLESS, then any changes, as in `real,delay:0.02,drift:0.05`. Every figure is multiplied by `x2`, `x0.5` and so on. */
export function parseSensing(text?: string): Sensing | undefined {
  if (text === undefined || text === '' || text === 'perfect') return undefined;
  const parts = text.split(',').filter(Boolean);
  let s: Sensing = { ...(parts[0] === 'none' ? ERRORLESS : parts[0] === 'good' ? GOOD : REALISTIC) };
  for (const part of parts) {
    if (part === 'real' || part === 'none' || part === 'good') continue;
    if (/^x[0-9.]+$/.test(part)) {
      const f = Number(part.slice(1));
      const scaled: Record<string, number> = {};
      for (const [k, v] of Object.entries(s)) scaled[k] = ['fixRate', 'fixWeight'].includes(k) ? v : v * f;
      s = scaled as unknown as Sensing;
      continue;
    }
    const [key, value] = part.split(':');
    if (!(key in s) || value === undefined || !Number.isFinite(Number(value))) throw new Error(`Unknown sensing setting: ${part}`);
    (s as unknown as Record<string, number>)[key] = Number(value);
  }
  return s;
}

/** Random numbers, repeatable from a seed. */
function generator(seed: number) {
  let a = seed >>> 0;
  const uniform = () => {
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  const normal = () => Math.sqrt(-2 * Math.log(1 - uniform())) * Math.cos(2 * Math.PI * uniform());
  return { uniform, normal };
}

/** How quickly the slow errors (lean, which way odometry drifts) change, seconds. */
const WANDER = 2;

/** What the robot knows, and what it ought to be, a moment ago. */
interface Truth { senses: Senses; pressing?: number[]; at: number }

export class Sensors {
  private readonly random;
  private readonly bias: [number, number, number];
  /** Position and heading estimate's error now: x, y, z (m) and yaw (rad). */
  readonly error: [number, number, number, number] = [0, 0, 0, 0];
  /** Which way odometry is drifting, slowly changing. */
  private readonly lean: [number, number] = [0, 0];
  private readonly heading: [number, number, number, number] = [0, 0, 0, 0];
  private readonly past: Truth[] = [];
  /** Errors in motor currents have their own numbers, so that drives by drivers that don't use them stay as they were. */
  private readonly current: ReturnType<typeof generator>;
  private readonly errors: { at: number; error: number[] }[] = [];
  private last?: Senses;
  private t = 0;
  private nextFix = 0;

  /** `late`: which senses arrive late, if not all; for finding which ones matter. */
  constructor(readonly sensing: Sensing, seed = 1, private readonly late?: ('body' | 'tipping' | 'touching' | 'velocity')[]) {
    this.random = generator(seed * 7919 + 13);
    this.current = generator(seed * 104729 + 7);
    const n = () => this.random.normal() * sensing.gyroBias;
    this.bias = [n(), n(), n()];
    const first = sensing.fixRate > 0 ? this.random.uniform() / sensing.fixRate : Infinity;
    this.nextFix = first;
    for (let i = 0; i < 4; i++) this.heading[i] = this.random.normal();
    this.lean[0] = this.random.normal();
    this.lean[1] = this.random.normal();
  }

  /** The stairs as the cameras see them. */
  seen<T extends { rise: number; run: number; risers: number }>(stairs: T): T {
    const e = this.sensing.stairs / Math.max(1, stairs.risers);
    return { ...stairs, rise: stairs.rise + e * this.random.normal(), run: stairs.run + e * this.random.normal() };
  }

  /** What the robot senses, given what the simulation knows and how hard each wheel presses (N). `dt`: seconds since the last reading. */
  read(truth: Senses, dt: number, pressing?: number[]): Senses {
    const s = this.sensing;
    const { normal } = this.random;
    this.t += dt;
    this.past.push({ senses: truth, pressing, at: this.t });
    // Odometry drifts with distance and turning, in a direction that changes slowly.
    const moved = this.last ? Math.hypot(truth.body.p[0] - this.last.body.p[0], truth.body.p[1] - this.last.body.p[1], truth.body.p[2] - this.last.body.p[2]) : 0;
    const turned = this.last ? Math.abs(wrap(truth.body.yaw - this.last.body.yaw)) : 0;
    const keep = Math.exp(-dt / WANDER);
    const stir = Math.sqrt(1 - keep * keep);
    for (let i = 0; i < 4; i++) this.heading[i] = keep * this.heading[i] + stir * normal();
    for (let i = 0; i < 2; i++) this.lean[i] = keep * this.lean[i] + stir * normal();
    for (let i = 0; i < 3; i++) this.error[i] += s.drift * moved * this.heading[i];
    this.error[3] += s.turnDrift * turned * this.heading[3];
    this.errors.push({ at: this.t, error: [...this.error] });
    // A camera fix: where the robot was a little while ago, give or take. The estimate moves towards it by as much as
    // the fix was off then, which corrects drift but not what has drifted since.
    while (this.t >= this.nextFix) {
      const then = this.nextFix - s.fixDelay;
      const old = [...this.errors].reverse().find((e) => e.at <= then)?.error ?? this.errors[0].error;
      const noise = [s.fixNoise * normal(), s.fixNoise * normal(), s.fixNoise * normal(), s.fixTurnNoise * normal()];
      for (let i = 0; i < 4; i++) this.error[i] -= s.fixWeight * (old[i] - noise[i]);
      this.nextFix += 1 / s.fixRate;
    }
    this.last = truth;
    // Senses arrive late.
    const due = this.t - s.delay + 1e-9;
    while (this.past.length > 1 && this.past[1].at <= due) this.past.shift();
    while (this.errors.length > 1 && this.errors[0].at < this.t - s.fixDelay - 1) this.errors.shift();
    const old = this.past[0], newest = this.past[this.past.length - 1];
    const lateOr = <K extends 'body' | 'tipping' | 'touching' | 'velocity'>(k: K): Senses[K] => (!this.late || this.late.includes(k) ? old.senses[k] : newest.senses[k]);
    const late: Senses = { ...newest.senses, body: lateOr('body'), tipping: lateOr('tipping'), touching: lateOr('touching'), velocity: lateOr('velocity') };
    const pressed = !this.late || this.late.includes('touching') ? old.pressing : newest.pressing;
    // An estimator knows how late it is, and carries the reading forward by the speeds it measured then, as a real one
    // would with its gyro and wheels. What it can't foresee, such as a knock, is still late.
    const ahead = !this.late || this.late.includes('body') ? this.t - old.at : 0;
    const [vx, vy, turning] = late.velocity;
    const [wx, wy] = late.tipping;
    const c = Math.cos(late.body.yaw), sn = Math.sin(late.body.yaw);
    const body: BodyPose = {
      p: late.body.p.map((v, i) => v + this.error[i] + (i === 0 ? vx : i === 1 ? vy : 0) * ahead) as Vec3,
      yaw: late.body.yaw + this.error[3] + turning * ahead,
      // Tipping is about the world's x and y; pitch and roll are about the body's own.
      pitch: late.body.pitch + s.tiltError * this.lean[0] + (c * wy - sn * wx) * ahead,
      roll: late.body.roll + s.tiltError * this.lean[1] + (c * wx + sn * wy) * ahead,
    };
    return {
      body,
      legs: truth.legs.map((j) => ({
        ...j,
        yaw: j.yaw + s.encoderNoise * normal(),
        elbow: j.elbow + s.encoderNoise * normal(),
        steer: j.steer + s.encoderNoise * normal(),
        slide: j.slide + s.slideNoise * normal(),
      })),
      ...(truth.effort && { effort: truth.effort.map(([yaw, elbow]): [number, number] => [
        yaw + s.currentNoise * STRENGTH.yaw * this.current.normal(), elbow + s.currentNoise * STRENGTH.elbow * this.current.normal()]) }),
      touching: pressed && s.touchAt > 0 ? late.touching.map((t, k) => t && pressed[k] >= s.touchAt) : [...late.touching],
      velocity: [
        late.velocity[0] + s.speedNoise * normal(), late.velocity[1] + s.speedNoise * normal(),
        late.velocity[2] + this.bias[2] + s.gyroNoise * normal(),
      ],
      tipping: [late.tipping[0] + this.bias[0] + s.gyroNoise * normal(), late.tipping[1] + this.bias[1] + s.gyroNoise * normal()],
    };
  }
}
