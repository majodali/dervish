/**
 * Keeps the robot up on two wheels by rolling them under it, as a hand does with a broom.
 *
 * Shifting the hub instead hardly helps: the ground can only push through the line between the wheels, so the push that
 * moves the hub tips the robot back almost as much as its weight then helps. Moving the line has no such trouble, and the
 * wheels can do it because the pirouette has them rolling mostly across the line anyway.
 */
import { pointMasses, GRAVITY } from './dynamics';
import type { RobotDesign } from './design';
import type { RobotState } from './kinematics';
import type { Vec2 } from './gait';
import type { Vec3 } from './math';

/** Tilt (rad), its rate, distance of the line from where it was planned (m), its speed, the speed asked of it, and how fast that changes: amounts equally bad. */
const WORTH = [0.03, 0.2, 0.03, 0.4, 2];
const EFFORT = 4;
const DT = 1 / 120;
/** Seconds the line takes to move as asked. */
const LAG = 0.025;
/** When a third wheel is to take some weight: how far towards it the mass should at least be heading, metres. */
const TOWARDS = 0.008;
/** Seconds in which the line stops moving when there is no need for it. */
const EASE_OFF = 0.1;
/** Seconds over which the mass's speed is averaged. */
const SMOOTHING = 0.02;

type Gains = [number, number, number, number, number];
const known = new Map<string, Gains>();

/** Gains that bring everything back to zero at least cost. `spread` is inertia about the line / (mass * height): the length of a pendulum that tips as fast. */
export function gains(spread: number): Gains {
  const key = spread.toFixed(2);
  const had = known.get(key);
  if (had) return had;
  // Work them out for the rounded value, or they would depend on which drive asked first.
  spread = Number(key);
  const f = DT / LAG;
  const A = [
    [1, DT, 0, 0, 0],
    [(GRAVITY / spread) * DT, 1, 0, f / spread, -f / spread],
    [0, 0, 1, DT, 0],
    [0, 0, 0, 1 - f, f],
    [0, 0, 0, 0, 1],
  ];
  const B = [0, 0, 0, 0, DT];
  const R = (1 / EFFORT) ** 2;
  const cost = (i: number, j: number) => (i === j ? (1 / WORTH[i]) ** 2 : 0);
  let P = WORTH.map((_, i) => WORTH.map((__, j) => cost(i, j)));
  let K: Gains = [0, 0, 0, 0, 0];
  // Repeating the best last choice backwards in time settles on the best choice for ever.
  for (let n = 0; n < 1500; n++) {
    const PA = P.map((row) => A[0].map((_, j) => row.reduce((sum, v, l) => sum + v * A[l][j], 0)));
    const s = R + P.reduce((sum, row, i) => sum + B[i] * row.reduce((t, v, j) => t + v * B[j], 0), 0);
    K = A[0].map((_, j) => B.reduce((sum, v, i) => sum + v * PA[i][j], 0) / s) as Gains;
    // Written as a sum of squares, which rounding can't turn negative. The shorter form, a difference, blows up.
    const C = A.map((row, i) => row.map((v, j) => v - B[i] * K[j]));
    const PC = P.map((row) => C[0].map((_, j) => row.reduce((sum, v, l) => sum + v * C[l][j], 0)));
    const Q = P.map((_, i) => P.map((__, j) => cost(i, j) + R * K[i] * K[j] + C.reduce((sum, row, l) => sum + row[i] * PC[l][j], 0)));
    P = Q.map((row, i) => row.map((v, j) => (v + Q[j][i]) / 2));
  }
  known.set(key, K);
  return K;
}

export interface Footing {
  /** Across the line between the wheels, level. */
  n: Vec2;
  /** How much each wheel's place counts towards where the line is under the centre of mass. */
  shares: Vec2;
  /** How far each wheel moves the line under the centre of mass, for each metre it rolls. */
  leverage: Vec2;
  /** Length of a pendulum that tips as fast as the robot. */
  spread: number;
  /** How far the mass is across from the line, and above it. */
  off: number;
  height: number;
}

/** How the robot stands on wheels at `a` and `b` with these headings. */
export function footing(d: RobotDesign, state: RobotState, [a, b]: Vec3[], headings: number[]): Footing {
  const masses = pointMasses(d, state);
  const length = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
  const u = [0, 1, 2].map((i) => (b[i] - a[i]) / length);
  const flat = Math.hypot(u[0], u[1]);
  const n: Vec2 = [-u[1] / flat, u[0] / flat];
  let [total, h, inertia, beyond, off] = [0, 0, 0, 0, 0];
  for (const { m, p } of masses) {
    const r = [0, 1, 2].map((i) => p[i] - a[i]);
    const along = r[0] * u[0] + r[1] * u[1] + r[2] * u[2];
    total += m;
    inertia += m * (r[0] ** 2 + r[1] ** 2 + r[2] ** 2 - along ** 2);
    // Height above the line, which may slope, and distance along it.
    h += m * (r[2] - along * u[2]);
    off += m * (r[0] * n[0] + r[1] * n[1]);
    beyond += m * ((r[0] * u[0] + r[1] * u[1]) / flat);
  }
  const share = Math.max(0.15, Math.min(0.85, beyond / total / (length * flat)));
  const shares: Vec2 = [1 - share, share];
  const leverage = headings.map((way, i) => shares[i] * (Math.cos(way) * n[0] + Math.sin(way) * n[1])) as Vec2;
  return { n, shares, leverage, spread: inertia / h, off: off / total, height: h / total };
}

export class Balancer {
  /** Speed asked of the line, beyond what was planned, and the speed it should have reached, m/s. */
  private asked = 0;
  private speed = 0;
  /** How far the mass was from where it should be over the line, a moment ago, and how fast that changes. */
  private before: number | null = null;
  private drift = 0;

  rest() {
    this.asked = this.speed = this.drift = 0;
    this.before = null;
  }

  /** How fast to move the line. `tilt` is how far the top leans per metre of height; `due` is how far off the line the mass should be, to move as planned; `astray` is how far the line is from where it was planned. `third`: 1 or -1 if a third wheel waits on that side of the line for the robot to settle onto it. */
  act({ n, spread, off, height }: Footing, due: number, tilt: Vec2, tipping: Vec2, astray: number, dt: number, third = 0): number {
    const K = gains(spread);
    const [lean, rate] = [tilt, tipping].map((v) => v[0] * n[0] + v[1] * n[1]);
    // The hub trails the wheels when they dart aside. That topples the robot just as leaning does, so count it, and its rate, as lean.
    const beside = off - due;
    const changing = this.before === null ? 0 : (beside - this.before) / dt;
    this.drift += (changing - this.drift) * Math.min(1, dt / SMOOTHING);
    this.before = beside;
    let [tips, tippingOver] = [lean + beside / height, rate + this.drift / height];
    let place = astray;
    let settling = false;
    if (third) {
      // Heading for the third wheel is all it needs to do; only falling the other way must be stopped.
      tips -= (third * TOWARDS) / height;
      settling = (tips + tippingOver * Math.sqrt(height / GRAVITY)) * third > 0;
      place = 0;
    }
    const push = settling ? -this.asked / EASE_OFF : -(K[0] * tips + K[1] * tippingOver + K[2] * place + K[3] * this.speed + K[4] * this.asked);
    this.speed += (this.asked - this.speed) * Math.min(1, dt / LAG);
    this.asked = Math.max(-0.8, Math.min(0.8, this.asked + Math.max(-20, Math.min(20, push)) * dt));
    return this.asked;
  }
}
