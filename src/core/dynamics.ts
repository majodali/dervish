/**
 * Weight and momentum: the forces a motion needs from the ground and from every motor.
 *
 * This works backwards from a motion to its forces. It doesn't predict how the robot would really move.
 */
import type { RobotDesign } from './design';
import { footPose, legPoints, type RobotState } from './kinematics';
import { add, cross, dot, lerp3, scale, sub, type Vec3 } from './math';

export const GRAVITY = 9.81;

/** The innermost link that carries a mass. Motors inside of it feel its weight and momentum. */
const HUB = 0;
const THIGH = 1;
const FOREARM = 2;
const SHIN = 3;
export interface PointMass { m: number; p: Vec3; leg: number; link: number }

/**
 * The robot as point masses with the same weight, balance and inertia. A uniform rod is a sixth of its mass at each
 * end and the rest in the middle; a cylinder is six equal points.
 */
export function pointMasses(d: RobotDesign, s: RobotState): PointMass[] {
  const { mass } = d;
  const out: PointMass[] = [];
  const [c, t, b] = [Math.cos(s.body.yaw), Math.sin(s.body.yaw), s.body.p];
  const [r, h] = [d.hubRadius * Math.sqrt(0.75), d.hubHeight / 2];
  for (const [x, y, z] of [[r, 0, 0], [-r, 0, 0], [0, r, 0], [0, -r, 0], [0, 0, h], [0, 0, -h]]) {
    out.push({ m: mass.hub / 6, p: [b[0] + x * c - y * t, b[1] + x * t + y * c, b[2] + z], leg: -1, link: HUB });
  }
  s.legs.forEach((_, leg) => {
    const q = legPoints(d, s, leg);
    const rod = (m: number, from: Vec3, to: Vec3, link: number) => out.push(
      { m: m / 6, p: from, leg, link }, { m: (m * 2) / 3, p: lerp3(from, to, 0.5), leg, link }, { m: m / 6, p: to, leg, link },
    );
    rod(mass.thigh, q.hip, q.knee, THIGH);
    rod(mass.forearm, q.knee, q.ankle, FOREARM);
    rod(mass.shin, q.ankle, q.axle, SHIN);
    if (mass.elbow) out.push({ m: mass.elbow, p: q.knee, leg, link: THIGH });
    if (mass.carriage) out.push({ m: mass.carriage, p: q.ankle, leg, link: FOREARM });
    out.push({ m: mass.wheel, p: q.axle, leg, link: SHIN });
  });
  return out;
}

export interface LegLoad {
  /** Force of the ground on the wheel, N. */
  ground: Vec3;
  /** Motor torques (N m) and force (N; positive pushes the wheel down). Drive is the torque at the wheel. */
  yaw: number;
  elbow: number;
  slide: number;
  drive: number;
}
export interface Loads {
  legs: LegLoad[];
  /** How far from balanced it is, metres: what must push it is this far outside the wheels. Zero if balanced. */
  off: number;
  /** Least grip needed: the largest ratio of sideways to downward force on any wheel. One pressing less than 10 N counts as 10. */
  grip: number;
}

/** How readily wheels share sideways force, against downward force. */
const SIDEWAYS = 0.05;

/** Solve a small symmetric positive definite system. */
function solve(a: number[][], b: number[]): number[] {
  const n = b.length;
  const m = a.map((row, i) => [...row, b[i]]);
  for (let i = 0; i < n; i++) {
    let p = i;
    for (let k = i + 1; k < n; k++) if (Math.abs(m[k][i]) > Math.abs(m[p][i])) p = k;
    [m[i], m[p]] = [m[p], m[i]];
    for (let k = i + 1; k < n; k++) {
      const f = m[k][i] / m[i][i];
      if (f) for (let j = i; j <= n; j++) m[k][j] -= f * m[i][j];
    }
  }
  const x = Array<number>(n).fill(0);
  for (let i = n - 1; i >= 0; i--) {
    x[i] = m[i][n];
    for (let j = i + 1; j < n; j++) x[i] -= m[i][j] * x[j];
    x[i] /= m[i][i];
  }
  return x;
}

/** What the ground and motors must give each mass at the middle one of three states, and in total. `gaps` are the seconds between them. */
function pushes([p, q, r]: PointMass[][], about: Vec3, [h1, h2]: number[]) {
  /** Its momentum's change, and its weight held up. */
  const push = q.map(({ m, p: at }, i) => add(
    scale(sub(scale(sub(r[i].p, at), 1 / h2), scale(sub(at, p[i].p), 1 / h1)), (2 * m) / (h1 + h2)), [0, 0, m * GRAVITY],
  ));
  let force: Vec3 = [0, 0, 0];
  let moment: Vec3 = [0, 0, 0];
  push.forEach((f, i) => {
    force = add(force, f);
    moment = add(moment, cross(sub(q[i].p, about), f));
  });
  return { masses: q, push, force, moment, about };
}

interface Miss {
  by: number;
  to: [number, number];
  three: boolean;
  /** With two wheels down: the share of the weight on the second, and how far it is from the first, and which way. */
  second: { share: number; length: number; way: [number, number] } | null;
}

/**
 * Where the ground would have to push for the robot not to start toppling. With two wheels down, `by` is how far to the side
 * `to` of the line between them that is; with three, how far inside the triangle, from the nearest edge. With fewer, zero.
 */
function missOf({ force, moment, about }: Pick<ReturnType<typeof pushes>, 'force' | 'moment' | 'about'>, wheels: Vec3[]): Miss {
  const edge = (a: Vec3, b: Vec3) => {
    const along = sub(b, a);
    const flat = Math.hypot(along[0], along[1]);
    const turning = dot(sub(moment, cross(sub(a, about), force)), scale(along, 1 / flat));
    /** To the left of the edge, seen from above. */
    const to: [number, number] = [-along[1] / flat, along[0] / flat];
    return { by: turning / force[2], to, three: wheels.length === 3, second: null };
  };
  if (wheels.length === 2) {
    const [a, b] = wheels;
    const found = edge(a, b);
    const along = sub(b, a);
    const length = Math.hypot(along[0], along[1]);
    // The push passes through the line this far along it.
    const [x, y] = found.to;
    const share = dot(sub(moment, cross(sub(a, about), force)), [x, y, 0]) / dot(cross(along, force), [x, y, 0]);
    return { ...found, second: { share, length, way: [along[0] / length, along[1] / length] } };
  }
  if (wheels.length < 2) return { by: 0, to: [0, 0], three: false, second: null };
  const [a, b, c] = wheels;
  const left = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) > 0;
  return (left ? [[a, b], [b, c], [c, a]] : [[b, a], [c, b], [a, c]]).map(([u, v]) => edge(u, v)).reduce((u, v) => (v.by < u.by ? v : u));
}

/** `masses`: those of the three states, if already worked out. */
export const toppling = (d: RobotDesign, states: RobotState[], gaps: number[], down: number[], masses = states.map((s) => pointMasses(d, s))) =>
  missOf(pushes(masses, states[1].body.p, gaps), down.map((leg) => footPose(d, states[1], leg).point));

/** The forces needed at the middle one of three states, `gaps` seconds apart. `down` lists the wheels on the ground. */
export function loadsAt(d: RobotDesign, states: RobotState[], gaps: number[], down: number[]): Loads {
  const pushed = pushes(states.map((s) => pointMasses(d, s)), states[1].body.p, gaps);
  const { masses: q, push, force, moment, about } = pushed;
  const now = states[1];
  const points = now.legs.map((_, leg) => legPoints(d, now, leg));
  const wheels = down.map((leg) => points[leg].foot.point);

  // Share the total out between the wheels as evenly as it can be, sparing sideways forces: least squares, f = W A' (A W A')^-1 w.
  const ease = [SIDEWAYS, SIDEWAYS, 1];
  const rows = wheels.map((w) => {
    const [x, y, z] = sub(w, about);
    return [[1, 0, 0], [0, 1, 0], [0, 0, 1], [0, -z, y], [z, 0, -x], [-y, x, 0]];
  });
  const square = Array.from({ length: 6 }, (_, i) => Array.from({ length: 6 }, (_, j) =>
    rows.reduce((sum, a) => sum + a[i].reduce((t, v, k) => t + v * a[j][k] * ease[k], 0), i === j ? 1e-7 : 0)));
  const dual = wheels.length ? solve(square, [...force, ...moment]) : [];
  const ground = rows.map((a) => [0, 1, 2].map((k) => a.reduce((sum, row, i) => sum + row[k] * dual[i], 0) * ease[k]) as Vec3);

  const { by, three } = missOf(pushed, wheels);
  const off = three ? Math.max(0, -by) : Math.abs(by);

  const legs = now.legs.map((_, leg): LegLoad => {
    const q0 = points[leg];
    const on = down.indexOf(leg);
    const f: Vec3 = on < 0 ? [0, 0, 0] : ground[on];
    /** What everything outwards of a joint needs from it: force, and moment about the joint. */
    const through = (link: number, joint: Vec3) => {
      let total = scale(f, -1);
      let turning = cross(sub(q0.foot.point, joint), total);
      q.forEach((mass, i) => {
        if (mass.leg !== leg || mass.link < link) return;
        total = add(total, push[i]);
        turning = add(turning, cross(sub(mass.p, joint), push[i]));
      });
      return { total, turning };
    };
    const roll: Vec3 = [Math.cos(q0.foot.heading), Math.sin(q0.foot.heading), 0];
    return {
      ground: f,
      yaw: through(THIGH, q0.hip).turning[2],
      elbow: through(FOREARM, q0.knee).turning[2],
      slide: -through(SHIN, q0.ankle).total[2],
      drive: dot(f, roll) * d.wheelRadius,
    };
  });
  return { legs, off, grip: Math.max(0, ...ground.map((f) => Math.hypot(f[0], f[1]) / Math.max(10, f[2]))) };
}

export const weight = (d: RobotDesign) => {
  const { hub, thigh, forearm, shin, wheel, elbow, carriage } = d.mass;
  return (hub + d.legs * (thigh + forearm + shin + wheel + elbow + carriage)) * GRAVITY;
};
