/**
 * The robot and what it stands on as a MuJoCo model (MJCF), from the same design and parts the Rapier simulation uses, so the
 * two can't drift apart. tools/mjcf.ts writes the courses and the yard with it, and tools/basics.ts the basic exercises.
 */
import { makeCourse, type Box, type Course } from '../src/core/course';
import { legName, type RobotDesign } from '../src/core/design';
import { GRAVITY } from '../src/core/dynamics';
import { legPoints, type RobotState } from '../src/core/kinematics';
import { add, scale, sub, type Rot, type Vec3 } from '../src/core/math';
import { STRENGTH } from '../src/core/motors';
import { robotParts, shinSolids, type Part, type Solid } from '../src/core/parts';
import { HOLD } from '../src/core/physics-sim';
import { defaultStairs } from '../src/core/stairs';
import { LANE } from '../src/core/yard';

// As in physics-sim.ts.
const TICK = 1 / 960;
const FRICTION = 0.8;
const STEER_ROTOR = 0.003;
export const AHEAD = { yaw: 0.15, elbow: 0.15, slide: 0.03, steer: 0.5, drive: 0.5 };

const f = (v: number) => (Math.abs(v) < 1e-12 ? '0' : Number(v.toPrecision(9)).toString());
const v3 = (v: Vec3) => v.map(f).join(' ');

/** Quaternion (w x y z) of a frame whose axes, in world terms, are r[0], r[1], r[2]. */
function quat(r: Rot): [number, number, number, number] {
  const [[m00, m10, m20], [m01, m11, m21], [m02, m12, m22]] = r;
  const t = m00 + m11 + m22;
  if (t > 0) { const s = Math.sqrt(t + 1) * 2; return [0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s]; }
  if (m00 > m11 && m00 > m22) { const s = Math.sqrt(1 + m00 - m11 - m22) * 2; return [(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s]; }
  if (m11 > m22) { const s = Math.sqrt(1 + m11 - m00 - m22) * 2; return [(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s]; }
  const s = Math.sqrt(1 + m22 - m00 - m11) * 2; return [(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s];
}

/** Inertia of a body, world-aligned: `across` about any axis square to `axis`, `along` about it. */
function inertia(axis: Vec3, across: number, along: number): string {
  const n = Math.hypot(...axis), u = axis.map((x) => x / n);
  const I = (i: number, j: number) => (i === j ? across : 0) + (along - across) * u[i] * u[j];
  return [I(0, 0), I(1, 1), I(2, 2), I(0, 1), I(0, 2), I(1, 2)].map(f).join(' ');
}

/** A rod from `a` to `b` with extra mass at `b`, as physics-sim.ts's rod(). */
function rod(a: Vec3, b: Vec3, m: number, end: number, radius: number) {
  const along = sub(b, a), length = Math.hypot(...along);
  const centre = (m / 2 + end) / (m + end);
  const bend = (m * length ** 2) / 12 + length ** 2 * (m * (0.5 - centre) ** 2 + end * (1 - centre) ** 2);
  const twist = ((m + end) * radius ** 2) / 2;
  return `<inertial pos="${v3(scale(along, centre))}" mass="${f(m + end)}" fullinertia="${inertia(along, bend + twist / 2, twist)}"/>`;
}

const named: Record<string, number> = {};
/** A solid as a geom, placed relative to the body at `origin`. */
function geom(part: Part | { shape: Part['shape']; frame: Part['frame']; name: string }, origin: Vec3, extra = ''): string {
  const { shape, frame } = part;
  const p = sub(frame.p, origin);
  const name = `name="${part.name.replace(/ /g, '_')}_${(named[part.name] = (named[part.name] ?? 0) + 1)}"`;
  if (shape.type === 'capsule' || shape.type === 'cylinder') {
    const h = scale(frame.r[1], shape.half);
    return `<geom ${name} type="${shape.type}" fromto="${v3(sub(p, h))} ${v3(add(p, h))}" size="${f(shape.radius)}" ${extra}/>`;
  }
  if (shape.type === 'box') return `<geom ${name} type="box" pos="${v3(p)}" quat="${quat(frame.r).map(f).join(' ')}" size="${v3(shape.half)}" ${extra}/>`;
  throw new Error('wheels are meshes');
}

/** A tyre rounded across its whole width, as Rapier's round cylinder, as points of its convex hull. */
function tyre(d: RobotDesign, axle: Vec3): string {
  const a = axle.map((x) => x / Math.hypot(...axle)) as Vec3;
  const e1 = Math.abs(a[2]) < 0.9 ? [a[1], -a[0], 0] : [0, a[2], -a[1]];
  const n1 = Math.hypot(...e1), u = e1.map((x) => x / n1) as Vec3;
  const w: Vec3 = [a[1] * u[2] - a[2] * u[1], a[2] * u[0] - a[0] * u[2], a[0] * u[1] - a[1] * u[0]];
  const half = d.wheelWidth / 2, core = d.wheelRadius - half, pts: number[] = [];
  for (let i = 0; i < 48; i++) {
    const t = (2 * Math.PI * i) / 48, radial = add(scale(u, Math.cos(t)), scale(w, Math.sin(t)));
    for (let k = 0; k <= 8; k++) {
      const phi = -Math.PI / 2 + (Math.PI * k) / 8;
      pts.push(...add(scale(radial, core + half * Math.cos(phi)), scale(a, half * Math.sin(phi))));
    }
  }
  return pts.map(f).join(' ');
}

/** `course`: what to stand on; null for a bare floor, as for learning to balance, or boxes on a bare floor, as in the yard. */
export function mjcf(d: RobotDesign, state: RobotState, course: Parameters<typeof makeCourse>[0] | Box[] | Course[] | null, title: string, flex = false, at: (place: number) => [number, number] = (i) => [0, i * LANE]): string {
  for (const k of Object.keys(named)) delete named[k];
  const parts = robotParts(d, state);
  const { mass } = d;
  const p = state.body.p;
  const hubAcross = (mass.hub * (3 * d.hubRadius ** 2 + d.hubHeight ** 2)) / 12;
  const robot = 'contype="2" conaffinity="1"';
  const meshes: string[] = [];
  const legs = state.legs.map((j, leg) => {
    const q = legPoints(d, state, leg);
    const mine = parts.filter((x) => x.leg === leg);
    const on = (link: Part['link'], origin: Vec3) => mine.filter((x) => x.link === link && x.shape.type !== 'wheel').map((x) => geom(x, origin, robot)).join('\n');
    // The carriage and the shin's outer tube stay at the end of the arm. The tube between that and the inner one is left out: it would
    // need a joint of its own, and nothing but a handrail is ever near it (src/core/physics-sim.ts has it).
    const shin = shinSolids(d, state, leg), ofShin = (solids: Solid[], origin: Vec3) => solids.map((x) => geom({ ...x, name: `leg ${legName(leg)} shin`, link: 'shin', leg }, origin, robot)).join('\n');
    const m = mass.wheel, r2 = d.wheelRadius ** 2;
    meshes.push(`<mesh name="tyre${leg}" vertex="${tyre(d, q.axleDir)}"/>`);
    return `
    <body name="thigh${leg}" pos="${v3(sub(q.hip, p))}">
      <joint name="yaw${leg}" type="hinge" axis="0 0 1" ref="${f(j.yaw)}"/>
      ${rod(q.hip, q.knee, mass.thigh, mass.elbow, d.linkRadius)}
      ${on('thigh', q.hip)}
      <body name="forearm${leg}" pos="${v3(sub(q.knee, q.hip))}">
        <joint name="elbow${leg}" type="hinge" axis="0 0 1" ref="${f(j.elbow)}"/>
        ${rod(q.knee, q.ankle, mass.forearm, flex ? 0 : mass.carriage, d.linkRadius)}
        ${on('forearm', q.knee)}${flex ? '' : ofShin(shin.arm, q.knee)}${flex ? `
        <body name="carriage${leg}" pos="${v3(sub(q.ankle, q.knee))}">
          <joint name="drop${leg}" type="slide" axis="0 0 1"/>
          <inertial pos="0 0 0" mass="${f(mass.carriage)}" diaginertia="0.0015 0.0015 0.0015"/>
          ${ofShin(shin.arm, q.ankle)}` : ''}
        <body name="shin${leg}" pos="${flex ? '0 0 0' : v3(sub(q.ankle, q.knee))}">${flex ? `
          <joint name="tiltx${leg}" type="hinge" axis="1 0 0"/>
          <joint name="tilty${leg}" type="hinge" axis="0 1 0"/>` : ''}
          <joint name="slide${leg}" type="slide" axis="0 0 -1" ref="${f(j.slide)}"/>
          ${rod(q.ankle, q.axle, mass.shin, 0, d.shinRadius)}
          ${ofShin(shin.wheel, q.ankle)}
          <body name="fork${leg}" pos="${v3(sub(q.axle, q.ankle))}">
            <joint name="steer${leg}" type="hinge" axis="0 0 1" ref="${f(j.steer)}" armature="${f(STEER_ROTOR)}"/>
            <inertial pos="0 0 0" mass="${f(m / 4)}" diaginertia="${f((m / 8) * r2)} ${f((m / 8) * r2)} ${f((m / 8) * r2)}"/>
            ${on('fork', q.axle)}
            <body name="wheel${leg}" pos="0 0 0">
              <joint name="drive${leg}" type="hinge" axis="${v3(q.axleDir)}"/>
              <inertial pos="0 0 0" mass="${f((3 * m) / 4)}" fullinertia="${inertia(q.axleDir, ((3 * m * r2) / 16) * (1 + 1e-6), (3 * m * r2) / 8)}"/>
              <geom name="tyre${leg}" type="mesh" mesh="tyre${leg}" ${robot}/>
            </body>
          </body>
        </body>${flex ? `
        </body>` : ''}
      </body>
    </body>`;
  });
  const ground = 'contype="1" conaffinity="2"';
  const world = course === null ? `<geom name="floor" type="plane" size="6 6 0.1" ${ground}/>`
    : Array.isArray(course) && course.length && 'stairs' in course[0] ? [`<geom name="floor" type="plane" size="8 ${Math.ceil(Math.max(...course.map((_, i) => at(i)[1])) + LANE + 10)} 0.1" ${ground}/>`,
      // The yard: each place's obstacles, but the floor, which the plane stands for, moved LANE further left than the last, or where `at` says.
      ...(course as Course[]).flatMap((c, i) => makeCourse(c).obstacles.filter((o) => o.name !== 'floor' && (c.stairs.risers > 0 || o.kind === 'box') && o.shape.type !== 'wheel').map((o) => geom(o, [-at(i)[0], -at(i)[1], 0], ground)))].join('\n    ')
    : Array.isArray(course) ? [`<geom name="floor" type="plane" size="8 ${Math.ceil(Math.max(40, ...(course as Box[]).map((b) => Math.abs(b.y) + 10)))} 0.1" ${ground}/>`, ...makeCourse({ stairs: defaultStairs(), boxes: course as Box[] }).obstacles
      .filter((o) => o.kind === 'box').map((o) => geom(o, [0, 0, 0], ground))].join('\n    ')
    : makeCourse(course).obstacles.filter((o) => o.shape.type !== 'wheel')
      .map((o) => geom(o, [0, 0, 0], 'contype="1" conaffinity="2"')).join('\n    ');
  return `<mujoco model="dervish: ${title.replace(/"/g, "in")}">
  <!-- Made by tools/mjcf.ts from the design in src/core; don't edit. -->
  <compiler angle="radian" inertiafromgeom="false" autolimits="true"/>
  <option timestep="${f(TICK)}" gravity="0 0 ${f(-GRAVITY)}" integrator="implicitfast" cone="pyramidal"/>
  <default>
    <!-- Pyramidal friction and stiff contacts: with MuJoCo's defaults, the standing robot creeps sideways by a millimetre a second. -->
    <geom density="0" friction="${FRICTION} 0.005 0.0001" solref="0.005 1" rgba="0.75 0.75 0.8 1"/>
    <joint damping="0" armature="0"/>
  </default>
  <asset>
    ${meshes.join('\n    ')}
  </asset>
  <worldbody>
    <light pos="0 0 4" dir="0 0 -1" directional="true"/>
    ${world}
    <body name="hub" pos="${v3(p)}">
      <freejoint name="hub"/>
      <inertial pos="0 0 0" mass="${f(mass.hub)}" diaginertia="${f(hubAcross)} ${f(hubAcross)} ${f((mass.hub * d.hubRadius ** 2) / 2)}"/>
      ${parts.filter((x) => x.leg < 0).map((x) => geom(x, p, robot)).join('\n      ')}${legs.join('')}
    </body>
  </worldbody>
  <!-- The motor law (physics-sim.ts): the part that pushes against speed is here, so that MuJoCo works it out implicitly.
       Applied once a step, it sets the light hub and arms shaking: the hub turns easily, and all three arms push on it. -->
  <actuator>
${state.legs.map((_, leg) => (['yaw', 'elbow', 'slide', 'steer', 'drive'] as const).map((n) => `    <general name="${n}${leg}" joint="${n}${leg}" gainprm="1" biastype="affine" biasprm="0 0 ${f(-HOLD[n][0])}" forcerange="${f(-STRENGTH[n])} ${f(STRENGTH[n])}"/>`).join('\n')).join('\n')}
  </actuator>
</mujoco>
`;
}
