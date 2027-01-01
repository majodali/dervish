/**
 * The robot with weight, momentum, grip and motors of limited strength, simulated by Rapier. It obeys the same
 * commands as `RobotSim`, so a driver can be tried on either.
 *
 * Each leg is five bodies: thigh, forearm, shin, fork and wheel, joined without play. Motors are torques on the joints, or, if given
 * `links`, on a rotor joined to the shin or the steering by a spring with play, as a belt, cable or gears would be.
 * Everything can hit floors, steps and walls, but robot parts pass through each other; `validate` finds that.
 *
 * Given `flex`, the arms bend up and down and twist, their bearings tilt, and the shin bends where it leaves its guide. All of it
 * is lumped at the carriage, which can drop and tilt on springs as stiff as beam theory gives for the arms' pose (see flex.ts and
 * `compliance`). The motors then measure only their own joints, as their encoders would, not where the wheel has gone.
 */
import RAPIER from '@dimforge/rapier3d-compat';
import { makeCourse, type Course } from './course';
import type { RobotDesign } from './design';
import type { Commands, Senses } from './driver';
import { GRAVITY } from './dynamics';
import { legPoints, type LegJoints, type RobotState } from './kinematics';
import { series, type Flex } from './flex';
import { add, cross, dot, rotWithY, scale, sub, toQuat, unit, wrap, type Quat, type Rot, type Vec3 } from './math';
import { STRENGTH, type MotorLimits, type MotorStrength } from './motors';
import { robotParts, shinSolids, type Part, type Solid } from './parts';
import type { World } from './validate';

/** Seconds per step of the simulation; motors are adjusted this often. */
const TICK = 1 / 960;
/** Rubber on wood or carpet. */
const FRICTION = 0.8;
/** Inertia of the steering motor's rotor, as felt at the wheel, kg m². */
const STEER_ROTOR = 0.003;
/** How firmly motors hold their speed: the torque (or force) for each unit of error in speed, and in position. */
export const HOLD = {
  yaw: [20, 800], elbow: [14, 500], slide: [1000, 60000], steer: [0.3, 8], drive: [0.6, 8],
} as const;
type Motor = keyof typeof HOLD;

/**
 * What joins a motor to its joint, if not rigidly: stiffness (N/m for the slide, N m/rad for steering), play (m or rad, the whole
 * gap) and the rotor's inertia as felt at the joint (kg, or kg m²). The motor holds its own position, as its encoder would.
 */
export interface Link { stiffness: number; play: number; rotor: number }
// The link's push reaches the joint once per tick, so very stiff links on light joints go unstable: keep the slide under about 1000 N/mm
// and steering under about 1000 N m/rad.
export type Links = Partial<Record<'slide' | 'steer', Link>>;
/** Damping of the link itself, as a share of critical. */
const LINK_DAMPING = 0.05;
/** The rotor is stepped this often per tick, so a stiff link stays stable. */
const ROTOR_STEPS = 16;
const MOTORS = Object.keys(HOLD) as Motor[];
/** Furthest a motor's target may run ahead of where it is: beyond this it just pushes as hard as it can. */
const AHEAD = { yaw: 0.15, elbow: 0.15, slide: 0.03, steer: 0.5, drive: 0.5 };

const vec = ([x, y, z]: Vec3) => ({ x, y, z });
const arr = ({ x, y, z }: { x: number; y: number; z: number }): Vec3 => [x, y, z];
/** The axes of a body turned by q. */
function axes({ x, y, z, w }: Quat): Rot {
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)],
    [2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)],
    [2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)],
  ];
}

interface Leg {
  thigh: RAPIER.RigidBody; forearm: RAPIER.RigidBody; shin: RAPIER.RigidBody; fork: RAPIER.RigidBody; wheel: RAPIER.RigidBody;
  /** What the hip motor turns, what the elbow motor turns, and what the shin slides in: the arms' roots and the guide. Without
   *  flex, the thigh, the forearm and the forearm. */
  yawBody: RAPIER.RigidBody; elbowBody: RAPIER.RigidBody; slider: RAPIER.RigidBody;
  /** Where the end of the arm is, in the slider's frame. */
  sliderEnd: Vec3;
  /** With flex: the carriage, which drops and tilts about the forearm's x and then y; and the arm's end, from the forearm. */
  give?: { carriage: RAPIER.RigidBody; tilted: RAPIER.RigidBody; guided: RAPIER.RigidBody; ankle: Vec3 };
  tyre: RAPIER.Collider;
  /** What the end of the arm carries (its housing and the shin's outer tubes), and, of those, the tubes that go a share of the way with the
   *  wheel: where they were when built, from the slider. */
  ends: RAPIER.Collider[];
  tubes: { collider: RAPIER.Collider; share: number; from: Vec3; slide: number }[];
  /** Directions of the axle and of the wheel's heading when built. */
  axle: Vec3;
  joints: LegJoints;
  rolled: number;
  targets: Record<Motor, number>;
  /** Where each linked motor's rotor is, and how fast it turns, measured as its joint is. */
  rotors: Partial<Record<'slide' | 'steer', { at: number; speed: number }>>;
}

export class PhysicsSim {
  readonly world: World;
  state: RobotState;
  touching: boolean[];
  velocity: Vec3 = [0, 0, 0];
  /** How fast the body tips, about the world's x and y, rad/s. */
  tipping: [number, number] = [0, 0];
  /** Fastest any standing wheel is sliding, m/s. */
  slip = 0;
  /** What each motor gives now: N m, and N for the slide. */
  readonly efforts: Record<Motor, number>[];
  /** Force pressing each wheel onto the ground, N. */
  readonly pressing: number[];
  private readonly physics: RAPIER.World;
  private readonly hub: RAPIER.RigidBody;
  private readonly legs: Leg[];
  private readonly start: RobotState;
  private readonly bodies: RAPIER.RigidBody[];
  /** Seconds per step: shorter when parts flex, since their springs are worked out once a step. */
  private readonly tick: number;
  private shove: { ticks: number; force: Vec3; turn: number } = { ticks: 0, force: [0, 0, 0], turn: 0 };

  constructor(
    private readonly design: RobotDesign, real: Pick<Course, 'stairs' | 'boxes'>, state: RobotState,
    private readonly motors: MotorLimits, private readonly strength: MotorStrength = STRENGTH, private readonly links: Links = {},
    readonly flex?: Flex,
  ) {
    const d = design;
    this.world = makeCourse(real);
    this.state = this.start = state;
    this.touching = state.legs.map(() => true);
    this.efforts = state.legs.map(() => ({ yaw: 0, elbow: 0, slide: 0, steer: 0, drive: 0 }));
    this.pressing = state.legs.map(() => 0);
    const physics = this.physics = new RAPIER.World({ x: 0, y: 0, z: -GRAVITY });
    physics.timestep = this.tick = flex ? TICK / (flex.substeps || ringing(d, state, flex)) : TICK;    const [ROBOT, GROUND] = [0x00010002, 0x00020001];
    for (const { shape, frame } of this.world.obstacles) {
      if (shape.type === 'wheel') continue;
      const desc = shape.type === 'box' ? RAPIER.ColliderDesc.cuboid(...shape.half)
        : shape.type === 'capsule' ? RAPIER.ColliderDesc.capsule(shape.half, shape.radius) : RAPIER.ColliderDesc.cylinder(shape.half, shape.radius);
      physics.createCollider(desc.setTranslation(...frame.p).setRotation(toQuat(frame.r)).setFriction(FRICTION).setCollisionGroups(GROUND));
    }

    // Every body starts unturned, whatever the pose, so joints read zero at the start.
    const parts = robotParts(d, state);
    const body = (at: Vec3, mass: number, centre: Vec3, inertia: Vec3, frame: Rot) => physics.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic().setTranslation(...at).setCanSleep(false)
        .setAdditionalMassProperties(mass, vec(sub(centre, at)), vec(inertia), toQuat(frame)),
    );
    const solid = (to: RAPIER.RigidBody, { shape, frame }: Part) => {
      const desc = shape.type === 'capsule' ? RAPIER.ColliderDesc.capsule(shape.half, shape.radius)
        : shape.type === 'cylinder' ? RAPIER.ColliderDesc.cylinder(shape.half, shape.radius)
        : shape.type === 'wheel' ? RAPIER.ColliderDesc.roundCylinder(1e-4, shape.radius - shape.width / 2, shape.width / 2 - 1e-4)
        : RAPIER.ColliderDesc.cuboid(...shape.half);
      return physics.createCollider(desc.setTranslation(...sub(frame.p, arr(to.translation()))).setRotation(toQuat(frame.r))
        .setDensity(0).setFriction(FRICTION).setCollisionGroups(ROBOT), to);
    };
    /** A rod with extra mass at its far end. */
    const rod = (from: Vec3, to: Vec3, m: number, end: number, radius: number) => {
      const along = sub(to, from);
      const length = Math.hypot(...along);
      const centre = (m / 2 + end) / (m + end);
      const bend = (m * length ** 2) / 12 + (length ** 2) * (m * (0.5 - centre) ** 2 + end * (1 - centre) ** 2);
      const twist = ((m + end) * radius ** 2) / 2;
      return body(from, m + end, add(from, scale(along, centre)), [bend + twist / 2, twist, bend + twist / 2], rotWithY(along));
    };
    const { mass } = d;
    const p = state.body.p;
    const across = (mass.hub * (3 * d.hubRadius ** 2 + d.hubHeight ** 2)) / 12;
    const upright = rotWithY([0, 0, 1]);
    this.hub = body(p, mass.hub, p, [across, (mass.hub * d.hubRadius ** 2) / 2, across], upright);
    for (const part of parts) if (part.leg < 0) solid(this.hub, part);
    const up = { x: 0, y: 0, z: 1 };
    const join = (data: RAPIER.JointData, a: RAPIER.RigidBody, b: RAPIER.RigidBody) => physics.createMultibodyJoint(data, a, b, true).setContactsEnabled(false);
    const at = (a: RAPIER.RigidBody, q: Vec3) => vec(sub(q, arr(a.translation())));
    const none = { x: 0, y: 0, z: 0 };
    this.legs = state.legs.map((joints, leg): Leg => {
      const q = legPoints(d, state, leg);
      const thigh = rod(q.hip, q.knee, mass.thigh, mass.elbow, d.linkRadius);
      const forearm = rod(q.knee, q.ankle, mass.forearm, flex ? 0 : mass.carriage, d.linkRadius);
      const shin = rod(q.ankle, q.axle, mass.shin, 0, d.shinRadius);
      // A quarter of the wheel's mass is the fork, which doesn't roll.
      const [m, r2] = [mass.wheel, d.wheelRadius ** 2];
      // A linked steering motor has its own rotor.
      const rotor = links.steer ? 0 : STEER_ROTOR;
      const fork = body(q.axle, m / 4, q.axle, [(m / 8) * r2, (m / 8) * r2 + rotor, (m / 8) * r2], upright);
      const wheel = body(q.axle, (m * 3) / 4, q.axle, [(m * 3 * r2) / 16, (m * 3 * r2) / 8, (m * 3 * r2) / 16], rotWithY(q.axleDir));
      const [yawBody, elbowBody] = [thigh, forearm];
      let slider = forearm;
      let give: Leg['give'];
      if (!flex) {
        join(RAPIER.JointData.revolute(at(this.hub, q.hip), none, up), this.hub, thigh);
        join(RAPIER.JointData.revolute(at(thigh, q.knee), none, up), thigh, forearm);
        join(RAPIER.JointData.prismatic(at(forearm, q.ankle), none, up), forearm, shin);
      } else {
        // The arms stay rigid bodies; what they and the shin give is lumped at the carriage, which can drop and tilt about two
        // level axes on light bodies, each joint moving the carriage, shin and wheel. Springs in series with nothing heavy between
        // them would ring faster than the simulation steps.
        const carriage = body(q.ankle, mass.carriage, q.ankle, [1.5e-3, 1.5e-3, 1.5e-3], upright);
        const between = (p: Vec3) => body(p, 0.005, p, [1e-6, 1e-6, 1e-6], upright);
        const [tilted, guided] = [between(q.ankle), between(q.ankle)];
        join(RAPIER.JointData.revolute(at(this.hub, q.hip), none, up), this.hub, thigh);
        join(RAPIER.JointData.revolute(at(thigh, q.knee), none, up), thigh, forearm);
        join(RAPIER.JointData.prismatic(at(forearm, q.ankle), none, up), forearm, carriage);
        join(RAPIER.JointData.revolute(none, none, vec([1, 0, 0])), carriage, tilted);
        join(RAPIER.JointData.revolute(none, none, vec([0, 1, 0])), tilted, guided);
        join(RAPIER.JointData.prismatic(none, none, up), guided, shin);
        slider = guided;
        give = { carriage, tilted, guided, ankle: sub(q.ankle, q.knee) };
      }
      join(RAPIER.JointData.revolute(at(shin, q.axle), none, up), shin, fork);
      join(RAPIER.JointData.revolute(none, none, vec(q.axleDir)), fork, wheel);
      let tyre: RAPIER.Collider | null = null;
      const holders = { hub: this.hub, thigh, forearm, shin, fork, wheel };
      // The carriage and the outer tube stay at the end of the arm, and the tubes between go part of the way with the wheel.
      const sliding = d.leg === 'sliding', tubes: Leg['tubes'] = [];
      const ofShin = (s: Solid): Part => ({ ...s, name: 'shin', link: 'shin', leg });
      const ends: RAPIER.Collider[] = [];
      if (sliding) {
        const { arm, wheel: low, between } = shinSolids(d, state, leg);
        for (const s of arm) ends.push(solid(slider, ofShin(s)));
        for (const s of low) solid(shin, ofShin(s));
        for (const { share, solid: s } of between) {
          const collider = solid(slider, ofShin(s));
          ends.push(collider);
          tubes.push({ collider, share, from: sub(s.frame.p, arr(slider.translation())), slide: joints.slide });
        }
      }
      for (const part of parts) {
        if (part.leg !== leg || (sliding && part.link === 'shin')) continue;
        const made = solid(holders[part.link], part);
        if (part.link === 'wheel') tyre = made;
      }
      return {
        thigh, forearm, shin, fork, wheel, tyre: tyre!, ends, tubes, axle: q.axleDir, joints, rolled: 0, yawBody, elbowBody, slider, give,
        sliderEnd: flex ? [0, 0, 0] : sub(q.ankle, q.knee),
        targets: { yaw: joints.yaw, elbow: joints.elbow, slide: joints.slide, steer: joints.steer, drive: 0 },
        rotors: Object.fromEntries((['slide', 'steer'] as const).filter((n) => links[n]).map((n) => [n, { at: joints[n], speed: 0 }])),
      };
    });
    this.bodies = [this.hub, ...this.legs.flatMap((l) => [...new Set([l.thigh, l.forearm, l.shin, l.fork, l.wheel, l.yawBody, l.elbowBody, l.slider, ...(l.give ? [l.give.carriage, l.give.tilted, l.give.guided] : [])])])];
  }

  senses(): Senses {
    return { body: this.state.body, legs: this.state.legs, touching: [...this.touching], velocity: this.velocity, tipping: this.tipping, effort: this.efforts.map((e) => [e.yaw, e.elbow]) };
  }

  step(commands: Commands, dt: number) {
    for (const leg of this.legs) for (const { collider, share, from, slide } of leg.tubes) {
      collider.setTranslationWrtParent(vec([from[0], from[1], from[2] - share * (leg.joints.slide - slide)]));
    }
    const ticks = Math.max(1, Math.round(dt / this.tick));
    const pressed = this.legs.map(() => 0);
    for (let i = 0; i < ticks; i++) {
      // Multibody joints heed forces, not impulses, and forces last until they are reset.
      for (const b of this.bodies) {
        b.resetForces(false);
        b.resetTorques(false);
      }
      if (this.shove.ticks > 0) {
        this.shove.ticks--;
        this.hub.addForce(vec(this.shove.force), true);
        this.hub.addTorque({ x: 0, y: 0, z: this.shove.turn }, true);
      }
      this.legs.forEach((leg, k) => this.drive(leg, commands[k], k));
      if (this.flex) for (const leg of this.legs) this.flexes(leg, this.flex);
      this.physics.step();
      this.read();
      this.legs.forEach((leg, k) => { pressed[k] += this.pressure(leg) / ticks; });
    }
    this.legs.forEach((_, k) => {
      this.pressing[k] = pressed[k];
      this.touching[k] = pressed[k] > 1;
    });
    this.measure();
  }

  /** Turns commanded speeds into torques, each with its equal and opposite. */
  private drive(leg: Leg, c: Commands[number], k: number) {
    const [hub, thigh, yawBody, elbowBody, shin, fork, wheel] = [this.hub, leg.thigh, leg.yawBody, leg.elbowBody, leg.shin, leg.fork, leg.wheel].map((b) => ({ b, turns: arr(b.angvel()) }));
    const up = axes(this.hub.rotation())[2];
    const along = this.flex ? axes(leg.slider.rotation())[2] : up;
    const axle = this.turned(leg.fork, leg.axle);
    // The slide's speed is that of the shin along itself, seen from what it slides in.
    const at = leg.shin.translation();
    const sliding = -dot(sub(arr(leg.shin.velocityAtPoint(at)), arr(leg.slider.velocityAtPoint(at))), along);
    const between = (a: typeof hub, b: typeof hub, axis: Vec3) => dot(sub(b.turns, a.turns), axis);
    const speeds: Record<Motor, number> = {
      yaw: between(hub, yawBody, up), elbow: between(thigh, elbowBody, up), slide: sliding, steer: between(shin, fork, up), drive: between(fork, wheel, axle),
    };
    const positions: Record<Motor, number> = { yaw: leg.joints.yaw, elbow: leg.joints.elbow, slide: leg.joints.slide, steer: leg.joints.steer, drive: leg.rolled };
    // The joint, before a linked motor is put in its place.
    const joint = { slide: { at: positions.slide, speed: speeds.slide }, steer: { at: positions.steer, speed: speeds.steer } };
    for (const name of ['slide', 'steer'] as const) {
      const rotor = leg.rotors[name];
      if (rotor) [positions[name], speeds[name]] = [rotor.at, rotor.speed];
    }
    const r = this.design.wheelRadius;
    const wanted = {} as Record<Motor, number>;
    for (const name of MOTORS) {
      const most = name === 'drive' ? this.motors.drive / r : this.motors[name];
      wanted[name] = Math.max(-most, Math.min(most, name === 'drive' ? c.drive / r : c[name]));
      const target = leg.targets[name] + wanted[name] * this.tick;
      leg.targets[name] = Math.max(positions[name] - AHEAD[name], Math.min(positions[name] + AHEAD[name], target));
      const [onSpeed, onPosition] = HOLD[name];
      const known = name === 'steer' ? 0 : c.effort[name];
      const strongest = this.strength[name];
      const effort = known + onSpeed * (wanted[name] - speeds[name]) + onPosition * (leg.targets[name] - positions[name]);
      this.efforts[k][name] = Math.max(-strongest, Math.min(strongest, effort));
    }
    const twist = (a: RAPIER.RigidBody, b: RAPIER.RigidBody, axis: Vec3, torque: number) => {
      b.addTorque(vec(scale(axis, torque)), true);
      a.addTorque(vec(scale(axis, -torque)), true);
    };
    // What reaches the joint: the motor's own effort, or what its link passes on.
    const e = { ...this.efforts[k] };
    for (const name of ['slide', 'steer'] as const) {
      const rotor = leg.rotors[name];
      const link = this.links[name];
      if (!rotor || !link) continue;
      const damping = LINK_DAMPING * 2 * Math.sqrt(link.stiffness * link.rotor);
      const h = this.tick / ROTOR_STEPS;
      let passed = 0;
      const [onSpeed, onPosition] = HOLD[name];
      const strongest = this.strength[name];
      const pushing = name === 'steer' ? 0 : c.effort[name];
      let given = 0;
      for (let i = 0; i < ROTOR_STEPS; i++) {
        // The motor's own control runs far faster than the simulation, so it is worked out again at each of the rotor's steps.
        const effort = Math.max(-strongest, Math.min(strongest, pushing + onSpeed * (wanted[name] - rotor.speed) + onPosition * (leg.targets[name] - rotor.at)));
        const stretch = rotor.at - (joint[name].at + joint[name].speed * h * i);
        const gap = link.play / 2;
        const spring = Math.abs(stretch) <= gap ? 0 : link.stiffness * (stretch - Math.sign(stretch) * gap);
        const force = spring + (spring ? damping * (rotor.speed - joint[name].speed) : 0);
        rotor.speed += ((effort - force) / link.rotor) * h;
        given += effort / ROTOR_STEPS;
        rotor.at += rotor.speed * h;
        passed += force / ROTOR_STEPS;
      }
      e[name] = passed;
      this.efforts[k][name] = given;
    }
    twist(this.hub, leg.yawBody, up, e.yaw);
    twist(leg.thigh, leg.elbowBody, up, e.elbow);
    twist(leg.shin, leg.fork, up, e.steer);
    twist(leg.fork, leg.wheel, axle, e.drive);
    const push = scale(along, -e.slide);
    leg.shin.addForceAtPoint(vec(push), at, true);
    leg.slider.addForceAtPoint(vec(scale(push, -1)), at, true);
  }

  /** The carriage is pulled back to where rigid arms and shin would hold it, as hard as beam theory says they would. */
  private flexes(leg: Leg, flex: Flex) {
    const g = leg.give!;
    const d = this.design;
    const [x, y, z] = axes(leg.forearm.rotation());
    const hip = arr(leg.thigh.translation());
    const knee = arr(leg.forearm.translation());
    const ankle = add(knee, this.turned(leg.forearm, g.ankle));
    const reach = Math.max(0.1, leg.joints.slide);
    const C = compliance(hip, knee, ankle, x, y, z, flex, reach);
    const K = invert3(C);    // Where the carriage is, against where the arm's end is: how far it has dropped, and tilted about x and then y.
    const drop = dot(sub(arr(g.carriage.translation()), ankle), z);
    const tilt = (p: RAPIER.RigidBody, c: RAPIER.RigidBody, axis: Vec3) => {
      const [a, b] = [p.rotation(), c.rotation()];
      const w = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
      const v: Vec3 = [
        a.w * b.x - a.x * b.w - a.y * b.z + a.z * b.y,
        a.w * b.y + a.x * b.z - a.y * b.w - a.z * b.x,
        a.w * b.z - a.x * b.y + a.y * b.x - a.z * b.w,
      ];
      return 2 * Math.atan2(dot(v, axis), w);
    };
    const ax = this.turned(g.carriage, [1, 0, 0]);
    const ay = this.turned(g.tilted, [0, 1, 0]);
    const q = [drop, tilt(g.carriage, g.tilted, [1, 0, 0]), tilt(g.tilted, g.guided, [0, 1, 0])];
    const rel = (b: RAPIER.RigidBody, a: RAPIER.RigidBody) => sub(arr(b.angvel()), arr(a.angvel()));
    const at = vec(ankle);
    const rates = [
      dot(sub(arr(g.carriage.linvel()), arr(leg.forearm.velocityAtPoint(at))), z),
      dot(rel(g.tilted, g.carriage), ax), dot(rel(g.guided, g.tilted), ay),
    ];
    // Play: the joints' tilt lets the carriage drop by it times how far the joints are from the carriage, and tilt by it; the
    // guide's play lets the shin tilt.
    const { joint, guide } = flex;
    const away = Math.hypot(...sub(ankle, hip).slice(0, 2)) + Math.hypot(...sub(ankle, knee).slice(0, 2));
    const gaps = [joint.play * away / 2, joint.play + guide.play / 2, joint.play + guide.play / 2];
    const stretch = q.map((v, i) => Math.abs(v) <= gaps[i] ? 0 : v - Math.sign(v) * gaps[i]);
    const { mass } = d;
    const heavy = [mass.carriage + mass.shin + mass.wheel, (mass.shin / 3 + mass.wheel) * reach ** 2, (mass.shin / 3 + mass.wheel) * reach ** 2];
    const f = [0, 1, 2].map((i) => -(K[i][0] * stretch[0] + K[i][1] * stretch[1] + K[i][2] * stretch[2])
      - (stretch[i] ? 2 * flex.damping * Math.sqrt(K[i][i] * heavy[i]) * rates[i] : 0));
    g.carriage.addForceAtPoint(vec(scale(z, f[0])), vec(arr(g.carriage.translation())), true);
    leg.forearm.addForceAtPoint(vec(scale(z, -f[0])), vec(arr(g.carriage.translation())), true);
    g.tilted.addTorque(vec(scale(ax, f[1])), true);
    g.carriage.addTorque(vec(scale(ax, -f[1])), true);
    g.guided.addTorque(vec(scale(ay, f[2])), true);
    g.tilted.addTorque(vec(scale(ay, -f[2])), true);
  }

  private turned(body: RAPIER.RigidBody, v: Vec3): Vec3 {
    const r = axes(body.rotation());
    return add(add(scale(r[0], v[0]), scale(r[1], v[1])), scale(r[2], v[2]));
  }

  /** Reads every joint from where the bodies are. */
  private read() {
    const up = axes(this.hub.rotation())[2];
    this.legs.forEach((leg, k) => {
      const first = this.start.legs[k];
      const turn = (a: RAPIER.RigidBody, b: RAPIER.RigidBody, axis: Vec3, v: Vec3) => {
        const [from, to] = [this.turned(a, v), this.turned(b, v)];
        return Math.atan2(dot(cross(from, to), axis), dot(from, to));
      };
      const near = (value: number, was: number) => was + wrap(value - was);
      const side: Vec3 = [1, 0, 0];
      const was = leg.joints;
      const axle = this.turned(leg.fork, leg.axle);
      leg.joints = {
        ...was,
        yaw: near(first.yaw + turn(this.hub, leg.yawBody, up, side), was.yaw),
        elbow: near(first.elbow + turn(leg.thigh, leg.elbowBody, up, side), was.elbow),
        steer: near(first.steer + turn(leg.shin, leg.fork, up, side), was.steer),
        slide: first.slide - dot(sub(arr(leg.shin.translation()), this.elbowEnd(leg)), this.flex ? axes(leg.slider.rotation())[2] : up),
      };
      leg.rolled = near(turn(leg.fork, leg.wheel, axle, [0, 0, 1]), leg.rolled);
    });
  }

  /** Where the end of the arm is. */
  private elbowEnd(leg: Leg): Vec3 {
    return add(arr(leg.slider.translation()), this.turned(leg.slider, leg.sliderEnd));
  }

  private pressure(leg: Leg): number {
    let impulse = 0;
    this.physics.contactPairsWith(leg.tyre, (other) => {
      this.physics.contactPair(leg.tyre, other, (manifold) => {
        if (Math.abs(manifold.normal().z) < 0.7) return;
        for (let i = 0; i < manifold.numContacts(); i++) impulse += manifold.contactImpulse(i);
      });
    });
    return impulse / this.tick;
  }

  /** What is knocking against the surroundings now, other than tyres standing on them, and how hard, N. */
  bumps(): { leg: number; part: string; force: number }[] {
    const found: { leg: number; part: string; force: number }[] = [];
    const check = (leg: number, part: string, colliders: RAPIER.Collider[], tyre?: RAPIER.Collider) => {
      let impulse = 0;
      for (const mine of colliders) {
        this.physics.contactPairsWith(mine, (other) => this.physics.contactPair(mine, other, (manifold) => {
          if (mine.handle === tyre?.handle && Math.abs(manifold.normal().z) >= 0.7) return;
          for (let k = 0; k < manifold.numContacts(); k++) impulse += manifold.contactImpulse(k);
        }));
      }
      if (impulse > 0) found.push({ leg, part, force: impulse / this.tick });
    };
    const all = (body: RAPIER.RigidBody) => Array.from({ length: body.numColliders() }, (_, i) => body.collider(i));
    check(-1, 'hub', all(this.hub));
    this.legs.forEach((leg, k) => {
      const ends = new Set(leg.ends.map((c) => c.handle));
      for (const part of ['thigh', 'forearm', 'shin', 'fork', 'wheel'] as const) {
        const mine = all(leg[part]).filter((c) => !ends.has(c.handle));
        check(k, part, part === 'shin' ? [...mine, ...leg.ends] : mine, leg.tyre);
      }
    });
    return found;
  }

  private measure() {
    const [x, y, z] = axes(this.hub.rotation());
    const was = this.state.body.yaw;
    // Tilt as if turned by yaw first, then pitch, then roll. Bodies start unturned, so undo the first pose's yaw.
    const s = this.start.body.yaw;
    const [c, t] = [Math.cos(s), Math.sin(s)];
    const ahead = add(scale(x, c), scale(y, t));
    const left = add(scale(x, -t), scale(y, c));
    const turns = arr(this.hub.angvel());
    this.state = {
      body: {
        p: arr(this.hub.translation()), yaw: was + wrap(Math.atan2(ahead[1], ahead[0]) - was),
        pitch: Math.asin(Math.max(-1, Math.min(1, -ahead[2]))), roll: Math.atan2(left[2], z[2]),
      },
      legs: this.legs.map((leg) => leg.joints),
    };
    const v = this.hub.linvel();
    this.velocity = [v.x, v.y, turns[2]];
    this.tipping = [turns[0], turns[1]];
    this.slip = Math.max(0, ...this.legs.map((leg, k) => {
      if (!this.touching[k]) return 0;
      const w = leg.wheel.translation();
      const at = leg.wheel.velocityAtPoint({ x: w.x, y: w.y, z: w.z - this.design.wheelRadius });
      return Math.hypot(at.x, at.y);
    }));
  }

  /** Shove the body: a change of speed, m/s and rad/s, as a knock would give it. */
  push([vx, vy, turn]: Vec3) {
    const d = this.design;
    const total = d.mass.hub + d.legs * Object.entries(d.mass).reduce((sum, [k, m]) => sum + (k === 'hub' ? 0 : m), 0);
    const seconds = 0.05;
    this.shove = { ticks: Math.round(seconds / this.tick), force: [(vx * total) / seconds, (vy * total) / seconds, 0], turn: (turn * d.mass.hub * d.hubRadius ** 2) / 2 / seconds };
  }

  /** Whether it has toppled over. */
  get fallen() { return Math.max(Math.abs(this.state.body.pitch), Math.abs(this.state.body.roll)) > 0.6; }

  free() { this.physics.free(); }
}

/**
 * How far the end of the arm drops, and the shin tilts about x and y, for each newton pushing it down and each N m tilting it:
 * bending and twisting of both arms, tilt of the hip and elbow bearings, then bending of the shin and tilt of its guide.
 */
export function compliance(hip: Vec3, knee: Vec3, ankle: Vec3, x: Vec3, y: Vec3, z: Vec3, flex: Flex, reach: number): number[][] {
  const C = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  // The moment at p from each unit load at the ankle: a push along z, and turns about x and y.
  const moments = (p: Vec3): Vec3[] => [cross(sub(ankle, p), z), x, y];
  const addOuter = (a: number[], w: number) => {
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) C[i][j] += a[i] * a[j] * w;
  };
  for (const [from, to] of [[hip, knee], [knee, ankle]]) {
    const length = Math.hypot(...sub(to, from));
    if (length < 1e-6) continue;
    const along = scale(sub(to, from), 1 / length);
    const across = unit(cross(z, along));
    // Simpson's rule is exact here: the moments vary linearly along the arm.
    for (const [s, w] of [[0, 1 / 6], [0.5, 4 / 6], [1, 1 / 6]]) {
      const m = moments(add(from, scale(sub(to, from), s)));
      addOuter(m.map((v) => dot(v, across)), (w * length) / flex.arm.up);
      addOuter(m.map((v) => dot(v, along)), (w * length) / flex.arm.twist);
    }
  }
  for (const p of [hip, knee]) {
    const m = moments(p);
    for (const axis of [x, y]) addOuter(m.map((v) => dot(v, axis)), 1 / flex.joint.stiffness);
  }
  const shin = 1 / series(3 * flex.shin.up / reach, flex.guide.stiffness);
  C[1][1] += shin;
  C[2][2] += shin;
  return C;
}

function invert3(m: number[][]): number[][] {
  const [[a, b, c], [d, e, f], [g, h, i]] = m;
  const A = e * i - f * h, B = -(d * i - f * g), Cc = d * h - e * g;
  const det = a * A + b * B + c * Cc;
  return [
    [A / det, -(b * i - c * h) / det, (b * f - c * e) / det],
    [B / det, (a * i - c * g) / det, -(a * f - c * d) / det],
    [Cc / det, -(a * h - b * g) / det, (a * e - b * d) / det],
  ];
}

/** Enough steps for each of the rigid robot's that the carriage, ringing on the flexing parts, moves less than 0.4 rad of a cycle in one. */
function ringing(d: RobotDesign, state: RobotState, flex: Flex): number {
  let fastest = 0;
  state.legs.forEach((_, k) => {
    const q = legPoints(d, state, k);
    // The arm can be anywhere the elbow can swing it, so try the worst of several elbow angles too.
    for (const elbow of [0, 0.5, 1, 1.5, 2, 2.5]) {
      const turned = { ...state, legs: state.legs.map((l, j) => (j === k ? { ...l, elbow } : l)) };
      const p = elbow ? legPoints(d, turned, k) : q;
      for (const reach of [d.limits.slide[0], d.limits.slide[1]]) {
        const K = invert3(compliance(p.hip, p.knee, p.ankle, [1, 0, 0], [0, 1, 0], [0, 0, 1], flex, reach));
        const tilt = (d.mass.shin / 3 + d.mass.wheel) * reach ** 2;
        fastest = Math.max(fastest, Math.sqrt(K[0][0] / d.mass.carriage), Math.sqrt(K[1][1] / tilt), Math.sqrt(K[2][2] / tilt));
      }
    }
  });
  return Math.max(1, Math.ceil((fastest * TICK) / 0.4));
}
