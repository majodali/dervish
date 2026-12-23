/**
 * The robot with weight, momentum, grip and motors of limited strength, simulated by Rapier. It obeys the same
 * commands as `RobotSim`, so a driver can be tried on either.
 *
 * Each leg is five bodies: thigh, forearm, shin, fork and wheel, joined without play. Motors are torques on the joints, or, if given
 * `links`, on a rotor joined to the shin or the steering by a spring with play, as a belt, cable or gears would be.
 * Everything can hit floors, steps and walls, but robot parts pass through each other; `validate` finds that.
 */
import RAPIER from '@dimforge/rapier3d-compat';
import { makeCourse, type Course } from './course';
import type { RobotDesign } from './design';
import type { Commands, Senses } from './driver';
import { GRAVITY } from './dynamics';
import { legPoints, type LegJoints, type RobotState } from './kinematics';
import { add, cross, dot, rotWithY, scale, sub, toQuat, wrap, type Quat, type Rot, type Vec3 } from './math';
import { STRENGTH, type MotorLimits, type MotorStrength } from './motors';
import { robotParts, type Part } from './parts';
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
  tyre: RAPIER.Collider;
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
  private shove: { ticks: number; force: Vec3; turn: number } = { ticks: 0, force: [0, 0, 0], turn: 0 };

  constructor(
    private readonly design: RobotDesign, real: Pick<Course, 'stairs' | 'boxes'>, state: RobotState,
    private readonly motors: MotorLimits, private readonly strength: MotorStrength = STRENGTH, private readonly links: Links = {},
  ) {
    const d = design;
    this.world = makeCourse(real);
    this.state = this.start = state;
    this.touching = state.legs.map(() => true);
    this.efforts = state.legs.map(() => ({ yaw: 0, elbow: 0, slide: 0, steer: 0, drive: 0 }));
    this.pressing = state.legs.map(() => 0);
    const physics = this.physics = new RAPIER.World({ x: 0, y: 0, z: -GRAVITY });
    physics.timestep = TICK;
    const [ROBOT, GROUND] = [0x00010002, 0x00020001];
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
      const forearm = rod(q.knee, q.ankle, mass.forearm, mass.carriage, d.linkRadius);
      const shin = rod(q.ankle, q.axle, mass.shin, 0, d.shinRadius);
      // A quarter of the wheel's mass is the fork, which doesn't roll.
      const [m, r2] = [mass.wheel, d.wheelRadius ** 2];
      // A linked steering motor has its own rotor.
      const rotor = links.steer ? 0 : STEER_ROTOR;
      const fork = body(q.axle, m / 4, q.axle, [(m / 8) * r2, (m / 8) * r2 + rotor, (m / 8) * r2], upright);
      const wheel = body(q.axle, (m * 3) / 4, q.axle, [(m * 3 * r2) / 16, (m * 3 * r2) / 8, (m * 3 * r2) / 16], rotWithY(q.axleDir));
      join(RAPIER.JointData.revolute(at(this.hub, q.hip), none, up), this.hub, thigh);
      join(RAPIER.JointData.revolute(at(thigh, q.knee), none, up), thigh, forearm);
      join(RAPIER.JointData.prismatic(at(forearm, q.ankle), none, up), forearm, shin);
      join(RAPIER.JointData.revolute(at(shin, q.axle), none, up), shin, fork);
      join(RAPIER.JointData.revolute(none, none, vec(q.axleDir)), fork, wheel);
      let tyre: RAPIER.Collider | null = null;
      const holders = { hub: this.hub, thigh, forearm, shin, fork, wheel };
      for (const part of parts) {
        if (part.leg !== leg) continue;
        const made = solid(holders[part.link], part);
        if (part.link === 'wheel') tyre = made;
      }
      return {
        thigh, forearm, shin, fork, wheel, tyre: tyre!, axle: q.axleDir, joints, rolled: 0,
        targets: { yaw: joints.yaw, elbow: joints.elbow, slide: joints.slide, steer: joints.steer, drive: 0 },
        rotors: Object.fromEntries((['slide', 'steer'] as const).filter((n) => links[n]).map((n) => [n, { at: joints[n], speed: 0 }])),
      };
    });
    this.bodies = [this.hub, ...this.legs.flatMap((l) => [l.thigh, l.forearm, l.shin, l.fork, l.wheel])];
  }

  senses(): Senses {
    return { body: this.state.body, legs: this.state.legs, touching: [...this.touching], velocity: this.velocity, tipping: this.tipping };
  }

  step(commands: Commands, dt: number) {
    const ticks = Math.max(1, Math.round(dt / TICK));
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
    const [hub, thigh, forearm, shin, fork, wheel] = [this.hub, leg.thigh, leg.forearm, leg.shin, leg.fork, leg.wheel].map((b) => ({ b, turns: arr(b.angvel()) }));
    const up = axes(this.hub.rotation())[2];
    const axle = this.turned(leg.fork, leg.axle);
    // The slide's speed is that of the shin along itself, seen from the forearm.
    const at = leg.shin.translation();
    const sliding = -dot(sub(arr(leg.shin.velocityAtPoint(at)), arr(leg.forearm.velocityAtPoint(at))), up);
    const between = (a: typeof hub, b: typeof hub, axis: Vec3) => dot(sub(b.turns, a.turns), axis);
    const speeds: Record<Motor, number> = {
      yaw: between(hub, thigh, up), elbow: between(thigh, forearm, up), slide: sliding, steer: between(shin, fork, up), drive: between(fork, wheel, axle),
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
      const target = leg.targets[name] + wanted[name] * TICK;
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
      const h = TICK / ROTOR_STEPS;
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
    twist(this.hub, leg.thigh, up, e.yaw);
    twist(leg.thigh, leg.forearm, up, e.elbow);
    twist(leg.shin, leg.fork, up, e.steer);
    twist(leg.fork, leg.wheel, axle, e.drive);
    const push = scale(up, -e.slide);
    leg.shin.addForceAtPoint(vec(push), at, true);
    leg.forearm.addForceAtPoint(vec(scale(push, -1)), at, true);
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
        yaw: near(first.yaw + turn(this.hub, leg.thigh, up, side), was.yaw),
        elbow: near(first.elbow + turn(leg.thigh, leg.forearm, up, side), was.elbow),
        steer: near(first.steer + turn(leg.shin, leg.fork, up, side), was.steer),
        slide: first.slide - dot(sub(arr(leg.shin.translation()), this.elbowEnd(leg, k)), up),
      };
      leg.rolled = near(turn(leg.fork, leg.wheel, axle, [0, 0, 1]), leg.rolled);
    });
  }

  /** Where the end of the arm is. */
  private elbowEnd(leg: Leg, k: number): Vec3 {
    const q = legPoints(this.design, this.start, k);
    return add(arr(leg.forearm.translation()), this.turned(leg.forearm, sub(q.ankle, q.knee)));
  }

  private pressure(leg: Leg): number {
    let impulse = 0;
    this.physics.contactPairsWith(leg.tyre, (other) => {
      this.physics.contactPair(leg.tyre, other, (manifold) => {
        if (Math.abs(manifold.normal().z) < 0.7) return;
        for (let i = 0; i < manifold.numContacts(); i++) impulse += manifold.contactImpulse(i);
      });
    });
    return impulse / TICK;
  }

  /** What is knocking against the surroundings now, other than tyres standing on them, and how hard, N. */
  bumps(): { leg: number; part: string; force: number }[] {
    const found: { leg: number; part: string; force: number }[] = [];
    const check = (leg: number, part: string, body: RAPIER.RigidBody, tyre?: RAPIER.Collider) => {
      let impulse = 0;
      for (let i = 0; i < body.numColliders(); i++) {
        const mine = body.collider(i);
        this.physics.contactPairsWith(mine, (other) => this.physics.contactPair(mine, other, (manifold) => {
          if (mine.handle === tyre?.handle && Math.abs(manifold.normal().z) >= 0.7) return;
          for (let k = 0; k < manifold.numContacts(); k++) impulse += manifold.contactImpulse(k);
        }));
      }
      if (impulse > 0) found.push({ leg, part, force: impulse / TICK });
    };
    check(-1, 'hub', this.hub);
    this.legs.forEach((leg, k) => {
      for (const part of ['thigh', 'forearm', 'shin', 'fork', 'wheel'] as const) check(k, part, leg[part], leg.tyre);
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
    this.shove = { ticks: Math.round(seconds / TICK), force: [(vx * total) / seconds, (vy * total) / seconds, 0], turn: (turn * d.mass.hub * d.hubRadius ** 2) / 2 / seconds };
  }

  /** Whether it has toppled over. */
  get fallen() { return Math.max(Math.abs(this.state.body.pitch), Math.abs(this.state.body.roll)) > 0.6; }

  free() { this.physics.free(); }
}
