import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { TransformControls } from 'three/addons/controls/TransformControls.js';
import { toQuat, type Vec3 } from '../core/math';
import type { MotorKind, MotorPart, Part, Shape, Solid } from '../core/parts';
import type { Obstacle } from '../core/stairs';
import type { Report } from '../core/validate';

export const LEG_COLOURS = ['#2f6fde', '#e08a1e', '#2a9d62', '#9b51c9', '#c94f7c', '#4aa3a8'];
const HUB_COLOUR = '#5a6675';
export const BAD_COLOUR = '#e02b20';
const POINT_PICK_PIXELS = 10;
/** Motors are drawn metallic, each kind with its own shade; belts and cables dark. */
export const MOTOR_COLOURS: Record<MotorKind, string> = {
  hip: '#c7ccd3', elbow: '#c7ccd3', shin: '#e8c547', steer: '#e0673a', drive: '#9aa3ad', link: '#1e2227',
};

/** What the drag handles are attached to: a leg index, the body, a point of the path being edited, or nothing. */
export type Selection = number | 'body' | { point: number } | null;

function geometryFor(s: Shape): THREE.BufferGeometry {
  switch (s.type) {
    case 'box': return new THREE.BoxGeometry(s.half[0] * 2, s.half[1] * 2, s.half[2] * 2);
    case 'cylinder': return new THREE.CylinderGeometry(s.radius, s.radius, s.half * 2, 48);
    case 'capsule': return new THREE.CapsuleGeometry(s.radius, s.half * 2, 6, 16);
    case 'wheel': {
      // Profile of a disc with a fully rounded tread, spun about Y.
      const edge = s.width / 2;
      const profile = [new THREE.Vector2(0, -edge)];
      for (let i = 0; i <= 12; i++) {
        const a = -Math.PI / 2 + (Math.PI * i) / 12;
        profile.push(new THREE.Vector2(s.radius - edge + edge * Math.cos(a), edge * Math.sin(a)));
      }
      profile.push(new THREE.Vector2(0, edge));
      return new THREE.LatheGeometry(profile, 40);
    }
  }
}

function place(o: THREE.Object3D, solid: Solid) {
  const q = toQuat(solid.frame.r);
  o.position.set(...solid.frame.p);
  o.quaternion.set(q.x, q.y, q.z, q.w);
}

interface RobotMesh { mesh: THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial>; key: string; part: Part }

export class SceneView {
  readonly gizmo: TransformControls;
  /** Invisible object the drag handles move. */
  readonly handle = new THREE.Object3D();
  onSelect: (s: Selection) => void = () => {};

  private readonly renderer = new THREE.WebGLRenderer({ antialias: true });
  private readonly scene = new THREE.Scene();
  private readonly camera = new THREE.PerspectiveCamera(40, 1, 0.05, 50);
  private readonly orbit: OrbitControls;
  private readonly sun = new THREE.DirectionalLight('#ffffff', 2.4);
  private readonly stairs = new THREE.Group();
  private readonly paths = new THREE.Group();
  private readonly points = new THREE.Group();
  private selectedPoint: number | null = null;
  private robot: RobotMesh[] = [];
  private readonly motors = new THREE.Group();
  /** Draw the hub see-through, to show the motors inside it. */
  seeThroughHub = false;
  private readonly comMarker: THREE.Mesh;
  private readonly comLine: THREE.Line;
  private readonly clearanceLine: THREE.Line;

  constructor(private readonly container: HTMLElement) {
    this.renderer.setPixelRatio(window.devicePixelRatio);
    this.renderer.shadowMap.enabled = true;
    container.append(this.renderer.domElement);
    this.scene.background = new THREE.Color('#dfe4ea');
    this.camera.up.set(0, 0, 1);

    this.orbit = new OrbitControls(this.camera, this.renderer.domElement);
    this.gizmo = new TransformControls(this.camera, this.renderer.domElement);
    this.gizmo.setSize(0.8);
    this.gizmo.addEventListener('dragging-changed', (e) => { this.orbit.enabled = !e.value; });
    this.scene.add(this.handle, this.gizmo.getHelper(), this.stairs, this.paths, this.points, this.motors);

    const sun = this.sun;
    this.lightAt([0, 0, 0]);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -3, right: 3, top: 3, bottom: -3 });
    sun.shadow.normalBias = 0.01;
    this.scene.add(sun, sun.target, new THREE.HemisphereLight('#ffffff', '#9aa5b1', 1.6));

    const overlay = { depthTest: false, transparent: true };
    const line = (colour: string) => {
      const l = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: colour, ...overlay }));
      l.renderOrder = 5;
      l.frustumCulled = false;
      this.scene.add(l);
      return l;
    };
    this.comLine = line('#7a1fa2');
    this.clearanceLine = line('#d0021b');
    this.comMarker = new THREE.Mesh(
      new THREE.SphereGeometry(0.014), new THREE.MeshBasicMaterial({ color: '#7a1fa2', ...overlay }),
    );
    this.comMarker.renderOrder = 5;
    this.scene.add(this.comMarker);

    this.listenForClicks();
    new ResizeObserver(() => this.resize()).observe(container);
    this.resize();
  }

  private resize() {
    const { clientWidth: w, clientHeight: h } = this.container;
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  /** Indices of the path points under the mouse, nearest first. */
  private pointsAt(e: PointerEvent): number[] {
    const box = this.renderer.domElement.getBoundingClientRect();
    return this.points.children
      .map((o, i) => {
        const v = o.position.clone().project(this.camera);
        const [x, y] = [box.left + ((v.x + 1) / 2) * box.width, box.top + ((1 - v.y) / 2) * box.height];
        return { i, away: v.z < 1 ? Math.hypot(e.clientX - x, e.clientY - y) : Infinity };
      })
      .filter((p) => p.away < POINT_PICK_PIXELS)
      .sort((p, q) => p.away - q.away)
      .map((p) => p.i);
  }

  private listenForClicks() {
    const canvas = this.renderer.domElement;
    let down: PointerEvent | null = null;
    let onGizmo = false;
    let points: number[] = [];
    // Runs before the drag handles see the press. Their invisible grab areas are wide, so a press on
    // another point must not count as a drag of the selected one.
    this.container.addEventListener('pointerdown', (e) => {
      points = e.target === canvas && e.button === 0 ? this.pointsAt(e) : [];
      if (points.length && points[0] !== this.selectedPoint) this.gizmo.enabled = false;
    }, { capture: true });
    for (const type of ['pointerup', 'pointercancel']) {
      window.addEventListener(type, () => { this.gizmo.enabled = true; });
    }
    canvas.addEventListener('pointerdown', (e) => {
      down = e;
      onGizmo = this.gizmo.enabled && this.gizmo.object !== undefined && this.gizmo.axis !== null;
    });
    let lastPick: { x: number; y: number } | null = null;
    canvas.addEventListener('pointerup', (e) => {
      if (!down || e.button !== 0 || Math.hypot(e.x - down.x, e.y - down.y) > 4) return;
      if (points.length) {
        // A click picks the nearest point. Clicking the same place again goes on to the next one there.
        const again = lastPick !== null && Math.hypot(e.x - lastPick.x, e.y - lastPick.y) <= 4;
        const current = this.selectedPoint === null ? -1 : points.indexOf(this.selectedPoint);
        lastPick = { x: e.x, y: e.y };
        return this.onSelect({ point: points[again || current === 0 ? (current + 1) % points.length : 0] });
      }
      if (onGizmo) return;
      const box = canvas.getBoundingClientRect();
      const at = new THREE.Vector2(((e.x - box.left) / box.width) * 2 - 1, 1 - ((e.y - box.top) / box.height) * 2);
      const ray = new THREE.Raycaster();
      ray.setFromCamera(at, this.camera);
      const hit = ray.intersectObjects(this.robot.map((r) => r.mesh))[0];
      const part = this.robot.find((r) => r.mesh === hit?.object)?.part;
      if (part) this.onSelect(part.leg >= 0 ? part.leg : 'body');
    });
  }

  lookAt(target: Vec3) {
    this.orbit.target.set(...target);
    this.camera.position.set(target[0] - 1.7, target[1] - 2.3, target[2] + 0.9);
    this.orbit.update();
  }

  /** Put the camera here, looking at that, for renderings. */
  setCamera(position: Vec3, target: Vec3, fov = 40) {
    this.camera.fov = fov;
    this.camera.updateProjectionMatrix();
    this.orbit.target.set(...target);
    this.camera.position.set(...position);
    this.orbit.update();
  }

  /** Move the camera along with the robot without changing the viewing angle. */
  follow(delta: Vec3) {
    const by = new THREE.Vector3(...delta);
    this.orbit.target.add(by);
    this.camera.position.add(by);
    this.orbit.update();
  }

  /** Move the light, and the area that gets shadows, by this much from where it is for the normal stairs. */
  lightAt([x, y, z]: Vec3) {
    this.sun.position.set(x - 1.5, y - 3, z + 5);
    this.sun.target.position.set(x + 0.6, y, z + 0.6);
  }

  /** Curves traced through space by each wheel and the centre of mass. */
  setPaths(paths: { points: Vec3[]; colour: string; /** Colours for some of the points. */ marks?: (string | null)[] }[]) {
    for (const l of this.paths.children as THREE.Line[]) {
      l.geometry.dispose();
      (l.material as THREE.Material).dispose();
    }
    this.paths.clear();
    for (const { points, colour, marks } of paths) {
      const geometry = new THREE.BufferGeometry().setFromPoints(points.map((p) => new THREE.Vector3(p[0], p[1], p[2] + 0.002)));
      const colours = new Map<string, number[]>();
      const rgb = (c: string) => {
        if (!colours.has(c)) colours.set(c, new THREE.Color(c).toArray());
        return colours.get(c)!;
      };
      geometry.setAttribute('color', new THREE.Float32BufferAttribute(
        points.flatMap((_, i) => rgb(marks?.[i] ?? colour)), 3,
      ));
      this.paths.add(new THREE.Line(geometry, new THREE.LineBasicMaterial({ vertexColors: true })));
    }
  }

  /** Draggable points of the path being edited. */
  setPoints(points: { p: Vec3; colour: string }[], selected: number | null) {
    this.selectedPoint = selected;
    while (this.points.children.length > points.length) this.points.remove(this.points.children[points.length]);
    points.forEach(({ p, colour }, i) => {
      let mesh = this.points.children[i] as THREE.Mesh<THREE.BufferGeometry, THREE.MeshBasicMaterial> | undefined;
      if (!mesh) {
        mesh = new THREE.Mesh(new THREE.SphereGeometry(0.015, 20, 12), new THREE.MeshBasicMaterial({ depthTest: false, transparent: true }));
        mesh.renderOrder = 4;
        this.points.add(mesh);
      }
      mesh.position.set(...p);
      mesh.material.color.set(colour);
    });
  }

  setStairs(obstacles: Obstacle[]) {
    for (const o of this.stairs.children as THREE.Mesh[]) {
      o.geometry.dispose();
      (o.material as THREE.Material).dispose();
    }
    this.stairs.clear();
    const colours = { floor: '#c9d0d8', tread: '#d8b98f', riser: '#efe9df', wall: '#8fa3b8', rail: '#7b5a3a', box: '#c98b6b' };
    for (const o of obstacles) {
      const wall = o.kind === 'wall';
      const mesh = new THREE.Mesh(geometryFor(o.shape), new THREE.MeshStandardMaterial({
        color: colours[o.kind], roughness: 0.9, transparent: wall, opacity: wall ? 0.15 : 1, depthWrite: !wall,
      }));
      mesh.castShadow = !wall;
      mesh.receiveShadow = !wall;
      place(mesh, o);
      this.stairs.add(mesh);
    }
  }

  setRobot(parts: Part[], report: Report, show: { com: boolean; clearance: boolean }) {
    while (this.robot.length > parts.length) this.removeMesh(this.robot.pop()!);
    const bad = new Set(report.violations.flatMap((v) => v.parts));
    parts.forEach((part, i) => {
      const key = Object.values(part.shape).join();
      let entry = this.robot[i];
      if (!entry) {
        const mesh = new THREE.Mesh(geometryFor(part.shape), new THREE.MeshStandardMaterial({ roughness: 0.55 }));
        mesh.castShadow = mesh.receiveShadow = true;
        this.scene.add(mesh);
        entry = this.robot[i] = { mesh, key, part };
      } else if (entry.key !== key) {
        entry.mesh.geometry.dispose();
        entry.mesh.geometry = geometryFor(part.shape);
        entry.key = key;
      }
      entry.part = part;
      place(entry.mesh, part);
      const base = part.leg < 0 ? HUB_COLOUR : part.link === 'wheel' ? '#2b3138' : LEG_COLOURS[part.leg % LEG_COLOURS.length];
      entry.mesh.material.color.set(bad.has(part.name) ? BAD_COLOUR : base);
      const clear = this.seeThroughHub && part.leg < 0;
      entry.mesh.material.transparent = clear;
      entry.mesh.material.opacity = clear ? 0.35 : 1;
      entry.mesh.material.depthWrite = !clear;
    });

    const { com, support } = report.balance;
    const good = support === 'stable' || support === 'balanced';
    this.comMarker.visible = this.comLine.visible = show.com;
    this.comMarker.position.set(...com);
    for (const o of [this.comMarker, this.comLine]) {
      (o.material as THREE.MeshBasicMaterial).color.set(good ? '#7a1fa2' : BAD_COLOUR);
    }
    const lowest = Math.min(...parts.filter((p) => p.link === 'wheel').map((p) => p.frame.p[2]));
    this.setLine(this.comLine, com, [com[0], com[1], Math.min(lowest, com[2])]);

    const c = report.closest;
    this.clearanceLine.visible = show.clearance && c !== null;
    if (c) this.setLine(this.clearanceLine, c.from, c.to);
  }

  /** Motors and their belts or cables, for drawing only. An empty list hides them. */
  setMotors(parts: MotorPart[]) {
    while (this.motors.children.length > parts.length) {
      const m = this.motors.children.pop() as THREE.Mesh;
      m.geometry.dispose();
      (m.material as THREE.Material).dispose();
    }
    parts.forEach((part, i) => {
      let mesh = this.motors.children[i] as THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial> | undefined;
      const key = part.kind + Object.values(part.shape).join();
      if (!mesh) {
        mesh = new THREE.Mesh(geometryFor(part.shape), new THREE.MeshStandardMaterial({ roughness: 0.4, metalness: 0.25 }));
        mesh.castShadow = true;
        mesh.userData.key = key;
        this.motors.add(mesh);
      } else if (mesh.userData.key !== key) {
        mesh.geometry.dispose();
        mesh.geometry = geometryFor(part.shape);
        mesh.userData.key = key;
      }
      mesh.material.color.set(MOTOR_COLOURS[part.kind]);
      mesh.material.metalness = part.kind === 'link' ? 0.1 : 0.25;
      place(mesh, part);
    });
  }

  private setLine(line: THREE.Line, a: Vec3, b: Vec3) {
    line.geometry.setFromPoints([new THREE.Vector3(...a), new THREE.Vector3(...b)]);
  }

  private removeMesh({ mesh }: RobotMesh) {
    this.scene.remove(mesh);
    mesh.geometry.dispose();
    mesh.material.dispose();
  }

  render() {
    this.renderer.render(this.scene, this.camera);
  }
}
