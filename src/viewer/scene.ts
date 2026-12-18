import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { TransformControls } from 'three/addons/controls/TransformControls.js';
import { toQuat, type Vec3 } from '../core/math';
import type { Part, Shape, Solid } from '../core/parts';
import type { Obstacle } from '../core/stairs';
import type { Report } from '../core/validate';

export const LEG_COLOURS = ['#2f6fde', '#e08a1e', '#2a9d62', '#9b51c9', '#c94f7c', '#4aa3a8'];
const HUB_COLOUR = '#5a6675';
const BAD_COLOUR = '#e02b20';

/** What the drag handles are attached to: a leg index, the body, or nothing. */
export type Selection = number | 'body' | null;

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
  private readonly stairs = new THREE.Group();
  private robot: RobotMesh[] = [];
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
    this.scene.add(this.handle, this.gizmo.getHelper(), this.stairs);

    const sun = new THREE.DirectionalLight('#ffffff', 2.4);
    sun.position.set(-1.5, -3, 5);
    sun.target.position.set(0.6, 0, 0.6);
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

  private listenForClicks() {
    const canvas = this.renderer.domElement;
    let down: PointerEvent | null = null;
    let onGizmo = false;
    canvas.addEventListener('pointerdown', (e) => {
      down = e;
      onGizmo = this.gizmo.object !== undefined && this.gizmo.axis !== null;
    });
    canvas.addEventListener('pointerup', (e) => {
      if (!down || onGizmo || e.button !== 0 || Math.hypot(e.x - down.x, e.y - down.y) > 4) return;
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

  setStairs(obstacles: Obstacle[]) {
    for (const o of this.stairs.children as THREE.Mesh[]) {
      o.geometry.dispose();
      (o.material as THREE.Material).dispose();
    }
    this.stairs.clear();
    const colours = { floor: '#c9d0d8', tread: '#d8b98f', riser: '#efe9df', wall: '#8fa3b8', rail: '#7b5a3a' };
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
