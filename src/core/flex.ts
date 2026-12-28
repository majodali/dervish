/**
 * How far the arms and shin give under load: their sections, materials, bearings and play. PhysicsSim turns these, by beam
 * theory, into how far the carriage drops and the shin tilts for each newton and newton-metre on them (`compliance` in
 * physics-sim.ts). Sideways bending of the arms, in the plane the motors turn them, is left out: the motors' own hold is about
 * fifty times softer.
 */

/** A part's section and material: bending stiffness up and down (N m²), sideways (N m²) and twisting stiffness (N m²). */
export interface Section { name: string; up: number; side: number; twist: number; kgPerM: number }

export interface Flex {
  arm: Section;
  shin: Section;
  /** Tilt stiffness of each arm joint's bearings, N m/rad, and their play, rad (the whole gap). */
  joint: { stiffness: number; play: number };
  /** Tilt stiffness of the shin's guide, N m/rad, and its play, rad. */
  guide: { stiffness: number; play: number };
  /** Damping of every flexing joint, as a share of critical. */
  damping: number;
  /** Simulation steps for each of the rigid robot's, or 0 to choose enough for how stiff the springs are: they are worked out
   *  once a step, so a step must be short next to how fast the carriage would ring on them. */
  substeps: number;
}

export interface Material { name: string; E: number; G: number; density: number }
export const ALUMINIUM: Material = { name: 'aluminium', E: 69e9, G: 26e9, density: 2700 };
/** Roll-wrapped carbon tube, as quoted for ready-made tubes; pultruded is stiffer to bend and far softer to twist. */
export const CARBON: Material = { name: 'carbon', E: 110e9, G: 15e9, density: 1550 };

/** A rectangular tube: height up and down, width across, wall, all mm (named, as in the docs, height first). */
export function box(height: number, width: number, wall: number, m: Material = ALUMINIUM): Section {
  const [b, h, t] = [width / 1000, height / 1000, wall / 1000];
  const up = (b * h ** 3 - (b - 2 * t) * (h - 2 * t) ** 3) / 12;
  const side = (h * b ** 3 - (h - 2 * t) * (b - 2 * t) ** 3) / 12;
  // Bredt's formula for a thin closed section.
  const [bm, hm] = [b - t, h - t];
  const J = (4 * (bm * hm) ** 2 * t) / (2 * (bm + hm));
  const area = b * h - (b - 2 * t) * (h - 2 * t);
  return { name: `${height} x ${width} x ${wall} ${m.name}`, up: m.E * up, side: m.E * side, twist: m.G * J, kgPerM: area * m.density };
}

/** A round tube: outside diameter and wall, mm. */
export function tube(diameter: number, wall: number, m: Material = CARBON): Section {
  const [D, d] = [diameter / 1000, (diameter - 2 * wall) / 1000];
  const I = (Math.PI * (D ** 4 - d ** 4)) / 64;
  const area = (Math.PI * (D ** 2 - d ** 2)) / 4;
  return { name: `ø${diameter} x ${wall} ${m.name}`, up: m.E * I, side: m.E * I, twist: m.G * 2 * I, kgPerM: area * m.density };
}

/**
 * The parts drafted in docs/engineering.md. The bearing and guide figures are estimates: a pair of thin-section bearings 30 mm
 * apart tilts about 30 000 N m/rad, and two MGN9 blocks 80 mm apart about 60 000 N m/rad.
 */
export const DRAFT_FLEX: Flex = {
  arm: box(60, 30, 2),
  shin: box(30, 30, 2),
  joint: { stiffness: 30000, play: 0 },
  guide: { stiffness: 60000, play: 0 },
  damping: 0.03,
  substeps: 0,
};

/** Every part `times` as stiff (sections, bearings, guide), with `play` (rad) in the bearings and the guide if given. */
export function scaleFlex(f: Flex, times: number, play?: number): Flex {
  const s = (x: Section): Section => ({ ...x, up: x.up * times, side: x.side * times, twist: x.twist * times });
  return {
    ...f, arm: s(f.arm), shin: s(f.shin),
    joint: { stiffness: f.joint.stiffness * times, play: play ?? f.joint.play },
    guide: { stiffness: f.guide.stiffness * times, play: play ?? f.guide.play },
  };
}

/** Springs in series. */
export const series = (...k: number[]) => 1 / k.reduce((sum, x) => sum + 1 / x, 0);

/**
 * Variations for experiments: FLEX=draft, or e.g. FLEX=arm:40x20x2,shin:25x25x1.5,joint:10000:0.1,guide:60000:0,damping:0.03.
 * Boxes are height x width x wall in mm, ending in c for carbon; o36x1.5 is a round carbon tube, o36x1.5al an aluminium one.
 * joint and guide take a tilt stiffness in N m/rad and play in degrees.
 */
export function parseFlex(text: string | undefined): Flex | undefined {
  if (!text || text === 'rigid') return undefined;
  const f: Flex = { ...DRAFT_FLEX, joint: { ...DRAFT_FLEX.joint }, guide: { ...DRAFT_FLEX.guide } };
  for (const part of text.split(',')) {
    const [key, ...v] = part.split(':');
    if (key === 'draft') continue;
    const section = (s: string) => {
      if (s.startsWith('o')) { const [d, t] = s.slice(1).split('x').map(Number); return tube(d, t, s.endsWith('al') ? ALUMINIUM : CARBON); }
      const [h, w, t] = s.replace(/c$/, '').split('x').map(Number);
      return box(h, w, t, s.endsWith('c') ? CARBON : ALUMINIUM);
    };
    if (key === 'arm' || key === 'shin') f[key] = section(v[0]);
    else if (key === 'joint' || key === 'guide') f[key] = { stiffness: Number(v[0]), play: (Number(v[1] ?? 0) * Math.PI) / 180 };
    else if (key === 'damping') f.damping = Number(v[0]);
    else if (key === 'substeps') f.substeps = Number(v[0]);
    else throw new Error(`unknown flex setting ${key}`);
  }
  return f;
}
