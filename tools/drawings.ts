// Draws first-draft engineering drawings of the robot and of the single-leg test rig, as A3 SVG sheets in docs/drawings.
// The robot's sizes come from the design in use (src/core/strides.json); the parts chosen for the build are proposals,
// set out in docs/engineering.md. Run: npm run drawings
import { mkdirSync, writeFileSync } from 'node:fs';
import { COURSES } from '../src/core/courses';
import { crownHeight, legPoints, type RobotState } from '../src/core/kinematics';
import type { Vec3 } from '../src/core/math';
import { MOTOR_SIZE, TODAYS_LAYOUT, motorParts, robotParts, type Solid } from '../src/core/parts';
import { makePlan } from '../src/core/plan';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';

const OUT = 'docs/drawings';
/** The robot as built: a single shin rod, as prototype.md suggests for a first prototype. */
const d = { ...strides.design, shinTubes: 1 };
const mm = (m: number) => m * 1000;
const fmt = (v: number) => (Math.round(v * 10) / 10).toString();
const esc = (s: string) => s.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');

// ---- Proposed parts, in millimetres ----
const P = {
  shin: { side: 30, wall: 2, travel: mm(d.limits.slide[1] - d.limits.slide[0]), topStop: 50 },
  carriage: { blockSpan: 80, height: 130, width: 70 },
  pinion: { module: 1, teeth: 40 },
  wheel: { dia: mm(2 * d.wheelRadius), width: mm(d.wheelWidth) },
  hub: { dia: mm(2 * d.hubRadius), height: mm(d.hubHeight) },
  /** Depth of the proposed box-section arms; the simulation draws them as ø36 rods. */
  arm: { dia: 60 },
};
const M = Object.fromEntries(Object.entries(MOTOR_SIZE).map(([k, [r, l]]) => [k, [mm(r), mm(l)]])) as Record<keyof typeof MOTOR_SIZE, [number, number]>;
const AXLE_LOW = mm(d.limits.slide[1]);
const AXLE_HIGH = mm(d.limits.slide[0]);
const CROWN = mm(crownHeight(d));
/** From the crown, past the top of the carriage when the shin is lowest, to the top stop. */
const SHIN_LENGTH = Math.ceil((AXLE_LOW - CROWN + P.carriage.height / 2 + P.shin.topStop) / 10) * 10;

// ---- SVG sheet ----

const STYLE = `
  .o { fill: none; stroke: #000; stroke-width: 0.5; stroke-linejoin: round; }
  .f { fill: #fff; stroke: #000; stroke-width: 0.5; stroke-linejoin: round; }
  .m { fill: #e0e0e0; stroke: #000; stroke-width: 0.4; }
  .k { fill: #555; stroke: #000; stroke-width: 0.3; }
  .t { fill: none; stroke: #000; stroke-width: 0.25; }
  .h { fill: none; stroke: #000; stroke-width: 0.25; stroke-dasharray: 2 1; }
  .c { fill: none; stroke: #000; stroke-width: 0.18; stroke-dasharray: 6 1.2 1 1.2; }
  .p { fill: none; stroke: #000; stroke-width: 0.25; stroke-dasharray: 6 1 1 1 1 1; }
  .d { fill: none; stroke: #000; stroke-width: 0.18; }
  .hatch { fill: url(#hatch); stroke: #000; stroke-width: 0.4; }
  .g { fill: none; stroke: #000; stroke-width: 0.6; }
  text { font-family: 'DejaVu Sans', Arial, sans-serif; font-size: 3px; fill: #000; }
  text.s { font-size: 2.5px; }
  text.b { font-size: 2.5px; font-weight: bold; }
  text.l { font-size: 4px; font-weight: bold; }
  text.xl { font-size: 6px; font-weight: bold; }
`;

type P2 = [number, number];

class Sheet {
  private body: string[] = [];
  constructor(readonly number: number, readonly title: string, readonly scale: string, readonly note = '') {}
  add(s: string) { this.body.push(s); }
  text(x: number, y: number, s: string, cls = '', anchor = 'start') {
    this.add(`<text x="${fmt(x)}" y="${fmt(y)}" class="${cls}" text-anchor="${anchor}">${esc(s)}</text>`);
  }
  /** A table: rows of cells, the first row in bold. Returns where it ends. */
  table(x: number, y: number, widths: number[], rows: string[][], rowH = 4.6) {
    const w = widths.reduce((a, b) => a + b, 0);
    rows.forEach((row, i) => {
      const top = y + i * rowH;
      this.add(`<rect x="${fmt(x)}" y="${fmt(top)}" width="${fmt(w)}" height="${rowH}" class="t"/>`);
      let cx = x;
      row.forEach((cell, j) => {
        this.text(cx + 1.2, top + rowH - 1.4, cell, i === 0 ? 'b' : 's');
        cx += widths[j];
        if (j < row.length - 1) this.add(`<line x1="${fmt(cx)}" y1="${fmt(top)}" x2="${fmt(cx)}" y2="${fmt(top + rowH)}" class="t"/>`);
      });
    });
    return y + rows.length * rowH;
  }
  notes(x: number, y: number, lines: string[]) {
    this.text(x, y, 'NOTES', 'l');
    lines.forEach((n, i) => this.text(x + 2, y + 6 + i * 4.3, n, 's'));
    return y + 6 + lines.length * 4.3;
  }
  toString() {
    const tb = { x: 250, y: 252, w: 160, h: 35 };
    return `<svg xmlns="http://www.w3.org/2000/svg" width="420mm" height="297mm" viewBox="0 0 420 297">
<defs><style>${STYLE}</style>
<marker id="a" viewBox="0 0 10 10" refX="10" refY="5" markerWidth="3" markerHeight="3" orient="auto-start-reverse"><path d="M0,1.5 L10,5 L0,8.5 z"/></marker>
<pattern id="hatch" width="2" height="2" patternUnits="userSpaceOnUse" patternTransform="rotate(45)"><rect width="2" height="2" fill="#fff"/><line x1="0" y1="0" x2="0" y2="2" stroke="#000" stroke-width="0.25"/></pattern></defs>
<rect width="420" height="297" fill="#fff"/>
<rect x="10" y="10" width="400" height="277" class="g"/>
${this.body.join('\n')}
<rect x="${tb.x}" y="${tb.y}" width="${tb.w}" height="${tb.h}" class="f" style="stroke-width:0.6"/>
<line x1="${tb.x}" y1="${tb.y + 12}" x2="${tb.x + tb.w}" y2="${tb.y + 12}" class="t"/>
<line x1="${tb.x}" y1="${tb.y + 24}" x2="${tb.x + tb.w}" y2="${tb.y + 24}" class="t"/>
<line x1="${tb.x + 110}" y1="${tb.y + 12}" x2="${tb.x + 110}" y2="${tb.y + tb.h}" class="t"/>
<text x="${tb.x + 3}" y="${tb.y + 8.5}" class="xl">${esc(this.title)}</text>
<text x="${tb.x + 3}" y="${tb.y + 17}" class="s">DERVISH stair-climbing robot</text>
<text x="${tb.x + 3}" y="${tb.y + 21.5}" class="s">FIRST DRAFT for discussion. Not for manufacture. Dimensions in mm.</text>
<text x="${tb.x + 113}" y="${tb.y + 17}" class="s">Scale ${esc(this.scale)} on A3</text>
<text x="${tb.x + 113}" y="${tb.y + 21.5}" class="s">Views placed as labelled</text>
<text x="${tb.x + 3}" y="${tb.y + 30}" class="s">${esc(this.note)}</text>
<text x="${tb.x + 113}" y="${tb.y + 31}" class="l">Sheet ${this.number} of 4</text>
</svg>`;
  }
}

/** Drawing in a view: model millimetres (u across, v up) to paper, at a scale. */
class View {
  constructor(readonly sheet: Sheet, readonly ox: number, readonly oy: number, readonly k: number) {}
  p([u, v]: P2): P2 { return [this.ox + u * this.k, this.oy - v * this.k]; }
  private pts(points: P2[]) { return points.map((q) => this.p(q).map(fmt).join(',')).join(' '); }
  poly(points: P2[], cls = 'f', closed = true) {
    this.sheet.add(closed ? `<polygon points="${this.pts(points)}" class="${cls}"/>` : `<polyline points="${this.pts(points)}" class="${cls}"/>`);
  }
  line(a: P2, b: P2, cls = 'o') { this.poly([a, b], cls, false); }
  rect(u0: number, v0: number, u1: number, v1: number, cls = 'f') { this.poly([[u0, v0], [u1, v0], [u1, v1], [u0, v1]], cls); }
  circle(c: P2, r: number, cls = 'f') {
    const [x, y] = this.p(c);
    this.sheet.add(`<circle cx="${fmt(x)}" cy="${fmt(y)}" r="${fmt(r * this.k)}" class="${cls}"/>`);
  }
  centre(a: P2, b: P2) { this.line(a, b, 'c'); }
  cross(c: P2, r: number) { this.centre([c[0] - r, c[1]], [c[0] + r, c[1]]); this.centre([c[0], c[1] - r], [c[0], c[1] + r]); }
  text(at: P2, s: string, cls = 's', anchor = 'start') { const [x, y] = this.p(at); this.sheet.text(x, y, s, cls, anchor); }
  /** Dimension between two model points, horizontal or vertical, its line 'off' paper mm beyond the farther point. */
  dim(a: P2, b: P2, dir: 'h' | 'v', off: number, label?: string) {
    const [pa, pb] = [this.p(a), this.p(b)];
    const text = label ?? fmt(dir === 'h' ? Math.abs(b[0] - a[0]) : Math.abs(b[1] - a[1]));
    const s = this.sheet;
    const ext = Math.sign(off) * 1.5;
    if (dir === 'h') {
      const y = off < 0 ? Math.min(pa[1], pb[1]) + off : Math.max(pa[1], pb[1]) + off;
      s.add(`<line x1="${fmt(pa[0])}" y1="${fmt(pa[1])}" x2="${fmt(pa[0])}" y2="${fmt(y + ext)}" class="d"/>`);
      s.add(`<line x1="${fmt(pb[0])}" y1="${fmt(pb[1])}" x2="${fmt(pb[0])}" y2="${fmt(y + ext)}" class="d"/>`);
      s.add(`<line x1="${fmt(pa[0])}" y1="${fmt(y)}" x2="${fmt(pb[0])}" y2="${fmt(y)}" class="d" marker-start="url(#a)" marker-end="url(#a)"/>`);
      if (text) s.text((pa[0] + pb[0]) / 2, y - 0.8, text, '', 'middle');
    } else {
      const x = off < 0 ? Math.min(pa[0], pb[0]) + off : Math.max(pa[0], pb[0]) + off;
      s.add(`<line x1="${fmt(pa[0])}" y1="${fmt(pa[1])}" x2="${fmt(x + ext)}" y2="${fmt(pa[1])}" class="d"/>`);
      s.add(`<line x1="${fmt(pb[0])}" y1="${fmt(pb[1])}" x2="${fmt(x + ext)}" y2="${fmt(pb[1])}" class="d"/>`);
      s.add(`<line x1="${fmt(x)}" y1="${fmt(pa[1])}" x2="${fmt(x)}" y2="${fmt(pb[1])}" class="d" marker-start="url(#a)" marker-end="url(#a)"/>`);
      const my = (pa[1] + pb[1]) / 2;
      if (text) s.add(`<text x="${fmt(x - 0.8)}" y="${fmt(my)}" text-anchor="middle" transform="rotate(-90 ${fmt(x - 0.8)} ${fmt(my)})">${esc(text)}</text>`);
    }
  }
  /** A note with a leader to a model point; the note sits dx, dy paper mm away. */
  leader(to: P2, dx: number, dy: number, s: string) {
    const [x, y] = this.p(to);
    const [tx, ty] = [x + dx, y + dy];
    const right = dx >= 0;
    this.sheet.add(`<polyline points="${fmt(tx + (right ? 3 : -3))},${fmt(ty)} ${fmt(tx)},${fmt(ty)} ${fmt(x)},${fmt(y)}" class="d" marker-end="url(#a)"/>`);
    this.sheet.text(tx + (right ? 4 : -4), ty + 0.9, s, 's', right ? 'start' : 'end');
  }
  /** An item number in a circle, with a leader to the part. */
  balloon(n: number, to: P2, dx: number, dy: number) {
    const [x, y] = this.p(to);
    const [bx, by] = [x + dx, y + dy];
    const len = Math.hypot(dx, dy);
    this.sheet.add(`<line x1="${fmt(x)}" y1="${fmt(y)}" x2="${fmt(bx - (dx / len) * 3)}" y2="${fmt(by - (dy / len) * 3)}" class="d"/><circle cx="${fmt(x)}" cy="${fmt(y)}" r="0.5"/>`);
    this.sheet.add(`<circle cx="${fmt(bx)}" cy="${fmt(by)}" r="3" class="f" style="stroke-width:0.3"/>`);
    this.sheet.text(bx, by + 1.1, String(n), '', 'middle');
  }
  /** A break line across a vertical member at v. */
  breakAt(u0: number, u1: number, v: number) {
    const w = u1 - u0;
    this.poly([[u0 - 3, v], [u0 + w * 0.3, v + 4], [u0 + w * 0.7, v - 4], [u1 + 3, v]], 't', false);
  }
}

// ---- Projection of the robot's solids, for the general arrangement ----

function samples(s: Solid): Vec3[] {
  const local: Vec3[] = [];
  const ring = (y: number, r: number, n = 36) => { for (let i = 0; i < n; i++) { const a = (2 * Math.PI * i) / n; local.push([r * Math.cos(a), y, r * Math.sin(a)]); } };
  const sh = s.shape;
  if (sh.type === 'box') { for (const x of [-1, 1]) for (const y of [-1, 1]) for (const z of [-1, 1]) local.push([x * sh.half[0], y * sh.half[1], z * sh.half[2]]); }
  else if (sh.type === 'cylinder') { ring(-sh.half, sh.radius); ring(sh.half, sh.radius); }
  else if (sh.type === 'capsule') { for (let k = 0; k <= 6; k++) { const a = (Math.PI / 2) * (k / 6); ring(sh.half + sh.radius * Math.sin(a), sh.radius * Math.cos(a)); ring(-sh.half - sh.radius * Math.sin(a), sh.radius * Math.cos(a)); } }
  else { const e = sh.width / 2; for (let k = 0; k <= 6; k++) { const a = -Math.PI / 2 + (Math.PI * k) / 6; ring(e * Math.sin(a), sh.radius - e + e * Math.cos(a)); } }
  const { p, r } = s.frame;
  return local.map(([x, y, z]) => [0, 1, 2].map((i) => p[i] + x * r[0][i] + y * r[1][i] + z * r[2][i]) as Vec3);
}

function hull(points: P2[]): P2[] {
  const pts = [...points].sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const turn = (o: P2, a: P2, b: P2) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lower: P2[] = [], upper: P2[] = [];
  for (const q of pts) { while (lower.length >= 2 && turn(lower.at(-2)!, lower.at(-1)!, q) <= 0) lower.pop(); lower.push(q); }
  for (const q of pts.reverse()) { while (upper.length >= 2 && turn(upper.at(-2)!, upper.at(-1)!, q) <= 0) upper.pop(); upper.push(q); }
  return [...lower.slice(0, -1), ...upper.slice(0, -1)];
}

type Drawn = { solid: Solid; cls: string };
type Along = 'top' | 'front' | 'side';
const toPaper = (q: Vec3, along: Along): [P2, number] =>
  along === 'top' ? [[mm(q[0]), mm(q[1])], q[2]] : along === 'front' ? [[mm(q[0]), mm(q[2])], -q[1]] : [[mm(q[1]), mm(q[2])], q[0]];
/** Each solid's outline as seen along an axis, the farthest drawn first. */
function project(view: View, solids: Drawn[], along: Along) {
  const shapes = solids.map(({ solid, cls }) => {
    const pts = samples(solid).map((q) => toPaper(q, along));
    return { cls, outline: hull(pts.map(([p]) => p)), depth: Math.max(...pts.map(([, z]) => z)) };
  });
  shapes.sort((a, b) => a.depth - b.depth);
  for (const s of shapes) view.poly(s.outline, s.cls);
}

function standingState(): RobotState {
  const plan = makePlan(COURSES['Up the stairs'], strides);
  const s = JSON.parse(JSON.stringify(plan.poses[0].state)) as RobotState;
  s.body.p = [0, 0, s.body.p[2]];
  s.body.yaw = 0;
  return s;
}

// ---- Sheet 1: general arrangement ----

function generalArrangement(): Sheet {
  const sheet = new Sheet(1, 'General arrangement', '1:10', 'Standing pose from the climb planner; shin motor at the arm end, steering at the wheel.');
  const s = standingState();
  const solids: Drawn[] = [
    ...robotParts(d, s).map((p) => ({ solid: p as Solid, cls: p.link === 'wheel' ? 'k' : 'f' })),
    ...motorParts(d, s, TODAYS_LAYOUT).map((m) => ({ solid: m as Solid, cls: m.kind === 'link' ? 'k' : 'm' })),
  ];
  const k = 1 / 10;
  const all = solids.flatMap(({ solid }) => samples(solid)).map((q) => q.map(mm));
  const [minX, maxX] = [Math.min(...all.map((q) => q[0])), Math.max(...all.map((q) => q[0]))];
  const [minY, maxY] = [Math.min(...all.map((q) => q[1])), Math.max(...all.map((q) => q[1]))];
  const maxZ = Math.max(...all.map((q) => q[2]));
  const top = new View(sheet, 45 - minX * k, 45 + maxY * k, k);
  const front = new View(sheet, 45 - minX * k, 262, k);
  const side = new View(sheet, 150 - minY * k, 262, k);
  sheet.text(20, 22, 'PLAN, FROM ABOVE', 'l');
  sheet.text(20, 150, 'FRONT ELEVATION, LOOKING ALONG +Y', 'l');
  sheet.text(140, 150, 'SIDE ELEVATION, LOOKING ALONG -X', 'l');
  project(top, solids, 'top');
  project(front, solids, 'front');
  project(side, solids, 'side');
  top.cross([0, 0], 130);
  const feet = [0, 1, 2].map((leg) => legPoints(d, s, leg));
  const axles: P2[] = feet.map((f) => [mm(f.axle[0]), mm(f.axle[1])]);
  top.poly(axles, 'p');
  top.dim([minX, maxY], [maxX, maxY], 'h', -6, `${fmt(maxX - minX)} overall`);
  top.dim([maxX, minY], [maxX, maxY], 'v', 8, `${fmt(maxY - minY)} overall`);
  const track = Math.hypot(axles[1][0] - axles[2][0], axles[1][1] - axles[2][1]);
  top.text([minX, minY - 60], `wheel track ${fmt(track)} (dash-dot)`);
  const A = feet[0];
  top.leader([mm((A.hip[0] + A.knee[0]) / 2), mm((A.hip[1] + A.knee[1]) / 2)], 6, -22, `inner arm ${fmt(mm(d.thigh))} between axes`);
  top.leader([mm((A.knee[0] + A.ankle[0]) / 2), mm((A.knee[1] + A.ankle[1]) / 2)], 12, -14, `outer arm ${fmt(mm(d.forearm))} between axes`);
  top.leader([-mm(d.hubRadius) * 0.7, -mm(d.hubRadius) * 0.7], -8, 22, `hub ø${fmt(P.hub.dia)}; hip axes on ø${fmt(mm(2 * d.hipRadius))}`);
  const bz = mm(s.body.p[2]);
  for (const [v, lo, hi] of [[front, minX, maxX], [side, minY, maxY]] as const) {
    v.line([lo - 30, 0], [hi + 30, 0], 'o');
    for (let u = lo - 25; u < hi + 30; u += 40) v.line([u, 0], [u - 25, -25], 't');
    v.centre([0, -10], [0, maxZ + 30]);
  }
  front.dim([mm(d.hubRadius), bz - P.hub.height / 2], [mm(d.hubRadius), bz + P.hub.height / 2], 'v', 4, fmt(P.hub.height));
  front.dim([-mm(d.hubRadius), 0], [-mm(d.hubRadius), bz - P.hub.height / 2], 'v', -4, `${fmt(bz - P.hub.height / 2)} under hub`);
  front.dim([maxX, 0], [maxX, maxZ], 'v', 6, `${fmt(maxZ)} in this pose`);
  front.dim([minX, 0], [minX, bz], 'v', -6, `arms at ${fmt(bz)}`);
  side.dim([minY, 0], [maxY, 0], 'h', 6);
  let y = 22;
  sheet.text(262, y, 'PRINCIPAL DATA', 'l');
  y = sheet.table(262, y + 2, [46, 92], [
    ['Item', 'Value'],
    ['Legs', '3, at 120°'],
    ['Motors', '15: hip, elbow, shin, steering, wheel on each leg'],
    ['Hub', `ø${fmt(P.hub.dia)} x ${fmt(P.hub.height)}`],
    ['Inner / outer arm', `${fmt(mm(d.thigh))} / ${fmt(mm(d.forearm))} between axes`],
    ['Arm joints', 'vertical axes; hip ±90°, elbow 5° to 150°'],
    ['Shin travel', `${fmt(P.shin.travel)}: axle ${fmt(AXLE_HIGH)} to ${fmt(AXLE_LOW)} below the arms`],
    ['Shin', `one rod, ${fmt(SHIN_LENGTH)} from crown to top stop`],
    ['Wheels', `ø${fmt(P.wheel.dia)} x ${fmt(P.wheel.width)}, single-sided fork`],
    ['Mass, as simulated', '16.5 kg: hub 6, each leg 3.5'],
    ['Stairs', 'rise up to 200, treads 203 to 356'],
  ]);
  y += 7;
  sheet.text(262, y, 'SHADING', 'l');
  y = sheet.table(262, y + 2, [24, 114], [
    ['Shade', 'Meaning'],
    ['White', 'structure: hub, arms, joint housings, shin, fork'],
    ['Grey', 'motors, at the sizes of the candidates in prototype.md'],
    ['Dark', 'tyres; on the arms, belts or cables if any'],
  ]);
  sheet.notes(262, y + 8, [
    '1. Geometry is the simulated robot (src/core/strides.json), drawn by',
    '   tools/drawings.ts, so it changes when the design does.',
    '2. Hip motors sit inside the hub; see sheet 2.',
    '3. Joint bearings carry the arm loads; motors only give torque.',
    '4. Motor sizes are approximate, from sellers\' pages.',
    '5. The shin sticks up above the arm when its wheel is raised.',
  ]);
  return sheet;
}

// ---- Sheet 2: one leg ----

function legAssembly(): Sheet {
  const sheet = new Sheet(2, 'Leg assembly', '1:5', 'Arm drawn straight. Shin at its lowest in full lines; raised wheel in phantom.');
  const k = 1 / 5;
  sheet.text(20, 22, 'ELEVATION OF ONE LEG, HUB IN SECTION', 'l');
  const hubR = P.hub.dia / 2, hubH = P.hub.height;
  const hip = mm(d.hipRadius), knee = hip + mm(d.thigh), ankle = knee + mm(d.forearm);
  const armR = P.arm.dia / 2;
  const housingH = mm(d.housingHeight), housingR = mm(d.elbowRadius);
  const shinTopLow = -AXLE_LOW + CROWN + SHIN_LENGTH;
  const V = new View(sheet, 55, 40 + (shinTopLow + 40) * k, k);
  // Hub, in section.
  V.rect(-hubR, -hubH / 2, hubR, hubH / 2, 'f');
  V.rect(-hubR, hubH / 2 - 4, hubR, hubH / 2, 'hatch');
  V.rect(-hubR, -hubH / 2, hubR, -hubH / 2 + 4, 'hatch');
  V.centre([0, -hubH / 2 - 15], [0, hubH / 2 + 30]);
  const [hipR, hipL] = M.hip;
  V.rect(hip - hipR, hubH / 2 - 4 - hipL, hip + hipR, hubH / 2 - 4, 'm');
  V.centre([hip, -hubH / 2 - 10], [hip, hubH / 2 + 30]);
  V.rect(-hubR + 8, -hubH / 2 + 6, hip - hipR - 4, -hubH / 2 + 30, 'h');
  V.text([-hubR + 10, -hubH / 2 + 14], 'battery');
  for (const z of [-armR - 6, armR + 2]) V.rect(hip - 12, z, hip + 12, z + 4, 'hatch');
  // Arms and elbow.
  V.rect(hip + 12, -armR, knee - housingR, armR, 'f');
  V.rect(knee - housingR, -housingH / 2, knee + housingR, housingH / 2, 'f');
  const [elR, elL] = M.elbow;
  V.rect(knee - elR, housingH / 2, knee + elR, housingH / 2 + elL, 'm');
  V.centre([knee, -housingH / 2 - 10], [knee, housingH / 2 + elL + 10]);
  for (const z of [-housingH / 2 + 3, housingH / 2 - 7]) V.rect(knee - 12, z, knee + 12, z + 4, 'hatch');
  const cw = P.carriage.width / 2, ch = P.carriage.height / 2;
  V.rect(knee + housingR, -armR, ankle - cw, armR, 'f');
  // Carriage and shin motor.
  V.rect(ankle - cw, -ch, ankle + cw, ch, 'f');
  const [shR, shL] = M.shin;
  V.rect(ankle + cw, -shR, ankle + cw + shL, shR, 'm');
  V.centre([ankle + cw - 10, 0], [ankle + cw + shL + 8, 0]);
  // Shin at its lowest.
  const side = P.shin.side / 2;
  const crownV = -AXLE_LOW + CROWN;
  V.rect(ankle - side, crownV, ankle + side, shinTopLow, 'f');
  V.rect(ankle - side - 4, shinTopLow, ankle + side + 4, shinTopLow + 8, 'f');
  V.centre([ankle, shinTopLow + 20], [ankle, -AXLE_LOW - P.wheel.dia / 2 - 10]);
  // Steering motor, fork and wheel.
  const [stR, stL] = M.steer;
  V.rect(ankle - stR, crownV, ankle + stR, crownV + stL, 'm');
  V.rect(ankle - 24, crownV - 8, ankle + 24, crownV, 'f');
  V.circle([ankle, -AXLE_LOW], P.wheel.dia / 2, 'k');
  V.circle([ankle, -AXLE_LOW], P.wheel.dia / 2 - 12, 'f');
  V.circle([ankle, -AXLE_LOW], M.drive[0], 'm');
  V.cross([ankle, -AXLE_LOW], P.wheel.dia / 2 + 5);
  const ground = -AXLE_LOW - P.wheel.dia / 2;
  V.line([ankle - 130, ground], [ankle + 110, ground], 'o');
  for (let u = ankle - 125; u < ankle + 110; u += 10) V.line([u, ground], [u - 8, ground - 8], 't');
  // Shin at its highest, in phantom.
  const crownHigh = -AXLE_HIGH + CROWN;
  V.circle([ankle, -AXLE_HIGH], P.wheel.dia / 2, 'p');
  V.rect(ankle - stR, crownHigh, ankle + stR, crownHigh + stL, 'p');
  // Dimensions.
  const over = housingH / 2 + elL + 25;
  V.dim([0, over], [hip, over], 'h', -2);
  V.dim([hip, over], [knee, over], 'h', -2, fmt(mm(d.thigh)));
  V.dim([knee, over], [ankle, over], 'h', -2, fmt(mm(d.forearm)));
  V.dim([ankle + cw + shL, 0], [ankle + cw + shL, -AXLE_HIGH], 'v', 6, `${fmt(AXLE_HIGH)} highest`);
  V.dim([ankle + cw + shL, 0], [ankle + cw + shL, -AXLE_LOW], 'v', 14, `${fmt(AXLE_LOW)} lowest`);
  V.dim([ankle - side, crownV], [ankle - side, shinTopLow], 'v', -8, `shin ${fmt(SHIN_LENGTH)}`);
  V.leader([ankle - side - 4, shinTopLow + 8], -30, -4, `raised, its top is ${fmt(crownHigh + SHIN_LENGTH)} above the arm`);
  V.dim([ankle - cw, -AXLE_LOW], [ankle - cw, ground], 'v', -30, fmt(P.wheel.dia / 2));
  // Balloons, keyed to the parts list.
  V.balloon(1, [-hubR + 30, hubH / 2 - 2], -6, -12);
  V.balloon(2, [hip - 20, hubH / 2 - 15], -4, -16);
  V.balloon(3, [hip + 10, armR + 4], 12, -14);
  V.balloon(4, [(hip + knee) / 2, -armR], 0, 10);
  V.balloon(5, [knee + elR, housingH / 2 + elL / 2], 8, -10);
  V.balloon(6, [knee, -housingH / 2], 0, 10);
  V.balloon(7, [(knee + ankle) / 2, -armR], 0, 10);
  V.balloon(8, [ankle - cw, -ch + 10], -12, 8);
  V.balloon(9, [ankle + cw + shL / 2, -shR], 4, 10);
  V.balloon(10, [ankle + side, -AXLE_LOW / 2], 10, 0);
  V.balloon(11, [ankle + stR, crownV + stL / 2], 10, -2);
  V.balloon(12, [ankle + 20, crownV - 6], 14, 4);
  V.balloon(13, [ankle - 40, -AXLE_LOW - 20], -10, 6);
  V.balloon(14, [ankle + side + 4, shinTopLow + 4], 10, -2);
  let y = 22;
  sheet.text(228, y, 'PARTS LIST, ONE LEG (proposals; see docs/engineering.md)', 'l');
  y = sheet.table(228, y + 2, [7, 38, 92, 15], [
    ['#', 'Part', 'Proposal', 'Mass g'],
    ['1', 'Hub frame (shared)', '2 plates, 3 mm Al or CF, on standoffs', 'hub'],
    ['2', 'Hip motor', 'RobStride 02, axis vertical, inside the hub', 'hub'],
    ['3', 'Hip bearings', 'angular-contact pair or a crossed roller', 'hub'],
    ['4', 'Inner arm', '60 x 30 x 2 Al box (deep, for stiffness)', '210'],
    ['5', 'Elbow motor', 'RobStride 05, direct or by a 2:1 belt', '190'],
    ['6', 'Elbow joint', 'housing, 2 bearings 50 apart, tube clamps', '200'],
    ['7', 'Outer arm', 'as 4', '230'],
    ['8', 'Carriage', 'Al block, 2 guide blocks 80 apart (sheet 3)', '350'],
    ['9', 'Shin motor', 'CubeMars AK60-6 with an m1 z40 pinion', '400'],
    ['10', 'Shin', '30 x 30 x 2 Al tube with guide rail and rack', '500'],
    ['11', 'Steering motor', 'not chosen; 0.4 kg guess, hollow shaft', '400'],
    ['12', 'Fork', 'single-sided, 8 mm Al plate, ø12 axle', '120'],
    ['13', 'Wheel', 'RobStride 05 as its hub, PU tyre ø120 x 30', '350'],
    ['14', 'Top stop, brake', 'bumper; brake or counterbalance to choose', '80'],
    ['', 'Wiring, slip ring, screws', '', '250'],
    ['', 'One leg, outside the hub', 'the simulation assumes 3500', '3280'],
  ]);
  sheet.notes(228, y + 8, [
    '1. Every arm joint turns about a vertical axis and needs its own pair of',
    '   bearings for the bending; the motor only adds torque.',
    '2. The shin slides through the carriage on a guide (sheet 3). With steering',
    '   at the wheel the shin doesn\'t turn, so it can be square and carry a rail.',
    '3. The wheel motor\'s wires cross the steering joint: slip ring, or limit turns.',
    '4. The shin must not drop when power is lost: brake or counterbalance.',
  ]);
  return sheet;
}

// ---- Sheet 3: shin and carriage ----

function shinDetail(): Sheet {
  const sheet = new Sheet(3, 'Shin, carriage and wheel', '1:2', 'Long parts broken to fit. Shin at its lowest.');
  const k = 1 / 2;
  sheet.text(20, 22, 'SIDE ELEVATION, ARM TO THE LEFT', 'l');
  sheet.text(170, 22, 'SECTION A-A, THROUGH THE CARRIAGE, FROM ABOVE', 'l');
  const s = P.shin.side / 2;
  const cw = P.carriage.width / 2, ch = P.carriage.height / 2;
  const [shR, shL] = M.shin;
  const [stR, stL] = M.steer;
  const wheelR = P.wheel.dia / 2;
  const pitchR = (P.pinion.module * P.pinion.teeth) / 2;
  const V = new View(sheet, 90, 32 + (ch + 70) * k, k);
  V.rect(-cw - 60, -P.arm.dia / 2, -cw, P.arm.dia / 2, 'f');
  V.breakAt(-cw - 64, -cw - 56, 0);
  V.rect(-cw, -ch, cw, ch, 'f');
  // Rail on the arm side of the shin, guide blocks; rack on the outer side, pinion.
  const top = ch + 60;
  V.rect(-s, -ch - 60, s, top, 'f');
  V.rect(-s - 4, top, s + 4, top + 8, 'f');
  V.rect(-s - 5, -ch - 50, -s, top - 6, 'm');
  for (const v of [-P.carriage.blockSpan / 2, P.carriage.blockSpan / 2]) V.rect(-s - 14, v - 15, -s - 5, v + 15, 'hatch');
  V.rect(s, -ch - 50, s + 8, top - 6, 'm');
  for (let v = -ch - 48; v < top - 6; v += 3.14) V.line([s + 8, v], [s + 9.5, v + 1], 't');
  const pc: P2 = [s + 8 + pitchR, 0];
  V.circle(pc, pitchR, 'f');
  V.circle(pc, pitchR + 1, 'h');
  V.cross(pc, pitchR + 6);
  V.circle(pc, shR, 'h');
  V.breakAt(-s, s, -ch - 60);
  // Lower end: crown, steering motor, fork, wheel.
  const lowTop = -ch - 80;
  V.rect(-s, lowTop - 60, s, lowTop, 'f');
  V.breakAt(-s, s, lowTop);
  const crown = lowTop - 60;
  V.rect(-stR, crown, stR, crown + stL, 'm');
  V.rect(-26, crown - 10, 26, crown, 'f');
  const axleV = crown - CROWN;
  V.poly([[-26, crown - 10], [-10, axleV + 8], [10, axleV + 8], [26, crown - 10]], 'h');
  V.circle([0, axleV], wheelR, 'k');
  V.circle([0, axleV], wheelR - 12, 'f');
  V.circle([0, axleV], M.drive[0], 'm');
  V.cross([0, axleV], wheelR + 6);
  V.centre([0, top + 15], [0, axleV - wheelR - 8]);
  // Section line A-A.
  V.line([-cw - 22, 0], [-cw - 10, 0], 'g');
  V.line([pc[0] + pitchR + 12, 0], [pc[0] + pitchR + 24, 0], 'g');
  V.text([-cw - 24, 1.5], 'A', 'l', 'end');
  V.text([pc[0] + pitchR + 26, 1.5], 'A', 'l');
  V.dim([-cw, ch], [cw, ch], 'h', -5, fmt(P.carriage.width));
  V.dim([-cw, -ch], [-cw, ch], 'v', -36, fmt(P.carriage.height));
  V.dim([-s - 14, -P.carriage.blockSpan / 2], [-s - 14, P.carriage.blockSpan / 2], 'v', -6, `${P.carriage.blockSpan}`);
  V.dim([pc[0] - pitchR, -pitchR], [pc[0] + pitchR, -pitchR], 'h', 6, `p.c.d. ${2 * pitchR}`);
  V.dim([0, crown], [0, axleV], 'v', wheelR * k + 6, fmt(CROWN));
  V.dim([-wheelR, axleV - wheelR], [wheelR, axleV - wheelR], 'h', 5, `ø${fmt(P.wheel.dia)}`);
  V.leader([-s - 3, top - 20], -14, -8, 'MGN9 rail, bonded and screwed');
  V.leader([s + 4, top - 20], 12, -10, 'rack m1, 10 x 10');
  V.leader([-s - 10, -P.carriage.blockSpan / 2], -22, 14, '2 x MGN9H block, preloaded');
  V.leader([s, ch + 20], 30, -4, `shin ${P.shin.side} x ${P.shin.side} x ${P.shin.wall}, 6063-T6`);
  V.leader([0, top + 8], 12, -5, 'top stop, rubber bumper');
  V.leader([pc[0] + shR * 0.7, shR * 0.7], 10, -8, 'AK60-6 behind, dashed');
  V.leader([stR, crown + stL / 2], 16, 0, 'steering motor, hollow shaft');
  V.leader([-26, crown - 5], -10, 6, 'crossed-roller bearing');
  V.leader([-16, axleV + 20], -20, 8, 'single-sided fork, ø12 axle');
  V.leader([M.drive[0] * 0.7, axleV - M.drive[0] * 0.7], 30, 18, 'RobStride 05 as the wheel hub');
  V.leader([wheelR * 0.7, axleV + wheelR * 0.7], 26, -4, 'PU tyre, 30 wide');
  V.text([s + 12, lowTop - 14], `(shin broken; ${fmt(SHIN_LENGTH)} long in all)`);
  // Section A-A, at 1:1, looking down; u across as above, w along the arm's side.
  const S = new View(sheet, 250, 112, 1);
  S.rect(-cw, -cw * 0.8, cw, cw * 0.8, 'f');
  S.rect(-cw - 40, -P.arm.dia / 2, -cw, P.arm.dia / 2, 'f');
  S.breakAt(-cw - 44, -cw - 36, 0);
  S.rect(-s, -s, s, s, 'hatch');
  S.rect(-s + P.shin.wall, -s + P.shin.wall, s - P.shin.wall, s - P.shin.wall, 'f');
  S.rect(-s - 5, -4.5, -s, 4.5, 'm');
  S.rect(-s - 14, -10, -s - 5, 10, 'hatch');
  S.rect(s, -5, s + 10, 5, 'm');
  S.rect(s + 10, -7.5, s + 10 + 2 * pitchR, 7.5, 'f');
  S.rect(s + 10 + pitchR - 6, 7.5, s + 10 + pitchR + 6, 17.5, 'f');
  S.rect(s + 10 + pitchR - shR, 17.5, s + 10 + pitchR + shR, 17.5 + shL, 'm');
  S.centre([s + 10 + pitchR, -14], [s + 10 + pitchR, 17.5 + shL + 6]);
  S.cross([0, 0], s + 10);
  S.dim([-s, -s], [s, -s], 'h', 14, `${P.shin.side}`);
  S.dim([-cw, cw * 0.8], [cw, cw * 0.8], 'h', -6, fmt(P.carriage.width));
  S.leader([s + 10 + pitchR + shR, 17.5 + shL / 2], 8, 0, 'AK60-6');
  S.leader([s + 10 + pitchR * 1.6, -6], 10, 10, 'pinion');
  S.leader([s + 6, 4], 4, -24, 'rack');
  S.leader([-s - 3, 4], -4, -26, 'rail');
  S.leader([-s - 12, -8], -18, 22, 'guide block');
  S.leader([-cw - 24, -P.arm.dia / 2], -4, 14, 'outer arm');
  let y = 168;
  sheet.text(170, y, 'CHOICES TO TRY ON THE RIG (sheet 4)', 'l');
  y = sheet.table(170, y + 2, [24, 50, 54, 50], [
    ['Function', 'As drawn', 'Alternative', 'Limit from the simulation'],
    ['Shin drive', 'rack m1, pinion z40 on AK60-6', 'steel cable or belt, omega loop', 'at least 200 N/mm, play 0.5 mm'],
    ['Shin guide', 'MGN9 rail on a square tube', 'round CF tube in 2 plain bushes', 'none yet'],
    ['Shin tube', '30 x 30 x 2 Al, 0.6 kg/m', 'ø30 CF tube, about 0.3 kg/m', 'bending not simulated'],
    ['Steering', 'motor on the crown', 'at the carriage; shin splined', 'at least 10 N·m/rad, play 4°'],
    ['Wheel drive', 'RobStride 05 as the hub', 'a lighter hub motor', '4 N·m, about 25 ms response'],
  ]);
  sheet.text(172, y + 6, 'Shin bending, 67 N sideways at the tyre (the wheel\'s 4 N·m), tyre 550 mm below the lower guide block: 4.1 mm for', 's');
  sheet.text(172, y + 10, '25 x 25 x 1.5 Al, 1.8 for 30 x 30 x 2 Al or ø30 x 2 CF; fully lowered (871 mm), 7.3 for 30 x 30 x 2. The simulation', 's');
  sheet.text(172, y + 14, 'treats the shin and arms as rigid in bending: check before choosing. See docs/engineering.md.', 's');
  return sheet;
}

// ---- Sheet 4: the single-leg test rig ----

function testRig(): Sheet {
  const sheet = new Sheet(4, 'Single-leg test rig (shin only)', '1:10', 'Frame of 40 x 40 aluminium extrusion. The sled carries the carriage and weights.');
  const k = 1 / 10;
  sheet.text(20, 22, 'FRONT ELEVATION', 'l');
  sheet.text(130, 22, 'SIDE ELEVATION', 'l');
  const ext = 40, H = 1600, W = 700, D = 600;
  const F = new View(sheet, 75, 210, k);
  F.rect(-W / 2, 0, W / 2, ext, 'f');
  F.rect(-W / 2, H - ext, W / 2, H, 'f');
  for (const u of [-W / 2, W / 2 - ext]) F.rect(u, ext, u + ext, H - ext, 'f');
  for (const u of [-W / 2 + ext, W / 2 - ext - 8]) F.rect(u, 250, u + 8, H - 100, 'm');
  // The sled: its arm stub puts the arm 60 mm above the sled's bottom edge.
  const sledV = 1000, sledH = 220;
  F.rect(-W / 2 + ext + 8, sledV, W / 2 - ext - 8, sledV + sledH, 'f');
  F.rect(-12, sledV + sledH, 12, sledV + sledH + 200, 'f');
  for (let i = 0; i < 4; i++) F.rect(-110, sledV + sledH + 10 + i * 25, 110, sledV + sledH + 30 + i * 25, 'm');
  const armV = sledV + 60;
  const axleV = armV - AXLE_LOW;
  const ground = axleV - P.wheel.dia / 2;
  F.rect(-P.shin.side / 2, axleV + CROWN, P.shin.side / 2, axleV + CROWN + SHIN_LENGTH, 'f');
  F.rect(-P.carriage.width / 2, armV - P.carriage.height / 2, P.carriage.width / 2, armV + P.carriage.height / 2, 'f');
  F.rect(-M.steer[0], axleV + CROWN, M.steer[0], axleV + CROWN + M.steer[1], 'm');
  F.rect(-P.wheel.width / 2, axleV - P.wheel.dia / 2, P.wheel.width / 2, axleV + P.wheel.dia / 2, 'k');
  F.rect(-160, ext, 160, ground - 20, 'f');
  F.rect(-150, ground - 20, 150, ground, 'hatch');
  F.rect(170, ext, 300, ground + 150, 'p');
  F.circle([-W / 2 + ext / 2, sledV + sledH / 2], 10, 'f');
  F.rect(-30, H - ext - 40, 30, H - ext, 'm');
  F.line([0, H - ext - 40], [0, sledV + sledH + 200], 'h');
  F.dim([-W / 2, 0], [W / 2, 0], 'h', 6);
  F.dim([W / 2, 0], [W / 2, H], 'v', 6);
  F.dim([W / 2 - ext, 250], [W / 2 - ext, H - 100], 'v', 14, `rails ${H - 350}`);
  F.dim([-W / 2 + ext, ground], [-W / 2 + ext, armV], 'v', -18, `${fmt(armV - ground)} arm to floor`);
  F.dim([300, ground], [300, ground + 150], 'v', 3, '50 to 200');
  F.balloon(1, [-W / 2 + 20, 600], -12, 0);
  F.balloon(2, [-W / 2 + ext + 4, 700], 12, -6);
  F.balloon(3, [-200, sledV + 40], -10, 16);
  F.balloon(4, [80, sledV + sledH + 60], 14, -6);
  F.balloon(5, [P.carriage.width / 2, armV], 16, -4);
  F.balloon(6, [P.shin.side / 2, armV - 350], 14, 0);
  F.balloon(7, [P.wheel.width / 2, axleV], 16, 4);
  F.balloon(8, [-100, ground - 10], -12, 10);
  F.balloon(9, [240, ground + 100], 12, -10);
  F.balloon(10, [-W / 2 + ext / 2, sledV + sledH / 2], -12, -6);
  F.balloon(11, [20, H - ext - 20], 14, -6);
  // Side elevation.
  const S = new View(sheet, 185, 210, k);
  S.rect(-D / 2, 0, D / 2, ext, 'f');
  S.rect(-D / 2, H - ext, D / 2 - 250, H, 'f');
  S.rect(-D / 2, ext, -D / 2 + ext, H - ext, 'f');
  S.poly([[-D / 2 + ext, 520], [-D / 2 + 300, ext]], 'o', false);
  S.rect(-D / 2 + ext, sledV, -D / 2 + ext + 120, sledV + sledH, 'f');
  const armU = -D / 2 + ext + 120;
  S.rect(armU, armV - P.arm.dia / 2, armU + 150, armV + P.arm.dia / 2, 'f');
  const cu = armU + 150 + P.carriage.width / 2;
  S.rect(cu - P.carriage.width / 2, armV - P.carriage.height / 2, cu + P.carriage.width / 2, armV + P.carriage.height / 2, 'f');
  S.rect(cu + P.carriage.width / 2, armV - 40, cu + P.carriage.width / 2 + 40, armV + 40, 'm');
  S.rect(cu - P.shin.side / 2, axleV + CROWN, cu + P.shin.side / 2, axleV + CROWN + SHIN_LENGTH, 'f');
  S.circle([cu, axleV], P.wheel.dia / 2, 'k');
  S.rect(cu - 160, ext, cu + 160, ground - 20, 'f');
  S.rect(cu - 150, ground - 20, cu + 150, ground, 'hatch');
  S.rect(cu + 70, ground, cu + 110, ground + 110, 'p');
  S.leader([cu + 110, ground + 80], 8, -6, 'jack and load cell');
  S.leader([cu + 110, ground + 80], 8, -2.5, '(stiffness test)');
  S.dim([-D / 2, 0], [D / 2, 0], 'h', 6);
  S.dim([armU, armV + 40], [cu, armV + 40], 'h', -3, `arm stub ${fmt(cu - armU)}`);
  let y = 22;
  sheet.text(262, y, 'PARTS', 'l');
  y = sheet.table(262, y + 2, [7, 36, 95], [
    ['#', 'Part', 'Proposal'],
    ['1', 'Frame', '40 x 40 extrusion, corner brackets, diagonal braces'],
    ['2', 'Vertical guide', `2 x MGN15 rail, ${H - 350} long, 4 blocks`],
    ['3', 'Sled', '10 mm Al plate; carries a third to a half of the robot'],
    ['4', 'Weights', 'gym plates on a post, 3 to 10 kg'],
    ['5', 'Carriage, arm stub', 'as sheet 3, on 150 mm of outer arm'],
    ['6', 'Shin, shin motor', 'as sheet 3'],
    ['7', 'Steering, wheel', 'as sheet 3'],
    ['8', 'Force plate', '4 load cells under a plate, read at 1 kHz'],
    ['9', 'Step blocks', 'plywood, 50, 100, 150 and 200 high'],
    ['10', 'Lock pins', 'hold the sled at set heights'],
    ['11', 'Draw-wire sensor', 'sled height; motor encoders as well'],
    ['', 'Safety', 'end buffers, catch strap, e-stop on motor power'],
  ]);
  y += 7;
  sheet.text(262, y, 'TESTS', 'l');
  y = sheet.table(262, y + 2, [40, 98], [
    ['Test', 'How'],
    ['Shin stiffness, play', 'sled locked; jack loads the axle to ±150 N; dial gauge'],
    ['Lift with weight', 'wheel on the plate; the shin lifts sled and weights'],
    ['Fast lift, wheel up', 'sled locked; 0.75 m/s over 0.5 m, as in the climb'],
    ['Step up and down', 'wheel onto the blocks: speed, overshoot, force'],
    ['Steering', 'torque arm on the wheel: stiffness, play, response'],
    ['Wheel response', 'torque steps with the wheel on the plate; aim 25 ms'],
    ['Power loss', 'cut power under load: how fast the sled drops'],
    ['Heat', 'repeat the climb\'s shin profile for 10 minutes'],
  ]);
  sheet.text(264, y + 6, 'Results go back into the simulation (links, gains and strengths in', 's');
  sheet.text(264, y + 10, 'src/core/physics-sim.ts) to check that it still climbs.', 's');
  return sheet;
}

await initCollision();
mkdirSync(OUT, { recursive: true });
const sheets = [['1-general-arrangement', generalArrangement()], ['2-leg-assembly', legAssembly()], ['3-shin-and-carriage', shinDetail()], ['4-shin-test-rig', testRig()]] as const;
for (const [name, sheet] of sheets) writeFileSync(`${OUT}/${name}.svg`, sheet.toString());
console.log(`Shin ${SHIN_LENGTH} mm long, ${fmt(P.shin.travel)} mm of travel; ${sheets.length} sheets in ${OUT}`);
