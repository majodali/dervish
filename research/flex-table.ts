// What the arms, bearings and shin give at the wheel, by beam theory (compliance() in physics-sim.ts), over the poses of a climb.
// Prints, for each arm section and bearing stiffness, the median and softest vertical stiffness at the carriage (N/mm), and the
// sideways stiffness at the tyre with the shin at half reach (N/mm).
import { COURSES } from '../src/core/courses';
import { box, DRAFT_FLEX, series, tube, type Flex } from '../src/core/flex';
import { legPoints } from '../src/core/kinematics';
import { compliance } from '../src/core/physics-sim';
import { makePlan } from '../src/core/plan';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';
await initCollision();
const plan = makePlan(COURSES['Up the stairs' as never] as never, strides), d = strides.design;
const poses = plan.poses.filter((_, i) => i % 5 === 0).map((p) => p.state);
const arms = [box(40, 20, 2), tube(36, 1.5), box(50, 25, 2), tube(50, 2), box(60, 30, 2), box(60, 30, 3), box(80, 40, 2)];
const q = (a: number[], f: number) => { const b = [...a].sort((x, y) => x - y); return b[Math.floor(f * (b.length - 1))]; };
const rows: string[] = [];
for (const joint of [1e12, 100000, 30000, 10000]) for (const arm of arms) {
  const f: Flex = { ...DRAFT_FLEX, arm, joint: { stiffness: joint, play: 0 } };
  const down: number[] = [], twistShare: number[] = [], side: number[] = [];
  for (const s of poses) for (let k = 0; k < 3; k++) {
    const p = legPoints(d, s, k);
    const C = compliance(p.hip, p.knee, p.ankle, [1, 0, 0], [0, 1, 0], [0, 0, 1], f, 0.55);
    down.push(1 / C[0][0] / 1000);
    const noTwist = compliance(p.hip, p.knee, p.ankle, [1, 0, 0], [0, 1, 0], [0, 0, 1], { ...f, arm: { ...arm, twist: 1e15 } }, 0.55);
    twistShare.push(1 - noTwist[0][0] / C[0][0]);
    // A sideways push at the tyre, 0.55 m below the carriage, tilts it: the worse of the two directions.
    side.push(1 / (Math.max(C[1][1], C[2][2]) * 0.55 ** 2) / 1000);
  }
  rows.push(`| ${joint >= 1e12 ? 'rigid' : joint} | ${arm.name} | ${(2 * arm.kgPerM * (d.thigh + d.forearm)).toFixed(2)} | ${q(down, 0.5).toFixed(0)} | ${q(down, 0).toFixed(0)} | ${(100 * q(twistShare, 0.5)).toFixed(0)}% | ${q(side, 0.5).toFixed(0)} |`);
}
console.log('| Bearings, N m/rad | Arm | Arms kg per leg | Down, median N/mm | Down, softest | Share from twist | Sideways at tyre N/mm |');
console.log('|---|---|---|---|---|---|---|');
console.log(rows.join('\n'));
console.log('shin alone sideways at tyre, 0.55 m:', (3 * DRAFT_FLEX.shin.up / 0.55 ** 3 / 1000).toFixed(1), 'N/mm; with guide', (series(3 * DRAFT_FLEX.shin.up / 0.55, DRAFT_FLEX.guide.stiffness) / 0.55 ** 2 / 1000).toFixed(1));
