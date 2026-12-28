import { describe, expect, it } from 'vitest';
import { follow, run, type Policy } from '../src/core/learned';
import { legPoints, type RobotState } from '../src/core/kinematics';
import { strides } from '../src/core/stride-set';

const d = strides.design;
const legs = [
  { yaw: -0.65, hip: 0, knee: 0, elbow: -1.32, slide: 0.49, steer: 3.19 },
  { yaw: -1.1, hip: 0, knee: 0, elbow: -2.22, slide: 0.71, steer: 3.25 },
  { yaw: 1.26, hip: 0, knee: 0, elbow: -2.23, slide: 0.71, steer: -0.72 },
];
const policy: Policy = {
  mean: [0, 0], std: [1, 2], layers: [{ w: [[1, -1], [0.5, 0.5]], b: [0, -1] }, { w: [[1, 1]], b: [0.25] }],
  activation: 'elu', scale: [0.1, 0.1, 0.1, 4, 0.5], hubScale: [0.3, 0.3, 0.5], liftedArms: 0.3, rate: 120,
};

describe('learned driver', () => {
  it('runs the network: scaled input, ELU between layers', () => {
    // Input (1, 2) scales to (1, 1); layer 1 gives (0, 0); ELU (0, 0); layer 2 gives 0.25.
    expect(run(policy, [1, 2])[0]).toBeCloseTo(0.25, 12);
  });

  it('moves a standing leg\'s arms so that its wheel stays where it rolls, as the hub moves', () => {
    const a = new Array(18).fill(0);
    a[5 * 1 + 4] = 1; // leg 1 rolls at 0.5 m/s
    a[15] = 0.5; // the hub goes ahead at 0.15 m/s
    a[17] = -0.4; // and turns at -0.2 rad/s
    const c = follow(d, policy, legs, 0, a);
    // Move the joints for a moment; in the hub's axes the axle must move as rolling, less the hub's own motion, does.
    const h = 1e-6;
    const at = (j: RobotState['legs']) => legPoints(d, { body: { p: [0, 0, 0], yaw: 0, pitch: 0, roll: 0 }, legs: j }, 1);
    const before = at(legs);
    const after = at(legs.map((j, k) => ({ ...j, yaw: j.yaw + c[k].yaw * h, elbow: j.elbow + c[k].elbow * h })));
    const v = [0, 1].map((i) => (after.axle[i] - before.axle[i]) / h);
    // Rolling is along axle x up; the hub's turning w carries a point at (px, py) along w x p = w (-py, px).
    const rolling = [before.axleDir[1], -before.axleDir[0]].map((x) => x * 0.5);
    const [px, py] = before.axle;
    const w = -0.2;
    expect(v[0]).toBeCloseTo(rolling[0] - 0.15 - w * -py, 5);
    expect(v[1]).toBeCloseTo(rolling[1] - 0 - w * px, 5);
    // The lifted leg's arms only do what they are told, and the drive is the rim speed.
    expect(c[0].yaw).toBe(0);
    expect(c[1].drive).toBeCloseTo(0.5, 12);
  });
});
