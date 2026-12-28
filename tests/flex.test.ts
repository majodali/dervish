import { describe, expect, it } from 'vitest';
import { box, DRAFT_FLEX, scaleFlex, tube, type Flex } from '../src/core/flex';
import { compliance } from '../src/core/physics-sim';
import type { Vec3 } from '../src/core/math';

const [x, y, z]: Vec3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const stiff = 1e15;
const only = (f: Partial<Flex>): Flex => ({ ...DRAFT_FLEX, joint: { stiffness: stiff, play: 0 }, guide: { stiffness: stiff, play: 0 }, shin: { ...DRAFT_FLEX.shin, up: stiff }, ...f });

describe('flex', () => {
  it('gives the textbook sections', () => {
    // 60 high x 30 wide x 2 aluminium: I = (30 * 60^3 - 26 * 56^3) / 12 mm^4.
    expect(box(60, 30, 2).up).toBeCloseTo(69e9 * 159499.3e-12, -1);
    expect(tube(36, 1.5).up).toBeCloseTo(110e9 * ((Math.PI * (36 ** 4 - 33 ** 4)) / 64) * 1e-12, -1);
  });

  it('bends a straight arm as a cantilever', () => {
    const f = only({});
    const C = compliance([0, 0, 0], [0.2, 0, 0], [0.45, 0, 0], x, y, z, f, 0.5);
    // Two pieces in line act as one cantilever 0.45 m long: L^3 / 3EI down, L^2 / 2EI tilt about y.
    expect(C[0][0]).toBeCloseTo(0.45 ** 3 / (3 * f.arm.up), 10);
    expect(Math.abs(C[0][2])).toBeCloseTo(0.45 ** 2 / (2 * f.arm.up), 9);
    expect(C[1][1]).toBeCloseTo(0.45 / f.arm.twist, 9);
  });

  it('twists the first arm when the second is folded', () => {
    const f = only({});
    const C = compliance([0, 0, 0], [0.2, 0, 0], [0.2, 0.25, 0], x, y, z, f, 0.5);
    const down = 0.2 ** 3 / (3 * f.arm.up) + 0.25 ** 3 / (3 * f.arm.up) + (0.25 ** 2 * 0.2) / f.arm.twist;
    expect(C[0][0]).toBeCloseTo(down, 10);
  });

  it('adds the shin and the bearings in series', () => {
    const rigid = compliance([0, 0, 0], [0.2, 0, 0], [0.45, 0, 0], x, y, z, only({}), 0.5);
    const shin = compliance([0, 0, 0], [0.2, 0, 0], [0.45, 0, 0], x, y, z, only({ shin: DRAFT_FLEX.shin }), 0.5);
    expect(shin[1][1] - rigid[1][1]).toBeCloseTo(0.5 / (3 * DRAFT_FLEX.shin.up), 9);
    const joints = compliance([0, 0, 0], [0.2, 0, 0], [0.45, 0, 0], x, y, z, only({ joint: { stiffness: 1e4, play: 0 } }), 0.5);
    expect(joints[0][0] - rigid[0][0]).toBeCloseTo((0.45 ** 2 + 0.25 ** 2) / 1e4, 9);
  });

  it('scales every stiffness, so the carriage gives that much less', () => {
    const q: Vec3[] = [[0, 0, 0], [0.2, 0, 0], [0.2, 0.25, 0]];
    const C1 = compliance(q[0], q[1], q[2], x, y, z, DRAFT_FLEX, 0.5);
    const C2 = compliance(q[0], q[1], q[2], x, y, z, scaleFlex(DRAFT_FLEX, 2, 0.01), 0.5);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) expect(C2[i][j]).toBeCloseTo(C1[i][j] / 2, 12);
    expect(scaleFlex(DRAFT_FLEX, 2, 0.01).joint.play).toBe(0.01);
  });
});
