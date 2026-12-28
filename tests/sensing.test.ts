import { describe, expect, it } from 'vitest';
import type { Senses } from '../src/core/driver';
import { ERRORLESS, REALISTIC, Sensors, parseSensing } from '../src/core/sensing';

const legs = [0, 1, 2].map(() => ({ yaw: 0.1, hip: 0, knee: 0, elbow: -1, slide: 0.5, steer: 0 }));
const at = (t: number, v = 0.3): Senses => ({
  body: { p: [v * t, 0, 0.88], yaw: 0, pitch: 0, roll: 0 }, legs, touching: [true, true, false], velocity: [v, 0, 0], tipping: [0, 0],
});

describe('sensing', () => {
  it('gives back exactly what the simulation knows when errorless', () => {
    const s = new Sensors(ERRORLESS, 3);
    for (let i = 0; i < 50; i++) expect(s.read(at(i / 120), 1 / 120, [100, 100, 0])).toEqual(at(i / 120));
  });

  it('carries a late reading forward by its speed', () => {
    const s = new Sensors({ ...ERRORLESS, delay: 2 / 120 }, 3);
    let seen = at(0);
    for (let i = 0; i < 10; i++) seen = s.read(at(i / 120), 1 / 120);
    expect(seen.body.p[0]).toBeCloseTo(at(9 / 120).body.p[0], 9);
    expect(seen.touching).toEqual([true, true, false]);
  });

  it('keeps the position estimate within millimetres when cameras correct it, and lets it drift without them', () => {
    const rms = (sensing: typeof REALISTIC) => {
      let sum = 0;
      for (let seed = 1; seed <= 20; seed++) {
        const s = new Sensors(sensing, seed);
        for (let i = 0; i < 120 * 30; i++) s.read(at(i / 120), 1 / 120);
        sum += s.error[0] ** 2 + s.error[1] ** 2;
      }
      return Math.sqrt(sum / 20);
    };
    expect(rms(REALISTIC)).toBeLessThan(0.008);
    expect(rms({ ...REALISTIC, fixRate: 0 })).toBeGreaterThan(0.03);
  });

  it('counts a wheel as down only once it carries enough', () => {
    const s = new Sensors({ ...ERRORLESS, touchAt: 10 }, 3);
    expect(s.read(at(0), 1 / 120, [5, 50, 0]).touching).toEqual([false, true, false]);
  });

  it('reads settings', () => {
    expect(parseSensing(undefined)).toBeUndefined();
    expect(parseSensing('real')).toEqual(REALISTIC);
    expect(parseSensing('none,delay:0.01')).toEqual({ ...ERRORLESS, delay: 0.01 });
    expect(parseSensing('real,x2')!.drift).toBeCloseTo(2 * REALISTIC.drift);
    expect(parseSensing('real,x2')!.fixRate).toBe(REALISTIC.fixRate);
    expect(() => parseSensing('real,wobble:1')).toThrow();
  });
});
