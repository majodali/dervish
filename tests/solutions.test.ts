import { existsSync, mkdirSync, mkdtempSync, readFileSync, readdirSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { afterEach, beforeEach, describe, expect, test } from 'vitest';
import { defaultDesign } from '../src/core/design';
import { defaultGait } from '../src/core/gait';
import { isSolution, nameProblem, parseSolution, type Solution } from '../src/core/solution';
import { defaultStairs } from '../src/core/stairs';
import { solutionStore } from '../tools/solution-store';

const make = (thigh = 0.3): Solution =>
  ({ version: 1, design: { ...defaultDesign(), thigh }, stairs: defaultStairs(), gait: defaultGait() });

let root: string;
let store: ReturnType<typeof solutionStore>;
beforeEach(() => {
  root = mkdtempSync(join(tmpdir(), 'dervish-'));
  mkdirSync(join(root, 'base'));
  writeFileSync(join(root, 'base', 'Start.json'), JSON.stringify(make()));
  store = solutionStore(root);
});
afterEach(() => rmSync(root, { recursive: true, force: true }));

describe('solutions', () => {
  test('every base solution in the project is complete', () => {
    const files = readdirSync('solutions/base');
    expect(files.length).toBeGreaterThan(0);
    for (const f of files) expect(parseSolution(JSON.parse(readFileSync(join('solutions/base', f), 'utf8'))), f).not.toBeNull();
  });

  test('saves every parameter and reads it back', () => {
    store.save('Mine', make(0.41), null);
    expect(store.list()).toEqual([{ name: 'Mine', solution: make(0.41) }]);
  });

  test('a new solution cannot replace a base or saved one, whatever the capitals', () => {
    store.save('Mine', make(), null);
    expect(() => store.save('mine', make(), null)).toThrow(/already/);
    expect(() => store.save('START', make(), null)).toThrow(/already/);
  });

  test('saving over a solution someone else changed is refused and leaves it alone', () => {
    store.save('Mine', make(0.3), null);
    store.save('Mine', make(0.35), make(0.3)); // the other tab
    expect(() => store.save('Mine', make(0.4), make(0.3))).toThrow(/changed elsewhere/);
    expect(store.list()[0].solution).toEqual(make(0.35));
  });

  test('a file from before the hub path was added still opens, saves and is otherwise unchanged', () => {
    const { hub: _, ...oldGait } = defaultGait();
    mkdirSync(join(root, 'saved'));
    writeFileSync(join(root, 'saved', 'Old.json'), JSON.stringify({ ...make(), gait: oldGait }));
    const opened = parseSolution(store.list()[0].solution)!;
    expect(opened).toEqual(make());
    store.save('Old', make(0.4), opened);
    expect(isSolution(store.list()[0].solution)).toBe(true);
  });

  test('four hub points from an earlier version are carried over', () => {
    const old = { ...make(), gait: { ...defaultGait(), hub: [[null, null, 0.8], [null, null, null], [1.3, null, null], [null, null, null]] } };
    const { hub } = parseSolution(JSON.parse(JSON.stringify(old)))!.gait;
    expect(hub).toHaveLength(9);
    expect(hub.flatMap((p) => p.filter((v) => v !== null)).sort()).toEqual([0.8, 1.3]);
  });

  test('deleting keeps a copy in the trash', () => {
    store.save('Mine', make(), null);
    store.remove('Mine', make());
    expect(store.list()).toEqual([]);
    expect(readdirSync(join(root, 'trash'))).toHaveLength(1);
    expect(() => store.save('Mine', make(), make())).toThrow(/deleted/);
  });

  test('rejects incomplete solutions and names that could escape the folder', () => {
    expect(() => store.save('Bad', { ...make(), gait: {} }, null)).toThrow(/complete/);
    for (const name of ['', '../evil', 'a/b', 'a\\b', 'con', '.hidden', 'x '.padEnd(80, 'x')]) {
      expect(nameProblem(name), name).not.toBeNull();
      expect(() => store.save(name, make(), null)).toThrow();
    }
    expect(existsSync(join(root, '..', 'evil.json'))).toBe(false);
  });
});
