/** Named solutions on disk: one JSON file each in solutions/saved. Used by the development server. */
import { existsSync, mkdirSync, readFileSync, readdirSync, renameSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { isSolution, nameProblem, parseSolution, sameContents, type Solution } from '../src/core/solution';

export class StoreError extends Error {
  constructor(readonly status: number, message: string) { super(message); }
}

const names = (folder: string) =>
  (existsSync(folder) ? readdirSync(folder) : []).filter((f) => f.endsWith('.json')).map((f) => f.slice(0, -5));

export function solutionStore(root: string) {
  const saved = join(root, 'saved');
  const file = (name: string) => join(saved, `${name}.json`);
  const read = (name: string): unknown => {
    try {
      return JSON.parse(readFileSync(file(name), 'utf8'));
    } catch {
      return null;
    }
  };

  /** The caller says what it last saw (null = nothing); anything else means someone else changed it. */
  function checkUnchanged(name: string, expected: Solution | null) {
    const problem = nameProblem(name);
    if (problem) throw new StoreError(400, problem);
    const clash = [...names(join(root, 'base')), ...names(saved)].find((n) => n.toLowerCase() === name.toLowerCase());
    if (expected === null) {
      if (clash) throw new StoreError(409, `There is already a solution called "${clash}"`);
    } else if (!existsSync(file(name))) {
      throw new StoreError(409, `"${name}" has been deleted since you opened it. Save it under a new name.`);
    } else if (!sameContents(parseSolution(read(name)), expected)) {
      throw new StoreError(409, `"${name}" has been changed elsewhere since you opened it. Save yours under a new name.`);
    }
  }

  return {
    list: (): { name: string; solution: unknown }[] => names(saved).map((name) => ({ name, solution: read(name) })),

    save(name: string, solution: unknown, expected: Solution | null) {
      if (!isSolution(solution)) throw new StoreError(400, 'That is not a complete solution');
      checkUnchanged(name, expected);
      mkdirSync(saved, { recursive: true });
      // Write in full before replacing, so a crash can't leave half a file.
      writeFileSync(`${file(name)}.tmp`, `${JSON.stringify(solution, null, 2)}\n`);
      renameSync(`${file(name)}.tmp`, file(name));
    },

    /** Moves the file to solutions/trash rather than destroying it. */
    remove(name: string, expected: Solution) {
      checkUnchanged(name, expected);
      const trash = join(root, 'trash');
      mkdirSync(trash, { recursive: true });
      renameSync(file(name), join(trash, `${name} ${Date.now()}.json`));
    },
  };
}
