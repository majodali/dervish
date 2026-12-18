import { parseSolution, sameContents, type Solution } from '../core/solution';

/**
 * Named solutions. Base ones ship with the code and are read-only. Saved ones are files in
 * solutions/saved, written through the development server. Unsaved edits are kept per solution in
 * this browser tab, so reloading or switching solutions doesn't lose them and tabs don't mix.
 */
interface Entry { solution: Solution; base: boolean }

const DRAFTS = 'dervish-drafts';
const CURRENT = 'dervish-current';
/** Unsaved edits this version can't read, kept in case they are wanted. */
const UNREADABLE = 'dervish-unreadable-drafts';

const baseFiles = import.meta.glob<unknown>('../../solutions/base/*.json', { eager: true, import: 'default' });

export class Library {
  current = '';
  private readonly entries = new Map<string, Entry>();
  private drafts: Record<string, Solution> = {};

  /** Returns names of saved files that could not be used. */
  async load(): Promise<string[]> {
    const unusable: string[] = [];
    const add = (name: string, value: unknown, base: boolean) => {
      const solution = parseSolution(value);
      if (solution) this.entries.set(name, { solution, base });
      else unusable.push(name);
    };
    for (const [path, value] of Object.entries(baseFiles)) add(path.split('/').pop()!.slice(0, -5), value, true);
    try {
      const saved = (await (await fetch('/api/solutions')).json()) as { name: string; solution: unknown }[];
      for (const { name, solution } of saved) add(name, solution, false);
    } catch {
      // Without the development server only the base solutions are available.
    }
    try {
      const drafts = JSON.parse(sessionStorage.getItem(DRAFTS) ?? '{}') as Record<string, unknown>;
      for (const [name, value] of Object.entries(drafts)) {
        const draft = parseSolution(value);
        if (this.entries.has(name) && draft) this.drafts[name] = draft;
        else if (!draft) sessionStorage.setItem(`${UNREADABLE}: ${name}`, JSON.stringify(value));
      }
    } catch {
      // Unreadable drafts are dropped.
    }
    const last = sessionStorage.getItem(CURRENT);
    this.current = last && this.entries.has(last) ? last : this.names()[0];
    return unusable;
  }

  /** Base solutions first, then saved ones. */
  names(): string[] {
    const sorted = [...this.entries].sort(([a, x], [b, y]) => Number(y.base) - Number(x.base) || a.localeCompare(b));
    return sorted.map(([name]) => name);
  }
  isBase = (name = this.current) => this.entries.get(name)!.base;
  isEdited = (name = this.current) => name in this.drafts;

  /** Switch to a solution, including any unsaved edits to it. */
  open(name: string): Solution {
    this.current = name;
    sessionStorage.setItem(CURRENT, name);
    return structuredClone(this.drafts[name] ?? this.entries.get(name)!.solution);
  }

  /** Record the working state of the current solution. */
  edit(working: Solution) {
    if (sameContents(working, this.entries.get(this.current)!.solution)) delete this.drafts[this.current];
    else this.drafts[this.current] = structuredClone(working);
    this.storeDrafts();
  }

  revert(): Solution {
    delete this.drafts[this.current];
    this.storeDrafts();
    return this.open(this.current);
  }

  async save(working: Solution) {
    await this.send('PUT', this.current, { solution: working, expected: this.entries.get(this.current)!.solution });
    this.entries.set(this.current, { solution: structuredClone(working), base: false });
    delete this.drafts[this.current];
    this.storeDrafts();
  }

  /** Save the working state under a new name and switch to it. The original goes back to how it was saved. */
  async saveAs(name: string, working: Solution) {
    await this.send('PUT', name, { solution: working, expected: null });
    delete this.drafts[this.current];
    this.storeDrafts();
    this.entries.set(name, { solution: structuredClone(working), base: false });
    this.open(name);
  }

  async remove() {
    await this.send('DELETE', this.current, { expected: this.entries.get(this.current)!.solution });
    this.entries.delete(this.current);
    delete this.drafts[this.current];
    this.storeDrafts();
  }

  private storeDrafts() {
    sessionStorage.setItem(DRAFTS, JSON.stringify(this.drafts));
  }

  private async send(method: string, name: string, body: unknown) {
    let response: Response;
    try {
      response = await fetch(`/api/solutions/${encodeURIComponent(name)}`, {
        method, headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
      });
    } catch {
      throw new Error("Couldn't reach the development server, so nothing was saved");
    }
    if (!response.ok) {
      const reply = (await response.json().catch(() => ({}))) as { error?: string };
      throw new Error(reply.error ?? `The server answered ${response.status}, so nothing was saved`);
    }
  }
}
