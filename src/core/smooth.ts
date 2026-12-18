/** Smoothing of evenly spaced samples, for the planner. */

/** Average over 2n+1 samples. Ends are extended as a mirror image through the end point, so they don't move. */
export function smooth(values: number[], n: number): number[] {
  const last = values.length - 1;
  const at = (i: number) => (i < 0 ? 2 * values[0] - values[Math.min(last, -i)]
    : i > last ? 2 * values[last] - values[Math.max(0, 2 * last - i)] : values[i]);
  let sum = 0;
  for (let i = -n; i <= n; i++) sum += at(i);
  return values.map((_, i) => {
    const mean = sum / (2 * n + 1);
    sum += at(i + n + 1) - at(i - n);
    return mean;
  });
}

/** Largest value within n samples of each; with sign -1, the smallest. */
const within = (values: number[], n: number, sign: 1 | -1) => values.map((_, i) => {
  let best = -Infinity;
  for (let j = Math.max(0, i - n); j <= Math.min(values.length - 1, i + n); j++) best = Math.max(best, sign * values[j]);
  return sign * best;
});

/**
 * A smooth curve between `low` and `high`: as near as possible to `wanted`, or as straight as possible.
 * Keeping to the tightest limits within a window and then averaging over it can't break the limits, so it
 * uses the widest window, up to `window` samples each way, that leaves room.
 */
export function between(low: number[], high: number[], window: number, wanted?: number[]): number[] {
  for (let n = Math.min(window, Math.floor((low.length - 1) / 2)); ; n = Math.floor(n / 2)) {
    const [lo, hi] = [within(low, n, 1), within(high, n, -1)];
    if (n > 0 && lo.some((v, i) => v > hi[i])) continue;
    // With no room at all, the middle is the least bad.
    const clamp = (v: number, i: number) => (lo[i] > hi[i] ? (lo[i] + hi[i]) / 2 : Math.max(lo[i], Math.min(hi[i], v)));
    return smooth(wanted ? wanted.map(clamp) : taut(lo, hi), n);
  }
}

/** The shortest line from the first low point to the last that stays between the limits, like a string pulled tight. */
export function taut(low: number[], high: number[]): number[] {
  const last = low.length - 1;
  const out = [low[0]];
  let at = 0;
  while (at < last) {
    // Look ahead until no straight line from here fits, then go to the corner that stopped it and look again.
    let [least, most] = [-Infinity, Infinity];
    let [leastAt, mostAt] = [at + 1, at + 1];
    let corner: [at: number, slope: number] | null = null;
    for (let i = at + 1; i <= last && !corner; i++) {
      const lowest = (low[i] - out[at]) / (i - at);
      const highest = i === last ? lowest : (Math.max(low[i], high[i]) - out[at]) / (i - at);
      if (lowest > most) corner = [mostAt, most];
      else if (highest < least) corner = [leastAt, least];
      if (lowest >= least) [least, leastAt] = [lowest, i];
      if (highest <= most) [most, mostAt] = [highest, i];
    }
    const [next, slope] = corner ?? [last, (low[last] - out[at]) / (last - at)];
    const y = out[at];
    for (let i = at + 1; i <= next; i++) out[i] = y + slope * (i - at);
    at = next;
  }
  return out;
}

/** 0 to 1 with no speed at either end. */
export const ease = (f: number) => {
  const q = Math.max(0, Math.min(1, f));
  return q * q * (3 - 2 * q);
};
