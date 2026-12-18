/** CMA-ES: a standard derivative-free minimiser. Variables are scaled to roughly 0..1. */

export function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/** Eigen-decomposition of a symmetric matrix by Jacobi rotations; vectors are the columns of v. */
function eigen(m: number[][]): { values: number[]; v: number[][] } {
  const n = m.length;
  const a = m.map((r) => [...r]);
  const v: number[][] = a.map((_, i) => a.map((_, j) => (i === j ? 1 : 0)));
  for (let sweep = 0; sweep < 30; sweep++) {
    let off = 0;
    for (let p = 0; p < n; p++) for (let q = p + 1; q < n; q++) off += a[p][q] ** 2;
    if (off < 1e-22) break;
    for (let p = 0; p < n; p++) {
      for (let q = p + 1; q < n; q++) {
        if (Math.abs(a[p][q]) < 1e-18) continue;
        const theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
        const t = (theta >= 0 ? 1 : -1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
        const c = 1 / Math.sqrt(t * t + 1);
        const s = t * c;
        for (let k = 0; k < n; k++) {
          const [x, y] = [a[k][p], a[k][q]];
          a[k][p] = c * x - s * y;
          a[k][q] = s * x + c * y;
        }
        for (let k = 0; k < n; k++) {
          const [x, y] = [a[p][k], a[q][k]];
          a[p][k] = c * x - s * y;
          a[q][k] = s * x + c * y;
          const [vx, vy] = [v[k][p], v[k][q]];
          v[k][p] = c * vx - s * vy;
          v[k][q] = s * vx + c * vy;
        }
      }
    }
  }
  return { values: a.map((r, i) => Math.max(r[i], 1e-20)), v };
}

export function minimise(
  f: (x: number[]) => number,
  start: number[],
  o: { sigma: number; evaluations: number; random: () => number; population?: number; log?: (best: number, used: number) => void },
): { x: number[]; cost: number } {
  const n = start.length;
  const gauss = () => Math.sqrt(-2 * Math.log(1 - o.random())) * Math.cos(2 * Math.PI * o.random());
  const lambda = o.population ?? 4 + Math.floor(3 * Math.log(n)) * 2;
  const mu = lambda >> 1;
  const raw = Array.from({ length: mu }, (_, i) => Math.log(mu + 0.5) - Math.log(i + 1));
  const total = raw.reduce((a, b) => a + b);
  const w = raw.map((r) => r / total);
  const mueff = 1 / w.reduce((a, b) => a + b * b, 0);
  const cc = (4 + mueff / n) / (n + 4 + (2 * mueff) / n);
  const cs = (mueff + 2) / (n + mueff + 5);
  const c1 = 2 / ((n + 1.3) ** 2 + mueff);
  const cmu = Math.min(1 - c1, (2 * (mueff - 2 + 1 / mueff)) / ((n + 2) ** 2 + mueff));
  const damp = 1 + 2 * Math.max(0, Math.sqrt((mueff - 1) / (n + 1)) - 1) + cs;
  const chi = Math.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n));

  let mean = [...start];
  let sigma = o.sigma;
  let pc = Array<number>(n).fill(0);
  let ps = Array<number>(n).fill(0);
  let C: number[][] = mean.map((_, i) => mean.map((_, j) => (i === j ? 1 : 0)));
  let { values, v } = eigen(C);
  let best = { x: start, cost: f(start) };
  let sinceEigen = 0;

  for (let used = 1, gen = 0; used < o.evaluations && sigma > 1e-7; gen++) {
    const scale = values.map(Math.sqrt);
    const pop = Array.from({ length: lambda }, () => {
      const z = mean.map(gauss);
      const y = mean.map((_, i) => v[i].reduce((sum, e, k) => sum + e * scale[k] * z[k], 0));
      const x = mean.map((m, i) => m + sigma * y[i]);
      return { x, y, cost: f(x) };
    }).sort((a, b) => a.cost - b.cost);
    used += lambda;
    if (pop[0].cost < best.cost) best = { x: pop[0].x, cost: pop[0].cost };

    const step = mean.map((_, i) => w.reduce((sum, wk, k) => sum + wk * pop[k].y[i], 0));
    mean = mean.map((m, i) => m + sigma * step[i]);
    const inEigen = scale.map((s, k) => step.reduce((sum, e, i) => sum + v[i][k] * e, 0) / s);
    const white = step.map((_, i) => inEigen.reduce((sum, e, k) => sum + v[i][k] * e, 0));
    ps = ps.map((p, i) => (1 - cs) * p + Math.sqrt(cs * (2 - cs) * mueff) * white[i]);
    const length = Math.hypot(...ps);
    const hs = length / Math.sqrt(1 - (1 - cs) ** (2 * (gen + 1))) < (1.4 + 2 / (n + 1)) * chi ? 1 : 0;
    pc = pc.map((p, i) => (1 - cc) * p + hs * Math.sqrt(cc * (2 - cc) * mueff) * step[i]);
    C = C.map((row, i) => row.map((c, j) =>
      (1 - c1 - cmu) * c
      + c1 * (pc[i] * pc[j] + (1 - hs) * cc * (2 - cc) * c)
      + cmu * w.reduce((sum, wk, k) => sum + wk * pop[k].y[i] * pop[k].y[j], 0)));
    sigma *= Math.exp(Math.min(1, (cs / damp) * (length / chi - 1)));
    if (++sinceEigen * lambda > n * 2) {
      ({ values, v } = eigen(C));
      sinceEigen = 0;
    }
    if (o.log && gen % 100 === 0) o.log(best.cost, used);
  }
  return best;
}
