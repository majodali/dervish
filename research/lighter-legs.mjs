// Are lighter legs harder to knock over? Tunes strides for today's weights and for lighter legs, then puts each through the
// same 30 shoved drives. Run from the repo: npm run lighter-legs -- [jobs at once, default 4] [tries per stride, default 12000]
// Finished steps are kept in research/results/lighter-legs, so a stopped run carries on where it left off.
import { execFileSync, spawn } from 'node:child_process';
import { copyFileSync, existsSync, mkdirSync, readFileSync, renameSync, writeFileSync } from 'node:fs';
const jobs = Number(process.argv[2] ?? 4), evals = process.argv[3] ?? '12000', IN = 'research/lighter-legs', OUT = 'research/results/lighter-legs';
mkdirSync(OUT, { recursive: true });
const bundle = (from, to) => execFileSync(process.execPath, ['node_modules/esbuild/bin/esbuild', from, '--bundle', '--platform=node', '--format=esm', '--log-level=warning', `--outfile=${to}`], { stdio: 'inherit' });
const TUNE = 'node_modules/.cache/lighter-tune.mjs', SHOVE = 'node_modules/.cache/lighter-shoves.mjs';
bundle('tools/tune-climb.ts', TUNE); bundle('research/shoves.ts', SHOVE);
const run = (args, env = {}) => new Promise((done, fail) => {
  const p = spawn(process.execPath, args, { env: { ...process.env, ...env } }); let text = '';
  p.stdout.on('data', (d) => { text += d; }); p.stderr.on('data', (d) => { text += d; });
  p.on('error', fail); p.on('close', (code) => (code ? fail(new Error(text.slice(-500))) : done(text)));
});
async function one(kind, n) {
  const name = `${kind}${n}`, stride = `${OUT}/${name}.json`, score = `${OUT}/${name}.score.txt`;
  if (!existsSync(stride)) {
    if (kind === 'now' && n < 2) copyFileSync(`${IN}/${name}.json`, stride); // tuned already
    else {
      const part = `${stride}.part`;
      writeFileSync(`${OUT}/${name}.tune.txt`, await run([TUNE, `--from=${IN}/${kind}.json`, '--same-robot', '--flush', '--level', '--effort=6', '--pace=1', '--gap=0.02', '--hub-sway=0.3', '--run=0.254', `--seed=${n}`, `--evals=${evals}`, '--sigma=0.05', `--out=${part}`]));
      renameSync(part, stride);
    }
  }
  if (!existsSync(score)) writeFileSync(score, await run([SHOVE, 'base', '1'], { STEP: stride, MASSES: kind === 'light' ? '0.3,0.3,0.5' : '' }));
  console.log(name, readFileSync(score, 'utf8').split('\n').find((l) => l.includes('of 30')));
}
const todo = [['light', 1], ['light', 2], ['now', 0], ['now', 1], ['light', 3], ['light', 4], ['now', 2], ['now', 3]];
await Promise.all(Array.from({ length: jobs }, async () => {
  for (let next; (next = todo.shift());) await one(...next).catch((e) => { console.error(`${next.join('')} failed: ${e.message}`); process.exitCode = 1; });
}));
