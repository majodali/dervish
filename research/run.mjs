// Bundle and run one experiment: npm run research -- shoves base 1
import { execFileSync, spawnSync } from 'node:child_process';
const [name, ...args] = process.argv.slice(2);
if (!name) throw new Error('Name an experiment, such as: npm run research -- shoves base 1');
const out = `node_modules/.cache/research-${name}.mjs`;
execFileSync(process.execPath, ['node_modules/esbuild/bin/esbuild', `research/${name}.ts`, '--bundle', '--platform=node', '--format=esm', '--log-level=warning', `--outfile=${out}`], { stdio: 'inherit' });
process.exitCode = spawnSync(process.execPath, [out, ...args], { stdio: 'inherit' }).status ?? 1;
