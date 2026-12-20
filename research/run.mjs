// Bundle and run one experiment: npm run research -- shoves base 1
import { spawnSync } from 'node:child_process';
import { buildSync } from 'esbuild';
const [name, ...args] = process.argv.slice(2);
if (!name) throw new Error('Name an experiment, such as: npm run research -- shoves base 1');
const out = `node_modules/.cache/research-${name}.mjs`;
buildSync({ entryPoints: [`research/${name}.ts`], bundle: true, platform: 'node', format: 'esm', logLevel: 'warning', outfile: out });
process.exitCode = spawnSync(process.execPath, [out, ...args], { stdio: 'inherit' }).status ?? 1;
