// Lets the rule-based driver drive a robot simulated elsewhere (training/drive.py, in MuJoCo): reads one line of JSON senses
// on stdin for each control step and answers with one line of JSON commands. Run by drive.py, with the course as argument.
// SENSE as in shoves.ts: the driver then senses through Sensors, as a real robot would. STEADY and SMOOTH as in shoves.ts.
import { createInterface } from 'node:readline';
import { COURSES } from '../src/core/courses';
import { PlanDriver, type Senses } from '../src/core/driver';
import { defaultSettings } from '../src/core/motors';
import { makePlan } from '../src/core/plan';
import { Sensors, parseSensing } from '../src/core/sensing';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';
await initCollision();
const name = process.argv[2], dt = 1 / Number(process.env.RATE ?? 120);
const course = COURSES[name as never] as any;
if (!course) throw new Error(`No course called ${name}`);
const plan = makePlan(course, strides);
const dr = new PlanDriver(strides.design, defaultSettings(), plan, true);
if (process.env.STEADY) dr.steady = Number(process.env.STEADY);
if (process.env.SMOOTH) dr.smoothing = Number(process.env.SMOOTH);
const sensing = parseSensing(process.env.SENSE);
const eyes = sensing && new Sensors(sensing, Number(process.env.SEED ?? 1));
for await (const line of createInterface({ input: process.stdin })) {
  if (!line.trim()) continue;
  const { senses, pressing } = JSON.parse(line) as { senses: Senses; pressing: number[] };
  const commands = dr.act(eyes ? eyes.read(senses, dt, pressing) : senses, dt);
  process.stdout.write(JSON.stringify({ commands, s: dr.s, length: plan.length, finished: dr.finished, doing: dr.doing }) + '\n');
}
