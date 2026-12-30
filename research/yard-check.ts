// How clean is each lane of the training yard's plan: poses with problems, and the worst of them.
import { readFileSync } from 'node:fs';
import { strides } from '../src/core/stride-set';
import { initCollision } from '../src/core/validate';
import { LANES, settleYard, yardPlan } from '../src/core/yard';
await initCollision();
const through = JSON.parse(readFileSync('src/core/through.json', 'utf8'));
settleYard(strides, through);
LANES.forEach((lane, i) => {
  const { plan, reference: r } = yardPlan(i, strides, through);
  const [from, to] = [r.frames[0], r.frames[r.frames.length - 1]];
  void from; void to;
  const bad = plan.poses.filter((p) => p.problems.length);
  const first = bad[0]?.problems[0] ?? '';
  console.log(`${i}\t${lane.name}\t${bad.length}/${plan.poses.length}\t${first}`);
});
