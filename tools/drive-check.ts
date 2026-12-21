/** Drives a tuned stride up and down the stairs, with weight: the search itself only looks at poses and forces. */
import { COURSES } from '../src/core/courses';
import type { Course } from '../src/core/course';
import { PlanDriver } from '../src/core/driver';
import { DEG } from '../src/core/math';
import { defaultSettings } from '../src/core/motors';
import { PhysicsSim } from '../src/core/physics-sim';
import { makePlan } from '../src/core/plan';
import { sameContents, type Solution } from '../src/core/solution';
import { strides } from '../src/core/stride-set';
import type { StrideSet } from '../src/core/strides';

/** The rise the planner's lifts are measured for; see LIFT in plan.ts. */
const LIFT = 0.19685;
/**
 * Climbs are tuned within tighter limits than the robot's own, which leaves room for balancing. It has this much more at
 * each end: shins in metres, hips in radians. Without it a hip hits its stop and the robot falls.
 */
const SPARE = { slide: 0.03, yaw: 10 * DEG };
const DT = 1 / 120;
/** A drive takes about 30 s; one that takes this long is stuck. */
const LONGEST = 60;
/** Whether one drive arrives is partly luck, so each way is driven this often, all but the first with a nudge too small to matter by itself. */
const DRIVES = 10;
/** How many of them must arrive. */
const ENOUGH = 8;
/** How fast a nudge sets it moving, m/s, and how far along the path, metres. */
const NUDGE = 0.01;
const NUDGE_AT = 0.9;

/** How many drives arrive each way, in plain words. A stride is no good if too few do. It isn't driven on once that is certain. */
export function tryDriving({ design, stairs: { rise, run }, gait }: Solution): { good: boolean; result: string } {
  const wider = ([least, most]: [number, number], by: number): [number, number] => [least - by, most + by];
  const { slide, yaw } = design.limits;
  const robot = { ...design, limits: { ...design.limits, slide: wider(slide, SPARE.slide), yaw: wider(yaw, SPARE.yaw) } };
  const stride = { run, gait: { ...gait, air: gait.air.map(([ahead, left, up]): [number, number, number] => [ahead, left, ahead + ((up - ahead) * rise) / LIFT]) } };
  // The other strides were made for the robot in use. One with other dimensions has only this stride, so use it for all.
  const sizes = ({ mass: _, limits: __, ...rest }: Solution['design']) => rest;
  const steps = sameContents(sizes(design), sizes(strides.design))
    ? [...strides.steps.filter((s) => Math.abs(s.run - run) > 1e-6), stride].sort((a, b) => a.run - b.run)
    : strides.steps.map((s) => ({ ...stride, run: s.run }));
  const set: StrideSet = { ...strides, design: robot, steps };
  const stairs = { ...COURSES['Up the stairs'].stairs, rise, run };
  const ends: Course['path'] = [[-2, 0], [(stairs.risers - 1) * run + 2, 0]];
  const results: string[] = [];
  for (const way of ['up', 'down']) {
    const course: Course = { stairs, boxes: [], path: way === 'up' ? ends : [ends[1], ends[0]] };
    const settings = defaultSettings();
    const plan = makePlan(course, set);
    let arrived = 0;
    let driven = 0;
    for (; driven < DRIVES && driven - arrived <= DRIVES - ENOUGH; driven++) {
      const i = driven;
      const angle = (2 * Math.PI * i) / (DRIVES - 1);
      const driver = new PlanDriver(robot, settings, plan, true);
      const sim = new PhysicsSim(robot, course, plan.poses[0].state, settings.motors);
      let nudged = i === 0;
      for (let t = 0; t < LONGEST && !driver.finished && !sim.fallen; t += DT) {
        if (!nudged && driver.s >= NUDGE_AT) {
          nudged = true;
          sim.push([NUDGE * Math.cos(angle), NUDGE * Math.sin(angle), 0]);
        }
        sim.step(driver.act(sim.senses(), DT), DT);
      }
      if (driver.finished && !sim.fallen) arrived++;
      sim.free();
    }
    results.push(`${arrived} of ${driven} ${way}`);
    if (arrived < ENOUGH) return { good: false, result: results.join(', ') };
  }
  return { good: true, result: results.join(', ') };
}
