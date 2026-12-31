/** Plans in the background, so that the page stays responsive while a course is being edited. */
import type { Course } from '../core/course';
import { exercises, planOf, type Stage } from '../core/exercises';
import type { DriveSettings } from '../core/motors';
import { makePlan } from '../core/plan';
import { strides } from '../core/stride-set';
import type { ThroughParams } from '../core/strides';
import { initCollision } from '../core/validate';
import through from '../core/through.json';

const ready = initCollision();
self.onmessage = async ({ data }: MessageEvent<{ id: number; course: Course; settings: DriveSettings; through?: boolean; basic?: { stage: Stage; seed: number } }>) => {
  await ready;
  if (data.basic) {
    const [exercise] = exercises(strides.design, data.basic.stage, 1, data.basic.seed);
    self.postMessage({ id: data.id, plan: planOf(strides.design, exercise), exercise });
    return;
  }
  const set = data.through ? { ...strides, through: through as ThroughParams } : strides;
  self.postMessage({ id: data.id, plan: makePlan(data.course, set, data.settings) });
};
