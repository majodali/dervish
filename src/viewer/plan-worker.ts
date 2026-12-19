/** Plans in the background, so that the page stays responsive while a course is being edited. */
import type { Course } from '../core/course';
import type { DriveSettings } from '../core/motors';
import { makePlan } from '../core/plan';
import { strides } from '../core/stride-set';
import { initCollision } from '../core/validate';

const ready = initCollision();
self.onmessage = async ({ data }: MessageEvent<{ id: number; course: Course; settings: DriveSettings }>) => {
  await ready;
  self.postMessage({ id: data.id, plan: makePlan(data.course, strides, data.settings) });
};
