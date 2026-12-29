/** Ready-made courses to try the driver on. */
import type { Course } from './course';
import { INCH, defaultStairs, type StairSpec } from './stairs';

const stairs = (change: Partial<StairSpec> = {}): StairSpec => ({ ...defaultStairs(), wallRight: true, railRight: true, ...change });
/** Where the stairs end: distances beyond are given from here. */
const top = ({ risers, run }: StairSpec) => (risers - 1) * run;

const usual = stairs();
const shallow = stairs({ rise: 6 * INCH, run: 12 * INCH });
const gentle = stairs({ rise: 4.5 * INCH, run: 14 * INCH, risers: 5, width: 1.5 });
const steep = stairs({ run: 9 * INCH });
const wide = stairs({ width: 2.4, risers: 6, railRight: false, railLeft: false });

export const COURSES = {
  'Up the stairs': { stairs: usual, boxes: [], path: [[-2, 0], [top(usual) + 2, 0]] },
  'Down the stairs': { stairs: usual, boxes: [], path: [[top(usual) + 2, 0], [-2, 0]] },
  'Up, coming and going at an angle': { stairs: usual, boxes: [], path: [[-2.2, -1.8], [-0.6, 0], [top(usual) + 0.6, 0], [top(usual) + 2.2, 1.8]] },
  'Down, coming from the side': { stairs: usual, boxes: [], path: [[top(usual) + 1, 2], [top(usual) + 0.9, 0], [-0.8, 0], [-1, -2]] },
  'Wide stairs, climbed diagonally': { stairs: wide, boxes: [], path: [[-1.8, -1.9], [top(wide) + 1.8, 1.7]] },
  'Steep stairs: 7¾" by 9"': { stairs: steep, boxes: [], path: [[-2, 0], [top(steep) + 2, 0]] },
  'Shallow stairs: 6" by 12"': { stairs: shallow, boxes: [], path: [[-2, 0.5], [top(shallow) + 2, 0]] },
  'Gentle steps: 4½" by 14"': { stairs: gentle, boxes: [], path: [[-2, 0.3], [top(gentle) + 2, -0.3]] },
  // Stepping with nothing to step over (a mat 1 mm thick makes the planner step), for learning the pirouette on its own.
  'Pirouette on the floor': { stairs: usual, boxes: [{ x: -2, y: 0, depth: 0.06, width: 1, height: 0.001, yaw: 0 }], path: [[-3.2, 0], [-0.8, 0]] },
  'Over a door sill': { stairs: usual, boxes: [{ x: -2, y: 0, depth: 0.06, width: 1, height: 0.04, yaw: 0 }], path: [[-3.6, -0.3], [-0.6, 0.2]] },
  'Over something at an angle': { stairs: usual, boxes: [{ x: -2, y: 0, depth: 0.05, width: 1.2, height: 0.1, yaw: 0.45 }], path: [[-3.6, 0], [-0.6, 0.4]] },
  'Over a low platform': { stairs: usual, boxes: [{ x: -2.6, y: 0, depth: 1.4, width: 1.4, height: 0.15, yaw: 0.2 }], path: [[-4.8, 0.1], [-0.6, -0.1]] },
  'Around the house': {
    stairs: usual,
    boxes: [
      { x: -2.2, y: -1.2, depth: 0.05, width: 1, height: 0.05, yaw: Math.PI / 2 },
      { x: top(usual) + 2, y: 0.3, depth: 0.05, width: 1.2, height: 0.08, yaw: 0.6 },
    ],
    path: [[-2.2, -2.3], [-2.2, 0], [-0.6, 0], [top(usual) + 0.7, 0], [top(usual) + 3.2, 0.9]],
  },
} satisfies Record<string, Course>;
export type CourseName = keyof typeof COURSES;
