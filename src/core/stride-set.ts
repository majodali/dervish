import data from './strides.json';
import type { StrideSet } from './strides';

/** The strides of "Sliding climb steady hub", made by `npm run strides`. The one for 254 mm treads is `now3` in research/results/lighter-legs,
 * and those for 241 and 280 mm were tuned from it: see research/results/weak-treads.
 * The one for 229 mm, also from `now3`, is in research/results/nine-inch. */
export const strides = data as unknown as StrideSet;
