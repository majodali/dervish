# Where things stand

Updated 19 December 2026, after the move to another computer. Start here.

## Decided

- **15 motors, level hub, each motor chosen for its joint.** Goals: general purpose, resilience, flexibility. Fewer motors (no
  knee) and a bobbing hub were considered and dropped.
- **Move weight inwards**, above all the shin and steering motors, even if the design gets more complicated. How is open.
- Wheels use the full tread depth, every wheel steers, shins are vertical and slide. The centre of mass is free.
- The upper body comes later. No arms or payload yet.
- Rules drive the robot for now. A trained driver, and later vision, will replace them. I stopped tuning balance by hand.
- Stairs: straight, up to 7¾" rise, at least 10" tread, 36" wide.

## Working

- Planning and driving with weight, up and down stairs and over obstacles. All 104 tests pass.
- Shoved drives: 65 of 120 arrive (26 of 60 up, 39 of 60 down), and it can fall without a shove. Driving is the weak point, not motor
  strength.
- The tuner now drives each stride up and down before accepting it, and searches again if it never arrives.

## Answered: lighter legs are harder to knock over

Four strides were tuned for each robot, and each was given the same 120 new shoves, 60 each way. The lighter robot has 1.0 kg less on
each leg, moved to the hub.

| Arrived, of 60 | Up | Down |
|---|---|---|
| Today's weights | 26, 0, 0, 15 | 39, 45, 33, 42 |
| Lighter legs | 4, 21, 0, 41 | 56, 56, 47, 57 |

- **Down:** lighter legs arrive 90% of the time, against 66%. The worst lighter stride beats the best of today's, though only just.
- **Up:** the stride matters more than the weight. Half of the strides hardly ever get past the first step. The best lighter one
  does much better than the best of today's, but four strides each is too few to be sure the weight is why.
- The best lighter stride (`light4`) arrives 98 times in 120, against 65 for the one in use (`now0`). It is for a robot that
  doesn't exist yet, so the app still uses `now0`.

Earlier 30-drive scores had a flaw: the balancer kept gains worked out for whichever drive asked first, so the order of the drives
changed the results. That is fixed, and the scores above were made afterwards. Small differences in the older ones mean little.

## Next

1. Find out why good-looking strides fail at the first step going up.
2. Try dimensions one at a time: arm lengths, hip range, hub width, wheel size. Shin travel follows from the level hub
   (about 2.8 rises). Tune each with several seeds. Score resilience and flexibility first, then motor load, weight, width,
   clearance, cost and speed. Earlier searches changed several things at once, so they are only hints.
3. Find a light steering motor, and compare the shin motor at the arm's end, the elbow and the hub. Belt stretch is the risk.
4. Start training (`training.md`). **Needs a yes first:** installing and running MuJoCo.

## Good to know

- Judge balance over many shoved drives: 30 is too few to tell two strides apart. `SEED=101 npm run research -- shoves base 1` gives
  30 different shoves.
- `prototype.md` covers the build, `training.md` the trained driver, `../research/README.md` the experiments.
- Weights are guesses: about 16.5 kg in all.
