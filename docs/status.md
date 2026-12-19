# Where things stand

Written 19 December 2026, when the project moved to another computer. Start here.

## Decided

- **15 motors, level hub, each motor chosen for its joint.** Goals: general purpose, resilience, flexibility. Fewer motors (no
  knee) and a bobbing hub were considered and dropped.
- **Move weight inwards**, above all the shin and steering motors, even if the design gets more complicated. How is open.
- Wheels use the full tread depth, every wheel steers, shins are vertical and slide. The centre of mass is free.
- The upper body comes later. No arms or payload yet.
- Rules drive the robot for now. A trained driver, and later vision, will replace them. I stopped tuning balance by hand.
- Stairs: straight, up to 7¾" rise, at least 10" tread, 36" wide.

## Working

- Planning and driving with weight, up and down stairs and over obstacles. All 103 tests pass.
- Shoved drives: about 19 of 30 arrive, and it can fall without a shove. Driving is the weak point, not motor strength.

## Interrupted: are lighter legs harder to knock over?

The first test was unfair: its stride was tuned for the old weights. The fair one tunes strides for each robot, then gives
all of them the same 30 shoves. It was stopped for the move. Two of its eight scores are in, both for today's weights: 19 of 30
with the stride in use, 11 of 30 with another. So the stride alone matters a lot. The lighter legs have no fair score yet.
Finished parts are kept, so this does the other six:

    npm install
    npm run lighter-legs -- 8

The number is how many jobs run at once; leave a few processor threads free. It uses the processor, not the graphics card.
Allow an hour or more. Luck moves a score by four or five, so compare the four scores of each robot together.

## Next

1. Finish that comparison, then revise the motor table in `prototype.md`. Hip, elbow and shin motors depend on it.
2. Try dimensions one at a time: arm lengths, hip range, hub width, wheel size. Shin travel follows from the level hub
   (about 2.8 rises). Tune each with several seeds. Score resilience and flexibility first, then motor load, weight, width,
   clearance, cost and speed. Earlier searches changed several things at once, so they are only hints.
3. Find a light steering motor, and compare the shin motor at the arm's end, the elbow and the hub. Belt stretch is the risk.
4. Start training (`training.md`). **Needs a yes first:** installing and running MuJoCo.

## Good to know

- Judge balance over many shoved drives. One run means nothing.
- `prototype.md` covers the build, `training.md` the trained driver, `../research/README.md` the experiments.
- Weights are guesses: about 16.5 kg in all.
