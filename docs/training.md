# Training a driver

A plan, begun: the first four steps are done, and a driver has learned to balance on two wheels (`../training/README.md`).

## Why

The rules in `driver.ts` and `balancer.ts` can carry a robot with weight up and down the stairs, but not dependably. The
chosen robot was driven 18 times, half of them up, undisturbed or with one shove of 0.05 to 0.15 m/s. It arrived 14
times: 7 of 9 each way. The undisturbed climb was one of those that fell, near the top.

Tiny differences decide which runs fail. Another stride tuned in the same way for the same robot went down 8 times
of 9 and up 0 of 9. Fixing one run by hand tends to break another. That is a good job for training, which learns from very
many runs at once.

## What is learned, and what is not

The planner stays. It knows the stairs and gives footholds, body path and timing. The trained model replaces only the
driver, through the same interface:

- **Sees** (`Senses`, and the plan): joint angles and speeds, tilt and its rate, which wheels touch, where body and wheels
  are compared with the plan, and the next half second of the plan. Always through `Sensors` (`sensing.ts`), never what the
  simulation knows: late, noisy, and a few millimetres lost, with every figure varied from run to run. The rule-based driver
  fails with such senses (`status.md`), so the trained one must learn with them, and sees the last few readings and commands, to
  allow for delay.
- **Does** (`Commands`): a speed for each of the 15 motors, 120 times a second. Not asked directly for the arms of a
  standing leg: they must move just so for the wheel to roll where it is sent, and a policy left to find that has arms and
  wheels fight. It asks how the hub and the wheels should move, and the arms follow (`follow()` in `learned.ts`).

To begin with it adds small corrections to what the rules ask for. It then starts from something that often works. If
the rules hold it back, train it without them.

## Simulator

Training needs thousands of robots at once, which Rapier in a browser can't do. [mjlab](https://github.com/mujocolab/mjlab)
runs MuJoCo on an NVIDIA GPU ([paper](https://arxiv.org/abs/2601.22074)). Unknown until tried: whether the new
computer's GPU (about 24 GB, three times the old laptop's 8 GB) has room for enough robots on stairs, and whether it runs well on Windows or needs WSL. If not, rent a GPU.

The robot would be written once as a MuJoCo model, generated from `design.ts` so that dimensions can't drift apart. The
browser could then use MuJoCo too, or keep Rapier as a second opinion: a driver that works in two simulators is less
likely to rely on the quirks of one.

## Training

- **Reward:** staying upright, body and wheels near the plan, keeping pace. **Penalty:** jerky commands, high torque, hitting
  joint stops, wheels scraping, robot parts touching.
- **Order:** balance on two wheels on the floor; pirouette on the floor; one low step; full stairs up and down;
  shoves; stepping over things. Move on when it succeeds nearly always.
- **Vary every run:** masses, friction, motor strength and delay, shin stiffness, sensor noise, stair sizes, steps slightly higher
  or lower than seen, shoves. The single-leg rig in `prototype.md` tells us how much to vary them.

Two gaps in today's simulation matter here: it doesn't stop joints at their limits, and parts of the robot pass
through each other. The training model needs both.

## When it is good enough

Run the rules and the trained driver on the same fixed set of at least 1,000 drives, none used in training, and
compare. Aim for 99% arriving without shoves and 95% with shoves up to 0.15 m/s, wheels within 60 mm of the plan.

## First steps

Seven are done (29 December 2026); results in `training/README.md`.

1. Generate the MuJoCo model from `design.ts`, and check that it weighs, balances and stands like the Rapier one. Done: they agree to 0.15 mm.
2. Drive it with the existing rules, to see whether they fail in the same places. Done: they arrive unshoved, in 29.6 s
   against 29.4 s, and 104 of the 120 shoved drives arrive (115 in Rapier); 21 to 109 with other contact settings.
3. Measure how many robots fit on the GPU, and how fast. Done: about 6,600 simulated seconds per second with 8,000 standing robots;
   moving ones, sensing and learning included, about 2,000 with 4,000.
4. Train balancing on two wheels on the floor, the smallest test of the whole chain, down to playing the result in the
   browser. Done: with realistic sensing and shoves it stays up 99.9% of the time in MuJoCo and 50 of 50 in Rapier, which
   it never trained in, and plays on the drive page.

5. The same on arms and shin that bend, with stiffness and play varied. Done: on the drafted parts it stays up 100% of the
   time in MuJoCo and 50 of 50 in Rapier, without its arms straining; in MuJoCo it also stays up at 0.15 times their
   stiffness and with 1° of play.

6. The pirouette on the floor, following the plan at its timing. Done: with realistic sensing and shoves, on the drafted
   parts, 100% in MuJoCo and 30 of 30 in Rapier, in 11.0 s, against 23 of 30 in 14.1 s for the rules.

7. Stepping through single obstacles in the planner, with alternatives tuned and compared, and the trained driver following it.
   Done: the turning version arrives in all 270 rule-based drives, faster than the pirouette. Trained on eight courses, the
   driver gets 96.8% in MuJoCo and 27 to 30 of 30 per course in Rapier, but it doesn't yet handle obstacles it never saw.

The trained driver follows whatever plan it is given; the manoeuvre is the planner's choice, not the driver's. It sees the
plan's joints, wheel contacts, hub path and heading, and, since step 8, the ground's height around each wheel. Nothing in
it is particular to any manoeuvre.

8. Stairs and varied courses. Done:
   - The pirouette already lifts each wheel as it arrives at the first and last riser.
   - The planner keeps the quicker of pirouetting and stepping through.
   - Deep treads are pirouetted with two or more footholds each, apart from a gap at 356 to 406 mm.
   - A driver trained from scratch on 80 varied lanes, sensing the ground, gets 84.8% in MuJoCo and generalises to courses it
     never saw. In Rapier it beats the rules going up stairs, but trails them going down and over the sill.

Still to come:
- **A reliable general driver**: closing the gap between MuJoCo and Rapier.
- **A reward for time**, once the driver is reliable. It needs the driver to set its own pace, a new action.
- **A trained planner** (step 9).
