# Where things stand

Updated 1 January 2027. Start here.

## Decided

- **15 motors, level hub, each motor chosen for its joint.** Goals: general purpose, resilience, flexibility. Fewer motors (no
  knee) and a bobbing hub were considered and dropped.
- **Move weight inwards**, above all the shin and steering motors, even if the design gets more complicated. How is open.
- Wheels use the full tread depth, every wheel steers, shins are vertical and slide. The centre of mass is free.
- **Licensing** (27 December): free for non-commercial use, with a separate licence for commercial use (`LICENSE.md`). The design is
  published openly as prior art (`disclosure.md`, version 1): submitted to Technical Disclosure Commons and archived on Zenodo,
  https://doi.org/10.5281/zenodo.25709018. Publish later design alternatives the same way.
- The upper body comes later. No arms or payload yet.
- Rules drive the robot for now. A trained driver, and later vision, will replace them. I stopped tuning balance by hand.
- Stairs: straight, up to 7¾" rise, at least 10" tread, 36" wide.
- **Dimensions stay as they are** (23 December): arms 222 + 245 mm, mounts 50 mm from the centre, 120 mm wheels, hips ±90°. Within 15%,
  arm length changes neither success, speed, motor load nor shin travel, and saves only about 0.2 kg. That makes the design versatile:
  arm length and wheel size can later be changed for a home's landings and doorways, or for rough ground. Speed and simplicity depend
  on the shin and on where the motors go, not on dimensions.

## Working

- Planning and driving with weight, up and down stairs and over obstacles. All 142 tests pass.
- Shoved drives on the usual stairs: 372 of 390 arrive (187 of 195 up, 185 of 195 down), with the stride `now3`, in use since 19 December.
- Gently nudged, it gets down every tread depth from 9" to 13". Climbs that arrive, of 18:

  | 229 mm | 235 | 241 | 248 | 254 | 267 | 280 | 305 | 330 |
  |---|---|---|---|---|---|---|---|---|
  | 18 | 18 | 18 | 18 | 17 | 18 | 18 | 17 | 18 |

- Nudged drives over the low platform: 48 of 48 arrive.
- Weakest: climbing treads under 229 mm, which are narrower than the 10" we design for. At 216 and 222 mm, 10 of 12 arrive.
- The tuner drives each stride ten times up and ten times down before accepting it, and searches again if fewer than eight arrive either way.

## Now: back to basics for the learned driver

It learns simple exercises first, on a flat floor (`docs/progress.md`, step 9). Standing, rolling, turning, shifting weight, lifting
and placing a wheel, lifting one while rolling, and single steps are steady in both simulators. So are stepping through and
pirouettes, both ways round, and crossing bars and platforms. It gets through 95 of 100 runs of five
whole courses it never trained on, stairs included, in Rapier, 88 without touching anything. New stairs, shoved, in MuJoCo: about 86% without touching.
Those figures, and its training, are from before the simulated shin was corrected (1 January, `docs/progress.md`): its housing slid down with the wheel
and hit things the real one wouldn't. Plans now keep further from handrails and walls where the stairs are wide enough.
The hub should go as straight and steadily as it can, for the upper body's sake. Today's plans make it sway 100 to 170 mm; motions with a nearly steady hub exist for every obstacle
tried at today's pace (1 January, `docs/progress.md`). To be decided before more training: whether the plan should give the driver the hub's line and each wheel's tread, and leave the wheels' paths to it.

## Answered: the rule-based driver needs perfect senses

Until now the driver knew exactly where the robot was, how it leaned and how fast it tipped, at the very moment. Now it can
sense as a real robot would (`sensing.ts`; `SENSE=real` in `research/shoves.ts`):
- late by a control step, though carried forward by the speeds it measured
- a lean error that wanders, as from an accelerometer that feels the robot's own accelerations
- gyro noise and offset, encoder noise
- position from odometry that drifts and cameras that correct it 10 times a second, 50 ms late, to 5 mm
- a wheel felt as down only once it carries 10 N
- stairs seen a few millimetres off

Joints aren't delayed, because each motor's own controller holds its joint far faster. With `none` the drives are exactly as before.

| Robot | Perfect senses | Realistic | Better parts |
|---|---|---|---|
| Rigid | 115 of 120 | 3 | 45 |
| Draft flex | 68 of 120 | 0 | 1 |

Better parts means control at 240 Hz with 4 ms of delay, lean known to 0.1°, and cameras 30 times a second, 30 ms late, to 3 mm.
Even unshoved, the rigid robot falls with realistic senses, going up and going down. One error at a time, on 30 shoved drives that perfect
senses bring 27 of home (`research/results/sensing`):

- **Delay hurts most:** one 8 ms control step brings 13 home, and 4 ms at 240 Hz 17. Climbing suffers most. No single late
  sense explains it: the gyro alone gives 21, the body's place alone (carried forward) 27. It is their coming late together.
- **Lean must be known to 0.2° or better:** 0.5° gives 9, 0.2° 25, 0.1° 26. That rules out a plain accelerometer filter, and
  calls for a good IMU, calibrated, perhaps helped by the legs' kinematics when three wheels are down.
- **Position:** odometry and 10 Hz cameras give 20; 30 Hz, quicker cameras 24.
- **The small errors add up:** contact, gyro noise, stairs, encoders and speeds each cost 0 to 2, together 9.

What it means:
- The rule-based driver was built, without anyone meaning it, on perfect and instant knowledge, and the simulation never said
  otherwise. Its balance acts within a control step on what it senses.
- Whatever drives the real robot must be developed with sensing like this in the loop. That decides it for training: the trained
  driver learns with `Sensors` between it and the simulation, with every figure varied from drive to drive, and with a short
  history of what it sensed and did, so that it can allow for delay.
- It sets requirements for the parts: an IMU good to 0.2° while moving; a control loop of at least 240 Hz with little delay (a
  CAN bus at 1 Mbit/s for 15 motors, or several buses); and cameras that locate the stairs at 30 Hz.
- The rule-based driver could be made to cope, by predicting ahead in its balancing and filtering what it senses, but that is
  the growing complexity a trained driver avoids. It stays useful as the reference plan for training, and for comparing designs
  with perfect senses.

## Answered: arms and shin that bend are too much for the rule-based driver

The simulation can now let the arms and shin give, as real ones would (`flex.ts`; `FLEX=` in `research/shoves.ts`). Each tick
it works out, by beam theory, how far the carriage drops and the shin tilts under load for the arms' pose at that moment. That
covers bending and twisting of both arms, tilt of the hip and elbow bearings, and bending of the shin and tilt of its guide, all
with play if wanted. The motors measure only their own joints, as their encoders would. Without `flex`, drives are unchanged.

- **The drafted parts are softer than the draft said.** 60 x 30 x 2 aluminium arms, a 30 x 30 x 2 shin and bearings at
  30 000 N·m/rad hold the carriage at 86 N/mm, not 326, and the tyre sideways at 12 N/mm. The upper arm twists, with the folded
  forearm as a lever, and the bearings tilt. Bending, the only thing the draft counted, is the smallest part (`engineering.md`).
- **With them, the driver first failed every drive: the wheels hopped.** It pushes each standing shin against any rocking its
  gyro senses. On springy arms, that push sets the body ringing at 20 to 40 Hz, the wheels bounce, and it never settles.
  Smoothing the gyro over 20 ms (`smoothing` in `PlanDriver`) and pushing harder against rocking helped most. Shoved drives
  that arrive (`research/results/flex`):

  | Robot | Driver | Arrive |
  |---|---|---|
  | Rigid, as before | as before | 115 of 120 |
  | Rigid | gyro smoothed | 113 of 120 |
  | Draft parts | as before | 0 of 120 |
  | Draft parts | gyro smoothed | 54 of 120 |
  | Draft parts | gyro smoothed, pushing at 2000 not 1500 N per m/s | 68 of 120 |
  | Draft parts, with the shin and steering drives at their limits (200 N/mm and 0.5 mm; 10 N·m/rad and 4°) | smoothed | 2 of 60 |
  | 40 x 20 x 2 arms | smoothed | 0 of 60 |
  | 40 x 40 x 2 shin | smoothed | 44 of 60 |
  | 80 x 40 x 2 arms, bearings at 100 000 N·m/rad | smoothed | 45 of 60 |
  | Everything very stiff: 80 x 40 x 3 arms, 40 x 40 x 3 shin, bearings and guide at 1 000 000 | smoothed | 58 of 60 |

  Very stiff parts drive as well as rigid ones, which is a check on the model. `flex-draft` in the test viewer replays 30 of these drives with the draft parts (19 arrive).
- **What it means.** The rule-based driver was tuned on a rigid robot and leans on that: its balance and its push against
  rocking both act on the gyro within a few hundredths of a second. Real give in the arms and shin puts a spring in that loop.
  Two things help, and the robot will want both: a stiffer structure, and a driver that expects the give. A trained driver
  should learn on the flexible simulation, with the stiffness varied from drive to drive, so it never counts on rigidity.
- **The earlier limits for the shin and steering drives no longer stand on their own.** They were found with rigid arms. Their
  give now adds to the structure's, and with both at their limits almost nothing arrives. The stiffness has to be shared out
  over the whole chain from hub to tyre.
- The flexible simulation takes two to six steps for each of the rigid one's, so it runs two to four times slower. Fine for
  checks, slow for training, which is one more reason to train in MuJoCo.
- The test viewer shows what the bending does to the robot, not the bending itself, which is a millimetre or two.

## Answered: why strides failed at the first step

Two faults fed each other, and both are fixed:

- The first wheel could arrive almost level with the tread, touch it early with about 100 N, and bounce. The planner now brings every
  wheel down at a slope (`LAND_ABOVE` in `plan.ts`). The tuner never saw this: it scores only steady climbing, where a wheel rises
  three steps, not one.
- After a bounce the plan went on as if the wheel were down, carrying the body towards it and tipping the robot the other way. The plan
  now waits for the robot to settle back (`BOUNCE` in `driver.ts`), but only if the wheel is more than 3 mm up (`LIFTED`). At first it
  also waited whenever a wheel went light, 20 to 40 times a climb. Braking that often upset the balance, and made 9¼" and 12" treads worse.

Four strides for each robot, each given the same 120 shoves, 60 each way. The lighter robot has 1.0 kg less on each leg, moved to the hub.

Scored before the 3 mm limit was added:

| Arrived, of 60 | Up, before | Up, after | Down, before | Down, after |
|---|---|---|---|---|
| Today's weights (`now0` to `now3`) | 26, 0, 0, 15 | 34, 25, 9, 58 | 39, 45, 33, 42 | 56, 58, 53, 58 |
| Lighter legs (`light1` to `light4`) | 4, 21, 0, 41 | 10, 47, 47, 57 | 56, 56, 47, 57 | 58, 59, 58, 60 |

## Answered: why the low platform failed

About half the crossings fell 2.5 m along, as the first wheel lifted to step down. Just before lifting, that wheel hardly moves, and
steering to put right an error of a few millimetres turned it 20 to 30° off. The driver slowed the plan for that, though the robot's
lean at that moment depends on keeping its speed. It then darted its other wheels aside to catch itself, and sometimes skidded and fell.
The driver no longer slows for a wheel about to lift (`ahead` in `driver.ts`): 48 of 48 arrive, against 23 before with the same nudges.
Treating that wheel as already lifted was much worse.

## Answered: the weak treads needed new strides

Climbing 241, 248 and 280 mm treads, only 8, 12 and 13 of 18 arrived. New strides for 241 and 280 mm, tuned from `now3`, bring all three to
18 of 18. 248 mm has no stride of its own: it uses a blend of 241 and 254, which works better than any made for it, probably because
both come from `now3`. 229 mm then got a new stride too, also from `now3`: 36 of 36 climbs arrived while choosing it, against 30 for
the old one, and 235 mm, which blends it with 241, went from 17 to 18 of 18. The tuner's own score says little about which strides drive well, so make several and choose by driving them.

## Answered: where the motors go matters little for driving

Twelve layouts: the shin motor (0.5 kg, a guess) at the end of the arm, the elbow or the hub, and the steering motor (0.4 kg) at the
wheel, the top of the shin, the elbow or the hub. The total weight stays 16.5 kg. Each got five strides tuned for 254 mm treads, and its
best two were driven 36 times up, 24 times down and shoved 120 times, with rigid joints. The best stride of each:

| Shin motor at | Steering at | Climbs, of 36 | Shoves, of 120 | Climb | Hip, 99% |
|---|---|---|---|---|---|
| End of arm | Wheel (as now) | 36 | 117 | 29.6 s | 6.7 N m |
| End of arm | Top of shin | 36 | 117 | 30.4 s | 6.6 N m |
| End of arm | Hub | 35 | 113 | 28.9 s | 5.3 N m |
| Elbow | Wheel | 35 | 116 | 30.5 s | 6.0 N m |
| Elbow | Hub | 36 | 114 | 29.0 s | 5.3 N m |
| Hub | Top of shin | 34 | 115 | 28.5 s | 5.3 N m |
| Hub | Elbow | 36 | 115 | 29.4 s | 5.4 N m |

The rest score no better (end/elbow 116, elbow/elbow 114, elbow/top 110, hub/hub 110, hub/wheel 105). Every finalist made all 24 descents
but two, which made 23. Moving both motors inwards trims the hip's load by about a fifth and a climb by a second or so; the elbow and shin
work as hard as before. The tuner also finds fewer good strides for light legs: it steps faster, and more of its strides fall over. With
links that only just meet the limits above, the inward layouts would lose a little more. So placement should be chosen for how simple
and stiff the build is, not for how it drives, which puts in question the decision to move weight inwards. Results are in
`research/results/layouts`.

## Answered: how stiff the shin and steering must be

The simulation can now join the shin and steering motors to their joints by a spring with play, as a cable, belt or gears would
(`Links` in `physics-sim.ts`; `LINK=` in `research/shoves.ts`). With the usual 120 shoves, against 115 for a rigid joint:

- **Shin:** 400, 200 and 100 N/mm give 114, 113 and 112; 70 gives 104 and 50 only 81. Play hurts descents most: 0.5 mm gives 110, 1 mm 98,
  4 mm 76. A heavier rotor, as felt at the shin, needs a stiffer link: 2 kg is fine at 200 N/mm (113) but not at 100 (83).
- **Steering:** forgiving. 10 N m/rad gives 112, 3 N m/rad 108; 8° of play still gives 110.

So, with about twice the margin: **shin at least 200 N/mm and at most 0.5 mm of play; steering at least 10 N m/rad and up to about 4°
of play**, for the whole path from motor to wheel. Steering can move inwards by almost any link. For the shin, steel cable in a tensioned
loop looks stiff enough from the elbow, and only just from the hub; plain timing belts look too soft, and gears or splines need to be
anti-backlash. Pulley blocks multiply the rotor's felt inertia by the square of their advantage, so the shin motor's rotor inertia,
from its datasheet, decides how much advantage is safe. The rule-based driver, on 10" stairs; results in `research/results/links`.

## Answered: arm length hardly matters on 10" stairs

Seven sizes, each with its thigh and forearm 15% shorter or longer than today's (222 and 245 mm), or both. The arms' weight changed with
their length; the motors stayed. Each size got six strides tuned for 254 mm treads, with the shin's travel refitted (`--fit-shin`), and its
best two were driven 36 times up, 24 times down and shoved 120 times. Every finalist made all 24 descents and 34 to 36 climbs, and
110 to 116 of 120 shoves arrived. Two strides for the same robot differ as much as two sizes do: today's arms scored 110 and 112 with
new strides, and 117 with `now3`. Speed, sway and arm load hardly change either. So, within 15%, choose arm length for other reasons:
weight, width, and reach to deep and shallow treads. Results are in `research/results/arm-lengths`.

## Answered: lighter legs help less than it seemed

Before those fixes, lighter legs looked much harder to knock over: 90% arrived going down, against 66%. Most of that was the driver
handling bounces badly. Now it is 98% against 94% going down, and 67% against 53% going up, where strides differ far more than robots
do. The best stride of each is as good as the other: 116 of 120 for today's weights (`now3`), 117 for lighter legs (`light4`).
Moving weight inwards still helps speed and the hip (see `prototype.md`), but balance is no longer a strong reason for it.

Scores from before the balancer was fixed, when the order of drives changed the results, are only rough.

## New: drawings, renderings and a test viewer

- **Engineering:** `engineering.md` is a first draft for discussing materials and construction, with four A3 drawings in `drawings/`
  (general arrangement, leg, shin and carriage, single-leg test rig) drawn from the simulated design by `npm run drawings`.
- **Arms count towards stiffness.** Engineering the arms showed that they give in series with the shin's drive. The first figures
  counted only bending and were far too kind; see the section on bending arms and shin above.
- **A single-rod shin sticks up 610 mm above the arms when standing.** A telescoping shin, which the simulation draws, avoids that.
- **Motors are drawn** on the design and drive pages, in any of the layouts.
- **Test drives can be replayed.** `tests.html` plays them back, successes and failures. Make them with `research/record.ts` (see
  `../research/README.md`); `docs/renderings` has stills.

## Next

1. **Train a driver** (`training.md`, `../training/README.md`, `progress.md`). Steps 1 to 7 are done: a driver trained in MuJoCo on the
   GPU balances on two wheels, and pirouettes on the floor following the plan, with realistic sensing, shoves and arms and
   shin that bend: 100% in MuJoCo and 30 of 30 in Rapier, against 23 of 30 for the rules. It tolerates far less stiffness
   than the rules; 1° of play is the first limit found. The planner now steps through single obstacles (one leg lifted at a
   time, the formation turning so the wheels arrive one by one), faster than the pirouette. The driver follows it on the eight
   courses it trained on (96.8% in MuJoCo), but not yet on obstacles it never saw.

   Step 8 is done:
   - On stairs, the pirouette already lifts each wheel as it arrives at the first and last riser. Stepping through every
     riser is slower or impossible.
   - The planner keeps the quicker way that works.
   - Treads deeper than the arms reach are pirouetted with two or more footholds each, apart from a gap at 356 to 406 mm.
   - A driver trained from scratch on 80 varied lanes, sensing the ground near its wheels, gets 84.8% in MuJoCo. It
     generalises to courses it never saw, but in Rapier it still trails the rules going down stairs and over the sill.

   Next (step 9): a trained planner. Before that, it may be worth making the new driver reliable in Rapier.
2. **Make the structure stiffer, aimed at twisting:** closed, wide arm sections and preloaded bearings that resist tilt, set
   far apart. Then share the stiffness out over arms, bearings, guide, shin and the shin's drive.
3. **Try telescoping shins in the simulation** before building, so the shin type is settled before the rig.
4. Discuss `engineering.md`: materials, arm and shin sections, how the shin is guided and driven, where the steering motor goes.
5. Find a light steering motor, then build the single-leg rig (drawing 4).

## Good to know

- The strides for 203, 216, 305, 330 and 356 mm treads are older. 305 and 330 climb well; 203 and 356 haven't been driven with weight.
- After changing the planner or driver, run `npm run research -- treads`: a change that helps one tread depth can hurt another.
- `research/shoves.ts` reads `FLEX=draft` (or a variation, see `parseFlex` in `flex.ts`) for bending arms and shin, and `STEADY`
  and `SMOOTH` for the driver's push against rocking and its gyro smoothing. Flexible drives with the draft want
  `STEADY=2000 SMOOTH=0.02`. The defaults are still those of the rigid robot.
- `research/shoves.ts` reads `SENSE=real` (or `good`, or changes such as `real,delay:0.02,tiltError:0.0035`; see
  `parseSensing` in `sensing.ts`) for realistic senses, and `RATE=240` for the driver to act 240 times a second. `good` wants `RATE=240`.
  `research/sense-check.ts` drives once, unshoved, and prints what is sensed against what is so.
- Judge balance over many shoved drives: 30 is too few to tell two strides apart. `SEED=101 npm run research -- shoves base 1` gives
  30 different shoves.
- `prototype.md` covers the build, `training.md` the trained driver, `../research/README.md` the experiments.
- Weights are guesses: about 16.5 kg in all.
