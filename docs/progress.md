# Progress

One report per finished step, newest last. `status.md` describes where things stand now; this file keeps the history.

## 2026-12-28: Step 4, balancing on two wheels with a trained driver (commit d6b2b60)

A driver trained in MuJoCo on the GPU keeps the robot up on two wheels on the floor, with realistic sensing and random shoves. It also does this in Rapier, which it never trained in, and it plays in the browser.

**The task.** The robot starts in the pose the first climb balances in, with one wheel lifted 280 mm. Left alone it falls in about 1.2 s. It must stay up for 10 s near where it started while being shoved. Every training robot differs in friction, contact stiffness, hub mass, motor strength and sensing (perfect up to 1.5 times the realistic errors, readings a step or two late). Putting the lifted wheel down counts as a fall.

**Results** (each robot's first 10 s):

| Test | MuJoCo, 2,048 robots | Rapier |
|---|---|---|
| Realistic sensing, shoves up to 0.15 m/s | 99.9% stay up | 50 of 50 |
| Perfect sensing | 100% | 50 of 50 |
| No shoves | 100% | 30 of 30 |
| Shoves up to 0.25 m/s (harder than it trained on) | – | 34 of 50 |

It stays within about 40 mm of where it started and within 0.3° of level. Training took about 20 minutes, about 14 days of simulated time.

**Problems found and fixed:**
- Early policies balanced with the arm motors at full torque most of the time, in effect shaking the robot upright.
- Next they swung the lifted leg as a counterweight. That leg now has to hold its pose closely.
- The policy struggled to swing the arms exactly as a rolling wheel needs. It now says how the hub and wheels should move, and the arm speeds come from the leg geometry, as in the rule-based driver.
- A bug in the MuJoCo motors: their braking against speed, applied once a step, overshot on the light hub. MuJoCo now applies it implicitly; the motor law is unchanged. Arm motors now reach 95% of their strength 0% of the time in MuJoCo and 2% in Rapier.

**Earlier steps re-run after the fix:**

| Check | Before the fix | After the fix | Rapier |
|---|---|---|---|
| Standing agreement | 0.5 mm | 0.15 mm | – |
| Unshoved climb | 34.9 s | 29.6 s | 29.4 s |
| Rule-based shoved drives arriving (of 120) | 71 | 104 | 115 |

Soft contacts still trip the rules: only 21 of 120 arrive.

**To see it:** on the drive page, tick "Learned: balance on two wheels" and use Push. `npm run research -- balance` runs the Rapier test.

**Not covered yet:** rigid arms and shin; standing still only.

## 2026-12-28: Step 5, balancing on arms and shin that bend

The trained balancer now learns on arms and shin that bend, as the drafted parts would, and stays up every time in both
simulators, with no arm motor straining on the drafted parts.

**The model.** MuJoCo now bends the arms and shin as Rapier does. Each carriage hangs from its forearm on three joints: it
drops, and the shin tilts two ways. They are held as stiffly as beam theory says the arms, bearings, shin and guide would,
for the pose at each moment. Checked against Rapier:
- the stiffness figures are identical;
- standing sag is 0.42 against 0.36 mm;
- after a knock, both peak at 0.86–0.88 mm and ring at about 14 Hz.

Training is no slower than on the rigid model.

**Training.** Each robot was 0.3 to 3 times as stiff as the drafted parts, with up to 0.5° of play in the bearings and the
guide. It started from step 4's policy and took about 40 minutes.

**Results** (realistic sensing, shoves up to 0.15 m/s):

| Test | MuJoCo | Rapier, 50 runs |
|---|---|---|
| Drafted parts | 100% of 2,048 stay up | 50 of 50; arms at full strength 0% of the time |
| Half as stiff | 100% | 50 of 50; 0% |
| 0.15 to 2 times as stiff | 100% at every stiffness tried | – |
| Up to 1° of play | 100% | 50 of 50 at 0.5°; 0% |
| Rigid | 100% | 50 of 50; 3.9% |
| Shoves up to 0.25 m/s, drafted parts | – | 50 of 50 |
| Shoves up to 0.25 m/s, rigid | – | 50 of 50 (step 4's policy: 34) |

It stays within about 40 mm of where it started.

**A problem found and fixed.** The first retrained policy let the two standing legs push against each other through the
floor. Soft arms made that cheap, and MuJoCo's contacts let it slip, so MuJoCo didn't show it. In Rapier, its arms ran flat
out 32% of the time on rigid arms and 8% on the drafted parts. A penalty on arm effort, and stiffer robots in training,
brought that down to 4% and 0%.

**What it means for the design.** The rule-based driver needed far stiffer parts: on the drafted ones it arrives in only
54–68 of 120 shoved drives. The trained driver balanced at every stiffness tried, down to 0.15 times the drafted parts, and
with 1° of play. Balancing still is the easy case, though. The real stiffness and play limits will come from the pirouette
and the stairs, and the same sweep (`balance.py test --sweep`) will measure them there.

**Not covered yet:** springs and play in the shin's and steering's drives, which Rapier models (`links`) but MuJoCo doesn't
yet.

**To see it:** on the drive page, tick "Learned: balance on two wheels" and "Arms and shin bend (drafted parts)". The second
box works for the rule-based driver too.

## 2026-12-28: Step 6, the pirouette on the floor

A trained driver now pirouettes on the floor: each leg in turn lifts, swings round and comes down, following the plan at
its own timing, with realistic sensing, shoves and arms that bend. It does better than the rule-based driver.

**How.** The plan becomes a reference, 120 times a second:
- where the hub and every joint should be, and which wheels are down;
- the motor speeds and efforts that would keep them there.

The policy adds corrections, learning the balance itself. The same code feeds training and the browser. Training started
from scratch and took 50 minutes. With no corrections, the plan alone falls in the first stretch on two wheels.

**Results** (11 s of plan, shoves up to 0.15 m/s, realistic sensing, drafted bending parts unless stated):

| | Learned | Rules (tuned for bending parts) |
|---|---|---|
| MuJoCo, 2,048 robots | 100% through | – |
| Rapier, 30 runs | 30 through, 25 mm from the plan (worst 71), 11.0 s | 23 through, 85 mm (worst 445), 14.1 s |
| Rapier, perfect sensing | 30 | 30, 12.3 s (0 with default settings) |
| Rapier, rigid | 30 | 25 |
| Rapier, shoves up to 0.25 m/s | 28 | 28, with perfect sensing |
| Unshoved | 17 mm from the plan (worst 23) | – |

**Stiffness and play.** From a quarter of the drafted stiffness to twice it, 99.9–100% get through. Play gives the first
real limit: 0.5° is fine, but 1° drops it to 95%.

**What it doesn't do yet.** The trained driver follows whatever plan it is given, and its inputs are nothing particular to
pirouetting. But the planner only knows the pirouette. Other manoeuvres need adding to the planner first:
- stepping through a single obstacle, or the first and last stair;
- treads deeper than the arms reach.

**To see it:** on the drive page, tick "Learned: pirouette (its own course)", and "Arms and shin bend" if wanted.

## 2026-12-29: Step 7, stepping through

The planner can now step through a single obstacle instead of pirouetting. Each leg lifts as it reaches the obstacle,
while the other two balance. The wheels reach it one at a time, because the formation turns as it approaches. Three
versions were tuned and compared with the rules in Rapier, and the turning one won. The trained driver follows it on
the courses it trained on. It does not yet handle obstacles it never saw.

**How it steps through** (`stepThrough` in `src/core/plan.ts`, settings in `src/core/through.json`):
- **The obstacle.** Each edge or ridge of the obstacle is a zone.
- **The formation.** The robot rolls up in a triangle of set radius and heading. It turns at a set rate per metre as it goes, so
  the turn decides when each wheel arrives.
- **The lifted wheel.** As a wheel nears a zone, it lifts, swings over with a margin either side and comes down.
- **The other two wheels:**
  - They drop back or catch up.
  - They turn towards the lifted leg, so that the line between them passes under the hub. The leg moving clockwise takes
    more of that turn, because the elbows fold one way.
  - They stay a wheel radius from any edge.
- **Checks.** The planner now flags any moment with fewer than two wheels down.
- **Platforms.** A platform crossed from side to side is one crossing with three levels.
- **Where it is used.** Only for single obstacles. Stairs still pirouette. Stepping on and off the first and last stair is
  part of step 8.

**Three versions,** each tuned (`npm run tune-through`, CMA-ES) from two seeds and then refined. The tuner charges for bad
poses, missing support and time:
- **Rolling** keeps going while a wheel is in the air.
- **Stopping** all but stops for each wheel.
- **Turning** rolls and turns, so the turn sets when each wheel arrives.

Rule-based driver in Rapier, 30 drives on each of nine courses (sill, angled bar, low platform, steps of 50 to 197 mm,
150 mm at 20°, 100 mm bar), perfect senses, small nudges (`research/through.ts`, `DRIVE=30`):

| Version | Arrived, of 270 | Times |
|---|---|---|
| Pirouette (as before) | 270 | 15.4 to 26.4 s |
| **Turning (chosen)** | **270** | **11.1 to 23.8 s** |
| Turning, other seed | 267 | 13.3 to 27.3 s |
| Rolling, two seeds | 230 and 244 | |
| Stopping | 130 | 17 to 37 s |

**The trained driver.** A "yard" in MuJoCo holds several lanes, each with one obstacle, side by side in one model
(`src/core/yard.ts`). The eight hand-made lanes are:
- the floor pirouette;
- up onto and off platforms of 50, 100, 150 and 197 mm, and of 150 mm turned 20°;
- a 100 mm bar;
- a 40 mm sill.

Training started from step 6's driver and took about 3½ hours:
- 3,000 iterations;
- 6,000 more once the turning version was chosen;
- 3,000 more, with the angled platform drawn four times as often. That lane had been at 37%. In both simulators, the robot fell
  at the same moment: 7.5 s in, as the hub swung back under a lifted leg. The extra practice brought it to 96%.

MuJoCo, 2,048 robots, drafted bending parts, shoves up to 0.15 m/s:

| Lane | Realistic sensing | Perfect | No shoves |
|---|---|---|---|
| All | 96.8% | 98.3% | 99.6% |
| Pirouette on the floor | 98.5% | 98.1% | 100% |
| Up and off 50 / 100 mm | 99.2% / 99.2% | 99.2% / 99.2% | 100% |
| Up and off 150 / 197 mm | 96.4% / 94.6% | 97.2% / 96.9% | 100% |
| Up and off 150 mm at 20° | 95.7% | 99.2% | 96.9% |
| Over a 100 mm bar | 93.1% | 96.7% | 99.6% |
| Over a 40 mm sill | 98.0% | 100% | 100% |

Rapier, 30 runs each with the same shoves. Each cell gives the runs that got through, the median distance from the plan and
the time. The rules use the settings tuned for bending parts.

| Lane | Learned, realistic sensing | Rules, realistic | Rules, perfect |
|---|---|---|---|
| Pirouette on the floor | 30, 66 mm, 11.00 s | 23, 85 mm, 14.14 s | 30, 41 mm, 12.27 s |
| Up and off 50 mm | 30, 39 mm, 15.19 s | 22, 196 mm, 18.68 s | 29, 57 mm, 17.38 s |
| Up and off 100 mm | 29, 43 mm, 15.86 s | 18, 201 mm, 19.31 s | 30, 61 mm, 18.29 s |
| Up and off 150 mm | 28, 51 mm, 16.84 s | 16, 149 mm, 20.07 s | 28, 64 mm, 19.74 s |
| Up and off 197 mm | 29, 45 mm, 20.58 s | 3, 258 mm, 25.55 s | 29, 72 mm, 23.18 s |
| Up and off 150 mm at 20° | 30, 39 mm, 18.26 s | 19, 91 mm, 21.37 s | 29, 44 mm, 20.53 s |
| Over a 100 mm bar | 27, 45 mm, 10.30 s | 30, 45 mm, 12.19 s | 30, 32 mm, 11.09 s |
| Over a 40 mm sill | 30, 41 mm, 9.18 s | 30, 200 mm, 12.00 s | 30, 33 mm, 10.23 s |

The learned driver is faster everywhere, because it keeps to the plan's timing. With realistic sensing, it beats the rules
on every lane but the bar (27 against 30) and the sill (a tie). The rules match it only with perfect senses.

**Stiffness and play** (MuJoCo):
- 0.25 to 2 times the drafted stiffness: 96.1 to 96.9%.
- Rigid: 97.2%.
- Play of 0.25° / 0.5° / 1°: 96.3% / 93.4% / 68.8%. Play is again the limit, and stepping through is harder on it than the
  floor pirouette was (94.8% at 1°).

**What it can't do yet: obstacles it never trained on.** In Rapier, on three courses from `courses.ts` that it never saw:

| Course | Learned | Rules, realistic |
|---|---|---|
| Over a low platform (150 mm, turned 11°, the path slightly off square) | 0 of 30 | 21 |
| Over a door sill | 30 | 28 |
| Over something at an angle (100 mm bar, turned 26°) | 3 | 28 |

It has learned its eight courses by heart. I tried to fix that within this step:
1. I added 24 lanes with random obstacles: platforms 40 to 200 mm and bars 20 to 120 mm, turned up to 31° and approached up to
   10° off square. On these, the eight-lane driver gets 0 to 98%, 42.5% overall.
2. Training on all 32 lanes broke the lanes it knew within a few hundred iterations. The floor pirouette went from 100% to 0%.
   The robots turned off heading and lost their place.
3. It was never told how far it was turned from the plan's heading, only how far it was from the plan's position. I added
   that as a sensed figure, with gyro drift of about 0.02 rad. I widened the checkpoint with zero weights so the driver
   started out acting as before (`training/widen.py`). That cured the turning off heading. But the known lanes still
   slipped (the floor pirouette to 56 to 77%), and the random ones stayed at 0 to 66% after 1,000 iterations.

So generalising needs a bigger change than this step allows. It probably needs these:
- training from scratch on varied courses from the start;
- a larger network;
- perhaps letting the driver see the ground near each wheel.

This fits step 8, whose yard needs stairs anyway. Until then, the driver in use is the eight-lane one. It now takes the
heading input, weighted zero, so it acts exactly as before. The drive page offers it only on the courses it knows.

**Other changes:**
- The reference's `lift` is now 0 for a planted wheel. Otherwise it is the height above the higher of where the wheel last stood and
  where it lands next.
- The training yard's lanes are in the drive page's course list.

**To see it:** on the drive page, tick "Step through single obstacles" and choose a "Training yard" course. Then tick
"Learned: follow the plan" (and "Arms and shin bend" if wanted). The rule-based driver steps through any single obstacle when
the first box is ticked.

## 2026-12-30: Step 8, stairs, the planner's choice of manoeuvre, and a driver trained on varied courses

**The planner on stairs.** The plan said to step through the first and last stair and pirouette in between. I found that the
pirouette already does what that was for. Each pirouette step moves one wheel from foothold m to m+3, so the first three
steps put the wheels onto treads 1, 2 and 3 one at a time, each lifted as it arrives at its riser, with the other two
balancing. The last three do the same at the top. Stepping through the first stair instead would need all three wheels on
tread 1 at once, which doesn't fit on a normal tread. Stepping through every riser needs three times the lifts. It can't plan
at all on treads up to 330 mm, and on deeper ones it is slow.

Times for planned crossings of 4 risers (`research/results/deep/stair-ways.txt`, up and down the same):

| Tread | Pirouette | Stepping through |
|---|---|---|
| 229 to 330 mm | 29 to 30 s | can't plan |
| 400 mm | can't plan | 171 s |
| 500 mm | 43 s | 170 s |
| 600 mm | 44 s | 97 s |
| 800 mm | 55 s | 77 s |
| 1,000 mm | 69 s | 115 s |
| 1,200 mm | 71 s | 119 s |

**Treads deeper than the arms reach.** The pirouette copes by putting two or more footholds on each tread. With weight and
gentle nudges in Rapier, the rules drove 6 of 6 up and 6 of 6 down at 500, 600, 800 and 1,000 mm (`treads.txt`), at
close to the planned time.

I tuned stepping through stairs for deep treads (`npm run tune-through -- --courses=deep`, 400, 600 and 1,000 mm, up and
down; `results/deep/tuning` and `refined`). The best settings were still slower than the pirouette at every depth from 700 to
1,500 mm (98 to 179 s against 56 to 85 s). So:
- the planner can be given stepping-through settings for stairs (`deep` in the stride set). It then plans both ways and
  keeps the quicker one that works (`makePlan`; `planOnce` plans one way);
- by default it isn't given any, so stairs are pirouetted.

**One gap remains: treads of 356 to 406 mm.** One foothold per tread puts the next foothold beyond 356 mm, which is out of
reach. Two per tread are shorter than 203 mm, the shortest stride we have. I tuned strides for 178 to 190 mm footholds, at full
and half rise (`results/deep/steps`). With them, 400 mm treads drove 12 of 12. But 360 to 390 mm treads mostly fell (3 of 24 at
best), so none is in use. Such treads are rare in homes; filling the gap needs a different manoeuvre for these depths.

**Planner fixes:**
- When stepping through, only one wheel is ever in the air. If a wheel reaches its edge while another is still up, it waits.
  Before, deep treads lifted two at once.
- The plan lists how it crosses each obstacle (`manoeuvres`), and the drive page shows it under "Crossing by".

**The driver.** As agreed, I trained a new driver from scratch on varied courses, with a larger network and sensing the ground.

- **The yard** now has 80 lanes in 56 places, 6 m apart:
  - the 8 hand-made lanes;
  - 24 random obstacles (platforms and bars, turned and approached off square);
  - 24 random flights (rise 100 to 200 mm, tread 229 to 330 mm, 2 to 5 risers, 0.8 to 1.2 m wide, walls or not), each
    climbed up in one lane and down in another.

  A lane is kept only if its plan is clean in every pose. The first yard let in 15 lanes whose plans had small faults, such
  as a shin touching a stair rail.
- **Sensing the ground.** The driver senses the ground's height at 9 spots around each wheel (a 3 by 3 grid 80 mm apart, in
  the body's frame), measured from the wheel's bottom and clipped to ±0.3 m. That is 27 more inputs, 96 in all. In MuJoCo,
  the heights come from a 2 cm height map of the yard. Each run has its own offset (σ 5 mm) and each reading its own noise
  (3 mm). In the browser and Rapier, they come from the course itself.
- **The network** is actor 256-256-128 and critic 512-256-128. The step 7 driver had two layers of 128.
- **Training:**
  - 10,000 iterations at the usual settings;
  - 8,000 with turned platforms and descents drawn twice as often. That stalled at about 69%, trading lanes against each
    other: the hand-made lanes swung from 85% to 65% and back;
  - 10,000 more with twice as many robots (8,192) and smaller updates (PPO's desired KL 0.004 instead of 0.01). That took it
    from 69% to 85%.

  The whole run took about 14 hours on the RTX 3090.

**Results in MuJoCo** (`training/results/general.txt`; realistic sensing, shoves up to 0.15 m/s, bending parts):
- overall 84.8% of 2,048 runs (85.5% with perfect sensing, 86.9% unshoved);
- by group: hand-made lanes 84.5%, random obstacles 75.7%, up stairs 91.5%, down stairs 85.5%;
- 45 of 80 lanes at 90% or more. The worst are a 186 mm platform turned 27° (4%), two turned bars (6 and 15%) and the 197 mm
  platform (32%).

**Results in Rapier, against the rules** (20 runs each, same shoves; the rules with perfect senses):

| Course | New driver | Rules |
|---|---|---|
| Up the stairs | 15 | 11 |
| Down the stairs | 5 | 15 |
| Over a low platform (unseen) | 13 | 17 |
| Over a door sill (unseen) | 3 | 17 |
| Over something at an angle (unseen) | 17 | 18 |

On the step 7 lanes it gets 17 to 20 of 20, except the 197 mm platform at 1. The step 7 driver got 27 to 30 of 30 there.

**What that means:**
- It does generalise. On the three unseen courses the step 7 driver got 0, 30 and 3 of 30. This one gets 13, 3 and 17 of 20,
  and between checkpoints the sill swung from 3 to 9 of 10.
- It isn't reliable yet. It beats the rules going up stairs. It is well behind them going down stairs and on the sill, both of
  which pass far more often in MuJoCo than in Rapier.
- In Rapier it still pulls hard: an arm at 95% of its strength 7 to 21% of the time, against 1 to 3% for the rules (in MuJoCo, 1.7%).

So the step 7 driver stays in charge of its eight lanes. The new one (`training/policies/general.json`) drives everything else
that steps.

**The time reward** is still deferred. It would need the driver to set its own pace along the plan, which is a new action,
and the driver should be reliable first.

**What next for the driver** (my suggestions):
1. Close the gap between MuJoCo and Rapier on going down stairs and the sill. Find out with `why_fell.py` and a Rapier
   trace where they part.
2. More random lanes, so it can't learn them by heart.
3. Then train longer at the gentler settings; it was still improving slowly.

**Other changes:**
- `pirouette.py train --yard` writes `policies/general.json`; `--blind` (without ground heights) writes `yard.json`.
- `--kl` sets PPO's desired KL.
- `export.py` reads the layer sizes from the checkpoint.
- `research/yard-check.ts` lists the yard's lanes whose plans have faults.
- Three new tests: stepping through deep stairs keeps two wheels down; the planner keeps the quicker way and pirouettes up
  ordinary stairs; the driver senses the ground. 131 tests pass.

**To see it:** on the drive page, choose any course that steps, such as "Up the stairs", and tick "Learned: follow the plan".
The step 7 driver takes the training-yard lanes it knows (with "Step through single obstacles" ticked) and the floor
pirouette.

### Step 9: back to basics (31 December 2026, in progress)

Even the floor pirouette was unsteady, so training starts again with simple exercises on a flat floor, and moves on when they are
steady in both simulators.

**A correction to step 8.** Its lanes were cut off a second after the last step, while the robot was still rolling, so its
scores (84.8% in MuJoCo, and the Rapier table) are too generous. Run on until the robot has stopped (`stretch()`), a driver trained that
way got 69 to 70% of a 56-lane yard it never trained on, whichever checkpoint was tested. An arm's corrections were at their limit
nearly all the time.

**The exercises** (`src/core/exercises.ts`, `npm run basics`), in order: stand, roll, turn, shift weight, lift a wheel, put a
wheel somewhere else, lift one while rolling, then one wheel up or down a single step from different angles, then pirouettes and stepping through with nothing in the way. Rolling ones mostly
end on the move. Each has a goal: the hub's speed, direction and turning on leaving, and the wheels' places. There are 1,984 to train on
and 172 others for testing.

**The driver** (`training/dervish/follower.py`, `training/basics.py`) differs from step 8's:
- it sees two seconds of the plan ahead (it was half a second of which wheels are down), the goal, and which way each wheel points;
- its reward looks about 3 s ahead (it was 0.8 s);
- it is rewarded for keeping the plan's speed and height and for little rocking, and pays for asking beyond its limits;
- a lifted leg may swing as a counterweight, and is held close to the plan only for 0.15 s after lifting and before landing. Before,
  straying from the plan cost a lifted leg's arms 25 times what it cost a standing leg's, all the time.

**What went wrong on the way:**
1. Wheels pointing along the line between them can't catch a tilt. Lifting exercises now have them within 30° of square to it.
2. With less exploration (entropy 0.001, first spread 0.3 to 0.4) no driver learned to balance. This is by elimination: each of the
   other changes was tried alone and did no harm.
3. With 24 exercises of a kind it learned them by heart: 63% of placings it knew, 25% of new ones. There are now 120 of most.
4. It crouched by 10 to 25 mm, and raised wheels touched the floor, until height was rewarded.
5. It wasn't told which way its wheels point. At one point it did 77% of lifts one way round and 27% the other. It was
   closing that gap unaided, so how much the new input helped isn't known.

**Results** on exercises it never trained on, with realistic sensing, shoves and bending parts (`training/policies/basics.json`):

| | MuJoCo, 1,024 runs | Rapier |
|---|---|---|
| Stand, roll, turn, shift weight | 100% | 30 of 30 |
| Lift and hold | 97.1% | 10 of 10 |
| Put a wheel somewhere else | 99.4% | 10 of 10 |

In Rapier, unshoved with perfect sensing, the hub shakes at 0.03 to 0.19 m/s². The step 8 driver shook at 1.3 to 1.4 on the
floor pirouette, a harder manoeuvre, so the two can't be compared directly yet.

**Those scores stopped half a second after the exit**, and hid two mistakes, found by looking further:
- About 2 s after leaving, as its plan ran out, the driver bolted at up to 0.7 m/s too fast. In Rapier 6 of 10 rolling exercises were
  lost there. The preview froze at the plan's last frame, as if the robot were about to stop. It now carries on as it was going,
  which cured it without retraining (42 of 42 of roll, turn, lift, and roll and lift, unshoved). Tests now score nearly the whole run.
- "Round a bend" never curved: the robot turned while rolling straight on. Now about half of those curve, and the others are
  called "Turn, rolling straight on". Curves hadn't been practised before this.

**Lifting a wheel while rolling** also works (99.6% in MuJoCo, 12 of 12 in Rapier), but there an arm was at 95% of its strength 35 to 40%
of the time, against under 2% in MuJoCo. The plan needs 6% at most: the legs push against each other through the floor.
- MuJoCo's wheels crept sideways under load, which let that relax. With firm grip (elliptic friction cones, `impratio` 10) the same
  driver strains 34 to 37% of the time there too. Training now uses firm grip (`grip` in `follower.py`).
- 800 more iterations with firm grip took it off weight shifts but not off rolling lifts. The driver couldn't tell it was
  straining, so it now also senses how hard its arms' motors work, as their controllers know from their current. That
  solved it: with it and firm grip, 1.3% of the time in rolling lifts in Rapier, and none in the other exercises.

**One wheel up or down a step** (3 to 19 cm, from different angles), with whole runs scored, 750 iterations into that stage: 97.5% and 98.7% in
MuJoCo, 15 and 16 of 16 in Rapier, with realistic sensing and shoves. Everything earlier is still at 97% or better.
At the end of the stage (2,000 iterations; `training/policies/basics.json`): 99.7% of 768 in MuJoCo, both step stages 100%, and 92 of 92 in Rapier over
every stage tried, shoved and with realistic sensing, with no arm at 95% of its strength at any time. Unshoved, the hub shakes at 0.02 to 0.16 m/s² there.

**It can't drive whole courses yet.** It failed every run of the floor pirouette, stairs, sill, platform and angled bar, where step 8's driver gets
through the pirouette unshoved (3 of 3) and the sill (6 of 6). Those travel, turn and swing the arms fast at once, on two wheels. So
the next two stages do that on a bare floor: whole pirouettes, and stepping through, at 45 to 100% of the planner's joint speeds.

**Halfway through that** (1,000 iterations, shoved, realistic sensing): stepping through is learned, 96.2% in MuJoCo and 10 of 10 in Rapier. Pirouettes
aren't: 11.4% and 0 of 10. Without shoves, a slightly later driver got through 75% of the pirouettes it trained on, against 20% of new ones, which looked
like memorising the 60 it had. Arm speed, turning speed and wheel angles didn't explain which failed. Next it trains on 240, drawn more often.
Whole courses still fail (0 of 50 over sill, platform, angled bar and stairs).

**By the end of the stage** (2,500 iterations; now `training/policies/basics.json`) most new pirouettes worked, still learning from only 60. So it mainly
needed longer, and memorising was at most part of it. Shoved, with realistic sensing:

| | MuJoCo | Rapier |
|---|---|---|
| Pirouette | 72.9% | 8 of 10 |
| Step through | 99.2% | 10 of 10 |
| Everything (MuJoCo), other stages tried (Rapier) | 96.2% of 768 | 54 of 54 |

Lifts slipped a little in MuJoCo (98.6 to 95.3%), as did single steps (100 to 96 to 97%); each is 2 or 3 failures, so it may be chance. Both pirouettes
lost in Rapier went at about 3.5 s, shoved or not. The run on 240 pirouettes goes on from here.

**With 240 pirouettes**, 1,000 iterations on: 90.0% in MuJoCo and 9 of 10 in Rapier, shoved; 95.7% and 10 of 10 unshoved. Everything else is at 98% or
better, lifts and single steps included.

At the end of that run (2,500 iterations; now `training/policies/basics.json`) pirouettes are at 94.3% in MuJoCo and 10 of 10 in Rapier, shoved, and 100% and 10 of 10
unshoved. One thing got worse: lifting while rolling fell from 100 to 92.6% in MuJoCo, with or without shoves. All of the unshoved failures are
one held-back exercise, where the wheel sometimes lands early (12 of 30 tries, against none before). In Rapier, shoved: 92 of 94, one lost in each of placing and rolling lifts.

**Places are now laid out in a square.** Adding bars and platforms made 441 places, 6 m apart in one row. The simulation blew up 277 times in 300 steps of
4,096 robots, only in places from 257 on: 2.6 km out, 32-bit positions are a quarter of a millimetre apart. In a square around the origin (84 m at
most) it never did. Earlier runs had no such warnings, but the yard of step 8 reaches 720 m (0.06 mm), so it may be worth laying out the same way.

Before training on them, the driver already crosses 4 of 12 bars in Rapier, shoved, but none of 12 platforms.

**After 1,000 iterations on them,** bars are at 92.7% in MuJoCo and 12 of 12 in Rapier, shoved; platforms at 42.5% and 5 of 12. In Rapier, unshoved, all six platforms
crossed by stepping through passed, and all six crossed by pirouetting failed, each at the first lift of the way down. The planner climbs down by
running a climb backwards: it turns the other way, takes the legs in the other order, and points the wheels the other way. No pirouette on the floor or over a bar does that,
so the only practice was in 68 platform crossings. A new stage, "pirouette back", adds 240 on the bare floor (`backwards` in `src/core/exercises.ts`), starting with any leg.

**With those, after 1,250 iterations** (now `training/policies/basics.json`), on held-back exercises:

| | MuJoCo, shoved | Rapier, shoved | Unshoved, both |
|---|---|---|---|
| Cross a platform | 95.8% | 10 of 12 | all |
| Cross a bar | 94.1% | 11 of 12 | all |
| Pirouette back | 100% | 10 of 10 | all |
| Pirouette | 100% | 9 of 10 | all |
| Everything | 99.0% of 768 | 104 of 108 | all |

**Whole courses it never trained on,** in Rapier, shoved, with realistic sensing and flexing parts: door sill 10 of 10, low platform 8 of 10, angled bar 9 of 10. All were 0 of 10
before bars and platforms. Up and down the stairs is still 0 of 10 each: it has never seen stairs. They are next.

**Stairs drawn:** 160 climbs and 160 descents to train on, on 39 flights of 2 to 8 steps (rises of 100 to 200 mm, treads of 229 to 330 mm), at 45 to 100% of the planner's
joint speeds; 12 of each for testing, on 18 other flights. Exercises share flights because each has up to 20 parts to collide with.

**After 1,250 iterations on stairs** (now `training/policies/basics.json`), shoved, with realistic sensing: up 56.5% and down 63.7% in MuJoCo, from 0 and 1%. In Rapier it
got through 11 of 12 each way, and 47 of 50 runs of the five whole courses (stairs 19 of 20), but those tests didn't count touching. MuJoCo ends a
run at the first touch by anything but a tyre. Counted the same way, 13 of 24 stair runs in Rapier were clean, so the two agree. `research/basics.ts` and
`research/pirouette.ts` now report both. It is mostly shins and forks on the steps. The plans pass them with 8 to 18 mm to spare, while the hub strays about 25 mm unshoved and 40 mm shoved.

The bar and platform run's last checkpoint was worse than its 1,250th iteration (pirouettes 90 against 100%, platforms 89.5 against 95.8% in MuJoCo), so ends of runs aren't
always the best: compare a few checkpoints.

**Of the stairs run's last checkpoints,** the best had 2,250 iterations (now `training/policies/basics.json`). MuJoCo, ending at the first touch, 1,536 runs shoved: up
84.3%, down 85.0%, platforms 88.9%, bars 95.6%, everything 96.0%; unshoved 97.1, 94.4, 99.0, 100 and 99.1%. The end of the run was at 81.4 and 73.3% on stairs, shoved. It was chosen
on these same tests, so they flatter it a little. In Rapier it got through 44 of 50 runs of the five whole courses, 42 of them without touching anything (stairs 18 and 16 of 20).

**Tried: a cost for straying where there is little room.** Wheels stray 28 mm from the plan on average, on stairs as on open floor. `crowding` is a cost for a wheel off its place
where the plan leaves its leg little room (`training/models/*-room.bin`, from `legRoom`). Two runs of 1,500 more iterations from the same checkpoint, alike but for this cost (0.06 or 0),
three checkpoints of each, 1,536 runs shoved in MuJoCo: everything 95.3% with it and 94.8% without; up stairs 78.1 and 84.0%, down 79.2 and 77.1%. No clear gain, so it is off by default.

**The driver now** (`training/policies/basics.json`) is the end of the run without that cost. In MuJoCo, shoved: up 87.3%, down 85.6%, platforms 94.9%, bars 95.6%, everything 96.6%
(again chosen partly on these tests). In Rapier, shoved, with new random shoves:

| | Before | Now (no cost) | With the cost |
|---|---|---|---|
| Five whole courses, 100 runs: got through | 89 | 95 | 98 |
| of them, without touching anything | 84 | 88 | 94 |
| Unseen exercises, 180 runs: got through | 172 | 170 | 171 |
| of them, without touching anything | 159 | 160 | 156 |

The low platform gained most, 13 to 20 of 20. The two new ones are too close to tell apart in Rapier; the one without the cost was better on stairs in MuJoCo. What still goes wrong
is mostly stairs: up, 14 of 20 course runs and 14 of 24 exercise runs were clean. The runs that failed were on the same few flights, such as 135 by 244 mm.

**Most touching on stairs wasn't the strides** (1 January 2027). Naming what was touched, in 36 climbs, shoved: the handrail 10 times, a wall 3, a step 2, and 5 times nothing that was there.

- **The simulated shin was wrong, in Rapier and MuJoCo alike.** Its carriage housing (60 mm wide) and outer tube were fixed to the sliding part, so they went down with the wheel.
  They now stay at the end of the arm (`shinSolids` in `parts.ts`), and in Rapier the middle tube goes half way; MuJoCo leaves that one out. All drives on stairs before this, and all training, had the wrong shape.
- **More room beside handrails and walls:** 45 mm where the stairs are wide enough, and otherwise as much as fits, instead of always 15 mm (`SIDE_WANTED` in `plan.ts`).
- **Tried and dropped: choosing which side of a wheel its fork is on.** Left to chance, a standing wheel's fork is 8 to 14 mm from the next step about half the time. Choosing gives 25 to 30 mm,
  but 26 of 142 swings then turn a wheel more than 100° in the air, and this driver, which never practised that, did much worse. Forks were hardly ever what touched.
- So no new strides were needed for now.

All with the corrected shin, shoved and with realistic sensing for the learned driver, nudged for the rules:

| | Old plans | Room beside rails | Fork side | Both |
|---|---|---|---|---|
| Learned, 57 runs on unseen flights, rigid: got through | 51 | 53 | 40 | 34 |
| of them, without touching anything | 44 | 48 | 36 | 30 |
| Learned, 40 runs up and down the usual stairs, flexing parts: got through | 36 | 36 | | |
| of them, without touching anything | 34 | 35 | | |
| Rules, climbs of nine tread depths, of 162 | 160 | 161 | | 155 |
| Rules, descents, of 162 | 162 | 162 | | 162 |

The gain from room beside rails is small enough to be chance, but touching rails and walls went from 5 runs to none on the unseen flights. Still not always possible: stairs 0.97 m wide
with 104 mm steps, where the raised shin fits neither beside nor under the handrail.

**How steady could the hub be?** (1 January 2027) The upper body wants the hub to go straight at a constant speed. Measured while crossing, unshoved, 12 exercises of each kind
(`research/steady.ts`; medians; "calm" is the share of the time the hub accelerates at under 0.1 m/s², over 0.1 s):

| | Plan: level acceleration, rms and peak, m/s² | Calm | Strays sideways | Driven: level, rms | Driven: up and down, rms |
|---|---|---|---|---|---|
| Pirouette | 0.57, 1.55 | 7% | 132 mm | 0.57 | 0.13 |
| Step through | 0.52, 1.26 | 6% | 105 mm | 0.56 | 0.16 |
| Cross a bar | 0.54, 1.68 | 11% | 117 mm | 0.60 | 0.14 |
| Cross a platform | 0.49, 1.66 | 29% | 171 mm | 0.48 | 0.15 |
| Up stairs | 0.65, 1.91 | 2% | 126 mm | 0.60 | 0.14 |
| Down stairs | 0.45, 1.48 | 7% | 133 mm | 0.43 | 0.13 |

- **The wobble is planned.** The planner sets the wheels' paths first and then moves the hub to balance over them. The driver follows that, and adds only the up and down.
- **It isn't needed.** `research/steady.py` puts the hub first and fits the wheels' paths, the turning and the timing of lifts around it, within balance (with momentum), joint limits, half the motors'
  speeds, rolling without slipping, and each wheel's own tread. At 0.12 m/s, about today's pace on stairs, all 22 obstacles allow a hub that is calm 100% of the time (0.002 to 0.015 m/s² rms):
  floor, bars to 150 mm, platforms to 190 mm, and flights of 1, 2 and 4 risers, 100 to 197 mm high and 229 to 600 mm deep. At 0.2 m/s all 22 still have a motion, and 19 stay calm.
- **What is hard is speed, not height:** at 0.3 m/s the steady motion is lost first on short treads (229 to 280 mm) and pirouettes over bars. Found at 0.3 m/s, calm at least 95% of the time: stepping through the floor and over 50
  and 100 mm bars, the 100 mm platform, one riser, and treads of 305 mm and more. Nothing found isn't proof that nothing exists: a first, coarser search missed motions that a finer one found.
- **Checked** with the planner's collision checks (`research/steady-check.ts`): clean but for 2 to 7 mm at a landing in 3 of 44. On stairs at 0.12 m/s the arms need about half the torque that today's plans do (99% of the time under 2 to 4 N m,
  against 5 to 6), at 0.2 m/s mostly rather more (5 to 8).
- **Today's driver, which never practised them,** in Rapier at 0.12 m/s, three tries each: all through on 14 of 22, with about half the shaking (0.17 to 0.45 m/s² rms, against 0.50 to 0.80). It loses its way on the 190 mm platform and 7 of the 8 flights of four risers,
  at the same moment each time. Why isn't known: it isn't wheels pointing along the line between them. Often a standing wheel has just stopped and turned fast.
- **Not covered:** walls and handrails (the wheels' paths are 0.73 to 0.79 m wide), steps at an angle, the bend in the hub's line where a slope meets the level, and turning, which is smoother than now but not steady.
  Going down wasn't tried; the same motion run backwards has the same accelerations.

**Drawn, not trained on yet:** crossing a bar (160, 2 to 15 cm high) and a platform (120, 4 to 19 cm high), pirouetting or stepping through.

`tests/learned.test.ts` checks that the browser's version sees what the driver saw in training (`training/fixture.py`). 142 tests pass.
