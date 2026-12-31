# Training: MuJoCo

The robot in MuJoCo, on the CPU for checking against Rapier and on the GPU (MuJoCo Warp) for training. See
[../docs/training.md](../docs/training.md) for the plan.

## Setting up

This computer's Python lacks `ensurepip`, so the environment is made without pip and pip is fetched into it:

```
python3 -m venv --without-pip training/.venv
curl -sSfL -o /tmp/get-pip.py https://bootstrap.pypa.io/get-pip.py && training/.venv/bin/python /tmp/get-pip.py
training/.venv/bin/pip install mujoco numpy mujoco-warp torch rsl-rl-lib
npm run mjcf             # writes training/models/<course>.xml, balance.xml, their -flex versions and robot.json from the design
```

Run `npm run mjcf` again whenever the design or strides change. Tested with MuJoCo 4.2, MuJoCo Warp 4.2, PyTorch 2.16, rsl-rl 6.1 and an RTX 3090.

## What's here

| File | What it does |
|---|---|
| `../tools/mjcf.ts` | Writes each course and the robot as MJCF, from the same design, parts, masses and inertias as `physics-sim.ts`, and `balance.xml`: the robot on a bare floor in the pose it learns to balance in. Robot parts don't collide with each other. The `-flex` versions hang each carriage on three unsprung joints (drop, and the shin's tilt about x and y), as `physics-sim.ts` does |
| `dervish/flex.py` | Holds those joints as stiffly as the arms, bearings, shin and guide would, by beam theory, for the pose at that moment: `physics-sim.ts`'s `compliance` and `flexes`, for thousands of robots at once. Same stiffness to every figure; the drafted parts' sizes come in `robot.json` |
| `dervish/robot.py` | Loads a model, reads joints as `LegJoints` do, and drives the motors with `physics-sim.ts`'s motor law. `MJ_CONE`, `MJ_SOLREF`, `MJ_FRICTION`, `MJ_IMPRATIO`, `MJ_CONDIM`, `MJ_TORSION`, `MJ_TIMESTEP` try other contact settings. With a `-flex` model, it holds the flexing joints too |
| `dervish/balance.py` | Step 4's task on the GPU: thousands of robots balancing on two wheels, each with its own friction, contact stiffness, hub mass, motor strength, sensing errors and delay, and (unless `flex=False`) stiffness and play, shoved now and then. In rsl-rl's form |
| `balance.py` | `train` trains it with PPO (logs and checkpoints in `runs/`, not kept) and writes `policies/balance.json`; `test` tries a policy on 2,048 robots, `--sweep` on stiffer and softer parts and more play; `--rigid` for the rigid model |
| `dervish/pirouette.py` | Step 6's task: following the plan for "Pirouette on the floor" (`src/core/reference.ts`, written to `models/pirouette.json` by `mjcf.ts`), the plan's speeds and efforts plus the policy's corrections, each robot starting somewhere along it |
| `pirouette.py` | `train` and `test` for it, as `balance.py`; writes `policies/pirouette.json`. With `--yard`, the same on every lane of the yard (`models/yard.xml`, references in `models/yard.json`), each robot in a lane drawn at random (`--weights` to draw some more often, `--lanes` for only some, `--wide` for the larger network, `--kl` for smaller updates); writes `policies/general.json` (`policies/yard.json` with `--blind`, without the ground's heights), and `test` gives each lane's score |
| `why_fell.py` | When and why robots fall in one lane of the yard, by the test that ended each run: `why_fell.py <lane> [policy]` |
| `widen.py` | Gives a checkpoint one more input, weighted zero, so training can carry on after an observation is added |
| `export.py` | Writes a checkpoint's actor as a policy file, to try a run that is still going |
| `policies/general.json` | Step 8's follower (96 in, the 69 below plus 27 ground heights; 256-256-128; 18 out), trained from scratch on all 80 lanes of the yard. The drive page uses it on any course that steps, except where `yard.json` knows the lane |
| `policies/yard.json` | Step 7's follower (69 in, two layers of 128, 18 out), run by `LearnedFollower` in `src/core/learned.ts`: the floor pirouette and the yard's eight hand-made lanes |
| `results/general.txt` | Each lane's score for `general.json` |
| `policies/pirouette.json` | Step 6's follower, 68 in: from before the heading error was added, so today's `LearnedFollower` can't run it (it did at commit 8182fe1) |
| `policies/balance.json` | The trained balancer: a small network (54 in, two layers of 128, 18 out), run in the browser and in Rapier by `src/core/learned.ts` |
| `stand.py` | Stands the robot for 3 s; `--rapier` compares with `research/stand.ts`; `--flex` with the drafted parts giving, in both |
| `drive.py` | One drive in MuJoCo by the rule-based driver, through `research/bridge.ts`. `--shove at,angle,size,turn`; `SENSE` etc. passed on |
| `shoves.py` | The shoved drives of `research/shoves.ts`, same shoves for the same `SEED`, in parallel (`POOL`) |
| `bench.py` | How many robots MuJoCo Warp steps at once on the GPU, and how fast |

Build the Node side first: `npx esbuild research/bridge.ts --bundle --platform=node --format=esm --outfile=node_modules/.cache/bridge.mjs`
(and `research/stand.ts` to `stand.mjs` for `stand.py --rapier`).

## Results so far (28 December 2026)

Corrected the same day: the motors' push against speed was first applied once a step, which made the arms shake at full
strength. The hub turns so easily (6 kg within 95 mm) that three arms pushing on it overshoot at 960 steps a second. That
part is now done by MuJoCo's actuators, which it integrates implicitly; the motor law is unchanged. The figures below are
from after the fix; the shaking had cost the rules a third of their shoved drives.

- **Standing:** MuJoCo and Rapier agree to 0.15 mm in hub height and wheel position, and on each wheel's load (54 N).
  MuJoCo's default contacts let the standing robot creep sideways by about 1 mm/s; pyramidal friction and stiffer
  contacts (`solref 0.005`) bring that to 0.05 mm/s, so the models use them.
- **Driving, rule-based driver, perfect senses:** unshoved, it arrives up in 29.6 s (29.4 s in Rapier) and down in 30.0 s.
  Over the usual 120 shoved drives (SEED 101 to 104), 104 arrive in MuJoCo against 115 in Rapier. Other contact settings:
  stiffer contacts (`solref 0.0025`) 105, friction 1.0 109, elliptic friction 100, elliptic with `impratio 10` 40, and
  softer contacts (`solref 0.02`) only 21. The rules suit stiff contacts; a trained driver should learn with contact
  settings varied, and be checked in both simulators.
- **Speed:** on the CPU, one MuJoCo drive runs about five times faster than real time, bridge included; 30 shoved drives take
  about 25 s on 17 cores, against about 6 minutes in Rapier. On the GPU, standing robots on the stairs:

  | Robots | Simulated seconds per second |
  |---|---|
  | 256 | 760 |
  | 1,024 | 2,633 |
  | 4,096 | 5,689 |
  | 8,192 | 6,636 |
  | 16,384 | 6,322 |

  About 100 times Rapier on all 17 cores. Moving robots will be slower. Steps are 1/960 s, as in Rapier; a longer step
  would be faster still, if it holds up.

## Step 4: balancing on two wheels (28 December 2026)

The robot starts in the pose the first climb balances in, wheel A lifted 280 mm, on a bare floor, and must stay up for 10 s,
near where it started, while it is shoved (up to 0.15 m/s and 0.5 rad/s, every 1.5 to 4 s). Without help it falls in about
1.2 s. Each robot differs: friction 0.6 to 1.0, contact stiffness (`solref` 3 to 10 ms), hub mass ±15%, motor strength 80 to
100%, and sensing anywhere from perfect to half again as bad as `REALISTIC`, a control step or two late. Lifting the
wheel onto the floor, or any part but a tyre touching it, counts as a fall.

- **Sees** what a real robot would (as `sensing.ts`): lean, tipping rate, speed and turning, carried forward from late readings,
  with lean error, gyro noise and offset; the last two of those; joint angles off the pose, with encoder noise; which wheels
  touch, by shin force; and its last actions. The critic also sees the truth and the robot's lot.
- **Does:** how fast the hub should move (ahead, to the left, turning), and for each leg how fast to roll, steer and slide,
  plus a little for the arms. The arms of a standing leg are given what keeps them with their wheel as it rolls and the hub
  moves (`follow()` in `learned.ts`), as the rule-based driver works them out from the leg's geometry. Asked for arm speeds
  directly, the policy had the arms and wheels fight, with the arm motors at full strength most of the time.
- **Rewarded** for staying up and level, near home, in the pose; **penalised** for effort, for motors at 90% of their strength
  or more, for jerky actions, and for tipping, moving and falling. The lifted leg must stay close to its pose: free to swing,
  it was used as a counterweight.
- **Trained** with PPO (rsl-rl) on 4,096 robots, 1,500 iterations: about 14 simulated days in 20 minutes.

Results, each robot's first 10 s:

| Test | MuJoCo, 2,048 robots | Rapier, which it never trained in |
|---|---|---|
| Realistic sensing, shoves up to 0.15 m/s | 99.9% stay up | 50 of 50 |
| Perfect sensing, same shoves | 100% | 50 of 50 |
| Realistic sensing, no shoves | 100% | 30 of 30 |
| Realistic sensing, shoves up to 0.25 m/s | | 34 of 50 |

It stays within about 40 mm of home (median; worst 80 mm in Rapier) and within 0.3° of level. Arm motors are at 95% of
their strength 0% of the time in MuJoCo and 2% in Rapier, where the arms work harder (rms 13 to 25% of strength, against 3 to
7% in MuJoCo; the rules use about 19% climbing).

Try it: on the drive page, tick **Learned: balance on two wheels** (it plays in Rapier, with `REALISTIC` sensing; Push
shoves it). In Node: `research/balance.ts` (see `../research/README.md`).

Not yet: the flexible arms and shin (step 5, below), and anything but standing still.

## Step 5: balancing on arms and shin that bend (28 December 2026)

**The model.** As in Rapier, the give of the arms, their bearings, the shin and its guide is lumped at the carriage. The
carriage can drop, and the shin can tilt about two level axes. In MuJoCo these are three joints per leg with no springs of
their own. `dervish/flex.py` pulls them back with Rapier's 3 by 3 stiffness for the arms' pose at that moment, worked out
again every control step. MuJoCo needs no tiny bodies between the joints, and no shorter steps: the fastest ringing is
about 60 Hz, well within 960 steps a second. Training runs as fast as on the rigid model.

**Checked against Rapier, with the drafted parts:**
- The stiffness matrices agree to every figure.
- Standing, the hub sags 0.42 mm in MuJoCo and 0.36 mm in Rapier, and the axles agree to 0.4 mm.
- Knocked down and sideways, both peak at 0.86 to 0.88 mm and ring at about 14 Hz, with the same decay. Sideways, MuJoCo
  settles a little more slowly, leaving 0.1 mm.

**Training.** The same task as step 4, now on bending parts, with stiffness and play varied per robot:
- Each robot is 0.3 to 3 times as stiff as the drafted parts, with up to 0.5° of play in the arm bearings and the guide.
- Training started from step 4's policy: 1,500 iterations (18 minutes), then 1,500 more with a new penalty (24 minutes).
- That penalty is on the arms' effort. Without it, the policy learned to let the standing legs push against each other
  through the floor, which soft arms make cheap. In MuJoCo it passed every test, but in Rapier, where contacts grip harder,
  its arms ran flat out 32% of the time on rigid arms and 8% on the drafted parts. With the penalty: 4% and 0%.

**Before retraining**, step 4's policy already coped with the drafted parts, though not with softer ones:
- In MuJoCo, 100% of robots stayed up on the drafted parts, 79% at half their stiffness, and 66% at a quarter.
- In Rapier, 50 of 50 stayed up on both. The rule-based driver arrives in only 54 to 68 of 120 drives on the drafted parts.

**Results** (realistic sensing, shoves up to 0.15 m/s unless stated):

| Test | MuJoCo | Rapier, 50 runs |
|---|---|---|
| Drafted parts | 100% of 2,048 stay up, 40 mm from home (median; worst 105 mm) | 50 stay up, 40 mm (worst 66 mm); arms at 95% of strength 0% of the time |
| Drafted parts, perfect sensing / no shoves | 100% / 100% | |
| Half as stiff | 100% of 1,024 | 50; 0% |
| Stiffness 0.15, 0.25, 0.35 and 2 times the drafted parts | 100% of 1,024 each | |
| Play of 0.1, 0.25, 0.5 and 1° in bearings and guide | 100% of 1,024 each | 50 at 0.5°; 0% |
| Rigid | 100% of 2,048 | 50; 3.9% |
| Drafted parts, shoves up to 0.25 m/s | | 50; 2.5% |
| Rigid, shoves up to 0.25 m/s | | 50 (step 4's policy: 34); 16% |

Arm effort averages 4% of strength in MuJoCo, and 5 to 17% in Rapier, depending on stiffness.

**What it says about stiffness and play.** Standing on two wheels, a trained driver needs much less stiffness than the rules:
none of the stiffnesses tried, down to 0.15 times the drafted parts, made it fall. Nor did up to 1° of play. Balancing on the
spot is the easy case, though. The limits that matter will come from the pirouette and the stairs, and the sweep in
`balance.py test --sweep` is ready to measure them.

`policies/balance.json` is now this policy; step 4's figures above are for the one before it.

Not in the model yet: the springs and play of the shin's and steering's drives (`links` in `physics-sim.ts`), and sideways
bending of the arms, which Rapier leaves out too.

Try it: on the drive page, tick **Learned: balance on two wheels** and **Arms and shin bend (drafted parts)**. The second
box works for the rules too. In Node: `FLEX=draft npm run research -- balance`, with `STIFF` and `PLAY` (degrees) to vary them.

## Step 6: the pirouette on the floor (28 December 2026)

**The task.** On "Pirouette on the floor", the planner steps over a mat 1 mm thick, so each leg in turn lifts, swings
round and comes down again: 11 s of the plan, from just before the first wheel lifts to just after the last lands, about
4.5 s of it on two wheels. The planner's choreography is followed at its own timing.

**The reference** (`src/core/reference.ts`) is the plan, 120 times a second:
- where the hub and every joint should be, and which wheels are down;
- the speeds that carry each joint to the next frame, and each standing wheel's rim speed;
- the efforts the plan says each motor needs.

This is what the rule-based driver works out as it goes, minus its corrections; the policy supplies its own. The same code
feeds training and the browser.

**What the policy sees and does:**
- **Sees** what the balancer saw, but with joints measured against the plan's. It also gets which wheels the plan has
  down now and a quarter and half a second on, how the plan has the hub moving, and how far the hub seems to be from its
  place. That last figure carries a drifting odometry error.
- **Does** the same as the balancer, its corrections added to the plan's speeds. The arms of whichever legs the plan has
  standing follow their wheels.

**Rewards and penalties:**
- **Rewarded** for staying up and level, near where the plan has the hub (within about 50 mm) and on its heading, and in the
  plan's pose.
- **Penalised** for the hub accelerating other than as planned (a smooth hub path), for loads that change suddenly, and for
  effort, strain, jerky actions and falling.

**Ending a run.** A run ends as a fall if:
- it tips past about 29°;
- a wheel the plan has more than 30 mm up touches the floor;
- any other part touches;
- the hub gets 250 mm from its place, or 0.5 rad off heading.

**Training.** Each robot starts at some moment of the plan, in the plan's state there, with everything varied as in step 5.
It learned from scratch: 3,000 iterations, 50 minutes. The course model holds the whole house, which halves the speed.
With no corrections, the plan alone falls over in the first stretch on two wheels.

**Results** (each robot from the start of the stretch to its end; realistic sensing and shoves up to 0.15 m/s unless stated):

| Test | MuJoCo | Rapier, 30 runs, learned | Rapier, 30 runs, rules |
|---|---|---|---|
| Drafted parts | 100% of 2,048; 36 mm from the plan (median; worst 135 mm) | 30 through, 25 mm (worst 71 mm), 11.0 s | 23 through, 85 mm (worst 445 mm), 14.1 s, tuned for bending parts |
| Drafted parts, perfect sensing | 100% | 30 | 30, 12.3 s tuned; 0 with its default settings |
| Rigid | 100% | 30; arms at 95% of strength 2.1% of the time | 25 (realistic), 30 (perfect) |
| Drafted parts, shoves up to 0.25 m/s | | 28 | 28 (perfect sensing, tuned), 13.2 s |
| Drafted parts, no shoves | 100%; 30 mm (worst 74 mm) | 10 of 10, 17 mm (worst 23 mm) | |
| 0.25 to 2 times the drafted stiffness | 99.9 to 100% | | |
| Play of 0.25 / 0.5 / 1° | 99.9% / 99.9% / 94.8% | | |

The learned driver keeps to the plan's timing exactly, so it takes 11.0 s however it is shoved. The rules slow down to
recover. Its arms are at 95% of strength 0 to 0.3% of the time on the drafted parts, with rms effort 13 to 20%.

**Stiffness and play.** Stepping, it stays reliable from a quarter of the drafted stiffness to twice it. It is the first
task to show a limit on play: 0.5° is fine, but 1° in the arm bearings and the guide drops it to 95%.

Try it: on the drive page, tick **Learned: pirouette (its own course)**, which switches to that course, and **Arms and shin
bend (drafted parts)** if wanted. In Node: `npm run research -- pirouette` (see `../research/README.md`).

## Step 7: stepping through (29 December 2026)

**The yard.** One model holds several lanes 4 m apart, each with one obstacle (`src/core/yard.ts`). Each robot starts in a lane
drawn at random, at some moment of that lane's plan, and never meets the others. `tools/mjcf.ts` writes the model and every
lane's reference. The planner works out each lane on its own course and then moves it into place, because the planner's floor,
like Rapier's, is only 6 m wide. There are eight hand-made lanes:
- the floor pirouette;
- up onto and off platforms of 50, 100, 150 and 197 mm, and of 150 mm turned 20°;
- a 100 mm bar;
- a 40 mm sill.

Stepping-through lanes run from a second before the first wheel lifts to a second after the last lands. Then come 24 lanes with
random obstacles, kept only if the planner can step through them cleanly.

**What changed in the task:**
- It runs on any set of lanes, each with its own reference and timeout.
- A non-finite reward counts as a fall.
- The driver now also sees how far it seems to be turned from the plan's heading. The sensed heading is off by about
  0.02 rad at realistic sensing.

**Training.** From step 6's driver:
- 3,000 iterations on the eight lanes;
- 6,000 more once the turning version was chosen;
- 3,000 more, with the angled platform drawn four times as often.

That took about 3½ hours. The angled platform had been at 37%.

**Results** (realistic sensing, shoves up to 0.15 m/s, drafted bending parts; full tables in `docs/progress.md`):
- MuJoCo: 96.8% of 2,048 (98.3% with perfect sensing, 99.6% unshoved), every lane at 93% or more.
- Rapier, 30 runs per lane: 27 to 30 through, against 3 to 30 for the rules with the same sensing and 28 to 30 for the rules
  with perfect senses.
- Stiffness from 0.25 to 2 times the drafted parts: 96.1 to 96.9%. Play of 0.5° / 1°: 93.4% / 68.8%.

**Not yet: obstacles it never trained on.** On courses from `courses.ts`, it gets 0, 30 and 3 of 30, where the rules get 21, 28 and
28. On the 24 random lanes, it gets 42.5%. Training on all 32 lanes broke the lanes it knew, even after the heading input was
added (`widen.py` carried the checkpoint over). Generalising waits for step 8, with training from scratch on varied courses.
The drive page offers the learned driver only on courses it knows.

Try it: on the drive page, tick **Step through single obstacles**, choose a **Training yard** course, then tick **Learned:
follow the plan**. In Node: `LANE=<n> npm run research -- pirouette`, or `COURSE=<name>` for one it never saw.

## Step 8: stairs and varied courses (30 December 2026)

**The yard** (`src/core/yard.ts`) has 80 lanes in 56 places 6 m apart:
- the 8 hand-made lanes;
- 24 random obstacles;
- 24 random flights of stairs (rise 100 to 200 mm, tread 229 to 330 mm, 2 to 5 risers, walls or not), each climbed up in one
  lane and down in another, along paths 0.3 m apart.

A random lane is kept only if every pose of its plan is clean. `mjcf.ts` also writes `models/yard-heights.bin`, a 2 cm
height map of each place.

**Sensing the ground.** The driver senses the ground's height at 9 spots around each wheel (3 by 3, 80 mm apart, in the body's
frame), from the wheel's bottom, clipped to ±0.3 m, read from the height map. Each run has its own offset (σ 5 mm at realistic
sensing) and each reading its own noise (3 mm). `LearnedFollower` reads them from the course when its policy takes them.

**Training**, from scratch, with `--wide`:
- 10,000 iterations at the usual settings;
- 8,000 with turned platforms and descents drawn twice as often, which stalled at about 69%;
- 10,000 with `--envs 8192 --kl 0.004`, which took it to 85%.

About 14 hours in all.

**Results** (realistic sensing, shoves, bending parts; details in `docs/progress.md`):
- MuJoCo: 84.8% of 2,048, made up of hand-made lanes 84.5%, random obstacles 75.7%, up stairs 91.5% and down stairs 85.5%.
- Rapier, 20 runs each: up the stairs 15 (rules 11), down 5 (rules 15). On courses it never saw: the low platform 13 (rules
  17), the door sill 3 (17), the angled bar 17 (18).

It generalises, where step 7's driver didn't (0, 30 and 3 of 30 on those three), but it isn't reliable yet. Going down
stairs and over the sill, it does far better in MuJoCo than in Rapier. Step 7's driver stays in use on its own lanes.

Try it: on the drive page, choose "Up the stairs" or any other course that steps, and tick **Learned: follow the plan**. In
Node: `COURSE=<name> POLICY=training/policies/general.json npm run research -- pirouette`.

These results are too generous: the lanes ended while the robot was still rolling. See step 9 in `docs/progress.md`.

## Step 9: basic exercises (31 December 2026, in progress)

    npm run mjcf && npm run basics          # models/basics.* and basics-test.*, about 5 minutes
    training/.venv/bin/python training/basics.py train --upto place
    training/.venv/bin/python training/basics.py test training/policies/basics.json --upto place

`--upto` names the last stage to include. For the next stage, carry on with `--resume <run>/final.pt --explore 0.3`. A run writes
`policies/basics.json`, or `--out`. In Rapier: `STAGES=lift,place FLEX=draft npm run research -- basics`.

After changing what the follower sees, change `src/core/learned.ts` to match and run `training/fixture.py`; the tests compare them.
