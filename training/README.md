# Training: MuJoCo

The robot in MuJoCo, on the CPU for checking against Rapier and on the GPU (MuJoCo Warp) for training. See
[../docs/training.md](../docs/training.md) for the plan.

## Setting up

This computer's Python lacks `ensurepip`, so the environment is made without pip and pip is fetched into it:

```
python3 -m venv --without-pip training/.venv
curl -sSfL -o /tmp/get-pip.py https://bootstrap.pypa.io/get-pip.py && training/.venv/bin/python /tmp/get-pip.py
training/.venv/bin/pip install mujoco numpy mujoco-warp torch rsl-rl-lib
npm run mjcf             # writes training/models/<course>.xml, balance.xml and robot.json from the design
```

Run `npm run mjcf` again whenever the design or strides change. Tested with MuJoCo 4.2, MuJoCo Warp 4.2, PyTorch 2.16, rsl-rl 6.1 and an RTX 3090.

## What's here

| File | What it does |
|---|---|
| `../tools/mjcf.ts` | Writes each course and the robot as MJCF, from the same design, parts, masses and inertias as `physics-sim.ts`, and `balance.xml`: the robot on a bare floor in the pose it learns to balance in. Rigid arms; robot parts don't collide with each other |
| `dervish/robot.py` | Loads a model, reads joints as `LegJoints` do, and drives the motors with `physics-sim.ts`'s motor law. `MJ_CONE`, `MJ_SOLREF`, `MJ_FRICTION`, `MJ_IMPRATIO`, `MJ_TIMESTEP` try other contact settings |
| `dervish/balance.py` | Step 4's task on the GPU: thousands of robots balancing on two wheels, each with its own friction, contact stiffness, hub mass, motor strength, sensing errors and delay, shoved now and then. In rsl-rl's form |
| `balance.py` | `train` trains it with PPO (logs and checkpoints in `runs/`, not kept) and writes `policies/balance.json`; `test` tries a policy on 2,048 robots |
| `policies/balance.json` | The trained balancer: a small network (54 in, two layers of 128, 18 out), run in the browser and in Rapier by `src/core/learned.ts` |
| `stand.py` | Stands the robot for 3 s; `--rapier` compares with `research/stand.ts` |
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

Not yet: the flexible arms and shin (MuJoCo's model is rigid), and anything but standing still.
