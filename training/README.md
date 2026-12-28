# Training: MuJoCo

The robot in MuJoCo, on the CPU for checking against Rapier and on the GPU (MuJoCo Warp) for training. See
[../docs/training.md](../docs/training.md) for the plan.

## Setting up

This computer's Python lacks `ensurepip`, so the environment is made without pip and pip is fetched into it:

```
python3 -m venv --without-pip training/.venv
curl -sSfL -o /tmp/get-pip.py https://bootstrap.pypa.io/get-pip.py && training/.venv/bin/python /tmp/get-pip.py
training/.venv/bin/pip install mujoco numpy mujoco-warp torch
npm run mjcf             # writes training/models/<course>.xml and robot.json from the design
```

Run `npm run mjcf` again whenever the design or strides change. Tested with MuJoCo 4.2, MuJoCo Warp 4.2, PyTorch 2.16 and an RTX 3090.

## What's here

| File | What it does |
|---|---|
| `../tools/mjcf.ts` | Writes each course and the robot as MJCF, from the same design, parts, masses and inertias as `physics-sim.ts`. Rigid arms; robot parts don't collide with each other |
| `dervish/robot.py` | Loads a model, reads joints as `LegJoints` do, and drives the motors with `physics-sim.ts`'s motor law. `MJ_CONE`, `MJ_SOLREF`, `MJ_FRICTION`, `MJ_IMPRATIO`, `MJ_TIMESTEP` try other contact settings |
| `stand.py` | Stands the robot for 3 s; `--rapier` compares with `research/stand.ts` |
| `drive.py` | One drive in MuJoCo by the rule-based driver, through `research/bridge.ts`. `--shove at,angle,size,turn`; `SENSE` etc. passed on |
| `shoves.py` | The shoved drives of `research/shoves.ts`, same shoves for the same `SEED`, in parallel (`POOL`) |
| `bench.py` | How many robots MuJoCo Warp steps at once on the GPU, and how fast |

Build the Node side first: `npx esbuild research/bridge.ts --bundle --platform=node --format=esm --outfile=node_modules/.cache/bridge.mjs`
(and `research/stand.ts` to `stand.mjs` for `stand.py --rapier`).

## Results so far (28 December 2026)

- **Standing:** MuJoCo and Rapier agree to 0.5 mm in hub height and wheel position, and on each wheel's load (53 to 55 N).
  MuJoCo's default contacts let the standing robot creep sideways by about 1 mm/s; pyramidal friction and stiffer
  contacts (`solref 0.005`) bring that to 0.05 mm/s, so the models use them.
- **Driving, rule-based driver, perfect senses:** unshoved, it arrives up (34.9 s, against 29.4 s in Rapier) and down (34.4 s).
  Over the usual 120 shoved drives (SEED 101 to 104), 71 arrive in MuJoCo against 115 in Rapier. Other contact settings give 31
  to 56: elliptic friction 31, softer contacts (`solref 0.02`) 37, stiffer (`0.0025`) 41, friction 1.0 44, elliptic with
  `impratio 10` 56. The rules lean on the details of Rapier's contacts, one more sign of how brittle they are. A trained driver
  should learn with contact settings varied, and be checked in both simulators.
- **Speed:** on the CPU, one MuJoCo drive runs about five times faster than real time, bridge included; 30 shoved drives take
  about 25 s on 17 cores, against about 6 minutes in Rapier. On the GPU, standing robots on the stairs:

  | Robots | Simulated seconds per second |
  |---|---|
  | 256 | 656 |
  | 1,024 | 2,291 |
  | 4,096 | 4,602 |
  | 8,192 | 5,310 |
  | 16,384 | 5,243 |

  About 100 times Rapier on all 17 cores. Moving robots will be slower. Steps are 1/960 s, as in Rapier; a longer step
  would be faster still, if it holds up.
