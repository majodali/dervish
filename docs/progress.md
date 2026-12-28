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
