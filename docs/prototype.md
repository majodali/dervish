# Towards a physical prototype

First thoughts, from the simulation. Nothing here has been built or tested on hardware. Prices and motor figures are
from sellers' pages and should be checked against datasheets before buying.

## The robot

| | |
|---|---|
| Hub | 190 mm across, 100 mm high, 6 kg with batteries and computer (a guess) |
| Arms | 222 mm + 245 mm, level; mounts 50 mm from the centre |
| Shins | 556 mm of travel as tuned; build at least 616 mm |
| Wheels | 120 mm across, 30 mm wide |
| Joint limits | hip ±90°, though the motion is tuned to stay within ±80° |
| Each leg | 3.5 kg (a guess), so 16.5 kg in all |
| Motors | 15: hip, elbow, shin, steering and wheel on each leg |

Spare joint travel matters. When a motion used a joint's full range, the joint hit its stop during balancing and kicked
the robot over.

## Design goals

General purpose, resilient and flexible. So:

- **Five motors on each leg.** A leg with one level joint instead of a hip and an elbow may be able to climb (a rough check from
  above found ways), but each wheel's place would then depend on how the body moves, leaving less room to recover or adapt.
- **The hub stays level.** It rises steadily, without bobbing. That sets the shin's travel: about 2.8 times the rise of a step.
- **Each motor is chosen for its own joint**, by what it needs to recover from a shove as well as to climb.

## What each motor must do

Simulated climb up and down the usual stairs (7¾" by 10"), 30 s each way, nothing disturbing it. RMS is what heats a
motor; peak is what it must reach for a moment.

| Motor | RMS | 95% of the time under | Peak | Top speed |
|---|---|---|---|---|
| Hip | 2.0 N·m | 4.6 N·m | 9.8 N·m | 3.2 rad/s |
| Elbow | 1.9 N·m | 3.8 N·m | 9.4 N·m | 2.8 rad/s |
| Shin | 52 N | 87 N | 151 N | 0.73 m/s |
| Steering | 0.3 N·m | 0.5 N·m | 2 N·m (its limit) | 15 rad/s |
| Wheel | 0.7 N·m | 1.5 N·m | 4 N·m (its limit) | not measured; limited to 33 rad/s |

Hips, elbows, shins and steering together deliver about 16 W on average and 52 W at most. Wheels, motor losses and
electronics come on top. Arms need little because they are level: the weight goes straight down the shins.

## A motor for each joint

First candidates. The needs are for an undisturbed climb; see below for shoved drives. Torques are rated / peak, from
sellers' pages that don't always agree, so check datasheets first.

| Joint | What matters most | Candidate | Gives | Needs (RMS / peak) |
|---|---|---|---|---|
| Hip | Peak torque. Its weight sits at the hub, where it does least harm | RobStride 02, direct | 6 / 17 N·m | 2.0 / 9.8 N·m |
| Elbow | Low weight out on the arm | RobStride 05 with a 2:1 belt, placed near the hip | 3.2 / 11 N·m | 1.9 / 9.4 N·m |
| Shin | Speed and steady force together | CubeMars AK60-6 on a 20 mm radius pulley | 150 / 450 N | 52 / 151 N |
| Steering | Low weight, quick response, wires through the middle | Not found yet | | 0.3 / 2 N·m |
| Wheel | Quick response, for balancing | RobStride 05, direct | 1.6 / 5.5 N·m | 0.7 / 4 N·m |

- **RobStride 02:** 17 N·m peak, 6 or 7 N·m rated, 405 to 490 g depending on the page
  ([guide](https://openelab.io/blogs/learn/robstride02-qdd-17n-m-joint-motor-module-complete-technical-guide),
  [comparison](https://openelab.io/blogs/learn/robstride-02-vs-robstride-04-17nm-or-120nm-qdd-actuator-for-humanoid-robots)).
- **RobStride 05:** 5.5 N·m peak, 1.6 N·m rated, 191 g, about 480 rpm with no load, roughly $110 to $155
  ([AIFitLab](https://aifitlab.com/collections/robstride-motor/products/robstride-05-motor),
  [Seeed](https://www.seeedstudio.com/Robostride-05-Actuator-p-6666.html),
  [RoboticsCenter](https://www.roboticscenter.ai/store/product/robstride-05/)).
- **CubeMars AK60-6:** 9 N·m peak, 3 N·m rated, 380 g, 640 rpm at 48 V with no load, about $299
  ([CubeMars](https://www.cubemars.com/categorys/ak-series-robotic-actuator)).

The shin needs about 350 rpm on that pulley. A RobStride 05 might do instead on a 25 mm radius pulley (64 / 220 N), but with
little to spare in steady force, and no room to lift faster than now. Small hub-motor wheels such as the
[DDSM115](https://www.waveshare.com/wiki/DDSM115) (2 N·m stall) are cheap but too weak for balancing. The one hollow
steering motor found, the [RMD H-70-15](https://www.robotshop.com/products/myactuator-rmd-h-70-15-200-c-bldc-actuator-hollow-direct-drive-can)
(2 N·m peak), weighs 470 g, which is a lot to carry at the end of a leg.

### Do stronger motors help?

Hardly. The same 30 shoved drives, up and down, with one joint changed at a time:

| Change | Arrived |
|---|---|
| None | 19 |
| All motors twice as strong | 21 |
| Wheels twice as strong | 20 |
| Hips 1.5 times as strong | 19 |
| Steering twice as strong | 19 |
| Steering half as strong (1 N·m) | 20 |
| Shins limited to 200 N | 20 |
| Hips limited to 8 N·m | 20 |
| Elbows limited to 6.7 N·m | 17 |
| Elbows 1.5 times as strong | 14 |
| Wheels half as strong (2 N·m) | 15 |

These were scored before a flaw in the balancer was fixed (see `status.md`). Luck alone moves them by four or five, so only
large differences mean anything, and none of these is large. What fails is the way the robot is driven, not its strength. So
steering and shins can have small, light motors. Keep the wheels at 4 N·m.

### How hard the motors work when shoved

For the best stride of each kind (`now3` and `light4`), in the shoved drives that arrived, up and down. The lighter robot has 1.0 kg less on each leg,
moved to the hub:

| Joint | RMS, today → lighter | 99% of the time under | What it means |
|---|---|---|---|
| Hip | 2.3 → 1.9 N·m | 6.7 → 5.7 N·m | An AK60-6 (3 / 9 N·m, 380 g) may do, without a belt |
| Elbow | 2.0 → 2.9 N·m | 6.6 → 8.2 N·m | Keep the RobStride 05 with its belt (3.2 / 11 N·m), which has little steady force to spare |
| Shin | 52 → 58 N | 117 → 122 N | The AK60-6 has plenty to spare |
| Steering | 0.3 → 0.3 N·m | 1.2 → 1.5 N·m | It still reaches its 2 N·m limit now and then, so don't go below that yet, despite the table above |
| Wheel | 0.7 → 0.7 N·m | 2.2 → 2.1 N·m | Keep 4 N·m |

- For a moment, hips, elbows, steering and wheels all reach the limits the simulation gives them (12, 10, 2 and 4 N·m), so an AK60-6
  at the hip should be tried in the simulation first.
- The elbow works harder with lighter legs, most likely because of the heavier hub and a different stride. That rules out the CubeMars
  AK45-10 (2.5 / 7 N·m, 260 g; [CubeMars](https://www.cubemars.com/category-155-AK+Series.html)) considered earlier.

## Moving motors inwards

The shin is quick only while its wheel is in the air, when it carries almost nothing. In the planned climb:

| Shin | Fastest | Most force |
|---|---|---|
| Wheel in the air | 0.75 m/s | 22 N |
| Wheel on the ground | 0.11 m/s | 125 N |

So speed and force are never needed together, which suits a light motor. The same climb, planned again with 0.5 kg taken
off the end of each arm (the shin's motor), 0.5 kg off the part that is lifted (steering and wheel), or both. The weight is
moved to the hub:

| | Time on the stairs | Hip peak | Elbow peak |
|---|---|---|---|
| As now | 20.2 s | 9.8 N·m | 5.4 N·m |
| Shin motor moved | 19.1 s | 7.5 N·m | 4.5 N·m |
| Lifted part lighter | 19.1 s | 7.6 N·m | 4.6 N·m |
| Both | 18.8 s | 5.6 N·m | 4.1 N·m |
| Shin 1.5 times as fast, weight as now | 16.7 s | 14.6 N·m | 7.7 N·m |
| Both, and shin 1.5 times as fast | 15.9 s | 7.2 N·m | 5.5 N·m |

Lighter legs make the robot only a little harder to knock over: with the best stride for each, 117 of 120 shoved drives arrive,
against 116 now (see `status.md`). Their strides load the elbow more than this plan does.

Less weight gives a little speed by itself. Mostly it makes a faster shin affordable, with gentler loads on hip and elbow. These
are plans, without balancing, and the weights are guesses.

How it could be built (ideas only; nothing is chosen yet):

- **Steering:** turn the whole shin instead of only the wheel, from a motor at the top of the shin or further in. The shin then
  slides through a splined pulley. The wheel motor's wires still have to turn with it.
- **Shin:** a motor at the elbow or the hub, linked to the shin by a belt, cable, shaft or screw around the arm's joints.
- A link around the joints couples them: moving the arm also moves the shin or turns the wheel. Software can correct that.
- Long belts and cables stretch, and shafts and gears have play, while balancing needs a stiff shin: at least 200 N/mm and at most
  0.5 mm of play from motor to wheel, by the simulation (see `status.md`). Steering is far more forgiving. Measure both on the
  single-leg rig.

## The hard parts

1. **The shin.** It must travel about 0.6 m quickly, carry the weight, and be stiff: the simulation assumes it gives
   1 mm for every 60 N. I found nothing to buy that does this.
   - *Telescoping, three tubes:* compact, but more parts, play and flex.
   - *Single rod sliding through the arm:* simplest and stiffest, but it sticks up about half a metre above the hub when
     raised, which gets in the way of an upper body later. It climbed about as fast.

   For a first prototype, use the single rod.
2. **Balancing on two wheels**, for over half of every step. Wheel motors need to respond within about 25 ms.
3. **Losing power.** The shins would drop. They need a brake, or enough friction to lower it gently.
4. **Wires.** Steering turns without limit, so the wheel motor needs a slip ring, or steering has to unwind.
5. **Knowing where it is.** The simulated robot knows its exact position on the stairs. A real one needs cameras or depth
   sensors for that, besides joint angles, a tilt sensor and a way to feel when a wheel is down.

For the parts, materials and drawings proposed so far, see [engineering.md](engineering.md).

## Order of building

1. **One leg on a frame.** Measure the shin's stiffness, friction and speed, and how quickly each motor responds. Put
   the measurements into the simulation and see whether it still climbs.
2. **Three legs on the floor**, hanging from a safety line: roll, turn, then balance on two wheels.
3. **One low step**, 50 mm, then higher, still on the line.
4. **Three or four steps** in the workshop, then real stairs.

Step 1 costs one leg's parts and settles the biggest unknowns, so it can start before any driver works reliably.
