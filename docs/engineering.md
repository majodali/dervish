# Engineering design: first draft

For discussion, not for manufacture. The [drawings](drawings/) and [renderings](renderings/) go with it. The robot's
dimensions come from the simulation (`src/core/strides.json`), so `npm run drawings` redraws the sheets when they change.
The parts named are proposals, chosen to be easy to get and to test. Motor figures are from sellers' pages, as in
[prototype.md](prototype.md).

| Sheet | Shows |
|---|---|
| [1 General arrangement](drawings/1-general-arrangement.svg) | Plan and elevations of the whole robot, standing, at 1:10 |
| [2 Leg assembly](drawings/2-leg-assembly.svg) | One leg with the hub in section, parts list and masses |
| [3 Shin, carriage and wheel](drawings/3-shin-and-carriage.svg) | The shin's guide and drive, steering, fork and wheel, at 1:2 |
| [4 Single-leg test rig](drawings/4-shin-test-rig.svg) | A frame that carries one shin assembly under a weighted sled, and the tests to run on it |

## What the robot is made of

Each leg has three parts that move separately. Its weight sits in three places, by the simulation:

| Where | What | Simulated | Estimate from the parts list |
|---|---|---|---|
| Hub | frame, battery, computer, 3 hip motors and their bearings | 6.0 kg | hip motors and bearings 1.5 kg; the rest is open |
| Arms, each leg | inner arm, elbow (motor and joint), outer arm | 1.4 kg | 0.83 kg |
| End of the arm | carriage with the shin's guide and motor | 0.8 kg | 0.75 kg |
| Lifted part | shin, steering motor, fork, wheel and its motor | 1.3 kg | 1.45 kg |
| Wiring, screws | | | 0.25 kg |
| One leg in all | | 3.5 kg | 3.3 kg |

### The lifted part, with and without the steering motor

| | Simulated | Estimate |
|---|---|---|
| With the steering motor at the wheel | 1.3 kg | 1.45 kg: shin 0.5, top stop 0.08, steering motor 0.4, fork 0.12, wheel with its motor 0.35 |
| With it moved off | 0.9 kg | 1.05 kg |
| Lighter by | 0.4 kg, 31% | 0.4 kg, 28% |

The 0.4 kg is a guess: no steering motor is chosen yet. The one hollow motor found, the RMD H-70-15, weighs 0.47 kg. A small
gimbal motor with a 10:1 gearbox might come in at 0.2 kg.

## The decisions to make

The table puts the choices in roughly the order they constrain each other. Each recommendation is for a first prototype.

| Decision | Options | Recommendation | Why |
|---|---|---|---|
| **Shin type** | single rod; 3 telescoping tubes (what the simulation draws) | Single rod first, on the rig. Decide before building three legs | A single rod is simplest and stiffest. But it sticks up 610 mm above the arms when standing, and 733 mm when raised (sheet 1). That is fine on a rig and awkward on a robot |
| **Shin guide** | miniature profile rail on a square tube; round tube in plain bushings; rollers | MGN9 rail, two preloaded blocks 80 mm apart | No play, and easy to buy. Needs a shin that doesn't turn, so steering stays at the wheel or uses a sliding shaft (below) |
| **Shin drive** | rack and pinion; steel cable or belt loop (omega); lead screw | m1 rack and z40 pinion on the AK60-6 | Pitch radius 20 mm, as planned. Stiff, with only the gearbox's play (about 0.1 mm at the rack). A screw is too slow for 0.75 m/s |
| **Shin tube** | 30 x 30 x 2 aluminium; ø30 carbon; steel | 30 x 30 x 2, 6063-T6 | Takes the rail and rack on flat faces. Carbon is half the weight but needs bonded inserts for both |
| **Steering** | motor on the crown (as now); motor at the carriage turning a hex shaft inside the shin; motor at the hub | On the crown for the rig; try a sliding hex shaft next | Driving barely differs. A hex shaft in a hex bush at the fork slides with the shin and takes 0.4 kg off the lifted part. Steering tolerates its play (up to about 4°) |
| **Wheel drive** | RobStride 05 as the hub; small hub motor | RobStride 05 | Needs 4 N·m and a quick response; the cheap hub motors are too weak |
| **Arm section** | ø36 carbon (as drawn by the simulation); aluminium box; larger carbon | 60 x 30 x 2 aluminium box, or ø50 x 2 carbon | Stiffness, not strength, sets it: see below |
| **Joint bearings** | motor's own bearing; separate pair | A separate pair at every arm joint | The weight on the shin bends the arm about the joint, up to about 70 N·m at the hip. Motor bearings aren't made for that |
| **Wires across steering** | slip ring; limited turns with unwinding | Limit to about 2 turns either way for the rig | No slip ring to buy and test first. The driver would have to unwind |
| **Losing power** | brake on the pinion; worm drive; gas-spring counterbalance | Spring-applied brake on the pinion shaft | Holds the hub where it is. A counterbalance changes the dynamics the controller expects |

### Stiffness is the hardest requirement, and the arms count too

The simulation says the shin must hold its wheel to at least 200 N/mm, with at most 0.5 mm of play (`status.md`). At 100 N/mm
only a little was lost: 112 of 120 shoved drives arrived, against 115 when rigid. At 50 N/mm, 81 arrived. That stiffness is
for everything between the hub and the wheel, in series: arm bending, joint bearings, carriage, drive and shin. The softest
part dominates.

The arms are the surprise. With the shin's peak force of 151 N at the end of a straight arm, 466 mm from the hip axis:

| Arm section | Mass, kg/m | Stiffness at the carriage | Stress at the hip, MPa |
|---|---|---|---|
| ø36 x 1.5 carbon (as simulated) | 0.25 | 79 N/mm | 52 |
| 40 x 20 x 2 aluminium | 0.60 | 91 N/mm | 32 |
| 50 x 25 x 2 aluminium | 0.77 | 184 N/mm | 20 |
| ø50 x 2 carbon | 0.47 | 284 N/mm | 20 |
| 60 x 30 x 2 aluminium | 0.93 | 326 N/mm | 13 |
| 60 x 30 x 3 aluminium | 1.36 | 460 N/mm | 9 |

Strength is no problem with any of them. Stiffness is: a slim carbon tube alone would use up most of the allowance. These
figures treat the arm as one cantilever, with rigid joints and hub, so a real arm will be softer. Aim for at least 300 N/mm
from each part, so that the chain stays above about 150 N/mm.

### Bending of the shin isn't simulated yet

The simulation makes the shin and arms rigid in bending. The wheel's drive can push sideways on the tyre with 67 N (its 4 N·m
limit); 37 N covers 99% of the time. Sideways give at the tyre, with the lower guide block as the fixed end:

| Shin | Mass, kg/m | 315 mm, standing | 550 mm | 871 mm, fully down |
|---|---|---|---|---|
| 25 x 25 x 1.5 aluminium | 0.38 | 0.4 to 0.8 mm | 2.3 to 4.1 mm | 9 to 16 mm |
| 30 x 30 x 2 aluminium | 0.60 | 0.2 to 0.3 mm | 1.0 to 1.8 mm | 4 to 7 mm |
| 40 x 40 x 2 aluminium | 0.82 | 0.1 mm | 0.4 to 0.7 mm | 1.6 to 2.9 mm |
| ø30 x 2 carbon | 0.27 | 0.2 to 0.4 mm | 1.1 to 1.9 mm | 4 to 8 mm |
| ø25 x 1.5 steel | 0.87 | 0.3 to 0.5 mm | 1.3 to 2.4 mm | 5 to 10 mm |

The shin is fully down only when reaching to a lower tread, when it carries little. But a few millimetres of give at the tyre
may matter for balancing. Simulating the shin as a flexible beam is the next check before the shin's section is chosen.

## Materials

| Part | First choice | Also worth trying | Notes |
|---|---|---|---|
| Hub plates | 3 mm 6061 aluminium, laser or waterjet cut | 3 mm carbon sheet | Two plates on standoffs make a stiff box. Bearings for the hip joints sit in the plates |
| Arms | 60 x 30 x 2 6063 aluminium box | roll-wrapped carbon tube, ø50 | Carbon needs bonded aluminium end fittings; aluminium can be clamped or bolted |
| Joint housings, carriage | 6061-T6 machined | printed PA12 or carbon-filled nylon for the rig, then machined | Printed parts are fine for fit, but creep under constant load |
| Shin | 30 x 30 x 2 6063-T6 | pultruded carbon square tube | The rail is screwed and bonded on; check the tube is straight to 0.1 mm over its length |
| Rack | steel, m1 | POM or brass m1 | Steel is about 0.6 kg/m for 10 x 10 mm; a 10 x 6 mm steel rack is lighter. POM wears and gives a little |
| Fork | 8 mm 6061 plate | machined from solid | Single-sided, so check its twist |
| Axle | ø12 steel | | |
| Tyres | polyurethane, 85 to 90 Shore A | rubber | Grip on step edges matters. The simulation's friction should be checked against the real tyre |
| Brackets, covers | printed PETG or PA | | |
| Fasteners | stainless or 8.8 steel, with thread locker | | Vibration from stepping |

**Making the parts:**
- Flat parts can be laser or waterjet cut by online services from a DXF, in a few days.
- Machined blocks go to a local shop, or to an online one from a STEP file.
- The extrusion, rails, bearings, racks and motors can be bought ready-made.
- The rig needs no machining beyond the carriage and fork.

## The single-leg rig

Sheet 4 is for testing the shin assembly with nothing else attached.
- **Frame:** 40 x 40 aluminium extrusion, 700 x 600 x 1600 mm.
- **Sled:** rides two vertical rails and carries weights. It stands in for the hub's share of the robot, 3 to 10 kg.
- **Carriage:** hangs from the sled on a short stub of arm.
- **Under the wheel:** a force plate, and step blocks 50 to 200 mm high.
- **Lock pins:** hold the sled at set heights for stiffness tests, and for fast lifts with the wheel in the air.

The tests are listed on the sheet. Each result goes back into the simulation:
- shin stiffness and play: `LINK`
- response times: servo gains
- forces: strengths

Then the simulation is driven again to check that it still climbs.

Rough cost, from sellers' pages and not checked:

| Item | Cost |
|---|---|
| Frame and rails | $250 |
| Motors (AK60-6, RobStride 05, a steering motor) | $600 |
| Load cells and electronics | $150 |
| Machining | $200 to $400 |
| Total | about $1,200 to $1,400 |

## Power and electronics (only a sketch)

- **Bus:** 48 V, which all the candidate motors take.
- **Wiring:** one CAN bus per leg, with the motors daisy-chained.
- **Load:** hips, elbows, shins and steering average about 16 W in a climb, and wheels and losses perhaps as much again. A
  12S lithium-ion pack of 3 to 4 Ah, about 1 kg, would last well over an hour.
- **Safety:** an e-stop that cuts motor power, with the shins' brakes holding.

## What this doesn't settle

- **Telescoping shin or single rod**, for the robot itself. Telescoping needs no room above the arms, but has more parts and
  more play.
- **Whether the arms and shin are stiff enough.** This needs the simulation to model them as flexible.
- **Which steering motor.** It sets the lifted part's weight.
- **Whether a learned driver would make more of lighter legs than today's rule-based one.** With lighter legs the tuner found
  quicker strides, but the balancer recovered from fewer shoves. A learned driver balances differently and might keep the
  quicker strides. To find out, train one for two layouts and compare. Until then, keep the steering mount simple to move:
  the hex-shaft option allows it.
