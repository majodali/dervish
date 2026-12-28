# Wheeled-leg robot that climbs stairs by pirouetting: technical disclosure

| | |
|---|---|
| Author | Matthew Liddle |
| First made public | 18 December 2026, in the public repository https://github.com/majodali/dervish |
| This version | 1, 27 December 2026 |
| Archived | Zenodo, 28 December 2026, https://doi.org/10.5281/zenodo.25709018 (all versions: https://doi.org/10.5281/zenodo.25709017) |
| Licence | CC BY-NC-SA 4.0 (see `LICENSE.md`) |

This document describes a robot, its parts and the way it climbs, so that they are on public record as prior art. It describes the
design as built in simulation, and also the alternatives and variations considered. Each alternative is disclosed alone and in
combination with the others. Dimensions, masses and motors are examples, not limits.

## 1. Field

Mobile robots on wheeled legs, in particular ones that climb and descend stairs, step onto and off platforms, and cross obstacles,
for use in homes and other buildings. The base is meant to carry an upper body or payload later, and could equally serve as a
stair-climbing wheelchair base, delivery robot, or inspection platform.

## 2. Background

Wheels are fast and efficient on the flat but cannot climb stairs. Tracked stair climbers are heavy, scuff stairs and are poor
on landings. Rotating wheel clusters (tri-star wheels and spider wheels), which turn about a shared horizontal axle, climb in a
fixed rhythm and need a tread and rise that suit them. Walking robots climb well but are complex and slow on the flat. Wheeled-leg
robots with two or four legs either balance continually or rely on four contact points, and most lift a whole side at a time.

## 3. Summary

A body (the hub) carries three legs spaced evenly around it. Each leg ends in a driven, steerable wheel that can be raised and
lowered on a vertical shin. To climb, the hub turns steadily about a vertical axis, 120° for each step climbed, while it rises
and moves along the stairs. The wheels take turns: while two wheels stand on treads, the third is lifted, carried round, and set
down one tread higher (or lower, going down). Each wheel follows the same path in space, one step behind the wheel before it. The
robot thus pirouettes up the stairs. For part of every step it balances on two wheels, which it does by rolling those wheels
under its centre of mass.

## 4. The robot as designed

Drawings: `docs/drawings/1-general-arrangement.svg`, `2-leg-assembly.svg`, `3-shin-and-carriage.svg`. Renderings:
`docs/renderings/`. Exact dimensions: `src/core/strides.json`.

### 4.1 Hub

A level body, about 190 mm across and 100 mm high, with the battery, computer and the three inner motors. It stays level throughout
the climb and rises steadily rather than bobbing with each step. Example mass 6 kg; whole robot about 16.5 kg.

### 4.2 Legs: level arm, vertical sliding shin (the "sliding leg")

Each leg has five motors:

1. **Hip:** turns the inner arm about a vertical axis at the rim of the hub, about 50 mm from its centre. Range about ±90°.
2. **Elbow:** turns the outer arm about a vertical axis at the end of the inner arm. The two arms form a horizontal two-link arm
   (like a SCARA arm), about 222 mm and 245 mm long, which places the end of the leg anywhere within an annulus in the horizontal plane.
3. **Shin:** a carriage at the end of the outer arm holds a vertical shin that slides up and down, setting the wheel's height.
   Travel about 0.6 m, about 2.8 times the rise of a step when the hub rises steadily.
4. **Steering:** turns the wheel about the shin's vertical axis, without limit (or within a limited number of turns, with the
   driver unwinding).
5. **Wheel:** drives the wheel, about 120 mm across and 30 mm wide, with a rounded tread.

Because the arms stay level, the robot's weight goes straight down the shins and the arm motors carry little steady load. The
hip and elbow place each wheel freely in plan, independently of how the hub moves, which leaves room to recover from disturbances.

### 4.3 Alternative leg: folding leg with a levelling linkage

Instead of a sliding shin, each leg has a hip that turns about a vertical axis, a hip joint that raises the thigh, and a knee that
folds the forearm, with a passive linkage (for example a parallelogram) that keeps the shin vertical. The wheel and steering are as
above. Also disclosed: a leg with only a single level joint, in which the wheel's position depends on how the body moves.

### 4.4 The shin

Variants, each disclosed:

- **Single rod** sliding through a guide at the end of the arm. Simplest and stiffest, but it rises well above the arm when the
  wheel is raised.
- **Telescoping**, two or more nested tubes, the outer one fixed to the arm, so the shin stays short when retracted.
- **Guides:** miniature profile rail with preloaded blocks spaced apart on a square tube; round tube in plain bushings; rollers.
- **Drives:** rack and pinion; a steel cable or belt loop (an omega drive) round a pulley; a lead or ball screw; a linear motor;
  cable through several pulleys for mechanical advantage. For telescoping shins, cables or belts that extend the tubes together.
- **Motor placement:** at the carriage; at the elbow; or at the hub, with the force carried round the arm's joints by cables,
  belts, shafts or screws. Coupling between joints caused by such links is corrected in software.
- **Holding on loss of power:** a spring-applied brake on the drive, a self-locking drive, friction that lowers the shin gently,
  or a gas spring or other counterbalance.
- **Materials:** aluminium square tube, carbon-fibre tube with bonded inserts, steel.

### 4.5 Steering

- Motor on the wheel's fork at the bottom of the shin, turning only the wheel.
- Motor at the top of the shin, or at the carriage, turning the whole shin, which slides through a splined or hexagonal bush; or
  turning a hexagonal or splined shaft that runs inside the shin to the fork and slides with it.
- Motor at the elbow or the hub, linked by a cable, belt or shaft.
- Wires to the wheel motor pass through a hollow steering motor, through a slip ring, or are allowed a limited number of turns.

### 4.6 Structure and stiffness

Arms of closed box section or round tube (for example 60 × 30 × 2 mm aluminium, or 50 mm carbon tube), wide enough to resist
twisting, because the weight on the shin twists the inner arm with the outer arm as a lever. Each arm joint carries a separate pair
of preloaded bearings set apart to resist tilting, so that motor bearings carry no bending load.

## 5. The climbing method

Code: `src/core/gait.ts`, `src/core/plan.ts`, `src/core/driver.ts`.

1. **Steady turn.** The hub turns about a vertical axis at a steady rate, 120° per step climbed (360° divided by the number of
   legs), with an optional wobble once per step. It rises at a steady rate, so that it is level and never bobs.
2. **One wheel at a time.** Each wheel spends part of the cycle on a tread and part in the air. Wheels lift in turn, so that two
   are always on the stairs while the third swings up to the next tread. Each wheel follows the same path, one step behind the
   last. Each wheel's path is a curve with points in the air and on the tread, and each wheel rolls along the tread while
   it stands on it, mostly across the line between the standing wheels.
3. **Use of the whole tread.** Wheels use the full depth of each tread and steer along their paths, so that they don't slip sideways.
4. **Setting wheels down at a slope.** Each wheel comes down onto the tread at an angle, not level with it, so it doesn't strike
   early and bounce.
5. **Waiting after a bounce.** If a wheel lifts more than a few millimetres after landing, the plan pauses until the robot settles.
6. **Strides for each tread depth.** Paths are tuned for each tread depth and blended between them. Example: rises up to 7¾" (197 mm),
   treads 9" to 13" (229 to 330 mm).
7. **Going down** is the same motion in reverse. So is stepping onto or off a platform, or over an obstacle, with one or more wheels
   lifting as needed.
8. **On the flat** the robot rolls on three wheels, steering each, and can turn on the spot.

The same method applies to any number of legs of three or more: the hub turns 360°/n per step, and one wheel at a time is lifted.

## 6. Balancing on two wheels

Code: `src/core/balancer.ts`.

While one wheel is in the air, the robot stands on two wheels. Their contact points form a line that the centre of mass must stay
over. Instead of moving the hub (which hardly helps, because the ground pushes only through that line), the robot moves the line:
it rolls and steers the standing wheels under its centre of mass, as a hand balances a broom. This works because in the pirouette
the standing wheels already roll mostly across that line. The controller uses the tilt and tilt rate from a gyroscope (filtered
over about 20 ms), how far the line is from where it was planned, and its speed. Before a third wheel takes weight, the centre of
mass is moved towards it. The shins also push against the rocking that the gyroscope senses.

## 7. Control

- A rule-based driver following planned paths, as above.
- A driver trained by reinforcement learning in a physics simulation that includes the bending and twisting of the arms and shin,
  play and stiffness in the shin and steering drives, and random pushes. Stiffness, play and masses vary from run to run, so the
  driver doesn't rely on a rigid structure.
- Sensing: joint encoders, a gyroscope and accelerometer, a way to sense wheel contact, and cameras or depth sensors to locate
  the stairs.

## 8. Further variations

Each is disclosed with any of the above:

- Two, four or more legs. Legs of different lengths, or legs whose length can be adjusted.
- Wheels of other sizes, omni or mecanum wheels, small tracks, or feet in place of wheels. Wheels without a drive on some legs.
- The hub turning by other amounts per step, or back and forth instead of steadily in one direction.
- Curved or spiral stairs, and stairs with landings, using the same method with paths fitted to each step.
- An upper body, seat, arms or payload on the hub. Use as a wheelchair, a delivery robot, a carrier for goods, or a mobile manipulator.
- Hub height or tilt adjusted for rough ground, slopes or ramps.
- A single-leg test rig: one shin assembly under a weighted sled on a frame (`docs/drawings/4-shin-test-rig.svg`).

## 9. Figures

Drawn from the simulated design. Dimensions in millimetres.

- Figure 1: general arrangement, plan and elevations (`docs/drawings/1-general-arrangement.svg`).
- Figure 2: one leg, with the hub in section (`docs/drawings/2-leg-assembly.svg`).
- Figure 3: shin, carriage, steering and wheel (`docs/drawings/3-shin-and-carriage.svg`).
- Figure 4: single-leg test rig (`docs/drawings/4-shin-test-rig.svg`).
- Figure 5: the robot climbing stairs, in simulation (`docs/renderings/climbing-stairs.png`).
- Figure 6: a leg and its motors, close up (`docs/renderings/leg-motors-close.png`).

## 10. Where to find more

Everything referred to here is in the public repository, with its history from 17 December 2026: the simulation and its source
code, results of the simulated tests (`research/results/`), the status of the work (`docs/status.md`), the prototype plan
(`docs/prototype.md`) and the engineering draft (`docs/engineering.md`).
