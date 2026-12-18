# Dervish

A geometry workbench for wheeled-leg robots that climb stairs by pirouetting. It checks whether a
design can physically get into a pose (reach, joint limits, collisions, wheel contact, balance).
It does not simulate physics.

## Run

```
npm install
npm run dev      # then open the address it prints
npm test
npm run build
```

## Using it

- **Pose the robot:** load a starting pose, click a wheel or the hub, and drag the arrows. `T` moves, `R` turns.
  The sliders do the same job numerically.
- **Impossible moves are blocked** and the reason is shown. Untick *Block impossible moves* to go
  there anyway; offending parts turn red.
- **Balance body over wheels** slides the hub until the centre of mass (purple) is over the planted wheels.
- **Robot dimensions** and **Stairs** can be changed live. Changing the stairs reloads the current starting pose.

## Leg layout (first candidate)

| Joint | Motor | Purpose |
|---|---|---|
| Yaw | yes | Angle between legs |
| Hip, knee | yes | Wheel height and distance from the hub |
| Ankle | no | A linkage keeps the shin parallel to the hub's axis |
| Steer | yes | Wheel heading, unlimited rotation |
| Drive | yes | Rolls the wheel (no effect on geometry, so not shown) |

## Code

- `src/core`: no graphics. Units are metres and radians; +X is up the stairs, +Y left, +Z up.
  - `design.ts` dimensions, limits, masses
  - `kinematics.ts` joint angles to positions and back
  - `parts.ts`, `stairs.ts` the solids, used for both checking and drawing
  - `validate.ts`, `balance.ts` the checks
  - `motion.ts` moves in small steps and stops at the first impossible pose
  - `presets.ts` starting poses
- `src/viewer`: Three.js scene and control panel.

## Limits of the checks

- Distances are accurate to about 0.1 mm. Wheels may sink 0.5 mm before it counts as a collision.
- The centre of mass uses rough masses, editable in the panel.
- Motors, the levelling linkage and cables have no volume yet.
- Directly connected links are not checked against each other; joint limits cover that.
- Sideways wheel slip is not checked yet.
