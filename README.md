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

## Climbing

The bar at the bottom plays the climb up or down. The strip under it is green where the pose is possible, amber
under 10 mm of clearance, and red where it is impossible. The panel on the left sums up the whole climb.

*Display > Escalator* climbs endlessly: the stairs move past while the robot stays in place on the screen.

All three wheels follow the same path, one step apart. To edit it, open *Climbing motion*, choose a leg, and drag the
points: to begin with, three in the air and six on the tread. *Points in the air* and *Points on the tread* change how many
there are, for closer control between steps. The path keeps roughly the same shape, most closely if the count doubles. The path is red where the wheel
itself would hit the stairs or a wall, and amber where the climb is impossible for another reason, such as a joint limit. Steering and
joint angles follow from the paths of the wheels and the hub. `Ctrl+Z` undoes.

Joints never pass their limits or jump. A leg that can't follow its path gets as close as it can and turns red, and the
panel says which joint is at its limit. *Joint limits*, below *Climbing motion*, are editable and part of the solution.

Choose *Hub* to edit the hub's path. The hub repeats its motion every step, while a wheel takes three, so its points all
lie within one step, evenly spaced. There are as many as the wheel's path has. Dragging a point changes every step alike.
Each direction (forward, left, height) of a point is either fixed (red) or free (grey), in which case it follows smoothly
from the points around it. *Hub height*, *ahead* and *left* move the whole path, and *Straighten hub path* makes it a
straight line at constant speed.

The centre of mass has no path: it is wherever the robot puts it, and is drawn in purple. The only thing that acts on it
is *Balance on two wheels*, which shifts the hub level, by the least that keeps the centre of mass over the line between
the standing wheels. The path you asked for is then drawn in grey beside the hub's real one, and the panel shows the largest
shift. Untick it to make the hub follow its points exactly; the climb is then marked wherever the robot would tip.

The search starts from a rough sketch, or from a solution, and looks for more margin. It then checks the whole climb
finely and prints VALID or NOT VALID:

```
npm run tune -- --from="solutions/saved/My climb.json" --out="solutions/saved/My climb tuned.json"
```

Options to include leg lengths, reduce sway, or prefer short legs are listed in `tools/tune-climb.ts`.

## Solutions

A solution holds everything: robot, joint limits, masses, stairs, and the paths of the wheels and hub.

- **Base** solutions (`solutions/base`) are read-only starting points. Edit one, then *Save as new solution*.
- **Saved** solutions (`solutions/saved`) are your own named files. They are complete copies, so changes to a base
  don't affect them, and they can be committed to git.
- Unsaved edits survive reloading and switching solutions, separately in each browser tab, but not closing the tab.
- Saving is refused if the file has changed since you opened it. Deleting moves the file to `solutions/trash`.
- Poses made by dragging a wheel or the hub by hand are not part of a solution.

## Leg types

Choose one under *Robot dimensions*. Both have five motors per leg.

### Folding

| Joint | Motor | Purpose |
|---|---|---|
| Yaw | yes | Angle between legs |
| Hip, knee | yes | Wheel height and distance from the hub |
| Ankle | no | A linkage keeps the shin parallel to the hub's axis |
| Steer | yes | Wheel heading, unlimited rotation |
| Drive | yes | Rolls the wheel (no effect on geometry, so not shown) |

### Flat arm, sliding shin

| Joint | Motor | Purpose |
|---|---|---|
| Yaw, elbow | yes | Both turn about vertical axes, so the arm stays level; together they place the wheel |
| Slide | yes | Moves the shin up and down at the end of the arm; on its own it sets wheel height |
| Steer, drive | yes | As above |

*Shin tubes* sets how the shin extends: 1 is a single rod that slides through the arm and sticks up when retracted; more
are telescoping tubes, the outer one fixed to the arm. Tube lengths follow from the slide limits.

## Code

- `src/core`: no graphics. Units are metres and radians; +X is up the stairs, +Y left, +Z up.
  - `design.ts` dimensions, limits, masses
  - `kinematics.ts` joint angles to positions and back
  - `parts.ts`, `stairs.ts` the solids, used for both checking and drawing
  - `validate.ts`, `balance.ts` the checks
  - `motion.ts` moves in small steps and stops at the first impossible pose
  - `presets.ts` starting poses
  - `gait.ts` the climb, worked out from the paths of the wheels and hub
  - `climb.ts` checks and sums up a whole climb
- `src/viewer`: Three.js scene, control panel and timeline.
- `tools`: the search.

## Limits of the checks

- Distances are accurate to about 0.1 mm. Wheels may sink 0.5 mm before it counts as a collision.
- The centre of mass uses rough masses, editable in the panel.
- Motors, the levelling linkage and cables have no volume yet.
- Directly connected links are not checked against each other; joint limits cover that.
- Planted wheels steer along their path, so they never slip sideways; turning on the spot is allowed.
- Balance is static: speeds and accelerations are ignored.
