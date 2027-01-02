# Experiments

One-off scripts behind the numbers in `docs/`. They are not part of the app, nor covered by the type check or the tests.
Run one from the repo root with `npm run research -- <name> <arguments>`.

| Script | Question | Arguments |
|---|---|---|
| `record` | Records test drives for `tests.html`: `npm run record -- <set> <index>`, then `npm run record -- index`. Sets: `shoves`, `courses`, `layout-today`, `layout-hub`, `flex-draft`; `npm run record -- <set> count` gives their sizes. Run many at once with `xargs -P`; output goes to `public/tests` (not committed) | as described |
| `shoves` | How many of the same 30 shoved drives arrive, and how hard do the motors work? | joint (`yaw`, `elbow`, `slide`, `steer`, `drive`, `all` or `base`), times as strong |
| `sense-check` | One unshoved drive with the driver sensing through `SENSE`: what it senses against what is so, every quarter second. `QUIET=1` prints only the outcome; `LATE=body,tipping` makes only those senses one step late; `COURSE=` another course | none |
| `balance` | Does the balancer learned in MuJoCo (`training/policies/balance.json`) stay up on two wheels in Rapier, shoved, sensing as a real robot would? `RUNS` (50), `SENSE` (`real`; `perfect` for none), `SHOVE` (largest, m/s; 0.15), `SEED`, `POLICY`, `SHOW=1` prints each second; `FLEX=draft` for arms and shin that bend, `STIFF` times as stiff, `PLAY` degrees of play | none |
| `pirouette` | Does the learned follower (`training/policies/yard.json`) get through "Pirouette on the floor" in Rapier, shoved, sensing as a real robot would, and how do the rules fare from the same moment with the same shoves? `LANE=<n>` for a lane of the training yard (`src/core/yard.ts`) stepped through, `COURSE=<name>` for a course from `courses.ts` stepped through. `RUNS` (30), `SENSE`, `RULES_SENSE` (`perfect`), `SHOVE`, `SEED`, `POLICY`, `FLEX`/`STIFF`/`PLAY`, `STEADY`/`SMOOTH` for the rules, `WHO=learned` or `rules` | none |
| `through` | Does a version of stepping through single obstacles plan cleanly on the test courses, how long does it take, and (`DRIVE=n`) do the rules drive it in Rapier, gently nudged? `pirouette` plans as before, for comparison; `COURSES` picks courses, `SEED` other nudges | `rolling`, `stopping`, `turning` or a settings `.json` |
| `stand`, `bridge` | For `training/`: the robot standing in Rapier, and the rule-based driver answering MuJoCo's senses over stdin | see `../training/README.md` |
| `stair-room` | Where do plans for stairs leave least room, and between which parts? | set of strides (`-` for the ones in use), tread depths, rises (m, comma-separated) |
| `flex` | How far do the arms and shin give with the robot standing, and does the flexing simulation stay steady? | none; `FLEX` as for `shoves` |
| `flex-table` | How stiff are the arms, bearings and shin at the carriage and tyre, by beam theory, over a climb? | none |
| `leg-weight` | What do lighter legs and a faster shin do to the planned climb? | none |
| `where-it-falls` | Where along the stairs does it fall? | `base 1` |
| `judge-over` | Does a step-over motion plan cleanly on the test courses? | a tuned `.json` |
| `duty` | How hard does each motor work on a clean drive? | course name; set `SET` to a stride set such as `src/core/strides.json` |
| `margin` | How tight are the gaps, and how do they shrink after a shove? | a stride set |
| `treads` | Does it get up and down stairs of every tread depth, with weight? Run it after any change to the planner or driver. Prints how each flight was crossed and the plan's and drives' times. `STEP` tries tuned strides, `DEEP=params.json` lets the planner step through stairs where that is quicker, `WAY=pirouette` or `through` plans only that way | drives each way, tread depths in metres (both optional); `SEED` gives other nudges |
| `stair-ways` | Which ways up and down stairs plan, and how long they take, by tread depth: the pirouette, and stepping through every riser. `THROUGH` for other stepping settings, `RUNS` for other depths | rise in metres (0.18) |
| `yard-check` | Which lanes of the training yard have plans with faults in some pose, and the first fault | none |
| `stair-problems` | What goes wrong in the poses of a plan that steps through stairs, counted | settings `.json`, tread depth, `up` or `down` |
| `fuzz` | Do random courses plan and drive cleanly? Without weight, so nothing can fall | seed, count |
| `one-joint` | Could a leg do with one horizontal joint? (dropped) | see the script |

`shoves` and `where-it-falls` also read `MASSES=carriage,shin,wheel` (kg per leg; what is taken off goes to the hub). `shoves`
reads `STEP=file.json` to use another stride for 254 mm treads, and `SEED=101` for other shoves than the usual 30.

`npm run lighter-legs -- 8` runs the comparison described in `docs/status.md`, eight jobs at a time. In its results, the `.score.txt`
files were made before the balancer was fixed. `more-shoves/` was made after, with `SEED` 101 to 104.
`steady-landing/` is the same again once wheels landed at a slope and the plan waited for bounces; the docs report both.
`lifted-only/` is for the stride `now3` once the plan waited only for wheels that had left the ground. `results/treads` compares the
tread depths with `SEED` 201 to 203, before and after that change.
`results/about-to-lift` has the same shoves and treads once the driver stopped slowing for a wheel about to lift, and 48 nudged drives
over the low platform before and after.
`results/weak-treads` has the strides in use for 241 and 280 mm treads, what the tuner said of all 18 tried (named by tread depth, starting
stride and seed), the drives that chose between them, and the same shoves, treads and platform crossings with the chosen ones. `SEED` 401 to 409 are
more shoves, for the old and new strides alike.
`results/nine-inch` has the tuning, choosing and tread drives for 229 mm. The usual shoves and the platform weren't driven again, since their
plans are unchanged. Starting stride `s241` is the one in use for 241 mm. Sixteen were tuned (seeds 11 to 18);
the seven that did worst on their first 12 climbs were not kept. `courses/` has 12 nudged drives of each course whose plan changed,
with the old and new strides.

`variant` drives a tuned stride, with the robot of its own file, on the usual 10" stairs: `climbs` or `descents` and a count, or `shoves`
(15 each way, the same as `shoves` for the same `SEED`). `results/arm-lengths` uses it: `robots/` holds the seven starting points,
`tuning/` six strides for each (`base_1` and `base_5` came out the same), and `driving/` the drives, 12 climbs with `SEED` 301 for all and the rest for the
best two of each and `now3`.

`shoves` also reads `SENSE` (`real`, `good` or variations; see `parseSensing` in `src/core/sensing.ts`) for realistic senses, `RATE` for
how many times a second the driver acts (default 120), and `LATE` as for `sense-check`. Results in `results/sensing`; `good` runs at `RATE=240`.
`shoves` also reads `FLEX` (arms and shin that bend: `draft`, or variations such as `arm:80x40x2,joint:100000:0`; see `parseFlex`
in `src/core/flex.ts`), `STEADY` (the driver's push against rocking, N per m/s; 1500 by default) and `SMOOTH` (its gyro smoothing, s),
and `COUNT` for fewer than 15 shoves each way. `results/flex` has the shoves (`SEED` 101 to 104, or 101 and 102) with them. Names give the
parts (`draft` for 60 x 30 x 2 arms, a 30 x 30 x 2 shin and bearings at 30 000 N m/rad; `stiff` for 80 x 40 x 2 arms with bearings at 100 000;
`verystiff` for 80 x 40 x 3 arms, a 40 x 40 x 3 shin and bearings and guide at 1 000 000; `shin40` for a 40 x 40 x 2 shin;
`arm20x40` for 40 x 20 x 2 arms; `links` for the draft with the shin and steering drives at 200 N/mm and 0.5 mm, 10 N m/rad and 4°),
then `steady` or `s` for `STEADY` and `f20` for `SMOOTH=0.02`. Files without `f20` had no smoothing. `jobs*.sh` are the command lines (of `jobs.sh`, only the `rigid_` runs finished; the rest were stopped when a fault showed).
Of a run of `draft_steady500`, `800` and `1100` without smoothing, only the two files there finished before it was stopped: a gentler push
against rocking alone didn't help.

`results/links` holds the shoves (`SEED` 101 to 104) with the shin or steering joined by a spring with play. Each name gives the joint, its
stiffness (N/mm or N m/rad), play (mm or degrees) and, where not the usual 0.5 kg or 0.003 kg m², the rotor. The rigid scores are in `results/weak-treads`.

`results/layouts` has the twelve motor layouts: `robots/` their masses, `tuning/` five strides each, and `driving/` 12 climbs of all of them
(`SEED` 301), then more climbs, descents and shoves for the best two of each. `variant` now also prints the mean time of the drives
that arrive and how hard each motor worked in them, and reads `LINK` as `shoves` does.

`collect.py <folder>` picks the best tuned stride for each tread depth from `<folder>/steps`, ready for `npm run strides`.
A file `<folder>/collect/over.json` supplies the step-over motion.

`results/` holds what the finished runs printed: `strength`, `dimensions` (`.list` files give each search's settings),
`steps`, `step-over` and `one-joint`. In `strength`, files starting `mass_` used strides tuned for the old weights, so they
are not a fair test of lighter legs. The step-over motion in use is `step-over/o0.229_3_b.json`.

`results/through` is step 7, stepping through:
- `tuning/` and `refined/` hold what `npm run tune-through` found for each version and seed (`src/core/through.json` is
  `refined/turning_from_turning_1.json`).
- `drive_*.txt` and `drive30_*.txt` are the rules' drives of each (10 and 30 per course, `SEED` 2).
- `learned/` has the learned driver against the rules on each lane of the yard (`lane<n>_drafted.txt`: learned after 12,000
  iterations, rules with perfect senses; `_rules_real`: the rules with realistic senses).
- `learned3/` has the driver in use on each lane, and on three courses it never trained on (`unseen0` to `2`: "Over a low
  platform", "Over a door sill", "Over something at an angle", with the rules at realistic senses).

`results/deep` is step 8's deep treads:
- `tuning/` and `refined/` hold stepping through stairs tuned with `npm run tune-through -- --courses=deep` (treads of 400,
  600 and 1,000 mm, up and down); `refined/` came after only one wheel was let into the air at a time.
- `steps/` holds strides tuned for footholds shorter than 203 mm, to pirouette over treads of 356 to 406 mm with two
  footholds on each (`half_`: tuned for half the rise). None drove reliably, so none are in use.

How steady the hub is, and could be (results in `docs/progress.md`, 1 January 2027):
- `steady.ts` measures the hub's acceleration in the basic exercises' plans, and as the learned driver carries them out. One stage at a time: `STAGE="up stairs" npm run research -- steady`.
- `steady-cases.ts` writes the planner's crossings of 22 obstacles: `npm run research -- steady-cases cases.json`.
- `steady.py` starts from those and looks for motions that keep the hub steady: `training/.venv/bin/python research/steady.py cases.json out.json --only "4 risers 197 by 254 mm"`. About a minute for each on the GPU.
- `steady-check.ts` checks what it found for collisions, and lets the learned driver try it: `npm run research -- steady-check cases.json out.json "4 risers 197 by 254 mm"`.
