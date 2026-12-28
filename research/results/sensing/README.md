# Sensing like a real robot (28 December 2026)

`shoves.ts` with `SENSE=` (see `src/core/sensing.ts`). Rule-based driver, 254 mm treads, the usual shoves.

## 120 shoved drives (SEED 101 to 104), from `jobs.sh`

| Robot | Sensing | Arrive |
|---|---|---|
| Rigid | perfect (from `results/flex`) | 115 of 120 |
| Rigid | realistic (`real`) | 3 of 120 |
| Rigid | better parts (`good`, RATE=240) | 45 of 120 |
| Draft flex, STEADY=2000 SMOOTH=0.02 | perfect (from `results/flex`) | 68 of 120 |
| Draft flex | realistic | 0 of 120 |
| Draft flex | better parts | 1 of 120 |

Unshoved, one drive each (`sense-check.ts`): realistic falls going up (15 s) and down (23 s); better parts falls going up, arrives going down.

## One error at a time, 30 shoved drives (SEED 101), rigid

Run by hand with `SEED=101 COUNT=15 SENSE=...`, not in `jobs.sh` (except encoders and speed).

| Sensing | Arrive |
|---|---|
| perfect, through `Sensors` with `none` (same drives as without) | 27 |
| delay 8 ms, all senses | 13 |
| delay 8 ms, body pose only (carried forward by speed) | 27 |
| delay 8 ms, gyro only | 21 |
| delay 8 ms, contact only | 26 |
| delay 8 ms, speeds only | 27 |
| RATE=240, perfect | 27 |
| RATE=240, delay 4 ms | 17 |
| RATE=240, delay 8 ms | 15 |
| lean error 0.5° | 9 |
| lean error 0.2° | 25 |
| lean error 0.1° | 26 |
| position: odometry 2%, cameras 10 Hz, 50 ms late, 5 mm | 20 |
| position: cameras 30 Hz, 30 ms late, 3 mm | 24 |
| position, and lean 0.1° | 19 |
| contact at 10 N | 25 |
| gyro noise 0.003 rad/s, offset 0.002 rad/s | 25 |
| stairs seen to 5 mm at the top | 27 |
| encoders, 14-bit | 28 |
| speed noise 0.02 m/s | 27 |
| all the small ones together (gyro, encoders, speed, contact, stairs; no delay, lean or drift) | 18 |
| realistic without delay | 3 |
| better parts without delay, at 120 Hz | 13 |
