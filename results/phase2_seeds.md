# Phase 2: five generated seed worlds (5 Dec 2026)

Worlds: `tools/generate_mars_terrain.py --seed 1..5 --output-dir
output/worlds/seed_N` (seed-dependent craters and ridges, Golombek rock
fields with 32-55 rocks of 0.15-0.60 m). Routes of four goals per world
from `tools/pick_goals.py` (`output/worlds/phase2_goals.txt`); every goal
connects to the start over ground under 10.5 deg even with a 0.35 m
clearance margin (one seed-2 goal: 0.15 m). Conditions: terrain layer on
vs off, 2 runs each, alternated (`tools/run_benchmark.bash`). 40 legs per
condition (one "on" leg without data). Ground-truth metrics per world
(`tools/summarize_ab.py --world sN=...`).

**A first attempt was discarded**: leftover processes from a run whose
cleanup failed (duplicate `/slam_toolbox`, `/map_saver`) broke later
bringups. The trial script now cleans up before and after every run.

## Nav2 "SUCCEEDED" is not success

Nav2 reported 40/40 for "off", yet the robot was often physically stuck:
it drove into a small rock, the wheels kept turning, the EKF integrated the
wheel speed as motion, and SLAM (whose strong odometry prior was adopted
in Phase 0) did not correct it. Example `s5_off_1`: the true position
stayed near (1.4, -1.9) while the robot believed it reached goals up to
7.7 m away. Success is therefore measured from ground truth: the true
position within 0.5 m of the goal at the end of the leg.

## Results (all seeds)

| Condition | Nav2 SUCCEEDED | **True success** | True end distance (m) | Mean true risk | Path on > 11 deg | Max tilt (deg) | Min rock clearance (m) | Recoveries per leg |
|---|---|---|---|---|---|---|---|---|
| **on** | 23/39 | **51 %** | 1.68 | **0.36** | **0 %** | **10.4** | 0.16 | 3.0 |
| off | 40/40 | 17.5 % | 2.40 | 0.56 | 20.7 % | 19.3 | -0.02 (on a rock) | 0.2 |

Paired (39 legs; Wilcoxon): true success higher with the layer
(p = 0.003); true end distance 0.38 m smaller (p = 0.036); mean true risk
-0.15 (p = 1e-5); max tilt -6.6 deg (p = 3e-6); rock clearance +0.26 m
(p = 4e-5).

| Seed | True success on | True success off | Nav2 SUCCEEDED on / off |
|---|---|---|---|
| 1 | 63 % | 13 % | 4/8 / 8/8 |
| 2 | 63 % | 25 % | 7/8 / 8/8 |
| 3 | 75 % | 0 % | 8/8 / 8/8 |
| 4 | 57 % | 50 % | 4/7 / 8/8 |
| 5 | 0 % | 0 % | 0/8 / 8/8 |

## Findings

1. On rock-strewn worlds the terrain layer roughly triples true goal
   success and keeps the robot within its limits; without it the robot
   drives into rocks and onto steep ground and usually gets stuck.
2. With the layer, 49 % of legs still fail: the robot gives up after
   recoveries (3 per leg) on routes that exist on the true terrain. Seed 5
   fails in both conditions (first goal not reached).
3. Wheel odometry is the critical failure mode on these worlds: a stuck,
   spinning robot looks like a moving one, and the Phase 0 SLAM setting
   (stronger odometry prior) lets the error through. This motivates
   odometry-side adaptation in Phase 4.

Limits: 2 runs per condition and world; geometric risk; the simulated
TurtleBot is a weak rough-terrain robot (1 cm step limit).
