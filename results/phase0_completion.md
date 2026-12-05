# Phase 0 completion: startup reliability, terrain memory, reversing, seeds (5 Dec 2026)

All runs: headless, route 1 (four Nav2 goals), defaults including the
false-lethal fix (`results/false_lethal_phase0.md`). Summary columns come
from `tools/slam_ate.py`, `tools/lethal_accuracy.py` and the coverage
classification of `tools/terrain_coverage_diag.py`.

## 1. Startup reliability

Cause of the invalid runs: SLAM Toolbox is configured by a launch event and
activated only when the launch sees the "configured" transition. When the
DDS reply was lost (`failed to send response to /slam_toolbox/change_state
(timeout)`), SLAM stayed inactive, no `map` frame appeared and Nav2 aborted
bringup. A second, rarer cause: Gazebo aborted inside Ogre2 sensor rendering
at startup (`TextureGpuManager::waitForStreamingCompletion`).

Fixes:
- `bringup_watchdog.py` (started by the launch when SLAM is on) activates or
  configures SLAM Toolbox if it is not active 8 s after start, inside the
  costmaps' 30 s wait for `map`. Tested by forcing SLAM inactive: it was
  re-activated. A Nav2 restart (lifecycle RESET + STARTUP) was also tried
  and **crashed the Nav2 container** (segfault while route_server
  reconfigured), so the watchdog only reports a Nav2 failure.
- Costmap `initial_transform_timeout` 10 -> 30 s.
- `tools/run_slam_trial.bash` retries a failed bringup once and detects a
  Gazebo crash immediately; runs that fail twice are marked INVALID.
- 27 zombie Fast DDS shared-memory segments from force-killed runs were
  removed with `fastdds shm clean`.

Startup test after the fix: 8 consecutive launches, 7 reached "Nav2 active"
in about 6 s with no watchdog action needed; 1 failed because Gazebo itself
crashed (rendering abort). The 8 Phase 0 batch runs below needed no retry.

## 2. Terrain memory length and reversing (2 runs each)

| Config | Goals | Never-seen driven cells | Distance driven in reverse | Driven cells dropped | Clearly wrong lethal (% of safe) |
|---|---|---|---|---|---|
| default (15 s, reverse 0.35 m/s, backup 0.30 m) | 7/8 | 27-33 % | 20-43 % | 17-38 % | 3.4-6.5 |
| **reverse 0.05 m/s, backup 0.10 m** | **8/8** | **9 %** | **5-6 %** | 29-30 % | 4.4-5.7 |
| stale_timeout 60 s | 4/8 | 55-57 % | 34-42 % | 0-4 % | 6.3-12.6 |
| reverse limit + 60 s | 4/8 | 11-14 % | 5-6 % | 1-3 % | 7.1-9.7 |

Decisions:
- **New defaults `max_reverse_speed:=0.05`, `backup_dist:=0.10`** (MPPI
  `vx_min` and the BackUp distance in a generated copy of the stock
  behaviour tree). Reversing was the main source of driving onto ground the
  forward-facing depth camera never saw.
- **60 s memory rejected:** it removes dropped cells but halves goal
  success and accumulates more false lethal cells (stale cells registered
  with older odometry). The earlier single 4/4 run was not representative.
  Memory stays at 15 s.
- Unknown-cell cost stays off (earlier result: no benefit).

## 3. Terrain seeds and Golombek rocks

`tools/generate_mars_terrain.py` now takes `--seed`, `--output-dir`,
`--rocks hand|golombek`, `--cfa`. The default seed without `--output-dir`
reproduces the packaged world byte for byte (checked with `cmp` on all
assets). Other seeds move the craters and ridges and place a Golombek &
Rapp (1997) rock field (F(D) = k exp(-q D), q = 1.79 + 0.152/k, k = 2 %,
diameters 0.15-0.60 m, partly buried, 1.5 m clear around the spawn).
Launch argument `world_dir` loads such a world; ground-truth tools read it
from `COSTMAP_WORLD_DIR`. `tools/pick_goals.py` draws reachable goal routes
from the true heightmap.

| Seed | Height span | Rocks | Traversable area connected to spawn |
|---|---|---|---|
| default (24032020) | 0.823 m | 13 (hand-placed) | 267 m^2 |
| 1 | 0.608 m | 55 | 217 m^2 |
| 2 | 0.678 m | 38 | 242 m^2 |
| 3 | 0.615 m | 36 | 246 m^2 |
| 4 | 0.598 m | 32 | 245 m^2 |
| 5 | 0.713 m | 37 | 242 m^2 |

The packaged default world keeps its 13 hand-placed rocks so that all
earlier results stay comparable; Golombek rocks are used for the seed
worlds (Phase 2).

Seed-world check (seed 3, four goals from `tools/pick_goals.py`): 4/4 goals;
the rover rests 0.0100 m above the heightmap ground at the origin (its
origin sits 0.010 m above the wheel contact, so this is exact); terrain
height error 1.8 cm median; clearly wrong lethal cells 3.9 % of safe
ground; hazard recall 76 % (the small Golombek rocks are harder to see).

## 4. Costmap coverage bug (found while re-capturing report images)

The 0.10 m risk grid was written into the 0.05 m Nav2 costmaps one cell per
grid cell (at its centre), leaving three of every four costmap cells under
the terrain window unset: free in the local costmap, unknown in the global
one. Medium-risk ground therefore had free gaps that MPPI could sample
through. The layer now resamples per costmap cell
(`TerrainRiskLayer::writeGridToCostmap`, two new unit tests).

| Route 1, defaults incl. reverse limit | Goals | Optimizer failures | Arrived on known terrain | Clearly wrong lethal (% of safe) |
|---|---|---|---|---|
| before the fix (2 runs) | 8/8 | 80, 55 | 62 %, 61 % | 5.3, 3.9 |
| **after the fix** (2 runs) | **8/8** | **2, 3** | **90 %, 71 %** | **3.4, 3.0** |

All Phase 1 runs use the fixed layer. Results recorded before this fix
(Phase 0 tables above and in the other results files) were measured with
the sparse coverage; their relative comparisons stand, absolute controller
failure counts do not carry over.

## 5. Ground-truth model correction

The scoring tools treated every rock as a 0.45 m disc around its centre.
They now read each rock's pose and mesh scale from the SDF (footprint
radius = 1.11 x scale): 0.31-0.87 m for the 13 hand-placed rocks, 0.08-0.19
m for the Golombek rocks. Re-scored key bags (clearly wrong lethal cells,
% of safe ground): baseline before the false-lethal fix 8.5 / 8.7 %, with
the fix 4.5 %; recall 88-90 %. The conclusions of
`results/false_lethal_phase0.md` are unchanged.

## 6. Report images

Re-captured with the fixed stack (after the coverage fix) in
`output/report_assets_20261205/`: `live_elevation_risk_grid.png`,
`live_sensor_terrain_costmap.png`, `live_local_costmap.png`. Gazebo
screenshots of the rover still need the GUI and were not re-taken.
