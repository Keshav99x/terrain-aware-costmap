# Live Elevation Based Terrain Risk Layer

The project now derives graded Nav2 terrain cost from the simulated depth
camera in a generated cratered and rock-populated Mars-like heightfield. The
original static circle remains available through
`terrain_source:=static` for regression checks, but the default launch uses the
live grid pipeline.

## Data path

1. Gazebo publishes a 320 by 240 depth point cloud at about 5 Hz.
2. `ros_gz_bridge` exposes it as `/terrain/depth/points`.
3. `terrain_elevation_mapper` transforms points into `map`, filters them, and
   updates a persistent 0.10 m elevation memory.
4. A robot-centred 80 by 60 cell window is published on
   `/terrain/risk_grid`.
5. `TerrainRiskLayer` merges fresh risk values into the Nav2 global costmap
   before the inflation layer.

The mapper also publishes `/terrain/elevation_grid` as PointCloud2 with the
fields `x`, `y`, `z`, `slope`, `roughness`, `step_height`, `confidence`,
`risk`, and `age`. `/terrain/diagnostics` reports point counts, cell counts,
feature maxima, confidence, cloud age, and transform failures.

## Terrain model

Depth points are aggregated per world-indexed elevation cell. New cell batches
update the stored mean and variance with an exponential correction factor. A
local least-squares plane supplies slope; RMS plane residual supplies
roughness; and the neighbourhood elevation range supplies step height.

Confidence combines three terms:

- saturation with accepted sample count;
- local neighbourhood coverage; and
- exponential decay with the cell's own observation age.

Cells older than the stale timeout are removed. This provides persistent but
revisable hazard memory.

The risk model normalizes slope by 30 degrees, roughness by 0.20 m, and step
height by 0.20 m. Default geometric weights are 0.45, 0.35, and 0.20. Geometry
contributes 75 percent of risk and uncertainty contributes 25 percent.

Since 4 December 2026 the launch passes `min_elevation:=-0.60` and
`max_elevation:=0.80` to the mapper so crater floors and rims inside the
Mars world are not discarded as outliers.

## Run the live demonstration

```bash
source setup_project.bash
colcon build --symlink-install --packages-up-to costmap_research_bringup
source install/setup.bash
ros2 launch costmap_research_bringup terrain_risk_simulation.launch.py \
  headless:=False use_rviz:=True
```

Inspect the live pipeline in another sourced terminal:

```bash
ros2 topic hz /terrain/depth/points
ros2 topic echo /terrain/diagnostics --once
ros2 topic echo /terrain/elevation_grid --once --field fields
ros2 lifecycle get /planner_server
```

Capture the terrain grid and Nav2 costmap:

```bash
python3 tools/capture_terrain_grid_png.py \
  --output output/report_assets/live_elevation_risk_grid.png
python3 tools/capture_costmap_png.py \
  --output output/report_assets/live_sensor_terrain_costmap.png
```

## Repeated planner benchmark

```bash
python3 tools/run_planning_benchmark.py \
  --label live_demo \
  --start 0.0,0.0 \
  --goal 3.5,0.8 \
  --repetitions 5
```

The tool records success, Nav2 planning time, wall time, path length, sampled
risk, maximum risk, and integrated risk as JSON and CSV in
`output/benchmarks`.

For the control, restart the launch with `risk_enabled:=False` and run the same
benchmark under another label. The mapper continues publishing risk so the
control path can be scored against the same type of terrain evidence.

## Verified result from 21 October 2026

- 76,800 input points and 1,834 accepted points in the corrected Mars-world frame;
- 337 stored elevation cells and 308 valid descriptor cells;
- maximum slope 63.45 degrees, roughness 0.041 m, and step 0.289 m;
- maximum risk 0.688 and mean confidence 0.763;
- 16 automated tests passed;
- the planner server reached lifecycle state `active`;
- the rover pose of `z=0.147113 m` reported at the time was later found to be
  a heightfield misalignment artefact (see `MARS_TERRAIN_PORT.md`, fixed on
  4 December 2026); and
- in the earlier controlled feature world, five of five matched planner
  requests succeeded in both modes and
- the terrain-aware path reduced measured integrated risk from 0.179 to 0.153
  in the crossing-goal scenario.

## Uneven-terrain fixes (4 December 2026)

A headless reproduction with simulator ground truth found four separate
problems behind the rover "sliding sideways" and getting "stuck":

| Problem | Evidence | Fix |
|---|---|---|
| Planar odometry: DiffDrive odom has z, roll and pitch always 0, so the camera is placed at the wrong height and tilt on slopes | odom -> base_footprint z stayed 0 while true pitch reached 10 deg | `robot_localization` 3-D EKF (`config/ekf_3d_odometry.yaml`) fuses wheel body velocity and IMU roll/pitch/rates; height comes from integrating velocity through the attitude. `odometry_source:=imu_ekf` (default). Height error vs ground truth: 1.1 cm median, 2.9 cm max over 12.6 m. |
| Broken IMU: `nav2_minimal_tb3_sim`'s SDF declares `imu_link` with no joint, so the IMU is a separate free-falling body (identity orientation, ~0 rate, ~0 acceleration) | IMU orientation w = 1.0 and acceleration ~0 for a whole run | The launch writes a robot override that attaches `imu_link` with a fixed joint (base_link + 0.068 m) and negligible mass. |
| Real sideways creep: the stock wheels use force-dependent lateral slip (`slip1 = 0.035` along the axle), so gravity pushes the robot sideways on slopes | Ground-truth lateral speed up to 0.28 m/s; 18 % of moving samples above 5 cm/s | `wheel_lateral_slip:=0.0` (default) in the override. Samples above 5 cm/s dropped to 0.6 %. |
| Fake walls: the planar lidar (0.13 m high) hits the ground whenever the robot pitches or terrain rises. SLAM Toolbox and the obstacle layers record those hits as walls | 61-85 % of occupied `/map` cells had no rock nearby; the robot was boxed in by a lethal ring | `terrain_scan_filter.py` drops returns within 7 cm of the mapped surface (`/scan_filtered`, used by SLAM). By default the costmaps no longer use lidar at all (`lidar_obstacles:=False`); both costmaps use the terrain layer, as Mars rover autonomy uses stereo height maps. |

The terrain layer itself also changed:

- **Measured robot limits become lethal.** Gazebo ramp and step trials on
  the terrain friction showed the TurtleBot climbs 10 deg but fails 15 deg
  (chassis approach angle about 11 deg) and mounts 1 cm but not 2 cm steps.
  Cells steeper than `lethal_slope_degrees` (11) or with a plane-fit
  residual range above `lethal_step_height` (0.02 m, about a 4.5 cm sharp
  edge) get risk 1.0. The soft slope normalisation also uses 11 deg.
- **Local costmap.** The layer now transforms the risk grid into the
  costmap's own frame, so it also runs in the controller's `odom`-frame local
  costmap.
- **Ground truth.** An OdometryPublisher on the robot publishes
  `/ground_truth/odom` (true 3-D world pose, off `/tf`) for evaluation.

![Old vs new stack](images/uneven_terrain_ab_paths.png)

Reproduce with `tools/run_nav_trial.bash`, `tools/analyze_nav_bag.py` and
`tools/plot_nav_runs.py`; robot limits with `tools/measure_robot_capability.py`.

Result on the same goal (-6.86, -2.95): the stock stack ended 7.87 m from the
goal, boxed in by lidar walls near the start; the new stack reached 3.21 m and
stopped because the goal lies inside terrain steeper than the robot's limit.
Remaining issue: SLAM Toolbox's map -> odom correction still jumps up to about
1.1 m on this terrain, which is what looks like sideways teleporting in RViz.
That is a SLAM localization problem (the adaptive SLAM work in `project.md`).

## Stuck-rover fixes (4 December 2026, evening)

With the GUI running, Nav2 goals were aborted within about a second, or the
rover sat in place cycling through recoveries. Two separate causes were found
and fixed (both are launch arguments):

| Problem | Evidence | Fix |
|---|---|---|
| map -> odom stamped in the past. SLAM Toolbox stamps it at (last scan + `transform_timeout`); with the 5 Hz lidar the stock 0.2 s covers exactly one scan period, so any scan latency leaves the transform behind the clock | User GUI run: 7 of 8 goals aborted with "extrapolation into the future ... [map] to [odom]" / "Unable to transform goal pose into costmap frame". Headless probe: the stamp was in the past 25.5 % of the time even when idle | `slam_transform_timeout:=0.5` (default). Stamp now always ahead of the clock (minimum margin 167 ms while driving, 7,000 samples). AMCL future-dates by 1.0 s by default. |
| Terrain memory corrupted by SLAM jumps. The elevation memory was stored in `map`, so each map -> odom correction (SLAM pose was 0.5 m / 24 deg off ground truth) laid new depth points over old ones in a different place, creating false steps and slopes, which the capability limits made lethal | 122 of 125 lethal cells were on terrain truly under 11 deg; mapped height error vs the true heightmap 5.8 cm median, 25 cm p90; controller "Optimizer fail to compute path" 132 times; spin and backup "Collision Ahead" | `terrain_frame:=odom` (default): the mapper and scan filter work in the continuous 3-D EKF frame; the risk layer transforms the grid into each costmap's frame. |

Same four goals, headless, one run per configuration:

| | map frame, 0.2 s (old) | odom frame, 0.2 s | odom frame, 0.5 s (new defaults) |
|---|---|---|---|
| Goals succeeded | 3 / 4 | 3 / 4 | **4 / 4** |
| "Optimizer fail to compute path" | 132 | 26 | 49 |
| "Controller patience exceeded" | 20 | 4 | 7 |
| Mapped height error, median / p90 | 5.8 / 25 cm | 1.4 / 3.9 cm | 0.7 / 2.1 cm |
| Lethal cells within 1 m of the robot | 58 % | 14 % | 2 % |
| map -> odom stamp in the past (idle) | 25.5 % | not measured | 0 % |

Caveats: one run per configuration (simulation timing varies); the TF race
could not be triggered headless (it needs the GUI/RViz load), so its fix is
verified by the stamp margin, not by a GUI goal count. Remaining false
lethal cells are mostly 3-5 m away (depth noise at range). SLAM itself is
unchanged and still has metre-scale map -> odom errors, which now only
affects where the global plan and goal are placed in the map, not the
terrain geometry.

## False lethal cells (5 December 2026)

Scored against the true heightmap and rocks (`tools/lethal_accuracy.py`),
about 9 % of safe ground was marked lethal far from any real hazard. 91 % of
those cells came from the step (residual range) limit on sparse cells
(median 88 depth samples). The step limit now needs at least
`lethal_step_min_samples` (100) samples and is 0.03 m (about a 6.7 cm sharp
edge); the slope limit is not gated, because gating it removed real
hazards. Result: clearly wrong lethal cells about 5 % of safe ground, hazard
recall about 90 %, far fewer controller failures. Details and the memory /
unknown-cost retests: `results/false_lethal_phase0.md`.

## Costmap coverage fix and Phase 0 completion (5 December 2026)

- **Full costmap coverage.** The risk grid has 0.10 m cells and the Nav2
  costmaps 0.05 m cells. The layer used to write one costmap cell per grid
  cell (its centre), so three of every four costmap cells under the terrain
  window were never set (free in the local costmap, unknown in the global
  one); lethal areas only looked solid because of inflation. The layer now
  samples per costmap cell (`TerrainRiskLayer::writeGridToCostmap`): each
  costmap cell in the update bounds is transformed into the grid frame and
  takes the covering grid cell's cost. Unit tests cover full coverage and a
  rotated grid frame.
- **Reversing onto unseen ground.** The depth camera faces forward; most
  never-observed ground the robot drove on came from reversing.
  `max_reverse_speed:=0.05` (MPPI `vx_min`) and `backup_dist:=0.10` (the
  BackUp recovery, in a generated copy of the stock behaviour tree) are the
  new defaults.
- **Startup reliability.** `bringup_watchdog.py` activates SLAM Toolbox if a
  lost lifecycle reply left it inactive.
- **Terrain seeds.** `tools/generate_mars_terrain.py --seed N --output-dir
  DIR` and launch argument `world_dir`; Golombek rock fields.

Details and measurements: `results/phase0_completion.md`.

Note: the Gazebo world is the generator's terrain mirrored in y. A feature
the generator places at (x, y) appears in the world at (x, -y); for example
the large crater is at world (-4.2, 2.8).

## Simulator frame convention

The Gazebo bridge labels the point cloud as `camera_depth_frame`, but this
model's XYZ data uses the x-forward `camera_link` convention. The launch sets
`sensor_frame_override:=camera_link`. This was validated from live spatial
bounds and cell-neighbour density. Clear the override when using a sensor whose
message frame correctly describes its coordinate convention.

## Remaining research extensions

The earlier prerequisites and the Mars-like world port are complete. Future
work is experimental expansion: recorded-bag A/B replay, multiple terrain
seeds, a rover calibrated for Martian gravity, robot-specific stability limits,
semantic fusion, real depth-camera calibration, and closed-loop rover trials.
