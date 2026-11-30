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
- repeated Gazebo world-pose samples remained fixed at approximately
  `x=-0.000002 m`, `y=0.0 m`, `z=0.147113 m`; and
- in the earlier controlled feature world, five of five matched planner
  requests succeeded in both modes and
- the terrain-aware path reduced measured integrated risk from 0.179 to 0.153
  in the crossing-goal scenario.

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
