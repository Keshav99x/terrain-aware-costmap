# Terrain-Aware Costmap for ROS 2 Nav2

A live, depth-camera-driven terrain-risk layer for the Nav2 global costmap.
The robot builds a persistent elevation map from its depth sensor, estimates
**slope, roughness, step height, and confidence** for every cell, and feeds a
graded risk cost into Nav2 so the planner can route around hazardous ground,
not just around obstacles.

Built and tested on **ROS 2 Jazzy**, **Nav2**, **SLAM Toolbox**, and
**Gazebo Harmonic**, in a procedurally generated Mars-like world.

<p align="center">
  <img src="docs/images/mars_world.jpg" height="360" alt="Generated Mars-like world in Gazebo Harmonic">
  <img src="docs/images/rover_on_terrain.png" height="360" alt="TurtleBot 3 Waffle on the generated terrain">
</p>

## Why

A standard Nav2 costmap knows two things: occupied or free. On rough terrain a
collision-free path can still cross a 60° crater wall, a 0.3 m step, or ground
that was seen once from far away. This project adds that missing information to
the costmap through a standard Nav2 plugin, so any Nav2 planner benefits
without modification.

## How it works

![Live terrain-risk data path](docs/images/architecture.png)

1. **Depth input.** Gazebo publishes a 320×240 depth point cloud at ~5 Hz,
   bridged to ROS as `/terrain/depth/points`.
2. **Elevation memory** (`terrain_elevation_mapper`). Points are transformed
   into the SLAM `map` frame, filtered by range and height, and aggregated into
   world-indexed 0.10 m cells. Re-observed cells are corrected with an
   exponential update of mean and variance, so new evidence can revise old
   geometry.
3. **Cell descriptors** (`TerrainGridModel`). For each cell, a least-squares
   plane is fitted over its 3×3 neighbourhood:
   - **slope** from the plane gradient,
   - **roughness** from the RMS plane residual plus stored variance,
   - **step height** from the neighbourhood elevation range,
   - **confidence** = sample saturation × neighbourhood coverage × exponential
     age decay. Cells unseen for 15 s are pruned.
4. **Risk fusion.**

   ```text
   geometry = (0.45·slope/30° + 0.35·roughness/0.20 m + 0.20·step/0.20 m)   each term clamped to [0, 1]
   risk     = 0.75·geometry + 0.25·(1 − confidence)
   ```

   Low confidence raises risk, so poorly observed ground is treated with caution.
5. **Nav2 integration** (`TerrainRiskLayer`). A robot-centred 80×60 risk grid is
   published as an `OccupancyGrid` and merged into the global costmap *before*
   the inflation layer. Risk maps to cost 0–252; risk ≥ 0.90 becomes lethal
   (254). Existing higher costs are never lowered, and grids older than 2 s are
   ignored.

| Live terrain-risk grid | Nav2 global costmap after fusion |
|---|---|
| ![Risk grid](docs/images/terrain_risk_grid.png) | ![Costmap](docs/images/nav2_costmap_with_terrain.png) |

All weights, limits, and time constants are launch arguments.

## Results

**Live Mars-world snapshot** (single stationary view):

| Metric | Value |
|---|---|
| Depth points in / accepted | 76,800 / 1,834 |
| Elevation cells stored / published | 337 / 308 |
| Max slope / roughness / step | 63.5° / 0.041 m / 0.289 m |
| Max risk / mean confidence | 0.688 / 0.763 |
| Transform failures | 0 |

**Matched planning A/B** (NavFn, same start, goal, and terrain grid; layer off
vs. on; recorded in an earlier controlled feature world, before the Mars port):

| Metric | Layer off | Layer on | Change |
|---|---|---|---|
| Success | 5/5 | 5/5 | — |
| Path length | 3.875 m | 3.809 m | −1.7 % |
| Integrated terrain risk | 0.179 | 0.153 | **−14.5 %** |
| Max sampled risk on path | 0.44 | 0.29 | −34 % |

![Planning A/B comparison](docs/images/planning_ab_comparison.png)

Raw per-trial data is in [`results/benchmarks/`](results/benchmarks).
The planner is deterministic for a fixed map, so the five repeats are identical;
this is one scenario, not a statistical study.

**Tests:** 15 GoogleTest cases cover the plugins (marking, bounds, disable mode,
cost preservation, pluginlib loading), risk fusion (monotonicity, confidence,
lethal threshold), plane geometry (known slope, roughness, step), and temporal
behaviour (age decay, online correction, pruning).

## Repository layout

```text
.
├── setup_project.bash                 # source in every terminal
├── src/
│   ├── test_zone_layer/               # C++: costmap plugins + elevation mapper
│   │   ├── include/test_zone_layer/
│   │   ├── src/
│   │   │   ├── terrain_elevation_mapper.cpp   # depth cloud -> elevation + risk grid
│   │   │   ├── terrain_grid.cpp               # TerrainGridModel: plane fit, confidence, decay
│   │   │   ├── terrain_risk_layer.cpp         # Nav2 plugin: risk grid -> costmap
│   │   │   └── test_zone_layer.cpp            # first plugin: fixed lethal zone
│   │   ├── test/test_zone_layer.cpp           # GoogleTest suite
│   │   └── plugins.xml
│   └── costmap_research_bringup/      # launch files, world, generated models
│       ├── launch/
│       ├── worlds/
│       └── models/{mars_terrain,mars_rocks}/
├── tools/                             # terrain generator, benchmark, capture, inspection
├── docs/                              # design notes and figures
└── results/                           # recorded benchmark and experiment data
```

## Getting started

### Requirements

Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic installed from binaries:

```bash
sudo apt install ros-jazzy-desktop ros-dev-tools ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-ros-gz \
  ros-jazzy-nav2-minimal-tb3-sim
```

`tools/check_environment.bash` checks that everything is present. Use the
system Python; do not mix a Conda environment with the binary ROS install.

### Build and test

```bash
source setup_project.bash
colcon build --symlink-install
colcon test --packages-select test_zone_layer
colcon test-result --verbose
source install/setup.bash
```

### Run the terrain-aware simulation

```bash
ros2 launch costmap_research_bringup terrain_risk_simulation.launch.py \
  headless:=False use_rviz:=True
```

This starts Gazebo with the Mars-like world, the depth bridge, SLAM Toolbox,
Nav2, the elevation mapper, and `TerrainRiskLayer`. Useful variants:

```bash
# control run: mapper still publishes risk, costmap ignores it
ros2 launch costmap_research_bringup terrain_risk_simulation.launch.py risk_enabled:=False

# static mode: a fixed circular risk region instead of live sensing
ros2 launch costmap_research_bringup terrain_risk_simulation.launch.py terrain_source:=static
```

Inspect the live pipeline from another sourced terminal:

```bash
ros2 topic hz /terrain/depth/points
ros2 topic echo /terrain/diagnostics --once
python3 tools/capture_terrain_grid_png.py --output output/risk_grid.png
python3 tools/capture_costmap_png.py --output output/costmap.png
python3 tools/inspect_costmap_cell.py --x 1.0 --y 0.5
```

### Benchmark planning

```bash
python3 tools/run_planning_benchmark.py --label live --start 0.0,0.0 --goal 3.5,0.8 --repetitions 5
# relaunch with risk_enabled:=False, then:
python3 tools/run_planning_benchmark.py --label control --start 0.0,0.0 --goal 3.5,0.8 --repetitions 5
python3 tools/summarize_planning_benchmarks.py \
  --control output/benchmarks/planning_control.json \
  --live output/benchmarks/planning_live.json \
  --output-json output/benchmarks/summary.json \
  --output-png output/benchmarks/summary.png
```

The benchmark calls Nav2's `ComputePathToPose` action and records success,
planning time, path length, and terrain risk integrated along the path.

### Regenerate the Mars world

```bash
python3 tools/generate_mars_terrain.py
```

Produces a deterministic (fixed seed) 513×513 heightfield, diffuse and normal
textures, and a rock mesh. The world is 18 m × 18 m with craters, rims,
ridges, a step region, 13 collision rocks, and a flat landing zone at the
origin. All assets are generated by this project; no third-party terrain assets
are included.

## Other launch files

| Launch file | Purpose |
|---|---|
| `study_simulation.launch.py` | Baseline Nav2 + SLAM Toolbox TurtleBot 3 simulation |
| `test_zone_simulation.launch.py` | Adds `TestZoneLayer`, a configurable virtual lethal circle |
| `terrain_risk_simulation.launch.py` | Full live terrain-risk pipeline in the Mars-like world |

## Limitations

- Risk is purely geometric: no soil type, wheel slip, or sinkage model.
- One generated terrain seed; the rover has not yet driven closed-loop trials
  across the Mars world, and the planning A/B predates the Mars port.
- Earth gravity is used because the stock TurtleBot 3 is tuned for it.
- SLAM Toolbox is used unmodified. Adaptation happens in the elevation memory,
  confidence model, and costmap fusion, not inside SLAM.
- Gazebo labels the depth cloud `camera_depth_frame`, but its data follows the
  `camera_link` convention; the launch sets `sensor_frame_override:=camera_link`.

## Roadmap

- Record a Mars-world rosbag and replay it for layer-on/off A/B tests.
- Evaluate across multiple terrain seeds and closed-loop navigation runs.
- Adaptive SLAM parameter switching driven by scan-match residual and pose
  covariance.
- Semantic terrain classes and proprioceptive slip feedback.
- A rover model tuned for Martian gravity (3.711 m/s²).

## Documentation

- [docs/START_HERE.md](docs/START_HERE.md): system overview and transform chain
- [docs/COSTMAP_PHASE_1.md](docs/COSTMAP_PHASE_1.md): baseline costmap study
- [docs/TEST_ZONE_LAYER.md](docs/TEST_ZONE_LAYER.md): the first custom plugin
- [docs/TERRAIN_RISK_LAYER.md](docs/TERRAIN_RISK_LAYER.md): live terrain pipeline in detail
- [docs/MARS_TERRAIN_PORT.md](docs/MARS_TERRAIN_PORT.md): Mars-like world generation

## References

1. P. Papadakis, "Terrain traversability analysis methods for unmanned ground vehicles: A survey," *Eng. Appl. of AI*, 2013.
2. T. Miki et al., "Elevation Mapping for Locomotion and Navigation using GPU," arXiv:2204.12876, 2022.
3. G. Hedrick, N. Ohi, Y. Gu, "Terrain-Aware Path Planning and Map Update for Mars Sample Return Mission," *IEEE RA-L*, 2020.
4. J. Carsten et al., "Global Path Planning on Board the Mars Exploration Rovers," *IEEE Aerospace Conf.*, 2007.
5. Q. Bi et al., "TMPU: A Framework for Terrain Traversability Mapping and Planning in Uneven and Unstructured Environments," *CCC*, 2023.
6. R. Zhou et al., "MarsSim: A High-Fidelity Physical and Visual Simulation for Mars Rovers," *IEEE TAES*, 2023.

## Author

**Keshav Krishnan**. Design project (EEE F376), BITS Pilani, Hyderabad Campus,
under the supervision of Prof. Joyjit Mukherjee.

## License

[Apache License 2.0](LICENSE)
