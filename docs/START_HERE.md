# Start Here

This workspace is a learning laboratory for ROS 2 Jazzy, SLAM Toolbox, Nav2
costmaps, and Gazebo Harmonic. The first goal is a reproducible baseline. Novel
costmap behavior comes only after that baseline has measurements.

The baseline study is complete and the first custom plugin is now available.
After reviewing this page, continue with [TEST_ZONE_LAYER.md](TEST_ZONE_LAYER.md).
The research-derived graded-cost extension and its live demonstration are in
[TERRAIN_RISK_LAYER.md](TERRAIN_RISK_LAYER.md).
The generated Mars-like heightfield and rock-world adaptation is documented in
[MARS_TERRAIN_PORT.md](MARS_TERRAIN_PORT.md).

## What each subsystem owns

1. Gazebo Harmonic simulates the robot, sensors, obstacles, and physics.
2. The ROS-Gazebo bridge carries selected messages between Gazebo and ROS 2.
3. Odometry estimates short-term motion and provides `odom -> base_link`.
4. SLAM Toolbox consumes scans and odometry, publishes `/map`, and provides
   `map -> odom` while mapping.
5. The Nav2 global costmap represents long-range traversability.
6. The Nav2 local costmap combines recent sensor data in a rolling window.
7. The planner finds a path; the controller converts it into velocity commands.

The transform chain must remain connected:

```text
map -> odom -> base_link -> laser
                         -> imu_link
                         -> camera_link
```

## First session

From the repository root:

```bash
source setup_project.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch costmap_research_bringup study_simulation.launch.py
```

For graphical inspection, use:

```bash
ros2 launch costmap_research_bringup study_simulation.launch.py \
  headless:=False use_rviz:=True
```

In a second terminal, source the project again and inspect:

```bash
ros2 node list
ros2 topic list
ros2 topic info /scan
ros2 topic hz /scan
ros2 topic echo /odom --once
ros2 run tf2_tools view_frames
```

## Learning gates

Do not move to the next gate until the current statement is true.

1. **ROS graph:** I can name the publishers and subscribers for `/scan`,
   `/odom`, `/map`, `/tf`, and `/cmd_vel`.
2. **Transforms:** I can explain which component publishes every edge in the
   `map -> odom -> base_link -> laser` chain.
3. **SLAM:** I can cause and diagnose map distortion using controlled sensor or
   odometry changes.
4. **Costmaps:** I can explain marking, clearing, inflation, unknown space, the
   robot footprint, and the difference between local and global costmaps.
5. **Experiments:** I can change one parameter at a time and collect repeatable
   outcome metrics.
6. **Plugin:** I can load the custom `TestZoneLayer`, explain how it changes the
   master costmap, and compare navigation with the layer enabled and disabled.
7. **Live terrain:** I can trace `/terrain/depth/points` through the elevation
   mapper, explain slope, roughness, step, confidence, and temporal decay, and
   reproduce the enabled-versus-disabled planning benchmark.
8. **Mars world:** I can explain how the generated heightfield, textures, rock
   collisions, landing zone, and Gazebo resource path form the live world.

## Experiment discipline

Every experiment should record the Git revision, parameter file, world, random
seed, rosbag, outcome metrics, and a short conclusion. Never compare two
approaches while silently changing the world, controller, robot footprint, or
sensor configuration.
