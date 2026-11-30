# MarsSim Inspired Gazebo Harmonic Terrain Port

This project now runs its live elevation and terrain-risk pipeline in an
18 by 18 metre Mars-like world rather than the original flat box arena. The
design follows the digital terrain model plus populated rock-field architecture
described by MarsSim, but the implementation targets ROS 2 Jazzy and Gazebo
Harmonic.

## Clean implementation and provenance

The referenced MarsSim repository is a ROS 1 and Gazebo Classic project. Its
package metadata contains a placeholder licence and the repository does not
provide a usable licence file. No MarsSim terrain, texture, or rock asset is
redistributed here. `tools/generate_mars_terrain.py` creates every terrain asset
owned by this project from a deterministic numeric seed.

Generated files include:

- a 513 by 513 8-bit Gazebo-safe heightfield with approximately 4.7 mm vertical resolution;
- a 1024 by 1024 diffuse texture;
- a 1024 by 1024 normal map;
- a low-poly rock OBJ with per-vertex normals; and
- JSON metadata containing the seed, dimensions, elevation range, and
  provenance statement.

## Physical world

`models/mars_terrain/model.sdf` uses the generated heightfield for both visual
and collision geometry. The heightfield contains crater bowls and rims,
multi-scale roughness, ridges, and a forward step region. A blended flat landing
zone surrounds the origin so the stock TurtleBot can settle without sliding.

`models/mars_rocks/model.sdf` places thirteen collision-enabled rock instances
across the world. The rock mesh contains explicit normals because Gazebo
Harmonic's physics loaders reject collision meshes whose normal count does not
match their vertices.

## Run

```bash
source setup_project.bash
colcon build --symlink-install --packages-up-to costmap_research_bringup
source install/setup.bash
ros2 launch costmap_research_bringup terrain_risk_simulation.launch.py \
  headless:=False use_rviz:=True
```

The launch adds the installed model directory to `GZ_SIM_RESOURCE_PATH`, starts
the world, places the robot at the centre of the landing zone, bridges the depth
cloud, starts the elevation mapper, and inserts `TerrainRiskLayer` into Nav2.

## Verified behaviour

The final runtime check observed 76,800 depth points, 1,834 accepted points,
337 stored cells, 308 published descriptor cells, maximum slope 63.45 degrees,
0.041 m roughness, 0.289 m step height, and 0.688 maximum risk. The Nav2 planner
was active. Two Gazebo world-pose samples remained identical at approximately
`x=-0.000002 m`, `y=0.0 m`, `z=0.147113 m`, confirming that the corrected origin spawn did not
slide on the terrain.

## Scope limitation

Earth gravity remains enabled because the stock TurtleBot controller and wheel
contact parameters are calibrated for it. This is a Mars-like perception and
planning environment, not a validated Mars regolith or reduced-gravity dynamics
model. A future rover-specific model should be retuned at 3.711 metres per
second squared and validated for slip, sinkage, and tip-over behaviour.
