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

- a 513 by 513 8-bit heightfield that spans the full 0-255 range (about 3.2 mm
  vertical resolution over the 0.82 m relief);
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

## Heightfield alignment (fixed 4 December 2026)

Gazebo Harmonic's DART collision heightfield ignores the SDF `<pos>` element
and scales pixel values by the brightest pixel in the image, while Ogre2
rendering applies `<pos>` and scales by 255. The earlier model used
`<pos>0 0 -0.5</pos>` and an image spanning only pixels 43-218. The rover
therefore spawned about 0.46 m inside the collision surface and appeared about
14 cm above the rendered surface. The earlier "resting at z=0.147 m" result was
this artefact, not true contact.

The generator now writes a full-range image, sets the heightmap `<size>` z to
the real relief (0.8226 m), and uses no `<pos>`. The terrain occupies world
z from 0 to 0.8226 m. The rock field is shifted up by the same offset
(`world_z_offset_metres` in `terrain_metadata.json`), and the launch file reads
`spawn_z_metres` (ground at origin + 0.02 m) instead of a hard-coded height.

## Verified behaviour (4 December 2026)

- The rover settles at z = 0.3068 m, equal to ground at origin (0.2968 m) plus
  the TurtleBot's 0.010 m wheel offset.
- While driving under Nav2 goals, wheel-to-ground gap stayed within 1 mm with
  roll about 3 deg. A separate scripted drive of more than 8 m across crater
  rims stayed within 1 cm with roll and pitch up to 11 deg.
- With the wider mapper height window (-0.60 to 0.80 m), the mapper accepted
  3,850-6,190 of 76,800 points per frame and stored up to about 3,700 cells.
- Known limitation: small, fast objects rolling on steep slopes can still
  tunnel through DART's heightfield (3 of 12 test spheres dropped from 1.2 m).

## Scope limitation

Earth gravity remains enabled because the stock TurtleBot controller and wheel
contact parameters are calibrated for it. This is a Mars-like perception and
planning environment, not a validated Mars regolith or reduced-gravity dynamics
model. A future rover-specific model should be retuned at 3.711 metres per
second squared and validated for slip, sinkage, and tip-over behaviour.
