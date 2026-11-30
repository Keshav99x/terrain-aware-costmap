# First Custom Costmap: TestZoneLayer

This milestone adds a small, understandable Nav2 plugin before attempting a
novel research algorithm. The plugin places a virtual circular obstacle in the
global costmap. Nothing physical appears in Gazebo at that location: the circle
exists only in Nav2's internal navigation grid.

## Why this is useful

The experiment separates two ideas:

- Gazebo obstacles are physical objects detected by the simulated lidar.
- Costmap zones are navigation knowledge that can exist without a sensor seeing
  a physical object.

That distinction is the basis for keep-out zones, semantic hazards, terrain
risk, stale-obstacle memory, and uncertainty-aware navigation.

## How the layer is composed

The global costmap now runs these layers in order:

```text
SLAM map -> live laser obstacles -> TestZoneLayer -> inflation -> planner
```

`TestZoneLayer` writes a cost of 254 inside its circle. Nav2 defines 254 as a
lethal obstacle, so the global planner must not route through it. The inflation
layer runs afterward and creates a safety gradient around the virtual obstacle.

## Run it

From the project directory:

```bash
source setup_project.bash
source install/setup.bash
ros2 launch costmap_research_bringup test_zone_simulation.launch.py \
  headless:=False use_rviz:=True
```

The default virtual zone is centered at `(1.0, 0.5)` metres in the `map` frame,
has a radius of `0.5` metres, and has lethal cost `254`.

Change one property at launch time:

```bash
ros2 launch costmap_research_bringup test_zone_simulation.launch.py \
  headless:=False use_rviz:=True center_x:=1.5 center_y:=0.0 radius:=0.8
```

To run the same arena without the virtual zone for a controlled comparison:

```bash
ros2 launch costmap_research_bringup test_zone_simulation.launch.py \
  headless:=False use_rviz:=True zone_enabled:=False
```

## What to do in RViz

1. Drive the robot around briefly so SLAM maps the arena.
2. Find the circular lethal region and its inflated coloured bands near
   `(1.0, 0.5)`.
3. Send a Nav2 goal whose straight-line route would cross the circle.
4. Watch the global path bend around the virtual obstacle.
5. Restart with `zone_enabled:=False` and send the same goal.
6. Record whether the path changes and how its length and clearance change.

The zone center may initially be hidden in unknown space. It becomes easier to
interpret after the surrounding arena has been mapped.

## Inspect one cell numerically

While the simulation is running, open a second project terminal and run:

```bash
source setup_project.bash
source install/setup.bash
python3 tools/inspect_costmap_cell.py --x 1.0 --y 0.5
```

A reported cost of `254` confirms that the requested world coordinate is a
lethal cell in the live global costmap.

## Read the implementation in this order

1. `test_zone_layer.hpp` defines the plugin interface and its four parameters.
2. `onInitialize()` reads and validates those parameters.
3. `updateBounds()` tells Nav2 the smallest rectangle that may change.
4. `updateCosts()` checks grid-cell centers and marks those inside the circle.
5. `plugins.xml` makes the C++ class discoverable by Nav2.
6. `test_zone_simulation.launch.py` inserts the plugin before inflation.
7. `test_zone_layer.cpp` tests marking, disabling, cost preservation, bounds,
   and plugin loading.

## Next research step

Once the enabled/disabled navigation comparison is recorded, replace the fixed
circle with data-driven cost. A strong next version is a decaying hazard-memory
layer: recently observed obstacles remain expensive for a configurable time,
then fade if they are not observed again. That creates a measurable bridge from
this learning plugin to a novel uncertainty-aware costmap project.
