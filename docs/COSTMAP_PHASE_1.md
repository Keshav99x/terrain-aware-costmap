# Costmap Phase 1: Learn the Existing Layers

The first engineering goal is not to replace Nav2's costmap. It is to understand
and measure the released implementation before writing a custom plugin.

## What is currently running

Both costmaps are grids made of 0.05 m by 0.05 m cells.

### Global costmap

Frame: `map`

Layers, in order:

1. `static_layer` copies the occupancy map produced by SLAM.
2. `obstacle_layer` marks and clears obstacles using current sensor data.
3. `inflation_layer` adds a graded safety field around obstacles.

The global planner searches this costmap to choose a route through the whole
mapped environment.

### Local costmap

Frame: `odom`

Size: 3 m by 3 m, rolling with the robot.

Layers, in order:

1. `voxel_layer` receives `/scan` and maintains nearby obstacle information.
2. `inflation_layer` adds the local safety field used during path following.

The controller uses this costmap to react to nearby obstacles while driving.

## Baseline inflation settings

```text
inflation_radius: 0.70 m
cost_scaling_factor: 3.0
```

`inflation_radius` controls how far a safety cost extends from an obstacle. It
does not make the physical robot larger. A larger radius encourages paths with
more clearance, but may make narrow passages appear unusable.

## Experiment 1: Inflation radius

Keep every other setting unchanged and test these values:

```text
0.35 m  smaller safety field
0.70 m  baseline
1.00 m  larger safety field
```

For every value:

1. Set the value with `./tools/set_inflation_radius.bash VALUE`.
2. In RViz, observe how far the coloured bands extend from obstacles.
3. Send the same start-to-goal navigation request.
4. Record whether a path was found, the time taken, recoveries, and your visual
   estimate of obstacle clearance.
5. Return to `0.70` after the experiment.

Change only one variable at a time. If the start, goal, world, or another
parameter changes, the comparison is no longer controlled.

## Route toward a custom costmap

After this experiment:

1. Repeat the method for `cost_scaling_factor`.
2. Inspect marking and clearing in the obstacle/voxel layers.
3. Create a minimal C++ costmap plugin that marks a known test region.
4. Add tests and compare it with the released layers.
5. Evolve that plugin into the uncertainty- and persistence-aware research
   layer only after its simple behavior is verified.

