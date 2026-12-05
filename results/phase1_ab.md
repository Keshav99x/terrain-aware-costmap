# Phase 1: terrain layer A/B in the Mars world (5 Dec 2026)

Setup: packaged Mars world, headless, all Phase 0 defaults (coverage fix,
false-lethal fix, reverse limit, SLAM odometry prior). Two routes of four
Nav2 goals each (route 1 west/north, route 2 south), 3 runs per condition,
conditions alternated. 72 legs in total.

Conditions:
- **on**: terrain risk layer in the global and local costmaps (default).
- **off**: `risk_enabled:=False`; no obstacle information at all.
- **lidar**: `risk_enabled:=False lidar_obstacles:=True`, i.e. stock Nav2
  costmaps (SLAM static layer + lidar obstacle/voxel layers; filtered scan).

Metrics per leg from `/ground_truth/odom` only (`tools/phase1_metrics.py`):
true terrain risk = min(1, true slope / 11 deg), 1.0 where the robot body
(0.22 m) touches a rock footprint; tilt from the true attitude; slip = 95th
percentile sideways speed. Summary and paired Wilcoxon tests:
`tools/summarize_ab.py` (pairs = same route, leg and run).

## All routes (24 legs per condition; one lidar leg had no ground-truth data, so lidar metrics use 23)

| Condition | Goals reached | Mean true risk | Max true risk | Path on > 11 deg | Max tilt (deg) | Slip p95 (m/s) | Path / straight line | Recoveries per leg | Time per leg (s) |
|---|---|---|---|---|---|---|---|---|---|
| **on** | 22/24 (92 %) | **0.244 ± 0.132** | **0.666 ± 0.260** | **0.0 %** | **9.1 ± 3.7** | **0.015** | 1.37 | 1.6 | 31.4 |
| off | 24/24 (100 %) | 0.292 ± 0.153 | 0.745 ± 0.317 | 1.0 % | 11.8 ± 5.2 | 0.024 | 1.09 | 0.0 | 15.1 |
| lidar (stock) | 17/24 (71 %) | 0.435 ± 0.238 | 0.796 ± 0.284 | 12.5 % | 22.8 ± 38.8 | 0.040 | 1.56 | 0.8 | 31.8 |

Paired differences against "on" (median, Wilcoxon p):

| Metric | off - on | lidar - on |
|---|---|---|
| mean true risk | +0.039 (p = 0.053) | +0.154 (p = 8e-6) |
| max true risk | +0.092 (p = 0.002) | +0.098 (p = 9e-4) |
| path on > 11 deg | +0.000 (p = 0.028) | +0.000 (p = 0.008) |
| max tilt | +2.1 deg (p = 0.001) | +1.8 deg (p = 0.005) |
| slip p95 | +0.011 m/s (p = 0.001) | +0.012 m/s (p = 3e-4) |
| path length | -0.56 m (p = 2e-5) | -0.43 m (p = 0.38) |
| time | -14 s (p = 1e-7) | -3 s (p = 0.71) |

## Per route

| Route | Condition | Goals | Mean true risk | Max tilt (deg) | Path on > 11 deg | Recoveries per leg | Time (s) |
|---|---|---|---|---|---|---|---|
| 1 | on | 12/12 | 0.203 | 8.5 | 0.0 % | 0.0 | 22.5 |
| 1 | off | 12/12 | 0.320 | 10.6 | 0.1 % | 0.0 | 15.7 |
| 1 | lidar | 7/12 | 0.505 | 32.1 | 23.2 % | 1.4 | 39.0 |
| 2 | on | 10/12 | 0.285 | 9.7 | 0.0 % | 3.3 | 40.3 |
| 2 | off | 12/12 | 0.263 | 13.1 | 1.8 % | 0.0 | 14.6 |
| 2 | lidar | 10/12 | 0.359 | 12.7 | 0.9 % | 0.1 | 24.0 |

![Route 1 paths](../docs/images/phase1_route1_paths.png)

## Correction: true success (added later on 5 Dec)

Nav2's SUCCEEDED can be wrong (see `results/phase2_seeds.md`). With
success measured from ground truth (true position within 0.5 m of the
goal): **on 20/24 (83 %), off 23/24 (96 %), lidar 16/23 (70 %)**; true end
distance 0.34 / 0.23 / 0.82 m. On this world the difference on vs off in
true success is not significant (p = 0.18).

## Findings

1. **The terrain layer keeps the rover off hazardous ground.** Compared with
   no terrain information, it lowers the worst terrain on each leg (max
   true risk -0.09), never drives on terrain over the 11 deg limit, and
   reduces tilt (-2.1 deg) and sideways slip. The mean-risk reduction is
   borderline (p = 0.053): most of both routes is gentle.
2. **Stock Nav2 with lidar layers is the unsafe baseline.** It reached 71 %
   of goals, drove 12.5 % of its path on terrain over 11 deg, and in one run
   (route 1, run 1) drove into the large crater, passed 0.17 m from a rock
   edge and **rolled over** (179.9 deg tilt); the remaining legs of that run
   failed. The planar lidar sees the terrain itself and SLAM/obstacle layers
   misrepresent it (see 4 Dec results).
3. **Cost of safety:** with the layer, paths are 24 % longer (1.37 vs 1.09
   of the straight line) and legs take about twice as long (+14 s). On
   route 2 the layer reduced tilt but not mean risk, needed 3.3 recoveries
   per leg and aborted 2 of 12 legs (around (-2.0,-4.0) and (0.5,-0.5),
   where much of the costmap is lethal), while "off" reached all goals.

Limits: one world, two routes, 3 runs per condition; risk is geometric
(slope and rocks) and does not model soil or slip. Phase 2 repeats this on
five generated seed worlds.
