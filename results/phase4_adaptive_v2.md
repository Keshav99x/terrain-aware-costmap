# Phase 4, version 2: odometry-side checks and scan-trusting SLAM (5 Dec 2026)

Follows `results/phase4_adaptive_v1.md`; design notes in `docs/ADAPTIVE_SLAM.md`.

## 1. Scan-to-scan ICP as an odometry check (offline, rejected)

`scan_icp.py` registers the scan against the one 1 s earlier (two initial
guesses, trimmed point-to-point ICP). Against ground truth over 1 s windows:

| Run | ICP usable | EKF displacement error (median / p95) | ICP displacement error (median / p95) | Stuck windows recognised by ICP |
|---|---|---|---|---|
| seed 5, layer off (robot stuck on a rock) | 74 % | 0.025 / 0.229 m | 0.013 / 0.436 m | 9 of 34 |
| seed 1, layer off | 68 % | 0.004 / 0.125 m | 0.007 / 0.187 m | 0 of 8 |
| default world, layer on | 43 % | 0.003 / 0.017 m | 0.025 / 0.218 m | (none stuck) |

The planar lidar sees a different slice of the terrain whenever the robot
tilts or rocks, which is exactly what happens when it is stuck; scan-to-scan
motion is therefore not a reliable slip detector here.

## 2. Scan-trusting SLAM with the adaptive gate (live, rejected)

Hypothesis: use stock SLAM Toolbox matching (corrects odometry from scans)
and pause it only when scans degrade. Route 1, 3 runs each; true success =
ground truth within 0.5 m of the goal; SLAM - EKF = per-run ATE difference
(negative = SLAM improves on odometry).

| Scenario | Configuration | True success | Mean true end distance (m) | SLAM - EKF per run (m) | Largest jump, mean (m) |
|---|---|---|---|---|---|
| S0 clean | default SLAM, adaptive gate | 10/12 | 0.21 | -0.034 | 0.28 |
| S0 | stock SLAM, always matching | 5/12 | 1.24 | +0.130 | 0.53 |
| S0 | stock SLAM, adaptive gate | 3/12 | 0.85 | +0.266 | 0.78 |
| S1 scan noise | default SLAM, always matching | 10/12 | 0.33 | +0.004 | 0.37 |
| S1 | default SLAM, adaptive gate | 9/12 | 0.42 | +0.044 | 0.50 |
| S1 | stock SLAM, always matching | 6/11 | 1.09 | +0.115 | 0.79 |
| S1 | stock SLAM, adaptive gate | 4/12 | 1.48 | +0.238 | 0.67 |
| S2 wheel slip | default SLAM, always matching | 5/12 | 0.48 | -0.021 | 0.49 |
| S2 | default SLAM, adaptive gate | 8/12 | 0.43 | -0.035 | 0.48 |
| S2 | stock SLAM, always matching | 8/12 | 0.94 | -0.031 | 0.92 |
| S2 | stock SLAM, adaptive gate | 5/12 | 0.90 | +0.166 | 1.06 |

## Conclusions for Phase 4 so far

1. On 3-D terrain with a planar lidar, scan matching rarely improves on the
   3-D EKF; the Phase 0 setting (strong odometry prior) is the best fixed
   configuration in every scenario.
2. Stock scan-trusting SLAM is worse everywhere, and pausing and resuming
   it makes it worse still (large corrections after each pause).
3. The adaptive gate detects scan degradation reliably (1.7 s, 96-97 % of
   each episode, about 5-7 % false alarms) but with the default SLAM it
   gives no significant accuracy or success gain (3 runs per cell; S2 8/12
   vs 5/12 is suggestive only).
4. The failure that matters most in rough terrain (wheels turning while the
   robot is stuck) is not observable reliably from the planar lidar. Next
   candidates: IMU-based stuck detection (wheel acceleration vs IMU
   acceleration), depth-camera (3-D) registration, and coupling the
   costmap to localization uncertainty.
