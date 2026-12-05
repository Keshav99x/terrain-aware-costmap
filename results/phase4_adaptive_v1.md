# Phase 4, first version: adaptive scan gate (5 Dec 2026)

Design: `docs/ADAPTIVE_SLAM.md`. Route 1, default world, 3 runs per
configuration. `adaptive` pauses SLAM Toolbox matching while scan
localizability is low; `open` always matches (fixed-nominal). "EKF" is the
EKF-only error on the same run (fixed-conservative). ATE = SE(2)-aligned
position RMSE vs ground truth (`tools/phase4_summary.py`); episode columns
cover the degradation window plus 30 s. True success = true position within
0.5 m of the goal.

| Scenario | Mode | SLAM ATE (m) | EKF ATE (m) | SLAM - EKF, per run mean | SLAM ATE episode | Largest jump (m) | Detection (s) | Time DEGRADED | True success |
|---|---|---|---|---|---|---|---|---|---|
| S0 clean | adaptive | 0.049 | 0.083 | -0.033 | - | 0.28 | - | 4.8 % (false alarms) | 10/12 |
| S1 noise 5 cm + 30 % dropout, 50-110 s | open | 0.178 | 0.174 | +0.004 | 0.184 | 0.37 | - | 0 % | 10/12 |
| S1 | adaptive | 0.136 | 0.093 | +0.044 | 0.101 | 0.50 | 1.7 | 97 % of episode | 9/12 |
| S2 wheel lateral slip 0.035 | open | 0.248 | 0.269 | -0.021 | - | 0.49 | - | 0 % | 5/12 |
| S2 | adaptive | 0.137 | 0.172 | -0.035 | - | 0.48 | - | 5.5 % | 8/12 |

## Findings

- **Detection works**: degradation flagged 1.6-1.8 s after it starts,
  DEGRADED for 97 % of each episode; false alarms in clean runs 0 %, 14 %,
  0 % of the time (mean 4.8 %).
- **No clear accuracy gain from pausing SLAM.** Raw ATE favours adaptive,
  but EKF drift differs a lot between runs (0.03-0.34 m), so raw means are
  confounded; the paired SLAM - EKF difference shows no benefit in S1 and
  a small one in S2 (3 runs). With the Phase 0 SLAM setting (strong
  odometry prior) the noise episode barely harmed always-on matching, so
  pausing had little to protect.
- The first gate version withheld scans and broke the TF tree (stale
  map->odom stamp, Nav2 aborts); the SLAM pause service fixed this.

## Consequence for the design

Phase 2 showed the more harmful failure on rough ground is the opposite
case: wheel odometry fails (robot stuck against a rock, wheels turning)
while scans are good, and the strong odometry prior lets it through. The
next version adds odometry-side adaptation: detect slip by comparing wheel
odometry with scan-to-scan motion and correct the odometry fed to the EKF.
