# Phase 0: SLAM Toolbox map->odom jumps on the Mars terrain (4 Dec 2026)

Setup: headless Gazebo, default stack (`terrain_frame:=odom`,
`slam_transform_timeout:=0.5`), the same four Nav2 goals per run
((-3.0,0.5), (-1.42,-1.27), (0.16,1.50), (-3.0,0.5); 9-17 m driven).
One SLAM Toolbox change per configuration via
`slam_params_file:=config/slam_experiments/<name>.yaml`.
Reproduce: `tools/run_slam_trial.bash OUT [launch args]`, then
`python3 tools/slam_ate.py OUT...`.

Metrics against `/ground_truth/odom`: ATE = RMSE of planar position error
after best-fit SE(2) alignment; "EKF" is odom->base_footprint alone (no
SLAM correction) in the same run; jumps are single map->odom updates.

| Config | Runs | SLAM ATE mean (m) | min-max | EKF-only ATE mean (m) | Largest jump mean (m) | Jumps > 0.2 m per run | Goals |
|---|---|---|---|---|---|---|---|
| baseline (stock) | 3 | 0.254 | 0.195-0.319 | 0.129 | 0.96 | 13.3 | 10/12 |
| range_3p5 (max_laser_range 3.5) | 2 | 0.273 | 0.256-0.290 | 0.085 | 0.88 | 10.5 | 7/8 |
| **odom_penalty** (stronger odometry prior) | 2 | **0.062** | 0.043-0.081 | 0.147 | **0.29** | **2.0** | 8/8 |
| small_search (search window 0.2 m) | 2 | 0.159 | 0.145-0.172 | 0.077 | 0.88 | 6.5 | 6/8 |
| no_loop (loop closure off) | 2 | 0.492 | 0.281-0.702 | 0.126 | 1.05 | 12.5 | 8/8 |
| strict_match (link response 0.3) | 2 | 0.184 | 0.166-0.202 | 0.093 | 1.03 | 13.0 | 8/8 |

`odom_penalty`: distance_variance_penalty 0.1, angle_variance_penalty 0.2,
minimum_distance_penalty 0.2, minimum_angle_penalty 0.5 (stock 0.5, 1.0,
0.5, 0.9).

Findings:
- With stock parameters SLAM is worse than the EKF odometry it corrects
  (0.254 vs 0.129 m) and jumps about 1 m every run.
- Penalising corrections far from the odometry prediction cut SLAM ATE by
  about 75 % (0.254 to 0.062 m), the largest jump from 0.96 to 0.29 m, and
  made SLAM better than the EKF alone in both runs.
- Range limit and stricter matching did not help; a smaller search window
  helped partly; disabling loop closure made it worse.

Follow-up (5 Dec): three more odom_penalty runs (all 4/4 goals).

| Config | Runs | SLAM ATE mean +- sd (m) | min-max | EKF-only ATE mean | Largest jump mean (worst) | Jumps > 0.2 m per run | SLAM better than EKF |
|---|---|---|---|---|---|---|---|
| baseline | 3 | 0.254 +- 0.062 | 0.195-0.319 | 0.129 | 0.96 m (1.10) | 13.3 | 0 / 3 |
| odom_penalty | 5 | **0.093 +- 0.060** | 0.043-0.191 | 0.149 | **0.32 m (0.45)** | **2.6** | 4 / 5 |

SLAM ATE down 63 %; one-sided Mann-Whitney p = 0.018 (n = 5 vs 3).
The worst odom_penalty run (0.191 m) also had the worst EKF drift (0.222 m),
so the remaining error follows odometry quality.

Limits: 2-5 runs per configuration, one goal route, one terrain seed.
Navigation differs between runs (path lengths 8.6-16.7 m), so spreads
overlap except for odom_penalty. Not yet the default.

## Route 2 and new default (5 Dec)

`odom_penalty` is now the default (`config/slam_toolbox_terrain.yaml`,
`slam_params_file:=default`; `slam_params_file:=stock` restores the stock
values). Each run logs the SLAM parameters actually loaded (`*.params.log`),
which confirmed the intended values in all six runs.

Route 2 (south side, not used for tuning): (-0.5,-3.5), (-2.0,-4.0),
(0.5,-0.5), (0,0). Runs alternated default / stock, 3 each.

| Config | Runs | SLAM ATE mean +- sd (m) | EKF-only ATE mean | RPE over 1 m | Largest jump mean (worst) | Jumps > 0.2 m per run | SLAM better than EKF | Goals |
|---|---|---|---|---|---|---|---|---|
| stock | 3 | 0.225 +- 0.100 | 0.124 | 0.190-0.224 | 0.99 m (1.39) | 9.7 | 0 / 3 | 5 / 12 |
| default (odom_penalty) | 3 | 0.179 +- 0.067 | 0.172 | 0.066-0.114 | 0.68 m (0.83) | 2.0 | 1 / 3 | 10 / 12 |

Route 2 findings (honest reading):
- Jumps: 4.9x fewer jumps over 0.2 m, worst jump 1.39 -> 0.83 m, and
  local error (RPE over 1 m) about halved. Goal success 5/12 -> 10/12.
- Absolute error only 20 % lower and not significant (one-sided
  Mann-Whitney p = 0.2, n = 3 vs 3). With the new default, SLAM ATE
  tracks the EKF drift (0.179 vs 0.172 m): SLAM no longer makes the pose
  worse, but it does not correct odometry drift on this route either.
- So the change removes the harmful jumps on both routes; the large ATE
  gain on route 1 (0.254 -> 0.093 m) did not fully transfer. Remaining
  error is odometry drift, which is the target of Phase 4 (adaptive
  weighting: trust scans only when the scan match is well constrained).
