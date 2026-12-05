# Adaptive SLAM (Phase 4): design

Goal (midsem deliverables D6/D7): keep the SLAM pose and the terrain costmap
reliable when sensing degrades, by measuring SLAM input quality online and
changing how SLAM is fed, then comparing against fixed configurations with
ATE against simulator ground truth.

## Why not switch SLAM Toolbox parameters live

SLAM Toolbox (Jazzy) reads its scan-matcher parameters once at configure
time and registers no parameter callback, so `ros2 param set` does not
change matching behaviour. A parameter switch would need a lifecycle
reconfigure with a serialised pose graph. Phase 4 therefore adapts the
**input** to SLAM (which scans it may match), which is immediate and keeps
one continuous map. The SLAM Toolbox parameters stay the Phase 0 default
(stronger odometry prior, `config/slam_toolbox_terrain.yaml`).

## Components

1. **Degradation injector** (`scan_degrader.py`): sits between
   `/scan_filtered` and the SLAM input. Adds Gaussian range noise, random
   dropouts, a range limit and blanked sectors during configured time
   windows (sim time), so episodes are reproducible. Models (per
   `research_papers_log.md`): range noise and mixed pixels [S2, S3].
2. **Health monitor** (`slam_health_monitor.py`): per scan, the 2-D
   localizability of `scan_localizability.py` (information matrix of the
   point-to-line constraints, Zhang 2016 [D1], X-ICP [D2]), the valid-return
   fraction, and a local line-fit noise estimate. Publishes a health score
   and a NOMINAL / DEGRADED state with hysteresis.
   Offline evidence (Phase 1 bags, 3,266 scans): scans in the lowest
   quarter of localizability are followed by a > 0.1 m map->odom correction
   within 1 s in 12.2 % of cases vs 3.6 % otherwise; total information
   (lambda_min x line returns) correlates with correction size
   (Spearman rho = -0.23, p ~ 1e-41).
3. **Adaptive scan gate** (`adaptive_scan_gate.py`): always forwards scans
   to SLAM; in DEGRADED it pauses SLAM Toolbox's scan matching through its
   `pause_new_measurements` service, so map->odom stays fixed and the pose
   follows the 3-D EKF, and it resumes matching when NOMINAL returns. A
   first version withheld scans instead; SLAM then stopped advancing the
   map->odom stamp (taken from the latest scan) and Nav2 aborted goals on
   TF extrapolation. This is the AdaLIO idea [D4] (detect degradation,
   change the estimator's operating point) applied to an unmodified 2-D
   SLAM. Smoke test (route 1, noise episode 50-110 s): DEGRADED at
   information 2.6, SLAM paused, NOMINAL again at 35.7, 4/4 goals.
4. **Costmap coupling** (planned after 1-3 work): while DEGRADED, grow the
   terrain layer's lethal inflation / uncertainty term, following the
   localization-uncertainty-aware planning of [T4] and ENav.

## Experiments

Scenarios on route 1 and route 2 (default world):
- S0: no degradation (checks that adaptation does not hurt).
- S1: scan degradation episode (noise + dropouts + short range).
- S2: odometry degradation (stock wheel lateral slip 0.035), clean scans.

Configurations: fixed-nominal (`slam_scan_mode:=open`, SLAM always
matches), adaptive (`slam_scan_mode:=adaptive`), and fixed-conservative
(EKF only: the EKF-only ATE that `tools/slam_ate.py` reports for every run
on the same trajectory; `slam_scan_mode:=closed` is the live equivalent).
Metric: SLAM ATE / RPE / largest jump vs `/ground_truth/odom`
(`tools/slam_ate.py`), plus navigation success. Expected: fixed-nominal
suffers in S1, fixed-conservative in S2, adaptive close to the better one
in each.

## Version 2: odometry-side checks (5 Dec 2026)

Phase 2 showed that on rock-strewn worlds the harmful failure is wheel
odometry: a robot stuck against a rock keeps turning its wheels, the EKF
integrates that as motion, and SLAM with the strong odometry prior does not
correct it.

**Tried: scan-to-scan ICP as an odometry check** (`scan_icp.py`, not
installed). Offline on recorded runs (1 s windows vs ground truth): in a
stuck run ICP recognised only 9 of 34 usable stuck windows as stationary
(p95 error 0.44 m), and in normal driving it was less accurate than the EKF
(median 2.5 cm vs 0.3 cm). The planar lidar on 3-D terrain sees a different
slice of the terrain whenever the robot tilts or rocks, so scan-to-scan
motion is unreliable exactly when the robot is stuck. Rejected.

**Now testing: scan-trusting SLAM + adaptive gate.** Use the stock SLAM
Toolbox matching (which corrects odometry errors from scans) and let the
gate pause matching only while scans are degraded, i.e. replace the static
odometry prior of Phase 0 by a dynamic one. Configurations on route 1:
stock-open vs stock-adaptive in S0 (clean), S1 (scan noise), S2 (wheel
slip), 3 runs each.
