"""Per-leg navigation metrics against simulator ground truth (Phase 1 A/B).

For bags from tools/run_slam_trial.bash. Legs are cut from the goal log:
each goal's wall-clock duration, starting 3 s after the bag starts (the
script's delay before the first goal); bag receive times are wall clock too.
Per leg (ground truth only, never the robot's own estimate):
  status        Nav2 result from the goal log (the robot's own belief)
  goal_dist     true distance from the goal at the end of the leg (m); goal
                coordinates are in the map frame, which equals the world
                frame at the start (spawn at the origin, yaw 0)
  true_success  1 when goal_dist <= SUCCESS_RADIUS. Nav2 can report
                SUCCEEDED while the robot is stuck: wheel odometry keeps
                integrating against a rock and SLAM (strong odometry prior)
                does not correct it (seen on the seed worlds, 5 Dec)
  time_s        leg duration
  path_m        driven ground-truth path length
  risk_mean     mean true terrain risk along the path, per metre:
                min(1, true slope / 11 deg), with 1.0 where the robot body
                (ROBOT_RADIUS) touches a rock footprint (the robot's measured
                capability limits)
  risk_max      maximum of that risk
  steep_frac    share of path on true slope > 11 deg
  tilt_max      maximum |roll| or |pitch| (deg)
  slip_p95      95th percentile sideways speed while moving (m/s)
  rock_min      smallest robot-centre distance to a rock footprint edge (m);
                below ROBOT_RADIUS the body touches the rock
  inefficiency  path_m / straight-line distance between the leg's start
                and end positions
  elev_change   cumulative absolute elevation change along the path (m),
                the "cumulative elevation gradient" idea of TERP
  recoveries    Nav2 recovery behaviours (spin, backup, wait) started
                during the leg, from the launch log
Ground truth uses the packaged world or COSTMAP_WORLD_DIR (see
tools/lethal_accuracy.py).
Usage: python3 tools/phase1_metrics.py BAG_DIR [BAG_DIR ...]   (prints CSV)
"""
import math
import re
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from lethal_accuracy import rock_clearance, true_slope

# TurtleBot 3 Waffle footprint radius used by the Nav2 costmaps.
ROBOT_RADIUS = 0.22
FIRST_GOAL_DELAY = 3.0
SUCCESS_RADIUS = 0.5


def euler(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def read_gt(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    rows, start = [], None
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        start = stamp * 1e-9 if start is None else start
        if topic != "/ground_truth/odom":
            continue
        msg = deserialize_message(data, get_message(types[topic]))
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        v = msg.twist.twist.linear
        roll, pitch, yaw = euler(q)
        rows.append((stamp * 1e-9, p.x, p.y, roll, pitch, yaw, v.x, v.y, p.z))
    return start, np.array(rows)


def legs(bag):
    goals = []
    for line in open(bag + ".goals.log"):
        m = re.match(r"goal \(([-0-9.]+),([-0-9.]+)\) (\S+) (\d+) s", line)
        if m:
            goals.append((float(m[1]), float(m[2]), m[3], int(m[4])))
    return goals


def leg_metrics(gt, t0, t1):
    seg = gt[(gt[:, 0] >= t0) & (gt[:, 0] <= t1)]
    if len(seg) < 2:
        return None
    x, y = seg[:, 1], seg[:, 2]
    step = np.hypot(np.diff(x), np.diff(y))
    risk = np.minimum(1.0, true_slope(x, y) / 11.0)
    rock = rock_clearance(x, y)
    risk[rock < ROBOT_RADIUS] = 1.0
    mid_risk = 0.5 * (risk[1:] + risk[:-1])
    path = float(step.sum())
    # Body-frame sideways speed from the ground-truth twist (child frame).
    speed = np.hypot(seg[:, 6], seg[:, 7])
    moving = speed > 0.03
    straight = float(math.hypot(x[-1] - x[0], y[-1] - y[0]))
    # Smooth z over about 0.5 s so contact jitter does not add up.
    z = np.convolve(seg[:, 8], np.ones(25) / 25, mode="valid") if len(seg) > 25 else seg[:, 8]
    return {
        "path_m": path,
        "inefficiency": path / straight if straight > 0.2 else float("nan"),
        "elev_change": float(np.abs(np.diff(z)).sum()),
        "risk_mean": float((mid_risk * step).sum() / path) if path > 0.05 else float("nan"),
        "risk_max": float(risk.max()),
        "steep_frac": float(step[true_slope(x[1:], y[1:]) > 11.0].sum() / path) if path > 0.05 else 0.0,
        "tilt_max": float(np.degrees(np.max(np.abs(seg[:, 3:5])))),
        "slip_p95": float(np.percentile(np.abs(seg[moving, 7]), 95)) if moving.any() else 0.0,
        "rock_min": float(rock.min()),
    }


def recovery_times(bag):
    """Wall-clock times of Nav2 recovery behaviours in the launch log."""
    times = []
    pattern = re.compile(r"\[(\d+\.\d+)\] \[behavior_server\]: Running (spin|backup|wait)")
    with open(bag + ".launch.log", errors="ignore") as log:
        for line in log:
            m = pattern.search(line)
            if m:
                times.append(float(m[1]))
    return np.array(times)


def evaluate(bag):
    start, gt = read_gt(bag)
    recoveries = recovery_times(bag)
    t = start + FIRST_GOAL_DELAY
    out = []
    for index, (gx, gy, status, duration) in enumerate(legs(bag)):
        m = leg_metrics(gt, t, t + duration)
        if m is not None:
            end = gt[min(np.searchsorted(gt[:, 0], t + duration), len(gt) - 1)]
            m["goal_dist"] = float(math.hypot(end[1] - gx, end[2] - gy))
            m["true_success"] = float(m["goal_dist"] <= SUCCESS_RADIUS)
            m["recoveries"] = int(((recoveries >= t) & (recoveries < t + duration)).sum())
            out.append({"leg": index + 1, "goal": f"({gx},{gy})", "status": status,
                        "time_s": duration, **m})
        t += duration
    return out


if __name__ == "__main__":
    keys = ["leg", "goal", "status", "time_s", "path_m", "risk_mean", "risk_max",
            "steep_frac", "tilt_max", "slip_p95", "rock_min", "inefficiency",
            "elev_change", "recoveries", "goal_dist", "true_success"]
    print("bag," + ",".join(keys))
    for bag in sys.argv[1:]:
        if "INVALID" in open(bag + ".goals.log").read():
            print(f"{bag},INVALID")
            continue
        for row in evaluate(bag):
            print(bag + "," + ",".join(
                f"{row[k]:.3f}" if isinstance(row[k], float) else str(row[k]) for k in keys))
