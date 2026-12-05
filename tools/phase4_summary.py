"""Phase 4 (adaptive SLAM) summary from tools/run_slam_trial.bash bags.

Bag names: <scenario>_<mode>_<run>, e.g. s1_adaptive_2. Per run:
  slam_ate / ekf_ate  SE(2)-aligned position RMSE vs /ground_truth/odom for
                      SLAM (map->base_footprint) and EKF only, whole run
  slam_ate_ep / ekf_ate_ep
                      the same, but the error is taken only over the samples
                      inside the degradation episode and up to 30 s after it
                      (alignment still uses the whole run)
  jump_max            largest single map->odom update (m)
  detect_s            seconds from episode start (/scan_degrader/active) to
                      the first DEGRADED (/slam_health/degraded)
  degraded_frac       share of the run (or of the episode) spent DEGRADED;
                      outside episodes this is the false-alarm share
Prints one row per run and a mean per scenario and mode.
Usage: python3 tools/phase4_summary.py BAG_DIR [BAG_DIR ...]
"""
import contextlib
import io
import math
import re
import sys
from collections import defaultdict

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

import slam_ate

AFTER_EPISODE = 30.0


def read_flags(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    active, degraded = [], []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic == "/scan_degrader/active":
            active.append((stamp * 1e-9, deserialize_message(data, get_message(types[topic])).data))
        elif topic == "/slam_health/degraded":
            degraded.append((stamp * 1e-9, deserialize_message(data, get_message(types[topic])).data))
    return np.array(active, dtype=float), np.array(degraded, dtype=float)


def episode(active):
    if len(active) == 0 or not active[:, 1].any():
        return None
    on = active[active[:, 1] > 0.5, 0]
    return float(on.min()), float(on.max())


def windowed_ate(bag, window):
    gt, map_odom, odom_base = slam_ate.read(bag)
    times = gt[:, 0]
    keep = times >= max(map_odom[0, 0], odom_base[0, 0])
    times, ref = times[keep], gt[keep, 1:]
    ekf = slam_ate.sample(odom_base, times)
    slam = slam_ate.compose(slam_ate.sample(map_odom, times), ekf)
    out = {}
    for name, est in (("slam", slam), ("ekf", ekf)):
        aligned = slam_ate.align_se2(est, ref)
        err = np.hypot(*(aligned[:, :2] - ref[:, :2]).T)
        out[name] = float(np.sqrt(np.mean(err ** 2)))
        if window is not None:
            inside = (times >= window[0]) & (times <= window[1] + AFTER_EPISODE)
            out[name + "_ep"] = float(np.sqrt(np.mean(err[inside] ** 2))) if inside.any() else math.nan
    jumps = np.hypot(*np.diff(map_odom[:, 1:3], axis=0).T)
    out["jump_max"] = float(jumps.max()) if len(jumps) else 0.0
    return out


def evaluate(bag):
    active, degraded = read_flags(bag)
    window = episode(active)
    with contextlib.redirect_stdout(io.StringIO()):
        ate = windowed_ate(bag, window)
    row = {"slam_ate": ate["slam"], "ekf_ate": ate["ekf"], "jump_max": ate["jump_max"],
           "slam_ate_ep": ate.get("slam_ep", math.nan), "ekf_ate_ep": ate.get("ekf_ep", math.nan),
           "detect_s": math.nan, "degraded_frac": math.nan, "degraded_frac_ep": math.nan}
    if len(degraded):
        row["degraded_frac"] = float(degraded[:, 1].mean())
        if window is not None:
            inside = (degraded[:, 0] >= window[0]) & (degraded[:, 0] <= window[1])
            row["degraded_frac_ep"] = float(degraded[inside, 1].mean()) if inside.any() else math.nan
            hits = degraded[(degraded[:, 0] >= window[0]) & (degraded[:, 1] > 0.5), 0]
            row["detect_s"] = float(hits.min() - window[0]) if len(hits) else math.nan
    return row


def main():
    keys = ["slam_ate", "ekf_ate", "slam_ate_ep", "ekf_ate_ep", "jump_max", "detect_s",
            "degraded_frac", "degraded_frac_ep"]
    groups = defaultdict(list)
    print("run," + ",".join(keys) + ",goals")
    for bag in sys.argv[1:]:
        bag = bag.rstrip("/")
        name = bag.split("/")[-1]
        goals = open(bag + ".goals.log").read()
        if "INVALID" in goals:
            print(f"{name},INVALID")
            continue
        row = evaluate(bag)
        row["goals"] = goals.count("SUCCEEDED")
        m = re.match(r"(.+)_(\d+)$", name)
        groups[m[1] if m else name].append(row)
        print(name + "," + ",".join(f"{row[k]:.3f}" for k in keys) + f",{row['goals']}/4")
    print("\ncondition,runs," + ",".join(f"{k}_mean" for k in keys) + ",goals")
    for condition, rows in sorted(groups.items()):
        means = [np.nanmean([r[k] for r in rows]) if any(np.isfinite(r[k]) for r in rows)
                 else math.nan for k in keys]
        print(f"{condition},{len(rows)}," + ",".join(f"{v:.3f}" for v in means)
              + f",{sum(r['goals'] for r in rows)}/{4 * len(rows)}")


if __name__ == "__main__":
    main()
