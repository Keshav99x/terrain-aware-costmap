"""SLAM and odometry accuracy against /ground_truth/odom for one or more bags.

For each bag the planar pose (x, y, yaw) of base_footprint is evaluated in two
frames against the simulator ground truth:
  slam: map -> odom -> base_footprint (SLAM Toolbox correction + EKF)
  ekf:  odom -> base_footprint (3-D EKF odometry alone)
Metrics:
  ATE  RMSE / max of position error after a best-fit SE(2) alignment
       (rotation + translation, no scale; the planar case of the 4-DoF
       alignment recommended by Zhang & Scaramuzza 2018).
  end  final position error with only the start pose aligned.
  yaw  RMSE of heading error after alignment (deg).
  RPE  RMSE of position-error growth over 1 m of travelled distance.
  jumps  largest single map->odom update (m, deg) and the number > 0.2 m.

Usage: python3 tools/slam_ate.py BAG_DIR [BAG_DIR ...]
"""
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def read(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    gt, map_odom, odom_base = [], [], []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic not in ("/ground_truth/odom", "/tf"):
            continue
        msg = deserialize_message(data, get_message(types[topic]))
        t = stamp * 1e-9
        if topic == "/ground_truth/odom":
            p = msg.pose.pose.position
            gt.append((t, p.x, p.y, yaw_of(msg.pose.pose.orientation)))
            continue
        for tr in msg.transforms:
            p = tr.transform.translation
            row = (t, p.x, p.y, yaw_of(tr.transform.rotation))
            if tr.header.frame_id == "map" and tr.child_frame_id == "odom":
                map_odom.append(row)
            elif tr.header.frame_id == "odom" and tr.child_frame_id == "base_footprint":
                odom_base.append(row)
    return np.array(gt), np.array(map_odom), np.array(odom_base)


def sample(track, times):
    """Most recent pose at or before each time (TF is a step signal)."""
    index = np.clip(np.searchsorted(track[:, 0], times, side="right") - 1, 0, len(track) - 1)
    return track[index, 1:]


def compose(a, b):
    c, s = np.cos(a[:, 2]), np.sin(a[:, 2])
    return np.column_stack((a[:, 0] + c * b[:, 0] - s * b[:, 1],
                            a[:, 1] + s * b[:, 0] + c * b[:, 1], wrap(a[:, 2] + b[:, 2])))


def align_se2(est, ref):
    """Best-fit rotation + translation mapping est positions onto ref."""
    mu_e, mu_r = est[:, :2].mean(0), ref[:, :2].mean(0)
    e, r = est[:, :2] - mu_e, ref[:, :2] - mu_r
    theta = math.atan2((e[:, 0] * r[:, 1] - e[:, 1] * r[:, 0]).sum(),
                       (e[:, 0] * r[:, 0] + e[:, 1] * r[:, 1]).sum())
    c, s = math.cos(theta), math.sin(theta)
    xy = np.column_stack((c * e[:, 0] - s * e[:, 1], s * e[:, 0] + c * e[:, 1])) + mu_r
    return np.column_stack((xy, wrap(est[:, 2] + theta)))


def align_start(est, ref):
    d = ref[0, 2] - est[0, 2]
    c, s = math.cos(d), math.sin(d)
    e = est[:, :2] - est[0, :2]
    xy = np.column_stack((c * e[:, 0] - s * e[:, 1], s * e[:, 0] + c * e[:, 1])) + ref[0, :2]
    return np.column_stack((xy, wrap(est[:, 2] + d)))


def rpe(est, ref, step=1.0):
    travelled = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(ref[:, :2], axis=0).T))))
    errors = []
    for i in range(len(ref)):
        j = np.searchsorted(travelled, travelled[i] + step)
        if j >= len(ref):
            break
        # Relative displacement of i -> j in each trajectory's own frame at i.
        def rel(p):
            d = p[j, :2] - p[i, :2]
            c, s = math.cos(-p[i, 2]), math.sin(-p[i, 2])
            return np.array((c * d[0] - s * d[1], s * d[0] + c * d[1]))
        errors.append(np.linalg.norm(rel(est) - rel(ref)))
    return float(np.sqrt(np.mean(np.square(errors)))) if errors else float("nan")


def metrics(est, ref):
    aligned = align_se2(est, ref)
    err = np.hypot(*(aligned[:, :2] - ref[:, :2]).T)
    start = align_start(est, ref)
    return {
        "ate_rmse": float(np.sqrt(np.mean(err ** 2))), "ate_max": float(err.max()),
        "end": float(np.hypot(*(start[-1, :2] - ref[-1, :2]))),
        "yaw_rmse": float(np.degrees(np.sqrt(np.mean(wrap(aligned[:, 2] - ref[:, 2]) ** 2)))),
        "rpe_1m": rpe(est, ref),
    }


def evaluate(bag):
    gt, map_odom, odom_base = read(bag)
    if len(gt) < 10 or len(map_odom) < 2 or len(odom_base) < 2:
        raise RuntimeError(f"{bag}: not enough data (gt {len(gt)}, map->odom {len(map_odom)})")
    times = gt[:, 0]
    keep = times >= max(map_odom[0, 0], odom_base[0, 0])
    times, ref = times[keep], gt[keep, 1:]
    ekf = sample(odom_base, times)
    slam = compose(sample(map_odom, times), ekf)
    jumps = np.hypot(*np.diff(map_odom[:, 1:3], axis=0).T)
    yaw_jumps = np.degrees(np.abs(wrap(np.diff(map_odom[:, 3]))))
    return {
        "path_m": float(np.hypot(*np.diff(ref[:, :2], axis=0).T).sum()),
        "slam": metrics(slam, ref), "ekf": metrics(ekf, ref),
        "jump_max": float(jumps.max()), "jump_yaw_max": float(yaw_jumps.max()),
        "jumps_over_0.2m": int((jumps > 0.2).sum()),
    }


if __name__ == "__main__":
    header = (f"{'bag':40s} {'path':>5s} | {'SLAM ATE rmse/max':>17s} {'end':>5s} {'yaw':>5s} "
              f"{'RPE1m':>5s} | {'EKF ATE rmse/max':>16s} {'end':>5s} | {'jump m/deg':>10s} {'>0.2':>4s}")
    print(header)
    for bag in sys.argv[1:]:
        r = evaluate(bag)
        s, e = r["slam"], r["ekf"]
        print(f"{bag[-40:]:40s} {r['path_m']:5.1f} | {s['ate_rmse']:8.3f}/{s['ate_max']:6.3f} "
              f"{s['end']:5.2f} {s['yaw_rmse']:5.1f} {s['rpe_1m']:5.3f} | "
              f"{e['ate_rmse']:7.3f}/{e['ate_max']:6.3f}  {e['end']:5.2f} | "
              f"{r['jump_max']:4.2f}/{r['jump_yaw_max']:4.1f} {r['jumps_over_0.2m']:4d}")
