"""How much a run drove over unobserved terrain, and how risky the real ground was.

For bags from tools/run_slam_trial.bash (needs /terrain/risk_grid, /tf and
/ground_truth/odom). Per bag:
  blind   share of driven distance over cells that were unknown (-1) in the
          risk grid published LOOKAHEAD seconds before the robot got there
          (the robot's position in the grid frame comes from TF).
  slope   steepest true terrain driven (heightmap, robot-sized 0.2 m
          baseline) and share of distance on true slope > 11 deg.
  rock    smallest robot-centre distance to a rock footprint edge (m).
Usage: python3 tools/analyze_unknown.py BAG_DIR [BAG_DIR ...]
"""
import json
import math
import os
import re
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from PIL import Image
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from lethal_accuracy import rock_clearance

LOOKAHEAD = 1.0
# Ground truth comes from the packaged world, or from a generated world when
# COSTMAP_WORLD_DIR points at a tools/generate_mars_terrain.py --output-dir.
MODELS = (Path(os.environ["COSTMAP_WORLD_DIR"]).expanduser() / "models"
          if os.environ.get("COSTMAP_WORLD_DIR") else
          Path(__file__).resolve().parents[1] / "src" / "costmap_research_bringup" / "models")
SPAN = json.loads((MODELS / "mars_terrain" / "terrain_metadata.json").read_text())[
    "sdf_height_span_metres"]
HEIGHT = np.asarray(Image.open(
    MODELS / "mars_terrain" / "materials" / "textures" / "mars_heightmap.png").convert("L"),
    dtype=float) / 255.0 * SPAN
N = HEIGHT.shape[0]



def true_z(x, y):
    row = np.clip(np.round((9.0 - y) / 18.0 * (N - 1)).astype(int), 0, N - 1)
    col = np.clip(np.round((x + 9.0) / 18.0 * (N - 1)).astype(int), 0, N - 1)
    return HEIGHT[row, col]


def true_slope(x, y, d=0.1):
    gx = (true_z(x + d, y) - true_z(x - d, y)) / (2 * d)
    gy = (true_z(x, y + d) - true_z(x, y - d)) / (2 * d)
    return np.degrees(np.arctan(np.hypot(gx, gy)))


def evaluate(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    grids, odom_base, gt = [], [], []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic not in ("/terrain/risk_grid", "/tf", "/ground_truth/odom"):
            continue
        msg = deserialize_message(data, get_message(types[topic]))
        t = stamp * 1e-9
        if topic == "/terrain/risk_grid":
            info = msg.info
            grids.append((t, info.origin.position.x, info.origin.position.y, info.resolution,
                          np.array(msg.data, dtype=np.int8).reshape(info.height, info.width)))
        elif topic == "/ground_truth/odom":
            p = msg.pose.pose.position
            gt.append((t, p.x, p.y))
        else:
            for tr in msg.transforms:
                if tr.header.frame_id == "odom" and tr.child_frame_id == "base_footprint":
                    odom_base.append((t, tr.transform.translation.x, tr.transform.translation.y))
    gt, odom_base = np.array(gt), np.array(odom_base)
    grid_times = np.array([g[0] for g in grids])
    step = np.hypot(*np.diff(gt[:, 1:], axis=0).T)
    blind = known = 0.0
    for k in range(1, len(gt)):
        if step[k - 1] < 1e-4:
            continue
        t = gt[k, 0]
        g = np.searchsorted(grid_times, t - LOOKAHEAD, side="right") - 1
        o = np.searchsorted(odom_base[:, 0], t, side="right") - 1
        if g < 0 or o < 0:
            continue
        _, ox, oy, res, data = grids[g]
        col = int(math.floor((odom_base[o, 1] - ox) / res))
        row = int(math.floor((odom_base[o, 2] - oy) / res))
        inside = 0 <= row < data.shape[0] and 0 <= col < data.shape[1]
        if not inside or data[row, col] < 0:
            blind += step[k - 1]
        else:
            known += step[k - 1]
    slope = true_slope(gt[:, 1], gt[:, 2])
    steep = step[slope[1:] > 11.0].sum()
    rock = rock_clearance(gt[:, 1], gt[:, 2]).min()
    path = step.sum()
    return {"path_m": float(path), "blind_frac": blind / max(blind + known, 1e-9),
            "max_true_slope": float(slope.max()), "steep_frac": float(steep / max(path, 1e-9)),
            "min_rock_m": float(rock)}


if __name__ == "__main__":
    print(f"{'bag':36s} {'path':>5s} {'blind%':>6s} {'maxslope':>8s} {'>11deg%':>7s} {'rock_m':>6s}")
    for bag in sys.argv[1:]:
        r = evaluate(bag)
        print(f"{bag[-36:]:36s} {r['path_m']:5.1f} {100 * r['blind_frac']:6.1f} "
              f"{r['max_true_slope']:8.1f} {100 * r['steep_frac']:7.1f} {r['min_rock_m']:6.2f}")
