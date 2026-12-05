"""Score the terrain mapper's lethal cells against simulator ground truth.

For bags from tools/run_slam_trial.bash (needs /terrain/elevation_grid with
residual_range/samples fields, /tf and /ground_truth/odom). Every SNAPSHOT
seconds the published cells are moved from the grid frame (odom) to the
world using the robot's odom pose and its ground-truth pose at that time.
A cell is truly hazardous when the heightmap slope (0.1 m central
difference, the mapper's 3x3 scale) exceeds 11 deg or it lies on a rock
(within ROCK_MARGIN of the rock's footprint, from its pose and mesh scale).
Reports: false share of lethal cells, recall of true hazards, height error,
and the false lethal cells split by rule (slope / residual step), range from
the robot, and sample count.
Usage: python3 tools/lethal_accuracy.py BAG_DIR [BAG_DIR ...]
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
from scipy import ndimage
from sensor_msgs_py import point_cloud2

SNAPSHOT = 3.0
ROCK_MARGIN = 0.05
# The rock mesh spans at most 1.11 x its scale horizontally.
ROCK_MESH_HALF_WIDTH = 1.11
LETHAL_SLOPE = 11.0
LETHAL_STEP = 0.02
PACKAGED_MODELS = (Path(__file__).resolve().parents[1] / "src" / "costmap_research_bringup"
                   / "models")


def set_world(world_dir=None):
    """Load ground truth: the packaged world, or a generated world directory
    (tools/generate_mars_terrain.py --output-dir). Sets MODELS, HEIGHT, N and
    ROCKS (x, y, footprint radius from the collision pose and mesh scale)."""
    global MODELS, HEIGHT, N, ROCKS
    MODELS = Path(world_dir).expanduser() / "models" if world_dir else PACKAGED_MODELS
    span = json.loads((MODELS / "mars_terrain" / "terrain_metadata.json").read_text())[
        "sdf_height_span_metres"]
    HEIGHT = np.asarray(Image.open(
        MODELS / "mars_terrain" / "materials" / "textures" / "mars_heightmap.png").convert("L"),
        dtype=float) / 255.0 * span
    N = HEIGHT.shape[0]
    ROCKS = np.array(sorted({
        (*map(float, pose.split()[:2]), ROCK_MESH_HALF_WIDTH * max(map(float, scale.split()[:2])))
        for pose, scale in re.findall(
            r"<collision[^>]*>\s*<pose>([^<]*)</pose>.*?<scale>([^<]*)</scale>",
            (MODELS / "mars_rocks" / "model.sdf").read_text(), re.S)}))


# Default: COSTMAP_WORLD_DIR if set, else the packaged world.
set_world(os.environ.get("COSTMAP_WORLD_DIR"))


def rock_clearance(x, y):
    """Distance from each point to the nearest rock footprint edge (m)."""
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    d = np.hypot(x[..., None] - ROCKS[:, 0], y[..., None] - ROCKS[:, 1]) - ROCKS[:, 2]
    return d.min(axis=-1)


def true_z(x, y):
    """Bilinear heightmap height (world frame, no offset)."""
    c = np.clip((x + 9.0) / 18.0 * (N - 1), 0, N - 1.001)
    r = np.clip((9.0 - y) / 18.0 * (N - 1), 0, N - 1.001)
    c0, r0 = c.astype(int), r.astype(int)
    fc, fr = c - c0, r - r0
    return (HEIGHT[r0, c0] * (1 - fc) * (1 - fr) + HEIGHT[r0, c0 + 1] * fc * (1 - fr)
            + HEIGHT[r0 + 1, c0] * (1 - fc) * fr + HEIGHT[r0 + 1, c0 + 1] * fc * fr)


def true_slope(x, y, d=0.1):
    gx = (true_z(x + d, y) - true_z(x - d, y)) / (2 * d)
    gy = (true_z(x, y + d) - true_z(x, y - d)) / (2 * d)
    return np.degrees(np.arctan(np.hypot(gx, gy)))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def evaluate(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    odom = gt = None
    next_time, rows = 0.0, []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic not in ("/terrain/elevation_grid", "/tf", "/ground_truth/odom"):
            continue
        t = stamp * 1e-9
        msg = deserialize_message(data, get_message(types[topic]))
        if topic == "/tf":
            for tr in msg.transforms:
                if tr.header.frame_id == "odom" and tr.child_frame_id == "base_footprint":
                    p = tr.transform.translation
                    odom = (p.x, p.y, p.z, yaw_of(tr.transform.rotation))
            continue
        if topic == "/ground_truth/odom":
            p = msg.pose.pose.position
            gt = (p.x, p.y, p.z, yaw_of(msg.pose.pose.orientation))
            continue
        if odom is None or gt is None or t < next_time or msg.width == 0:
            continue
        next_time = t + SNAPSHOT
        cells = point_cloud2.read_points_numpy(msg, field_names=(
            "x", "y", "z", "slope", "risk", "residual_range", "samples"))
        d = gt[3] - odom[3]
        c, s = math.cos(d), math.sin(d)
        dx, dy = cells[:, 0] - odom[0], cells[:, 1] - odom[1]
        wx, wy = gt[0] + c * dx - s * dy, gt[1] + s * dx + c * dy
        wz = cells[:, 2] - odom[2] + gt[2]
        rng = np.hypot(dx, dy)
        rows.append(np.column_stack((wx, wy, wz, cells[:, 3:], rng)))
    a = np.vstack(rows)
    wx, wy, wz, slope, risk, resid, samples, rng = a.T
    tz = true_z(wx, wy)
    hazard = (true_slope(wx, wy) > LETHAL_SLOPE) | (rock_clearance(wx, wy) < ROCK_MARGIN)
    lethal = risk >= 0.9
    false = lethal & ~hazard
    # "Clearly wrong": true slope <= 9 deg and >= 0.3 m from any true hazard
    # (excludes borderline cells next to real hazards).
    grid = np.arange(-9.0, 9.0, 0.05)
    gx, gy = np.meshgrid(grid, grid)
    hazard_map = true_slope(gx, gy) > LETHAL_SLOPE
    for rx, ry, radius in ROCKS:
        hazard_map |= np.hypot(gx - rx, gy - ry) < radius + ROCK_MARGIN
    distance = ndimage.distance_transform_edt(~hazard_map) * 0.05
    ix = np.clip(((wx + 9.0) / 0.05).astype(int), 0, len(grid) - 1)
    iy = np.clip(((wy + 9.0) / 0.05).astype(int), 0, len(grid) - 1)
    wrong = false & (true_slope(wx, wy) <= 9.0) & (distance[iy, ix] >= 0.3)
    err = wz - tz
    err = np.abs(err - np.median(err))
    out = {
        "cells": len(a), "lethal_share": lethal.mean(),
        "false_of_lethal": false.sum() / max(lethal.sum(), 1),
        "recall": (lethal & hazard).sum() / max(hazard.sum(), 1),
        "false_of_safe": false.sum() / max((~hazard).sum(), 1),
        "wrong_of_safe": wrong.sum() / max((~hazard).sum(), 1),
        "z_err_med": float(np.median(err)), "z_err_p90": float(np.percentile(err, 90)),
        "by_rule": {
            "slope_only": int((false & (slope > LETHAL_SLOPE) & (resid <= LETHAL_STEP)).sum()),
            "step_only": int((false & (slope <= LETHAL_SLOPE) & (resid > LETHAL_STEP)).sum()),
            "both": int((false & (slope > LETHAL_SLOPE) & (resid > LETHAL_STEP)).sum())},
        "by_range": {f"{lo}-{hi}m": (
            float(false[(rng >= lo) & (rng < hi)].sum() / max(((rng >= lo) & (rng < hi) & ~hazard).sum(), 1)))
            for lo, hi in ((0, 1), (1, 2), (2, 3), (3, 6))},
        "false_samples_median": float(np.median(samples[false])) if false.any() else float("nan"),
        "true_samples_median": float(np.median(samples[~lethal])),
    }
    return out


if __name__ == "__main__":
    for bag in sys.argv[1:]:
        r = evaluate(bag)
        print(f"{bag}: cells {r['cells']}, lethal {100 * r['lethal_share']:.1f}%, "
              f"false of lethal {100 * r['false_of_lethal']:.0f}%, safe cells marked lethal "
              f"{100 * r['false_of_safe']:.1f}% (clearly wrong {100 * r['wrong_of_safe']:.1f}%), hazard recall {100 * r['recall']:.0f}%, "
              f"z err {100 * r['z_err_med']:.1f}/{100 * r['z_err_p90']:.1f} cm")
        print(f"   false by rule {r['by_rule']}; safe cells marked lethal by range "
              + ", ".join(f"{k} {100 * v:.1f}%" for k, v in r["by_range"].items())
              + f"; samples median false {r['false_samples_median']:.0f} vs not-lethal "
              f"{r['true_samples_median']:.0f}")
