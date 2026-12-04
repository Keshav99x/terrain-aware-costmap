"""Plot ground-truth paths over terrain slope plus each run's final global costmap.

Usage: python3 tools/plot_nav_runs.py OUT.png GOAL_X GOAL_Y label=BAG_DIR [label=BAG_DIR ...]
"""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from PIL import Image
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TERRAIN = Path(__file__).resolve().parents[1] / "src" / "costmap_research_bringup" / "models" / "mars_terrain"
HEIGHTMAP = TERRAIN / "materials" / "textures" / "mars_heightmap.png"
SPAN = json.loads((TERRAIN / "terrain_metadata.json").read_text())["sdf_height_span_metres"]
OUT = sys.argv[1]
GOAL = (float(sys.argv[2]), float(sys.argv[3]))
RUNS = sys.argv[4:]          # label=bag ...


def read(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    path, costmap = [], None
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == "/ground_truth/odom":
            m = deserialize_message(data, get_message(types[topic]))
            path.append((m.pose.pose.position.x, m.pose.pose.position.y))
        elif topic == "/global_costmap/costmap":
            costmap = deserialize_message(data, get_message(types[topic]))
    return np.array(path), costmap


height = np.asarray(Image.open(HEIGHTMAP), dtype=float) / 255.0 * SPAN
n = height.shape[0]
step = 18.0 / (n - 1)
k = max(1, round(0.15 / step))
gx = (np.roll(height, -k, 1) - np.roll(height, k, 1)) / (2 * k * step)
gy = (np.roll(height, -k, 0) - np.roll(height, k, 0)) / (2 * k * step)
slope = np.degrees(np.arctan(np.hypot(gx, gy)))

fig, axes = plt.subplots(1, 1 + len(RUNS), figsize=(6 * (1 + len(RUNS)), 6), constrained_layout=True)
extent = (-9, 9, -9, 9)
ax = axes[0]
im = ax.imshow(np.clip(slope, 0, 25), extent=extent, origin="upper", cmap="magma")
ax.contour(np.linspace(-9, 9, n), np.linspace(9, -9, n), slope, levels=[11], colors="cyan",
           linewidths=0.6)
colors = ["#e5e5e5", "#55d6ff", "#ffd23f", "#9bff6a"]
for i, run in enumerate(RUNS):
    label, bag = run.split("=", 1)
    path, _ = read(bag)
    if len(path):
        ax.plot(path[:, 0], path[:, 1], color=colors[i % 4], lw=2, label=label)
ax.plot(*GOAL, marker="*", color="red", ms=16, label="goal")
ax.plot(0, 0, marker="o", color="white", ms=6)
ax.set_xlim(-8, 2); ax.set_ylim(-5, 3)
ax.set_title("Ground-truth paths over terrain slope (cyan = 11 deg limit)")
ax.legend(loc="upper right", fontsize=8)
fig.colorbar(im, ax=ax, label="slope (deg)", shrink=0.8)

for i, run in enumerate(RUNS):
    label, bag = run.split("=", 1)
    path, costmap = read(bag)
    ax = axes[1 + i]
    if costmap is not None:
        info = costmap.info
        grid = np.array(costmap.data, dtype=float).reshape(info.height, info.width)
        grid[grid < 0] = np.nan
        x0, y0 = info.origin.position.x, info.origin.position.y
        ax.imshow(grid, origin="lower", cmap="inferno", vmin=0, vmax=100,
                  extent=(x0, x0 + info.width * info.resolution, y0, y0 + info.height * info.resolution))
    if len(path):
        ax.plot(path[:, 0], path[:, 1], color="#55d6ff", lw=1.5)
        ax.plot(path[-1, 0], path[-1, 1], marker="o", color="#55d6ff")
    ax.plot(*GOAL, marker="*", color="red", ms=16)
    ax.set_xlim(-8, 2); ax.set_ylim(-5, 3)
    ax.set_title(f"{label}: final global costmap (white/yellow = lethal)")
fig.savefig(OUT, dpi=110)
print(OUT)
