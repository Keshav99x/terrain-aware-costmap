"""Plot ground-truth paths of A/B runs over the true slope map and rocks.

Usage: python3 tools/plot_ab_paths.py OUT.png "TITLE" label=BAG_DIR [label=BAG_DIR ...]
Goals are read from each bag's .goals.log. Ground truth: packaged world or
COSTMAP_WORLD_DIR (see tools/lethal_accuracy.py).
"""
import re
import sys

import matplotlib
import numpy as np

import lethal_accuracy as truth
from phase1_metrics import read_gt

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

COLOURS = ["tab:blue", "tab:orange", "tab:green", "tab:purple", "tab:brown"]


def main():
    out, title, runs = sys.argv[1], sys.argv[2], sys.argv[3:]
    grid = np.linspace(-9, 9, 361)
    gx, gy = np.meshgrid(grid, grid)
    slope = truth.true_slope(gx, gy)
    fig, ax = plt.subplots(figsize=(7.5, 6.5))
    image = ax.imshow(np.clip(slope, 0, 25), origin="lower", extent=(-9, 9, -9, 9),
                      cmap="Greys", vmin=0, vmax=25)
    ax.contour(gx, gy, slope, levels=[11.0], colors="firebrick", linewidths=0.6)
    for x, y, r in truth.ROCKS:
        ax.add_patch(plt.Circle((x, y), r, color="saddlebrown", alpha=0.8))
    xs, ys = [0.0], [0.0]
    for colour, run in zip(COLOURS, runs):
        label, bag = run.split("=", 1)
        _, gt = read_gt(bag)
        ax.plot(gt[:, 1], gt[:, 2], color=colour, lw=1.4, label=label)
        xs += list(gt[:, 1])
        ys += list(gt[:, 2])
        goals = [tuple(map(float, m)) for m in re.findall(
            r"goal \(([-0-9.]+),([-0-9.]+)\)", open(bag + ".goals.log").read())]
    for i, (x, y) in enumerate(goals):
        ax.plot(x, y, "k*", ms=11)
        ax.annotate(str(i + 1), (x, y), textcoords="offset points", xytext=(5, 5))
        xs.append(x)
        ys.append(y)
    ax.plot(0, 0, "ko", ms=6)
    pad = 1.2
    ax.set_xlim(min(xs) - pad, max(xs) + pad)
    ax.set_ylim(min(ys) - pad, max(ys) + pad)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(title)
    ax.legend(loc="best", fontsize=8)
    fig.colorbar(image, ax=ax, label="true slope (deg); red contour = 11 deg limit")
    fig.tight_layout()
    fig.savefig(out, dpi=130)


if __name__ == "__main__":
    main()
