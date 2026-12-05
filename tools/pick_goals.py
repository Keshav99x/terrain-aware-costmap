"""Pick reachable Nav2 goals for a world from its true heightmap and rocks.

Cells are traversable when the true slope (0.2 m smoothing) is below
--max-slope and they are at least --rock-clearance from every rock edge.
Goals are drawn from the traversable region connected to the spawn point,
at least --edge-clearance inside it, and visited as a route: each goal is
--min-leg..--max-leg metres from the previous one. Prints the GOALS string
for tools/run_slam_trial.bash. World from COSTMAP_WORLD_DIR or the package.
Usage: python3 tools/pick_goals.py [--count 4] [--seed 0]
"""
import argparse
import math

import numpy as np
from scipy import ndimage

from lethal_accuracy import HEIGHT, N, rock_clearance


def traversable_region(max_slope, clearance):
    res = 18.0 / (N - 1)
    gy, gx = np.gradient(HEIGHT, res)
    slope = ndimage.uniform_filter(np.degrees(np.arctan(np.hypot(gx, gy))), size=int(0.2 / res))
    xs = -9.0 + np.arange(N) * res
    ys = 9.0 - np.arange(N) * res
    x, y = np.meshgrid(xs, ys)
    free = slope < max_slope
    free &= rock_clearance(x, y) > clearance
    labels, _ = ndimage.label(free)
    centre = labels[N // 2, N // 2]
    if centre == 0:
        raise RuntimeError("Spawn point is not on traversable ground")
    region = labels == centre
    inner = ndimage.distance_transform_edt(region) * res
    return x, y, region, inner


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--count", type=int, default=4)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--max-slope", type=float, default=10.5)
    parser.add_argument("--rock-clearance", type=float, default=0.4)
    parser.add_argument("--edge-clearance", type=float, default=0.35)
    parser.add_argument("--min-leg", type=float, default=2.0)
    parser.add_argument("--max-leg", type=float, default=4.0)
    args = parser.parse_args()
    x, y, region, inner = traversable_region(args.max_slope, args.rock_clearance)
    ok = region & (inner >= args.edge_clearance) & (np.abs(x) < 8.0) & (np.abs(y) < 8.0)
    cx, cy = x[ok], y[ok]
    rng = np.random.default_rng(args.seed)
    goals, last = [], (0.0, 0.0)
    for _ in range(args.count):
        d = np.hypot(cx - last[0], cy - last[1])
        choice = np.flatnonzero((d >= args.min_leg) & (d <= args.max_leg))
        if choice.size == 0:
            raise RuntimeError(f"No goal {args.min_leg}-{args.max_leg} m from {last}")
        i = rng.choice(choice)
        last = (round(float(cx[i]), 2), round(float(cy[i]), 2))
        goals.append(last)
    print(f"traversable area connected to spawn: {region.sum() * (18.0 / (N - 1)) ** 2:.0f} m^2")
    print("GOALS=\"" + " ".join(f"{gx},{gy}" for gx, gy in goals) + "\"")


if __name__ == "__main__":
    main()
