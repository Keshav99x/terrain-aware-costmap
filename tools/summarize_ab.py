"""Summarise A/B navigation runs from tools/run_slam_trial.bash bags.

Bag names must be <route>_<condition>_<run>, e.g. r1_on_2. Legs come from
tools/phase1_metrics.py (ground truth). Prints a markdown table per route and
over all routes, then paired comparisons against a reference condition: legs
are paired by (route, leg index, run), and a two-sided Wilcoxon signed-rank
test is applied to each metric over the pairs where both legs exist.
Bags from several worlds: --world ROUTE=WORLD_DIR (repeatable) selects the
ground truth per route prefix (e.g. --world s1=output/worlds/seed_1).
Usage: python3 tools/summarize_ab.py --reference on [--world R=DIR ...] BAG_DIR ...
"""
import argparse
import contextlib
import io
import re
import warnings
from collections import defaultdict

import numpy as np
from scipy.stats import wilcoxon

import lethal_accuracy
import phase1_metrics

warnings.filterwarnings("ignore", module="scipy")

METRICS = [("true_success", "true success (<= 0.5 m)"), ("goal_dist", "true end distance to goal (m)"),
           ("risk_mean", "mean true risk"), ("risk_max", "max true risk"),
           ("steep_frac", "path on >11 deg"), ("tilt_max", "max tilt (deg)"),
           ("slip_p95", "slip p95 (m/s)"), ("rock_min", "min rock clearance (m)"),
           ("path_m", "path (m)"), ("inefficiency", "path / straight line"),
           ("elev_change", "cumulative elevation change (m)"),
           ("recoveries", "recoveries"), ("time_s", "time (s)")]


def load(bags, worlds=None):
    worlds = worlds or {}
    legs = []
    for bag in bags:
        name = bag.rstrip("/").split("/")[-1]
        m = re.match(r"(.+?)_(.+)_(\d+)$", name)
        if not m:
            raise SystemExit(f"Bag name {name} is not <route>_<condition>_<run>")
        route, condition, run = m[1], m[2], int(m[3])
        if "INVALID" in open(bag.rstrip("/") + ".goals.log").read():
            print(f"skipping invalid run {name}")
            continue
        lethal_accuracy.set_world(worlds.get(route))
        with contextlib.redirect_stdout(io.StringIO()):
            rows = phase1_metrics.evaluate(bag.rstrip("/"))
        for row in rows:
            legs.append({"route": route, "condition": condition, "run": run, **row})
    return legs


def table(legs, title):
    groups = defaultdict(list)
    for leg in legs:
        groups[leg["condition"]].append(leg)
    print(f"\n### {title}\n")
    print("| Condition | Legs | Nav2 SUCCEEDED | " + " | ".join(label for _, label in METRICS) + " |")
    print("|---" * (3 + len(METRICS)) + "|")
    for condition, rows in sorted(groups.items()):
        ok = sum(r["status"] == "SUCCEEDED" for r in rows)
        cells = []
        for key, _ in METRICS:
            values = np.array([r[key] for r in rows], dtype=float)
            values = values[np.isfinite(values)]
            if key == "rock_min":
                cells.append(f"{values.min():.2f} (min)")
            else:
                cells.append(f"{values.mean():.3f} ± {values.std(ddof=1) if len(values) > 1 else 0:.3f}")
        print(f"| {condition} | {len(rows)} | {ok}/{len(rows)} ({100 * ok / len(rows):.0f} %) | "
              + " | ".join(cells) + " |")


def paired(legs, reference):
    index = {(l["route"], l["leg"], l["run"], l["condition"]): l for l in legs}
    conditions = sorted({l["condition"] for l in legs} - {reference})
    print(f"\n### Paired comparison against '{reference}' (Wilcoxon, two-sided)\n")
    print("| Condition | Metric | Pairs | Median difference (condition - reference) | p |")
    print("|---|---|---|---|---|")
    for condition in conditions:
        for key, label in METRICS:
            diffs = []
            for (route, leg, run, cond), ref in index.items():
                if cond != reference:
                    continue
                other = index.get((route, leg, run, condition))
                if other and np.isfinite(other[key]) and np.isfinite(ref[key]):
                    diffs.append(other[key] - ref[key])
            if len(diffs) < 5:
                continue
            diffs = np.array(diffs)
            p = wilcoxon(diffs).pvalue if np.any(diffs != 0) else 1.0
            print(f"| {condition} | {label} | {len(diffs)} | {np.median(diffs):+.3f} | {p:.3g} |")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--reference", default="on")
    parser.add_argument("--world", action="append", default=[],
                        help="ROUTE=WORLD_DIR ground truth for bags of that route")
    parser.add_argument("bags", nargs="+")
    args = parser.parse_args()
    legs = load(args.bags, dict(item.split("=", 1) for item in args.world))
    for route in sorted({l["route"] for l in legs}):
        table([l for l in legs if l["route"] == route], f"Route {route}")
    table(legs, "All routes")
    paired(legs, args.reference)


if __name__ == "__main__":
    main()
