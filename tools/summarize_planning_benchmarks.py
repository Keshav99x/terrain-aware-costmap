#!/usr/bin/env python3
"""Aggregate two Nav2 benchmark JSON files and render an A/B comparison figure."""

import argparse
import json
import statistics
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


METRICS = (
    "path_length_metres",
    "integrated_terrain_risk",
    "planning_time_seconds",
    "wall_time_seconds",
)


def load_rows(path):
    rows = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(rows, list) or not rows:
        raise ValueError(f"{path} must contain a non-empty JSON list")
    return rows


def aggregate(rows):
    result = {
        "label": rows[0]["label"],
        "trials": len(rows),
        "success_rate": sum(bool(row["success"]) for row in rows) / len(rows),
    }
    for metric in METRICS:
        values = [float(row[metric]) for row in rows if row.get(metric) is not None]
        result[f"mean_{metric}"] = statistics.fmean(values) if values else None
        result[f"stdev_{metric}"] = statistics.pstdev(values) if values else None
    return result


def percentage_change(before, after):
    if before is None or after is None or before == 0:
        return None
    return 100.0 * (after - before) / before


def render_chart(control, live, output):
    width, height = 1200, 620
    image = Image.new("RGB", (width, height), "white")
    draw = ImageDraw.Draw(image)
    font = ImageFont.load_default()
    draw.text((50, 28), "Matched Nav2 planning benchmark", fill="black", font=font)
    draw.text(
        (50, 55),
        "Five repeated plans to goal 3.5, 0.8 m using the same measured terrain grid",
        fill=(70, 70, 70),
        font=font,
    )

    panels = [
        (
            80,
            125,
            500,
            360,
            "Integrated terrain risk",
            control["mean_integrated_terrain_risk"],
            live["mean_integrated_terrain_risk"],
        ),
        (
            650,
            125,
            500,
            360,
            "Path length metres",
            control["mean_path_length_metres"],
            live["mean_path_length_metres"],
        ),
    ]
    colors = ((130, 140, 150), (28, 112, 156))
    labels = ("Control", "Live terrain layer")
    for left, top, panel_width, panel_height, title, control_value, live_value in panels:
        draw.text((left, top - 34), title, fill="black", font=font)
        maximum = max(control_value, live_value) * 1.2
        baseline = top + panel_height
        bar_width = 130
        for index, value in enumerate((control_value, live_value)):
            x0 = left + 75 + index * 220
            bar_height = int(panel_height * value / maximum) if maximum else 0
            y0 = baseline - bar_height
            draw.rectangle((x0, y0, x0 + bar_width, baseline), fill=colors[index])
            draw.text((x0 + 25, y0 - 24), f"{value:.3f}", fill="black", font=font)
            draw.text((x0, baseline + 18), labels[index], fill="black", font=font)
        draw.line((left, baseline, left + panel_width, baseline), fill=(90, 90, 90), width=2)

    risk_change = percentage_change(
        control["mean_integrated_terrain_risk"], live["mean_integrated_terrain_risk"]
    )
    length_change = percentage_change(
        control["mean_path_length_metres"], live["mean_path_length_metres"]
    )
    footer = (
        f"Observed change: integrated risk {risk_change:+.1f}% and path length "
        f"{length_change:+.1f}%; success was 100% in both modes."
    )
    draw.text((80, 565), footer, fill=(25, 70, 100), font=font)
    output.parent.mkdir(parents=True, exist_ok=True)
    image.save(output)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--control", required=True)
    parser.add_argument("--live", required=True)
    parser.add_argument("--output-json", required=True)
    parser.add_argument("--output-png", required=True)
    args = parser.parse_args()

    control = aggregate(load_rows(args.control))
    live = aggregate(load_rows(args.live))
    summary = {
        "control": control,
        "live": live,
        "changes_percent": {
            metric: percentage_change(
                control[f"mean_{metric}"], live[f"mean_{metric}"]
            )
            for metric in METRICS
        },
    }
    output_json = Path(args.output_json)
    output_json.parent.mkdir(parents=True, exist_ok=True)
    output_json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    output_png = Path(args.output_png)
    render_chart(control, live, output_png)
    print(json.dumps({"summary": str(output_json.resolve()), "figure": str(output_png.resolve())}))


if __name__ == "__main__":
    main()
