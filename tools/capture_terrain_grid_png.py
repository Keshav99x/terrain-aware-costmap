#!/usr/bin/env python3
"""Capture the live sensor-derived terrain risk grid as a labelled PNG."""

import argparse
import json
from pathlib import Path

import rclpy
from nav_msgs.msg import OccupancyGrid
from PIL import Image, ImageDraw, ImageFont
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def risk_color(value):
    if value < 0:
        return (220, 224, 228)
    ratio = max(0.0, min(1.0, value / 100.0))
    return (
        int(255 * min(1.0, ratio * 2.0)),
        int(230 * max(0.0, 1.0 - abs((ratio * 2.0) - 1.0))),
        int(80 * (1.0 - ratio)),
    )


class TerrainGridCapture(Node):
    def __init__(self, args):
        super().__init__("terrain_grid_png_capture")
        self.args = args
        self.done = False
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(OccupancyGrid, args.topic, self._capture, qos)
        self.create_timer(args.timeout, self._timeout)

    def _capture(self, message):
        width = message.info.width
        height = message.info.height
        known_indices = [index for index, value in enumerate(message.data) if value >= 0]
        image = Image.new("RGB", (width, height))
        image.putdata([risk_color(value) for value in message.data])
        image = image.transpose(Image.Transpose.FLIP_TOP_BOTTOM)
        if known_indices:
            known_x = [index % width for index in known_indices]
            known_y = [index // width for index in known_indices]
            margin = 4
            left = max(0, min(known_x) - margin)
            right = min(width, max(known_x) + margin + 1)
            top = max(0, height - 1 - max(known_y) - margin)
            bottom = min(height, height - min(known_y) + margin)
            image = image.crop((left, top, right, bottom))
        scale = max(2, min(10, self.args.image_width // max(width, 1)))
        image = image.resize((width * scale, height * scale), Image.Resampling.NEAREST)

        canvas = Image.new("RGB", (image.width, image.height + 92), "white")
        canvas.paste(image, (0, 0))
        draw = ImageDraw.Draw(canvas)
        font = ImageFont.load_default()
        known = [value for value in message.data if value >= 0]
        details = (
            f"frame={message.header.frame_id}  full grid={width}x{height}  "
            f"resolution={message.info.resolution:.2f} m/cell  display=cropped to observations"
        )
        summary = (
            f"sensor-derived cells={len(known)}  "
            f"max risk={max(known) / 100.0:.2f}  "
            f"mean risk={sum(known) / (100.0 * len(known)):.2f}"
            if known
            else "No valid terrain cells were available"
        )
        draw.text(
            (12, image.height + 10),
            "Live robot-centred elevation risk grid",
            fill="black",
            font=font,
        )
        draw.text((12, image.height + 32), details, fill="black", font=font)
        draw.text((12, image.height + 54), summary, fill=(120, 35, 0), font=font)
        draw.text(
            (12, image.height + 73),
            "gray=unobserved  yellow=moderate  red=high risk",
            fill=(70, 70, 70),
            font=font,
        )

        output = Path(self.args.output)
        output.parent.mkdir(parents=True, exist_ok=True)
        canvas.save(output)
        print(
            json.dumps(
                {
                    "output": str(output.resolve()),
                    "known_cells": len(known),
                    "max_risk": max(known) / 100.0 if known else None,
                    "mean_risk": sum(known) / (100.0 * len(known)) if known else None,
                },
                indent=2,
            )
        )
        self.done = True
        rclpy.shutdown()

    def _timeout(self):
        if not self.done:
            print(json.dumps({"error": "timed out waiting for the terrain risk grid"}))
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/terrain/risk_grid")
    parser.add_argument("--output", required=True)
    parser.add_argument("--timeout", type=float, default=15.0)
    parser.add_argument("--image-width", type=int, default=900)
    args = parser.parse_args()

    rclpy.init()
    node = TerrainGridCapture(args)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
