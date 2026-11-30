#!/usr/bin/env python3
"""Capture one live Nav2 costmap as a labelled PNG for experiment evidence."""

import argparse
import json
import math
from pathlib import Path

import rclpy
from nav2_msgs.msg import Costmap
from PIL import Image, ImageDraw, ImageFont
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def cost_color(cost):
    if cost == 255:
        return (215, 220, 225)
    if cost >= 254:
        return (130, 0, 0)
    if cost == 0:
        return (250, 250, 247)
    ratio = cost / 254.0
    return (255, int(238 * (1.0 - ratio)), int(90 * (1.0 - ratio)))


class CostmapCapture(Node):
    def __init__(self, args):
        super().__init__("costmap_png_capture")
        self.args = args
        self.done = False
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(Costmap, args.topic, self._capture, qos)
        self.create_timer(args.timeout, self._timeout)

    def _capture(self, message):
        metadata = message.metadata
        width = metadata.size_x
        height = metadata.size_y
        pixels = [cost_color(value) for value in message.data]
        image = Image.new("RGB", (width, height))
        image.putdata(pixels)
        image = image.transpose(Image.Transpose.FLIP_TOP_BOTTOM)

        scale = max(1, min(8, self.args.image_width // max(width, 1)))
        image = image.resize((width * scale, height * scale), Image.Resampling.NEAREST)
        canvas = Image.new("RGB", (image.width, image.height + 86), "white")
        canvas.paste(image, (0, 0))
        draw = ImageDraw.Draw(canvas)
        font = ImageFont.load_default()

        marker_cost = None
        marker_cell = None
        if self.args.x is not None and self.args.y is not None:
            origin = metadata.origin
            yaw = 2.0 * math.atan2(origin.orientation.z, origin.orientation.w)
            dx = self.args.x - origin.position.x
            dy = self.args.y - origin.position.y
            local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
            local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
            cell_x = math.floor(local_x / metadata.resolution)
            cell_y = math.floor(local_y / metadata.resolution)
            if 0 <= cell_x < width and 0 <= cell_y < height:
                marker_cost = message.data[cell_y * width + cell_x]
                marker_cell = (cell_x, cell_y)
                px = int((cell_x + 0.5) * scale)
                py = int((height - cell_y - 0.5) * scale)
                radius = max(5, scale * 2)
                draw.ellipse(
                    (px - radius, py - radius, px + radius, py + radius),
                    outline=(0, 55, 190),
                    width=max(2, scale // 2),
                )

        title = "Live Nav2 global costmap with evidence-weighted terrain risk"
        details = (
            f"frame={message.header.frame_id}  size={width}x{height}  "
            f"resolution={metadata.resolution:.3f} m/cell"
        )
        marker = (
            f"marked world point=({self.args.x:.2f}, {self.args.y:.2f}) m  "
            f"cell={marker_cell}  cost={marker_cost}"
            if marker_cell is not None
            else "Blue marker omitted or requested point is outside the current map"
        )
        draw.text((12, image.height + 10), title, fill="black", font=font)
        draw.text((12, image.height + 31), details, fill="black", font=font)
        draw.text((12, image.height + 52), marker, fill=(0, 55, 150), font=font)

        output = Path(self.args.output)
        output.parent.mkdir(parents=True, exist_ok=True)
        canvas.save(output)
        print(
            json.dumps(
                {
                    "output": str(output.resolve()),
                    "frame": message.header.frame_id,
                    "size": [width, height],
                    "resolution": metadata.resolution,
                    "marker_cell": marker_cell,
                    "marker_cost": marker_cost,
                },
                indent=2,
            )
        )
        self.done = True
        rclpy.shutdown()

    def _timeout(self):
        if not self.done:
            print(json.dumps({"error": "timed out waiting for a costmap"}))
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/global_costmap/costmap_raw")
    parser.add_argument("--output", required=True)
    parser.add_argument("--x", type=float)
    parser.add_argument("--y", type=float)
    parser.add_argument("--timeout", type=float, default=15.0)
    parser.add_argument("--image-width", type=int, default=900)
    args = parser.parse_args()
    if (args.x is None) != (args.y is None):
        parser.error("--x and --y must be supplied together")

    rclpy.init()
    node = CostmapCapture(args)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
