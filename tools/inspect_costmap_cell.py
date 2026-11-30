#!/usr/bin/env python3
"""Print the costmap value at a requested world coordinate."""

import argparse
import json
import math

import rclpy
from nav2_msgs.msg import Costmap
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class CostmapCellInspector(Node):
    def __init__(self, topic, world_x, world_y, timeout):
        super().__init__("costmap_cell_inspector")
        self.world_x = world_x
        self.world_y = world_y
        self.received = False
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(Costmap, topic, self._inspect, qos)
        self.create_timer(timeout, self._time_out)

    def _inspect(self, message):
        metadata = message.metadata
        origin = metadata.origin
        yaw = 2.0 * math.atan2(origin.orientation.z, origin.orientation.w)
        dx = self.world_x - origin.position.x
        dy = self.world_y - origin.position.y
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        cell_x = math.floor(local_x / metadata.resolution)
        cell_y = math.floor(local_y / metadata.resolution)

        result = {
            "topic_frame": message.header.frame_id,
            "world": {"x": self.world_x, "y": self.world_y},
            "cell": {"x": cell_x, "y": cell_y},
            "map_size": {"x": metadata.size_x, "y": metadata.size_y},
            "resolution": metadata.resolution,
        }
        if 0 <= cell_x < metadata.size_x and 0 <= cell_y < metadata.size_y:
            result["cost"] = message.data[cell_y * metadata.size_x + cell_x]
        else:
            result["error"] = "coordinate is outside the current costmap"

        print(json.dumps(result, indent=2))
        self.received = True
        rclpy.shutdown()

    def _time_out(self):
        if not self.received:
            print(json.dumps({"error": "timed out waiting for a costmap"}))
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/global_costmap/costmap_raw")
    parser.add_argument("--x", type=float, required=True)
    parser.add_argument("--y", type=float, required=True)
    parser.add_argument("--timeout", type=float, default=10.0)
    args = parser.parse_args()

    rclpy.init()
    node = CostmapCellInspector(args.topic, args.x, args.y, args.timeout)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
