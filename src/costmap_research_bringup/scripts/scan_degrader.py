#!/usr/bin/env python3
"""Inject reproducible laser-scan degradation episodes (Phase 4 experiments).

Republishes ``input_topic`` on ``output_topic``. Inside each episode
("start:end" in seconds since the first scan, sim time) every range gets
Gaussian noise (``noise_std``), a share ``dropout`` of returns is removed,
returns beyond ``max_range`` are removed, and the sector
``blank_sector_deg`` = "from:to" (degrees, sensor frame) is blanked.
Outside episodes scans pass unchanged. Noise and dropout models follow the
lidar characterisation literature (range noise, mixed pixels) in
research_papers_log.md [S2, S3]; a fixed seed makes runs repeatable.
"""

import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


def parse_windows(text):
    windows = []
    for item in filter(None, (part.strip() for part in text.split(","))):
        start, end = (float(v) for v in item.split(":"))
        windows.append((start, end))
    return windows


class ScanDegrader(Node):

    def __init__(self):
        super().__init__("scan_degrader")
        self.input_topic = self.declare_parameter("input_topic", "/scan_filtered").value
        self.output_topic = self.declare_parameter("output_topic", "/scan_degraded").value
        self.windows = parse_windows(self.declare_parameter("episodes", "").value)
        self.noise_std = float(self.declare_parameter("noise_std", 0.05).value)
        self.dropout = float(self.declare_parameter("dropout", 0.4).value)
        self.max_range = float(self.declare_parameter("max_range", 0.0).value)
        sector = self.declare_parameter("blank_sector_deg", "").value
        self.sector = tuple(math.radians(float(v)) for v in sector.split(":")) if sector else None
        self.rng = np.random.default_rng(int(self.declare_parameter("seed", 7).value))
        self.start = None
        self.publisher = self.create_publisher(LaserScan, self.output_topic, qos_profile_sensor_data)
        self.active_publisher = self.create_publisher(Bool, "/scan_degrader/active", 10)
        self.create_subscription(LaserScan, self.input_topic, self.callback, qos_profile_sensor_data)
        self.get_logger().info(
            f"Scan degrader {self.input_topic} -> {self.output_topic}: episodes {self.windows}, "
            f"noise {self.noise_std} m, dropout {self.dropout}, max range {self.max_range}, "
            f"sector {sector or 'none'}")

    def active(self, stamp):
        t = stamp.sec + stamp.nanosec * 1e-9
        if self.start is None:
            self.start = t
        elapsed = t - self.start
        return any(start <= elapsed < end for start, end in self.windows)

    def callback(self, scan):
        active = self.active(scan.header.stamp)
        self.active_publisher.publish(Bool(data=active))
        if not active:
            self.publisher.publish(scan)
            return
        ranges = np.asarray(scan.ranges, dtype=np.float64)
        finite = np.isfinite(ranges)
        ranges[finite] += self.rng.normal(0.0, self.noise_std, int(finite.sum()))
        drop = self.rng.random(ranges.size) < self.dropout
        if self.max_range > 0.0:
            drop |= ranges > self.max_range
        if self.sector is not None:
            angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
            angles = np.mod(angles, 2 * math.pi)
            low, high = (np.mod(v, 2 * math.pi) for v in self.sector)
            drop |= (angles >= low) & (angles <= high) if low <= high else (
                (angles >= low) | (angles <= high))
        ranges[drop] = math.inf
        scan.ranges = ranges.astype(np.float32).tolist()
        self.publisher.publish(scan)


def main():
    rclpy.init()
    node = ScanDegrader()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
