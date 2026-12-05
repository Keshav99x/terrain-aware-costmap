#!/usr/bin/env python3
"""Remove 2-D lidar returns that land on the mapped terrain surface.

On uneven ground a planar lidar mounted 0.13 m above the wheels hits the
ground whenever the robot pitches or the terrain ahead rises. SLAM Toolbox and
the Nav2 obstacle layers then record those ground hits as walls. This node
projects every return into the map frame using the full 3-D transform (which
requires 3-D odometry) and compares its height with the live elevation map
published by terrain_elevation_mapper. Returns within ``ground_tolerance`` of
the mapped surface are terrain, which the TerrainRiskLayer already scores, so
they are replaced by +inf (no return). Returns clearly above the surface, such
as rock faces, and returns over unmapped cells are kept.
"""

import math

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener


def quaternion_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class TerrainScanFilter(Node):

    def __init__(self):
        super().__init__("terrain_scan_filter")
        self.input_topic = self.declare_parameter("input_topic", "/scan").value
        self.output_topic = self.declare_parameter("output_topic", "/scan_filtered").value
        self.elevation_topic = self.declare_parameter(
            "elevation_topic", "/terrain/elevation_grid").value
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.resolution = float(self.declare_parameter("resolution", 0.10).value)
        self.ground_tolerance = float(self.declare_parameter("ground_tolerance", 0.07).value)
        self.max_elevation_age = float(self.declare_parameter("max_elevation_age", 5.0).value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cell_keys = np.empty(0, dtype=np.int64)
        self.cell_heights = np.empty(0)
        self.elevation_stamp = None
        self.scans = 0
        self.removed = 0
        self.passthrough = 0

        elevation_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            PointCloud2, self.elevation_topic, self.elevation_callback, elevation_qos)
        self.create_subscription(
            LaserScan, self.input_topic, self.scan_callback, qos_profile_sensor_data)
        self.publisher = self.create_publisher(LaserScan, self.output_topic, qos_profile_sensor_data)
        self.create_timer(10.0, self.report)
        self.get_logger().info(
            f"Terrain scan filter: {self.input_topic} -> {self.output_topic}, "
            f"ground tolerance {self.ground_tolerance:.3f} m")

    def key(self, x, y):
        ix = np.floor(x / self.resolution).astype(np.int64)
        iy = np.floor(y / self.resolution).astype(np.int64)
        return ix * 1_000_003 + iy

    def elevation_callback(self, message):
        if message.header.frame_id != self.map_frame:
            self.get_logger().warn(
                f"Elevation grid frame {message.header.frame_id} != {self.map_frame}",
                throttle_duration_sec=10.0)
            return
        points = point_cloud2.read_points_numpy(message, field_names=("x", "y", "z"))
        if points.size == 0:
            return
        keys = self.key(points[:, 0], points[:, 1])
        order = np.argsort(keys)
        self.cell_keys = keys[order]
        self.cell_heights = points[order, 2].astype(np.float64)
        self.elevation_stamp = Time.from_msg(message.header.stamp)

    def scan_callback(self, scan):
        self.scans += 1
        output = LaserScan()
        output.header = scan.header
        output.angle_min = scan.angle_min
        output.angle_max = scan.angle_max
        output.angle_increment = scan.angle_increment
        output.time_increment = scan.time_increment
        output.scan_time = scan.scan_time
        output.range_min = scan.range_min
        output.range_max = scan.range_max
        output.intensities = scan.intensities
        ranges = np.asarray(scan.ranges, dtype=np.float64)

        fresh = (
            self.elevation_stamp is not None and self.cell_keys.size > 0 and
            (Time.from_msg(scan.header.stamp) - self.elevation_stamp).nanoseconds * 1e-9
            <= self.max_elevation_age
        )
        transform = None
        for stamp in (Time.from_msg(scan.header.stamp), Time()):
            # Fall back to the latest transform if the scan time is not yet
            # available (EKF and SLAM transforms can lag the lidar slightly).
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.map_frame, scan.header.frame_id, stamp,
                    timeout=Duration(seconds=0.02))
                break
            except TransformException:
                continue
        if not fresh or transform is None:
            self.passthrough += 1
            output.ranges = scan.ranges
            self.publisher.publish(output)
            return

        angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
        valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
        local = np.stack(
            (ranges * np.cos(angles), ranges * np.sin(angles), np.zeros_like(ranges)), axis=1)
        rotation = quaternion_matrix(transform.transform.rotation)
        t = transform.transform.translation
        world = local @ rotation.T + np.array([t.x, t.y, t.z])

        # Compare against the 3x3 neighbourhood to tolerate cell quantisation.
        best = np.full(ranges.size, np.inf)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                keys = self.key(world[:, 0] + dx * self.resolution,
                                world[:, 1] + dy * self.resolution)
                index = np.searchsorted(self.cell_keys, keys)
                index = np.clip(index, 0, self.cell_keys.size - 1)
                hit = self.cell_keys[index] == keys
                difference = np.where(hit, np.abs(world[:, 2] - self.cell_heights[index]), np.inf)
                best = np.minimum(best, difference)
        ground = valid & (best <= self.ground_tolerance)
        filtered = ranges.copy()
        filtered[ground] = math.inf
        self.removed += int(ground.sum())
        output.ranges = filtered.astype(np.float32).tolist()
        self.publisher.publish(output)

    def report(self):
        self.get_logger().info(
            f"scans={self.scans} passthrough={self.passthrough} "
            f"ground_returns_removed={self.removed}")


def main():
    rclpy.init()
    node = TerrainScanFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
