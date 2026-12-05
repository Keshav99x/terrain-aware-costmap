#!/usr/bin/env python3
"""SLAM health monitor and adaptive scan gate (Phase 4, adaptive SLAM).

Subscribes to the scans SLAM would use, scores each scan's scan-matching
information (smallest eigenvalue of the point-to-line information matrix x
number of line returns, see scan_localizability.py), smooths it over
``window`` seconds and switches between two operating modes:

  NOMINAL   SLAM Toolbox matches scans as usual;
  DEGRADED  SLAM Toolbox is paused (service pause_new_measurements): it still
            receives every scan, so its map->odom transform keeps a fresh
            stamp, but adds no new scans, so its map->odom correction stays
            fixed and the pose follows the 3-D EKF odometry.

Withholding scans instead (first version) froze the map->odom stamp, which
is derived from the last scan, and Nav2 aborted goals on TF extrapolation.

DEGRADED is entered when the smoothed information drops below
``degrade_below`` and left when it stays above ``recover_above`` for
``recover_hold`` seconds (hysteresis). ``mode`` = adaptive | open (always
forward, i.e. fixed-nominal) | closed (never forward, i.e. EKF only).
Publishes /slam_health (diagnostic_msgs/DiagnosticArray) and
/slam_health/degraded (std_msgs/Bool) for logging and costmap coupling.
"""

from collections import deque

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scan_localizability import localizability
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import Pause
from std_msgs.msg import Bool


class AdaptiveScanGate(Node):

    def __init__(self):
        super().__init__("adaptive_scan_gate")
        self.input_topic = self.declare_parameter("input_topic", "/scan_filtered").value
        self.output_topic = self.declare_parameter("output_topic", "/scan_slam").value
        self.mode = self.declare_parameter("mode", "adaptive").value
        self.window = float(self.declare_parameter("window", 2.0).value)
        self.degrade_below = float(self.declare_parameter("degrade_below", 4.0).value)
        self.recover_above = float(self.declare_parameter("recover_above", 8.0).value)
        self.recover_hold = float(self.declare_parameter("recover_hold", 2.0).value)
        if self.mode not in ("adaptive", "open", "closed"):
            raise ValueError("mode must be adaptive, open or closed")
        self.history = deque()
        self.degraded = self.mode == "closed"
        self.recover_since = None
        self.slam_paused = False      # state we have confirmed with SLAM Toolbox
        self.pause_pending = None     # outstanding toggle request
        self.counts = {"scans": 0, "degraded_scans": 0, "switches": 0, "pause_toggles": 0}
        self.pause_client = self.create_client(
            Pause, self.declare_parameter(
                "pause_service", "/slam_toolbox/pause_new_measurements").value)
        self.publisher = self.create_publisher(LaserScan, self.output_topic, qos_profile_sensor_data)
        self.state_publisher = self.create_publisher(Bool, "/slam_health/degraded", 10)
        self.diagnostic_publisher = self.create_publisher(DiagnosticArray, "/slam_health", 10)
        self.create_subscription(LaserScan, self.input_topic, self.callback, qos_profile_sensor_data)
        self.get_logger().info(
            f"Adaptive scan gate ({self.mode}): {self.input_topic} -> {self.output_topic}, "
            f"degrade below {self.degrade_below}, recover above {self.recover_above} "
            f"for {self.recover_hold} s")

    def sync_pause(self):
        """Toggle SLAM Toolbox's pause until it matches self.degraded."""
        if self.pause_pending is not None:
            if not self.pause_pending.done():
                return
            result = self.pause_pending.result()
            self.pause_pending = None
            if result is not None and result.status:
                self.slam_paused = not self.slam_paused
                self.counts["pause_toggles"] += 1
        if self.slam_paused != self.degraded and self.pause_client.service_is_ready():
            self.pause_pending = self.pause_client.call_async(Pause.Request())

    def callback(self, scan):
        t = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        score = localizability(scan.ranges, scan.angle_min, scan.angle_increment,
                               scan.range_min, scan.range_max)
        information = float(score["eigenvalues"][0] * score["line_returns"])
        self.history.append((t, information))
        while self.history and self.history[0][0] < t - self.window:
            self.history.popleft()
        smoothed = sum(v for _, v in self.history) / len(self.history)

        if self.mode == "adaptive":
            if not self.degraded and smoothed < self.degrade_below:
                self.degraded = True
                self.recover_since = None
                self.counts["switches"] += 1
                self.get_logger().warn(f"SLAM input DEGRADED (information {smoothed:.1f})")
            elif self.degraded:
                if smoothed > self.recover_above:
                    self.recover_since = self.recover_since or t
                    if t - self.recover_since >= self.recover_hold:
                        self.degraded = False
                        self.counts["switches"] += 1
                        self.get_logger().info(f"SLAM input NOMINAL (information {smoothed:.1f})")
                else:
                    self.recover_since = None

        self.counts["scans"] += 1
        self.counts["degraded_scans"] += int(self.degraded)
        self.publisher.publish(scan)
        self.sync_pause()
        self.state_publisher.publish(Bool(data=self.degraded))
        status = DiagnosticStatus(
            level=DiagnosticStatus.WARN if self.degraded else DiagnosticStatus.OK,
            name="adaptive_scan_gate",
            message="DEGRADED" if self.degraded else "NOMINAL",
            values=[KeyValue(key="information", value=f"{information:.2f}"),
                    KeyValue(key="information_smoothed", value=f"{smoothed:.2f}"),
                    KeyValue(key="valid_fraction", value=f"{score['valid_fraction']:.3f}"),
                    KeyValue(key="line_returns", value=str(score["line_returns"])),
                    *[KeyValue(key=k, value=str(v)) for k, v in self.counts.items()]])
        array = DiagnosticArray(status=[status])
        array.header.stamp = scan.header.stamp
        self.diagnostic_publisher.publish(array)


def main():
    rclpy.init()
    node = AdaptiveScanGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
