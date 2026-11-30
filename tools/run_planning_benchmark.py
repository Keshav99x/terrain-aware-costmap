#!/usr/bin/env python3
"""Run repeatable Nav2 planning trials and record path and terrain-risk metrics."""

import argparse
import csv
import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def parse_xy(value):
    try:
        x_text, y_text = value.split(",", maxsplit=1)
        return float(x_text), float(y_text)
    except ValueError as error:
        raise argparse.ArgumentTypeError("coordinates must use x,y format") from error


def make_pose(node, x, y):
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = node.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.w = 1.0
    return pose


class PlanningBenchmark(Node):
    def __init__(self, risk_topic, action_name):
        super().__init__("terrain_planning_benchmark")
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.risk_grid = None
        self.create_subscription(OccupancyGrid, risk_topic, self._risk_callback, qos)
        self.action_client = ActionClient(self, ComputePathToPose, action_name)

    def _risk_callback(self, message):
        self.risk_grid = message

    def wait_until_ready(self, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.risk_grid is not None and self.action_client.wait_for_server(timeout_sec=0.1):
                return True
        return False

    def _cell_risk(self, x, y):
        grid = self.risk_grid
        if grid is None:
            return None
        origin = grid.info.origin
        yaw = 2.0 * math.atan2(origin.orientation.z, origin.orientation.w)
        dx = x - origin.position.x
        dy = y - origin.position.y
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        cell_x = math.floor(local_x / grid.info.resolution)
        cell_y = math.floor(local_y / grid.info.resolution)
        if not (0 <= cell_x < grid.info.width and 0 <= cell_y < grid.info.height):
            return None
        value = grid.data[cell_y * grid.info.width + cell_x]
        return None if value < 0 else value / 100.0

    def run_trial(self, start, goal, planner_id, timeout):
        request = ComputePathToPose.Goal()
        request.start = make_pose(self, *start)
        request.goal = make_pose(self, *goal)
        request.planner_id = planner_id
        request.use_start = True

        started = time.monotonic()
        send_future = self.action_client.send_goal_async(request)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=timeout)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            return {
                "success": False,
                "error_code": -1,
                "error_message": "planner action rejected or timed out",
                "wall_time_seconds": time.monotonic() - started,
            }

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=timeout)
        wrapped_result = result_future.result()
        if wrapped_result is None:
            goal_handle.cancel_goal_async()
            return {
                "success": False,
                "error_code": -2,
                "error_message": "planner result timed out",
                "wall_time_seconds": time.monotonic() - started,
            }

        result = wrapped_result.result
        poses = result.path.poses
        path_length = 0.0
        integrated_risk = 0.0
        sampled_risks = []
        previous = None
        previous_risk = None
        for stamped_pose in poses:
            point = stamped_pose.pose.position
            risk = self._cell_risk(point.x, point.y)
            if risk is not None:
                sampled_risks.append(risk)
            if previous is not None:
                segment = math.hypot(point.x - previous[0], point.y - previous[1])
                path_length += segment
                if risk is not None and previous_risk is not None:
                    integrated_risk += segment * 0.5 * (risk + previous_risk)
            previous = (point.x, point.y)
            previous_risk = risk

        planning_time = result.planning_time.sec + result.planning_time.nanosec / 1e9
        return {
            "success": result.error_code == ComputePathToPose.Result.NONE,
            "error_code": int(result.error_code),
            "error_message": result.error_msg,
            "wall_time_seconds": time.monotonic() - started,
            "planning_time_seconds": planning_time,
            "path_pose_count": len(poses),
            "path_length_metres": path_length,
            "integrated_terrain_risk": integrated_risk,
            "mean_sampled_risk": (
                sum(sampled_risks) / len(sampled_risks) if sampled_risks else None
            ),
            "max_sampled_risk": max(sampled_risks) if sampled_risks else None,
            "risk_sample_count": len(sampled_risks),
        }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--label", default="live_terrain")
    parser.add_argument("--start", type=parse_xy, default=(-2.0, -0.5))
    parser.add_argument(
        "--goal",
        type=parse_xy,
        action="append",
        default=None,
        help="Repeatable x,y goal; may be supplied multiple times.",
    )
    parser.add_argument("--repetitions", type=int, default=3)
    parser.add_argument("--planner-id", default="GridBased")
    parser.add_argument("--action", default="/compute_path_to_pose")
    parser.add_argument("--risk-topic", default="/terrain/risk_grid")
    parser.add_argument("--timeout", type=float, default=20.0)
    parser.add_argument("--output-dir", default="output/benchmarks")
    args = parser.parse_args()
    if args.repetitions < 1:
        parser.error("--repetitions must be positive")
    goals = args.goal or [(2.2, -0.5), (2.4, 1.8), (1.8, 0.7)]

    rclpy.init()
    node = PlanningBenchmark(args.risk_topic, args.action)
    rows = []
    try:
        if not node.wait_until_ready(args.timeout):
            raise RuntimeError("timed out waiting for the risk grid and Nav2 planner action")
        for goal_index, goal in enumerate(goals, start=1):
            for repetition in range(1, args.repetitions + 1):
                result = node.run_trial(args.start, goal, args.planner_id, args.timeout)
                row = {
                    "label": args.label,
                    "goal_index": goal_index,
                    "repetition": repetition,
                    "start_x": args.start[0],
                    "start_y": args.start[1],
                    "goal_x": goal[0],
                    "goal_y": goal[1],
                    **result,
                }
                rows.append(row)
                print(json.dumps(row, sort_keys=True))
    finally:
        node.destroy_node()
        rclpy.shutdown()

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    json_path = output_dir / f"planning_{args.label}.json"
    csv_path = output_dir / f"planning_{args.label}.csv"
    json_path.write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    columns = sorted({key for row in rows for key in row})
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)
    print(json.dumps({"json": str(json_path.resolve()), "csv": str(csv_path.resolve())}))


if __name__ == "__main__":
    main()
