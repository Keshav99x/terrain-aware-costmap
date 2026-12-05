#!/usr/bin/env python3
"""Recover from lost lifecycle replies during simulation bringup.

The launch file configures SLAM Toolbox, waits for the "configured" event and
only then activates it. On a loaded machine the DDS reply to the configure
request is sometimes lost ("failed to send response to
/slam_toolbox/change_state (timeout)"), so SLAM stays inactive, no map frame
appears and Nav2 aborts its bringup. This node activates (or configures)
SLAM Toolbox if it is still not active after ``grace`` seconds, well inside
the costmaps' 30 s wait for the map frame. It does not restart Nav2: a
lifecycle RESET + STARTUP of the Nav2 container crashed it (segfault while
route_server reconfigured, Jazzy, 5 Dec 2026); it only reports when Nav2 is
still inactive. It exits when both are active or after ``timeout`` seconds.
"""

import time

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node
from std_srvs.srv import Trigger


class BringupWatchdog(Node):

    def __init__(self):
        super().__init__("bringup_watchdog")
        self.slam_node = self.declare_parameter("slam_node", "slam_toolbox").value
        self.nav2_manager = self.declare_parameter(
            "nav2_manager", "lifecycle_manager_navigation").value
        self.grace = float(self.declare_parameter("grace", 8.0).value)
        self.nav2_grace = float(self.declare_parameter("nav2_grace", 60.0).value)
        self.timeout = float(self.declare_parameter("timeout", 240.0).value)
        self.get_state = self.create_client(GetState, f"/{self.slam_node}/get_state")
        self.change_state = self.create_client(ChangeState, f"/{self.slam_node}/change_state")
        self.nav2_active = self.create_client(Trigger, f"/{self.nav2_manager}/is_active")

    def call(self, client, request, timeout=5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result() if future.done() else None

    def slam_state(self):
        result = self.call(self.get_state, GetState.Request())
        return None if result is None else result.current_state.id

    def nav2_is_active(self):
        result = self.call(self.nav2_active, Trigger.Request())
        return bool(result and result.success)

    def run(self):
        start = time.monotonic()
        slam_active_since = None
        reported = False
        while rclpy.ok() and time.monotonic() - start < self.timeout:
            elapsed = time.monotonic() - start
            state = self.slam_state()
            if state == State.PRIMARY_STATE_ACTIVE:
                slam_active_since = slam_active_since or time.monotonic()
            elif state == State.PRIMARY_STATE_INACTIVE and elapsed > self.grace:
                self.get_logger().warn("SLAM Toolbox still inactive: activating it")
                request = ChangeState.Request()
                request.transition.id = Transition.TRANSITION_ACTIVATE
                self.call(self.change_state, request)
            elif state == State.PRIMARY_STATE_UNCONFIGURED and elapsed > self.grace:
                self.get_logger().warn("SLAM Toolbox still unconfigured: configuring it")
                request = ChangeState.Request()
                request.transition.id = Transition.TRANSITION_CONFIGURE
                self.call(self.change_state, request)

            if slam_active_since is not None:
                if self.nav2_is_active():
                    self.get_logger().info("SLAM Toolbox and Nav2 are active")
                    return
                if not reported and time.monotonic() - slam_active_since > self.nav2_grace:
                    reported = True
                    self.get_logger().error(
                        "Nav2 still not active although SLAM is running; restart the launch")
            time.sleep(1.0)
        self.get_logger().error("Bringup watchdog timed out")


def main():
    rclpy.init()
    node = BringupWatchdog()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
