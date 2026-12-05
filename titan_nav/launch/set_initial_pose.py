#!/usr/bin/env python3
"""Seed AMCL at the warehouse spawn pose once the node is active."""

import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# Matches the default spawn in rsp.launch.py and the map origin.
SPAWN_X = 0.0
SPAWN_Y = 0.0
SPAWN_YAW = 0.0


class InitialPose(Node):
    def __init__(self):
        super().__init__("set_initial_pose")
        # use_sim_time is already declared by rclpy. It has to follow /clock,
        # otherwise the pose stamp is wall time and AMCL ignores it.
        from rclpy.parameter import Parameter
        self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", qos)
        self.state = self.create_client(GetState, "/amcl/get_state")

    def wait_until_active(self):
        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline and rclpy.ok():
            if not self.state.wait_for_service(timeout_sec=1.0):
                self.get_logger().info("Waiting for AMCL before setting the initial pose")
                continue
            future = self.state.call_async(GetState.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
            result = future.result()
            if result is not None and result.current_state.label == "active":
                return True
            time.sleep(0.5)
        return False

    def publish_pose(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        # Time 0 asks AMCL for the latest odom transform. A stamp from this
        # node is often a few milliseconds ahead of TF and gets rejected.
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0
        msg.pose.pose.position.x = SPAWN_X
        msg.pose.pose.position.y = SPAWN_Y
        msg.pose.pose.orientation.z = math.sin(SPAWN_YAW * 0.5)
        msg.pose.pose.orientation.w = math.cos(SPAWN_YAW * 0.5)
        # 5 cm and about 3 degrees. A zero covariance makes the filter singular.
        msg.pose.covariance[0] = 0.0025
        msg.pose.covariance[7] = 0.0025
        msg.pose.covariance[35] = 0.0025
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = InitialPose()
    if not node.wait_until_active():
        node.get_logger().error("AMCL did not become active; initial pose was not set")
        node.destroy_node()
        rclpy.shutdown()
        return 1
    # AMCL drops the first message if it arrives in the same moment it activates.
    for _ in range(3):
        node.publish_pose()
        node.get_logger().info(
            f"Set localization initial pose to x={SPAWN_X:.2f} y={SPAWN_Y:.2f} yaw={SPAWN_YAW:.2f}"
        )
        time.sleep(1.0)
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
