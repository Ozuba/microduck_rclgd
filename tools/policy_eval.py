#!/usr/bin/env python3
"""Scores a running policy on the simulator: drives microduck_policy.EVAL_SCHEDULE on /cmd_vel and
records the trunk pose from /ground_truth/odom (scored by microduck_policy.summarize).

    ros2 run microduck_rclgd microduck_rclgd
    python3 scripts/policy_runner.py
    python3 tools/policy_eval.py          # ~36 s; compare with tools/mujoco_reference.py
"""
import math
import sys
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
import microduck_policy as mp  # noqa: E402


class Eval(Node):
    def __init__(self):
        super().__init__("policy_eval")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_odom, 10)
        self.t0 = None
        self.samples = []
        self.done = False

    def on_odom(self, msg: Odometry):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = stamp
        t = stamp - self.t0
        label, twist = mp.schedule_command(t)
        if label is None:
            self.pub.publish(Twist())
            self.done = True
            return
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.angular.z = twist
        self.pub.publish(cmd)
        q, p = msg.pose.pose.orientation, msg.pose.pose.position
        up_z = 1 - 2 * (q.x * q.x + q.y * q.y)  # body z axis . world z
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, up_z))))
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.samples.append((t, label, p.x, p.y, yaw, p.z, tilt))


def main():
    rclpy.init()
    node = Eval()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        print("\n".join(mp.summarize(node.samples)))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
