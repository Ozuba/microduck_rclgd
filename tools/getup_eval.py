#!/usr/bin/env python3
"""Fall and get-up test: pushes the standing robot front, back, left and right (the simulator's
~/push) and times how long the policy takes to stand it back up.

    ros2 run microduck_rclgd microduck_rclgd
    python3 scripts/policy_runner.py                  # velstand + the runtime's fall recovery
    python3 tools/getup_eval.py [--impulse 0.3]       # ~1 min; compare with mujoco_reference.py --getup
"""
import argparse
import math
import sys
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
import microduck_policy as mp  # noqa: E402


class GetupEval(Node):
    def __init__(self):
        super().__init__("getup_eval")
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_odom, 10)
        self.create_subscription(String, "/policy_runner/active", self.on_active, 10)
        self.push = self.create_client(Trigger, "/microduck/push")
        self.params = self.create_client(SetParameters, "/microduck/set_parameters")
        self.mode = "?"
        self.state = None  # (sim time, tilt, height)

    def on_active(self, msg: String):
        self.mode = msg.data

    def on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))
        self.state = (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, tilt, msg.pose.pose.position.z)

    def wait(self, seconds, record=None, since=None):
        end = time.monotonic() + seconds
        last = None
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            if record is not None and self.state is not None and self.state[0] != last:
                last = self.state[0]
                record.append((self.state[0] - since, self.state[1], self.state[2], self.mode))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--impulse", type=float, default=0.3, help="push strength on the trunk, N·s")
    args = parser.parse_args()
    rclpy.init()
    node = GetupEval()
    if not (node.push.wait_for_service(timeout_sec=10.0) and node.params.wait_for_service(timeout_sec=10.0)):
        sys.exit("simulator not found")
    impulse = Parameter(name="push_impulse", value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=args.impulse))
    rclpy.spin_until_future_complete(node, node.params.call_async(SetParameters.Request(parameters=[impulse])))
    trials = []
    try:
        for direction in mp.GETUP_DIRECTIONS:
            node.wait(mp.GETUP_SETTLE_S)
            if node.state is None or node.state[1] > mp.UPRIGHT_TILT_DEG:
                print(f"push {direction}: robot not standing before the push, skipped")
                continue
            future = node.push.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future)
            samples = []
            node.wait(mp.GETUP_WATCH_S, record=samples, since=node.state[0])
            trials.append((future.result().message.split(",")[0], samples))
    finally:
        print("\n".join(mp.summarize_getup(trials)))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
