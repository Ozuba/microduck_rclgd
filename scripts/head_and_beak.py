#!/usr/bin/env python3
"""Example joint-level client for the Microduck simulator.

Puts the robot on its virtual stand, sends the HOME pose, looks left and right, nods and
opens the beak, printing how well /joint_states follows /joint_commands.

    ros2 run microduck_rclgd microduck_rclgd          # in one terminal
    python3 scripts/head_and_beak.py                  # in another
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from sensor_msgs.msg import JointState

HOME = {
    "left_hip_yaw": 0.0, "left_hip_roll": -0.0873, "left_hip_pitch": -0.4579,
    "left_knee": -0.0049, "left_ankle": 0.4530,
    "neck_pitch": 0.3491, "head_pitch": 0.3491, "head_yaw": 0.0, "head_roll": 0.0,
    "right_hip_yaw": 0.0, "right_hip_roll": 0.0873, "right_hip_pitch": 0.4579,
    "right_knee": 0.0049, "right_ankle": -0.4530,
    "jaw": 0.0,
}


class HeadAndBeak(Node):
    def __init__(self):
        super().__init__("head_and_beak")
        self.pub = self.create_publisher(JointState, "/joint_commands", 10)
        self.create_subscription(JointState, "/joint_states", self.on_state, 10)
        self.state = {}
        self.t0 = self.get_clock().now()
        self.last_print = -1.0
        self.set_fixed_base(True)
        self.create_timer(0.02, self.tick)  # 50 Hz, the robot's control rate

    def set_fixed_base(self, value: bool):
        client = self.create_client(SetParameters, "/microduck/set_parameters")
        if not client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn("simulator not found, is it running?")
            return
        param = Parameter(name="fixed_base",
                          value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=value))
        client.call_async(SetParameters.Request(parameters=[param]))

    def on_state(self, msg: JointState):
        self.state = dict(zip(msg.name, msg.position))

    def tick(self):
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        goal = dict(HOME)
        if t > 1.0:
            goal["head_yaw"] = 0.8 * math.sin(0.8 * (t - 1.0))         # look left and right
            goal["head_pitch"] = HOME["head_pitch"] + 0.25 * math.sin(2.0 * t)  # nod
            goal["jaw"] = 0.25 * (1.0 - math.cos(3.0 * t))             # open and close the beak (0..0.5)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(goal)
        msg.position = list(goal.values())
        self.pub.publish(msg)

        if self.state and t - self.last_print >= 1.0:
            self.last_print = t
            errors = {j: goal[j] - self.state[j] for j in ("head_yaw", "head_pitch", "jaw")}
            self.get_logger().info("tracking error: " + ", ".join(f"{j} {e:+.3f}" for j, e in errors.items()))


def main():
    rclpy.init()
    node = HeadAndBeak()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
