#!/usr/bin/env python3
"""Runs the official Microduck ONNX policies on the simulator, like the robot's own runtime.

    ros2 run microduck_rclgd microduck_rclgd                  # the simulator
    python3 scripts/policy_runner.py                          # velstand: stands, walks on /cmd_vel
    ros2 run teleop_twist_keyboard teleop_twist_keyboard      # drive it (0.4 m/s max)
    ros2 topic pub --once /policy_runner/skill std_msgs/msg/String "{data: kick_left}"

Policies come from huggingface.co/pollen-robotics/microduck-policies (downloaded once to
~/.cache/microduck_policies). The observation, action scaling and target filters follow the
robot's runtime; see microduck_policy.py. One control step per /joint_states message (50 Hz of
simulated time), so a simulator running slower than real time does not starve the policy.

Inputs:
  /cmd_vel                geometry_msgs/Twist       linear.x, linear.y, angular.z (clamped to the trained range)
  /head_cmd               std_msgs/Float64MultiArray  neck_pitch, head_pitch, head_yaw, head_roll offsets (rad)
  /body_cmd               std_msgs/Float64MultiArray  body z (m), roll, pitch (rad) offsets while standing
  /policy_runner/skill    std_msgs/String           one-shot skill: kick_left, kick_right, roulade, ground_pick
Outputs:
  /joint_commands         sensor_msgs/JointState    the 14 policy joints (the beak stays yours)
  /policy_runner/active   std_msgs/String           what is driving: the policy, or limp / posing

Falls are handled like the robot's runtime (robotd limp_fall, on by default): the servos go
soft while it falls, pose back to HOME once it has landed, and velstand stands it up.
Shove it with `ros2 service call /microduck/push std_srvs/srv/Trigger`.
"""
import argparse
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).resolve().parent))
import microduck_policy as mp  # noqa: E402

CMD_TIMEOUT = 0.5  # s without /cmd_vel before the twist goes back to zero, like a released stick
CMD_SMOOTHING = 0.15  # s, first-order smoothing of the twist (the runtime smooths the caller's command)


class PolicyRunner(Node):
    def __init__(self, args):
        super().__init__("policy_runner")
        self.controller = mp.Controller(args.policy, revision=args.revision, limp_fall=not args.no_limp_fall,
                                        joint_vel_lag=not args.no_joint_vel_lag, lowpass=not args.no_lowpass)
        self.kp = None  # the simulator's running servo gain, read at startup
        self.applied_gain_ratio = 1.0
        self.last_active = None
        self.hold = args.hold
        self.command = mp.Command()
        self.twist_goal = np.zeros(3)
        self.last_cmd_time = -1e9
        self.imu: Imu | None = None
        self.running = False
        self.ticks = 0
        self.inference_s = 0.0

        self.pub = self.create_publisher(JointState, "/joint_commands", 10)
        self.active_pub = self.create_publisher(String, "/policy_runner/active", 10)
        self.create_subscription(Imu, "/imu/data", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(JointState, "/joint_states", self.on_joint_states, 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(Float64MultiArray, "/head_cmd", self.on_head, 10)
        self.create_subscription(Float64MultiArray, "/body_cmd", self.on_body, 10)
        self.create_subscription(String, "/policy_runner/skill", self.on_skill, 10)
        self.msg = JointState()
        self.msg.name = list(mp.JOINTS)
        self.get_logger().info(f"policy set {self.controller.revision[:8]}, gait '{args.policy}': "
                               f"{self.controller.gait.description[:120]}")
        self.prepare_robot()

    # --- startup -----------------------------------------------------------------------------

    def prepare_robot(self):
        """Respawn standing in HOME, on or off the stand, before the first tick."""
        reset = self.create_client(Trigger, "/microduck/reset")
        params = self.create_client(SetParameters, "/microduck/set_parameters")
        if not (reset.wait_for_service(timeout_sec=10.0) and params.wait_for_service(timeout_sec=10.0)):
            raise RuntimeError("simulator not found: start `ros2 run microduck_rclgd microduck_rclgd` first")
        get = self.create_client(GetParameters, "/microduck/get_parameters")
        get.wait_for_service(timeout_sec=5.0)
        future = get.call_async(GetParameters.Request(names=["kp"]))
        rclpy.spin_until_future_complete(self, future)
        self.kp = future.result().values[0].double_value
        self.params_client = params
        fixed = Parameter(name="fixed_base", value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=self.hold))
        rclpy.spin_until_future_complete(self, params.call_async(SetParameters.Request(parameters=[fixed])))
        rclpy.spin_until_future_complete(self, reset.call_async(Trigger.Request()))
        self.controller.reset()
        self.running = True
        self.get_logger().info("robot reset to HOME, policy running" + (" (on the stand)" if self.hold else ""))

    # --- inputs ------------------------------------------------------------------------------

    def on_imu(self, msg: Imu):
        self.imu = msg

    def on_cmd_vel(self, msg: Twist):
        self.twist_goal = np.array([msg.linear.x, msg.linear.y, msg.angular.z])
        self.last_cmd_time = time.monotonic()

    def on_head(self, msg: Float64MultiArray):
        if len(msg.data) == 4:
            self.command.head = np.array(msg.data)

    def on_body(self, msg: Float64MultiArray):
        if len(msg.data) == 3:
            self.command.body = np.array(msg.data)

    def on_skill(self, msg: String):
        try:
            self.controller.start_skill(msg.data)
            self.get_logger().info(f"skill '{msg.data}'")
        except (KeyError, ValueError) as e:
            self.get_logger().warn(str(e))

    # --- control tick ------------------------------------------------------------------------

    def on_joint_states(self, msg: JointState):
        if not self.running or self.imu is None:
            return
        state = dict(zip(msg.name, zip(msg.position, msg.velocity)))
        try:
            pos = np.array([state[j][0] for j in mp.JOINTS])
            vel = np.array([state[j][1] for j in mp.JOINTS])
        except KeyError as e:
            self.get_logger().error(f"joint {e} missing from /joint_states", throttle_duration_sec=5.0)
            return

        dt = 1.0 / 50.0
        goal = self.twist_goal if time.monotonic() - self.last_cmd_time < CMD_TIMEOUT else np.zeros(3)
        self.command.twist += (goal - self.command.twist) * min(1.0, dt / CMD_SMOOTHING)

        q = self.imu.orientation
        w = self.imu.angular_velocity
        start = time.perf_counter()
        targets = self.controller.step(gyro=[w.x, w.y, w.z], gravity=mp.projected_gravity([q.x, q.y, q.z, q.w]),
                                       joint_pos=pos, joint_vel=vel, command=self.command, dt=dt)
        self.inference_s += time.perf_counter() - start

        self.msg.header.stamp = msg.header.stamp
        self.msg.position = targets.tolist()
        self.pub.publish(self.msg)

        self.apply_gain(self.controller.gain_ratio)
        active = self.controller.active
        if active != self.last_active:
            self.get_logger().info(f"driving: {active}")
        self.ticks += 1
        if active != self.last_active or self.ticks % 25 == 0:
            self.active_pub.publish(String(data=active))
        self.last_active = active
        if self.ticks % 500 == 0:
            self.get_logger().info(f"{self.ticks} ticks, {1000 * self.inference_s / self.ticks:.2f} ms per step, "
                                   f"active '{self.controller.active}', twist {np.round(self.command.twist, 2).tolist()}")


    def apply_gain(self, ratio: float):
        """The fall recovery softens the servos: set the simulator's kp when the ratio changes."""
        if ratio == self.applied_gain_ratio or self.kp is None:
            return
        self.applied_gain_ratio = ratio
        kp = Parameter(name="kp", value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=self.kp * ratio))
        self.params_client.call_async(SetParameters.Request(parameters=[kp]))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--policy", default="velstand", help="gait policy from the manifest (default: velstand)")
    parser.add_argument("--revision", default=mp.HF_REVISION, help="policy set revision (default: pinned; 'main' for latest)")
    parser.add_argument("--hold", action="store_true", help="keep the robot on its stand (fixed_base)")
    parser.add_argument("--list", action="store_true", help="list the policies in the set and exit")
    parser.add_argument("--no-joint-vel-lag", action="store_true", help="feed the current joint velocity (default: one step old, as on the robot)")
    parser.add_argument("--no-lowpass", action="store_true", help="disable the runtime's target low-pass")
    parser.add_argument("--no-limp-fall", action="store_true", help="disable the runtime's fall recovery (limp, pose, stand up)")
    args, ros_args = parser.parse_known_args()

    if args.list:
        for spec in mp.load_manifest(args.revision).values():
            print(f"{spec.name:12s} {spec.kind:9s} {spec.mode:6s} scale {spec.action_scale:.1f}  {spec.description[:70]}")
        return

    rclpy.init(args=ros_args)
    node = None
    try:
        node = PolicyRunner(args)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if node.applied_gain_ratio != 1.0 and rclpy.ok():  # stopped mid-fall: give the servos back
                node.apply_gain(1.0)
                rclpy.spin_once(node, timeout_sec=0.2)
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
