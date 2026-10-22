# microduck_rclgd

A [Godot](https://godotengine.org) + [rclgd](https://rclgd.readthedocs.io) simulator of
[Microduck](https://pollen-robotics.com/microduck), the 25 cm open-source biped from Pollen Robotics
and Hugging Face. It exposes the robot to ROS 2 at the joint level, like the real robot's servo bus:
you send joint goals and read back joint states, two IMUs, the head camera and the 8×8 ToF.

![Microduck in the simulator](docs/microduck.png)

The robot model is the official one. Kinematics, masses, inertias, joint limits, the identified
XL330 servo model and the sensor mounts all come from
[pollen-robotics/microduck_rl](https://github.com/pollen-robotics/microduck_rl), and so do the meshes
(see [Model and licenses](#model-and-licenses)).

## Quick start

```bash
cd ~/rclgd_ws
colcon build --packages-select microduck_rclgd && source install/setup.zsh
ros2 run microduck_rclgd microduck_rclgd                      # the simulator
python3 src/microduck_rclgd/scripts/head_and_beak.py          # example: head and beak motion
rviz2 -d src/microduck_rclgd/rviz/microduck.rviz              # robot model, ToF cloud, camera
```

Like the real robot, Microduck **cannot stand still without a balance controller**. The servos are
soft (0.55 N·m/rad), so the legs sag and it falls within a second. The upstream MuJoCo model does
the same with all actuators holding HOME. To make it stand and walk, run the official policy
(see [Official policies](#official-policies)). To work on the head, beak or sensors without one,
put it on its virtual stand:

```bash
ros2 run microduck_rclgd microduck_rclgd --ros-args -p fixed_base:=true
ros2 param set /microduck fixed_base true   # or at runtime (F in the window)
```

Window keys:

| Key | Action |
|---|---|
| C | Cycle the view: orbit, follow, head camera |
| R | Reset to HOME |
| T | Toggle servo torque |
| F | Toggle the fixed base |
| Left drag | Pull the robot (or the ball) by the point you grabbed, through a soft spring |
| Shift + click | Shove what you clicked, away from the camera |
| Right drag / wheel | Orbit / zoom |

## Robot

| | Real robot | Simulator |
|---|---|---|
| Size, mass | 25 cm, ~0.8 kg | 0.737 kg (MJCF inertials) |
| Actuators | 15 Dynamixel XL330-class servos on one bus, 50 Hz control loop | 15 hinge joints with the identified XL330 model |
| Legs | 2 × hip yaw, roll, pitch, knee, ankle | same |
| Head | neck pitch, head pitch, yaw, roll | same |
| Beak | 1 servo | `jaw`, 0 to 0.5 rad |
| IMUs | body IMU board, head IMU (LSM6DSV16X / BMI088) | `/imu/data` 100 Hz, `/head_imu/data` 60 Hz |
| Camera | head, M12 lens, 360p30 to 1080p30 | `/head_camera`, 640×360 at 30 Hz, ~100° HFoV (configurable) |
| Depth | VL53L5CX / L8CX 8×8 multizone ToF, ~15 Hz | `/tof`, 8×8, 45°×45°, 0.02 to 4 m, 15 Hz |

### Joints

The joints are listed below in `/joint_states` order, which is the robot's bus order with the beak last. HOME is the
upstream standing pose. Angles follow the URDF convention, rotation about each child link's z.

| Joint | Range (rad) | HOME |
|---|---|---|
| left_hip_yaw | -0.436 to 0.524 | 0 |
| left_hip_roll | -0.384 to 0.384 | -0.0873 |
| left_hip_pitch | -1.571 to 1.571 | -0.4579 |
| left_knee | -1.571 to 1.571 | -0.0049 |
| left_ankle | -1.571 to 1.571 | 0.453 |
| neck_pitch | -1.571 to 1.047 | 0.3491 |
| head_pitch | -1.571 to 1.571 | 0.3491 |
| head_yaw | -2.967 to 2.967 | 0 |
| head_roll | -0.436 to 0.436 | 0 |
| right_hip_yaw | -0.524 to 0.436 | 0 |
| right_hip_roll | -0.384 to 0.384 | 0.0873 |
| right_hip_pitch | -1.571 to 1.571 | 0.4579 |
| right_knee | -1.571 to 1.571 | 0.0049 |
| right_ankle | -1.571 to 1.571 | -0.453 |
| jaw | 0 to 0.5 | 0 |

## ROS 2 interface

### Node `/microduck` (robot)

| Name | Type | |
|---|---|---|
| `/joint_commands` (sub) | `sensor_msgs/JointState` | Goal positions by name (any subset). With no names, `position` must hold all 15 in bus order. |
| `/joint_states` | `sensor_msgs/JointState` | 50 Hz: position, velocity, effort (servo torque, N·m) |
| `/ground_truth/odom` | `nav_msgs/Odometry` | Trunk pose and twist in `odom` (simulation only) |
| `/robot_description` | `std_msgs/String` | URDF, transient local |
| `/tf` | | `odom → base_link`, then every link. Godot publishes it, so don't run robot_state_publisher. |
| `~/reset` | `std_srvs/Trigger` | Respawn standing in HOME |
| `~/torque_enable` | `std_srvs/SetBool` | `false` makes the servos limp (backdrivable), `true` makes them hold |
| parameters | | `kp`, `damping`, `max_torque`, `torque_enabled`, `fixed_base` |

### Node `/microduck_sensors` (all sensors on one node)

| Topic | Type | Frame |
|---|---|---|
| `/imu/data` | `sensor_msgs/Imu` | `imu_link` (trunk) |
| `/head_imu/data` | `sensor_msgs/Imu` | `head_imu_link` (the upstream site keeps the head link's axes) |
| `/head_camera/image_raw`, `/head_camera/camera_info` | `Image` (rgba8), `CameraInfo` | `head_camera_link_optical` |
| `/tof/depth` | `sensor_msgs/Image` 32FC1, 8×8 | `tof_link_optical`: distance along z, NaN = no target |
| `/tof/points` | `sensor_msgs/PointCloud2`, organized 8×8 | `tof_link_optical` |
| `/foot_contacts` | `std_msgs/UInt8MultiArray` | `[left, right]` (simulation only) |

Sensor topics use sensor-data QoS: best effort, keep last. Subscribe with
`qos_profile_sensor_data`, or `ros2 topic echo --qos-profile sensor_data`.

Example:

```bash
ros2 topic pub --once /joint_commands sensor_msgs/msg/JointState \
  "{name: [head_yaw, jaw], position: [0.6, 0.4]}"
ros2 service call /microduck/torque_enable std_srvs/srv/SetBool "{data: false}"
ros2 service call /microduck/reset std_srvs/srv/Trigger
```

## How it is simulated

- **Physics.** Jolt at 300 Hz with 32 velocity iterations. Each link is a `RigidBody3D` with the
  upstream mass, center of mass and principal inertia. Jolt's contact tolerances are scaled down
  for a 25 cm robot.
- **Servos.** The XL330 model identified upstream (MJCF class `chosen_actuator`), acting like
  MuJoCo's position actuator plus joint damping:

  `torque = clamp(kp·(goal − q), ±0.96) − 0.053·q̇`

  with kp = 0.55 N·m/rad. Each joint is a `Generic6DOFJoint3D` whose angular spring
  (stiffness kp, damping 0.053) is solved implicitly by Jolt. That keeps links of a few grams
  stable without adding inertia. The stall torque is enforced by keeping the spring's
  equilibrium within 0.96/kp of the joint. Under load the joints sag, saturate and backdrive
  with the torque off, as in MuJoCo.

  Not modelled:
  - the rotor armature (0.0018 kg·m², joint-space inertia with no Jolt equivalent)
  - the 0.005 N·m gearbox friction
  - backlash

  The small links get an inertia floor of 2e-5 kg·m² so that Jolt's solver converges on them.
- **Contacts.** Sole friction is 0.5, not the MJCF's 1.0. MuJoCo's soft contacts slip more than
  Jolt's rigid patches, and 0.5 matches the upstream model best with the official policy
  (see [Official policies](#official-policies)).
- **Sensors** (`addons/microduck_sensors`, standalone):
  - one ROS node for all sensors, and all mounts published once on `/tf_static`
  - sampling driven by the physics tick with integer dividers, so rates are exact and staggered
  - reused messages
  - the camera renders only on capture ticks and reads back asynchronously; a worker thread
    publishes only the newest frame
  - one ray per ToF zone

  With every sensor running, the physics tick (robot, TF and sensors) costs about 1.2 ms per
  rendered frame and the simulator holds 60 fps.

## Official policies

`scripts/policy_runner.py` runs Pollen's ONNX policies
([pollen-robotics/microduck-policies](https://huggingface.co/pollen-robotics/microduck-policies))
on the simulator exactly as the robot's runtime does. `scripts/microduck_policy.py` is a port of
`duck-control`'s observation builder and `robotd`'s control step:
- the 61-float observation: gyro, projected gravity, joints relative to HOME, joint velocity one
  step old, previous action, 13-float command
- targets = HOME + 0.9 × action
- the trained low-pass on the head (0.5) and legs (0.7)

The ONNX contract is checked against the published
[golden vectors](https://huggingface.co/datasets/craigm26/microduck-policy-golden-vectors).

```bash
pip install onnxruntime                              # once
ros2 run microduck_rclgd microduck_rclgd
python3 scripts/policy_runner.py                     # velstand: stands, walks and turns on /cmd_vel
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 topic pub --once /policy_runner/skill std_msgs/msg/String "{data: kick_left}"
python3 scripts/policy_runner.py --list              # the policies in the set
```

| Topic | Type | Use |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Walk command. Clamped to the trained range: vx ±0.4 m/s, vy ±0.3 m/s, yaw ±1 rad/s. |
| `/head_cmd` | `std_msgs/Float64MultiArray` | neck_pitch, head_pitch, head_yaw, head_roll offsets |
| `/body_cmd` | `std_msgs/Float64MultiArray` | Body z, roll, pitch offsets while standing |
| `/policy_runner/skill` | `std_msgs/String` | One-shot skills: `kick_left`, `kick_right`, `roulade`, `ground_pick` |

**Falls** are handled like the robot's runtime (robotd `limp_fall`):
1. The servos go soft while it tips over.
2. It poses back to HOME once it has landed.
3. velstand stands it back up.

The runner logs `driving: limp`, then `posing`, then `velstand`. `--no-limp-fall` turns this off.
Knock the robot over with the mouse, or run `tools/getup_eval.py`, which pushes it front, back, left
and right and times the recovery. With 1.0 N·s pushes it fell and was back up within 2–7 s.

The policies are downloaded once to `~/.cache/microduck_policies`, pinned to a revision
(`--revision main` for the latest). The runner steps once per `/joint_states` message, which is
50 Hz of simulated time. Roller-mode policies (`roller`, `crouch`) are refused because the
simulated robot has no rollers. The beak is not driven by the policies, so it stays free for
`/joint_commands`.

### Comparison with MuJoCo

`tools/policy_eval.py` drives a fixed command schedule and scores each phase from ground truth.
`tools/mujoco_reference.py` runs the same policy core, schedule and scoring on Pollen's own MuJoCo
model (`microduck_rl` `scene_walk.xml`). Results for velstand, measured velocities in m/s and rad/s:

| Phase (command) | MuJoCo | Godot |
|---|---|---|
| stand | 0.6° tilt, still | 0.8° tilt, still |
| forward 0.20 | stands (dead zone) | vx 0.06 |
| forward 0.35 | vx 0.126 | vx 0.155 (yaw drift 0.18) |
| backward 0.15, left 0.15 | stands | stands |
| turn 0.80 | wz 1.03 | wz 0.99 |
| falls | none | none |

Remaining differences come from the actuator (no armature or backlash) and contacts. The
policies were trained with a voltage-level motor model, backlash and randomized latency, none of
which either simulator here models.

```bash
python3 tools/policy_eval.py                                             # with the runner going
python3 tools/mujoco_reference.py --model <microduck_rl>/src/mjlab_microduck/robot/microduck/scene_walk.xml
```

## Model and licenses

`tools/build_robot.py` regenerates the robot from upstream `microduck_rl` (`robot_walk.xml`,
`robot_allcollisions.xml`, `assets/*.stl`). It needs only numpy and scipy:

- decimated visual meshes per link in `Assets/robot/*.glb`
- convex collision hulls from the all-collisions model
- `Scenes/robot/microduck.tscn` and `Scenes/robot/microduck_model.gd` (joint table, HOME, spawn height)
- the URDF in `urdf/`

```bash
python3 tools/build_robot.py                   # clones microduck_rl
python3 tools/build_robot.py --source <checkout>
```

The upstream model has no beak joint. The jaw meshes are split into a `jaw` link, hinged like
[adityakamath/microduck_description](https://github.com/adityakamath/microduck_description).

- Code: MIT (`LICENSE`).
- Model data derived from the MJCF: Apache-2.0.
- **Meshes: CC BY-NC-SA 4.0, © Pollen Robotics (non-commercial).**

See [LICENSE-MODELS.md](LICENSE-MODELS.md).

### Checks

```bash
GODOT=/opt/ros/jazzy/lib/rclgd/godot
$GODOT --headless --path . -s res://tools/sim_check.gd    # passive fall, head and beak, torque off, reset
$GODOT --headless --path . -s res://tools/joint_check.gd  # fixed-base servo tracking and sag
$GODOT --path . -s res://tools/perf_check.gd              # fps and physics cost with all sensors
```
