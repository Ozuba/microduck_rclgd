class_name Microduck
extends Node3D
## Microduck biped, physically simulated and exposed to ROS 2 at the joint level.
##
## Every link is a RigidBody3D (mass and inertia from the official MJCF) joined by Jolt
## HingeJoint3Ds (hard stops at the joint limits). The servos are the XL330 model identified
## upstream (MJCF class "chosen_actuator"), applied exactly like MuJoCo's position actuator:
##   torque = clamp(kp·(goal - q), ±stall) - damping·q̇ - frictionloss·sign(q̇)
## as equal and opposite torques on the two links about the hinge axis. The rotor armature
## (0.0018 kg·m²) is part of each child link's inertia (tools/build_robot.py), which is what
## keeps this explicit control law stable at 300 Hz despite links of a few grams.
## So the servos sag under load, saturate at the stall torque and backdrive when off.
##
## ROS 2 (node "microduck"):
##   sub  /joint_commands      sensor_msgs/JointState   goal positions by name (or all 15 in bus order)
##   pub  /joint_states        sensor_msgs/JointState   position, velocity, effort (estimated torque)
##   pub  /ground_truth/odom   nav_msgs/Odometry        trunk pose and twist in odom
##   pub  /robot_description   std_msgs/String          URDF, transient local
##   tf   odom -> base_link -> every link (Godot broadcasts it; no robot_state_publisher)
##   srv  ~/reset              std_srvs/Trigger         respawn standing in the HOME pose
##   srv  ~/torque_enable      std_srvs/SetBool         false = limp (backdrivable), true = hold
##   params: kp, damping, max_torque, frictionloss, torque_enabled, fixed_base

const Model = preload("res://Scenes/robot/microduck_model.gd")
## Godot's hinge angle is measured opposite to the URDF joint angle
const HINGE_SIGN := -1.0
## Servo settings exposed as ROS parameters
const SERVO_PARAMS: Array[String] = ["kp", "damping", "max_torque", "frictionloss", "torque_enabled", "fixed_base"]

@export_group("ROS 2")
@export var node_name: String = "microduck"
@export var command_topic: String = "/joint_commands"
@export var state_topic: String = "/joint_states"
## /joint_states, TF and odometry rate (Hz), rounded to a divider of the physics tick
@export var state_rate: float = 50.0
@export var odom_frame: String = "odom"
@export var base_frame: String = "base_link"

@export_group("Servos")
## Position gain (N·m/rad)
@export var kp: float = Model.ACTUATOR.kp
## Viscous damping (N·m·s/rad)
@export var damping: float = Model.ACTUATOR.damping
## Stall torque (N·m)
@export var max_torque: float = Model.ACTUATOR.max_torque
## Coulomb friction of the gearbox (N·m)
@export var frictionloss: float = Model.ACTUATOR.frictionloss
@export var torque_enabled: bool = true

@export_group("Simulation")
## Hold the trunk in place, like a robot stand. The real Microduck cannot stand still at HOME
## without its balance policy (neither does the upstream MuJoCo model), so this is handy for
## working on the head, beak and sensors without a walking controller. Turning it on puts the
## robot back on its feet at the spawn point first.
@export var fixed_base: bool = false:
	set(value):
		var changed := value != fixed_base
		fixed_base = value
		if is_node_ready() and changed:
			if value:
				_pending_reset = true
			else:
				_apply_fixed_base()

## Measured state, in Model.JOINTS order
var positions := PackedFloat64Array()
var velocities := PackedFloat64Array()
var efforts := PackedFloat64Array()
## Goal positions, in Model.JOINTS order
var goals := PackedFloat64Array()

var _hinges: Array[HingeJoint3D] = []
var _parents: Array[RigidBody3D] = []
var _children: Array[RigidBody3D] = []
var _bodies: Dictionary[String, RigidBody3D] = {}  # link name -> body
var _frame_offsets: Dictionary[String, Transform3D] = {}  # link frame in its body
var _hinge_in_parent: Array[Transform3D] = []  # hinge frame in the parent link frame, at rest
var _child_in_hinge: Array[Transform3D] = []   # child link frame in the hinge frame, at rest
var _axes := PackedVector3Array()  # hinge axes (global), from the last measurement
var _lower := PackedFloat64Array()
var _upper := PackedFloat64Array()
var _index: Dictionary[String, int] = {}
var _bus_order := PackedInt32Array()  # Model.JOINTS index of each Model.JOINT_ORDER entry
var _spawn: Transform3D  # Root pose at start; the odom frame
var _pending_reset: bool = false

var _node: RosNode
var _tf: RosTfBroadcaster
var _state_pub: RosPublisher
var _odom_pub: RosPublisher
var _description_pub: RosPublisher
var _command_sub: RosSubscriber
var _reset_srv: RosService
var _torque_srv: RosService
var _state_msg: RosMsg
var _odom_msg: RosMsg
var _state_divider: int = 1
var _tick: int = 0


func _ready() -> void:
	_spawn = global_transform
	_capture_rest()
	_setup_ros()
	reset_pose()


# --- Kinematics ---------------------------------------------------------------------------------

## Global pose of a link frame (URDF link frame, in Godot axes)
func link_transform(link: String) -> Transform3D:
	return _bodies[link].global_transform * _frame_offsets[link]


## Records the rest geometry. The scene is saved at zero joint angles.
func _capture_rest() -> void:
	for body in $Links.get_children():
		if body is RigidBody3D:
			_bodies[body.name] = body
			_frame_offsets[body.name] = body.get_node("Frame").transform
	var n := Model.JOINTS.size()
	positions.resize(n)
	velocities.resize(n)
	efforts.resize(n)
	goals.resize(n)
	_axes.resize(n)
	for i in n:
		var j: Dictionary = Model.JOINTS[i]
		var hinge := get_node("Joints/" + j.name) as HingeJoint3D
		_hinges.append(hinge)
		_parents.append(_bodies[j.parent])
		_children.append(_bodies[j.child])
		var parent_frame := link_transform(j.parent)
		var child_frame := link_transform(j.child)
		_hinge_in_parent.append(parent_frame.affine_inverse() * hinge.global_transform)
		_child_in_hinge.append(hinge.global_transform.affine_inverse() * child_frame)
		_lower.append(j.lower)
		_upper.append(j.upper)
		_index[j.name] = i
		goals[i] = j.home
		# Hard stops. Jolt measures the angle from the pose at creation (the zero pose) and with the
		# opposite sign of the URDF convention (child about +Z of the hinge), hence the HINGE_SIGN.
		hinge.set_flag(HingeJoint3D.FLAG_USE_LIMIT, true)
		hinge.set_param(HingeJoint3D.PARAM_LIMIT_LOWER, minf(HINGE_SIGN * j.lower, HINGE_SIGN * j.upper))
		hinge.set_param(HingeJoint3D.PARAM_LIMIT_UPPER, maxf(HINGE_SIGN * j.lower, HINGE_SIGN * j.upper))
		hinge.set_flag(HingeJoint3D.FLAG_ENABLE_MOTOR, false)
	for joint_name in Model.JOINT_ORDER:
		_bus_order.append(_index[joint_name])


## Puts the robot in a joint configuration with the root link at `root` (global), at rest
func set_configuration(angles: PackedFloat64Array, root: Transform3D) -> void:
	var frames: Dictionary[String, Transform3D] = {Model.ROOT_LINK: root}
	for i in Model.JOINTS.size():
		var j: Dictionary = Model.JOINTS[i]
		frames[j.child] = frames[j.parent] * _hinge_in_parent[i] \
				* Transform3D(Basis(Vector3.BACK, angles[i]), Vector3.ZERO) * _child_in_hinge[i]
	for link in frames:
		var body := _bodies[link]
		var xf: Transform3D = frames[link] * _frame_offsets[link].affine_inverse()
		body.global_transform = xf
		PhysicsServer3D.body_set_state(body.get_rid(), PhysicsServer3D.BODY_STATE_TRANSFORM, xf)
		body.linear_velocity = Vector3.ZERO
		body.angular_velocity = Vector3.ZERO


## Respawns standing in the HOME pose at the spawn point
func reset_pose() -> void:
	var home := PackedFloat64Array()
	for j in Model.JOINTS:
		home.append(j.home)
	goals = home.duplicate()
	var trunk := _bodies[Model.ROOT_LINK]
	trunk.freeze = false
	set_configuration(home, _spawn * Transform3D(Basis.IDENTITY, Vector3.UP * Model.HOME_HEIGHT))
	_measure()
	_apply_fixed_base()


func _apply_fixed_base() -> void:
	var trunk := _bodies[Model.ROOT_LINK]
	trunk.freeze_mode = RigidBody3D.FREEZE_MODE_KINEMATIC
	trunk.freeze = fixed_base


func _measure() -> void:
	for i in _hinges.size():
		var hinge_frame := link_transform(Model.JOINTS[i].parent) * _hinge_in_parent[i]
		var child_frame := link_transform(Model.JOINTS[i].child)
		# Relative rotation about the hinge Z axis since rest
		var d := hinge_frame.basis.inverse() * (child_frame * _child_in_hinge[i].affine_inverse()).basis
		positions[i] = atan2(d.x.y, d.x.x)
		_axes[i] = hinge_frame.basis.z.normalized()
		velocities[i] = (_children[i].angular_velocity - _parents[i].angular_velocity).dot(_axes[i])


# --- Servos ------------------------------------------------------------------------------------

func _physics_process(_delta: float) -> void:
	if _pending_reset:
		_pending_reset = false
		reset_pose()
	_measure()
	for i in _hinges.size():
		var v := velocities[i]
		var actuator := 0.0
		if torque_enabled:
			actuator = clampf(kp * (clampf(goals[i], _lower[i], _upper[i]) - positions[i]), -max_torque, max_torque)
		# Coulomb friction, smoothed over 0.01 rad/s so it doesn't chatter around zero speed
		var torque := actuator - damping * v - frictionloss * tanh(v / 0.01)
		efforts[i] = actuator
		var axis := _axes[i] * torque
		_children[i].apply_torque(axis)
		_parents[i].apply_torque(-axis)

	_tick += 1
	if _tick % _state_divider == 0:
		_publish_state()


# --- ROS 2 -------------------------------------------------------------------------------------

func _setup_ros() -> void:
	_node = RosNode.new()
	_node.init(node_name)
	_tf = _node.create_tf_broadcaster()
	_tf.send_transform(Transform3D.IDENTITY, Model.ROOT_LINK, base_frame, true)

	_command_sub = _node.create_subscription(command_topic, "sensor_msgs/msg/JointState", _on_command)
	_state_pub = _node.create_publisher(state_topic, "sensor_msgs/msg/JointState")
	_odom_pub = _node.create_publisher("/ground_truth/odom", "nav_msgs/msg/Odometry")
	_state_divider = maxi(1, roundi(Engine.physics_ticks_per_second / state_rate))

	_state_msg = RosMsg.from_type("sensor_msgs/msg/JointState")
	_state_msg.name = Model.JOINT_ORDER
	_odom_msg = RosMsg.from_type("nav_msgs/msg/Odometry")
	_odom_msg.header.frame_id = odom_frame
	_odom_msg.child_frame_id = base_frame

	var latched := RosQoS.new()
	latched.set_reliability(RosQoS.RELIABLE)
	latched.set_durability(RosQoS.TRANSIENT_LOCAL)
	latched.set_history(RosQoS.KEEP_LAST)
	latched.set_depth(1)
	_description_pub = _node.create_publisher("/robot_description", "std_msgs/msg/String", latched)
	var description := RosMsg.from_type("std_msgs/msg/String")
	description.data = FileAccess.get_file_as_string("res://urdf/microduck.urdf")
	_description_pub.publish(description)

	# Keep references: subscriptions and services stop when their object is freed
	_reset_srv = _node.create_service("~/reset", "std_srvs/srv/Trigger", _on_reset)
	_torque_srv = _node.create_service("~/torque_enable", "std_srvs/srv/SetBool", _on_torque_enable)
	_setup_parameters()


func _setup_parameters() -> void:
	for param in SERVO_PARAMS:
		_node.declare_parameter(param, get(param))
		set(param, _node.get_parameter(param))
	_node.parameter_changed.connect(func(param: String, value: Variant) -> void:
		if param in SERVO_PARAMS:
			set(param, value))


## Goal positions. Named entries set those joints; an unnamed message with 15 positions sets
## all of them in bus order (Model.JOINT_ORDER).
func _on_command(msg: RosMsg) -> void:
	var names: PackedStringArray = msg.name
	var values: PackedFloat64Array = msg.position
	if names.is_empty():
		if values.size() != _bus_order.size():
			push_warning("joint command: %d positions without names, expected %d" % [values.size(), _bus_order.size()])
			return
		for k in values.size():
			goals[_bus_order[k]] = values[k]
		return
	for k in mini(names.size(), values.size()):
		var i: int = _index.get(names[k], -1)
		if i >= 0:
			goals[i] = values[k]


# Service callbacks run on the executor thread: only flags are touched here
func _on_reset(_req: RosMsg, res: RosMsg) -> void:
	_pending_reset = true
	res.success = true
	res.message = "Respawned in the HOME pose"


func _on_torque_enable(req: RosMsg, res: RosMsg) -> void:
	set_deferred("torque_enabled", req.data)
	res.success = true
	res.message = "Torque on" if req.data else "Torque off"


func _publish_state() -> void:
	var stamp := _node.now()
	var pos := PackedFloat64Array()
	var vel := PackedFloat64Array()
	var eff := PackedFloat64Array()
	for i in _bus_order:
		pos.append(positions[i])
		vel.append(velocities[i])
		eff.append(efforts[i])
	_state_msg.header.stamp = stamp
	_state_msg.position = pos
	_state_msg.velocity = vel
	_state_msg.effort = eff
	_state_pub.publish(_state_msg)

	# odom -> base_link (the trunk), then each link in its parent link
	var base := _spawn.affine_inverse() * link_transform(Model.ROOT_LINK)
	_tf.send_transform(base, base_frame, odom_frame)
	for j in Model.JOINTS:
		_tf.send_transform(link_transform(j.parent).affine_inverse() * link_transform(j.child), j.child, j.parent)

	var trunk := _bodies[Model.ROOT_LINK]
	_odom_msg.header.stamp = stamp
	var p := rclgd.godot_to_ros_vector(base.origin)
	_odom_msg.pose.pose.position.x = p.x
	_odom_msg.pose.pose.position.y = p.y
	_odom_msg.pose.pose.position.z = p.z
	var q := rclgd.godot_to_ros_quat(base.basis.get_rotation_quaternion())
	_odom_msg.pose.pose.orientation.x = q.x
	_odom_msg.pose.pose.orientation.y = q.y
	_odom_msg.pose.pose.orientation.z = q.z
	_odom_msg.pose.pose.orientation.w = q.w
	# Twist in the base frame; the trunk body origin is its center of mass, not base_link
	var frame := link_transform(Model.ROOT_LINK)
	var v := trunk.linear_velocity + trunk.angular_velocity.cross(frame.origin - trunk.global_position)
	MicroduckSensor.set_xyz(_odom_msg.twist.twist.linear, rclgd.godot_to_ros_vector(frame.basis.inverse() * v))
	MicroduckSensor.set_xyz(_odom_msg.twist.twist.angular,
			rclgd.godot_to_ros_vector(frame.basis.inverse() * trunk.angular_velocity))
	_odom_pub.publish(_odom_msg)
