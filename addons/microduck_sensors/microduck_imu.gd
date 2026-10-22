class_name MicroduckImu
extends MicroduckSensor
## 6-axis IMU (LSM6DSV16X / BMI088 class) on the RigidBody3D it is mounted on.
##
## Acceleration is the velocity change of the mount point over one sample period (so it is the
## average over the period, like the sensor's own low-pass, and includes the lever-arm terms),
## minus gravity. White noise plus a random-walk bias on both channels. Orientation is the true
## attitude with a little noise; turn it off to publish raw IMU data like the robot's
## un-fused board (orientation_covariance[0] = -1).

@export_group("ROS 2")
@export var topic: String = "/imu/data"
## Sample rate (Hz); the hub rounds it to a divider of the physics tick
@export var rate: float = 100.0

@export_group("Noise")
## Accelerometer white noise (m/s², 1σ per sample)
@export var accel_noise_std: float = 0.01
## Gyroscope white noise (rad/s, 1σ per sample)
@export var gyro_noise_std: float = 0.002
## Bias random walk (unit/s per √s)
@export var accel_bias_walk: float = 0.0005
@export var gyro_bias_walk: float = 0.00005
## Publish the orientation (true attitude + noise) or mark it unavailable
@export var publish_orientation: bool = true
@export var orientation_noise_std: float = 0.001

var _body: RigidBody3D
var _pub: RosPublisher
var _msg: RosMsg
var _last_velocity: Vector3
var _has_last: bool = false
var _accel_bias: Vector3
var _gyro_bias: Vector3


func _rate() -> float:
	return rate


func _setup() -> void:
	var node := get_parent()
	while node and not node is RigidBody3D:
		node = node.get_parent()
	_body = node as RigidBody3D
	if _body == null:
		push_warning("%s: not mounted on a RigidBody3D" % name)
		enabled = false
		return
	_pub = hub.advertise(topic, "sensor_msgs/msg/Imu")
	_msg = RosMsg.from_type("sensor_msgs/msg/Imu")
	_msg.header.frame_id = frame_id
	# Arrays in messages are copies: assign them whole
	_msg.linear_acceleration_covariance = _diagonal(accel_noise_std)
	_msg.angular_velocity_covariance = _diagonal(gyro_noise_std)
	var orientation_cov := _diagonal(orientation_noise_std)
	if not publish_orientation:
		orientation_cov[0] = -1.0
	_msg.orientation_covariance = orientation_cov


func _sample() -> void:
	var state := PhysicsServer3D.body_get_direct_state(_body.get_rid())
	var mount := global_position - state.transform.origin
	var velocity := state.get_velocity_at_local_position(mount)
	var dt := period
	if not _has_last:
		_has_last = true
		_last_velocity = velocity
		return
	var accel_world := (velocity - _last_velocity) / dt - state.total_gravity
	_last_velocity = velocity

	var to_sensor := global_basis.orthonormalized().inverse()
	_accel_bias += _noise(accel_bias_walk * sqrt(dt))
	_gyro_bias += _noise(gyro_bias_walk * sqrt(dt))
	var accel := to_sensor * accel_world + _accel_bias + _noise(accel_noise_std)
	var gyro := to_sensor * state.angular_velocity + _gyro_bias + _noise(gyro_noise_std)

	_msg.header.stamp = hub.ros_node().now()
	set_xyz(_msg.linear_acceleration, to_ros(accel))
	set_xyz(_msg.angular_velocity, to_ros(gyro))
	if publish_orientation:
		var q := to_ros_quat(global_basis.get_rotation_quaternion()
				* Quaternion.from_euler(_noise(orientation_noise_std)))
		_msg.orientation.x = q.x
		_msg.orientation.y = q.y
		_msg.orientation.z = q.z
		_msg.orientation.w = q.w
	_pub.publish(_msg)


static func _diagonal(std: float) -> PackedFloat64Array:
	var v := maxf(std * std, 1e-9)
	return PackedFloat64Array([v, 0.0, 0.0, 0.0, v, 0.0, 0.0, 0.0, v])


static func _noise(std: float) -> Vector3:
	if std <= 0.0:
		return Vector3.ZERO
	return Vector3(randfn(0.0, std), randfn(0.0, std), randfn(0.0, std))
