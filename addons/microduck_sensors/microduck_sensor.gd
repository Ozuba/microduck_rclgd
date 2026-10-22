@abstract
class_name MicroduckSensor
extends Node3D
## Base of the Microduck sensors: registers with the robot's MicroduckSensorHub, publishes its
## mount (its transform relative to the parent node, which must be the parent link's frame) and
## gets sample() calls at its rate from the physics tick.

## TF frame of the sensor; empty publishes no mount transform
@export var frame_id: String = ""
## Frame of the parent node (the link the sensor is mounted on)
@export var parent_frame_id: String = ""
## Disabled sensors don't sample or publish
@export var enabled: bool = true

var hub: MicroduckSensorHub
## Time between samples (s), as scheduled by the hub
var period: float = 0.0


func _ready() -> void:
	hub = _find_hub()
	if hub == null:
		push_warning("%s: no MicroduckSensorHub found, the sensor won't publish" % name)
		return
	if not frame_id.is_empty() and not parent_frame_id.is_empty():
		hub.publish_static(transform, frame_id, parent_frame_id)
	_setup()
	period = 1.0 / hub.register(self, _rate())


func _exit_tree() -> void:
	if hub:
		hub.unregister(self)


## Creates publishers and messages; the hub's node exists when this runs
func _setup() -> void:
	pass


## Sample rate (Hz)
@abstract func _rate() -> float


## Called by the hub from _physics_process at the sensor's rate
func sample() -> void:
	if enabled and is_visible_in_tree():
		_sample()


@abstract func _sample() -> void


func _find_hub() -> MicroduckSensorHub:
	var node := get_parent()
	while node:
		for child in node.get_children():
			if child is MicroduckSensorHub:
				return child
		node = node.get_parent()
	return null


## Godot axes (forward -Z, left -X, up +Y) to ROS axes (forward +X, left +Y, up +Z)
static func to_ros(v: Vector3) -> Vector3:
	return Vector3(-v.z, -v.x, v.y)


static func to_ros_quat(q: Quaternion) -> Quaternion:
	var v := to_ros(Vector3(q.x, q.y, q.z))
	return Quaternion(v.x, v.y, v.z, q.w)


static func set_xyz(target: RosMsg, v: Vector3) -> void:
	target.x = v.x
	target.y = v.y
	target.z = v.z


## ROS time as plain nanoseconds, safe to carry across threads and late callbacks
static func to_ns(time: RosMsg) -> int:
	return time.sec * 1_000_000_000 + time.nanosec


@warning_ignore("integer_division")
static func write_stamp(header: RosMsg, ns: int) -> void:
	header.stamp.sec = ns / 1_000_000_000
	header.stamp.nanosec = ns % 1_000_000_000
