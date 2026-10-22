class_name MicroduckTof8x8
extends MicroduckSensor
## Multizone time-of-flight sensor (VL53L5CX / VL53L8CX): an 8x8 grid of zones over a square
## field of view, one physics ray per zone through the zone's center.
##
## Publishes, in the optical frame "<frame_id>_optical" (z forward, x right, y down):
##   <topic_prefix>/depth   sensor_msgs/Image 32FC1, zones x zones, distance along z (m), NaN = no target
##   <topic_prefix>/points  sensor_msgs/PointCloud2, organized zones x zones, xyz float32, NaN = no target
## The ray query and both message buffers are allocated once and reused.

const OPTICAL_TF := Transform3D(Basis(Vector3(0, 1, 0), Vector3(0, 0, -1), Vector3(-1, 0, 0)), Vector3.ZERO)
const FLOAT32 := 7

@export_group("ROS 2")
@export var topic_prefix: String = "/tof"
## Ranging rate (Hz); the 8x8 mode runs at up to 15 Hz
@export var rate: float = 15.0

@export_group("Sensor")
## Zones per side (8 for 8x8, 4 for 4x4)
@export_range(1, 16) var zones: int = 8
## Field of view per side (degrees); 45° for the VL53L5CX/L8CX
@export var fov: float = 45.0
@export var range_min: float = 0.02
@export var range_max: float = 4.0
## Range noise: constant part (m) plus a part proportional to the distance
@export var noise_std: float = 0.005
@export var noise_proportional: float = 0.01
## The robot's own bodies are on layer 2, so the default mask doesn't see them
@export_flags_3d_physics var collision_mask: int = 1

var _query := PhysicsRayQueryParameters3D.new()
var _directions: PackedVector3Array # Per zone, sensor frame (Godot axes), unit length
var _depth_pub: RosPublisher
var _points_pub: RosPublisher
var _depth_msg: RosMsg
var _points_msg: RosMsg
var _depth_data := PackedByteArray()
var _points_data := PackedByteArray()


func _rate() -> float:
	return rate


func _setup() -> void:
	var half := deg_to_rad(fov) / 2.0
	for row in zones:
		for col in zones:
			# Row 0 is the top of the image, column 0 its left
			var ax := lerpf(-half, half, (col + 0.5) / zones)
			var ay := lerpf(half, -half, (row + 0.5) / zones)
			_directions.append(Vector3(tan(ax), tan(ay), -1.0).normalized())
	_query.collision_mask = collision_mask
	_query.hit_back_faces = false
	_depth_data.resize(zones * zones * 4)
	_points_data.resize(zones * zones * 12)

	var optical := frame_id + "_optical"
	hub.publish_static(OPTICAL_TF, optical, frame_id)
	_depth_pub = hub.advertise(topic_prefix + "/depth", "sensor_msgs/msg/Image")
	_points_pub = hub.advertise(topic_prefix + "/points", "sensor_msgs/msg/PointCloud2")

	_depth_msg = RosMsg.from_type("sensor_msgs/msg/Image")
	_depth_msg.header.frame_id = optical
	_depth_msg.height = zones
	_depth_msg.width = zones
	_depth_msg.encoding = "32FC1"
	_depth_msg.step = zones * 4

	_points_msg = RosMsg.from_type("sensor_msgs/msg/PointCloud2")
	_points_msg.header.frame_id = optical
	_points_msg.height = zones
	_points_msg.width = zones
	_points_msg.point_step = 12
	_points_msg.row_step = zones * 12
	_points_msg.is_dense = false
	_points_msg.fields = [_field("x", 0), _field("y", 4), _field("z", 8)]


func _sample() -> void:
	var space := get_world_3d().direct_space_state
	var xf := global_transform.orthonormalized()
	_query.from = xf.origin
	for i in _directions.size():
		var dir := _directions[i]
		_query.to = xf * (dir * range_max)
		var hit := space.intersect_ray(_query)
		var z := NAN
		var p := Vector3(NAN, NAN, NAN)
		if not hit.is_empty():
			var dist := xf.origin.distance_to(hit.position)
			dist += randfn(0.0, noise_std + noise_proportional * dist)
			if dist >= range_min and dist <= range_max:
				var local := dir * dist
				z = -local.z
				p = Vector3(local.x, -local.y, z) # Optical axes
		_depth_data.encode_float(i * 4, z)
		_points_data.encode_float(i * 12, p.x)
		_points_data.encode_float(i * 12 + 4, p.y)
		_points_data.encode_float(i * 12 + 8, p.z)

	var stamp := hub.ros_node().now()
	_depth_msg.header.stamp = stamp
	_depth_msg.data = _depth_data
	_points_msg.header.stamp = stamp
	_points_msg.data = _points_data
	_depth_pub.publish(_depth_msg)
	_points_pub.publish(_points_msg)


static func _field(field_name: String, offset: int) -> RosMsg:
	var f := RosMsg.from_type("sensor_msgs/msg/PointField")
	f.name = field_name
	f.offset = offset
	f.datatype = FLOAT32
	f.count = 1
	return f
