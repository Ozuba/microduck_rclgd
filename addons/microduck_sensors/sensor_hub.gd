class_name MicroduckSensorHub
extends Node
## Runs all the sensors of one robot on a single ROS node.
##
## Compared to one node, TF broadcaster and timer per sensor, the hub:
##   * owns one RosNode and one TF broadcaster, and publishes every sensor mount once as static TF
##   * steps the sensors from the physics tick with integer dividers, so rates are exact and
##     sensors sample the same physics state the controller sees (no timer jitter or drift)
##   * staggers sensors with the same divider across ticks, so they don't all run in one frame
## Sensors (MicroduckSensor) find the hub as a sibling of one of their ancestors.

## Name of the hub's ROS node
@export var node_name: String = "microduck_sensors"
## Namespace of the node; sensor topics starting with "~" or relative names resolve under it
@export var ros_namespace: String = ""

var _node: RosNode
var _tf: RosTfBroadcaster
var _entries: Array[Array] = [] # [sensor, divider, phase]
var _tick: int = 0


func _init() -> void:
	# Sample after the robot's controller has run for this tick
	process_physics_priority = 100


## The shared ROS node, created on first use (sensors may be ready before the hub)
func ros_node() -> RosNode:
	if _node == null:
		_node = RosNode.new()
		_node.init(node_name, ros_namespace)
		_tf = _node.create_tf_broadcaster()
	return _node


## Publishes a transform once, latched on /tf_static
func publish_static(transform: Transform3D, child_frame: String, parent_frame: String) -> void:
	ros_node()
	_tf.send_transform(transform, child_frame, parent_frame, true)


## Publisher with sensor-data QoS (best effort, volatile): stale samples are not retransmitted.
## Subscribers must be best effort too, e.g. `ros2 topic echo --qos-reliability best_effort`.
func advertise(topic: String, type: String, depth: int = 5) -> RosPublisher:
	var qos := RosQoS.new()
	qos.set_reliability(RosQoS.BEST_EFFORT)
	qos.set_history(RosQoS.KEEP_LAST)
	qos.set_depth(depth)
	qos.set_durability(RosQoS.VOLATILE)
	return ros_node().create_publisher(topic, type, qos)


## Calls sensor.sample() at `rate` Hz, rounded to a whole number of physics ticks. Returns the
## rate actually used.
func register(sensor: Node, rate: float) -> float:
	var ticks := Engine.physics_ticks_per_second
	var divider := maxi(1, roundi(ticks / rate))
	if not is_equal_approx(ticks / float(divider), rate):
		push_warning("%s: %.1f Hz is not a divider of the %d Hz physics tick, running at %.1f Hz"
				% [sensor.name, rate, ticks, ticks / float(divider)])
	var same_rate := _entries.filter(func(e: Array) -> bool: return e[1] == divider).size()
	_entries.append([sensor, divider, same_rate % divider])
	return ticks / float(divider)


func unregister(sensor: Node) -> void:
	_entries = _entries.filter(func(e: Array) -> bool: return e[0] != sensor)


func _physics_process(_delta: float) -> void:
	_tick += 1
	for entry in _entries:
		if (_tick + entry[2]) % entry[1] == 0:
			entry[0].sample()
