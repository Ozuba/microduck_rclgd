class_name MicroduckFootContact
extends MicroduckSensor
## Simulation-only helper: whether each foot touches something, from the contacts of the foot
## bodies (they need contact_monitor on). Publishes std_msgs/UInt8MultiArray [left, right].

@export var left_foot: RigidBody3D
@export var right_foot: RigidBody3D
@export var topic: String = "/foot_contacts"
@export var rate: float = 50.0

var _pub: RosPublisher
var _msg: RosMsg
var _data := PackedByteArray([0, 0])


func _rate() -> float:
	return rate


func _setup() -> void:
	if left_foot == null or right_foot == null:
		push_warning("%s: left_foot / right_foot not set" % name)
		enabled = false
		return
	_pub = hub.advertise(topic, "std_msgs/msg/UInt8MultiArray")
	_msg = RosMsg.from_type("std_msgs/msg/UInt8MultiArray")


## Contact state of the [left, right] feet
func contacts() -> PackedByteArray:
	return _data


func _sample() -> void:
	_data[0] = 1 if left_foot.get_contact_count() > 0 else 0
	_data[1] = 1 if right_foot.get_contact_count() > 0 else 0
	_msg.data = _data
	_pub.publish(_msg)
