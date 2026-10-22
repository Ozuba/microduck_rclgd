class_name MicroduckCamera
extends MicroduckSensor
## Head camera: pinhole, publishes <topic_prefix>/image_raw (rgba8) and /camera_info in the
## optical frame "<frame_id>_optical" (z forward, x right, y down).
##
## Cost control: the viewport only renders on sample ticks (UPDATE_ONCE), the GPU readback is
## asynchronous, and a sample is skipped while the previous one is still in flight. Copying
## the pixels into the message and publishing runs on a worker that only keeps the newest frame.
## The robot streams 360p30 to 1080p30; 640x360 keeps DDS traffic modest.

const LatestWorker = preload("res://addons/microduck_sensors/latest_worker.gd")
## Optical frame in the sensor frame (Godot axes): x right, y down, z forward
const OPTICAL_TF := Transform3D(Basis(Vector3(0, 1, 0), Vector3(0, 0, -1), Vector3(-1, 0, 0)), Vector3.ZERO)

@export_group("ROS 2")
@export var topic_prefix: String = "/head_camera"
## Capture rate (Hz), at most one capture per rendered frame
@export var rate: float = 30.0

@export_group("Optics")
@export var resolution: Vector2i = Vector2i(640, 360)
## Vertical field of view (degrees). The M12 lens is wide; 70° vertical is ~100° horizontal at 16:9.
@export var fov: float = 70.0
@export var near: float = 0.01
@export var far: float = 30.0
@export_flags_3d_render var cull_mask: int = 1048575

var _viewport: SubViewport
var _camera: Camera3D
var _image_pub: RosPublisher
var _info_pub: RosPublisher
var _image_msg: RosMsg
var _info_msg: RosMsg
var _worker: LatestWorker
var _rd: RenderingDevice
var _pending_ns: int = -1 # Capture waiting for its frame to be drawn
var _in_flight: int = 0   # Readbacks requested but not delivered yet


func _rate() -> float:
	return rate


func _setup() -> void:
	_rd = RenderingServer.get_rendering_device()
	if _rd == null:
		push_warning("%s: no RenderingDevice (headless or Compatibility renderer), camera disabled" % name)
		enabled = false
		return
	_viewport = SubViewport.new()
	_viewport.size = resolution
	_viewport.render_target_update_mode = SubViewport.UPDATE_DISABLED
	_viewport.positional_shadow_atlas_size = 0
	_viewport.msaa_3d = Viewport.MSAA_DISABLED
	_viewport.screen_space_aa = Viewport.SCREEN_SPACE_AA_DISABLED
	_viewport.use_debanding = false
	_viewport.use_hdr_2d = false
	add_child(_viewport)
	_camera = Camera3D.new()
	_camera.fov = fov
	_camera.near = near
	_camera.far = far
	_camera.cull_mask = cull_mask
	_viewport.add_child(_camera)

	var optical := frame_id + "_optical"
	hub.publish_static(OPTICAL_TF, optical, frame_id)
	_image_pub = hub.advertise(topic_prefix + "/image_raw", "sensor_msgs/msg/Image", 2)
	_info_pub = hub.advertise(topic_prefix + "/camera_info", "sensor_msgs/msg/CameraInfo", 2)
	_image_msg = RosMsg.from_type("sensor_msgs/msg/Image")
	_image_msg.header.frame_id = optical
	_image_msg.height = resolution.y
	_image_msg.width = resolution.x
	_image_msg.encoding = "rgba8"
	_image_msg.step = resolution.x * 4
	_info_msg = _make_camera_info(optical)
	_worker = LatestWorker.new(_publish)


func _exit_tree() -> void:
	super()
	if _worker:
		_worker.stop()


func _sample() -> void:
	# Skip while a capture is still on its way: a slow GPU drops frames instead of queueing them
	if _pending_ns >= 0 or _in_flight > 0:
		return
	_pending_ns = to_ns(hub.ros_node().now())
	# The camera lives in the viewport (no parent transform): pose it here, once per capture
	_camera.global_transform = global_transform
	_viewport.render_target_update_mode = SubViewport.UPDATE_ONCE
	RenderingServer.frame_post_draw.connect(_on_frame_drawn, CONNECT_ONE_SHOT)


func _on_frame_drawn() -> void:
	var stamp_ns := _pending_ns
	_pending_ns = -1
	var rid := RenderingServer.texture_get_rd_texture(_viewport.get_texture().get_rid())
	if rid.is_valid():
		_in_flight += 1
		_rd.texture_get_data_async(rid, 0, _on_readback.bind(stamp_ns))


func _on_readback(data: PackedByteArray, stamp_ns: int) -> void:
	_in_flight -= 1
	if not data.is_empty():
		_worker.submit([stamp_ns, data])


func _publish(stamp_ns: int, data: PackedByteArray) -> void:
	write_stamp(_image_msg.header, stamp_ns)
	_image_msg.data = data
	write_stamp(_info_msg.header, stamp_ns)
	_image_pub.publish(_image_msg)
	_info_pub.publish(_info_msg)


func _make_camera_info(optical: String) -> RosMsg:
	var msg := RosMsg.from_type("sensor_msgs/msg/CameraInfo")
	msg.header.frame_id = optical
	msg.width = resolution.x
	msg.height = resolution.y
	msg.distortion_model = "plumb_bob"
	msg.d = PackedFloat64Array([0.0, 0.0, 0.0, 0.0, 0.0])
	# Square pixels; Camera3D.fov is vertical (keep_aspect = KEEP_HEIGHT)
	var f := resolution.y / (2.0 * tan(deg_to_rad(fov) / 2.0))
	var cx := resolution.x / 2.0
	var cy := resolution.y / 2.0
	msg.k = PackedFloat64Array([f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0])
	msg.r = PackedFloat64Array([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0])
	msg.p = PackedFloat64Array([f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0])
	return msg
