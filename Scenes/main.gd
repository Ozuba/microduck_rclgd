extends Node3D
## Simulator world: the Microduck, a few things for its camera and ToF to see, a viewer camera
## and a HUD. Keys: C cycles the camera, R resets the robot, T toggles servo torque, F toggles
## the fixed base (trunk held in place).
## Left-drag pulls the robot (or the ball), Shift + click shoves it (MouseGrab).
## Right mouse drag orbits, the wheel zooms.

enum CameraMode { ORBIT, FOLLOW, HEAD }
const MODE_NAMES: Array[String] = ["Orbit", "Follow", "Head camera"]

@export var camera_mode: CameraMode = CameraMode.ORBIT

@onready var _robot: Microduck = $Microduck
@onready var _camera: Camera3D = $Camera
@onready var _hud: Label = $Hud/Label
@onready var _foot: MicroduckFootContact = $Microduck/FootContact
@onready var _grab: MouseGrab = $MouseGrab

var _yaw: float = deg_to_rad(35.0)
var _pitch: float = deg_to_rad(-20.0)
var _distance: float = 0.7
var _focus: Vector3


func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventKey and event.pressed and not event.echo:
		match event.keycode:
			KEY_C:
				camera_mode = ((camera_mode + 1) % MODE_NAMES.size()) as CameraMode
			KEY_R:
				_robot.reset_pose()
			KEY_T:
				_robot.torque_enabled = not _robot.torque_enabled
			KEY_F:
				_robot.fixed_base = not _robot.fixed_base
	elif event is InputEventMouseMotion and event.button_mask & MOUSE_BUTTON_MASK_RIGHT:
		_yaw -= event.relative.x * 0.005
		_pitch = clampf(_pitch - event.relative.y * 0.005, -1.4, 0.3)
	elif event is InputEventMouseButton and event.pressed:
		if event.button_index == MOUSE_BUTTON_WHEEL_UP:
			_distance = maxf(0.2, _distance * 0.9)
		elif event.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			_distance = minf(5.0, _distance * 1.1)


func _process(delta: float) -> void:
	var trunk := _robot.link_transform(MicroduckModel.ROOT_LINK)
	# Hold the view still while dragging, or the cursor's target would move with the robot
	if not _grab.is_dragging():
		_focus = _focus.lerp(trunk.origin, 1.0 - exp(-delta * 6.0)) if _focus != Vector3.ZERO else trunk.origin
	match camera_mode:
		CameraMode.ORBIT:
			_camera.fov = 45.0
			var offset := Basis.from_euler(Vector3(_pitch, _yaw, 0.0)) * Vector3(0, 0, _distance)
			_camera.look_at_from_position(_focus + offset, _focus)
		CameraMode.FOLLOW:
			_camera.fov = 45.0
			var back := trunk.basis.z
			back.y = 0.0
			back = back.normalized() if back.length() > 0.01 else Vector3.BACK
			_camera.look_at_from_position(_focus + back * _distance + Vector3.UP * 0.25, _focus)
		CameraMode.HEAD:
			var head: MicroduckCamera = $Microduck/Links/head/Frame/HeadCamera
			_camera.global_transform = head.global_transform
			_camera.fov = head.fov
	_update_hud()


func _update_hud() -> void:
	var contacts := _foot.contacts()
	var trunk := _robot.link_transform(MicroduckModel.ROOT_LINK)
	var max_effort := 0.0
	for e in _robot.efforts:
		max_effort = maxf(max_effort, absf(e))
	_hud.text = "\n".join([
		"Microduck  |  %d fps  |  physics %d Hz" % [Engine.get_frames_per_second(), Engine.physics_ticks_per_second],
		"Camera: %s (C)   Reset: R   Torque: %s (T)   Fixed base: %s (F)" % [MODE_NAMES[camera_mode],
				"ON" if _robot.torque_enabled else "OFF", "ON" if _robot.fixed_base else "OFF"],
		"Left-drag: pull   Shift+click: shove   Right-drag: orbit   Wheel: zoom",
		"Trunk height %.3f m   Feet L %d R %d   Max |effort| %.2f N·m" % [trunk.origin.y, contacts[0], contacts[1], max_effort],
	])
