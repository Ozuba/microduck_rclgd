class_name MouseGrab
extends Node3D
## Lets you push things around with the mouse:
##   * left-drag a body (any robot link, the ball) to pull that point toward the cursor through
##     a soft spring, like grabbing it with a hand
##   * Shift + left-click to shove it away from the camera
## The pull is a spring-damper force capped at max_force, so it can tip the robot over or hold
## it up, but not fling it.

@export var camera: Camera3D
## Spring from the grabbed point to the cursor (N/m)
@export var stiffness: float = 30.0
## Damping on the grabbed point's velocity (N·s/m)
@export var damping: float = 1.5
## Force cap (N). The whole robot weighs ~7 N.
@export var max_force: float = 6.0
## Shift + click impulse (N·s)
@export var shove_impulse: float = 0.15

var _body: RigidBody3D
var _local_point: Vector3  # grabbed point, in the body's frame
var _depth: float          # cursor distance from the camera while dragging
var _mouse: Vector2
var _line: MeshInstance3D
var _line_mesh := ImmediateMesh.new()


func _ready() -> void:
	var material := StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.albedo_color = Color(1.0, 0.85, 0.2)
	material.no_depth_test = true
	_line = MeshInstance3D.new()
	_line.mesh = _line_mesh
	_line.material_override = material
	_line.top_level = true
	add_child(_line)


func is_dragging() -> bool:
	return _body != null and is_instance_valid(_body)


func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventMouseButton and event.button_index == MOUSE_BUTTON_LEFT:
		if not event.pressed:
			_body = null
			return
		var hit := _pick(event.position)
		if hit.is_empty() or not hit.collider is RigidBody3D:
			return
		var body: RigidBody3D = hit.collider
		get_viewport().set_input_as_handled()
		if event.shift_pressed:
			var direction := camera.project_ray_normal(event.position)
			body.apply_impulse(direction * shove_impulse, hit.position - body.global_position)
			return
		_body = body
		_local_point = body.to_local(hit.position)
		_depth = camera.global_position.distance_to(hit.position)
		_mouse = event.position
	elif event is InputEventMouseMotion and is_dragging():
		_mouse = event.position


func _physics_process(_delta: float) -> void:
	_line_mesh.clear_surfaces()
	if not is_dragging():
		return
	var target := camera.project_ray_origin(_mouse) + camera.project_ray_normal(_mouse) * _depth
	var point := _body.to_global(_local_point)
	var offset := point - _body.global_position
	var velocity := _body.linear_velocity + _body.angular_velocity.cross(offset)
	var force := ((target - point) * stiffness - velocity * damping).limit_length(max_force)
	_body.apply_force(force, offset)

	_line_mesh.surface_begin(Mesh.PRIMITIVE_LINES)
	_line_mesh.surface_add_vertex(point)
	_line_mesh.surface_add_vertex(target)
	_line_mesh.surface_end()


func _pick(screen: Vector2) -> Dictionary:
	var origin := camera.project_ray_origin(screen)
	var query := PhysicsRayQueryParameters3D.create(origin, origin + camera.project_ray_normal(screen) * 20.0)
	query.collision_mask = 0xFFFFFFFF  # the robot's links are on layer 2
	return get_world_3d().direct_space_state.intersect_ray(query)
