extends SceneTree
## Headless physics smoke test:  godot --headless --path . -s res://tools/sim_check.gd
## 1. Free standing in HOME (the robot slowly folds: it needs a balance controller, as in MuJoCo)
## 2. Fixed base: head, neck and beak follow commands
## 3. Torque off: joints go limp; reset brings HOME back

var _robot: Microduck
var _t := 0.0
var _steps: Array[Array] = [] # [time, label, callable or null]


func _initialize() -> void:
	var main: Node = load("res://Scenes/main.tscn").instantiate()
	root.add_child(main)
	_robot = main.get_node("Microduck")
	_steps = [
		[0.02, "spawn", null],
		[1.0, "free standing 1 s", null],
		[1.01, "", func() -> void: _robot.fixed_base = true; _robot.reset_pose()],
		[2.0, "fixed base, HOME", func() -> void: _goal("head_yaw", 0.8); _goal("jaw", 0.4); _goal("neck_pitch", 0.0)],
		[2.3, "head/beak moving 0.3 s", null],
		[3.5, "head/beak settled", func() -> void: _robot.torque_enabled = false],
		[4.5, "torque off 1 s", func() -> void: _robot.torque_enabled = true; _robot.reset_pose()],
		[5.5, "after reset 1 s", func() -> void: quit()],
	]
	physics_frame.connect(_step)


func _step() -> void:
	_t += 1.0 / Engine.physics_ticks_per_second
	while not _steps.is_empty() and _t >= _steps[0][0]:
		var step: Array = _steps.pop_front()
		if step[1] != "":
			_report(step[1])
		if step[2] != null:
			step[2].call()


func _goal(joint: String, value: float) -> void:
	_robot.goals[_find(joint)] = value


func _find(joint: String) -> int:
	return MicroduckModel.JOINTS.find_custom(func(j: Dictionary) -> bool: return j.name == joint)


func _report(label: String) -> void:
	var worst := 0.0
	var worst_name := ""
	for i in _robot.goals.size():
		var e := absf(_robot.goals[i] - _robot.positions[i])
		if e > worst:
			worst = e
			worst_name = MicroduckModel.JOINTS[i].name
	var trunk := _robot.link_transform(MicroduckModel.ROOT_LINK)
	print("%-24s t=%.2f trunk_h=%.3f upright=%.3f worst_err=%.3f (%s) head_yaw=%.3f jaw=%.3f neck_pitch=%.3f" % [
		label, _t, trunk.origin.y, trunk.basis.y.normalized().dot(Vector3.UP), worst, worst_name,
		_robot.positions[_find("head_yaw")], _robot.positions[_find("jaw")], _robot.positions[_find("neck_pitch")]])
