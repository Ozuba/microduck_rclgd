extends SceneTree
## Fixed-base servo check:  godot --headless --path . -s res://tools/joint_check.gd
## Holds the trunk, steps every joint 0.2 rad from HOME and prints the tracking error after 1 s
## (what remains is the gravity sag of a kp = 0.55 N·m/rad servo).

var _robot: Microduck


func _initialize() -> void:
	var main: Node = load("res://Scenes/main.tscn").instantiate()
	root.add_child(main)
	_robot = main.get_node("Microduck")
	_run.call_deferred()


func _run() -> void:
	await process_frame
	_robot.fixed_base = true  # resets to HOME on the next physics tick
	await physics_frame
	await physics_frame
	for i in _robot.goals.size():
		var j: Dictionary = MicroduckModel.JOINTS[i]
		_robot.goals[i] = j.home + (0.2 if j.upper > j.home + 0.25 else -0.2)
	await create_timer(1.0, true, true).timeout
	for i in _robot.goals.size():
		print("%-16s goal %+.3f pos %+.3f err %+.3f effort %+.3f N·m" % [MicroduckModel.JOINTS[i].name,
			_robot.goals[i], _robot.positions[i], _robot.goals[i] - _robot.positions[i], _robot.efforts[i]])
	quit()
