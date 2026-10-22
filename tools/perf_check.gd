extends SceneTree
## Frame-time check with all sensors on:  godot --path . -s res://tools/perf_check.gd
## Prints render fps and the average cost of the physics tick (robot + sensors) per second.

var _frames := 0
var _start_us := 0
var _physics_us := 0.0
var _physics_frames := 0


func _initialize() -> void:
	var main: Node = load("res://Scenes/main.tscn").instantiate()
	root.add_child(main)
	main.get_node("Microduck").fixed_base = true
	_run.call_deferred()


func _run() -> void:
	await create_timer(1.0).timeout # skip startup
	_start_us = Time.get_ticks_usec()
	process_frame.connect(func() -> void:
		_frames += 1
		_physics_us += Performance.get_monitor(Performance.TIME_PHYSICS_PROCESS) * 1e6
		_physics_frames += 1)
	await create_timer(5.0).timeout
	var seconds := (Time.get_ticks_usec() - _start_us) / 1e6
	print("render %.1f fps, physics process %.2f ms per frame (%d ticks/s), max fps cap %d" % [
		_frames / seconds, _physics_us / _physics_frames / 1000.0, Engine.physics_ticks_per_second, Engine.max_fps])
	quit()
