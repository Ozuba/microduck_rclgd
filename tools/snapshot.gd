extends SceneTree
## Renders screenshots of the robot from three orbit views:
##   godot --path . -s res://tools/snapshot.gd -- <out_dir> <time> [<time>...]
## FIXED=1 puts the robot on its stand (fixed_base).

var _out: String
var _times: Array[float] = []
var _t := 0.0
var _main: Node
var _views: Array[Vector2] = [Vector2(0.0, -0.1), Vector2(PI / 2, -0.1), Vector2(0.6, -0.35)]


func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	_out = args[0]
	for a in args.slice(1):
		_times.append(float(a))
	_main = load("res://Scenes/main.tscn").instantiate()
	root.add_child(_main)
	if OS.get_environment("FIXED") != "":
		_main.get_node("Microduck").fixed_base = true
	physics_frame.connect(func(): _t += 1.0 / Engine.physics_ticks_per_second)
	_run()


func _run() -> void:
	await process_frame
	for t in _times:
		while _t < t:
			await process_frame
		for v in _views.size():
			_main.set("_yaw", _views[v].x)
			_main.set("_pitch", _views[v].y)
			_main.set("_distance", 0.45)
			_main.set("_focus", Vector3.ZERO)
			await process_frame
			await process_frame
			await RenderingServer.frame_post_draw
			root.get_texture().get_image().save_png("%s/t%.2f_v%d.png" % [_out, t, v])
	quit()
