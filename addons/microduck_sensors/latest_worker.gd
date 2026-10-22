extends RefCounted
## Runs `fn` on its own thread for the most recent job only. A job submitted while another is
## waiting replaces it: for sensor data, publishing the newest sample beats catching up.
## The owner must call stop() before ROS shuts down or the owner is freed.

var _fn: Callable
var _pending: Array = []
var _has_pending: bool = false
var _stopping: bool = false
var _mutex := Mutex.new()
var _semaphore := Semaphore.new()
var _thread := Thread.new()


func _init(fn: Callable) -> void:
	_fn = fn
	_thread.start(_run)


func submit(args: Array) -> void:
	_mutex.lock()
	var wake := not _has_pending
	_pending = args
	_has_pending = true
	_mutex.unlock()
	if wake:
		_semaphore.post()


func stop() -> void:
	if not _thread.is_started():
		return
	_mutex.lock()
	_stopping = true
	_mutex.unlock()
	_semaphore.post()
	_thread.wait_to_finish()


func _run() -> void:
	while true:
		_semaphore.wait()
		_mutex.lock()
		var stopping := _stopping
		var args := _pending
		var has := _has_pending
		_pending = []
		_has_pending = false
		_mutex.unlock()
		if stopping:
			return
		if has:
			_fn.callv(args)
