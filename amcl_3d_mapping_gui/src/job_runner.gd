## Runs the tools one job at a time (a queue), each a bash command line in its own process group,
## and streams their output: the lines, and "progress <fraction> <stage>" lines as progress.
class_name JobRunner
extends Node

signal changed(job: Job)  ## added, started, progressed or finished
signal line_added(job: Job, line: String)

enum Status { QUEUED, RUNNING, DONE, FAILED, CANCELLED }


class Job:
	extends RefCounted
	var title: String
	var command: String
	var log_path: String  ## the output is also written there ("": not)
	var on_done: Callable  ## called with the job when it finished (any status)
	var status := Status.QUEUED
	var fraction := -1.0  ## of the stage (-1: unknown)
	var stage := ""
	var lines := PackedStringArray()
	var started := 0.0
	var ended := 0.0
	var exit_code := 0
	var pid := -1
	var _pipe: FileAccess
	var _partial := ""
	var _log: FileAccess
	var _cancel_sent := 0.0

	func seconds() -> float:
		if started == 0.0:
			return 0.0
		return (ended if ended > 0.0 else Time.get_unix_time_from_system()) - started


const MAX_LINES := 5000

var jobs: Array[Job] = []
var _current: Job


## Queues `command` (bash), run after the jobs before it. When a job fails or is cancelled, the
## jobs queued are cancelled (they depend on it).
func run(title: String, command: String, log_path := "", on_done := Callable()) -> Job:
	var job := Job.new()
	job.title = title
	job.command = command
	job.log_path = log_path
	job.on_done = on_done
	jobs.append(job)
	changed.emit(job)
	return job


func busy() -> bool:
	return _current != null or jobs.any(func(j: Job) -> bool: return j.status == Status.QUEUED)


## Stops a running job (SIGINT to its process group, SIGKILL after 30 s) or drops a queued one.
func cancel(job: Job) -> void:
	if job.status == Status.QUEUED:
		job.status = Status.CANCELLED
		changed.emit(job)
		_finish_callbacks(job)
	elif job.status == Status.RUNNING and job._cancel_sent == 0.0:
		job._cancel_sent = Time.get_unix_time_from_system()
		OS.execute("kill", ["-INT", "--", "-%d" % job.pid])


func cancel_queued() -> void:
	for job in jobs:
		if job.status == Status.QUEUED:
			cancel(job)


func _process(_delta: float) -> void:
	if _current == null:
		for job in jobs:
			if job.status == Status.QUEUED:
				_start(job)
				break
	if _current == null:
		return
	var job := _current
	_read(job)
	if job._cancel_sent > 0.0 and Time.get_unix_time_from_system() - job._cancel_sent > 30.0:
		OS.execute("kill", ["-KILL", "--", "-%d" % job.pid])
	if not OS.is_process_running(job.pid):
		_read(job)
		if job._partial != "":
			_add_line(job, job._partial)
			job._partial = ""
		job.exit_code = OS.get_process_exit_code(job.pid)
		job.ended = Time.get_unix_time_from_system()
		if job._cancel_sent > 0.0:
			job.status = Status.CANCELLED
		elif job.exit_code == 0:
			job.status = Status.DONE
		else:
			job.status = Status.FAILED
		if job._log:
			job._log.close()
		_current = null
		changed.emit(job)
		if job.status != Status.DONE:
			cancel_queued()
		_finish_callbacks(job)


func _start(job: Job) -> void:
	if job.log_path != "":
		DirAccess.make_dir_recursive_absolute(job.log_path.get_base_dir())
		job._log = FileAccess.open(job.log_path, FileAccess.WRITE)
		if job._log:
			job._log.store_line("$ " + job.command)
	# Godot starts it in its own session: its process group is signalled on cancel
	var process := OS.execute_with_pipe("bash", ["-c", "exec 2>&1; " + job.command], false)
	if process.is_empty():
		job.status = Status.FAILED
		_add_line(job, "cannot start bash")
		changed.emit(job)
		_finish_callbacks(job)
		return
	job.pid = process["pid"]
	job._pipe = process["stdio"]
	job.status = Status.RUNNING
	job.started = Time.get_unix_time_from_system()
	_current = job
	changed.emit(job)


func _read(job: Job) -> void:
	while true:
		var chunk := job._pipe.get_buffer(65536)
		if chunk.is_empty():
			break
		job._partial += chunk.get_string_from_utf8()
	var parts := job._partial.split("\n")
	job._partial = parts[parts.size() - 1]
	for i in parts.size() - 1:
		_add_line(job, parts[i].trim_suffix("\r"))


func _add_line(job: Job, line: String) -> void:
	if line.begins_with("progress "):
		var fields := line.split(" ", false, 2)
		if fields.size() >= 2 and fields[1].is_valid_float():
			job.fraction = fields[1].to_float()
			job.stage = fields[2] if fields.size() > 2 else ""
			changed.emit(job)
			return
	if job._log:
		job._log.store_line(line)
	job.lines.append(line)
	if job.lines.size() > MAX_LINES:
		job.lines = job.lines.slice(job.lines.size() - MAX_LINES)
	line_added.emit(job, line)


func _finish_callbacks(job: Job) -> void:
	if job.on_done.is_valid():
		job.on_done.call(job)
