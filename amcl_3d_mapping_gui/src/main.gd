## The mapping tool's window: a map database's drives, its 3D view, its actions and their jobs.
extends Control

const ACCENT := Color("#4cc9f0")
const PANEL := Color(0.11, 0.12, 0.15)
const PANEL_LIGHT := Color(0.15, 0.16, 0.20)

var settings := Settings.new()
var runner := JobRunner.new()
var model: MapDatabaseModel

var _viewer := MapViewer.new()
var _database_label := Label.new()
var _summary := Label.new()
var _drives := Tree.new()
var _details := RichTextLabel.new()
var _buttons := {}
var _jobs := ItemList.new()
var _log := RichTextLabel.new()
var _progress := ProgressBar.new()
var _stage := Label.new()
var _cancel := Button.new()
var _status := Label.new()
var _setup := PanelContainer.new()
var _setup_label := Label.new()
var _settings_dialog: SettingsDialog
var _add_dialog: AddDriveDialog
var _open_dialog := FileDialog.new()
var _reference_dialog := FileDialog.new()
var _confirm := ConfirmationDialog.new()
var _alert := AcceptDialog.new()
var _shown_job: JobRunner.Job
var _selected := -1


func _ready() -> void:
	theme = _make_theme()
	add_child(runner)
	runner.changed.connect(_job_changed)
	runner.line_added.connect(_job_line)
	_build()
	_settings_dialog = SettingsDialog.new(settings)
	_settings_dialog.confirmed.connect(_refresh_ui)
	add_child(_settings_dialog)
	_add_dialog = AddDriveDialog.new(settings)
	_add_dialog.requested.connect(_add_drive)
	add_child(_add_dialog)
	for dialog in [_open_dialog, _reference_dialog]:
		dialog.access = FileDialog.ACCESS_FILESYSTEM
		dialog.file_mode = FileDialog.FILE_MODE_OPEN_DIR
		dialog.use_native_dialog = false
		add_child(dialog)
	_open_dialog.title = "Open or create a map database (a directory)"
	_open_dialog.dir_selected.connect(open_database)
	_reference_dialog.title = "The reference map (an Autoware tile map directory)"
	_reference_dialog.dir_selected.connect(_set_reference)
	add_child(_confirm)
	add_child(_alert)
	var last := str(settings.get_value("last_database"))
	if last != "" and DirAccess.dir_exists_absolute(last):
		open_database(last)
	else:
		_refresh_ui()


func _process(_delta: float) -> void:
	if _shown_job and _shown_job.status == JobRunner.Status.RUNNING:
		_update_job_view()


# --- the database ---------------------------------------------------------------------------

func open_database(path: String) -> void:
	var loaded := MapDatabaseModel.load_from(path)
	if loaded == null:
		_show_alert("%s is not a map database, nor an empty directory to start one in." % path)
		return
	var first := model == null or model.directory != path
	model = loaded
	settings.set_value("last_database", path)
	if first:
		_selected = -1
	_viewer.show_model(model, first)
	_viewer.select_session(_selected)
	_refresh_ui()
	if not model.is_empty() and not FileAccess.file_exists(path + "/preview/map.bin") and model.map_written and not runner.busy():
		_run_database("Preview", ["preview", "voxel=%s" % settings.get_value("preview_voxel")])


func reload() -> void:
	if model:
		open_database(model.directory)


func _refresh_ui() -> void:
	var has := model != null
	_database_label.text = model.directory if has else "No database open"
	_fill_drives()
	_show_details()
	var anchored := has and (model.frozen_num() > 0 or model.reference != "")
	var unfrozen := has and model.sessions.size() > model.frozen_num()
	var tools_ok := settings.missing("tools") == ""
	_setup_label.text = settings.missing("autoware")
	_setup.visible = _setup_label.text != ""
	_buttons["add"].disabled = not has
	_buttons["optimize"].disabled = not (has and unfrozen and tools_ok)
	_buttons["map"].disabled = not (has and not model.is_empty() and tools_ok)
	_buttons["freeze"].disabled = not (has and unfrozen and tools_ok)
	_buttons["update"].disabled = not (has and unfrozen and model.frozen_num() > 0 and tools_ok)
	_buttons["reference"].disabled = not (has and model.is_empty() and model.reference == "" and tools_ok)
	_buttons["preview"].disabled = not (has and model.map_written and tools_ok)
	_buttons["reload"].disabled = not has
	if not has:
		_summary.text = "Open a database directory, or an empty one to start a map."
		return
	var length := 0.0
	for s in model.sessions:
		length += s.length
	var across: int = model.sessions.reduce(func(sum: int, s: MapDatabaseModel.Session) -> int: return sum + s.loops, 0) / 2
	_summary.text = "%d drives · %.1f km · %d submaps · %d loops (%d across drives)%s%s" % [
		model.sessions.size(), length / 1000.0, model.poses.size(), model.loops.size(), across,
		" · %d frozen" % model.frozen_num() if model.frozen_num() > 0 else "",
		" · reference map (%d submaps on it)" % model.matches.size() if model.reference != "" else ""]
	if model.poses.size() > 0:
		_summary.text += " · GNSS offset %.2f, %.2f, %.2f m" % [model.gnss_bias.x, model.gnss_bias.y, model.gnss_bias.z]


func _fill_drives() -> void:
	_drives.clear()
	var root := _drives.create_item()
	if model == null:
		return
	for s in model.sessions:
		var item := _drives.create_item(root)
		item.set_text(0, s.name)
		item.set_custom_color(0, MapViewer.PALETTE[s.index % MapViewer.PALETTE.size()])
		item.set_text(1, "%.1f" % (s.length / 1000.0))
		item.set_text(2, str(s.gnss_num))
		item.set_text(3, str(s.loops))
		item.set_text(4, "%.2f" % s.horizontal_median if s.horizontal_median >= 0.0 else "–")
		item.set_text(5, "%.2f" % s.vertical_median if s.vertical_median >= 0.0 else "–")
		item.set_text(6, "frozen" if s.frozen else "")
		if s.horizontal_median >= 0.0:
			item.set_custom_color(4, MapViewer._error_color(s.horizontal_median))
		if s.frozen:
			item.set_custom_color(6, Color("#00b4d8"))
		for column in range(1, 7):
			item.set_text_alignment(column, HORIZONTAL_ALIGNMENT_RIGHT)
		item.set_metadata(0, s.index)
		if s.index == _selected:
			item.select(0)


func _show_details() -> void:
	if model == null or _selected < 0 or _selected >= model.sessions.size():
		_details.text = "[color=#8a93a6]Click a drive in the list or its path in the view. Double-click the view to centre there.[/color]"
		return
	var s := model.sessions[_selected]
	var duration := (s.end_stamp - s.start_stamp) * 1e-9
	var start := Time.get_datetime_string_from_unix_time(int(s.start_stamp / 1_000_000_000) + 9 * 3600, true)
	var lines := PackedStringArray([
		"[b]%s[/b]%s" % [s.name, "  [color=#00b4d8]frozen[/color]" if s.frozen else ""],
		"%s (JST) · %.1f min · %.2f km · %d submaps · %d keyframes" % [start, duration / 60.0, s.length / 1000.0, s.submap_num, s.keyframes.size()],
		"GNSS: %d fixes, heights %s · loops to other drives: %d" % [s.gnss_num, s.gnss_height, s.loops],
	])
	if s.horizontal_median >= 0.0:
		lines.append("Against its localization: horizontal %.2f m, vertical %.2f m (medians)" % [s.horizontal_median, s.vertical_median])
	lines.append("[color=#8a93a6]%s[/color]" % s.submap_directory)
	_details.text = "\n".join(lines)


# --- the actions ----------------------------------------------------------------------------

## A job of autoware_map_database on the database, then its preview, then a reload.
func _run_database(title: String, arguments: Array, preview := true) -> void:
	var command := "%s %s %s" % [settings.tool("autoware_map_database"), Settings.quote(model.directory), " ".join(arguments)]
	var log := _log_path(title)
	if preview and arguments[0] != "preview":
		runner.run(title, settings.shell(command), log)
		command = "%s %s preview voxel=%s" % [settings.tool("autoware_map_database"), Settings.quote(model.directory), settings.get_value("preview_voxel")]
		title = "Preview"
	runner.run(title, settings.shell(command), _log_path(title), func(_job: JobRunner.Job) -> void: reload())


func _log_path(title: String) -> String:
	var stamp := Time.get_datetime_string_from_system().replace(":", "").replace("-", "")
	return model.directory.path_join("logs").path_join("%s_%s.log" % [stamp, title.to_snake_case().replace(" ", "_")])


func _add_drive(name: String, steps: Array) -> void:
	for step in steps:
		runner.run(step["title"], settings.shell(step["command"], step["with_autoware"]), _log_path(step["title"]),
			func(_job: JobRunner.Job) -> void: reload())
	runner.run("Preview", settings.shell("%s %s preview voxel=%s" % [
		settings.tool("autoware_map_database"), Settings.quote(model.directory), settings.get_value("preview_voxel")]),
		_log_path("Preview"), func(_job: JobRunner.Job) -> void: reload())
	_status_text("Adding %s: %d steps queued." % [name, steps.size()])


func _ask(text: String, action: Callable) -> void:
	_confirm.dialog_text = text
	for connection in _confirm.confirmed.get_connections():
		_confirm.confirmed.disconnect(connection["callable"])
	_confirm.confirmed.connect(action, CONNECT_ONE_SHOT)
	_confirm.popup_centered()


func _action(name: String) -> void:
	match name:
		"open":
			if model:
				_open_dialog.current_dir = model.directory.get_base_dir()
			_open_dialog.popup_centered_ratio(0.6)
		"settings":
			_settings_dialog.popup_centered()
		"reload":
			reload()
		"add":
			_add_dialog.open(model)
		"optimize":
			_ask("Optimize all the drives not frozen together again (the loops and the GNSS of all of them), then write the map?",
				func() -> void: _run_database("Optimize", ["optimize", "backend=" + str(settings.get_value("backend"))]))
		"map":
			_run_database("Write the map", ["map"])
		"freeze":
			_ask("Freeze the map: the drives so far are held and their tiles are never rewritten; later drives are joined to them. This cannot be undone.",
				func() -> void: _run_database("Freeze", ["freeze"]))
		"update":
			_ask("Rewrite the frozen tiles that the drives added since reach (what changed there), then freeze them all. This cannot be undone.",
				func() -> void: _run_database("Freeze and update", ["freeze", "update=true"]))
		"reference":
			_reference_dialog.popup_centered_ratio(0.6)
		"preview":
			_run_database("Preview", ["preview", "voxel=%s" % settings.get_value("preview_voxel")])


func _set_reference(path: String) -> void:
	if not FileAccess.file_exists(path + "/pointcloud_map_metadata.yaml"):
		_show_alert("%s has no pointcloud_map_metadata.yaml: choose an Autoware tile map's directory." % path)
		return
	_run_database("Set the reference map", ["reference", Settings.quote(path)])


# --- the jobs -------------------------------------------------------------------------------

func _job_changed(job: JobRunner.Job) -> void:
	var index := runner.jobs.find(job)
	while _jobs.item_count <= index:
		_jobs.add_item("")
	var icon: String = {
		JobRunner.Status.QUEUED: "○", JobRunner.Status.RUNNING: "▶", JobRunner.Status.DONE: "✓",
		JobRunner.Status.FAILED: "✗", JobRunner.Status.CANCELLED: "■"}[job.status]
	var time := " · %s" % _duration(job.seconds()) if job.started > 0.0 else ""
	_jobs.set_item_text(index, "%s  %s%s" % [icon, job.title, time])
	var color: Color = {
		JobRunner.Status.QUEUED: Color(0.6, 0.62, 0.68), JobRunner.Status.RUNNING: ACCENT,
		JobRunner.Status.DONE: Color("#7bd88f"), JobRunner.Status.FAILED: Color("#ff6b6b"),
		JobRunner.Status.CANCELLED: Color("#e9c46a")}[job.status]
	_jobs.set_item_custom_fg_color(index, color)
	if job.status == JobRunner.Status.RUNNING and (_shown_job == null or _shown_job.status != JobRunner.Status.RUNNING):
		_show_job(job)
	elif job == _shown_job:
		_update_job_view()
	if job.status == JobRunner.Status.FAILED:
		_status_text("%s failed (exit %d): see its output." % [job.title, job.exit_code], true)
		_show_job(job)
	elif job.status == JobRunner.Status.DONE:
		_status_text("%s done in %s." % [job.title, _duration(job.seconds())])


func _job_line(job: JobRunner.Job, line: String) -> void:
	if job != _shown_job:
		return
	_log.add_text(line + "\n")


func _show_job(job: JobRunner.Job) -> void:
	_shown_job = job
	_jobs.select(runner.jobs.find(job))
	_log.clear()
	_log.add_text("\n".join(job.lines) + ("\n" if not job.lines.is_empty() else ""))
	_update_job_view()


func _update_job_view() -> void:
	var job := _shown_job
	if job == null:
		return
	var running := job.status == JobRunner.Status.RUNNING
	_cancel.disabled = not (running or job.status == JobRunner.Status.QUEUED)
	_cancel.text = "Cancel" if running or job.status == JobRunner.Status.QUEUED else "Done"
	if job.fraction >= 0.0:
		_progress.indeterminate = false
		_progress.value = job.fraction * 100.0
	else:
		_progress.indeterminate = running
		_progress.value = 100.0 if job.status == JobRunner.Status.DONE else 0.0
	var eta := ""
	if running and job.fraction > 0.02:
		eta = " · about %s left in this stage" % _duration(job.seconds() * (1.0 - job.fraction) / job.fraction)
	_stage.text = "%s%s — %s%s" % [job.title, " · " + job.stage if job.stage != "" else "", _duration(job.seconds()), eta]


static func _duration(seconds: float) -> String:
	if seconds < 60.0:
		return "%d s" % int(seconds)
	if seconds < 3600.0:
		return "%d min %02d s" % [int(seconds / 60.0), int(seconds) % 60]
	return "%d h %02d min" % [int(seconds / 3600.0), int(seconds / 60.0) % 60]


# --- the layout -----------------------------------------------------------------------------

func _build() -> void:
	set_anchors_preset(Control.PRESET_FULL_RECT)
	var background := ColorRect.new()
	background.color = Color(0.08, 0.09, 0.11)
	background.set_anchors_preset(Control.PRESET_FULL_RECT)
	add_child(background)
	var root := VBoxContainer.new()
	root.set_anchors_preset(Control.PRESET_FULL_RECT)
	root.add_theme_constant_override("separation", 0)
	add_child(root)
	root.add_child(_top_bar())
	root.add_child(_setup_bar())
	var split := HSplitContainer.new()
	split.size_flags_vertical = Control.SIZE_EXPAND_FILL
	split.split_offset = 0
	root.add_child(split)
	split.add_child(_side_panel())
	var right := VSplitContainer.new()
	right.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	right.split_offset = 560
	split.add_child(right)
	right.add_child(_view_panel())
	right.add_child(_job_panel())
	root.add_child(_status_bar())


## What the settings miss, with a button to them; hidden when nothing is missing.
func _setup_bar() -> Control:
	_setup.add_theme_stylebox_override("panel", _box(Color("#5c3d0a"), 0, Vector4(14, 6, 14, 6)))
	var row := HBoxContainer.new()
	_setup.add_child(row)
	_setup_label.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	row.add_child(_setup_label)
	var open := Button.new()
	open.text = "Open Settings"
	open.pressed.connect(_action.bind("settings"))
	row.add_child(open)
	return _setup


func _top_bar() -> Control:
	var bar := PanelContainer.new()
	bar.add_theme_stylebox_override("panel", _box(PANEL, 0, Vector4(14, 8, 14, 8)))
	var row := HBoxContainer.new()
	row.add_theme_constant_override("separation", 10)
	bar.add_child(row)
	var title := Label.new()
	title.text = "amcl_3d mapping"
	title.add_theme_font_size_override("font_size", 18)
	title.add_theme_color_override("font_color", ACCENT)
	row.add_child(title)
	var separator := VSeparator.new()
	row.add_child(separator)
	_database_label.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_database_label.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	_database_label.add_theme_color_override("font_color", Color(0.75, 0.78, 0.85))
	row.add_child(_database_label)
	row.add_child(_button("open", "Open database…", "Open a map database, or an empty directory to start one"))
	row.add_child(_button("reload", "Reload", "Read the database again"))
	row.add_child(_button("settings", "Settings", "The tools' and Autoware's paths, the vehicle"))
	return bar


func _side_panel() -> Control:
	var panel := PanelContainer.new()
	panel.custom_minimum_size = Vector2(470, 0)
	panel.add_theme_stylebox_override("panel", _box(PANEL, 0, Vector4(12, 12, 12, 12)))
	var box := VBoxContainer.new()
	box.add_theme_constant_override("separation", 10)
	panel.add_child(box)
	box.add_child(_heading("Drives"))
	_summary.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_summary.add_theme_color_override("font_color", Color(0.7, 0.74, 0.82))
	box.add_child(_summary)
	_drives.columns = 7
	_drives.hide_root = true
	_drives.column_titles_visible = true
	_drives.select_mode = Tree.SELECT_ROW
	_drives.size_flags_vertical = Control.SIZE_EXPAND_FILL
	var titles := ["Drive", "km", "GNSS", "Loops", "Err h", "Err v", ""]
	var tips := ["", "length", "GNSS fixes", "loops to other drives", "horizontal error against its localization (median, m)", "vertical (median, m)", ""]
	for c in titles.size():
		_drives.set_column_title(c, titles[c])
		_drives.set_column_title_tooltip_text(c, tips[c])
		_drives.set_column_expand(c, c == 0)
		_drives.set_column_custom_minimum_width(c, [130, 44, 52, 46, 44, 44, 52][c])
	_drives.item_selected.connect(func() -> void: _select(_drives.get_selected().get_metadata(0)))
	_drives.item_activated.connect(func() -> void: _viewer.frame_session(_selected))
	box.add_child(_drives)
	_details.bbcode_enabled = true
	_details.fit_content = true
	_details.custom_minimum_size = Vector2(0, 96)
	_details.add_theme_stylebox_override("normal", _box(PANEL_LIGHT, 8, Vector4(10, 8, 10, 8)))
	box.add_child(_details)
	box.add_child(_heading("Build"))
	var grid := GridContainer.new()
	grid.columns = 2
	grid.add_theme_constant_override("h_separation", 8)
	grid.add_theme_constant_override("v_separation", 8)
	box.add_child(grid)
	var actions := [
		["add", "＋ Add a drive…", "A rosbag: its dataset, dense scans, submaps, then joined to the map (loops, GNSS)", true],
		["optimize", "Optimize all", "All the drives not frozen again, together, then the map written", false],
		["map", "Write the map", "The tile map (map/) at the drives' poses now", false],
		["preview", "Refresh the view", "The 3D view's points again (preview/)", false],
		["freeze", "Freeze", "Hold the drives so far and their tiles; later drives extend the map", false],
		["update", "Freeze + update", "Rewrite the frozen tiles the drives since reach, then freeze", false],
		["reference", "Reference map…", "Before the first drive: an existing map to align the drives to (only the tiles beyond it are written)", false],
	]
	for a in actions:
		var button := _button(a[0], a[1], a[2])
		button.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		if a[3]:
			button.add_theme_stylebox_override("normal", _box(ACCENT.darkened(0.45), 6, Vector4(10, 7, 10, 7)))
			button.add_theme_stylebox_override("hover", _box(ACCENT.darkened(0.3), 6, Vector4(10, 7, 10, 7)))
		grid.add_child(button)
	return panel


func _view_panel() -> Control:
	var holder := Control.new()
	holder.size_flags_vertical = Control.SIZE_EXPAND_FILL
	holder.custom_minimum_size = Vector2(0, 300)
	_viewer.set_anchors_preset(Control.PRESET_FULL_RECT)
	_viewer.session_picked.connect(_select)
	holder.add_child(_viewer)
	var overlay := PanelContainer.new()
	overlay.position = Vector2(12, 12)
	overlay.add_theme_stylebox_override("panel", _box(Color(0.1, 0.11, 0.14, 0.85), 8, Vector4(10, 8, 10, 8)))
	var box := VBoxContainer.new()
	box.add_theme_constant_override("separation", 2)
	overlay.add_child(box)
	var layers := [
		["map", "Map points"], ["reference", "Reference map"], ["paths", "Drive paths"],
		["loops", "Loops (yellow: across drives)"], ["removed", "Seen through (removed)"],
		["frozen", "Frozen tiles"], ["reference_tiles", "Reference tiles"],
	]
	for layer in layers:
		var check := CheckBox.new()
		check.theme_type_variation = "FlatCheckBox"
		check.text = layer[1]
		check.button_pressed = _viewer.layers[layer[0]]
		check.toggled.connect(func(on: bool) -> void: _viewer.set_layer(layer[0], on))
		box.add_child(check)
	var errors := CheckBox.new()
	errors.theme_type_variation = "FlatCheckBox"
	errors.text = "Colour paths by error"
	errors.tooltip_text = "green 0, yellow 0.25 m, red 0.5 m: horizontal, against each drive's localization"
	errors.toggled.connect(_viewer.set_color_by_error)
	box.add_child(errors)
	var size_row := HBoxContainer.new()
	var size_label := Label.new()
	size_label.text = "Point size"
	size_row.add_child(size_label)
	var slider := HSlider.new()
	slider.min_value = 1.0
	slider.max_value = 6.0
	slider.step = 0.5
	slider.value = _viewer.point_size
	slider.custom_minimum_size = Vector2(110, 0)
	slider.value_changed.connect(func(v: float) -> void: _viewer.point_size = v)
	size_row.add_child(slider)
	box.add_child(size_row)
	var view_row := HBoxContainer.new()
	for b in [["Top view", "From above, north up", _viewer.top_view], ["Fit all", "Everything in view", _viewer.frame_everything]]:
		var button := Button.new()
		button.text = b[0]
		button.tooltip_text = b[1]
		button.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		button.pressed.connect(b[2])
		view_row.add_child(button)
	box.add_child(view_row)
	holder.add_child(overlay)
	var help := Label.new()
	help.text = MapViewer.HELP
	help.add_theme_color_override("font_color", Color(0.6, 0.64, 0.72, 0.8))
	help.add_theme_font_size_override("font_size", 12)
	help.set_anchors_preset(Control.PRESET_BOTTOM_LEFT)
	help.position = Vector2(12, -26)
	holder.add_child(help)
	return holder


func _job_panel() -> Control:
	var panel := PanelContainer.new()
	panel.custom_minimum_size = Vector2(0, 200)
	panel.add_theme_stylebox_override("panel", _box(PANEL, 0, Vector4(12, 10, 12, 10)))
	var row := HSplitContainer.new()
	panel.add_child(row)
	var left := VBoxContainer.new()
	left.custom_minimum_size = Vector2(340, 0)
	left.add_child(_heading("Jobs"))
	_jobs.size_flags_vertical = Control.SIZE_EXPAND_FILL
	_jobs.item_selected.connect(func(i: int) -> void: _show_job(runner.jobs[i]))
	left.add_child(_jobs)
	row.add_child(left)
	var right := VBoxContainer.new()
	right.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	var head := HBoxContainer.new()
	_stage.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_stage.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	_stage.text = "No job yet"
	head.add_child(_stage)
	_cancel.text = "Cancel"
	_cancel.disabled = true
	_cancel.pressed.connect(func() -> void:
		if _shown_job:
			runner.cancel(_shown_job))
	head.add_child(_cancel)
	right.add_child(head)
	_progress.custom_minimum_size = Vector2(0, 6)
	_progress.show_percentage = false
	right.add_child(_progress)
	_log.scroll_following = true
	_log.selection_enabled = true
	_log.add_theme_stylebox_override("normal", _box(Color(0.07, 0.08, 0.10), 6, Vector4(8, 6, 8, 6)))
	_log.size_flags_vertical = Control.SIZE_EXPAND_FILL
	_log.add_theme_font_override("normal_font", _mono_font())
	_log.add_theme_font_size_override("normal_font_size", 12)
	right.add_child(_log)
	row.add_child(right)
	return panel


func _status_bar() -> Control:
	var bar := PanelContainer.new()
	bar.add_theme_stylebox_override("panel", _box(Color(0.06, 0.07, 0.09), 0, Vector4(12, 4, 12, 4)))
	_status.add_theme_font_size_override("font_size", 12)
	_status.add_theme_color_override("font_color", Color(0.6, 0.64, 0.72))
	bar.add_child(_status)
	return bar


func _select(index: int) -> void:
	_selected = index
	_viewer.select_session(index)
	_show_details()
	if index < 0:
		_drives.deselect_all()
	else:
		for item in _drives.get_root().get_children():
			if item.get_metadata(0) == index:
				item.select(0)
				_drives.scroll_to_item(item)


func _status_text(text: String, error := false) -> void:
	_status.text = text
	_status.add_theme_color_override("font_color", Color("#ff6b6b") if error else Color(0.6, 0.64, 0.72))


func _show_alert(text: String) -> void:
	_alert.dialog_text = text
	_alert.popup_centered()


func _button(id: String, text: String, tip: String) -> Button:
	var button := Button.new()
	button.text = text
	button.tooltip_text = tip
	button.pressed.connect(_action.bind(id))
	_buttons[id] = button
	return button


func _heading(text: String) -> Label:
	var label := Label.new()
	label.text = text.to_upper()
	label.add_theme_font_size_override("font_size", 12)
	label.add_theme_color_override("font_color", Color(0.55, 0.6, 0.7))
	return label


static func _box(color: Color, radius: int, margins: Vector4) -> StyleBoxFlat:
	var box := StyleBoxFlat.new()
	box.bg_color = color
	box.set_corner_radius_all(radius)
	box.content_margin_left = margins.x
	box.content_margin_top = margins.y
	box.content_margin_right = margins.z
	box.content_margin_bottom = margins.w
	return box


static func _mono_font() -> Font:
	var font := SystemFont.new()
	font.font_names = PackedStringArray(["DejaVu Sans Mono", "Ubuntu Mono", "monospace"])
	return font


func _make_theme() -> Theme:
	var t := Theme.new()
	var font := SystemFont.new()
	font.font_names = PackedStringArray(["Inter", "Noto Sans", "Ubuntu", "DejaVu Sans", "sans-serif"])
	t.default_font = font
	t.default_font_size = 14
	var normal := _box(PANEL_LIGHT, 6, Vector4(10, 7, 10, 7))
	var hover := _box(Color(0.2, 0.22, 0.27), 6, Vector4(10, 7, 10, 7))
	var pressed := _box(ACCENT.darkened(0.5), 6, Vector4(10, 7, 10, 7))
	var disabled := _box(Color(0.12, 0.13, 0.16), 6, Vector4(10, 7, 10, 7))
	t.set_stylebox("normal", "Button", normal)
	t.set_stylebox("hover", "Button", hover)
	t.set_stylebox("pressed", "Button", pressed)
	t.set_stylebox("disabled", "Button", disabled)
	t.set_stylebox("focus", "Button", StyleBoxEmpty.new())
	t.set_color("font_disabled_color", "Button", Color(0.4, 0.42, 0.48))
	# without the buttons' boxes (CheckBox takes them from Button otherwise)
	t.set_type_variation("FlatCheckBox", "CheckBox")
	for style in ["normal", "hover", "pressed", "hover_pressed", "disabled", "focus"]:
		t.set_stylebox(style, "FlatCheckBox", _box(Color(0, 0, 0, 0), 0, Vector4(2, 3, 2, 3)))
	var field := _box(Color(0.07, 0.08, 0.10), 6, Vector4(8, 6, 8, 6))
	field.border_color = Color(0.22, 0.24, 0.3)
	field.set_border_width_all(1)
	t.set_stylebox("normal", "LineEdit", field)
	t.set_stylebox("normal", "TextEdit", field)
	t.set_stylebox("read_only", "TextEdit", field)
	t.set_stylebox("panel", "Tree", field)
	t.set_stylebox("panel", "ItemList", field)
	t.set_stylebox("selected", "Tree", _box(ACCENT.darkened(0.6), 4, Vector4.ZERO))
	t.set_stylebox("selected_focus", "Tree", _box(ACCENT.darkened(0.55), 4, Vector4.ZERO))
	t.set_stylebox("selected", "ItemList", _box(ACCENT.darkened(0.6), 4, Vector4.ZERO))
	t.set_stylebox("selected_focus", "ItemList", _box(ACCENT.darkened(0.55), 4, Vector4.ZERO))
	t.set_color("font_color", "Tree", Color(0.85, 0.87, 0.92))
	t.set_color("title_button_color", "Tree", Color(0.55, 0.6, 0.7))
	t.set_stylebox("title_button_normal", "Tree", _box(PANEL, 0, Vector4(6, 4, 6, 4)))
	t.set_constant("v_separation", "Tree", 6)
	var bar := _box(Color(0.07, 0.08, 0.10), 3, Vector4.ZERO)
	t.set_stylebox("background", "ProgressBar", bar)
	t.set_stylebox("fill", "ProgressBar", _box(ACCENT, 3, Vector4.ZERO))
	t.set_stylebox("panel", "Window", _box(PANEL, 8, Vector4(16, 16, 16, 16)))
	t.set_stylebox("embedded_border", "Window", _box(PANEL, 8, Vector4(16, 36, 16, 16)))
	t.set_color("title_color", "Window", ACCENT)
	return t
