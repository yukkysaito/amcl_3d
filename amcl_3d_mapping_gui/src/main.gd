## The mapping tool's window. Left: the map's state (its finalized part and its drafts), its
## drives and the steps (add a drive, re-adjust the drafts, finalize them). Right: the view, which
## only shows, and the jobs that the steps run.
extends Control

var settings := Settings.new()
var runner := JobRunner.new()
var model: MapDatabaseModel

var _viewer := MapViewer.new()
var _database_label := Label.new()
var _state := VBoxContainer.new()
var _summary := Label.new()
var _drives := Tree.new()
var _details := RichTextLabel.new()
var _steps := {}  ## id -> Button
var _jobs := ItemList.new()
var _log := RichTextLabel.new()
var _progress := ProgressBar.new()
var _stage := Label.new()
var _cancel := Button.new()
var _status := Label.new()
var _setup := PanelContainer.new()
var _setup_label := Label.new()
var _legend := Label.new()
var _settings_dialog: SettingsDialog
var _add_dialog: AddDriveDialog
var _finalize_dialog := FinalizeDialog.new()
var _open_dialog := FileDialog.new()
var _reference_dialog := FileDialog.new()
var _confirm := ConfirmationDialog.new()
var _alert := AcceptDialog.new()
var _shown_job: JobRunner.Job
var _selected := -1


func _ready() -> void:
	I18n.apply(str(settings.get_value("language")))
	theme = Style.make_theme()
	add_child(runner)
	runner.changed.connect(_job_changed)
	runner.line_added.connect(_job_line)
	_build()
	_settings_dialog = SettingsDialog.new(settings)
	_settings_dialog.confirmed.connect(func() -> void:
		I18n.apply(str(settings.get_value("language")))
		_refresh_ui())
	add_child(_settings_dialog)
	_add_dialog = AddDriveDialog.new(settings)
	_add_dialog.requested.connect(_add_drive)
	add_child(_add_dialog)
	_finalize_dialog.finalize.connect(_finalize)
	add_child(_finalize_dialog)
	for dialog in [_open_dialog, _reference_dialog]:
		dialog.access = FileDialog.ACCESS_FILESYSTEM
		dialog.file_mode = FileDialog.FILE_MODE_OPEN_DIR
		dialog.use_native_dialog = false
		add_child(dialog)
	_open_dialog.title = "Open a map (a directory; an empty one starts a new map)"
	_open_dialog.dir_selected.connect(open_database)
	_reference_dialog.title = "The existing map to start from (an Autoware map's pointcloud_map directory)"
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


func _notification(what: int) -> void:
	if what == NOTIFICATION_TRANSLATION_CHANGED and not _steps.is_empty():  # built
		_refresh_ui()


# --- the database ---------------------------------------------------------------------------

func open_database(path: String) -> void:
	var loaded := MapDatabaseModel.load_from(path)
	if loaded == null:
		_show_alert(tr("%s is not a map, nor an empty directory to start one in.") % path)
		return
	var first := model == null or model.directory != path
	model = loaded
	settings.set_value("last_database", path)
	if first:
		_selected = -1
	_viewer.show_model(model, first)
	_viewer.select_session(_selected)
	_refresh_ui()
	if model.map_written and not FileAccess.file_exists(path + "/preview/map.bin") and not runner.busy():
		_queue_preview()


func reload() -> void:
	if model:
		open_database(model.directory)


func _drafts() -> Array:
	return model.sessions.filter(func(s: MapDatabaseModel.Session) -> bool: return not s.frozen) if model else []


func _refresh_ui() -> void:
	var has := model != null
	_database_label.text = model.directory if has else tr("No map open")
	_setup_label.text = tr(settings.missing("autoware"))
	_setup.visible = settings.missing("autoware") != ""
	_fill_state()
	_fill_drives()
	_show_details()
	_update_legend()
	var tools_ok := settings.missing("tools") == ""
	var drafts := _drafts().size()
	_steps["add"].disabled = not has
	_steps["optimize"].disabled = not (tools_ok and drafts > 0)
	_steps["finalize"].disabled = not (tools_ok and drafts > 0)
	var empty := has and model.is_empty() and model.reference == ""
	_steps["reference"].get_parent().visible = empty
	_steps["reference"].disabled = not tools_ok
	_steps["reload"].disabled = not has
	if not has or model.is_empty():
		_summary.text = ""
		return
	var across: int = model.sessions.reduce(func(sum: int, s: MapDatabaseModel.Session) -> int: return sum + s.loops, 0) / 2
	_summary.text = tr("%d loops (%d across drives) · GNSS offset %.2f, %.2f, %.2f m") % [
		model.loops.size(), across, model.gnss_bias.x, model.gnss_bias.y, model.gnss_bias.z]


## The map's state: its finalized part, its drafts, its base map.
func _fill_state() -> void:
	for child in _state.get_children():
		child.queue_free()
	if model == null:
		_state.add_child(Style.note(tr("Open a map (top right), or an empty directory to start one.")))
		return
	if model.is_empty() and model.reference == "":
		_state.add_child(Style.note(tr("No drive yet. Add the first drive (① below), or start from an existing map.")))
		return
	if model.reference != "":
		_state_row(Style.BASE_MAP, tr("Base map: %s") % model.reference.get_file(),
			tr("An existing map: the drives are aligned to it, and only what lies beyond it is written."))
	var finalized := model.sessions.filter(func(s: MapDatabaseModel.Session) -> bool: return s.frozen)
	var drafts := _drafts()
	_state_row(Style.FINALIZED, tr("Finalized: %d drives · %.1f km") % [finalized.size(), _length(finalized)],
		tr("Fixed. The drives added later are joined to it."))
	_state_row(Style.DRAFT, tr("Draft: %d drives · %.1f km") % [drafts.size(), _length(drafts)],
		tr("Added since: their positions can still be adjusted. ③ finalizes them."))


func _state_row(color: Color, text: String, note_text: String) -> void:
	var row := HBoxContainer.new()
	var dot := Label.new()
	dot.text = "●"
	dot.add_theme_color_override("font_color", color)
	row.add_child(dot)
	var label := Label.new()
	label.text = text
	row.add_child(label)
	_state.add_child(row)
	var note := Style.note(note_text)
	var indent := MarginContainer.new()
	indent.add_theme_constant_override("margin_left", 20)
	indent.add_child(note)
	_state.add_child(indent)


static func _length(sessions: Array) -> float:
	return sessions.reduce(func(sum: float, s: MapDatabaseModel.Session) -> float: return sum + s.length, 0.0) / 1000.0


func _fill_drives() -> void:
	_drives.clear()
	var root := _drives.create_item()
	if model == null:
		return
	for s in model.sessions:
		var item := _drives.create_item(root)
		item.set_text(0, s.name)
		item.set_custom_color(0, MapViewer.PALETTE[s.index % MapViewer.PALETTE.size()])
		item.set_text(1, tr("Finalized") if s.frozen else tr("Draft"))
		item.set_custom_color(1, Style.FINALIZED if s.frozen else Style.DRAFT)
		item.set_text(2, "%.1f" % (s.length / 1000.0))
		item.set_text(3, str(s.loops))
		item.set_text(4, "%.2f" % s.horizontal_median if s.horizontal_median >= 0.0 else "–")
		item.set_text(5, "%.2f" % s.vertical_median if s.vertical_median >= 0.0 else "–")
		if s.horizontal_median >= 0.0:
			item.set_custom_color(4, MapViewer.error_color(s.horizontal_median))
		for column in range(2, 6):
			item.set_text_alignment(column, HORIZONTAL_ALIGNMENT_RIGHT)
		item.set_metadata(0, s.index)
		if s.index == _selected:
			item.select(0)
	var titles := [tr("Drive"), tr("State"), "km", tr("Loops"), tr("Err h"), tr("Err v")]
	var tips := ["", "", tr("length"), tr("loops to the other drives"),
		tr("horizontal error against the bag's localization (median, m)"), tr("vertical (median, m)")]
	for c in titles.size():
		_drives.set_column_title(c, titles[c])
		_drives.set_column_title_tooltip_text(c, tips[c])


func _show_details() -> void:
	if model == null or _selected < 0 or _selected >= model.sessions.size():
		_details.text = "[color=#8a93a6]%s[/color]" % tr("Click a drive in the list or its path in the view.")
		return
	var s := model.sessions[_selected]
	var duration := (s.end_stamp - s.start_stamp) * 1e-9
	var start := Time.get_datetime_string_from_unix_time(int(s.start_stamp / 1_000_000_000) + 9 * 3600, true)
	var state := "[color=#%s]%s[/color]" % [
		(Style.FINALIZED if s.frozen else Style.DRAFT).to_html(false), tr("Finalized") if s.frozen else tr("Draft")]
	var lines := PackedStringArray([
		"[b]%s[/b]  %s" % [s.name, state],
		tr("%s (JST) · %.1f min · %.2f km · %d submaps") % [start, duration / 60.0, s.length / 1000.0, s.submap_num],
		tr("GNSS: %d fixes (heights: %s) · loops to the other drives: %d") % [s.gnss_num, s.gnss_height, s.loops],
	])
	if s.horizontal_median >= 0.0:
		lines.append(tr("Against the bag's localization: horizontal %.2f m, vertical %.2f m (medians)") % [
			s.horizontal_median, s.vertical_median])
	_details.text = "\n".join(lines)


func _update_legend() -> void:
	match _viewer.path_colors:
		MapViewer.PathColors.STATE:
			_legend.text = tr("blue: finalized · orange: draft")
		MapViewer.PathColors.ERROR:
			_legend.text = tr("green: 0 · yellow: 0.25 m · red: 0.5 m or more")
		_:
			_legend.text = tr("each drive in its colour of the list")


# --- the steps ------------------------------------------------------------------------------

## A job of autoware_map_database on the database, then the view's points, then a reload.
func _run_database(title: String, arguments: Array) -> void:
	var command := "%s %s %s" % [settings.tool("autoware_map_database"), Settings.quote(model.directory), " ".join(arguments)]
	runner.run(title, settings.shell(command), _log_path(title))
	_queue_preview()


## The view's points written again (autoware_map_database preview), then a reload.
func _queue_preview() -> void:
	var command := "%s %s preview voxel=%s" % [
		settings.tool("autoware_map_database"), Settings.quote(model.directory), settings.get_value("preview_voxel")]
	runner.run(tr("Update the view"), settings.shell(command), _log_path("preview"), func(_job: JobRunner.Job) -> void: reload())


func _log_path(title: String) -> String:
	var stamp := Time.get_datetime_string_from_system().replace(":", "").replace("-", "")
	return model.directory.path_join("logs").path_join("%s_%s.log" % [stamp, title.validate_filename().replace(" ", "_")])


func _add_drive(name: String, steps: Array) -> void:
	for step in steps:
		runner.run(step["title"], settings.shell(step["command"], step["with_autoware"]), _log_path(step["log"]),
			func(_job: JobRunner.Job) -> void: reload())
	_queue_preview()
	_status_text(tr("Adding %s: %d steps queued (see the jobs below).") % [name, steps.size()])


func _finalize(update: bool) -> void:
	if update:
		_run_database(tr("Finalize the drafts (and update)"), ["freeze", "update=true"])
	else:
		_run_database(tr("Finalize the drafts"), ["freeze"])


func _ask(text: String, action: Callable) -> void:
	_confirm.dialog_text = text
	_confirm.dialog_autowrap = true
	_confirm.min_size = Vector2i(560, 0)
	for connection in _confirm.confirmed.get_connections():
		_confirm.confirmed.disconnect(connection["callable"])
	_confirm.confirmed.connect(action, CONNECT_ONE_SHOT)
	_confirm.reset_size()
	_confirm.popup_centered()


func _action(id: String) -> void:
	match id:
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
			_ask(tr("Adjust all the drafts again, together (their loops and GNSS as one), and write the map again? The finalized part does not move."),
				func() -> void: _run_database(tr("Re-adjust the drafts"), ["optimize", "backend=" + str(settings.get_value("backend"))]))
		"finalize":
			_finalize_dialog.open(model)
		"reference":
			_reference_dialog.popup_centered_ratio(0.6)


func _set_reference(path: String) -> void:
	if not FileAccess.file_exists(path + "/pointcloud_map_metadata.yaml"):
		_show_alert(tr("%s has no pointcloud_map_metadata.yaml: choose the directory of an Autoware map's tiles.") % path)
		return
	_run_database(tr("Start from an existing map"), ["reference", Settings.quote(path)])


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
		JobRunner.Status.QUEUED: Color(0.6, 0.62, 0.68), JobRunner.Status.RUNNING: Style.ACCENT,
		JobRunner.Status.DONE: Style.GOOD, JobRunner.Status.FAILED: Style.BAD,
		JobRunner.Status.CANCELLED: Style.WARNING}[job.status]
	_jobs.set_item_custom_fg_color(index, color)
	if job.status == JobRunner.Status.RUNNING and (_shown_job == null or _shown_job.status != JobRunner.Status.RUNNING):
		_show_job(job)
	elif job == _shown_job:
		_update_job_view()
	if job.status == JobRunner.Status.FAILED:
		_status_text(tr("%s failed (exit %d): see its output.") % [job.title, job.exit_code], true)
		_show_job(job)
	elif job.status == JobRunner.Status.DONE:
		_status_text(tr("%s: done in %s.") % [job.title, _duration(job.seconds())])


func _job_line(job: JobRunner.Job, line: String) -> void:
	if job == _shown_job:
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
	var cancellable := running or job.status == JobRunner.Status.QUEUED
	_cancel.disabled = not cancellable
	_cancel.text = tr("Stop") if cancellable else tr("Finished")
	if job.fraction >= 0.0:
		_progress.indeterminate = false
		_progress.value = job.fraction * 100.0
	else:
		_progress.indeterminate = running
		_progress.value = 100.0 if job.status == JobRunner.Status.DONE else 0.0
	var eta := ""
	if running and job.fraction > 0.02:
		eta = tr(" · about %s left in this stage") % _duration(job.seconds() * (1.0 - job.fraction) / job.fraction)
	_stage.text = "%s%s — %s%s" % [job.title, " · " + job.stage if job.stage != "" else "", _duration(job.seconds()), eta]


func _duration(seconds: float) -> String:
	if seconds < 60.0:
		return tr("%d s") % int(seconds)
	if seconds < 3600.0:
		return tr("%d min %02d s") % [int(seconds / 60.0), int(seconds) % 60]
	return tr("%d h %02d min") % [int(seconds / 3600.0), int(seconds / 60.0) % 60]


# --- the layout -----------------------------------------------------------------------------

func _build() -> void:
	set_anchors_preset(Control.PRESET_FULL_RECT)
	var background := ColorRect.new()
	background.color = Style.BACKGROUND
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
	root.add_child(split)
	split.add_child(_side_panel())
	var right := VSplitContainer.new()
	right.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	right.split_offset = 560
	split.add_child(right)
	right.add_child(_view_panel())
	right.add_child(_job_panel())
	root.add_child(_status_bar())


func _top_bar() -> Control:
	var bar := PanelContainer.new()
	bar.add_theme_stylebox_override("panel", Style.box(Style.PANEL, 0, Vector4(14, 8, 14, 8)))
	var row := HBoxContainer.new()
	row.add_theme_constant_override("separation", 10)
	bar.add_child(row)
	var title := Label.new()
	title.text = "amcl_3d mapping"
	title.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	title.add_theme_font_size_override("font_size", 18)
	title.add_theme_color_override("font_color", Style.ACCENT)
	row.add_child(title)
	row.add_child(VSeparator.new())
	_database_label.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_database_label.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	_database_label.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	_database_label.add_theme_color_override("font_color", Color(0.75, 0.78, 0.85))
	row.add_child(_database_label)
	for b in [["open", "Open a map…", "A map's directory, or an empty one to start a new map"],
			["reload", "Reload", "Read the map's files again"],
			["settings", "Settings", "Where amcl_3d and Autoware are, the vehicle, the language"]]:
		var button := Button.new()
		button.text = b[1]
		button.tooltip_text = b[2]
		button.pressed.connect(_action.bind(b[0]))
		_steps[b[0]] = button
		row.add_child(button)
	return bar


## What the settings miss, with a button to them; hidden when nothing is missing.
func _setup_bar() -> Control:
	_setup.add_theme_stylebox_override("panel", Style.box(Color("#5c3d0a"), 0, Vector4(14, 6, 14, 6)))
	var row := HBoxContainer.new()
	_setup.add_child(row)
	_setup_label.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_setup_label.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	row.add_child(_setup_label)
	var open := Button.new()
	open.text = "Open Settings"
	open.pressed.connect(_action.bind("settings"))
	row.add_child(open)
	return _setup


func _side_panel() -> Control:
	var panel := PanelContainer.new()
	panel.custom_minimum_size = Vector2(480, 0)
	panel.add_theme_stylebox_override("panel", Style.box(Style.PANEL, 0, Vector4(14, 12, 14, 12)))
	var box := VBoxContainer.new()
	box.add_theme_constant_override("separation", 8)
	panel.add_child(box)

	box.add_child(Style.heading("MAP"))
	_state.add_theme_constant_override("separation", 2)
	box.add_child(_state)

	box.add_child(Style.heading("DRIVES"))
	_drives.columns = 6
	_drives.hide_root = true
	_drives.column_titles_visible = true
	_drives.select_mode = Tree.SELECT_ROW
	_drives.size_flags_vertical = Control.SIZE_EXPAND_FILL
	_drives.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	for c in 6:
		_drives.set_column_expand(c, c == 0)
		_drives.set_column_custom_minimum_width(c, [130, 64, 44, 50, 48, 48][c])
	_drives.item_selected.connect(func() -> void: _select(_drives.get_selected().get_metadata(0)))
	_drives.item_activated.connect(func() -> void: _viewer.frame_session(_selected))
	box.add_child(_drives)
	_summary.add_theme_font_size_override("font_size", 12)
	_summary.add_theme_color_override("font_color", Style.MUTED)
	_summary.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	box.add_child(_summary)
	_details.bbcode_enabled = true
	_details.fit_content = true
	_details.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	_details.custom_minimum_size = Vector2(0, 76)
	_details.add_theme_stylebox_override("normal", Style.box(Style.PANEL_LIGHT, 8, Vector4(10, 8, 10, 8)))
	box.add_child(_details)

	box.add_child(Style.heading("STEPS"))
	_step(box, "add", "① Add a drive…", "From a rosbag: its points are aligned to the map and joined to it, as a draft.", true)
	_step(box, "optimize", "② Re-adjust the drafts together (optional)",
		"After adding several drives: all the drafts are adjusted again as one. The finalized part does not move.")
	_step(box, "finalize", "③ Finalize the drafts…",
		"Fixes them where they are: they become the base for the drives added later.")
	_step(box, "reference", "Start from an existing map… (optional)",
		"Before the first drive: an Autoware map to extend. The drives are aligned to it.")
	return panel


## A step: its button and, under it, what it does.
func _step(box: VBoxContainer, id: String, text: String, note_text: String, primary := false) -> void:
	var step := VBoxContainer.new()
	step.add_theme_constant_override("separation", 2)
	var button := Button.new()
	button.text = text
	button.alignment = HORIZONTAL_ALIGNMENT_LEFT
	if primary:
		button.theme_type_variation = "PrimaryButton"
	button.pressed.connect(_action.bind(id))
	step.add_child(button)
	var note := Style.note(note_text)
	var indent := MarginContainer.new()
	indent.add_theme_constant_override("margin_left", 10)
	indent.add_child(note)
	step.add_child(indent)
	box.add_child(step)
	_steps[id] = button


func _view_panel() -> Control:
	var holder := Control.new()
	holder.size_flags_vertical = Control.SIZE_EXPAND_FILL
	holder.custom_minimum_size = Vector2(0, 300)
	_viewer.set_anchors_preset(Control.PRESET_FULL_RECT)
	_viewer.session_picked.connect(_select)
	holder.add_child(_viewer)

	var overlay := PanelContainer.new()
	overlay.position = Vector2(12, 12)
	overlay.add_theme_stylebox_override("panel", Style.box(Color(0.1, 0.11, 0.14, 0.88), 8, Vector4(12, 8, 12, 10)))
	var box := VBoxContainer.new()
	box.add_theme_constant_override("separation", 2)
	overlay.add_child(box)
	box.add_child(Style.heading("VIEW (display only)"))
	var view_row := HBoxContainer.new()
	for b in [["Top view", "From above, north up", _viewer.top_view], ["Fit all", "Everything in view", _viewer.frame_everything]]:
		var button := Button.new()
		button.text = b[0]
		button.tooltip_text = b[1]
		button.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		button.pressed.connect(b[2])
		view_row.add_child(button)
	box.add_child(view_row)
	var colour_row := HBoxContainer.new()
	var colour_label := Label.new()
	colour_label.text = "Path colour"
	colour_row.add_child(colour_label)
	var colours := OptionButton.new()
	for item in ["State", "Drive", "Error"]:
		colours.add_item(item)
	colours.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	colours.item_selected.connect(func(i: int) -> void:
		_viewer.set_path_colors([MapViewer.PathColors.STATE, MapViewer.PathColors.DRIVE, MapViewer.PathColors.ERROR][i])
		_update_legend())
	colour_row.add_child(colours)
	box.add_child(colour_row)
	_legend.add_theme_font_size_override("font_size", 12)
	_legend.add_theme_color_override("font_color", Style.MUTED)
	_legend.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	box.add_child(_legend)
	var layers := [
		["paths", "Drive paths"], ["map", "Map points"], ["reference", "Base map points"],
		["loops", "Loops (yellow: across drives)"], ["removed", "Removed (moving objects)"],
		["frozen", "Finalized area"], ["reference_tiles", "Base map area"],
	]
	for layer in layers:
		var check := CheckBox.new()
		check.theme_type_variation = "FlatCheckBox"
		check.text = layer[1]
		check.button_pressed = _viewer.layers[layer[0]]
		check.toggled.connect(func(on: bool) -> void: _viewer.set_layer(layer[0], on))
		box.add_child(check)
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
	slider.size_flags_vertical = Control.SIZE_SHRINK_CENTER
	slider.value_changed.connect(func(v: float) -> void: _viewer.point_size = v)
	size_row.add_child(slider)
	box.add_child(size_row)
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
	panel.add_theme_stylebox_override("panel", Style.box(Style.PANEL, 0, Vector4(12, 10, 12, 10)))
	var row := HSplitContainer.new()
	panel.add_child(row)
	var left := VBoxContainer.new()
	left.custom_minimum_size = Vector2(340, 0)
	left.add_child(Style.heading("JOBS (what the steps run)"))
	_jobs.size_flags_vertical = Control.SIZE_EXPAND_FILL
	_jobs.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	_jobs.item_selected.connect(func(i: int) -> void: _show_job(runner.jobs[i]))
	left.add_child(_jobs)
	row.add_child(left)
	var right := VBoxContainer.new()
	right.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	var head := HBoxContainer.new()
	_stage.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_stage.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	_stage.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	_stage.text = tr("No job yet")
	head.add_child(_stage)
	_cancel.text = "Stop"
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
	_log.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	_log.add_theme_stylebox_override("normal", Style.box(Color(0.07, 0.08, 0.10), 6, Vector4(8, 6, 8, 6)))
	_log.size_flags_vertical = Control.SIZE_EXPAND_FILL
	_log.add_theme_font_override("normal_font", Style.mono_font())
	_log.add_theme_font_size_override("normal_font_size", 12)
	right.add_child(_log)
	row.add_child(right)
	return panel


func _status_bar() -> Control:
	var bar := PanelContainer.new()
	bar.add_theme_stylebox_override("panel", Style.box(Color(0.06, 0.07, 0.09), 0, Vector4(12, 4, 12, 4)))
	_status.add_theme_font_size_override("font_size", 12)
	_status.add_theme_color_override("font_color", Color(0.6, 0.64, 0.72))
	_status.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	bar.add_child(_status)
	return bar


func _select(index: int) -> void:
	_selected = index
	_viewer.select_session(index)
	_show_details()
	if index < 0:
		_drives.deselect_all()
		return
	for item in _drives.get_root().get_children():
		if item.get_metadata(0) == index:
			item.select(0)
			_drives.scroll_to_item(item)


func _status_text(text: String, error := false) -> void:
	_status.text = text
	_status.add_theme_color_override("font_color", Style.BAD if error else Color(0.6, 0.64, 0.72))


func _show_alert(text: String) -> void:
	_alert.dialog_text = text
	_alert.popup_centered()
