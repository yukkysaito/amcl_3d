## The mapping tool's window. Left: the map's state (its finalized part and its drafts), its
## drives and the steps (add drives, re-adjust the drafts, finalize them). Right: the view, which
## only shows, and under it the jobs that the steps run.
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
var _remove := Button.new()
var _steps := {}  ## id -> StepCard or Button
var _jobs := ItemList.new()
var _log := RichTextLabel.new()
var _jobs_body := HSplitContainer.new()
var _jobs_toggle := Button.new()
var _job_dot := Label.new()
var _progress := ProgressBar.new()
var _stage := Label.new()
var _cancel := Button.new()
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
var _quitting := false


func _ready() -> void:
	I18n.apply(str(settings.get_value("language")))
	theme = Style.make_theme()
	get_tree().auto_accept_quit = false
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
	_add_dialog.requested.connect(_add_drives)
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
	if _quitting and not runner.busy():
		get_tree().quit()


func _notification(what: int) -> void:
	if what == NOTIFICATION_TRANSLATION_CHANGED and not _steps.is_empty():  # built
		_refresh_ui()
	elif what == NOTIFICATION_WM_CLOSE_REQUEST:
		_close()


## Closing while jobs run stops them first (they would be cut off without their output).
func _close() -> void:
	if not runner.busy():
		get_tree().quit()
		return
	_ask(tr("Jobs are running or queued. Stop them and close? A drive stopped is resumed by adding it again."),
		func() -> void:
			_quitting = true
			runner.stop_all()
			_stage.text = tr("Stopping the jobs before closing…"))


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
	_steps["reference"].visible = has and model.is_empty() and model.reference == ""
	_steps["reference"].disabled = not tools_ok
	_steps["reload"].disabled = not has
	if not has or model.is_empty():
		_summary.text = ""
		return
	var across: int = model.sessions.reduce(func(sum: int, s: MapDatabaseModel.Session) -> int: return sum + s.loops, 0) / 2
	_summary.text = tr("%d loops (%d across drives) · GNSS offset %.2f, %.2f, %.2f m") % [
		model.loops.size(), across, model.gnss_bias.x, model.gnss_bias.y, model.gnss_bias.z]


## The map's state: its finalized part and its drafts (a tile each), its base map, where it is.
func _fill_state() -> void:
	for child in _state.get_children():
		child.queue_free()
	if model == null:
		_state.add_child(_empty_card(tr("Open a map (top right), or an empty directory to start one.")))
		return
	if model.is_empty() and model.reference == "":
		_state.add_child(_empty_card(tr("No drive yet. Add the first drives (1 below), or start from an existing map.")))
		return
	var finalized := model.sessions.filter(func(s: MapDatabaseModel.Session) -> bool: return s.frozen)
	var drafts := _drafts()
	var tiles := HBoxContainer.new()
	tiles.add_theme_constant_override("separation", 10)
	tiles.add_child(_stat_tile(Style.FINALIZED, tr("Finalized"), _length(finalized), finalized.size(),
		tr("Fixed. The drives added later are joined to it.")))
	tiles.add_child(_stat_tile(Style.DRAFT, tr("Draft"), _length(drafts), drafts.size(),
		tr("Added since: still adjusted as drives are added. 3 finalizes them.")))
	_state.add_child(tiles)
	if model.reference != "":
		var base := HBoxContainer.new()
		base.add_child(_dot(Style.BASE_MAP))
		base.add_child(Style.label(tr("Base map: %s") % model.reference.get_file(), 13, Style.TEXT_DIM))
		base.tooltip_text = tr("An existing map: the drives are aligned to it, and only what lies beyond it is written.")
		_state.add_child(base)
	if model.map_written:
		var output := HBoxContainer.new()
		output.add_theme_constant_override("separation", 8)
		output.add_child(Style.label(tr("Map for Autoware"), 12, Style.MUTED))
		var path := Style.label(model.map_directory(), 12, Style.TEXT_DIM)
		path.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		path.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
		path.tooltip_text = tr("pointcloud_map: its metadata and its .pcd tiles, for Autoware's map_path")
		path.mouse_filter = Control.MOUSE_FILTER_PASS
		path.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
		output.add_child(path)
		var open := Button.new()
		open.theme_type_variation = "GhostButton"
		open.text = tr("Open folder")
		open.icon = Icons.get_icon("open", Style.TEXT_DIM, 16)
		open.pressed.connect(func() -> void: OS.shell_open(model.map_directory()))
		output.add_child(open)
		_state.add_child(output)


func _stat_tile(color: Color, title: String, km: float, drives: int, note_text: String) -> Control:
	var tile := PanelContainer.new()
	tile.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	var style := Style.card(Style.CARD, Vector4(14, 10, 14, 10))
	style.border_color = Color(color, 0.35)
	style.border_width_top = 3
	tile.add_theme_stylebox_override("panel", style)
	var box := VBoxContainer.new()
	box.add_theme_constant_override("separation", 0)
	tile.add_child(box)
	var head := HBoxContainer.new()
	head.add_child(_dot(color))
	head.add_child(Style.label(title, 12, color, 600))
	box.add_child(head)
	var figures := HBoxContainer.new()
	figures.add_theme_constant_override("separation", 6)
	var big := Style.label("%.1f" % km, 26, Style.TEXT, 700)
	big.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	figures.add_child(big)
	var unit := Style.label(tr("km · %d drives") % drives, 13, Style.MUTED)
	unit.size_flags_vertical = Control.SIZE_SHRINK_END
	unit.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	figures.add_child(unit)
	box.add_child(figures)
	var note := Style.note(note_text)
	note.custom_minimum_size = Vector2(180, 0)
	box.add_child(note)
	return tile


func _empty_card(text: String) -> Control:
	var card := PanelContainer.new()
	card.add_theme_stylebox_override("panel", Style.card(Style.CARD, Vector4(14, 14, 14, 14)))
	var label := Style.note(text)
	label.add_theme_font_size_override("font_size", 13)
	label.add_theme_color_override("font_color", Style.TEXT_DIM)
	card.add_child(label)
	return card


static func _dot(color: Color) -> Label:
	var dot := Label.new()
	dot.text = "●"
	dot.add_theme_font_size_override("font_size", 11)
	dot.add_theme_color_override("font_color", color)
	dot.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	return dot


static func _length(sessions: Array) -> float:
	return sessions.reduce(func(sum: float, s: MapDatabaseModel.Session) -> float: return sum + s.length, 0.0) / 1000.0


func _fill_drives() -> void:
	_drives.clear()
	var root := _drives.create_item()
	var titles := [tr("Drive"), tr("State"), "km", tr("Loops"), tr("Err h"), tr("Err v")]
	var tips := ["", "", tr("length"), tr("loops to the other drives"),
		tr("horizontal error against the bag's localization (median, m)"), tr("vertical (median, m)")]
	for c in titles.size():
		_drives.set_column_title(c, titles[c])
		_drives.set_column_title_tooltip_text(c, tips[c])
		_drives.set_column_title_alignment(c, HORIZONTAL_ALIGNMENT_LEFT if c < 2 else HORIZONTAL_ALIGNMENT_RIGHT)
	if model == null:
		return
	for s in model.sessions:
		var item := _drives.create_item(root)
		item.set_text(0, "●  " + s.name)
		item.set_custom_color(0, MapViewer.PALETTE[s.index % MapViewer.PALETTE.size()])
		item.set_text(1, tr("Finalized") if s.frozen else tr("Draft"))
		item.set_custom_color(1, Style.FINALIZED if s.frozen else Style.DRAFT)
		item.set_text(2, "%.1f" % (s.length / 1000.0))
		item.set_text(3, str(s.loops))
		item.set_text(4, "%.2f" % s.horizontal_median if s.horizontal_median >= 0.0 else "–")
		item.set_text(5, "%.2f" % s.vertical_median if s.vertical_median >= 0.0 else "–")
		for column in [4, 5]:
			var error := s.horizontal_median if column == 4 else s.vertical_median
			if error >= 0.0:
				item.set_custom_color(column, MapViewer.error_color(error))
		for column in range(2, 6):
			item.set_text_alignment(column, HORIZONTAL_ALIGNMENT_RIGHT)
		item.set_metadata(0, s.index)
		if s.index == _selected:
			item.select(0)


func _show_details() -> void:
	var selected := model != null and _selected >= 0 and _selected < model.sessions.size()
	_remove.visible = selected and not model.sessions[_selected].frozen and settings.missing("tools") == ""
	if not selected:
		_details.text = "[color=#%s]%s[/color]" % [Style.MUTED.to_html(false), tr("Click a drive in the list or its path in the view.")]
		return
	var s := model.sessions[_selected]
	var duration := (s.end_stamp - s.start_stamp) * 1e-9
	var state := "[color=#%s]● %s[/color]" % [
		(Style.FINALIZED if s.frozen else Style.DRAFT).to_html(false), tr("Finalized") if s.frozen else tr("Draft")]
	var lines := PackedStringArray([
		"[b]%s[/b]   %s" % [s.name, state],
		tr("%s · %.1f min · %.2f km · %d submaps") % [
			MapDatabaseModel.local_time(s.start_stamp * 1e-9), duration / 60.0, s.length / 1000.0, s.submap_num],
		tr("GNSS: %d fixes (heights: %s) · loops to the other drives: %d") % [s.gnss_num, s.gnss_height, s.loops],
	])
	if s.horizontal_median >= 0.0:
		var suspect := maxf(s.horizontal_median, s.vertical_median) > Style.SUSPECT_ERROR
		var text := tr("Against the bag's localization: horizontal %.2f m, vertical %.2f m (medians)") % [
			s.horizontal_median, s.vertical_median]
		lines.append("[color=#%s]%s[/color]" % [Style.BAD.to_html(false), text] if suspect else text)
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


## A tool's stage (its "progress" lines, in English) in the interface's language.
func _stage_name(stage: String) -> String:
	var playing := RegEx.create_from_string("^playing the bag through Autoware \\(([0-9.]+) min, real time\\)$").search(stage)
	if playing:
		return tr("playing the bag through Autoware (%s min, real time)") % playing.get_string(1)
	return tr(stage)


func _log_path(title: String) -> String:
	var stamp := Time.get_datetime_string_from_system().replace(":", "").replace("-", "")
	return model.directory.path_join("logs").path_join("%s_%s.log" % [stamp, title.validate_filename().replace(" ", "_")])


## Each drive's jobs as a group: a drive that fails stops its own steps, not the next drives'.
func _add_drives(drives: Array) -> void:
	var steps := 0
	for drive in drives:
		for step in drive["steps"]:
			runner.run(step["title"], settings.shell(step["command"], step["with_autoware"]),
				_log_path(drive["name"] + "_" + step["log"]), func(_job: JobRunner.Job) -> void: reload(), drive["name"])
			steps += 1
	_queue_preview()
	_status_text(tr("%d drives: %d steps queued.") % [drives.size(), steps])


func _finalize(update: bool) -> void:
	if update:
		_run_database(tr("Finalize the drafts (and update)"), ["freeze", "update=true"])
	else:
		_run_database(tr("Finalize the drafts"), ["freeze"])


## Removes the selected draft (autoware_map_database remove): the other drafts re-adjusted, the map
## rewritten.
func _ask_remove() -> void:
	var s := model.sessions[_selected]
	_ask(tr("Remove %s from the map?\n\nIts submaps, its loops and what it saw through are taken out, the other drafts are adjusted again without it, and the map's tiles are rewritten. Its files (%s) are kept: it can be added again.") % [
		s.name, s.submap_directory.get_base_dir()], func() -> void:
			_selected = -1
			_run_database(tr("Remove %s") % s.name, ["remove", Settings.quote(s.name)]))


func _ask(text: String, action: Callable) -> void:
	_confirm.title = "Confirm"
	_confirm.dialog_text = text
	_confirm.dialog_autowrap = true
	_confirm.min_size = Vector2i(560, 0)
	for connection in _confirm.confirmed.get_connections():
		_confirm.confirmed.disconnect(connection["callable"])
	_confirm.confirmed.connect(action, CONNECT_ONE_SHOT)
	_confirm.get_ok_button().theme_type_variation = "PrimaryButton"
	_confirm.reset_size()
	_confirm.popup_centered()
	# the wrapped text's height is known once shown at its width
	await get_tree().process_frame
	_confirm.reset_size()
	_confirm.move_to_center()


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

const _STATUS_COLORS := {
	JobRunner.Status.QUEUED: Color(0.55, 0.58, 0.65), JobRunner.Status.RUNNING: Style.ACCENT,
	JobRunner.Status.DONE: Style.GOOD, JobRunner.Status.FAILED: Style.BAD,
	JobRunner.Status.CANCELLED: Style.WARNING}


func _job_changed(job: JobRunner.Job) -> void:
	var index := runner.jobs.find(job)
	while _jobs.item_count <= index:
		_jobs.add_item("")
	var icon: String = {
		JobRunner.Status.QUEUED: "○", JobRunner.Status.RUNNING: "▶", JobRunner.Status.DONE: "✓",
		JobRunner.Status.FAILED: "✗", JobRunner.Status.CANCELLED: "■"}[job.status]
	var time := " · %s" % _duration(job.seconds()) if job.started > 0.0 else ""
	_jobs.set_item_text(index, "%s  %s%s" % [icon, job.title, time])
	_jobs.set_item_custom_fg_color(index, _STATUS_COLORS[job.status])
	if job.status == JobRunner.Status.RUNNING and (_shown_job == null or _shown_job.status != JobRunner.Status.RUNNING):
		_show_job(job)
	elif job == _shown_job:
		_update_job_view()
	if job.status == JobRunner.Status.FAILED:
		_show_job(job)
		_status_text(tr("%s failed (exit %d): see its output.") % [job.title, job.exit_code], true)
		_show_jobs(true)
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
	_cancel.visible = running or job.status == JobRunner.Status.QUEUED
	_job_dot.add_theme_color_override("font_color", _STATUS_COLORS[job.status])
	if job.fraction >= 0.0:
		_progress.indeterminate = false
		_progress.value = job.fraction * 100.0
	else:
		_progress.indeterminate = running
		_progress.value = 100.0 if job.status == JobRunner.Status.DONE else 0.0
	_progress.visible = running
	if not running or _quitting:
		return
	var eta := ""
	if job.fraction > 0.02:
		eta = tr(" · about %s left in this stage") % _duration(job.seconds() * (1.0 - job.fraction) / job.fraction)
	var queued := runner.jobs.filter(func(j: JobRunner.Job) -> bool: return j.status == JobRunner.Status.QUEUED).size()
	var more := tr(" · %d more queued") % queued if queued > 0 else ""
	_stage.add_theme_color_override("font_color", Style.TEXT)
	var stage := _stage_name(job.stage)
	_stage.text = "%s%s — %s%s%s" % [job.title, " · " + stage if stage != "" else "", _duration(job.seconds()), eta, more]


func _show_jobs(on: bool) -> void:
	_jobs_body.visible = on
	_jobs_toggle.icon = Icons.get_icon("chevron_down" if on else "chevron_up", Style.TEXT_DIM, 16)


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
	var right := VBoxContainer.new()
	right.add_theme_constant_override("separation", 0)
	right.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	split.add_child(right)
	right.add_child(_view_panel())
	right.add_child(_job_panel())


func _top_bar() -> Control:
	var bar := PanelContainer.new()
	var style := Style.box(Style.PANEL, 0, Vector4(16, 8, 12, 8))
	style.border_color = Style.BORDER
	style.border_width_bottom = 1
	bar.add_theme_stylebox_override("panel", style)
	var row := HBoxContainer.new()
	row.add_theme_constant_override("separation", 10)
	bar.add_child(row)
	var logo := TextureRect.new()
	logo.texture = Icons.get_icon("logo", Style.ACCENT, 22)
	logo.stretch_mode = TextureRect.STRETCH_KEEP_CENTERED
	row.add_child(logo)
	var title := Style.label("amcl_3d mapping", 16, Style.TEXT, 700)
	title.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	row.add_child(title)
	var pill := PanelContainer.new()
	pill.add_theme_stylebox_override("panel", Style.box(Style.FIELD, 14, Vector4(12, 4, 12, 4), Style.BORDER))
	var pill_row := HBoxContainer.new()
	pill_row.add_theme_constant_override("separation", 8)
	var folder := TextureRect.new()
	folder.texture = Icons.get_icon("folder", Style.MUTED, 16)
	folder.stretch_mode = TextureRect.STRETCH_KEEP_CENTERED
	pill_row.add_child(folder)
	_database_label.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_database_label.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	_database_label.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	_database_label.add_theme_color_override("font_color", Style.TEXT_DIM)
	_database_label.add_theme_font_size_override("font_size", 13)
	pill_row.add_child(_database_label)
	pill.add_child(pill_row)
	var margin := MarginContainer.new()
	margin.add_theme_constant_override("margin_left", 16)
	margin.add_theme_constant_override("margin_right", 16)
	margin.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	margin.add_child(pill)
	row.add_child(margin)
	for b in [["open", "Open a map…", "A map's directory, or an empty one to start a new map", "folder"],
			["reload", "Reload", "Read the map's files again", "refresh"],
			["settings", "Settings", "Where amcl_3d and Autoware are, the vehicle, the language", "settings"]]:
		var button := Button.new()
		button.theme_type_variation = "GhostButton"
		button.text = b[1]
		button.tooltip_text = b[2]
		button.icon = Icons.get_icon(b[3])
		button.pressed.connect(_action.bind(b[0]))
		_steps[b[0]] = button
		row.add_child(button)
	return bar


## What the settings miss, with a button to them; hidden when nothing is missing.
func _setup_bar() -> Control:
	_setup.add_theme_stylebox_override("panel", Style.box(Color(Style.WARNING, 0.14), 0, Vector4(16, 6, 12, 6)))
	var row := HBoxContainer.new()
	row.add_theme_constant_override("separation", 10)
	_setup.add_child(row)
	var icon := TextureRect.new()
	icon.texture = Icons.get_icon("warning", Style.WARNING, 18)
	icon.stretch_mode = TextureRect.STRETCH_KEEP_CENTERED
	row.add_child(icon)
	_setup_label.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_setup_label.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	_setup_label.add_theme_color_override("font_color", Style.WARNING.lightened(0.3))
	row.add_child(_setup_label)
	var open := Button.new()
	open.text = "Open Settings"
	open.pressed.connect(_action.bind("settings"))
	row.add_child(open)
	return _setup


func _side_panel() -> Control:
	var panel := PanelContainer.new()
	panel.custom_minimum_size = Vector2(520, 0)
	panel.add_theme_stylebox_override("panel", Style.box(Style.PANEL, 0, Vector4(16, 14, 16, 14)))
	var box := VBoxContainer.new()
	box.add_theme_constant_override("separation", 10)
	panel.add_child(box)

	box.add_child(Style.heading("MAP"))
	_state.add_theme_constant_override("separation", 8)
	box.add_child(_state)

	box.add_child(_spacer(4))
	box.add_child(Style.heading("DRIVES"))
	_drives.columns = 6
	_drives.hide_root = true
	_drives.column_titles_visible = true
	_drives.select_mode = Tree.SELECT_ROW
	_drives.size_flags_vertical = Control.SIZE_EXPAND_FILL
	_drives.custom_minimum_size = Vector2(0, 120)
	_drives.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	for c in 6:
		_drives.set_column_expand(c, c == 0)
		_drives.set_column_custom_minimum_width(c, [140, 78, 44, 52, 50, 50][c])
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
	_details.custom_minimum_size = Vector2(0, 70)
	_details.add_theme_font_size_override("normal_font_size", 13)
	_details.add_theme_font_size_override("bold_font_size", 14)
	_details.add_theme_font_override("bold_font", Style.font(700))
	var details := PanelContainer.new()
	details.add_theme_stylebox_override("panel", Style.card(Style.CARD, Vector4(14, 10, 14, 10)))
	var details_box := VBoxContainer.new()
	details_box.add_child(_details)
	_remove.theme_type_variation = "GhostButton"
	_remove.text = "Remove this drive…"
	_remove.tooltip_text = "Takes the draft out of the map (e.g. a drive that went wrong); it can be added again"
	_remove.icon = Icons.get_icon("trash", Style.BAD, 16)
	_remove.add_theme_color_override("font_color", Style.BAD)
	_remove.size_flags_horizontal = Control.SIZE_SHRINK_END
	_remove.pressed.connect(_ask_remove)
	details_box.add_child(_remove)
	details.add_child(details_box)
	box.add_child(details)

	box.add_child(_spacer(4))
	box.add_child(Style.heading("STEPS"))
	_step(box, "add", "1", "Add drives…", "From rosbags (one, or a folder of them): their points are aligned to the map and joined to it, as drafts.", true)
	_step(box, "optimize", "2", "Re-adjust the drafts together (optional)",
		"After adding several drives: all the drafts are adjusted again as one. The finalized part does not move.")
	_step(box, "finalize", "3", "Finalize the drafts…",
		"Fixes them where they are: they become the base for the drives added later.")
	_step(box, "reference", "+", "Start from an existing map… (optional)",
		"Before the first drive: an Autoware map to extend. The drives are aligned to it.")
	return panel


static func _spacer(height: int) -> Control:
	var spacer := Control.new()
	spacer.custom_minimum_size = Vector2(0, height)
	return spacer


func _step(box: VBoxContainer, id: String, number: String, text: String, note_text: String, primary := false) -> void:
	var card := StepCard.new(number, text, note_text, primary)
	card.pressed.connect(_action.bind(id))
	box.add_child(card)
	_steps[id] = card


func _view_panel() -> Control:
	var holder := Control.new()
	holder.size_flags_vertical = Control.SIZE_EXPAND_FILL
	holder.custom_minimum_size = Vector2(0, 300)
	var background := TextureRect.new()
	background.texture = MapViewer.background()
	background.expand_mode = TextureRect.EXPAND_IGNORE_SIZE
	background.stretch_mode = TextureRect.STRETCH_SCALE
	background.set_anchors_preset(Control.PRESET_FULL_RECT)
	holder.add_child(background)
	_viewer.set_anchors_preset(Control.PRESET_FULL_RECT)
	_viewer.session_picked.connect(_select)
	holder.add_child(_viewer)
	holder.add_child(ViewHud.new(_viewer))

	var overlay := PanelContainer.new()
	overlay.position = Vector2(14, 14)
	overlay.add_theme_stylebox_override("panel", Style.box(Color(0.075, 0.085, 0.11, 0.86), 12, Vector4(14, 12, 14, 12), Color(1, 1, 1, 0.07)))
	var box := VBoxContainer.new()
	box.add_theme_constant_override("separation", 6)
	box.custom_minimum_size = Vector2(230, 0)
	overlay.add_child(box)
	box.add_child(Style.heading("VIEW (display only)"))
	var view_row := HBoxContainer.new()
	for b in [["Top view", "From above, north up", _viewer.top_view, "top"], ["Fit all", "Everything in view", _viewer.frame_everything, "fit"]]:
		var button := Button.new()
		button.text = b[0]
		button.tooltip_text = b[1]
		button.icon = Icons.get_icon(b[3], Style.TEXT_DIM, 16)
		button.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		button.pressed.connect(b[2])
		view_row.add_child(button)
	box.add_child(view_row)
	var colour_row := HBoxContainer.new()
	colour_row.add_child(Style.label("Path colour", 13, Style.TEXT_DIM))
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
	var layers_toggle := Button.new()
	layers_toggle.theme_type_variation = "GhostButton"
	layers_toggle.text = "Layers"
	layers_toggle.icon = Icons.get_icon("layers", Style.TEXT_DIM, 16)
	layers_toggle.alignment = HORIZONTAL_ALIGNMENT_LEFT
	box.add_child(layers_toggle)
	var layer_box := VBoxContainer.new()
	layer_box.add_theme_constant_override("separation", 0)
	layer_box.visible = false
	box.add_child(layer_box)
	layers_toggle.pressed.connect(func() -> void:
		layer_box.visible = not layer_box.visible
		overlay.reset_size())
	var layers := [
		["paths", "Drive paths"], ["map", "Map points"], ["reference", "Base map points"],
		["loops", "Loops (yellow: across drives)"], ["removed", "Removed (moving objects)"],
		["frozen", "Finalized area"], ["reference_tiles", "Base map area"], ["grid", "Grid"],
	]
	for layer in layers:
		var check := CheckBox.new()
		check.theme_type_variation = "FlatCheckBox"
		check.text = layer[1]
		check.button_pressed = _viewer.layers[layer[0]]
		check.toggled.connect(func(on: bool) -> void: _viewer.set_layer(layer[0], on))
		layer_box.add_child(check)
	var size_row := HBoxContainer.new()
	size_row.add_child(Style.label("Point size", 13, Style.TEXT_DIM))
	var slider := HSlider.new()
	slider.min_value = 1.0
	slider.max_value = 6.0
	slider.step = 0.5
	slider.value = _viewer.point_size
	slider.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	slider.size_flags_vertical = Control.SIZE_SHRINK_CENTER
	slider.value_changed.connect(func(v: float) -> void: _viewer.point_size = v)
	size_row.add_child(slider)
	box.add_child(size_row)
	holder.add_child(overlay)

	var help := Label.new()
	help.text = MapViewer.HELP
	help.add_theme_color_override("font_color", Color(1, 1, 1, 0.38))
	help.add_theme_font_size_override("font_size", 12)
	help.set_anchors_preset(Control.PRESET_BOTTOM_LEFT)
	help.position = Vector2(16, -28)
	holder.add_child(help)
	return holder


## The jobs: a bar with the running one (always), and their list and output (folded).
func _job_panel() -> Control:
	var panel := PanelContainer.new()
	var style := Style.box(Style.PANEL, 0, Vector4(14, 8, 12, 8))
	style.border_color = Style.BORDER
	style.border_width_top = 1
	panel.add_theme_stylebox_override("panel", style)
	var column := VBoxContainer.new()
	column.add_theme_constant_override("separation", 8)
	panel.add_child(column)
	var head := HBoxContainer.new()
	head.add_theme_constant_override("separation", 10)
	_job_dot.text = "●"
	_job_dot.add_theme_font_size_override("font_size", 11)
	_job_dot.add_theme_color_override("font_color", Style.MUTED)
	_job_dot.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	head.add_child(_job_dot)
	head.add_child(Style.heading("JOBS"))
	_stage.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_stage.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	_stage.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	_stage.add_theme_font_size_override("font_size", 13)
	_stage.add_theme_color_override("font_color", Style.TEXT_DIM)
	_stage.text = tr("No job yet")
	head.add_child(_stage)
	_progress.custom_minimum_size = Vector2(220, 6)
	_progress.show_percentage = false
	_progress.size_flags_vertical = Control.SIZE_SHRINK_CENTER
	_progress.visible = false
	head.add_child(_progress)
	_cancel.text = "Stop"
	_cancel.icon = Icons.get_icon("stop", Style.BAD, 16)
	_cancel.visible = false
	_cancel.pressed.connect(func() -> void:
		if _shown_job:
			runner.cancel(_shown_job))
	head.add_child(_cancel)
	_jobs_toggle.theme_type_variation = "GhostButton"
	_jobs_toggle.text = "Output"
	_jobs_toggle.tooltip_text = "The jobs and their output"
	_jobs_toggle.pressed.connect(func() -> void: _show_jobs(not _jobs_body.visible))
	head.add_child(_jobs_toggle)
	column.add_child(head)

	_jobs_body.custom_minimum_size = Vector2(0, 210)
	_jobs.custom_minimum_size = Vector2(340, 0)
	_jobs.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	_jobs.item_selected.connect(func(i: int) -> void: _show_job(runner.jobs[i]))
	_jobs_body.add_child(_jobs)
	_log.scroll_following = true
	_log.selection_enabled = true
	_log.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	_log.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_log.add_theme_stylebox_override("normal", Style.box(Color("#0a0c10"), 10, Vector4(12, 8, 12, 8), Style.BORDER))
	_log.add_theme_font_override("normal_font", Style.mono_font())
	_log.add_theme_font_size_override("normal_font_size", 12)
	_log.add_theme_color_override("default_color", Color("#c9d1d9"))
	_jobs_body.add_child(_log)
	column.add_child(_jobs_body)
	_show_jobs(false)
	return panel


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


## A message in the jobs' bar when no job runs.
func _status_text(text: String, error := false) -> void:
	if _shown_job and _shown_job.status == JobRunner.Status.RUNNING:
		return
	_stage.text = text
	_stage.add_theme_color_override("font_color", Style.BAD if error else Style.TEXT_DIM)
	_job_dot.add_theme_color_override("font_color", Style.BAD if error else Style.GOOD)


func _show_alert(text: String) -> void:
	_alert.dialog_text = text
	_alert.popup_centered()
