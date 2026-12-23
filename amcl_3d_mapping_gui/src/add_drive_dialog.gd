## Adds drives (rosbags) to the map: a bag, or the bags of a folder, each as a chain of jobs (its
## dataset, its dense scans with Autoware's sensing, its submaps, then the database's add), in the
## order of their times. The steps already done in a drive's work directory are skipped (a marker
## file each), so a drive that failed is resumed by adding it again.
class_name AddDriveDialog
extends ConfirmationDialog

## The drives to queue: [{name, steps: [{title, log, command, with_autoware}]}].
signal requested(drives: Array)

class Bag:
	var path: String
	var name: String  ## the drive's name (editable)
	var start := 0.0  ## [s] since the epoch (0: unknown)
	var duration := 0.0  ## [s]
	var in_map := false  ## the map has a drive of its name or its time
	var chosen := true

var _settings: Settings
var _model: MapDatabaseModel
var _bags: Array[Bag] = []
var _source := LineEdit.new()
var _list := Tree.new()
var _vehicle_id := LineEdit.new()
var _vehicle_model := LineEdit.new()
var _sensor_model := LineEdit.new()
var _dense := CheckBox.new()
var _gnss := CheckBox.new()
var _height := OptionButton.new()
var _bias := LineEdit.new()
var _work := LineEdit.new()
var _start := SpinBox.new()
var _duration := SpinBox.new()
var _range_note: Label
var _summary := Label.new()
var _message := Label.new()
var _file_dialog := FileDialog.new()


func _init(settings: Settings) -> void:
	_settings = settings
	title = "Add drives"
	ok_button_text = "Add"
	min_size = Vector2i(860, 0)
	var box := VBoxContainer.new()
	box.add_theme_constant_override("separation", 10)
	add_child(box)

	var intro := Style.note("A rosbag directory, or a folder of them: its bags are listed, to add in the order of their times.")
	intro.custom_minimum_size = Vector2(820, 0)
	box.add_child(intro)
	var source_row := HBoxContainer.new()
	_source.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_source.placeholder_text = "a rosbag (with its metadata.yaml) or a folder of rosbags"
	_source.text_submitted.connect(func(_t: String) -> void: _scan())
	_source.focus_exited.connect(_scan)
	source_row.add_child(_source)
	var browse := Button.new()
	browse.text = "Choose…"
	browse.icon = Icons.get_icon("folder")
	browse.pressed.connect(func() -> void:
		var last := str(_settings.get_value("last_bag_directory"))
		_file_dialog.current_dir = _source.text if _source.text != "" else last
		_file_dialog.popup_centered_ratio(0.6))
	source_row.add_child(browse)
	box.add_child(source_row)

	_list.columns = 4
	_list.hide_root = true
	_list.column_titles_visible = true
	_list.select_mode = Tree.SELECT_ROW
	_list.custom_minimum_size = Vector2(0, 190)
	_list.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	for c in 4:
		_list.set_column_expand(c, c == 1)
		_list.set_column_custom_minimum_width(c, [190, 200, 150, 70][c])
	_list.item_edited.connect(_edited)
	box.add_child(_list)

	var grid := _grid(box)
	_row(grid, "Vehicle id", _vehicle_id, "the bags' vehicle: its sensors' calibration")
	_dense.theme_type_variation = "FlatCheckBox"
	_dense.text = "Dense scans (Autoware's concatenated clouds; as long as the drives)"
	_dense.button_pressed = true
	_dense.tooltip_text = "Rebuilds the full clouds from the LiDAR packets with Autoware's sensing: the best maps, but it takes as long as the drive. Off: the bag's downsampled clouds."
	_dense.toggled.connect(func(_on: bool) -> void: _update())
	box.add_child(_dense)

	var toggle := Button.new()
	toggle.theme_type_variation = "GhostButton"
	toggle.text = "Advanced"
	toggle.icon = Icons.get_icon("chevron_down")
	toggle.alignment = HORIZONTAL_ALIGNMENT_LEFT
	toggle.size_flags_horizontal = Control.SIZE_SHRINK_BEGIN
	box.add_child(toggle)
	var advanced := VBoxContainer.new()
	advanced.visible = false
	box.add_child(advanced)
	toggle.pressed.connect(func() -> void:
		advanced.visible = not advanced.visible
		toggle.icon = Icons.get_icon("chevron_up" if advanced.visible else "chevron_down")
		reset_size())
	var advanced_grid := _grid(advanced)
	_row(advanced_grid, "Vehicle model", _vehicle_model, "")
	_row(advanced_grid, "Sensor model", _sensor_model, "")
	_height.add_item("geoid")
	_height.add_item("ellipsoidal")
	_height.tooltip_text = "geoid: GNSS heights less the geoid's (EGM2008), as a map's; ellipsoidal: as received"
	_row(advanced_grid, "GNSS height", _height, "")
	_row(advanced_grid, "GNSS offset", _bias, "x,y,z [m]: the map's frame less the GNSS's (the datum's height with ellipsoidal heights)")
	_gnss.theme_type_variation = "FlatCheckBox"
	_gnss.text = "Use the GNSS"
	_gnss.button_pressed = true
	advanced_grid.add_child(Control.new())
	advanced_grid.add_child(_gnss)
	_row(advanced_grid, "Work directory", _work, "the drives' datasets and submaps, a directory each (default: <map>/drives)")
	_work.text_changed.connect(func(_t: String) -> void: _update())
	_start.max_value = 1e6
	_start.suffix = "s"
	_row(advanced_grid, "Start", _start, "into the bag")
	_duration.max_value = 1e6
	_duration.suffix = "s"
	_row(advanced_grid, "Duration", _duration, "0: to the end")
	_range_note = Style.note("Start and duration: with one bag only.")
	_range_note.custom_minimum_size = Vector2(820, 0)
	advanced.add_child(_range_note)

	_summary.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_summary.custom_minimum_size = Vector2(820, 0)
	_summary.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	_summary.add_theme_color_override("font_color", Style.TEXT_DIM)
	box.add_child(_summary)
	_message.add_theme_color_override("font_color", Style.BAD)
	_message.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_message.custom_minimum_size = Vector2(820, 0)
	_message.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	box.add_child(_message)

	_file_dialog.access = FileDialog.ACCESS_FILESYSTEM
	_file_dialog.file_mode = FileDialog.FILE_MODE_OPEN_DIR
	_file_dialog.use_native_dialog = false
	_file_dialog.title = "A rosbag, or a folder of rosbags"
	_file_dialog.dir_selected.connect(func(path: String) -> void:
		_source.text = path
		_settings.set_value("last_bag_directory", path.get_base_dir())
		_scan())
	add_child(_file_dialog)
	get_ok_button().pressed.connect(_submit)
	get_ok_button().focus_mode = Control.FOCUS_NONE
	get_ok_button().theme_type_variation = "PrimaryButton"
	set_hide_on_ok(false)


func open(model: MapDatabaseModel) -> void:
	_model = model
	_source.text = ""
	_bags.clear()
	_vehicle_id.text = str(_settings.get_value("vehicle_id"))
	_vehicle_model.text = str(_settings.get_value("vehicle_model"))
	_sensor_model.text = str(_settings.get_value("sensor_model"))
	# the map's offset, set by its first drive: the next ones are added with it
	var bias := model.gnss_bias
	_bias.text = "%s,%s,%s" % [snappedf(bias.x, 0.001), snappedf(bias.y, 0.001), snappedf(bias.z, 0.001)]
	_bias.editable = model.is_empty()
	_bias.tooltip_text = tr("x,y,z [m]: the map's frame less the GNSS's (the datum's height with ellipsoidal heights)") if model.is_empty() \
		else tr("The map's GNSS offset, set by its first drive (the next drives are added with it)")
	_work.text = ""
	_message.text = ""
	_fill_list()
	_update()
	reset_size()
	popup_centered()


## The bags at the source: itself, or the folder's rosbags, by their times.
func _scan() -> void:
	var source := _source.text.strip_edges().trim_suffix("/")
	var paths := PackedStringArray()
	if FileAccess.file_exists(source + "/metadata.yaml"):
		paths.append(source)
	elif source != "" and DirAccess.dir_exists_absolute(source):
		for directory in DirAccess.get_directories_at(source):
			if FileAccess.file_exists(source.path_join(directory) + "/metadata.yaml"):
				paths.append(source.path_join(directory))
	if paths == PackedStringArray(_bags.map(func(b: Bag) -> String: return b.path)):
		return
	_bags.clear()
	for path in paths:
		var bag := Bag.new()
		bag.path = path
		bag.name = _default_name(path)
		_read_times(bag)
		bag.in_map = _model.sessions.any(func(s: MapDatabaseModel.Session) -> bool:
			return s.name == bag.name or (bag.duration > 0.0 and s.start_stamp * 1e-9 < bag.start + bag.duration
				and s.end_stamp * 1e-9 > bag.start))
		bag.chosen = not bag.in_map
		_bags.append(bag)
	_bags.sort_custom(func(a: Bag, b: Bag) -> bool: return a.start < b.start if a.start != b.start else a.name < b.name)
	_message.text = "" if not paths.is_empty() or source == "" else tr("No rosbag there (a directory with a metadata.yaml, or a folder of them).")
	_fill_list()
	_update()


## The bag's start and duration from its metadata.yaml.
static func _read_times(bag: Bag) -> void:
	var text := FileAccess.get_file_as_string(bag.path + "/metadata.yaml")
	var duration := RegEx.create_from_string("duration:\\s*\\n\\s*nanoseconds:\\s*(\\d+)").search(text)
	var start := RegEx.create_from_string("starting_time:\\s*\\n\\s*nanoseconds_since_epoch:\\s*(\\d+)").search(text)
	if duration:
		bag.duration = duration.get_string(1).to_float() * 1e-9
	if start:
		bag.start = start.get_string(1).to_float() * 1e-9


func _fill_list() -> void:
	_list.clear()
	var root := _list.create_item()
	for c in 4:
		_list.set_column_title(c, [tr("Drive (name)"), tr("Rosbag"), tr("Start"), tr("Length")][c])
	for i in _bags.size():
		var bag := _bags[i]
		var item := _list.create_item(root)
		item.set_cell_mode(0, TreeItem.CELL_MODE_CHECK)
		item.set_checked(0, bag.chosen)
		item.set_editable(0, not bag.in_map)
		item.set_text(0, bag.name)
		item.set_text(1, bag.path.get_file())
		item.set_tooltip_text(1, bag.path)
		item.set_text(2, MapDatabaseModel.local_time(bag.start) if bag.start > 0.0 else "–")
		item.set_text(3, tr("%.0f min") % (bag.duration / 60.0) if bag.duration > 0.0 else "–")
		item.set_text_alignment(3, HORIZONTAL_ALIGNMENT_RIGHT)
		item.set_metadata(0, i)
		if bag.in_map:
			item.set_text(0, bag.name + "  " + tr("(in the map)"))
			for c in 4:
				item.set_custom_color(c, Style.MUTED)


func _edited() -> void:
	var item := _list.get_edited()
	var bag := _bags[item.get_metadata(0)]
	bag.chosen = item.is_checked(0)
	_update()


func _chosen_bags() -> Array[Bag]:
	return _bags.filter(func(b: Bag) -> bool: return b.chosen)


func _work_root() -> String:
	return _work.text.strip_edges() if _work.text.strip_edges() != "" else _model.directory.path_join("drives")


func _update() -> void:
	if _model == null:
		return
	var chosen := _chosen_bags()
	var one := chosen.size() == 1
	_start.editable = one
	_duration.editable = one
	_range_note.visible = not one
	if chosen.is_empty():
		_summary.text = tr("Choose the bags to add.") if not _bags.is_empty() else ""
		get_ok_button().disabled = true
		return
	get_ok_button().disabled = false
	var minutes: float = chosen.reduce(func(sum: float, b: Bag) -> float: return sum + b.duration, 0.0) / 60.0
	var steps := PackedStringArray([tr("dataset")])
	if _dense.button_pressed:
		steps.append(tr("dense scans"))
	steps.append_array([tr("submaps"), tr("join it to the map")])
	_summary.text = tr("%d drives, %.0f min of driving. Each: %s. Work directory: %s/<name>") % [
		chosen.size(), minutes, " → ".join(steps), _work_root()]
	if _dense.button_pressed:
		_summary.text += "\n" + tr("The dense scans replay each bag in real time: about %.0f min for them.") % minutes


## The drive's date and time from the bag's directory name (..._2026-11-24-14-27-52_...):
## 2026-11-24-1427; else the directory's name.
static func _default_name(bag: String) -> String:
	var regex := RegEx.create_from_string("(\\d{4}-\\d{2}-\\d{2})-(\\d{2})-(\\d{2})-\\d{2}")
	var found := regex.search(bag.get_file())
	if found:
		return "%s-%s%s" % [found.get_string(1), found.get_string(2), found.get_string(3)]
	return bag.get_file()


func _grid(parent: Control) -> GridContainer:
	var grid := GridContainer.new()
	grid.columns = 2
	grid.add_theme_constant_override("h_separation", 12)
	grid.add_theme_constant_override("v_separation", 8)
	parent.add_child(grid)
	return grid


func _row(grid: GridContainer, label_text: String, input: Control, hint: String) -> void:
	var label := Label.new()
	label.text = label_text
	label.custom_minimum_size = Vector2(150, 0)
	grid.add_child(label)
	input.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	if hint != "":
		input.tooltip_text = hint
		if input is LineEdit:
			(input as LineEdit).placeholder_text = hint
	grid.add_child(input)


## The problem with the form, or "".
func _validate() -> String:
	var chosen := _chosen_bags()
	if chosen.is_empty():
		return tr("Choose the bags to add.")
	var names := {}
	for bag in chosen:
		if bag.name == "" or not bag.name.is_valid_filename() or " " in bag.name or "," in bag.name:
			return tr("%s: give the drive a name without spaces, commas or slashes.") % bag.path.get_file()
		if names.has(bag.name) or _model.sessions.any(func(s: MapDatabaseModel.Session) -> bool: return s.name == bag.name):
			return tr("The map already has a drive named %s.") % bag.name
		names[bag.name] = true
	if _vehicle_id.text.strip_edges() == "" and _dense.button_pressed:
		return tr("Give the bags' vehicle id (its calibration).")
	var bias := _bias.text.split(",")
	if bias.size() != 3 or not Array(bias).all(func(v: String) -> bool: return v.strip_edges().is_valid_float()):
		return tr("The GNSS offset is x,y,z.")
	return tr(_settings.missing("autoware"))


func _submit() -> void:
	# the names as edited in the list
	for item in _list.get_root().get_children():
		var bag := _bags[item.get_metadata(0)]
		if not bag.in_map:
			bag.name = item.get_text(0).strip_edges()
	var problem := _validate()
	if problem != "":
		_message.text = problem
		return
	_settings.set_value("vehicle_id", _vehicle_id.text.strip_edges())
	_settings.set_value("vehicle_model", _vehicle_model.text.strip_edges())
	_settings.set_value("sensor_model", _sensor_model.text.strip_edges())
	var chosen := _chosen_bags()
	var drives := []
	for bag in chosen:
		drives.append({"name": bag.name, "steps": _steps(bag, chosen.size() == 1)})
	requested.emit(drives)
	hide()


## The jobs of a drive; `ranged`: with the start and duration of the form.
func _steps(bag: Bag, ranged: bool) -> Array:
	var name := bag.name
	var work := _work_root().path_join(name)
	var dataset := work + "/dataset"
	var mapping := work + "/mapping"
	var dense := _dense.button_pressed
	var backend := str(_settings.get_value("backend"))
	var start := _start.value if ranged else 0.0
	var duration := _duration.value if ranged else 0.0
	var steps := []

	var extract := "%s %s %s" % [
		_settings.python_tool("amcl_3d_core/tools/extract_autoware_dataset.py"), Settings.quote(bag.path), Settings.quote(dataset)]
	steps.append({
		"title": tr("%s: dataset") % name, "log": "dataset", "with_autoware": true,
		"command": _unless_done(dataset + "/.extracted", "mkdir -p %s && %s" % [Settings.quote(dataset), extract])})
	if dense:
		var arguments := PackedStringArray([
			_settings.python_tool("amcl_3d_mapping/tools/autoware_dense_scans.py"),
			Settings.quote(bag.path), Settings.quote(dataset),
			"--vehicle-model", Settings.quote(_vehicle_model.text.strip_edges()),
			"--sensor-model", Settings.quote(_sensor_model.text.strip_edges()),
			"--vehicle-id", Settings.quote(_vehicle_id.text.strip_edges()),
			"--domain-id", str(int(_settings.get_value("domain_id"))),
			"--start", str(start)])
		if duration > 0:
			arguments.append_array(["--duration", str(duration)])
		steps.append({
			"title": tr("%s: dense scans") % name, "log": "dense_scans", "with_autoware": true,
			"command": _unless_done(dataset + "/scans_dense/.done", " ".join(arguments))})
	var mapping_arguments := PackedStringArray([
		_settings.tool("autoware_mapping"), Settings.quote(dataset), Settings.quote(mapping),
		"backend=" + backend, "map=false", "scans=" + ("scans_dense" if dense else "scans")])
	if not dense:  # the dense scans are of the range already
		mapping_arguments.append_array(["start=" + str(start), "duration=" + str(duration)])
	steps.append({
		"title": tr("%s: submaps") % name, "log": "submaps", "with_autoware": false,
		"command": _unless_done(mapping + "/.done", " ".join(mapping_arguments))})
	var add_arguments := PackedStringArray([
		_settings.tool("autoware_map_database"), Settings.quote(_model.directory), "add", Settings.quote(mapping + "/submaps"),
		"name=" + name, "dataset=" + Settings.quote(dataset), "scans=" + ("dense" if dense else "autoware"),
		"backend=" + backend, "height=" + _height.get_item_text(_height.selected),
		"bias_mean=" + _bias.text.replace(" ", ""), "gnss=" + ("true" if _gnss.button_pressed else "false")])
	steps.append({
		"title": tr("%s: join it to the map") % name, "log": "add", "with_autoware": false,
		"command": " ".join(add_arguments)})
	return steps


## `command`, then the marker written; nothing if the marker is there.
static func _unless_done(marker: String, command: String) -> String:
	var q := Settings.quote(marker)
	return "if [ -f %s ]; then echo 'done before: skipped'; else %s && touch %s; fi" % [q, command, q]
