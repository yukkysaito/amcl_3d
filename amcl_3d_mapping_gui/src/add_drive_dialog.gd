## Adds a drive (a rosbag) to the database: its dataset, its dense scans (Autoware's sensing),
## its submaps, then the database's add, as a chain of jobs. The steps already done in the
## drive's work directory are skipped (a marker file each), so a failed chain is resumed by
## adding the drive again.
class_name AddDriveDialog
extends ConfirmationDialog

## The jobs to queue: [{title, command, with_autoware}], for the drive `name`.
signal requested(name: String, steps: Array)

var _settings: Settings
var _model: MapDatabaseModel
var _bag := LineEdit.new()
var _name := LineEdit.new()
var _work := LineEdit.new()
var _vehicle_id := LineEdit.new()
var _vehicle_model := LineEdit.new()
var _sensor_model := LineEdit.new()
var _dense := CheckBox.new()
var _gnss := CheckBox.new()
var _height := OptionButton.new()
var _bias := LineEdit.new()
var _start := SpinBox.new()
var _duration := SpinBox.new()
var _summary := Label.new()
var _message := Label.new()
var _file_dialog := FileDialog.new()
var _browsing: LineEdit
var _auto_name := true  ## the name follows the bag until it is edited


func _init(settings: Settings) -> void:
	_settings = settings
	title = "Add a drive"
	ok_button_text = "Add"
	min_size = Vector2i(820, 0)
	var box := VBoxContainer.new()
	box.add_theme_constant_override("separation", 10)
	add_child(box)

	var grid := _grid(box)
	_row(grid, "Rosbag", _bag, "the drive's rosbag directory (metadata.yaml)", true)
	_row(grid, "Name", _name, "the drive's name in the database (unique)")
	_row(grid, "Work directory", _work, "its dataset and submaps (default: <database>/drives/<name>)", true)
	_row(grid, "Vehicle id", _vehicle_id, "the bag's vehicle: its sensors' calibration")
	_dense.theme_type_variation = "FlatCheckBox"
	_gnss.theme_type_variation = "FlatCheckBox"
	_dense.text = "Dense scans (Autoware's concatenated clouds; real time)"
	_dense.button_pressed = true
	_dense.tooltip_text = "Rebuilds the full clouds from the LiDAR packets with Autoware's sensing: the best maps, but it takes as long as the drive. Off: the bag's downsampled clouds."
	box.add_child(_dense)

	var toggle := Button.new()
	toggle.text = "▸ Advanced"
	toggle.flat = true
	toggle.alignment = HORIZONTAL_ALIGNMENT_LEFT
	box.add_child(toggle)
	var advanced_grid := _grid(box)
	advanced_grid.visible = false
	toggle.pressed.connect(func() -> void:
		advanced_grid.visible = not advanced_grid.visible
		toggle.text = ("▾ " if advanced_grid.visible else "▸ ") + "Advanced"
		reset_size())
	_row(advanced_grid, "Vehicle model", _vehicle_model, "")
	_row(advanced_grid, "Sensor model", _sensor_model, "")
	_height.add_item("geoid")
	_height.add_item("ellipsoidal")
	_height.tooltip_text = "geoid: GNSS heights less the geoid's (EGM2008), as a map's; ellipsoidal: as received"
	_row(advanced_grid, "GNSS height", _height, "")
	_row(advanced_grid, "GNSS offset", _bias, "x,y,z [m]: the map's frame less the GNSS's (the datum's height with ellipsoidal heights)")
	_gnss.text = "Use the GNSS"
	_gnss.button_pressed = true
	advanced_grid.add_child(Control.new())
	advanced_grid.add_child(_gnss)
	advanced_grid.add_child(Control.new())
	_start.max_value = 1e6
	_start.suffix = "s"
	_row(advanced_grid, "Start", _start, "into the bag")
	_duration.max_value = 1e6
	_duration.suffix = "s"
	_row(advanced_grid, "Duration", _duration, "0: to the end")

	_summary.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_summary.custom_minimum_size = Vector2(780, 0)
	_summary.add_theme_color_override("font_color", Color(0.7, 0.75, 0.8))
	box.add_child(_summary)
	_message.add_theme_color_override("font_color", Color("#ff6b6b"))
	_message.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_message.custom_minimum_size = Vector2(780, 0)
	box.add_child(_message)

	_file_dialog.access = FileDialog.ACCESS_FILESYSTEM
	_file_dialog.file_mode = FileDialog.FILE_MODE_OPEN_DIR
	_file_dialog.use_native_dialog = false
	_file_dialog.dir_selected.connect(_chosen)
	add_child(_file_dialog)
	_bag.text_changed.connect(func(_t: String) -> void: _bag_changed())
	_name.text_changed.connect(func(_t: String) -> void:
		_auto_name = false
		_update())
	_work.text_changed.connect(func(_t: String) -> void: _update())
	_dense.toggled.connect(func(_on: bool) -> void: _update())
	get_ok_button().pressed.connect(_submit)
	get_ok_button().focus_mode = Control.FOCUS_NONE
	set_hide_on_ok(false)


func open(model: MapDatabaseModel) -> void:
	_model = model
	_bag.text = ""
	_name.text = ""
	_auto_name = true
	_work.text = ""
	_vehicle_id.text = str(_settings.get_value("vehicle_id"))
	_vehicle_model.text = str(_settings.get_value("vehicle_model"))
	_sensor_model.text = str(_settings.get_value("sensor_model"))
	_bias.text = "0,0,0"
	_message.text = ""
	_update()
	reset_size()
	popup_centered()


func _grid(parent: Control) -> GridContainer:
	var grid := GridContainer.new()
	grid.columns = 3
	grid.add_theme_constant_override("h_separation", 10)
	grid.add_theme_constant_override("v_separation", 8)
	parent.add_child(grid)
	return grid


func _row(grid: GridContainer, label_text: String, input: Control, hint: String, browse := false) -> void:
	var label := Label.new()
	label.text = label_text
	grid.add_child(label)
	input.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	if hint != "":
		input.tooltip_text = hint
		if input is LineEdit:
			(input as LineEdit).placeholder_text = hint
	grid.add_child(input)
	if browse:
		var button := Button.new()
		button.text = "…"
		button.pressed.connect(func() -> void:
			_browsing = input as LineEdit
			var last := str(_settings.get_value("last_bag_directory"))
			if _browsing.text != "":
				_file_dialog.current_dir = _browsing.text
			elif input == _bag and last != "":
				_file_dialog.current_dir = last
			_file_dialog.popup_centered_ratio(0.6))
		grid.add_child(button)
	else:
		grid.add_child(Control.new())


func _chosen(path: String) -> void:
	_browsing.text = path
	if _browsing == _bag:
		_settings.set_value("last_bag_directory", path.get_base_dir())
		_bag_changed()
	_update()


func _bag_changed() -> void:
	if _auto_name:
		_name.set_text(_default_name(_bag.text.strip_edges().trim_suffix("/")))
	_update()


## The drive's date and time from the bag's directory name (..._2026-11-24-14-27-52_...):
## 2026-11-24-1427; else the directory's name.
static func _default_name(bag: String) -> String:
	var regex := RegEx.create_from_string("(\\d{4}-\\d{2}-\\d{2})-(\\d{2})-(\\d{2})-\\d{2}")
	var found := regex.search(bag.get_file())
	if found:
		return "%s-%s%s" % [found.get_string(1), found.get_string(2), found.get_string(3)]
	return bag.get_file()


func _work_directory() -> String:
	if _work.text.strip_edges() != "":
		return _work.text.strip_edges()
	return _model.directory.path_join("drives").path_join(_name.text.strip_edges())


func _update() -> void:
	if _model == null:
		return
	var work := _work_directory()
	var done := PackedStringArray()
	if FileAccess.file_exists(work + "/dataset/.extracted"):
		done.append("dataset")
	if FileAccess.file_exists(work + "/dataset/scans_dense/.done"):
		done.append("dense scans")
	if FileAccess.file_exists(work + "/mapping/.done"):
		done.append("submaps")
	var steps := "dataset → " + ("dense scans → " if _dense.button_pressed else "") + "submaps → database"
	_summary.text = "Steps: %s.  Work directory: %s%s" % [
		steps, work, ("  (done: " + ", ".join(done) + ")") if not done.is_empty() else ""]


## The problem with the form, or "".
func _validate() -> String:
	var name := _name.text.strip_edges()
	if not FileAccess.file_exists(_bag.text.strip_edges() + "/metadata.yaml"):
		return "Choose a rosbag directory (with its metadata.yaml)."
	if name == "" or not name.is_valid_filename() or " " in name or "," in name:
		return "Give the drive a name (no spaces, commas or slashes)."
	if _model.sessions.any(func(s: MapDatabaseModel.Session) -> bool: return s.name == name):
		return "The database already has a drive named " + name + "."
	if _vehicle_id.text.strip_edges() == "" and _dense.button_pressed:
		return "Give the bag's vehicle id (its calibration)."
	var bias := _bias.text.split(",")
	if bias.size() != 3 or not Array(bias).all(func(v: String) -> bool: return v.strip_edges().is_valid_float()):
		return "The GNSS offset is x,y,z."
	var missing := _settings.missing("autoware")
	if missing == "":
		missing = _settings.missing("tools")
	if missing == "" and _dense.button_pressed and not DirAccess.dir_exists_absolute(str(_settings.get_value("sensing_map"))):
		missing = "Set the sensing map (an Autoware map) in Settings."
	return missing


func _submit() -> void:
	var problem := _validate()
	if problem != "":
		_message.text = problem
		return
	_settings.set_value("vehicle_id", _vehicle_id.text.strip_edges())
	_settings.set_value("vehicle_model", _vehicle_model.text.strip_edges())
	_settings.set_value("sensor_model", _sensor_model.text.strip_edges())
	requested.emit(_name.text.strip_edges(), _steps())
	hide()


func _steps() -> Array:
	var name := _name.text.strip_edges()
	var work := _work_directory()
	var dataset := work + "/dataset"
	var mapping := work + "/mapping"
	var dense := _dense.button_pressed
	var backend := str(_settings.get_value("backend"))
	var steps := []

	var extract := "%s %s %s" % [
		_settings.python_tool("amcl_3d_core/tools/extract_autoware_dataset.py"), Settings.quote(_bag.text.strip_edges()), Settings.quote(dataset)]
	steps.append({
		"title": "Dataset of " + name, "with_autoware": true,
		"command": _unless_done(dataset + "/.extracted", "mkdir -p %s && %s" % [Settings.quote(dataset), extract])})
	if dense:
		var arguments := PackedStringArray([
			_settings.python_tool("amcl_3d_mapping/tools/autoware_dense_scans.py"),
			Settings.quote(_bag.text.strip_edges()), Settings.quote(dataset),
			"--map", Settings.quote(_settings.get_value("sensing_map")),
			"--vehicle-model", Settings.quote(_vehicle_model.text.strip_edges()),
			"--sensor-model", Settings.quote(_sensor_model.text.strip_edges()),
			"--vehicle-id", Settings.quote(_vehicle_id.text.strip_edges()),
			"--domain-id", str(int(_settings.get_value("domain_id"))),
			"--start", str(_start.value)])
		if _duration.value > 0:
			arguments.append_array(["--duration", str(_duration.value)])
		steps.append({
			"title": "Dense scans of " + name, "with_autoware": true,
			"command": _unless_done(dataset + "/scans_dense/.done", " ".join(arguments))})
	var mapping_arguments := PackedStringArray([
		_settings.tool("autoware_mapping"), Settings.quote(dataset), Settings.quote(mapping),
		"backend=" + backend, "map=false", "scans=" + ("scans_dense" if dense else "scans")])
	if not dense:  # the dense scans are of the range already
		mapping_arguments.append_array(["start=" + str(_start.value), "duration=" + str(_duration.value)])
	steps.append({
		"title": "Submaps of " + name, "with_autoware": false,
		"command": _unless_done(mapping + "/.done", " ".join(mapping_arguments))})
	var add_arguments := PackedStringArray([
		_settings.tool("autoware_map_database"), Settings.quote(_model.directory), "add", Settings.quote(mapping + "/submaps"),
		"name=" + name, "dataset=" + Settings.quote(dataset), "scans=" + ("dense" if dense else "autoware"),
		"backend=" + backend, "height=" + _height.get_item_text(_height.selected),
		"bias_mean=" + _bias.text.replace(" ", ""), "gnss=" + ("true" if _gnss.button_pressed else "false")])
	steps.append({"title": "Add " + name + " to the database", "with_autoware": false, "command": " ".join(add_arguments)})
	return steps


## `command`, then the marker written; nothing if the marker is there.
static func _unless_done(marker: String, command: String) -> String:
	var q := Settings.quote(marker)
	return "if [ -f %s ]; then echo 'done before: skipped'; else %s && touch %s; fi" % [q, command, q]
