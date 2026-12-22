## Edits the settings: the paths of the tools and of Autoware, the vehicle's defaults.
class_name SettingsDialog
extends ConfirmationDialog

const FIELDS := [
	# key, label, kind (dir, file, text, number), hint
	["repository", "amcl_3d repository", "dir", "its Python tools (extract_autoware_dataset.py)"],
	["tools", "Mapping tools", "dir", "the directory of autoware_mapping and autoware_map_database"],
	["tools_setup", "Tools setup.bash", "file", "sourced before the tools (optional)"],
	["autoware_setup", "Autoware setup.bash", "file", "an Autoware workspace's install/setup.bash (datasets, dense scans)"],
	["sensing_map", "Sensing map", "dir", "an Autoware map for the sensing replay (any; the sensing does not use it)"],
	["vehicle_model", "Vehicle model", "text", "e.g. j6_gen2"],
	["sensor_model", "Sensor model", "text", "e.g. aip_x2_gen2"],
	["vehicle_id", "Vehicle id", "text", "the default vehicle of a drive (its calibration)"],
	["backend", "Backend", "choice:cuda,cpu", "of the registration and the loops"],
	["domain_id", "ROS domain id", "number", "of the sensing replay (kept off a running Autoware)"],
	["preview_voxel", "Preview voxel [m]", "number", "the 3D view's point spacing"],
]

var _settings: Settings
var _inputs := {}
var _file_dialog := FileDialog.new()
var _browsing := ""


func _init(settings: Settings) -> void:
	_settings = settings
	title = "Settings"
	min_size = Vector2i(760, 0)
	var grid := GridContainer.new()
	grid.columns = 3
	grid.add_theme_constant_override("h_separation", 10)
	grid.add_theme_constant_override("v_separation", 8)
	for field in FIELDS:
		var label := Label.new()
		label.text = field[1]
		label.tooltip_text = field[3]
		label.mouse_filter = Control.MOUSE_FILTER_PASS
		grid.add_child(label)
		var kind: String = field[2]
		var input: Control
		if kind.begins_with("choice:"):
			var options := OptionButton.new()
			for choice in kind.trim_prefix("choice:").split(","):
				options.add_item(choice)
			input = options
		else:
			var edit := LineEdit.new()
			edit.placeholder_text = field[3]
			input = edit
		input.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		input.tooltip_text = field[3]
		grid.add_child(input)
		_inputs[field[0]] = input
		if kind == "dir" or kind == "file":
			var browse := Button.new()
			browse.text = "…"
			browse.pressed.connect(_browse.bind(field[0], kind))
			grid.add_child(browse)
		else:
			grid.add_child(Control.new())
	add_child(grid)
	_file_dialog.access = FileDialog.ACCESS_FILESYSTEM
	_file_dialog.use_native_dialog = false
	_file_dialog.dir_selected.connect(_chosen)
	_file_dialog.file_selected.connect(_chosen)
	add_child(_file_dialog)
	confirmed.connect(_save)
	about_to_popup.connect(_load)


func _load() -> void:
	for field in FIELDS:
		var input: Control = _inputs[field[0]]
		var value := str(_settings.get_value(field[0]))
		if input is OptionButton:
			var options := input as OptionButton
			for i in options.item_count:
				if options.get_item_text(i) == value:
					options.select(i)
		else:
			(input as LineEdit).text = value


func _save() -> void:
	for field in FIELDS:
		var input: Control = _inputs[field[0]]
		var kind: String = field[2]
		if input is OptionButton:
			var options := input as OptionButton
			_settings.set_value(field[0], options.get_item_text(options.selected))
		elif kind == "number":
			_settings.set_value(field[0], (input as LineEdit).text.to_float())
		else:
			_settings.set_value(field[0], (input as LineEdit).text.strip_edges())


func _browse(key: String, kind: String) -> void:
	_browsing = key
	_file_dialog.file_mode = FileDialog.FILE_MODE_OPEN_DIR if kind == "dir" else FileDialog.FILE_MODE_OPEN_FILE
	_file_dialog.filters = PackedStringArray() if kind == "dir" else PackedStringArray(["*.bash"])
	var current := (_inputs[key] as LineEdit).text
	if current != "":
		_file_dialog.current_dir = current if kind == "dir" else current.get_base_dir()
	_file_dialog.popup_centered_ratio(0.6)


func _chosen(path: String) -> void:
	(_inputs[_browsing] as LineEdit).text = path
