## Edits the settings: the two workspaces (each shown found or not), the vehicle's defaults, and,
## folded, the rest.
class_name SettingsDialog
extends ConfirmationDialog

const LANGUAGES := ["auto", "en", "ja"]  ## of the language menu

var _settings: Settings
var _amcl_3d := LineEdit.new()
var _autoware := LineEdit.new()
var _amcl_3d_status := Label.new()
var _autoware_status := Label.new()
var _vehicle_model := LineEdit.new()
var _sensor_model := LineEdit.new()
var _backend := OptionButton.new()
var _domain_id := SpinBox.new()
var _preview_voxel := SpinBox.new()
var _language := OptionButton.new()
var _file_dialog := FileDialog.new()
var _browsing: LineEdit


func _init(settings: Settings) -> void:
	_settings = settings
	title = "Settings"
	min_size = Vector2i(720, 0)
	var box := VBoxContainer.new()
	box.add_theme_constant_override("separation", 6)
	add_child(box)

	var language_grid := _grid(box)
	for item in ["Automatic (the system's)", "English", "日本語"]:
		_language.add_item(item)
	_row(language_grid, "Language", _language)

	_section(box, "Workspaces")
	_workspace(box, "amcl_3d", _amcl_3d, _amcl_3d_status,
		"The colcon workspace where amcl_3d is built (it has install/amcl_3d_mapping).")
	_workspace(box, "Autoware", _autoware, _autoware_status,
		"An Autoware workspace, built (install/setup.bash): to add drives.")

	_section(box, "Vehicle (defaults of a new drive)")
	var grid := _grid(box)
	_row(grid, "Vehicle model", _vehicle_model)
	_row(grid, "Sensor model", _sensor_model)

	var toggle := Button.new()
	toggle.theme_type_variation = "GhostButton"
	toggle.text = "Advanced"
	toggle.icon = Icons.get_icon("chevron_down")
	toggle.alignment = HORIZONTAL_ALIGNMENT_LEFT
	toggle.size_flags_horizontal = Control.SIZE_SHRINK_BEGIN
	box.add_child(toggle)
	var advanced := _grid(box)
	advanced.visible = false
	toggle.pressed.connect(func() -> void:
		advanced.visible = not advanced.visible
		toggle.icon = Icons.get_icon("chevron_up" if advanced.visible else "chevron_down")
		reset_size())
	_backend.add_item("cuda")
	_backend.add_item("cpu")
	_row(advanced, "Backend", _backend, "of the scan registration and the loops")
	_domain_id.max_value = 232
	_row(advanced, "ROS domain id", _domain_id, "of the sensing replay, apart from a running Autoware")
	_preview_voxel.min_value = 0.1
	_preview_voxel.max_value = 5.0
	_preview_voxel.step = 0.1
	_preview_voxel.suffix = "m"
	_row(advanced, "View point spacing", _preview_voxel, "the 3D view's points: one per voxel of this size")

	_file_dialog.access = FileDialog.ACCESS_FILESYSTEM
	_file_dialog.file_mode = FileDialog.FILE_MODE_OPEN_DIR
	_file_dialog.use_native_dialog = false
	_file_dialog.dir_selected.connect(func(path: String) -> void:
		_browsing.text = path
		_update_status())
	add_child(_file_dialog)
	confirmed.connect(_save)
	about_to_popup.connect(_load)


func _section(box: VBoxContainer, text: String) -> void:
	var label := Label.new()
	label.text = text
	label.add_theme_color_override("font_color", Color(0.55, 0.6, 0.7))
	box.add_child(label)


func _grid(box: VBoxContainer) -> GridContainer:
	var grid := GridContainer.new()
	grid.columns = 2
	grid.add_theme_constant_override("h_separation", 10)
	grid.add_theme_constant_override("v_separation", 6)
	box.add_child(grid)
	return grid


func _row(grid: GridContainer, text: String, input: Control, hint := "") -> void:
	var label := Label.new()
	label.text = text
	label.custom_minimum_size = Vector2(150, 0)
	grid.add_child(label)
	input.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	input.tooltip_text = hint
	grid.add_child(input)


## A workspace: its path, a button to choose it, and whether it was found.
func _workspace(box: VBoxContainer, text: String, edit: LineEdit, status: Label, hint: String) -> void:
	var row := HBoxContainer.new()
	var label := Label.new()
	label.text = text
	label.custom_minimum_size = Vector2(150, 0)
	row.add_child(label)
	edit.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	edit.placeholder_text = hint
	edit.tooltip_text = hint
	edit.text_changed.connect(func(_t: String) -> void: _update_status())
	row.add_child(edit)
	var choose := Button.new()
	choose.text = "Choose…"
	choose.pressed.connect(func() -> void:
		_browsing = edit
		if edit.text != "":
			_file_dialog.current_dir = edit.text
		_file_dialog.popup_centered_ratio(0.6))
	row.add_child(choose)
	box.add_child(row)
	status.add_theme_font_size_override("font_size", 12)
	var indent := MarginContainer.new()
	indent.add_theme_constant_override("margin_left", 160)
	indent.add_child(status)
	box.add_child(indent)


func _update_status() -> void:
	_show_status(_amcl_3d_status, Settings.is_amcl_3d_workspace(_amcl_3d.text),
		"found its mapping tools", "no mapping tools in it: build it (colcon build), or choose another")
	_show_status(_autoware_status, Settings.is_autoware_workspace(_autoware.text),
		"found", "not built here (no install/setup.bash): needed to add drives")


static func _show_status(label: Label, ok: bool, good: String, bad: String) -> void:
	label.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	label.text = ("✓ " + TranslationServer.translate(good)) if ok else ("✗ " + TranslationServer.translate(bad))
	label.add_theme_color_override("font_color", Color("#7bd88f") if ok else Color("#ff6b6b"))


func _load() -> void:
	_amcl_3d.text = str(_settings.get_value("amcl_3d_workspace"))
	_autoware.text = str(_settings.get_value("autoware_workspace"))
	_vehicle_model.text = str(_settings.get_value("vehicle_model"))
	_sensor_model.text = str(_settings.get_value("sensor_model"))
	_backend.select(0 if _settings.get_value("backend") == "cuda" else 1)
	_language.select(maxi(0, LANGUAGES.find(str(_settings.get_value("language")))))
	_domain_id.value = int(_settings.get_value("domain_id"))
	_preview_voxel.value = float(_settings.get_value("preview_voxel"))
	_update_status()


func _save() -> void:
	_settings.set_value("amcl_3d_workspace", _amcl_3d.text.strip_edges())
	_settings.set_value("autoware_workspace", _autoware.text.strip_edges())
	_settings.set_value("vehicle_model", _vehicle_model.text.strip_edges())
	_settings.set_value("sensor_model", _sensor_model.text.strip_edges())
	_settings.set_value("backend", _backend.get_item_text(_backend.selected))
	_settings.set_value("language", LANGUAGES[_language.selected])
	_settings.set_value("domain_id", int(_domain_id.value))
	_settings.set_value("preview_voxel", _preview_voxel.value)
