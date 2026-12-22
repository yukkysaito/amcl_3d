## The tool's settings (user://settings.cfg): where the tools and Autoware are, the defaults of the
## drives, the last database.
class_name Settings
extends RefCounted

const PATH := "user://settings.cfg"

## key: [section, default]
const DEFAULTS := {
	"repository": ["paths", ""],  # the amcl_3d repository (its Python tools)
	"tools": ["paths", ""],  # the directory of autoware_mapping, autoware_map_database
	"tools_setup": ["paths", ""],  # a setup.bash sourced before the tools (optional)
	"autoware_setup": ["paths", ""],  # an Autoware workspace's install/setup.bash
	"sensing_map": ["paths", ""],  # an Autoware map for the sensing replay
	"last_database": ["paths", ""],
	"last_bag_directory": ["paths", ""],
	"vehicle_model": ["vehicle", "j6_gen2"],
	"sensor_model": ["vehicle", "aip_x2_gen2"],
	"vehicle_id": ["vehicle", ""],
	"domain_id": ["run", 77],
	"backend": ["run", "cuda"],
	"preview_voxel": ["view", 0.5],
}

var _config := ConfigFile.new()


func _init() -> void:
	_config.load(PATH)
	if get_value("repository") == "":
		_detect()


func get_value(key: String) -> Variant:
	var entry: Array = DEFAULTS[key]
	return _config.get_value(entry[0], key, entry[1])


func set_value(key: String, value: Variant) -> void:
	_config.set_value(DEFAULTS[key][0], key, value)
	_config.save(PATH)


## The paths found from where this project lies (<repository>/amcl_3d_mapping_gui) and the usual
## colcon and Autoware layouts.
func _detect() -> void:
	var project := ProjectSettings.globalize_path("res://").trim_suffix("/")
	var repository := project.get_base_dir()
	if FileAccess.file_exists(repository + "/amcl_3d_core/tools/extract_autoware_dataset.py"):
		_config.set_value("paths", "repository", repository)
	var workspace := repository.get_base_dir()
	for candidate in [
		workspace + "/install/amcl_3d_mapping/lib/amcl_3d_mapping",
		repository + "/install/amcl_3d_mapping/lib/amcl_3d_mapping",
		repository + "/build/amcl_3d_mapping",
	]:
		if FileAccess.file_exists(candidate + "/autoware_map_database"):
			_config.set_value("paths", "tools", candidate)
			var setup: String = candidate.split("/install/")[0] + "/install/setup.bash"
			if "/install/" in candidate and FileAccess.file_exists(setup):
				_config.set_value("paths", "tools_setup", setup)
			break
	for candidate in [workspace + "/pilot-auto.x2", workspace + "/autoware"]:
		if FileAccess.file_exists(candidate + "/install/setup.bash"):
			_config.set_value("paths", "autoware_setup", candidate + "/install/setup.bash")
			break


## What is missing to run `what` ("tools", "autoware"): a message, or "".
func missing(what: String) -> String:
	if what == "tools" and not FileAccess.file_exists(str(get_value("tools")) + "/autoware_map_database"):
		return tr("Set the directory of the mapping tools (autoware_map_database) in Settings.")
	if what == "autoware":
		if not FileAccess.file_exists(str(get_value("autoware_setup"))):
			return tr("Set Autoware's install/setup.bash in Settings.")
		if not FileAccess.file_exists(str(get_value("repository")) + "/amcl_3d_core/tools/extract_autoware_dataset.py"):
			return tr("Set the amcl_3d repository in Settings.")
	return ""


## A bash command line: the setups sourced, then `command`.
func shell(command: String, with_autoware := false) -> String:
	var lines := PackedStringArray()
	if with_autoware:
		lines.append("source %s" % quote(get_value("autoware_setup")))
	var tools_setup: String = get_value("tools_setup")
	if tools_setup != "":
		lines.append("source %s" % quote(tools_setup))
	lines.append(command)
	return " && ".join(lines)


func tool(name: String) -> String:
	return quote(str(get_value("tools")) + "/" + name)


func python_tool(relative: String) -> String:
	return "python3 " + quote(str(get_value("repository")) + "/" + relative)


static func quote(value: Variant) -> String:
	return "'" + str(value).replace("'", "'\\''") + "'"
