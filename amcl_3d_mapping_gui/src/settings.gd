## The tool's settings (user://settings.cfg). Two places to know: the workspace where amcl_3d is
## built (its mapping tools) and Autoware's workspace (for adding drives). The first is given by
## `ros2 run amcl_3d_mapping_gui mapping_gui` (--amcl-3d-workspace=); both are found when they lie
## next to this repository. The rest has defaults.
class_name Settings
extends RefCounted

const PATH := "user://settings.cfg"

## key: [section, default]
const DEFAULTS := {
	"amcl_3d_workspace": ["paths", ""],  # the colcon workspace where amcl_3d is built
	"autoware_workspace": ["paths", ""],  # an Autoware workspace (built: install/setup.bash)
	"last_database": ["paths", ""],
	"last_bag_directory": ["paths", ""],
	"vehicle_model": ["vehicle", "j6_gen2"],
	"sensor_model": ["vehicle", "aip_x2_gen2"],
	"vehicle_id": ["vehicle", ""],
	"backend": ["run", "cuda"],
	"domain_id": ["run", 77],
	"preview_voxel": ["view", 0.5],
	"language": ["view", "auto"],  # auto (the system's), en, ja
}

## The repository: this project's parent directory.
var repository := ProjectSettings.globalize_path("res://").trim_suffix("/").get_base_dir()
var _config := ConfigFile.new()


func _init() -> void:
	_config.load(PATH)
	for argument in OS.get_cmdline_user_args():
		if argument.begins_with("--amcl-3d-workspace="):
			_config.set_value("paths", "amcl_3d_workspace", argument.get_slice("=", 1))
	if get_value("amcl_3d_workspace") == "":
		for candidate in [repository.get_base_dir().get_base_dir(), repository.get_base_dir(), repository]:
			if is_amcl_3d_workspace(candidate):
				_config.set_value("paths", "amcl_3d_workspace", candidate)
				break
	if get_value("autoware_workspace") == "":
		var workspace := repository.get_base_dir()
		for parent in [workspace, workspace.get_base_dir()]:
			for name in ["autoware", "pilot-auto", "pilot-auto.x2"]:
				if is_autoware_workspace(parent.path_join(name)):
					_config.set_value("paths", "autoware_workspace", parent.path_join(name))
					break


func get_value(key: String) -> Variant:
	var entry: Array = DEFAULTS[key]
	return _config.get_value(entry[0], key, entry[1])


func set_value(key: String, value: Variant) -> void:
	_config.set_value(DEFAULTS[key][0], key, value)
	_config.save(PATH)


static func is_amcl_3d_workspace(path: String) -> bool:
	return FileAccess.file_exists(_tool_path(path, "amcl_3d_mapping", "autoware_map_database"))


## A package's installed program in a colcon workspace (isolated or merged install).
static func _tool_path(workspace: String, package: String, name: String) -> String:
	var isolated := workspace.path_join("install").path_join(package)
	var prefix := isolated if DirAccess.dir_exists_absolute(isolated) else workspace.path_join("install")
	return prefix.path_join("lib").path_join(package).path_join(name)


static func is_autoware_workspace(path: String) -> bool:
	return FileAccess.file_exists(path.path_join("install/setup.bash"))


## What is missing to run `what` ("tools": the mapping tools, "autoware": adding drives): a
## message, or "".
func missing(what: String) -> String:
	if not is_amcl_3d_workspace(str(get_value("amcl_3d_workspace"))):
		return "Settings: choose the workspace where amcl_3d is built (colcon build)."
	if what == "autoware" and not is_autoware_workspace(str(get_value("autoware_workspace"))):
		return "Settings: choose Autoware's workspace (to add drives)."
	return ""


## A bash command line: the workspaces' setups sourced (Autoware's first), then `command`.
func shell(command: String, with_autoware := false) -> String:
	var lines := PackedStringArray()
	if with_autoware:
		lines.append("source %s" % quote(str(get_value("autoware_workspace")).path_join("install/setup.bash")))
	lines.append("source %s" % quote(str(get_value("amcl_3d_workspace")).path_join("install/setup.bash")))
	lines.append(command)
	return " && ".join(lines)


func tool(name: String, package := "amcl_3d_mapping") -> String:
	return quote(_tool_path(str(get_value("amcl_3d_workspace")), package, name))


static func quote(value: Variant) -> String:
	return "'" + str(value).replace("'", "'\\''") + "'"
