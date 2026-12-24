## A map database as autoware_map_database writes it (see MapDatabase in
## amcl_3d_mapping/include/amcl_3d_mapping/map_database.hpp), read for display.
class_name MapDatabaseModel
extends RefCounted


class Session:
	extends RefCounted
	var index: int
	var name: String
	var submap_directory: String
	var gnss_height: String
	var frozen: bool
	var first_submap: int  ## index over the sessions
	var submap_num := 0
	var keyframes := PackedVector3Array()  ## map frame, relative to the origin
	var stamps := PackedInt64Array()
	var errors := PackedFloat32Array()  ## horizontal error per keyframe (-1: none)
	var gnss_num := 0
	var loops := 0  ## to other sessions
	var length := 0.0  ## [m]
	var start_stamp := 0
	var end_stamp := 0
	var horizontal_median := -1.0  ## against its localization
	var vertical_median := -1.0


var directory := ""
var origin := Vector3.ZERO  ## the map frame's origin (absolute)
var sessions: Array[Session] = []
var poses := PackedVector3Array()  ## submap origins
var loops: Array[Vector2i] = []  ## submap indices
var matches := PackedInt32Array()  ## submaps aligned to the reference map
var gnss_bias := Vector3.ZERO
var reference := ""  ## the reference map's directory ("": none)
var frozen_tiles: Array[Vector2i] = []  ## tile indices (absolute coordinates / tile_size)
var tile_size := 20.0
var map_written := false


## The database in `path`, or null if it is not one (no sessions.csv nor reference.csv).
static func load_from(path: String) -> MapDatabaseModel:
	var model := MapDatabaseModel.new()
	model.directory = path
	if not FileAccess.file_exists(path + "/sessions.csv") and not FileAccess.file_exists(path + "/reference.csv"):
		if not DirAccess.dir_exists_absolute(path):
			return null
		return model if _is_empty_directory(path) else null
	model._read()
	return model


func is_empty() -> bool:
	return sessions.is_empty()


func frozen_num() -> int:
	return sessions.filter(func(s: Session) -> bool: return s.frozen).size()


func session_of_submap(submap: int) -> int:
	for s in sessions:
		if submap >= s.first_submap and submap < s.first_submap + s.submap_num:
			return s.index
	return -1


## The map's tiles for Autoware (pointcloud_map: its metadata and its .pcd files).
func map_directory() -> String:
	return directory + "/map"


## The drafts whose error against their bag's localization exceeds Style.SUSPECT_ERROR.
func suspect_drafts() -> Array[Session]:
	var suspect: Array[Session] = []
	for s in sessions:
		if not s.frozen and maxf(s.horizontal_median, s.vertical_median) > Style.SUSPECT_ERROR:
			suspect.append(s)
	return suspect


## A time (seconds since the epoch) in the system's time zone: 2026-11-24 14:27.
static func local_time(seconds: float) -> String:
	var bias: int = Time.get_time_zone_from_system()["bias"]  # [min]
	return Time.get_datetime_string_from_unix_time(int(seconds) + bias * 60, true).left(16)


static func _is_empty_directory(path: String) -> bool:
	var dir := DirAccess.open(path)
	if dir == null:
		return false
	return dir.get_files().is_empty() and Array(dir.get_directories()).all(
		func(d: String) -> bool: return d == "logs" or d == "drives")


static func _rows(path: String) -> Array[PackedStringArray]:
	var rows: Array[PackedStringArray] = []
	var text := FileAccess.get_file_as_string(path)
	for line in text.split("\n", false):
		rows.append(line.split(","))
	return rows


func _read() -> void:
	var origin_rows := _rows(directory + "/map_origin.csv")
	if not origin_rows.is_empty():
		var r := origin_rows[0]
		origin = Vector3(r[0].to_float(), r[1].to_float(), r[2].to_float())
	var reference_rows := _rows(directory + "/reference.csv")
	if not reference_rows.is_empty():
		reference = directory.path_join(reference_rows[0][0]).simplify_path()
	var first := 0
	for row in _rows(directory + "/sessions.csv"):
		var s := Session.new()
		s.index = sessions.size()
		s.name = row[0]
		s.submap_directory = directory.path_join(row[1]).simplify_path() if not row[1].is_absolute_path() else row[1]
		s.gnss_height = row[2] if row.size() > 2 else "ellipsoidal"
		s.frozen = row.size() > 3 and row[3] == "1"
		s.first_submap = first
		sessions.append(s)
	for row in _rows(directory + "/poses.csv"):
		poses.append(Vector3(row[0].to_float(), row[1].to_float(), row[2].to_float()))
	for s in sessions:
		var submaps := _rows(s.submap_directory + "/submaps.csv")
		s.submap_num = submaps.size()
		s.first_submap = first
		first += s.submap_num
	for row in _rows(directory + "/keyframes.csv"):
		var i := row[0].to_int()
		if i < 0 or i >= sessions.size():
			continue
		var s := sessions[i]
		s.stamps.append(row[1].to_int())
		s.keyframes.append(Vector3(row[3].to_float(), row[4].to_float(), row[5].to_float()))
	for row in _rows(directory + "/loops.csv"):
		var loop := Vector2i(row[0].to_int(), row[1].to_int())
		loops.append(loop)
		var a := session_of_submap(loop.x)
		var b := session_of_submap(loop.y)
		if a != b and a >= 0 and b >= 0:
			sessions[a].loops += 1
			sessions[b].loops += 1
	for row in _rows(directory + "/matches.csv"):
		matches.append(row[0].to_int())
	var state := _rows(directory + "/state.csv")
	if not state.is_empty():
		gnss_bias = Vector3(state[0][0].to_float(), state[0][1].to_float(), state[0][2].to_float())
	for row in _rows(directory + "/map/frozen_tiles.csv"):
		frozen_tiles.append(Vector2i(row[0].to_int(), row[1].to_int()))
	map_written = FileAccess.file_exists(directory + "/map/pointcloud_map_metadata.yaml")
	if map_written:
		tile_size = _tile_size(directory + "/map")
	for s in sessions:
		_read_session(s)


func _read_session(s: Session) -> void:
	var path := directory + "/sessions/" + s.name
	s.gnss_num = _rows(path + "/gnss.csv").size()
	for i in range(1, s.keyframes.size()):
		s.length += s.keyframes[i].distance_to(s.keyframes[i - 1])
	if not s.stamps.is_empty():
		s.start_stamp = s.stamps[0]
		s.end_stamp = s.stamps[s.stamps.size() - 1]
	s.errors.resize(s.keyframes.size())
	s.errors.fill(-1.0)
	var rows := _rows(path + "/localization_errors.csv")
	if rows.is_empty():
		return
	var by_stamp := {}
	var horizontal := PackedFloat32Array()
	var vertical := PackedFloat32Array()
	for row in rows:
		by_stamp[row[0].to_int()] = row[1].to_float()
		horizontal.append(row[1].to_float())
		vertical.append(absf(row[2].to_float()))
	for i in s.stamps.size():
		if by_stamp.has(s.stamps[i]):
			s.errors[i] = by_stamp[s.stamps[i]]
	s.horizontal_median = _median(horizontal)
	s.vertical_median = _median(vertical)


static func _median(values: PackedFloat32Array) -> float:
	if values.is_empty():
		return -1.0
	values.sort()
	return values[values.size() / 2]


## x_resolution of a tile map's metadata.
static func _tile_size(map_directory: String) -> float:
	var f := FileAccess.open(map_directory + "/pointcloud_map_metadata.yaml", FileAccess.READ)
	if f == null:
		return 20.0
	while not f.eof_reached():
		var line := f.get_line()
		if line.begins_with("x_resolution:"):
			return line.split(":")[1].to_float()
	return 20.0


## The tiles of a tile map's metadata: their lower-left corners (absolute) and the tile size.
static func read_tiles(map_directory: String) -> Dictionary:
	var corners := PackedVector2Array()
	var size := 20.0
	var f := FileAccess.open(map_directory + "/pointcloud_map_metadata.yaml", FileAccess.READ)
	if f != null:
		while not f.eof_reached():
			var line := f.get_line()
			if line.begins_with("x_resolution:"):
				size = line.split(":")[1].to_float()
			elif ".pcd:" in line:
				var value := line.split(":")[1].split("#")[0]
				var values := value.replace("[", "").replace("]", "").split(",")
				if values.size() >= 2:
					corners.append(Vector2(values[0].to_float(), values[1].to_float()))
	return {"corners": corners, "size": size}
