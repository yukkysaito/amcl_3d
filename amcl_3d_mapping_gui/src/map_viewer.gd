## The 3D view of a map database: the map's points (its preview), the reference map's, what the
## drives saw through, each drive's path, the loops, the frozen and the reference tiles.
## As a map: drag to move it (the point under the cursor follows it), right-drag (or ctrl-drag) to
## turn it and tilt it, wheel to zoom at the cursor; click a path to select its drive,
## double-click to centre there. It starts from above, north up (top_view()).
class_name MapViewer
extends SubViewportContainer

signal session_picked(index: int)  ## -1: none
signal view_changed  ## the camera moved

const POINTS_PER_MESH := 1_000_000
const HELP := "drag: move · right-drag or ctrl-drag: turn and tilt · wheel: zoom · click a path: select · double-click: centre"
const PALETTE := [
	Color("#4cc9f0"), Color("#f72585"), Color("#b5e48c"), Color("#ffb703"), Color("#9d4edd"),
	Color("#06d6a0"), Color("#ff6b6b"), Color("#48bfe3"), Color("#f4a261"), Color("#e9c46a"),
]

## The layers' visibility, by name.
var layers := {
	"map": true, "reference": true, "removed": false, "paths": true, "loops": true,
	"frozen": false, "reference_tiles": false, "grid": true,
}
## How the paths are coloured: by the drive's state (finalized or draft), per drive, or by the
## error against the bag's localization.
enum PathColors { STATE, DRIVE, ERROR }
var path_colors := PathColors.STATE
var point_size := 2.0:
	set(value):
		point_size = value
		for material in [_map_material, _reference_material, _removed_material]:
			material.set_shader_parameter("point_size", value)

var _viewport := SubViewport.new()
var _camera := Camera3D.new()
var _frame := Node3D.new()  ## the map frame (z up) in Godot's (y up)
var _nodes := {}  ## layer name -> Node3D
var _model: MapDatabaseModel
var _selected := -1
var _map_material := ShaderMaterial.new()
var _reference_material := ShaderMaterial.new()
var _removed_material := ShaderMaterial.new()
var _line_material := StandardMaterial3D.new()  ## paths and loops: over the points
var _tile_material := StandardMaterial3D.new()  ## tile outlines: on the ground, faint
var _dots := StandardMaterial3D.new()  ## the paths' keyframes
var _selected_dots := StandardMaterial3D.new()  ## the selected path's

# the camera: looking at _target (map frame) from the direction (yaw, pitch); _height is the
# height of the view there [m] (the zoom)
var _target := Vector3.ZERO
var _height := 300.0
var _yaw := -PI / 2.0  ## with pitch PI / 2: north up
var _pitch := PI / 2.0  ## from the horizontal; PI / 2: from above
var _dragging := -1
var _drag_moved := 0.0


func _ready() -> void:
	stretch = true
	mouse_filter = Control.MOUSE_FILTER_STOP
	_viewport.msaa_3d = Viewport.MSAA_4X
	_viewport.handle_input_locally = false
	_viewport.transparent_bg = true  # over background() (behind this control)
	add_child(_viewport)
	_camera.far = 100000.0
	_camera.near = 0.5
	_viewport.add_child(_camera)
	# map (x, y, z) -> Godot (x, z, -y)
	_frame.basis = Basis(Vector3(1, 0, 0), Vector3(0, 0, -1), Vector3(0, 1, 0))
	_viewport.add_child(_frame)
	for name in layers:
		var node := Node3D.new()
		node.name = name
		_frame.add_child(node)
		_nodes[name] = node
	var shader: Shader = load("res://shaders/points.gdshader")
	for material in [_map_material, _reference_material, _removed_material]:
		material.shader = shader
		material.set_shader_parameter("point_size", point_size)
	_reference_material.set_shader_parameter("dim", 0.45)
	_removed_material.set_shader_parameter("mode", 1)
	_removed_material.set_shader_parameter("color", Color("#ff3b30"))
	_line_material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	_line_material.vertex_color_use_as_albedo = true
	_line_material.no_depth_test = true  # the paths and loops over the points
	_line_material.render_priority = 1
	for dots in [_dots, _selected_dots]:
		dots.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
		dots.vertex_color_use_as_albedo = true
		dots.no_depth_test = true
		dots.render_priority = 1
		dots.use_point_size = true
	_dots.point_size = 4.0
	_selected_dots.point_size = 8.0
	_tile_material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	_tile_material.vertex_color_use_as_albedo = true
	_tile_material.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	_update_camera()


## Shows `model` (its preview files if written). Keeps the view unless `frame_all`.
func show_model(model: MapDatabaseModel, frame_all: bool) -> void:
	_model = model
	for node in _nodes.values():
		for child in node.get_children():
			child.queue_free()
	if model == null:
		return
	var z_range := _load_points(model.directory + "/preview/map.bin", _nodes["map"], _map_material)
	var reference_range := _load_points(model.directory + "/preview/reference.bin", _nodes["reference"], _reference_material)
	_load_points(model.directory + "/preview/removed.bin", _nodes["removed"], _removed_material)
	if z_range == Vector2.ZERO:
		z_range = reference_range
	if z_range != Vector2.ZERO:
		for material in [_map_material, _reference_material]:
			material.set_shader_parameter("z_min", z_range.x)
			material.set_shader_parameter("z_max", z_range.y)
	_build_paths()
	_build_loops()
	_build_tiles()
	_build_grid()
	_apply_layers()
	if frame_all:
		frame_everything()


func set_layer(name: String, visible_: bool) -> void:
	layers[name] = visible_
	_apply_layers()


func set_path_colors(value: PathColors) -> void:
	path_colors = value
	_build_paths()


func select_session(index: int) -> void:
	_selected = index
	_build_paths()


## Centres on a drive's path.
func frame_session(index: int) -> void:
	if _model == null or index < 0 or index >= _model.sessions.size():
		return
	_frame_points(_model.sessions[index].keyframes)


func frame_everything() -> void:
	if _model == null:
		return
	var all := PackedVector3Array()
	for s in _model.sessions:
		all.append_array(s.keyframes)
	if all.is_empty():
		all = _sample_points()
	_frame_points(all)


func _frame_points(points: PackedVector3Array) -> void:
	if points.is_empty():
		return
	var box := AABB(points[0], Vector3.ZERO)
	for p in points:
		box = box.expand(p)
	_target = box.get_center()
	_height = clampf(maxf(box.size.x, box.size.y) * 1.15, 30.0, 50000.0)
	_update_camera()


func _sample_points() -> PackedVector3Array:
	var samples := PackedVector3Array()
	for node in [_nodes["map"], _nodes["reference"]]:
		for child in node.get_children():
			var mesh: ArrayMesh = (child as MeshInstance3D).mesh
			var aabb := mesh.get_aabb()
			samples.append(aabb.position)
			samples.append(aabb.end)
	return samples


## Points of a preview file (float32 x, y, z) in meshes of POINTS_PER_MESH; their height range
## (2nd and 98th percentiles of a sample), or zero if none.
func _load_points(path: String, parent: Node3D, material: Material) -> Vector2:
	if not FileAccess.file_exists(path):
		return Vector2.ZERO
	var points := FileAccess.get_file_as_bytes(path).to_vector3_array()
	if points.is_empty():
		return Vector2.ZERO
	for first in range(0, points.size(), POINTS_PER_MESH):
		var arrays := []
		arrays.resize(Mesh.ARRAY_MAX)
		arrays[Mesh.ARRAY_VERTEX] = points.slice(first, first + POINTS_PER_MESH)
		var mesh := ArrayMesh.new()
		mesh.add_surface_from_arrays(Mesh.PRIMITIVE_POINTS, arrays)
		mesh.surface_set_material(0, material)
		var instance := MeshInstance3D.new()
		instance.mesh = mesh
		instance.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		parent.add_child(instance)
	var heights := PackedFloat32Array()
	var step := maxi(1, points.size() / 20000)
	for i in range(0, points.size(), step):
		heights.append(points[i].z)
	heights.sort()
	return Vector2(heights[int(heights.size() * 0.02)], heights[int(heights.size() * 0.98)])


func _session_color(index: int) -> Color:
	return PALETTE[index % PALETTE.size()]


## The colour of a localization error: green at 0, yellow at 0.25 m, red from 0.5 m.
static func error_color(error: float) -> Color:
	if error < 0.0:
		return Color(0.5, 0.5, 0.5)
	var t := clampf(error / 0.5, 0.0, 1.0)
	return Color(0.2, 0.85, 0.3).lerp(Color(1.0, 0.85, 0.1), minf(t * 2.0, 1.0)).lerp(
		Color(1.0, 0.25, 0.2), maxf(t * 2.0 - 1.0, 0.0))


func _build_paths() -> void:
	var node: Node3D = _nodes["paths"]
	for child in node.get_children():
		child.queue_free()
	if _model == null:
		return
	for s in _model.sessions:
		if s.keyframes.size() < 2:
			continue
		var colors := PackedColorArray()
		colors.resize(s.keyframes.size())
		var base := _session_color(s.index)
		if path_colors == PathColors.STATE:
			base = Style.FINALIZED if s.frozen else Style.DRAFT
		if _selected >= 0 and s.index != _selected:
			base = base.darkened(0.6)
		for i in s.keyframes.size():
			colors[i] = error_color(s.errors[i]) if path_colors == PathColors.ERROR else base
		if s.index == _selected:
			colors = PackedColorArray(Array(colors).map(func(c: Color) -> Color: return c.lightened(0.25)))
		# a line through the keyframes, and a dot at each: a line of some width over the points
		var arrays := []
		arrays.resize(Mesh.ARRAY_MAX)
		arrays[Mesh.ARRAY_VERTEX] = s.keyframes
		arrays[Mesh.ARRAY_COLOR] = colors
		var mesh := ArrayMesh.new()
		mesh.add_surface_from_arrays(Mesh.PRIMITIVE_LINE_STRIP, arrays)
		mesh.surface_set_material(0, _line_material)
		mesh.add_surface_from_arrays(Mesh.PRIMITIVE_POINTS, arrays)
		mesh.surface_set_material(1, _selected_dots if s.index == _selected else _dots)
		var instance := MeshInstance3D.new()
		instance.mesh = mesh
		node.add_child(instance)


func _build_loops() -> void:
	var node: Node3D = _nodes["loops"]
	if _model == null or _model.loops.is_empty():
		return
	var vertices := PackedVector3Array()
	var colors := PackedColorArray()
	for loop in _model.loops:
		if loop.x >= _model.poses.size() or loop.y >= _model.poses.size():
			continue
		var across := _model.session_of_submap(loop.x) != _model.session_of_submap(loop.y)
		var color := Color("#ffd60a") if across else Color("#8d99ae")
		vertices.append(_model.poses[loop.x] + Vector3(0, 0, 1))
		vertices.append(_model.poses[loop.y] + Vector3(0, 0, 1))
		colors.append(color)
		colors.append(color)
	node.add_child(_lines(vertices, colors))


func _build_tiles() -> void:
	if _model == null:
		return
	var heights := _ground_heights()
	var frozen := PackedVector2Array()
	for tile in _model.frozen_tiles:
		frozen.append(Vector2(tile) * _model.tile_size)  # TileIndex: absolute
	_nodes["frozen"].add_child(_tile_outlines(frozen, _model.tile_size, Color(Style.FINALIZED, 0.45), heights))
	if _model.reference != "":
		var tiles := MapDatabaseModel.read_tiles(_model.reference)
		_nodes["reference_tiles"].add_child(
			_tile_outlines(tiles["corners"], tiles["size"], Color(Style.BASE_MAP, 0.35), heights))


## The keyframes' heights less 2 m (about the ground) on a 100 m grid, and their median.
func _ground_heights() -> Dictionary:
	var cells := {}
	var all := PackedFloat32Array()
	for s in _model.sessions:
		for p in s.keyframes:
			cells[Vector2i(floori(p.x / 100.0), floori(p.y / 100.0))] = p.z - 2.0
			all.append(p.z - 2.0)
	all.sort()
	return {"cells": cells, "median": all[all.size() / 2] if not all.is_empty() else 0.0}


## Squares of `size` from absolute lower-left corners, at the ground height around each.
func _tile_outlines(corners: PackedVector2Array, size: float, color: Color, heights: Dictionary) -> MeshInstance3D:
	var vertices := PackedVector3Array()
	var colors := PackedColorArray()
	var o := Vector2(_model.origin.x, _model.origin.y)
	for corner in corners:
		var c := corner - o
		var cell := Vector2i(floori((c.x + size / 2) / 100.0), floori((c.y + size / 2) / 100.0))
		var z: float = heights["cells"].get(cell, heights["median"])
		var square := [Vector3(c.x, c.y, z), Vector3(c.x + size, c.y, z),
			Vector3(c.x + size, c.y + size, z), Vector3(c.x, c.y + size, z)]
		for i in 4:
			vertices.append(square[i])
			vertices.append(square[(i + 1) % 4])
			colors.append(color)
			colors.append(color)
	return _lines(vertices, colors, _tile_material)


func _lines(vertices: PackedVector3Array, colors: PackedColorArray, material: Material = _line_material) -> MeshInstance3D:
	var instance := MeshInstance3D.new()
	if vertices.is_empty():
		return instance
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = vertices
	arrays[Mesh.ARRAY_COLOR] = colors
	var mesh := ArrayMesh.new()
	mesh.add_surface_from_arrays(Mesh.PRIMITIVE_LINES, arrays)
	mesh.surface_set_material(0, material)
	instance.mesh = mesh
	return instance


## A faint grid on the ground under the drives, of about 30 cells across them.
func _build_grid() -> void:
	var all := PackedVector3Array()
	for s in _model.sessions:
		all.append_array(s.keyframes)
	if all.is_empty():
		return
	var box := AABB(all[0], Vector3.ZERO)
	for p in all:
		box = box.expand(p)
	var spacing := 10.0
	for candidate in [10.0, 20.0, 50.0, 100.0, 200.0, 500.0, 1000.0, 2000.0, 5000.0]:
		spacing = candidate
		if maxf(box.size.x, box.size.y) / candidate <= 30.0:
			break
	var low := Vector2(floorf(box.position.x / spacing) - 2, floorf(box.position.y / spacing) - 2) * spacing
	var high := Vector2(ceilf(box.end.x / spacing) + 2, ceilf(box.end.y / spacing) + 2) * spacing
	var z: float = _ground_heights()["median"]
	var vertices := PackedVector3Array()
	var colors := PackedColorArray()
	var color := Color(1, 1, 1, 0.08)
	var x := low.x
	while x <= high.x + 1e-3:
		vertices.append_array([Vector3(x, low.y, z), Vector3(x, high.y, z)])
		colors.append_array([color, color])
		x += spacing
	var y := low.y
	while y <= high.y + 1e-3:
		vertices.append_array([Vector3(low.x, y, z), Vector3(high.x, y, z)])
		colors.append_array([color, color])
		y += spacing
	_nodes["grid"].add_child(_lines(vertices, colors, _tile_material))


func _apply_layers() -> void:
	for name in layers:
		_nodes[name].visible = layers[name]


## From above, north up.
func top_view() -> void:
	_yaw = -PI / 2.0
	_pitch = PI / 2.0
	_update_camera()


func _update_camera() -> void:
	_pitch = clampf(_pitch, 0.1, PI / 2.0)
	var toward := Vector3(cos(_pitch) * cos(_yaw), cos(_pitch) * sin(_yaw), sin(_pitch))  # to the eye
	var up := Vector3(-sin(_pitch) * cos(_yaw), -sin(_pitch) * sin(_yaw), cos(_pitch))  # the view's
	var distance := _height / (2.0 * tan(deg_to_rad(_camera.fov) / 2.0))
	_camera.position = _frame.basis * (_target + toward * distance)
	_camera.look_at(_frame.basis * _target, _frame.basis * up)
	_camera.far = maxf(10000.0, distance * 20.0)
	_camera.near = clampf(distance * 0.001, 0.05, 5.0)
	view_changed.emit()


static var _background_texture: GradientTexture2D


## The view's background, to put behind it: a soft radial gradient.
static func background() -> GradientTexture2D:
	if _background_texture == null:
		var gradient := Gradient.new()
		gradient.set_color(0, Color("#1a2130"))
		gradient.set_color(1, Color("#0a0c11"))
		_background_texture = GradientTexture2D.new()
		_background_texture.gradient = gradient
		_background_texture.fill = GradientTexture2D.FILL_RADIAL
		_background_texture.fill_from = Vector2(0.5, 0.45)
		_background_texture.fill_to = Vector2(1.15, 1.1)
	return _background_texture


## Where a point of the map frame is in the view (its control's pixels), or null (behind).
func to_screen(point: Vector3) -> Variant:
	var world := _frame.basis * point
	if _camera.is_position_behind(world):
		return null
	return _camera.unproject_position(world) * size / Vector2(_viewport.size)


## The view's metres per pixel at its centre, and the direction of north there (a unit vector
## in the view), for the scale bar and the compass.
func scale_and_north() -> Array:
	var centre: Variant = to_screen(_target)
	var east: Variant = to_screen(_target + Vector3(1, 0, 0))
	var north: Variant = to_screen(_target + Vector3(0, 1, 0))
	if centre == null or east == null or north == null:
		return [0.0, Vector2.UP]
	var pixels := ((east as Vector2) - (centre as Vector2)).length()
	var direction := ((north as Vector2) - (centre as Vector2))
	return [1.0 / pixels if pixels > 1e-6 else 0.0, direction.normalized() if direction.length() > 1e-6 else Vector2.UP]


## Where the ray through a point of the view meets the horizontal plane through the target (map
## frame), or null (above the horizon).
func _ground_at(position_: Vector2) -> Variant:
	var at := position_ * Vector2(_viewport.size) / size
	var to_map := _frame.basis.inverse()
	var origin := to_map * _camera.project_ray_origin(at)
	var direction := to_map * _camera.project_ray_normal(at)
	if direction.z > -1e-3:
		return null
	var t := (_target.z - origin.z) / direction.z
	if t > 50.0 * _height:  # near the horizon
		return null
	return origin + direction * t


func _gui_input(event: InputEvent) -> void:
	if event is InputEventMouseButton:
		var button := event as InputEventMouseButton
		if button.button_index in [MOUSE_BUTTON_WHEEL_UP, MOUSE_BUTTON_WHEEL_DOWN]:
			if button.pressed:
				_zoom_at(button.position, 0.85 if button.button_index == MOUSE_BUTTON_WHEEL_UP else 1.0 / 0.85)
		elif button.pressed:
			_dragging = button.button_index
			_drag_moved = 0.0
			if button.double_click and button.button_index == MOUSE_BUTTON_LEFT:
				_centre_at(button.position)
		else:
			if button.button_index == MOUSE_BUTTON_LEFT and _drag_moved < 4.0:
				_pick(button.position)
			_dragging = -1
		accept_event()
	elif event is InputEventMouseMotion and _dragging >= 0:
		var motion := event as InputEventMouseMotion
		_drag_moved += motion.relative.length()
		if _dragging == MOUSE_BUTTON_LEFT and not motion.ctrl_pressed:
			var before: Variant = _ground_at(motion.position - motion.relative)
			var after: Variant = _ground_at(motion.position)
			if before != null and after != null:
				_target += (before as Vector3) - (after as Vector3)
		else:
			_yaw -= motion.relative.x * 0.006
			_pitch += motion.relative.y * 0.005
		_update_camera()
		accept_event()


## Zooms by `factor` keeping the point under the cursor there.
func _zoom_at(position_: Vector2, factor: float) -> void:
	var before: Variant = _ground_at(position_)
	_height = clampf(_height * factor, 5.0, 100000.0)
	_update_camera()
	var after: Variant = _ground_at(position_)
	if before != null and after != null:
		_target += (before as Vector3) - (after as Vector3)
		_update_camera()


## The keyframe nearest to the screen position (within 12 px), as (session, index), or (-1, -1).
func _keyframe_at(position_: Vector2) -> Vector2i:
	var best := Vector2i(-1, -1)
	if _model == null:
		return best
	var best_distance := 12.0
	var scale := Vector2(_viewport.size) / size
	for s in _model.sessions:
		for i in range(0, s.keyframes.size(), 2):
			var world := _frame.basis * s.keyframes[i]
			if _camera.is_position_behind(world):
				continue
			var screen := _camera.unproject_position(world) / scale
			var d := screen.distance_to(position_)
			if d < best_distance:
				best_distance = d
				best = Vector2i(s.index, i)
	return best


func _pick(position_: Vector2) -> void:
	var hit := _keyframe_at(position_)
	session_picked.emit(hit.x)


func _centre_at(position_: Vector2) -> void:
	var hit := _keyframe_at(position_)
	if hit.x >= 0:
		_target = _model.sessions[hit.x].keyframes[hit.y]
		_height = minf(_height, 200.0)
		_update_camera()
