## Over the 3D view: a scale bar (bottom right) and a compass (top right).
class_name ViewHud
extends Control

const NICE := [1.0, 2.0, 5.0]

var _viewer: MapViewer


func _init(viewer: MapViewer) -> void:
	_viewer = viewer
	mouse_filter = Control.MOUSE_FILTER_IGNORE
	set_anchors_preset(Control.PRESET_FULL_RECT)
	viewer.view_changed.connect(queue_redraw)
	viewer.resized.connect(queue_redraw)


func _draw() -> void:
	var measured: Array = _viewer.scale_and_north()
	var metres_per_pixel: float = measured[0]
	var north: Vector2 = measured[1]
	_draw_compass(Vector2(size.x - 48, 48), north)
	if metres_per_pixel > 0.0:
		_draw_scale(metres_per_pixel)


## A bar of a round length (1, 2 or 5 times a power of ten) of 60 to 150 px.
func _draw_scale(metres_per_pixel: float) -> void:
	var length := 1.0
	var exponent := floorf(log(metres_per_pixel * 60.0) / log(10.0))
	for e in [exponent, exponent + 1]:
		for n in NICE:
			var candidate: float = n * pow(10.0, e)
			if candidate / metres_per_pixel >= 60.0:
				length = candidate
				break
		if length / metres_per_pixel >= 60.0:
			break
	var pixels := length / metres_per_pixel
	var right := Vector2(size.x - 24, size.y - 26)
	var left := right - Vector2(pixels, 0)
	var line := Color(1, 1, 1, 0.75)
	draw_line(left, right, Color(0, 0, 0, 0.5), 5.0, true)
	draw_line(left, right, line, 2.0, true)
	for x in [left, right]:
		draw_line(x + Vector2(0, -5), x + Vector2(0, 3), line, 2.0, true)
	var text := ("%d km" % int(length / 1000.0)) if length >= 1000.0 else ("%s m" % str(length).trim_suffix(".0"))
	var font := Style.font(600)
	var width := font.get_string_size(text, HORIZONTAL_ALIGNMENT_LEFT, -1, 12).x
	draw_string(font, Vector2((left.x + right.x - width) / 2.0, right.y - 9), text,
		HORIZONTAL_ALIGNMENT_LEFT, -1, 12, line)


func _draw_compass(centre: Vector2, north: Vector2) -> void:
	draw_circle(centre, 22.0, Color(0.08, 0.09, 0.12, 0.8), true, -1.0, true)
	draw_arc(centre, 22.0, 0.0, TAU, 48, Color(1, 1, 1, 0.12), 1.0, true)
	var side := Vector2(-north.y, north.x)
	var tip := centre + north * 15.0
	var tail := centre - north * 15.0
	draw_colored_polygon(PackedVector2Array([tip, centre + side * 5.5, centre - side * 5.5]), Color("#ff6b6b"))
	draw_colored_polygon(PackedVector2Array([tail, centre + side * 5.5, centre - side * 5.5]), Color(1, 1, 1, 0.35))
	var font := Style.font(700)
	var label := centre + north * 30.0 - Vector2(4, -4)
	draw_string(font, label, "N", HORIZONTAL_ALIGNMENT_LEFT, -1, 11, Color(1, 1, 1, 0.8))
