## The look: colours, boxes and the theme.
class_name Style
extends RefCounted

const ACCENT := Color("#4cc9f0")
const BACKGROUND := Color(0.08, 0.09, 0.11)
const PANEL := Color(0.11, 0.12, 0.15)
const PANEL_LIGHT := Color(0.15, 0.16, 0.20)
const MUTED := Color(0.55, 0.6, 0.7)
const TEXT_DIM := Color(0.7, 0.74, 0.82)
const GOOD := Color("#7bd88f")
const BAD := Color("#ff6b6b")
const WARNING := Color("#e9c46a")
## The two states of a drive, as everywhere (list, view, steps).
const FINALIZED := Color("#00b4d8")
const DRAFT := Color("#ff9f1c")
const BASE_MAP := Color("#adb5bd")


static func box(color: Color, radius: int, margins: Vector4) -> StyleBoxFlat:
	var b := StyleBoxFlat.new()
	b.bg_color = color
	b.set_corner_radius_all(radius)
	b.content_margin_left = margins.x
	b.content_margin_top = margins.y
	b.content_margin_right = margins.z
	b.content_margin_bottom = margins.w
	return b


static func heading(text: String) -> Label:
	var label := Label.new()
	label.text = text
	label.add_theme_font_size_override("font_size", 12)
	label.add_theme_color_override("font_color", MUTED)
	return label


## A small grey line under a control, wrapped.
static func note(text: String) -> Label:
	var label := Label.new()
	label.text = text
	label.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	label.add_theme_font_size_override("font_size", 12)
	label.add_theme_color_override("font_color", MUTED)
	return label


static func mono_font() -> Font:
	var font := SystemFont.new()
	font.font_names = PackedStringArray(["DejaVu Sans Mono", "Ubuntu Mono", "Noto Sans Mono CJK JP", "monospace"])
	return font


static func make_theme() -> Theme:
	var t := Theme.new()
	var font := SystemFont.new()
	font.font_names = PackedStringArray(["Inter", "Noto Sans", "Noto Sans CJK JP", "Ubuntu", "DejaVu Sans", "sans-serif"])
	t.default_font = font
	t.default_font_size = 14
	t.set_stylebox("normal", "Button", box(PANEL_LIGHT, 6, Vector4(10, 7, 10, 7)))
	t.set_stylebox("hover", "Button", box(Color(0.2, 0.22, 0.27), 6, Vector4(10, 7, 10, 7)))
	t.set_stylebox("pressed", "Button", box(ACCENT.darkened(0.5), 6, Vector4(10, 7, 10, 7)))
	t.set_stylebox("disabled", "Button", box(Color(0.12, 0.13, 0.16), 6, Vector4(10, 7, 10, 7)))
	t.set_stylebox("focus", "Button", StyleBoxEmpty.new())
	t.set_color("font_disabled_color", "Button", Color(0.4, 0.42, 0.48))
	# a button that stands out: the next step
	t.set_type_variation("PrimaryButton", "Button")
	t.set_stylebox("normal", "PrimaryButton", box(ACCENT.darkened(0.45), 6, Vector4(10, 7, 10, 7)))
	t.set_stylebox("hover", "PrimaryButton", box(ACCENT.darkened(0.3), 6, Vector4(10, 7, 10, 7)))
	# without the buttons' boxes (CheckBox takes them from Button otherwise)
	t.set_type_variation("FlatCheckBox", "CheckBox")
	for style in ["normal", "hover", "pressed", "hover_pressed", "disabled", "focus"]:
		t.set_stylebox(style, "FlatCheckBox", box(Color(0, 0, 0, 0), 0, Vector4(2, 3, 2, 3)))
	var field := box(Color(0.07, 0.08, 0.10), 6, Vector4(8, 6, 8, 6))
	field.border_color = Color(0.22, 0.24, 0.3)
	field.set_border_width_all(1)
	t.set_stylebox("normal", "LineEdit", field)
	t.set_stylebox("normal", "TextEdit", field)
	t.set_stylebox("read_only", "TextEdit", field)
	t.set_stylebox("panel", "Tree", field)
	t.set_stylebox("panel", "ItemList", field)
	t.set_stylebox("selected", "Tree", box(ACCENT.darkened(0.6), 4, Vector4.ZERO))
	t.set_stylebox("selected_focus", "Tree", box(ACCENT.darkened(0.55), 4, Vector4.ZERO))
	t.set_stylebox("selected", "ItemList", box(ACCENT.darkened(0.6), 4, Vector4.ZERO))
	t.set_stylebox("selected_focus", "ItemList", box(ACCENT.darkened(0.55), 4, Vector4.ZERO))
	t.set_color("font_color", "Tree", Color(0.85, 0.87, 0.92))
	t.set_color("title_button_color", "Tree", MUTED)
	t.set_stylebox("title_button_normal", "Tree", box(PANEL, 0, Vector4(6, 4, 6, 4)))
	t.set_constant("v_separation", "Tree", 6)
	t.set_stylebox("background", "ProgressBar", box(Color(0.07, 0.08, 0.10), 3, Vector4.ZERO))
	t.set_stylebox("fill", "ProgressBar", box(ACCENT, 3, Vector4.ZERO))
	t.set_stylebox("panel", "Window", box(PANEL, 8, Vector4(16, 16, 16, 16)))
	t.set_stylebox("embedded_border", "Window", box(PANEL, 8, Vector4(16, 36, 16, 16)))
	t.set_color("title_color", "Window", ACCENT)
	return t
