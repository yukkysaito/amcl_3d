## The look: colours, fonts, boxes and the theme.
class_name Style
extends RefCounted

const ACCENT := Color("#4cc9f0")
const BACKGROUND := Color("#0d0f14")
const PANEL := Color("#13161d")
const CARD := Color("#191d26")
const CARD_HOVER := Color("#1f2430")
const BORDER := Color("#262b37")
const FIELD := Color("#0f1218")
const TEXT := Color("#e6e9f0")
const MUTED := Color("#8a93a6")
const TEXT_DIM := Color("#b4bccb")
const GOOD := Color("#7bd88f")
const BAD := Color("#ff6b6b")
const WARNING := Color("#e9c46a")
## The two states of a drive, as everywhere (list, view, steps).
const FINALIZED := Color("#00b4d8")
const DRAFT := Color("#ff9f1c")
const BASE_MAP := Color("#adb5bd")
## A drive's error against the bag's localization [m] above which it is shown as suspect.
const SUSPECT_ERROR := 0.5

static var _fonts := {}


static func box(color: Color, radius: int, margins: Vector4, border := Color(0, 0, 0, 0)) -> StyleBoxFlat:
	var b := StyleBoxFlat.new()
	b.bg_color = color
	b.set_corner_radius_all(radius)
	b.content_margin_left = margins.x
	b.content_margin_top = margins.y
	b.content_margin_right = margins.z
	b.content_margin_bottom = margins.w
	if border.a > 0.0:
		b.border_color = border
		b.set_border_width_all(1)
	b.anti_aliasing = true
	return b


## A card: a rounded panel with a thin border.
static func card(color := CARD, margins := Vector4(14, 12, 14, 12)) -> StyleBoxFlat:
	return box(color, 10, margins, BORDER)


## A section's title: small, spaced capitals.
static func heading(text: String) -> Label:
	var label := Label.new()
	label.text = text
	label.uppercase = true
	label.add_theme_font_override("font", font(700))
	label.add_theme_font_size_override("font_size", 11)
	label.add_theme_color_override("font_color", MUTED)
	label.add_theme_constant_override("line_spacing", 0)
	return label


## A small grey line under a control, wrapped.
static func note(text: String) -> Label:
	var label := Label.new()
	label.text = text
	label.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	label.add_theme_font_size_override("font_size", 12)
	label.add_theme_color_override("font_color", MUTED)
	return label


static func label(text: String, size := 14, color := TEXT, weight := 400) -> Label:
	var l := Label.new()
	l.text = text
	l.add_theme_font_size_override("font_size", size)
	l.add_theme_color_override("font_color", color)
	if weight != 400:
		l.add_theme_font_override("font", font(weight))
	return l


## The interface's font at `weight` (400 regular, 600 semibold, 700 bold).
static func font(weight := 400) -> Font:
	if not _fonts.has(weight):
		var f := SystemFont.new()
		f.font_names = PackedStringArray(["Inter", "Noto Sans", "Noto Sans CJK JP", "Ubuntu", "DejaVu Sans", "sans-serif"])
		f.font_weight = weight
		f.antialiasing = TextServer.FONT_ANTIALIASING_GRAY
		f.hinting = TextServer.HINTING_LIGHT
		f.subpixel_positioning = TextServer.SUBPIXEL_POSITIONING_AUTO
		_fonts[weight] = f
	return _fonts[weight]


static func mono_font() -> Font:
	var f := SystemFont.new()
	f.font_names = PackedStringArray(["JetBrains Mono", "DejaVu Sans Mono", "Ubuntu Mono", "Noto Sans Mono CJK JP", "monospace"])
	return f


static func make_theme() -> Theme:
	var t := Theme.new()
	t.default_font = font()
	t.default_font_size = 14
	t.set_color("font_color", "Label", TEXT)
	var pad := Vector4(12, 7, 12, 7)
	t.set_stylebox("normal", "Button", box(CARD, 8, pad, BORDER))
	t.set_stylebox("hover", "Button", box(CARD_HOVER, 8, pad, BORDER.lightened(0.15)))
	t.set_stylebox("pressed", "Button", box(ACCENT.darkened(0.6), 8, pad, ACCENT.darkened(0.3)))
	t.set_stylebox("disabled", "Button", box(PANEL, 8, pad, BORDER.darkened(0.2)))
	t.set_stylebox("focus", "Button", StyleBoxEmpty.new())
	t.set_color("font_color", "Button", TEXT)
	t.set_color("font_hover_color", "Button", Color.WHITE)
	t.set_color("font_disabled_color", "Button", Color(0.4, 0.42, 0.48))
	t.set_color("icon_normal_color", "Button", TEXT_DIM)
	t.set_color("icon_hover_color", "Button", Color.WHITE)
	t.set_constant("h_separation", "Button", 8)
	# a button that stands out: the one to press
	t.set_type_variation("PrimaryButton", "Button")
	t.set_stylebox("normal", "PrimaryButton", box(ACCENT.darkened(0.35), 8, pad))
	t.set_stylebox("hover", "PrimaryButton", box(ACCENT.darkened(0.2), 8, pad))
	t.set_stylebox("pressed", "PrimaryButton", box(ACCENT.darkened(0.45), 8, pad))
	t.set_color("font_color", "PrimaryButton", Color("#06131a"))
	t.set_color("font_hover_color", "PrimaryButton", Color("#06131a"))
	t.set_font("font", "PrimaryButton", font(600))
	# a button without a box (toolbar, links)
	t.set_type_variation("GhostButton", "Button")
	for state in ["normal", "disabled"]:
		t.set_stylebox(state, "GhostButton", box(Color(0, 0, 0, 0), 8, Vector4(8, 6, 8, 6)))
	t.set_stylebox("hover", "GhostButton", box(Color(1, 1, 1, 0.06), 8, Vector4(8, 6, 8, 6)))
	t.set_stylebox("pressed", "GhostButton", box(Color(1, 1, 1, 0.1), 8, Vector4(8, 6, 8, 6)))
	t.set_color("font_color", "GhostButton", TEXT_DIM)
	# without the buttons' boxes (CheckBox takes them from Button otherwise)
	t.set_type_variation("FlatCheckBox", "CheckBox")
	for style in ["normal", "hover", "pressed", "hover_pressed", "disabled", "focus"]:
		t.set_stylebox(style, "FlatCheckBox", box(Color(0, 0, 0, 0), 0, Vector4(2, 3, 2, 3)))
	t.set_color("font_color", "FlatCheckBox", TEXT_DIM)
	var unchecked := Icons.get_icon("box", Color(1, 1, 1, 0.35), 18)
	var checked := Icons.get_icon("box_checked", ACCENT, 18)
	for type in ["CheckBox", "Tree"]:
		t.set_icon("unchecked", type, unchecked)
		t.set_icon("checked", type, checked)
	t.set_icon("unchecked_disabled", "CheckBox", Icons.get_icon("box", Color(1, 1, 1, 0.15), 18))
	t.set_icon("checked_disabled", "CheckBox", Icons.get_icon("box_checked", ACCENT.darkened(0.5), 18))
	t.set_color("font_pressed_color", "FlatCheckBox", TEXT)
	t.set_color("font_hover_color", "FlatCheckBox", Color.WHITE)
	t.set_color("font_hover_pressed_color", "FlatCheckBox", Color.WHITE)
	var field := box(FIELD, 8, Vector4(10, 7, 10, 7), BORDER)
	var field_focus := box(FIELD, 8, Vector4(10, 7, 10, 7), ACCENT.darkened(0.2))
	for type in ["LineEdit", "TextEdit", "SpinBox"]:
		t.set_stylebox("normal", type, field)
		t.set_stylebox("focus", type, field_focus)
	t.set_stylebox("read_only", "TextEdit", field)
	t.set_color("font_placeholder_color", "LineEdit", Color(0.45, 0.48, 0.55))
	t.set_stylebox("normal", "OptionButton", box(CARD, 8, pad, BORDER))
	t.set_stylebox("hover", "OptionButton", box(CARD_HOVER, 8, pad, BORDER.lightened(0.15)))
	t.set_stylebox("pressed", "OptionButton", box(CARD_HOVER, 8, pad, ACCENT.darkened(0.3)))
	t.set_stylebox("focus", "OptionButton", StyleBoxEmpty.new())
	t.set_stylebox("panel", "PopupMenu", box(CARD, 8, Vector4(6, 6, 6, 6), BORDER))
	t.set_stylebox("hover", "PopupMenu", box(ACCENT.darkened(0.6), 6, Vector4.ZERO))
	t.set_stylebox("panel", "TooltipPanel", box(Color("#232836"), 6, Vector4(10, 6, 10, 6), BORDER))
	t.set_color("font_color", "TooltipLabel", TEXT)
	var list := box(FIELD, 10, Vector4(4, 4, 4, 4), BORDER)
	t.set_stylebox("panel", "Tree", list)
	t.set_stylebox("focus", "Tree", StyleBoxEmpty.new())
	t.set_stylebox("panel", "ItemList", list)
	t.set_stylebox("focus", "ItemList", StyleBoxEmpty.new())
	for type in ["Tree", "ItemList"]:
		t.set_stylebox("selected", type, box(ACCENT.darkened(0.7), 6, Vector4.ZERO, ACCENT.darkened(0.45)))
		t.set_stylebox("selected_focus", type, box(ACCENT.darkened(0.7), 6, Vector4.ZERO, ACCENT.darkened(0.45)))
		t.set_stylebox("hovered", type, box(Color(1, 1, 1, 0.04), 6, Vector4.ZERO))
		t.set_stylebox("cursor", type, box(ACCENT.darkened(0.7), 6, Vector4.ZERO, ACCENT.darkened(0.45)))
		t.set_stylebox("cursor_unfocused", type, box(ACCENT.darkened(0.7), 6, Vector4.ZERO, ACCENT.darkened(0.45)))
		t.set_color("font_color", type, TEXT)
		t.set_color("font_selected_color", type, Color.WHITE)
	t.set_stylebox("hover", "Tree", box(Color(1, 1, 1, 0.04), 6, Vector4.ZERO))
	t.set_stylebox("hovered", "Tree", box(Color(1, 1, 1, 0.04), 6, Vector4.ZERO))
	t.set_color("title_button_color", "Tree", MUTED)
	t.set_font("title_button_font", "Tree", font(600))
	t.set_font_size("title_button_font_size", "Tree", 12)
	t.set_stylebox("title_button_normal", "Tree", box(FIELD, 0, Vector4(6, 6, 6, 6)))
	t.set_stylebox("title_button_hover", "Tree", box(FIELD, 0, Vector4(6, 6, 6, 6)))
	t.set_stylebox("title_button_pressed", "Tree", box(FIELD, 0, Vector4(6, 6, 6, 6)))
	t.set_color("guide_color", "Tree", Color(1, 1, 1, 0.04))
	t.set_constant("v_separation", "Tree", 6)
	t.set_constant("draw_guides", "Tree", 1)
	t.set_stylebox("background", "ProgressBar", box(Color(1, 1, 1, 0.06), 3, Vector4.ZERO))
	t.set_stylebox("fill", "ProgressBar", box(ACCENT, 3, Vector4.ZERO))
	var grabber := box(Color(1, 1, 1, 0.12), 4, Vector4.ZERO)
	for type in ["VScrollBar", "HScrollBar"]:
		t.set_stylebox("scroll", type, box(Color(0, 0, 0, 0), 4, Vector4(3, 3, 3, 3)))
		t.set_stylebox("grabber", type, grabber)
		t.set_stylebox("grabber_highlight", type, box(Color(1, 1, 1, 0.2), 4, Vector4.ZERO))
		t.set_stylebox("grabber_pressed", type, box(Color(1, 1, 1, 0.25), 4, Vector4.ZERO))
	t.set_stylebox("slider", "HSlider", box(Color(1, 1, 1, 0.1), 2, Vector4(0, 2, 0, 2)))
	t.set_stylebox("grabber_area", "HSlider", box(ACCENT.darkened(0.2), 2, Vector4(0, 2, 0, 2)))
	t.set_stylebox("grabber_area_highlight", "HSlider", box(ACCENT, 2, Vector4(0, 2, 0, 2)))
	t.set_constant("separation", "HSplitContainer", 1)
	t.set_constant("separation", "VSplitContainer", 1)
	t.set_stylebox("split_bar_background", "HSplitContainer", box(BORDER, 0, Vector4.ZERO))
	t.set_stylebox("split_bar_background", "VSplitContainer", box(BORDER, 0, Vector4.ZERO))
	t.set_stylebox("panel", "Window", box(PANEL, 12, Vector4(20, 18, 20, 18)))
	# an embedded window's frame, its title bar included: drawn around it
	var frame := box(PANEL, 12, Vector4.ZERO, BORDER)
	frame.expand_margin_left = 1
	frame.expand_margin_right = 1
	frame.expand_margin_bottom = 1
	frame.expand_margin_top = 36
	frame.shadow_color = Color(0, 0, 0, 0.45)
	frame.shadow_size = 24
	t.set_stylebox("embedded_border", "Window", frame)
	t.set_stylebox("embedded_unfocused_border", "Window", frame)
	t.set_constant("title_height", "Window", 36)
	t.set_color("title_color", "Window", TEXT)
	t.set_font("title_font", "Window", font(600))
	t.set_color("separator", "HSeparator", BORDER)
	t.set_stylebox("separator", "HSeparator", box(BORDER, 0, Vector4.ZERO))
	t.set_stylebox("separator", "VSeparator", box(BORDER, 0, Vector4.ZERO))
	t.set_stylebox("normal", "RichTextLabel", StyleBoxEmpty.new())
	return t
