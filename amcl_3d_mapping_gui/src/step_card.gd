## A step of the mapping as a card to click: its number, its title and what it does.
class_name StepCard
extends PanelContainer

signal pressed

var disabled := false:
	set(value):
		disabled = value
		mouse_default_cursor_shape = Control.CURSOR_ARROW if value else Control.CURSOR_POINTING_HAND
		modulate.a = 0.45 if value else 1.0
		_restyle()

var _primary: bool
var _hovered := false
var _badge := PanelContainer.new()
var _title := Label.new()
var _note: Label


func _init(number: String, title: String, note_text: String, primary := false) -> void:
	_primary = primary
	mouse_default_cursor_shape = Control.CURSOR_POINTING_HAND
	var row := HBoxContainer.new()
	row.add_theme_constant_override("separation", 12)
	add_child(row)
	var number_label := Style.label(number, 13, Style.TEXT, 700)
	number_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	number_label.vertical_alignment = VERTICAL_ALIGNMENT_CENTER
	number_label.custom_minimum_size = Vector2(26, 26)
	_badge.add_child(number_label)
	_badge.size_flags_vertical = Control.SIZE_SHRINK_BEGIN
	row.add_child(_badge)
	var text := VBoxContainer.new()
	text.add_theme_constant_override("separation", 2)
	text.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_title.text = title
	_title.add_theme_font_override("font", Style.font(600))
	_title.add_theme_font_size_override("font_size", 14)
	text.add_child(_title)
	_note = Style.note(note_text)
	text.add_child(_note)
	row.add_child(text)
	_ignore_mouse(row)
	mouse_entered.connect(func() -> void:
		_hovered = true
		_restyle())
	mouse_exited.connect(func() -> void:
		_hovered = false
		_restyle())
	_restyle()


func _gui_input(event: InputEvent) -> void:
	var button := event as InputEventMouseButton
	if button and button.button_index == MOUSE_BUTTON_LEFT and not button.pressed and not disabled:
		pressed.emit()
		accept_event()


func _restyle() -> void:
	var lit := _hovered and not disabled
	var border := Style.ACCENT.darkened(0.25) if lit else (Style.ACCENT.darkened(0.55) if _primary else Style.BORDER)
	add_theme_stylebox_override("panel", Style.box(Style.CARD_HOVER if lit else Style.CARD, 10, Vector4(12, 10, 14, 10), border))
	var badge := Style.ACCENT if _primary else Color(1, 1, 1, 0.08)
	_badge.add_theme_stylebox_override("panel", Style.box(badge, 13, Vector4.ZERO))
	var number: Label = _badge.get_child(0)
	number.add_theme_color_override("font_color", Color("#06131a") if _primary else Style.TEXT)


static func _ignore_mouse(node: Node) -> void:
	for child in node.get_children():
		if child is Control:
			(child as Control).mouse_filter = Control.MOUSE_FILTER_IGNORE
		_ignore_mouse(child)
	if node is Control and not node is StepCard:
		(node as Control).mouse_filter = Control.MOUSE_FILTER_IGNORE
