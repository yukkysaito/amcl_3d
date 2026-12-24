## Finalizes the draft drives (autoware_map_database freeze), optionally with what they saw inside
## the finalized area (freeze update=true).
class_name FinalizeDialog
extends ConfirmationDialog

signal finalize(update: bool)

var _text := Label.new()
var _warning := PanelContainer.new()
var _warning_text := Label.new()
var _update := CheckBox.new()
var _update_note: Label


func _init() -> void:
	title = "Finalize the drafts"
	ok_button_text = "Finalize"
	min_size = Vector2i(640, 0)
	var box := VBoxContainer.new()
	box.add_theme_constant_override("separation", 8)
	add_child(box)
	_text.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_text.custom_minimum_size = Vector2(600, 0)
	_text.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	box.add_child(_text)
	# the drafts that look wrong: a warning, before it cannot be undone
	_warning.add_theme_stylebox_override("panel", Style.box(Color(Style.BAD, 0.12), 8, Vector4(12, 10, 12, 10), Color(Style.BAD, 0.5)))
	var row := HBoxContainer.new()
	row.add_theme_constant_override("separation", 10)
	var icon := TextureRect.new()
	icon.texture = Icons.get_icon("warning", Style.BAD, 20)
	icon.size_flags_vertical = Control.SIZE_SHRINK_BEGIN
	row.add_child(icon)
	_warning_text.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_warning_text.custom_minimum_size = Vector2(560, 0)
	_warning_text.auto_translate_mode = Node.AUTO_TRANSLATE_MODE_DISABLED
	_warning_text.add_theme_color_override("font_color", Style.BAD.lightened(0.3))
	row.add_child(_warning_text)
	_warning.add_child(row)
	box.add_child(_warning)
	_update.theme_type_variation = "FlatCheckBox"
	_update.text = "Also update the finalized area where these drives saw it change"
	box.add_child(_update)
	_update_note = Style.note(
		"On: the finalized tiles they reach are rewritten with what they saw (a building gone, a new wall). " +
		"Off: the finalized area stays as it is, and their points inside it are not written.")
	_update_note.custom_minimum_size = Vector2(600, 0)
	box.add_child(_update_note)
	confirmed.connect(func() -> void: finalize.emit(_update.button_pressed))


func open(model: MapDatabaseModel) -> void:
	var drafts := model.sessions.filter(func(s: MapDatabaseModel.Session) -> bool: return not s.frozen)
	var names := PackedStringArray(drafts.map(func(s: MapDatabaseModel.Session) -> String: return s.name))
	_text.text = tr("Finalize %d draft drives: %s.") % [drafts.size(), ", ".join(names)] + "\n" + tr(
		"They are fixed where they are and become the base that later drives are joined to. This cannot be undone.")
	var suspect := model.suspect_drafts()
	_warning.visible = not suspect.is_empty()
	if not suspect.is_empty():
		var lines := PackedStringArray()
		for s in suspect:
			lines.append(tr("%s: %.2f m horizontal, %.2f m vertical") % [s.name, s.horizontal_median, s.vertical_median])
		_warning_text.text = tr("These drafts are off from their bags' localization by more than %.1f m (medians):") % Style.SUSPECT_ERROR + \
			"\n" + "\n".join(lines) + "\n" + tr("Check them in the view (path colour: Error) before finalizing.")
	get_ok_button().theme_type_variation = "PrimaryButton"
	var has_finalized := model.frozen_num() > 0
	_update.visible = has_finalized
	_update_note.visible = has_finalized
	_update.button_pressed = false
	reset_size()
	popup_centered()
