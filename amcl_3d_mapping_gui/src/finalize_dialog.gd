## Finalizes the draft drives (autoware_map_database freeze), optionally with what they saw inside
## the finalized area (freeze update=true).
class_name FinalizeDialog
extends ConfirmationDialog

signal finalize(update: bool)

var _text := Label.new()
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
	box.add_child(_text)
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
	var has_finalized := model.frozen_num() > 0
	_update.visible = has_finalized
	_update_note.visible = has_finalized
	_update.button_pressed = false
	reset_size()
	popup_centered()
