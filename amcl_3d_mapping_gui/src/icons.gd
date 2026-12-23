## Line icons, drawn from SVG at run time (no import step).
class_name Icons
extends RefCounted

const PATHS := {
	"logo": '<path d="M9 4 3 6v14l6-2 6 2 6-2V4l-6 2z"/><path d="M9 4v14M15 6v14"/>',
	"folder": '<path d="M3 7.5A2.5 2.5 0 0 1 5.5 5H9l2 2h7.5A2.5 2.5 0 0 1 21 9.5v7a2.5 2.5 0 0 1-2.5 2.5h-13A2.5 2.5 0 0 1 3 16.5z"/>',
	"refresh": '<path d="M20 12a8 8 0 1 1-2.34-5.66"/><path d="M20 4v5h-5"/>',
	"settings": '<path d="M4 7h9M17 7h3M4 17h3M11 17h9"/><circle cx="15" cy="7" r="2"/><circle cx="9" cy="17" r="2"/>',
	"layers": '<path d="M12 3 2 8.5l10 5.5 10-5.5z"/><path d="m2 15.5 10 5.5 10-5.5"/>',
	"fit": '<path d="M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5"/>',
	"top": '<path d="M12 3.5 18.5 20 12 16.5 5.5 20z"/>',
	"stop": '<rect x="6.5" y="6.5" width="11" height="11" rx="2"/>',
	"chevron_down": '<path d="m6 9 6 6 6-6"/>',
	"chevron_up": '<path d="m6 15 6-6 6 6"/>',
	"warning": '<path d="M12 4 2.5 20h19z"/><path d="M12 10v4.5M12 17.2v.1"/>',
	"open": '<path d="M14 4h6v6M20 4l-9 9"/><path d="M19 14v4.5a1.5 1.5 0 0 1-1.5 1.5h-12A1.5 1.5 0 0 1 4 18.5v-12A1.5 1.5 0 0 1 5.5 5H10"/>',
	"trash": '<path d="M4.5 7h15M10 4h4M6.5 7l1 12.5h9l1-12.5M10.5 10.5v6M13.5 10.5v6"/>',
	"box": '<rect x="4" y="4" width="16" height="16" rx="4"/>',
	"box_checked": '<rect x="4" y="4" width="16" height="16" rx="4" fill="#4cc9f0" stroke="#4cc9f0"/><path d="m8 12.2 2.8 2.8L16 9.6" stroke="#06131a" stroke-width="2.2"/>',
}

static var _cache := {}


## The icon `name` at `size` px (logical), in `color`.
static func get_icon(name: String, color := Style.TEXT_DIM, size := 18) -> Texture2D:
	var key := "%s %s %d" % [name, color.to_html(), size]
	if _cache.has(key):
		return _cache[key]
	var svg := '<svg xmlns="http://www.w3.org/2000/svg" width="24" height="24" viewBox="0 0 24 24" fill="none" stroke="#%s" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round">%s</svg>' % [
		color.to_html(false), PATHS[name]]
	var image := Image.new()
	image.load_svg_from_string(svg, size / 24.0)
	var texture := ImageTexture.create_from_image(image)
	_cache[key] = texture
	return texture
