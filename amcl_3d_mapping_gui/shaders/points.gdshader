// Points of a map: coloured by height (turbo), or one colour; the map frame is z up.
shader_type spatial;
render_mode unshaded, cull_disabled;

uniform float point_size = 2.0;
uniform int mode = 0;  // 0: height, 1: colour
uniform vec4 color : source_color = vec4(0.8, 0.8, 0.8, 1.0);
uniform float z_min = -5.0;
uniform float z_max = 30.0;
uniform float dim = 0.0;  // mixed toward the background (a map in the back)

varying float height;

// Google's turbo colour map, polynomial approximation
vec3 turbo(float t) {
	t = clamp(t, 0.0, 1.0);
	const vec4 kr = vec4(0.13572138, 4.61539260, -42.66032258, 132.13108234);
	const vec4 kg = vec4(0.09140261, 2.19418839, 4.84296658, -14.18503333);
	const vec4 kb = vec4(0.10667330, 12.64194608, -60.58204836, 110.36276771);
	const vec2 kr2 = vec2(-152.94239396, 59.28637943);
	const vec2 kg2 = vec2(4.27729857, 2.82956604);
	const vec2 kb2 = vec2(-89.90310912, 27.34824973);
	vec4 v4 = vec4(1.0, t, t * t, t * t * t);
	vec2 v2 = v4.zw * v4.z;
	return vec3(dot(v4, kr) + dot(v2, kr2), dot(v4, kg) + dot(v2, kg2), dot(v4, kb) + dot(v2, kb2));
}

void vertex() {
	height = VERTEX.z;
	POINT_SIZE = point_size;
}

void fragment() {
	vec3 c = mode == 0 ? turbo((height - z_min) / max(z_max - z_min, 0.1)) : color.rgb;
	ALBEDO = mix(c, vec3(0.08, 0.09, 0.11), dim);
}
