#include "../builder.h"
#include "../format.h"
#include <stdexcept>

namespace scenes::detail
{
	static bool valid_resolution(double width, double height)
	{
		// stb uses signed int lengths, including a filter byte for each scanline.
		return width >= 1 && height >= 1 && std::trunc(width) == width && std::trunc(height) == height &&
			(width * 3 + 1) * height <= INT_MAX;
	}

	static void render(scene& s, const properties& p, branch& graph, const render_overrides& overrides)
	{
		const auto& render = p.source;
		const vec3 dim = p.vector("resolution");
		if (!valid_resolution(dim.x, dim.y)) render.require("resolution").fail("invalid PNG dimensions");
		s.width = static_cast<unsigned>(dim.x);
		s.height = static_cast<unsigned>(dim.y);
		s.samples = static_cast<int>(p.number("samples"));
		s.max_depth = static_cast<int>(p.number("max_depth"));
		s.background = p.vector("background");
		if (s.samples <= 0) render.require("samples").fail("must be positive");
		if (s.max_depth <= 0) render.require("max_depth").fail("must be positive");

		if (overrides.resolution)
		{
			const auto [width, height] = *overrides.resolution;
			if (!valid_resolution(width, height)) throw std::invalid_argument("Invalid PNG dimensions for resolution override");
			s.width = width;
			s.height = height;
		}
		s.samples = overrides.samples.value_or(s.samples);
		s.max_depth = overrides.max_depth.value_or(s.max_depth);
		if (s.samples <= 0 || s.max_depth <= 0) throw std::invalid_argument("Samples and max depth must be positive");

		graph.add("Render " + std::to_string(s.width) + "x" + std::to_string(s.height) +
			", " + std::to_string(s.samples) + " samples, depth " + std::to_string(s.max_depth));
	}

	static void perspective(scene& s, const properties& p, branch& graph)
	{
		const auto& camera = p.source;
		s.position = p.vector("position");
		s.look_at = p.vector("look_at");
		s.up = p.vector("up");
		s.vfov = p.number("vfov");
		s.aperture = p.number("aperture");
		s.focus_distance = p.number("focus_distance");
		const vec3 times = p.vector("shutter");
		s.shutter_open = times.x;
		s.shutter_close = times.y;
		if (vec3::cross(s.position - s.look_at, s.up).near_zero()) camera.fail("degenerate view or up direction");
		if (s.vfov <= 0 || s.vfov >= SCENE_MAX_VFOV_DEGREES)
			camera.require("vfov").fail("must be between 0 and " + std::to_string(SCENE_MAX_VFOV_DEGREES) + " degrees");
		if (s.focus_distance <= 0) camera.require("focus_distance").fail("must be positive");
		if (s.aperture < 0) camera.require("aperture").fail("cannot be negative");
		if (s.shutter_open > s.shutter_close) camera.require("shutter").fail("close time precedes open time");

		graph.add("Camera perspective " + format(s.position) + " -> " + format(s.look_at));
	}

	void settings(scene& result, scope& env, const node& root, branch& graph, const render_overrides& overrides)
	{
		static constexpr field render_fields[] = {
			{"resolution", "vec2"}, {"samples", "int"}, {"max_depth", "int"}, {"background", "color"}
		};
		static constexpr field perspective_fields[] = {
			{"position", "vec3"}, {"look_at", "vec3"}, {"up", "vec3"}, {"vfov", "float"},
			{"aperture", "float"}, {"focus_distance", "float"}, {"shutter", "vec2"}
		};
		static constexpr handler<void (*)(scene&, const properties&, branch&)> cameras[] = {
			{"perspective", perspective_fields, perspective}
		};
		render(result, {env, root.require("Render"), {render_fields}}, graph, overrides);
		const auto& camera = root.require("Camera");
		const auto& entry = lookup(cameras, camera, camera.type, "camera type");
		entry.build(result, {env, camera, {entry.fields}}, graph);
	}
}
