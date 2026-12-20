#pragma once

#include "../hittable/hittable.h"
#include <filesystem>
#include <optional>
#include <set>
#include <string>

namespace scenes
{
	struct render_overrides
	{
		struct size { int width, height; };
		std::optional<size> resolution;
		std::optional<int> samples, max_depth;
	};

	struct scene
	{
		unsigned width, height;
		int samples, max_depth;
		vec3 background;

		vec3 position, look_at, up;
		double vfov, aperture, focus_distance;
		double shutter_open, shutter_close;

		std::shared_ptr<hittable_list> world;
		std::shared_ptr<hittable_list> targets; // null when importance sampling is disabled
		std::set<std::filesystem::path> inputs; // Root, prefabs, meshes and images used by this load.
		std::string graph;
	};

	// Render overrides apply only after validating the root's required settings.
	scene load(const std::filesystem::path& file, const render_overrides& overrides = {});
}
