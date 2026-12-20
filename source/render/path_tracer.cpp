#include "path_tracer.h"
#include "../material/material.h"
#include "../parallel/parallel_tracer.h"
#include <limits>
#include <stdexcept>

namespace renderer
{
	// All workers share the same read-only scene for the duration of one frame.
	struct path_tracer
	{
		const hittable& world;
		const hittable* targets;
		vec3 background;

		vec3 color(ray r, int depth) const;
	};

	vec3 path_tracer::color(ray r, int depth) const
	{
		vec3 radiance;
		vec3 throughput(1, 1, 1);
		for (int bounce = 0; bounce < depth; ++bounce)
		{
			hit_result hit;
			if (!world.hit(r, r.min_t(), std::numeric_limits<double>::infinity(), hit))
				return radiance + throughput * background;

			radiance += throughput * hit.mat->emit(r, hit);
			if (bounce + 1 == depth) break;
			scatter_record record{};
			if (!hit.mat->scatter({r, hit, targets}, record)) break;
			throughput *= record.weight;
			r = record.scattered;
		}
		return radiance;
	}

	image render(const scenes::scene& s, unsigned workers)
	{
		if (!s.world || s.samples <= 0 || s.max_depth <= 0)
			throw std::invalid_argument("Rendering requires a world, positive samples and positive depth");
		image result(s.width, s.height);
		const camera cam(s.position, s.look_at, s.up, s.vfov, double(s.width) / s.height, s.aperture, s.focus_distance);
		const path_tracer tracer{*s.world, s.targets.get(), s.background};
		parallel_tracer(workers).render(s.width, s.height, cam, s.shutter_open, s.shutter_close, s.samples,
			[&](const ray& r) { return tracer.color(r, s.max_depth); },
			[&](size_t index, vec3 color) { result.set_pixel(index, color); });
		return result;
	}
}
