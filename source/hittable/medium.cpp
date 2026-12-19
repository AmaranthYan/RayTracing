#include "medium.h"

bool medium::hit(const ray& r, double t_min, double t_max, hit_result& res) const
{
	if (!boundary || max_density <= 0.0 || t_min >= t_max) return false;

	const double step_scale = inv_density / r.dir().length();
	constexpr double infinity = std::numeric_limits<double>::infinity();
	double start = t_min;
	double cursor = t_min;
	hit_result crossing;

	// An exit beyond the closest surface still tells us that the ray was inside.
	// If the first crossing is an exit, the occupied interval starts at t_min.
	while (boundary->hit(r, cursor, infinity, crossing))
	{
		if (vec3::is_back(r.dir(), crossing.norm))
		{
			const double end = std::min(t_max, crossing.frac);
			// Exponential free paths are memoryless, so restart at each occupied interval.
			double t = start;
			for (;;)
			{
				t -= step_scale * std::log1p(-drand());
				if (t >= end) break;

				const vec3 pos = r.pos(t);
				const double local_density = density(pos);
				if (local_density >= max_density || local_density > drand() * max_density)
				{
					res = hit_result{};
					res.frac = t;
					res.pos = pos;
					res.mat = phase;
					return true;
				}
			}
		}

		if (crossing.frac >= t_max) break;
		start = crossing.frac;
		cursor = std::nextafter(crossing.frac, infinity);
	}
	return false;
}
