#pragma once

#include "vec3.h"
#include "../3d/onb.h"
#include "../hittable/hittable.h"
#include <algorithm>

// Place both overloads in the same namespace as the PDF data so sample() can find them.
#define PDF_VALUE(Type, data, direction) \
	inline double value([[maybe_unused]] const Type& data, [[maybe_unused]] const ::vec3& direction)
#define PDF_GENERATE(Type, data) \
	inline ::vec3 generate([[maybe_unused]] const Type& data)

struct direction_sample
{
	vec3 direction;
	double probability;
};

namespace pdf
{
	// Uniform sphere
	struct uniform {};

	PDF_VALUE(uniform, p, dir)
	{
		return 1.0 / (4.0 * M_PI);
	}

	PDF_GENERATE(uniform, p)
	{
		return vec3::random_unit_vector();
	}

	// Cosine-weighted hemisphere
	struct cosine { onb basis; };

	PDF_VALUE(cosine, p, dir)
	{
		const auto cosine_theta = vec3::dot(p.basis.w, vec3::unit(dir));
		return cosine_theta < 0.0 ? 0.0 : cosine_theta / M_PI;
	}

	PDF_GENERATE(cosine, p)
	{
		const auto phi = 2.0 * M_PI * drand();
		const auto r = drand();
		const auto sin_theta = sqrt(r);
		return p.basis.local(cos(phi) * sin_theta, sin(phi) * sin_theta, sqrt(1.0 - r));
	}

	// GGX reflection
	struct ggx
	{
		onb basis;
		vec3 view;
		double alpha_sqr;
	};

	// Trowbridge-Reitz normal distribution shared by the sampler and the glossy BRDF.
	inline double ggx_distribution(double hn, double alpha_sqr)
	{
		if (hn <= 0.0) return 0.0;
		const double den = (alpha_sqr - 1.0) * hn * hn + 1.0;
		return alpha_sqr / (M_PI * den * den);
	}

	PDF_VALUE(ggx, p, dir)
	{
		const vec3 half = vec3::unit(p.view + vec3::unit(dir));
		const double hn = vec3::dot(half, p.basis.w);
		// Convert the projected half-vector density to a reflected direction density.
		const double pdf_h = ggx_distribution(hn, p.alpha_sqr) * hn;
		return std::max(0.0, pdf_h / (4.0 * vec3::dot(p.view, half)));
	}

	PDF_GENERATE(ggx, p)
	{
		const auto phi = 2.0 * M_PI * drand();
		const auto r = drand();
		const auto cos_theta = sqrt((1.0 - r) / (r * (p.alpha_sqr - 1.0) + 1.0));
		const auto sin_theta = sqrt(1.0 - cos_theta * cos_theta);
		const auto half = p.basis.local(cos(phi) * sin_theta, sin(phi) * sin_theta, cos_theta);
		return reflect(-p.view, half);
	}

	// Sample the material alone or mix it with light targets.
	template<class Distribution>
	direction_sample sample(const Distribution& surface, double rate,
		const hittable* targets, const vec3& origin, double tm)
	{
		if (!targets)
		{
			const auto dir = generate(surface);
			return {dir, value(surface, dir)};
		}

		// Whichever proposal generated the direction, evaluate the full mixture.
		const double weight = std::clamp(rate, 0.0, 1.0);
		const auto dir = drand() < weight ? generate(surface) : targets->random(origin, tm);
		return {dir, weight * value(surface, dir) + (1.0 - weight) * targets->pdf(origin, dir, tm)};
	}
}
