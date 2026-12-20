#pragma once

#include "vec3.h"
#include "../hittable/hittable.h"
#include "../3d/onb.h"
#include <algorithm>

struct direction_sample
{
	vec3 direction;
	double probability;
};

class pdf
{
public:
	virtual ~pdf() = default;

	virtual double value(const vec3& dir, double tm) const = 0;
	virtual vec3 generate(double tm) const = 0;

	direction_sample sample(double tm) const
	{
		const auto direction = generate(tm);
		return {direction, value(direction, tm)};
	}
};

class cos_pdf : public pdf
{
public:
	cos_pdf(const vec3& n) : ortho(n) {}

	virtual double value(const vec3& dir, double tm) const override
	{
		const auto cos = vec3::dot(ortho.w, vec3::unit(dir));
		return cos < 0.0 ? 0.0 : cos / M_PI;
	}

	virtual vec3 generate(double tm) const override
	{
		return ortho.local(cos_pdf::random_cos_direction());
	}

private:
	static __forceinline vec3 random_cos_direction();

	onb ortho;
};

__forceinline vec3 cos_pdf::random_cos_direction()
{
	const auto r1 = drand();
	const auto r2 = drand();
	const auto phi = 2.0 * M_PI * r1;
	const auto sin_theta = sqrt(r2);
	const auto cos_theta = sqrt(1.0 - r2);

	return vec3
	{
		cos(phi) * sin_theta,
		sin(phi) * sin_theta,
		cos_theta
	};
}

class uniform_pdf : public pdf
{
public:
	virtual double value(const vec3& dir, double tm) const override
	{
		return 1.0 / (4.0 * M_PI);
	}

	virtual vec3 generate(double tm) const override
	{
		return vec3::random_unit_vector();
	}
};

class ggx_pdf : public pdf
{
public:
	ggx_pdf(const vec3& n, const vec3& v, double a) : ortho(n), view(vec3::unit(v)), alpha_sqr(a * a) {}

	// Trowbridge-Reitz normal distribution shared by the sampler and the glossy BRDF.
	static double normal_distribution(double hn, double alpha_sqr)
	{
		if (hn <= 0.0) return 0.0;
		const double den = (alpha_sqr - 1.0) * hn * hn + 1.0;
		return alpha_sqr / (M_PI * den * den);
	}

	virtual double value(const vec3& dir, double tm) const override
	{
		const vec3 half = vec3::unit(view + vec3::unit(dir));
		const double hn = vec3::dot(half, ortho.w);
		// Convert the projected half-vector density to a reflected direction density.
		const double pdf_h = normal_distribution(hn, alpha_sqr) * hn;
		return std::max(0.0, pdf_h / (4.0 * vec3::dot(view, half)));
	}

	virtual vec3 generate(double tm) const override
	{
		return reflect(-view, ortho.local(random_half_vector(alpha_sqr)));
	}

private:
	static __forceinline vec3 random_half_vector(double aa);

	onb ortho;
	vec3 view;
	double alpha_sqr;
};

__forceinline vec3 ggx_pdf::random_half_vector(double aa)
{
	const auto r1 = drand();
	const auto r2 = drand();
	const auto phi = 2.0 * M_PI * r1;
	const auto cos_theta = sqrt((1.0 - r2) / (r2 * (aa - 1.0) + 1.0));
	const auto sin_theta = sqrt(1.0 - cos_theta * cos_theta);

	return vec3
	{
		cos(phi) * sin_theta,
		sin(phi) * sin_theta,
		cos_theta
	};
}

// Both adapters borrow their inputs for the duration of a single bounce.
class hittable_pdf : public pdf
{
public:
	hittable_pdf(const vec3& o, const hittable& h) : origin(o), target(h) {}

	virtual double value(const vec3& dir, double tm) const override
	{
		return target.pdf(origin, dir, tm);
	}

	virtual vec3 generate(double tm) const override
	{
		return target.random(origin, tm);
	}

private:
	vec3 origin;
	const hittable& target;
};

class mix_pdf : public pdf
{
public:
	mix_pdf(const pdf& p0, const pdf& p1, double f) : first(p0), second(p1), frac(std::clamp(f, 0.0, 1.0)) {}

	virtual double value(const vec3& dir, double tm) const override
	{
		return frac * first.value(dir, tm) + (1.0 - frac) * second.value(dir, tm);
	}

	virtual vec3 generate(double tm) const override
	{
		return drand() < frac ? first.generate(tm) : second.generate(tm);
	}

private:
	const pdf& first;
	const pdf& second;
	double frac;
};
