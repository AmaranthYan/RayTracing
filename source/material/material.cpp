#include "material.h"

bool lambertian::scatter(const scatter_context& ctx, scatter_record& scatt) const
{
	if (vec3::is_back(ctx.incoming.dir(), ctx.hit.norm)) return false;
	return scatter_with_pdf(ctx, scatt, pdf::cosine{ctx.hit.norm});
}

vec3 lambertian::brdf_cos(const ray& r, const hit_result& hit, const ray& scatt) const
{
	auto cos_pi = vec3::dot(hit.norm, vec3::unit(scatt.dir())) / M_PI;
	if (cos_pi > 0.0)
	{
		// Lambert BRDF = A/Pi
		auto atten = this->albedo->sample(hit.u, hit.v, hit.pos) * cos_pi;
		return atten;
	}
	else
	{
		return vec3(0.0, 0.0, 0.0);
	}
}

bool metal::scatter(const scatter_context& ctx, scatter_record& scatt) const
{
	const auto& r = ctx.incoming;
	const auto& hit = ctx.hit;
	bool back = vec3::is_back(r.dir(), hit.norm);
	vec3 norm = back ? -hit.norm : hit.norm;

	auto udir = vec3::unit(r.dir());
	vec3 reflected = reflect(udir, norm);
	auto spec = ray(hit.pos, reflected + this->fuzz * vec3::random_unit_sphere(), r.tm());

	auto cos = fmin(-vec3::dot(udir, norm), 1.0);
	auto atten = metal::reflectance(cos, this->albedo->sample(hit.u, hit.v, hit.pos)); // use albedo as r0

	scatt = {spec, atten};
	return vec3::dot(spec.dir(), norm) > 0;
}

bool dielectric::scatter(const scatter_context& ctx, scatter_record& scatt) const
{
	const auto& r = ctx.incoming;
	const auto& hit = ctx.hit;
	bool back = vec3::is_back(r.dir(), hit.norm);
	vec3 norm = back ? -hit.norm : hit.norm;

	double refract_ratio = back ? this->ir : 1.0 / this->ir;

	auto udir = vec3::unit(r.dir());
	auto cos = fmin(-vec3::dot(udir, norm), 1.0);
	auto sin = sqrt(1.0 - cos * cos);
	bool no_refract = refract_ratio * sin > 1.0;

	vec3 ref;
	if (no_refract || dielectric::reflectance(cos, refract_ratio) > drand())
	{
		ref = reflect(udir, norm);
	}
	else
	{
		ref = refract(udir, norm, refract_ratio);

	}
	auto spec = ray(hit.pos, ref, r.tm());

	vec3 atten(1.0, 1.0, 1.0);
	if (back)
	{
		// absorption based on traveled distance of the ray inside dielectric
		auto dist = (hit.pos - r.ori()).length();
		atten = dielectric::absorption(absorb, dist);
	}

	scatt = {spec, atten};
	return true;
}

bool isotropic::scatter(const scatter_context& ctx, scatter_record& scatt) const
{
	return scatter_with_pdf(ctx, scatt, pdf::uniform{});
}

vec3 isotropic::brdf_cos(const ray& r, const hit_result& hit, const ray& scatt) const
{
	auto atten = albedo->sample(hit.u, hit.v, hit.pos);
	return atten / (4.0 * M_PI);
}
