#include "glossy.h"

bool glossy::scatter(const scatter_context& ctx, scatter_record& scatt) const
{
	const auto& hit = ctx.hit;
	if (vec3::is_back(ctx.incoming.dir(), hit.norm)) return false;

	const double rough = roughness_metallic_refractive->sample(hit.u, hit.v, hit.pos).r;
	const double alpha = rough_to_alpha(rough);
	const pdf::ggx surface{hit.norm, vec3::unit(-ctx.incoming.dir()), alpha * alpha};
	return scatter_with_pdf(ctx, scatt, surface, 1.0 - 0.5 * alpha);
}

vec3 glossy::brdf_cos(const ray& r, const hit_result& hit, const ray& scatt) const
{
	const vec3 view = vec3::unit(-r.dir());
	const vec3 incident = vec3::unit(scatt.dir());

	const double vn = vec3::dot(view, hit.norm);
	const double in = vec3::dot(incident, hit.norm);
	// both view and incident direction should be above the surface
	if (vn > 0.0 && in > 0.0)
	{
		const vec3 half = vec3::unit(view + incident);

		const auto rough_metal_refract = this->roughness_metallic_refractive->sample(hit.u, hit.v, hit.pos);
		const double rough = rough_metal_refract.r;
		const double metal = rough_metal_refract.g;
		const double refract = 1.0 + rough_metal_refract.b;

		const double alpha = glossy::rough_to_alpha(rough);
		const double aa = alpha * alpha;

		const vec3 color = this->albedo->sample(hit.u, hit.v, hit.pos);

		const auto f = glossy::fresnel(view, half, refract, color, metal); // also ks
		const auto d = pdf::ggx_distribution(vec3::dot(half, hit.norm), aa);
		const auto g = glossy::geometry(vn, in, aa);

		// metallic surface doesn't diffuse light hence the (1.0 - metal)
		const auto kd = vec3(1.0 - f.r, 1.0 - f.g, 1.0 - f.b) * (1.0 - metal);

		const auto diffuse = kd * color * in / M_PI;
		const auto specular = f * d * g / (4.0 * vn);
		return diffuse + specular;
	}
	return vec3(0.0, 0.0, 0.0);
}
