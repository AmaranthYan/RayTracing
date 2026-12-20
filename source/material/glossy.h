#pragma once

#include "material.h"

// Cook-Torrance BRDF model was from http://www.codinglabs.net/article_physically_based_rendering_cook_torrance.aspx
// though I believe the article mistook roughness as alpha, and the last part about importance sampling is wrong,
// should convert pdf(vec_h) to pdf(vec_i) and also need not multiply by sin(theta_i) at the end, as the variable of the Monte Carlo integration is omega_i
// so I took the GGX sampling from https://agraphicsguynotes.com/posts/sample_microfacet_brdf/

// v = view direction = unit(-ray direction)
// i = incident direction = unit(scattered direction)
// h = half vector of view/incident
// n = macro normal of the surface
class glossy : public material
{
public:
	glossy() : albedo(), roughness_metallic_refractive() {}
	glossy(const std::shared_ptr<texture>& a, const std::shared_ptr<texture>& r_m_ri) : albedo(a), roughness_metallic_refractive(r_m_ri) {}
	glossy(const std::shared_ptr<texture>& a, double r, double m, double ri) : glossy(a, std::make_shared<solid_color>(vec3(r, m, ri))) {}
	glossy(const vec3& a, double r, double m, double ri) : glossy(std::make_shared<solid_color>(a), std::make_shared<solid_color>(vec3(r, m, ri))) {}

	virtual bool scatter(const ray& r, const hit_result& hit, scatter_record& scatt) const override;
	virtual vec3 brdf_cos(const ray& r, const hit_result& hit, const ray& scatt) const override;
	
	static __forceinline double rough_to_alpha(double r)
	{
		// Disney Smith GGX alpha = (0.5 + roughness / 2.0) ^ 2
		return 0.25 * (1.0 + r) * (1.0 + r);
	}

	static __forceinline vec3 fresnel(const vec3& v, const vec3& h, double ri, const vec3& a, double m); // Fresnel function
	static __forceinline double distribution(const vec3& h, const vec3& n, double aa); // normal Distribution function
	static __forceinline double geometry(double vn, double in, double aa);

private:
	std::shared_ptr<texture> albedo;
	// R channel = roughness, G channel = metallic, B channel = refractive index - 1
	std::shared_ptr<texture> roughness_metallic_refractive;
};

__forceinline vec3 glossy::fresnel(const vec3& v, const vec3& h, double ri, const vec3& a, double m)
{
	const auto vh = vec3::dot(v, h);
	if (vh > 0.0)
	{
		// Metallic interpolates between neutral dielectric F0 and the metal's base color.
		double f0 = (1.0 - ri) / (1.0 + ri);
		f0 *= f0;
		const vec3 r0 = (1.0 - m) * vec3(f0, f0, f0) + m * a;

		// Fresnel-Schlick approximation
		return r0 + vec3(1.0 - r0.r, 1.0 - r0.g, 1.0 - r0.b) * pow(1.0 - vh, 5);
	}
	return vec3(0.0, 0.0, 0.0);
}

__forceinline double glossy::distribution(const vec3& h, const vec3& n, double aa)
{
	return ggx_pdf::normal_distribution(vec3::dot(h, n), aa);
}

__forceinline double glossy::geometry(double vn, double in, double aa)
{
	// Separable Smith GGX uses the surface cosine of each direction.
	auto g1 = [aa](double cosine)
	{
		return 2.0 * cosine / (cosine + sqrt(aa + (1.0 - aa) * cosine * cosine));
	};
	return vn > 0.0 && in > 0.0 ? g1(vn) * g1(in) : 0.0;
}
