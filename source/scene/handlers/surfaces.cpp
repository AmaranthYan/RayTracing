#include "../resources.h"
#include "../../material/glossy.h"

namespace scenes::detail
{
	using std::make_shared;
	using surface = std::shared_ptr<material>;
	using pattern = std::shared_ptr<texture>;

	static pattern image(const properties& p)
	{
		const auto path = p.env.asset_path(p.get("file").text);
		auto result = make_shared<image_texture>(path.string().c_str());
		if (!result->loaded()) p.source.fail("cannot load image " + path.generic_string());
		return result;
	}

	static pattern checker(const properties& p)
	{
		return make_shared<checker_texture>(p.pigment("even"), p.pigment("odd"), p.vector("scale"));
	}

	static pattern marble(const properties& p)
	{
		return make_shared<noise_texture<perlin_256>>(perlin(), p.vector("scale"), p.number("turbulence"));
	}

	static pattern solid(const properties& p)
	{
		return make_shared<solid_color>(p.vector("color"));
	}

	value make_texture(scope& env, const node& n)
	{
		static constexpr field image_fields[] = {{"file", "string"}};
		static constexpr field checker_fields[] = {{"even", "pigment"}, {"odd", "pigment"}, {"scale", "vec3"}};
		static constexpr field perlin_fields[] = {{"scale", "vec3"}, {"turbulence", "float"}};
		static constexpr field solid_fields[] = {{"color", "color"}};

		static constexpr handler<pattern (*)(const properties&)> textures[] = {
			{"image",   image_fields,   image},
			{"checker", checker_fields, checker},
			{"perlin",  perlin_fields,  marble},
			{"solid",   solid_fields,   solid}
		};
		const auto& entry = lookup(textures, n, n.type, "texture type");
		return {{"texture", n.name}, nullptr, entry.build({env, n, {entry.fields}})};
	}

	static surface diffuse(const properties& p)
	{
		return make_shared<lambertian>(p.pigment("albedo"));
	}

	static surface light(const properties& p)
	{
		return make_shared<diffuse_light>(p.pigment("emission"));
	}

	static surface glass(const properties& p)
	{
		const double ior = p.number("ior");
		if (ior <= 0) p.source.fail("ior must be positive");
		return make_shared<dielectric>(ior, p.has("absorption") ? p.vector("absorption") : vec3());
	}

	static surface metallic(const properties& p)
	{
		const double fuzz = p.has("fuzz") ? p.number("fuzz") : 0;
		if (fuzz < 0 || fuzz > 1) p.source.fail("fuzz must be in [0 1]");
		return make_shared<metal>(p.pigment("albedo"), fuzz);
	}

	static surface glossy_surface(const properties& p)
	{
		const double rough = p.number("roughness"), metallic = p.number("metallic");
		const double refractive = p.number("refractive");
		if (rough < 0 || rough > 1 || metallic < 0 || metallic > 1 || refractive <= -1)
			p.source.fail("roughness and metallic must be in [0 1], refractive must exceed -1");
		return make_shared<glossy>(p.pigment("albedo"), rough, metallic, refractive);
	}

	value make_material(scope& env, const node& n)
	{
		static constexpr field diffuse_fields[] = {{"albedo", "pigment"}};
		static constexpr field light_fields[] = {{"emission", "pigment"}};
		static constexpr field glass_fields[] = {{"ior", "float"}, {"absorption", "color", optional}};
		static constexpr field metal_fields[] = {{"albedo", "pigment"}, {"fuzz", "float", optional}};
		static constexpr field glossy_fields[] = {
			{"albedo", "pigment"}, {"roughness", "float"}, {"metallic", "float"}, {"refractive", "float"}
		};

		static constexpr handler<surface (*)(const properties&)> materials[] = {
			{"lambertian",    diffuse_fields, diffuse},
			{"diffuse_light", light_fields,   light},
			{"dielectric",    glass_fields,   glass},
			{"metal",         metal_fields,   metallic},
			{"glossy",        glossy_fields,  glossy_surface}
		};
		const auto& entry = lookup(materials, n, n.type, "material type");
		return {{"material", n.name}, entry.build({env, n, {entry.fields}})};
	}
}
