#include "../builder.h"
#include "../../hittable/medium.h"

namespace scenes::detail
{
	struct medium_input
	{
		const properties& fields;
		const geometry& boundary;
		const transforms& stack;
		branch& graph;
	};

	static object uniform(const medium_input& input)
	{
		const auto& p = input.fields;
		return std::make_shared<uniform_medium>(input.boundary.world, p.number("density"), p.pigment("albedo"));
	}

	static object perlin_worley(const medium_input& input, const properties& noise)
	{
		const double freq = noise.number("frequency"), coverage = noise.number("coverage");
		if (freq <= 0 || coverage < 0 || coverage > 1)
			noise.source.fail("expected positive frequency and coverage in [0 1]");
		const std::string space = noise.has("space") ? noise.get("space").text : "world";
		if (space != "world" && space != "local") noise.source.fail("space must be world or local");
		input.graph.add("Noise perlin_worley (" + space + ")");

		// World-space noise transforms just the boundary, as in the original demo.
		const auto& p = input.fields;
		auto h = std::make_shared<cloud<perlin_256, worley_256>>(
			space == "world" ? input.boundary.world : input.boundary.local,
			p.number("density"), p.pigment("albedo"), perlin(), worley(), freq, coverage);
		if (auto fade = p.source.find("HeightFade"))
		{
			static constexpr field fade_fields[] = {{"min", "float"}, {"max", "float"}, {"distance", "float"}};
			const properties f(p.env, *fade, {fade_fields});
			const double lo = f.number("min"), hi = f.number("max"), d = f.number("distance");
			if (lo > hi || d <= 0) fade->fail("invalid height interval or fade distance");
			h->set_height_fading(lo, hi, d);
			input.graph.add("HeightFade " + format({lo, hi, d}));
		}
		return space == "world" ? h : transformed(h, input.stack);
	}

	static object clouds(const medium_input& input)
	{
		static constexpr field noise_fields[] = {
			{"frequency", "float"}, {"coverage", "float"}, {"space", "keyword", optional}
		};
		static constexpr handler<object (*)(const medium_input&, const properties&)> noises[] = {
			{"perlin_worley", noise_fields, perlin_worley}
		};
		const auto& n = input.fields.source.require("Noise");
		const auto& entry = lookup(noises, n, n.type, "noise type");
		return entry.build(input, {input.fields.env, n, {entry.fields}});
	}

	object loader::volume(scope& env, const node& n, const transforms& stack, branch& graph)
	{
		static constexpr field common[] = {{"albedo", "pigment"}, {"density", "float"}, {"Boundary"}};
		static constexpr field cloud_fields[] = {{"Noise"}, {"HeightFade", nullptr, optional}};
		static constexpr handler<object (*)(const medium_input&)> media[] = {
			{"uniform", {}, uniform}, {"cloud", cloud_fields, clouds}
		};
		const auto& entry = lookup(media, n, n.type, "medium");
		const properties p(env, n, {common, entry.fields, transform_fields, proxy_field});
		if (p.number("density") <= 0) n.fail("density must be positive");
		graph.label += " density " + p.get("density").describe();
		const auto& b = n.require("Boundary");
		auto boundary = primitive(env, b, stack, graph.add("Boundary " + b.type));
		return entry.build({p, boundary, stack, graph});
	}
}
