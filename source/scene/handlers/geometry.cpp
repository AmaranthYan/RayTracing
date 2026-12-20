#include "../builder.h"

namespace scenes::detail
{
	using std::make_shared;

	struct shape_input
	{
		const properties& fields;
		std::shared_ptr<material> surface;
		mesh_cache& meshes;
		branch& graph;
	};

	static constexpr field sphere_fields[] = {{"center", "vec3"}, {"radius", "float"}};
	static constexpr field box_fields[] = {{"min", "vec3"}, {"max", "vec3"}};

	static void validate_box(const node& n, const vec3& lo, const vec3& hi)
	{
		if (!(lo.x < hi.x && lo.y < hi.y && lo.z < hi.z))
			n.fail("min must be below max on every axis");
	}

	static object rectangle(const shape_input& input)
	{
		const auto& p = input.fields;
		const auto& mat = input.surface;
		const vec3 normal = p.vector("normal");
		const value c[] = {p.get("x"), p.get("y"), p.get("z")};
		int axis = -1;
		for (int i = 0; i < 3; ++i)
		{
			if (c[i].kind == "float" && std::abs(normal[i]) == 1 && axis < 0) axis = i;
			else if (c[i].kind != "vec2" || c[i].numbers.x >= c[i].numbers.y || normal[i] != 0)
				p.source.fail("rectangle requires one constant axis, two increasing intervals and an aligned unit normal");
		}
		if (axis < 0) p.source.fail("rectangle needs a constant axis");
		const auto u = c[(axis+1)%3].numbers, v = c[(axis+2)%3].numbers;
		const double d = c[axis].numbers.x;
		if (axis == 0) return make_shared<yz_rect>(u.x, u.y, v.x, v.y, d, normal.x > 0, mat);
		if (axis == 1) return make_shared<zx_rect>(u.x, u.y, v.x, v.y, d, normal.y > 0, mat);
		return make_shared<xy_rect>(u.x, u.y, v.x, v.y, d, normal.z > 0, mat);
	}

	static object ball(const shape_input& input)
	{
		const auto& p = input.fields;
		const double radius = p.number("radius");
		if (radius <= 0) p.source.fail("radius must be positive");
		return make_shared<sphere>(p.vector("center"), radius, input.surface);
	}

	static object moving_ball(const shape_input& input)
	{
		const auto& p = input.fields;
		const double radius = p.number("radius");
		const vec3 t = p.vector("time");
		if (radius <= 0 || t.x >= t.y) p.source.fail("expected positive radius and increasing time");
		return make_shared<moving_sphere>(p.vector("from"), p.vector("to"), t.x, t.y, radius, input.surface);
	}

	static object box(const shape_input& input)
	{
		const auto& p = input.fields;
		const vec3 lo = p.vector("min"), hi = p.vector("max");
		validate_box(p.source, lo, hi);
		return make_shared<aligned_box>(lo, hi, input.surface);
	}

	static object obj_mesh(const shape_input& input)
	{
		const auto& p = input.fields;
		const auto& name = p.get("file").text;
		const auto path = p.env.asset_path(name);
		input.graph.add("OBJ " + name + " (BVH)");
		auto& geometry = input.meshes[path];
		try
		{
			if (!geometry) geometry = make_shared<mesh>(path.string().c_str(), nullptr);
		}
		catch (const std::runtime_error& e) { p.source.fail(e.what()); }
		return make_shared<mesh>(*geometry, input.surface);
	}

	geometry loader::primitive(scope& env, const node& n, const transforms& stack, branch& graph)
	{
		static constexpr field moving_fields[] = {
			{"from", "vec3"}, {"to", "vec3"}, {"time", "vec2"}, {"radius", "float"}
		};
		static constexpr field rectangle_fields[] = {
			{"x", "coordinate"}, {"y", "coordinate"}, {"z", "coordinate"}, {"normal", "vec3"}
		};
		static constexpr field mesh_fields[] = {{"file", "string"}};
		static constexpr field surface_fields[] = {{"material", "material"}};
		static constexpr field sampling[] = {{"importance_sample", "bool", optional}};

		struct shape_type
		{
			const char* key;
			schema fields;
			object (*build)(const shape_input&);
			bool boundary;
			bool sampleable;
		};
		static constexpr shape_type shapes[] = {
			{"sphere",        sphere_fields,    ball,        true,  true},
			{"box",           box_fields,       box,         true,  true},
			{"mesh",          mesh_fields,      obj_mesh,    true,  false},
			{"moving_sphere", moving_fields,    moving_ball, false, true},
			{"rectangle",     rectangle_fields, rectangle,   false, true}
		};

		const auto& entry = lookup(shapes, n, n.type, "shape");
		const bool boundary = n.key == "Boundary";
		if (boundary && !entry.boundary) n.fail("expected a closed box, sphere or mesh");
		const auto p = boundary
			? properties(env, n, {entry.fields, transform_fields, sampling})
			: properties(env, n, {entry.fields, transform_fields, sampling, surface_fields, proxy_field});
		transforms local;
		std::shared_ptr<material> mat;
		if (boundary) append_transforms(env, n, local, graph);
		else
		{
			mat = p.get("material").surface;
			graph.label += " -> " + p.get("material").describe();
		}

		geometry g;
		g.local = transformed(entry.build({p, mat, meshes, graph}), local);
		g.world = transformed(g.local, stack);
		if (p.has("importance_sample") && p.get("importance_sample").text == "true")
		{
			if (!entry.sampleable) n.require("importance_sample").fail("use a SamplingProxy for a mesh");
			result.targets->add_hittable(g.world);
			graph.label += " [sample]";
		}
		return g;
	}

	object loader::shape(scope& env, const node& n, const transforms& stack, branch& graph)
	{
		return primitive(env, n, stack, graph).world;
	}

	static object sphere_proxy(const properties& p, branch& graph)
	{
		const vec3 center = p.vector("center");
		const auto& radius = p.get("radius");
		if (radius.numbers.x <= 0) p.source.fail("proxy radius must be positive");
		graph.add("SamplingProxy sphere " + format(center) + " radius " + radius.describe() + " [sample]");
		return make_shared<sphere>(center, radius.numbers.x);
	}

	static object box_proxy(const properties& p, branch& graph)
	{
		const vec3 lo = p.vector("min"), hi = p.vector("max");
		validate_box(p.source, lo, hi);
		graph.add("SamplingProxy box " + format(lo) + " to " + format(hi) + " [sample]");
		return make_shared<aligned_box>(lo, hi, nullptr);
	}

	void loader::proxy(scope& env, const node& n, const object& owner, branch& graph)
	{
		static constexpr handler<object (*)(const properties&, branch&)> proxies[] = {
			{"sphere", sphere_fields, sphere_proxy}, {"box", box_fields, box_proxy}
		};
		const auto& entry = lookup(proxies, n, n.type, "sampling proxy");
		aabb bounds;
		if (!owner->bounding_box(result.shutter_open, result.shutter_close, bounds))
			n.fail("cannot determine owner bounds");
		const properties p(env, n, {entry.fields}, &bounds);
		result.targets->add_hittable(entry.build(p, graph));
	}
}
