#include "../builder.h"

namespace scenes::detail
{
	static object translation(object h, const transform& t) { return std::make_shared<translate>(h, t.v); }
	static object scaling(object h, const transform& t) { return std::make_shared<scale>(h, t.v); }
	static object rotation(object h, const transform& t) { return std::make_shared<rotate>(h, t.v, t.angle); }

	static vec3 triple(scope& env, const node& n, size_t start, bool uniform = false)
	{
		if (n.args.size() == start + 3)
			return {env.read(n, "float", start).numbers.x, env.read(n, "float", start + 1).numbers.x,
				env.read(n, "float", start + 2).numbers.x};
		const auto v = env.read(n, {}, start);
		if (v.kind == "vec3") return v.numbers;
		if (uniform && v.kind == "float") return v.numbers.x * vec3(1, 1, 1);
		n.fail("expected three components or a vector");
	}

	static transform offset(scope& env, const node& n, branch& graph)
	{
		const auto v = triple(env, n, 0);
		graph.add(n.key + " " + format(v));
		return {v, 0, translation};
	}

	static transform resize(scope& env, const node& n, branch& graph)
	{
		const vec3 v = triple(env, n, 0, true);
		if (v.x == 0 || v.y == 0 || v.z == 0) n.fail("scale cannot be zero");
		graph.add(n.key + " " + format(v));
		return {v, 0, scaling};
	}

	static transform turn(scope& env, const node& n, branch& graph)
	{
		const vec3 axis = triple(env, n, 1);
		if (axis.length_sqr() == 0) n.fail("rotation axis cannot be zero");
		const auto angle = env.read(n, "float");
		graph.add(n.key + " " + angle.describe() + " deg " + format(axis));
		return {axis, angle.numbers.x, rotation};
	}

	struct operation { const char* key; transform (*read)(scope&, const node&, branch&); };
	static constexpr operation operations[] = {
		{"Translate", offset}, {"Scale", resize}, {"Rotate", turn}
	};
	static constexpr auto fields = syntax::directives(operations, repeated);
	const schema transform_fields = fields;

	void append_transforms(scope& env, const node& n, transforms& stack, branch& graph)
	{
		for (const auto& child : n.children)
			if (auto op = syntax::find_entry(operations, child.key))
				stack.push_back(op->read(env, child, graph));
	}

	object transformed(object h, const transforms& stack)
	{
		// M = parent * T * S * R. Apply the innermost transform to the leaf first.
		for (auto it = stack.rbegin(); it != stack.rend(); ++it)
			h = it->apply(h, *it);
		return h;
	}
}
