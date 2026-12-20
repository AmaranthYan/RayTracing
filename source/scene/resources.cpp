#include "resources.h"
#include "format.h"
#include <sstream>

namespace scenes::detail
{
	using std::make_shared;

	// The renderer's cloud and noise texture classes borrow their noise tables.
	const perlin_256& perlin() { static const perlin_256 p; return p; }
	const worley_256& worley() { static const worley_256 w; return w; }

	std::string value::describe() const
	{
		if (kind == "bool" || kind == "keyword") return text;
		if (kind == "string" || surface || tex) return "\"" + text + "\"";
		std::ostringstream out;
		if (kind == "float" || kind == "int") out << numbers.x;
		else
		{
			out << '[' << numbers.x << ' ' << numbers.y;
			if (kind != "vec2") out << ' ' << numbers.z;
			out << ']';
		}
		return out.str();
	}

	static literal scalar(double x) { return {"float", {}, {x, 0, 0}}; }
	static literal vector_value(vec3 v) { return {"vec3", {}, v}; }

	static literal property(const node& n, std::string name, const aabb& bounds)
	{
		struct dimensions { vec3 min, max, size, extent; };
		struct builtin { const char* key; literal (*read)(const dimensions&); };
		static constexpr builtin table[] = {
			{"bounds.min",        [](const dimensions& b) { return vector_value(b.min); }},
			{"bounds.max",        [](const dimensions& b) { return vector_value(b.max); }},
			{"bounds.center",     [](const dimensions& b) { return vector_value(b.min + b.extent); }},
			{"bounds.size",       [](const dimensions& b) { return vector_value(b.size); }},
			{"bounds.extent",     [](const dimensions& b) { return vector_value(b.extent); }},
			{"bounds.min_extent", [](const dimensions& b) { return scalar(std::min({b.extent.x, b.extent.y, b.extent.z})); }},
			{"bounds.max_extent", [](const dimensions& b) { return scalar(std::max({b.extent.x, b.extent.y, b.extent.z})); }},
			{"bounds.radius",     [](const dimensions& b) { return scalar(b.extent.length()); }}
		};

		int axis = -1;
		if (name.size() > 2 && name[name.size() - 2] == '.' && name.back() >= 'x' && name.back() <= 'z')
		{
			axis = name.back() - 'x';
			name.resize(name.size() - 2);
		}
		const vec3 size = bounds.maximum - bounds.minimum;
		auto v = lookup(table, n, name, "bounds property").read({bounds.minimum, bounds.maximum, size, size * 0.5});
		if (axis < 0) return v;
		if (v.kind != "vec3") n.fail("component lookup requires a vector bounds property");
		return scalar(v.numbers[axis]);
	}

	static value make_parameter(scope& env, const node& n)
	{
		if (n.args.empty()) n.fail("required parameter was not supplied");
		return env.read(n, n.type);
	}

	struct resource_handler
	{
		std::string_view key;
		value (*resolve)(scope&, const node&);
	};
	static constexpr resource_handler resources[] = {
		{"Parameter", make_parameter}, {"Material", make_material}, {"Texture", make_texture}
	};

	const node& scope::declaration(const node& src, const std::string& key, const std::string& name) const
	{
		for (const auto& n : file.children)
			if (n.key == key && n.name == name) return n;
		src.fail("unknown " + key + " \"" + name + "\"");
	}

	fs::path scope::asset_path(const fs::path& name) const
	{
		const auto path = fs::weakly_canonical(directory / name);
		inputs.insert(path);
		return path;
	}

	scope::scope(const node& root, const fs::path& path, scope* caller, const node& instance, std::set<fs::path>& files) :
		file(root), inputs(files), directory(path.parent_path())
	{
		inputs.insert(path);
		for (const auto& n : file.children)
		{
			if (n.key != "Parameter") continue;
			static constexpr std::string_view types[] = {
				"float", "int", "bool", "string", "vec2", "vec3", "color", "material", "texture"
			};
			if (std::find(std::begin(types), std::end(types), n.type) == std::end(types))
				n.fail("unknown parameter type " + n.type);
		}
		if (caller)
		{
			for (const auto& arg : instance.children)
			{
				if (arg.key != "Set") continue;
				const auto& param = declaration(arg, "Parameter", arg.name);
				cache.emplace(&param, resource_entry{caller->read(arg, param.type), 1});
			}
		}
		// Resolve all declarations, even unused names, to diagnose broken assets early.
		for (const auto& n : file.children)
			if (syntax::find_entry(resources, n.key)) resource(n);
	}

	value scope::resource(const node& n)
	{
		auto [it, inserted] = cache.try_emplace(&n);
		auto& entry = it->second;
		if (!inserted && !entry.depth) n.fail("circular resource reference");

		// A cached branch contributes its full length regardless of declaration order.
		if (dependency_depths.size() + (inserted ? 1u : entry.depth) > SCENE_MAX_RESOURCE_DEPTH)
			n.fail("resource nesting exceeds " + std::to_string(SCENE_MAX_RESOURCE_DEPTH) + " declarations");
		if (inserted)
		{
			dependency_depths.push_back(1);
			entry.data = lookup(resources, n, n.key, "resource").resolve(*this, n);
			entry.depth = dependency_depths.back();
			dependency_depths.pop_back();
		}
		if (!dependency_depths.empty())
			dependency_depths.back() = std::max(dependency_depths.back(), 1 + entry.depth);
		return entry.data;
	}

	std::string scope::parameter(const node& n)
	{
		return resource(declaration(n, "Parameter", n.name)).describe();
	}

	value scope::read(const node& n, const std::string& type, size_t index, const aabb* bounds)
	{
		const auto& arg = n.args.at(index);
		value v{arg};
		if (arg.kind == "parameter")
			v = resource(declaration(n, "Parameter", arg.text));
		else if (arg.kind == "bounds")
		{
			if (!bounds) n.fail("bounds properties are only valid in SamplingProxy");
			v = value{property(n, arg.text, *bounds)};
		}
		else if (arg.kind == "string" && (type == "material" || type == "texture" || type == "pigment"))
			v = resource(declaration(n, type == "material" ? "Material" : "Texture", arg.text));
		else if (arg.kind == "vec3" && (type == "color" || type == "pigment"))
			v.kind = "color";
		else if (arg.kind == "float" && type == "int" && std::trunc(v.numbers.x) == v.numbers.x &&
			v.numbers.x >= INT_MIN && v.numbers.x <= INT_MAX)
			v.kind = "int";

		const bool pigment = type == "pigment" && (v.kind == "color" || v.kind == "texture");
		const bool axis = type == "coordinate" && (v.kind == "float" || v.kind == "vec2");
		if (!type.empty() && v.kind != type && !pigment && !axis)
			n.fail("expected " + type + ", got " + v.kind);
		if (!std::isfinite(v.numbers.length_sqr())) n.fail("numeric value is too large");
		return v;
	}

	properties::properties(scope& env, const node& source, std::initializer_list<schema> tables, const aabb* bounds) :
		env(env), source(source)
	{
		syntax::validate(source, tables);
		for (auto table : tables)
		{
			for (const auto& rule : table)
			{
				if (!rule.type) continue;
				if (auto input = source.find(rule.key))
					values.emplace(rule.key, env.read(*input, rule.type, 0, bounds));
			}
		}
	}

	std::shared_ptr<texture> properties::pigment(std::string_view key) const
	{
		const auto& v = get(key);
		if (v.tex) return v.tex;
		return make_shared<solid_color>(v.numbers);
	}
}
