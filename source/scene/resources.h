#pragma once

#include "registry.h"
#include "../material/material.h"
#include <map>
#include <set>
#include <vector>

namespace scenes::detail
{
	using syntax::node;
	using syntax::literal;
	using syntax::schema;
	using syntax::field;
	using syntax::optional;
	using syntax::named;
	using syntax::repeated;
	using syntax::handler;
	using syntax::lookup;
	namespace fs = std::filesystem;

	// Resource handles travel with values so a forwarded name can never be
	// reinterpreted in the receiving file's namespace.
	struct value : literal
	{
		std::shared_ptr<material> surface;
		std::shared_ptr<texture> tex;
		std::string describe() const;
	};

	const perlin_256& perlin();
	const worley_256& worley();

	class scope
	{
		struct resource_entry
		{
			value data;
			unsigned depth = 0; // Zero while this declaration is being resolved.
		};

		const node& file;
		std::set<fs::path>& inputs;
		std::map<const node*, resource_entry> cache;
		std::vector<unsigned> dependency_depths;

		const node& declaration(const node& src, const std::string& key, const std::string& name) const;
		value resource(const node& n);

	public:
		const fs::path directory;
		scope(const node& root, const fs::path& path, scope* caller, const node& instance, std::set<fs::path>& inputs);
		fs::path asset_path(const fs::path& name) const;

		value read(const node& field, const std::string& type = {}, size_t index = 0, const aabb* bounds = nullptr);
		std::string parameter(const node& n);
	};

	// The same cached syntax tree can bind to different values for each instance.
	class properties
	{
		std::map<std::string_view, value> values;

	public:
		scope& env;
		const node& source;

		properties(scope& env, const node& source, std::initializer_list<schema> tables, const aabb* bounds = nullptr);
		const value& get(std::string_view key) const { return values.at(key); }
		bool has(std::string_view key) const { return values.count(key) != 0; }
		double number(std::string_view key) const { return get(key).numbers.x; }
		vec3 vector(std::string_view key) const { return get(key).numbers; }
		std::shared_ptr<texture> pigment(std::string_view key) const;
	};

	value make_material(scope& env, const node& n);
	value make_texture(scope& env, const node& n);
}
