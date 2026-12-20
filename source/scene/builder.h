#pragma once

#include "resources.h"
#include "scene.h"
#include "../hittable/mesh.h"

namespace scenes::detail
{
	using object = std::shared_ptr<hittable>;
	using mesh_cache = std::map<fs::path, std::shared_ptr<mesh>>;

	struct branch
	{
		std::string label;
		std::vector<branch> children;

		branch& add(std::string name)
		{
			children.push_back({std::move(name)});
			return children.back();
		}

		void print(std::ostream& out, const std::string& prefix = {}) const;
	};

	std::string format(vec3 v);
	void settings(scene& result, scope& env, const node& root, branch& graph, const render_overrides& overrides);

	struct transform
	{
		vec3 v;
		double angle;
		object (*apply)(object, const transform&);
	};
	using transforms = std::vector<transform>;
	void append_transforms(scope& env, const node& n, transforms& stack, branch& graph);
	object transformed(object h, const transforms& stack);

	extern const schema transform_fields;
	inline constexpr field proxy_field[] = {{"SamplingProxy", nullptr, optional}};

	// Local boundaries let a medium move its density field with the instance.
	// Importance sampling always uses the fully transformed geometry.
	struct geometry { object local, world; };

	class loader
	{
		render_overrides render_options;
		scene result{};
		std::map<fs::path, node> files;
		mesh_cache meshes;
		std::vector<fs::path> active;

		geometry primitive(scope& env, const node& n, const transforms& stack, branch& graph);
		object shape(scope& env, const node& n, const transforms& stack, branch& graph);
		object volume(scope& env, const node& n, const transforms& stack, branch& graph);
		object instance(scope& env, const node& n, const transforms& stack, branch& graph);
		object subgroup(scope& env, const node& n, const transforms& stack, branch& graph);
		void proxy(scope& env, const node& n, const object& owner, branch& graph);

		std::shared_ptr<hittable_list> group(scope& env, const node& n, const transforms& stack, branch& graph);
		std::shared_ptr<hittable_list> instantiate(const fs::path& file, scope* parent, const node& instance,
			const transforms& stack, branch& graph);

	public:
		explicit loader(const render_overrides& options) : render_options(options) {}
		scene load(const fs::path& path);
	};
}
