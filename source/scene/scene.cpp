#include "builder.h"
#include "format.h"
#include "../3d/bvh.h"
#include <sstream>

namespace scenes::detail
{
	void branch::print(std::ostream& out, const std::string& prefix) const
	{
		out << label << '\n';
		for (const auto& c : children)
		{
			const bool last = &c == &children.back();
			out << prefix << (last ? "`-- " : "|-- ");
			c.print(out, prefix + (last ? "    " : "|   "));
		}
	}

	std::string format(vec3 v)
	{
		std::ostringstream out;
		out << '[' << v.x << ' ' << v.y << ' ' << v.z << ']';
		return out.str();
	}

	object loader::instance(scope& env, const node& n, const transforms& stack, branch& graph)
	{
		static constexpr field overrides[] = {{"Set", nullptr, named}};
		syntax::validate(n, {transform_fields, proxy_field, overrides});
		return instantiate(env.directory / n.name, &env, n, stack, graph);
	}

	object loader::subgroup(scope& env, const node& n, const transforms& stack, branch& graph)
	{
		return group(env, n, stack, graph);
	}

	std::shared_ptr<hittable_list> loader::group(scope& env, const node& n, const transforms& stack, branch& graph)
	{
		using build_fn = object (loader::*)(scope&, const node&, const transforms&, branch&);
		struct element { const char* key; build_fn build; };
		static constexpr element elements[] = {
			{"Shape", &loader::shape}, {"Instance", &loader::instance},
			{"Group", &loader::subgroup}, {"Medium", &loader::volume}
		};
		static constexpr auto children = syntax::directives(elements, repeated);
		if (n.key == "World") syntax::validate(n, {children});
		else syntax::validate(n, {children, transform_fields, proxy_field});

		auto list = std::make_shared<hittable_list>();
		for (const auto& child : n.children)
		{
			const auto* entry = syntax::find_entry(elements, child.key);
			if (!entry) continue; // Group transforms and proxies run separately.
			auto& g = graph.add(child.key + (child.name.empty() ? "" : " " + child.name) +
				(child.type.empty() ? "" : " " + child.type));
			auto current = stack;
			append_transforms(env, child, current, g);
			auto h = (this->*entry->build)(env, child, current, g);
			list->add_hittable(h);
			if (auto p = child.find("SamplingProxy")) proxy(env, *p, h, g);
		}
		if (list->list.empty()) n.fail("empty group or world");
		// Accelerate intersections only. Sampling targets still refer to individual shapes.
		if (list->list.size() >= SCENE_BVH_MIN_OBJECTS)
		{
			graph.label += " (BVH, " + std::to_string(list->list.size()) + " objects)";
			auto tree = std::make_shared<bvh>(list->list, result.shutter_open, result.shutter_close);
#ifdef DEBUG_BVH
			bvh::_debug_tint(tree, DEBUG_BVH_LEVEL);
#endif
			list->list = {tree};
		}
		return list;
	}

	std::shared_ptr<hittable_list> loader::instantiate(const fs::path& file, scope* parent, const node& instance,
		const transforms& stack, branch& graph)
	{
		const auto asset = parent ? syntax::asset_kind::prefab : syntax::asset_kind::scene;
		if (parent && file.extension() != ".prefab") instance.fail("Instance requires a .prefab file");
		if (!parent && file.extension() != ".scene") instance.fail("the root must be a .scene file");
		if (active.size() >= SCENE_MAX_FILE_DEPTH)
			instance.fail("file nesting exceeds " + std::to_string(SCENE_MAX_FILE_DEPTH) + " files");
		const auto path = fs::weakly_canonical(fs::absolute(file));
		if (std::find(active.begin(), active.end(), path) != active.end())
		{
			std::string chain;
			for (const auto& entry : active) chain += entry.filename().string() + " -> ";
			instance.fail("circular prefab reference " + chain + path.filename().string());
		}
		active.push_back(path);
		if (!files.count(path))
		{
			if (!fs::is_regular_file(path)) instance.fail("cannot open " + path.generic_string());
			files.emplace(path, syntax::parse(path, asset));
		}
		const auto& root = files.at(path);
		scope env(root, path, parent, instance, result.inputs);
		if (!parent) settings(result, env, root, graph, render_options);
		for (const auto& d : root.children)
		{
			if (d.key == "Material" || d.key == "Texture") graph.add(d.key + " " + d.name + " (" + d.type + ")");
			else if (d.key == "Parameter")
			{
				const bool supplied = std::any_of(instance.children.begin(), instance.children.end(),
					[&](const node& c) { return c.key == "Set" && c.name == d.name; });
				graph.add("$" + d.name + " = " + env.parameter(d) + (supplied ? " [override]" : ""));
			}
		}
		auto h = group(env, root.require("World"), stack, graph.add("World"));
		active.pop_back();
		return h;
	}

	scene loader::load(const fs::path& path)
	{
		branch graph{path.filename().string()};
		result.targets = std::make_shared<hittable_list>();
		result.world = instantiate(path, nullptr, node{path.generic_string(), "scene"}, {}, graph);
		if (result.targets->list.empty()) result.targets.reset();
		std::ostringstream out;
		graph.print(out);
		result.graph = out.str();
		return std::move(result);
	}
}

scenes::scene scenes::load(const std::filesystem::path& file, const render_overrides& overrides)
{
	return detail::loader(overrides).load(file);
}
