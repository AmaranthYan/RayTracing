#include "registry.h"
#include "format.h"
#include <set>

namespace scenes::syntax
{
	const grammar& grammar_for(std::string_view key)
	{
		struct keyword { std::string_view key; grammar rule; };
		static constexpr keyword table[] = {
			{"Render",        {header::plain,       body::block}},
			{"Camera",        {header::typed,       body::block}},
			{"World",         {header::plain,       body::block}},
			{"Material",      {header::named_typed, body::block}},
			{"Texture",       {header::named_typed, body::block}},
			{"Parameter",     {header::named_typed, body::optional_value}},
			{"Shape",         {header::typed,       body::block}},
			{"Group",         {header::plain,       body::block}},
			{"Medium",        {header::typed,       body::block}},
			{"Noise",         {header::typed,       body::block}},
			{"HeightFade",    {header::plain,       body::block}},
			{"Boundary",      {header::typed,       body::block}},
			{"SamplingProxy", {header::typed,       body::block}},
			{"Instance",      {header::named,       body::optional_block}},
			{"Set",           {header::named,       body::value}},
			{"Translate",     {header::plain,       body::triple}},
			{"Scale",         {header::plain,       body::triple}},
			{"Rotate",        {header::plain,       body::rotation}},
		};
		static constexpr grammar property{header::plain, body::value};
		if (auto item = find_entry(table, key)) return item->rule;
		return property;
	}

	static const field& rule_for(const node& parent, const node& child, std::initializer_list<schema> tables)
	{
		for (auto table : tables)
			for (const auto& rule : table)
				if (rule.key == child.key) return rule;
		child.fail("unexpected in " + parent.key);
	}

	void validate(const node& n, std::initializer_list<schema> tables)
	{
		std::set<std::pair<std::string_view, std::string_view>> seen;
		for (const auto& child : n.children)
		{
			const auto& rule = rule_for(n, child, tables);
			if (rule.count == repeated) continue;
			const std::string_view name = rule.count == named ? std::string_view(child.name) : std::string_view{};
			if (!seen.emplace(child.key, name).second) child.fail("duplicate declaration or field");
		}
		for (auto table : tables)
			for (const auto& rule : table)
				if (rule.count == required && !seen.count({rule.key, {}}))
					n.fail(std::string("missing ") + rule.key);
	}

	void validate_root(const node& root, asset_kind asset)
	{
		static constexpr field common[] = {
			{"Version"}, {"World"}, {"Parameter", nullptr, named},
			{"Material", nullptr, named}, {"Texture", nullptr, named}
		};
		static constexpr field settings[] = {{"Render"}, {"Camera"}};
		if (asset == asset_kind::scene) validate(root, {common, settings});
		else validate(root, {common});

		const auto& version = root.require("Version");
		const auto& arg = version.args.front();
		if (arg.kind != "float" || arg.numbers.x != SCENE_FORMAT_VERSION)
			version.fail("expected Version " + std::to_string(SCENE_FORMAT_VERSION));
	}
}
