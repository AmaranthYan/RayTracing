#pragma once

#include "../math/vec3.h"
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace scenes::syntax
{
	enum class asset_kind { scene, prefab };

	struct literal
	{
		std::string kind;
		std::string text;
		vec3 numbers; // Scalars use x, pairs use x and y.
	};

	struct node
	{
		std::string location, key, name, type;
		std::vector<literal> args;
		std::vector<node> children;

		[[noreturn]] void fail(const std::string& message) const;
		const node* find(const std::string& field) const;
		const node& require(const std::string& field) const;
	};

	node parse(const std::filesystem::path& path, asset_kind asset);
}
