#pragma once

#include "syntax.h"
#include <array>
#include <initializer_list>

namespace scenes::syntax
{
	// The parser only needs the header and body grammar. Legal placement and
	// required fields come from the enclosing block's schema.
	enum class header { plain, named, typed, named_typed };
	enum class body { value, block, optional_block, optional_value, triple, rotation };

	struct grammar
	{
		header head;
		body contents;
	};

	const grammar& grammar_for(std::string_view key);

	enum occurrence { required, optional, repeated, named };

	struct field
	{
		const char* key;
		const char* type = nullptr; // Nested directives have their own handlers.
		occurrence count = required;
	};

	// Non-owning view of a static field table. Blocks can combine several
	// tables, e.g. shape-specific fields, surface fields and transforms.
	struct schema
	{
		const field* first;
		const field* last;

		constexpr schema() : first(nullptr), last(nullptr) {}
		template<size_t N>
		constexpr schema(const field (&fields)[N]) : first(fields), last(fields + N) {}
		template<size_t N>
		constexpr schema(const std::array<field, N>& fields) : first(fields.data()), last(first + N) {}
		const field* begin() const { return first; }
		const field* end() const { return last; }
	};

	void validate(const node& n, std::initializer_list<schema> tables);
	void validate_root(const node& root, asset_kind asset);

	// Derive the legal directives from their dispatch table.
	template<class Entry, size_t N>
	constexpr auto directives(const Entry (&table)[N], occurrence count)
	{
		std::array<field, N> fields{};
		for (size_t i = 0; i < N; ++i)
			fields[i] = {table[i].key, nullptr, count};
		return fields;
	}

	template<class Entry, size_t N>
	const Entry* find_entry(const Entry (&table)[N], std::string_view key)
	{
		for (const auto& entry : table)
			if (entry.key == key) return &entry;
		return nullptr;
	}

	// Each category supplies its own concrete function pointer signature.
	template<class Entry, size_t N>
	const Entry& lookup(const Entry (&table)[N], const node& n, std::string_view key, const char* category)
	{
		if (auto entry = find_entry(table, key)) return *entry;
		n.fail(std::string("unknown ") + category + " " + std::string(key));
	}

	template<class Factory>
	struct handler
	{
		const char* key;
		schema fields;
		Factory build;
	};
}
