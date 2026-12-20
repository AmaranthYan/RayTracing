#include "syntax.h"
#include "format.h"
#include "registry.h"
#include <charconv>
#include <cctype>
#include <fstream>
#include <sstream>

namespace scenes::syntax
{
	[[noreturn]] void node::fail(const std::string& message) const
	{
		throw std::runtime_error(location + ": " + key + (name.empty() ? "" : " \"" + name + "\"") + ": " + message);
	}

	const node* node::find(const std::string& field) const
	{
		for (const auto& child : children)
			if (child.key == field) return &child;
		return nullptr;
	}

	const node& node::require(const std::string& field) const
	{
		if (auto child = find(field)) return *child;
		fail("missing " + field);
	}

	namespace
	{
		enum class token { end, word, quoted, number, punctuation };

		class parser
		{
			std::string path, input, current, location;
			size_t pos = 0, line = 1, line_start = 0;
			token kind = token::end;

			[[noreturn]] void error(const std::string& message) const
			{
				throw std::runtime_error(location + ": " + message + " near '" + current + "'");
			}

			void next()
			{
				while (pos < input.size())
				{
					if (input[pos] == '#')
					{
						while (pos < input.size() && input[pos] != '\n') ++pos;
					}
					else if (std::isspace(static_cast<unsigned char>(input[pos])))
					{
						if (input[pos++] == '\n') { ++line; line_start = pos; }
					}
					else break;
				}
				location = path + "(" + std::to_string(line) + "," + std::to_string(pos - line_start + 1) + ")";
				current.clear();
				if (pos == input.size()) { kind = token::end; return; }
				const char first = input[pos++];
				if (first == '"')
				{
					kind = token::quoted;
					while (pos < input.size())
					{
						char c = input[pos++];
						if (c == '"') return;
						if (c == '\n' || c == '\r') break;
						if (c == '\\' && pos < input.size() && (input[pos] == '"' || input[pos] == '\\'))
							c = input[pos++];
						current += c;
					}
					error("unterminated string");
				}
				current = first;
				constexpr std::string_view punctuation = "{}[]:";
				if (punctuation.find(first) != punctuation.npos) { kind = token::punctuation; return; }
				kind = std::string_view("-.0123456789").find(first) != std::string_view::npos ? token::number : token::word;
				while (pos < input.size() && std::string_view(" \t\r\n{}[]:#\"").find(input[pos]) == std::string_view::npos)
					current += input[pos++];
			}

			bool at(const char* s) const { return kind == token::punctuation && current == s; }

			void expect(const char* s)
			{
				if (!at(s)) error(std::string("expected ") + s);
				next();
			}

			std::string take(token expected)
			{
				if (kind != expected || current.empty()) error(expected == token::quoted ? "expected quoted name" : "expected identifier");
				auto result = current;
				next();
				return result;
			}

			double number()
			{
				double n = 0;
				const auto end = current.data() + current.size();
				auto parsed = std::from_chars(current.data(), end, n);
				if (kind != token::number || parsed.ec != std::errc{} || parsed.ptr != end || !std::isfinite(n))
					error("expected finite number");
				next();
				return n;
			}

			bool starts_value() const
			{
				return kind == token::number || kind == token::quoted || at("[") ||
					(kind == token::word && (current[0] == '$' || current == "true" || current == "false" ||
						current.rfind("bounds.", 0) == 0));
			}

			literal value()
			{
				if (kind == token::number) return {"float", {}, {number(), 0, 0}};
				if (at("["))
				{
					next();
					const double x = number(), y = number();
					const bool pair = at("]");
					const double z = pair ? 0 : number();
					expect("]");
					return {pair ? "vec2" : "vec3", {}, {x, y, z}};
				}
				if (kind == token::quoted)
				{
					auto text = current;
					next();
					return {"string", text};
				}
				auto s = take(token::word);
				if (s == "true" || s == "false") return {"bool", s};
				if (s[0] == '$') return {"parameter", s.substr(1)};
				if (s.rfind("bounds.", 0) == 0) return {"bounds", s};
				return {"keyword", s};
			}

			node statement(unsigned depth)
			{
				node n;
				n.location = location;
				n.key = take(token::word);
				const auto& rule = grammar_for(n.key);
				if (rule.head == header::named || rule.head == header::named_typed)
					n.name = take(token::quoted);
				if (rule.head == header::typed || rule.head == header::named_typed)
				{
					expect(":");
					n.type = take(token::word);
				}

				switch (rule.contents)
				{
				case body::optional_block:
					if (!at("{")) break;
					[[fallthrough]];
				case body::block:
					if (depth >= SCENE_MAX_BLOCK_DEPTH)
						n.fail("block nesting exceeds " + std::to_string(SCENE_MAX_BLOCK_DEPTH) + " levels");
					expect("{");
					while (!at("}"))
					{
						if (kind == token::end) n.fail("unclosed block");
						n.children.push_back(statement(depth + 1));
					}
					next();
					break;
				case body::rotation:
					n.args.push_back(value()); // angle followed by an axis
					[[fallthrough]];
				case body::triple:
					n.args.push_back(value());
					if (starts_value())
					{
						n.args.push_back(value());
						n.args.push_back(value());
					}
					break;
				case body::optional_value:
					if (!starts_value()) break;
					[[fallthrough]];
				case body::value:
					n.args.push_back(value());
					break;
				}
				return n;
			}

		public:
			node read(const std::filesystem::path& file, asset_kind asset)
			{
				path = file.generic_string();
				std::ifstream stream(file, std::ios::binary);
				if (!stream) throw std::runtime_error("Cannot open " + path);
				std::ostringstream buffer;
				buffer << stream.rdbuf();
				input = buffer.str();
				if (input.rfind("\xef\xbb\xbf", 0) == 0) pos = line_start = 3;
				next();
				node root{location, asset == asset_kind::scene ? "scene" : "prefab"};
				while (kind != token::end) root.children.push_back(statement(0));
				validate_root(root, asset);
				return root;
			}
		};
	}

	node parse(const std::filesystem::path& path, asset_kind asset) { return parser().read(path, asset); }
}
