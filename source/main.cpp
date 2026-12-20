#include <charconv>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include "render/path_tracer.h"
#include "scene/scene.h"

static int usage(const char* error = nullptr)
{
	auto& out = error ? std::cerr : std::cout;
	if (error) out << "Error: " << error << '\n';
	out << "Usage: RayTracer <input.scene> <output.png> [options]\n"
	       "       RayTracer --check <input.scene> [options]\n"
	       "  --resolution WxH  Image size in pixels (also accepts W H)\n"
	       "  --samples N       Samples per pixel\n"
	       "  --max-depth N     Maximum ray depth\n";
	return error ? EXIT_FAILURE : EXIT_SUCCESS;
}

struct arguments
{
	std::filesystem::path scene_file, output_file;
	scenes::render_overrides overrides;
	bool check = false;
};

static int positive_integer(std::string_view text, const std::string& option)
{
	int value;
	const auto end = text.data() + text.size();
	const auto parsed = std::from_chars(text.data(), end, value);
	if (parsed.ec != std::errc{} || parsed.ptr != end || value <= 0)
		throw std::invalid_argument(option + " requires positive integers.");
	return value;
}

static arguments parse_arguments(int argc, char** argv)
{
	arguments args;
	for (int i = 1; i < argc; ++i)
	{
		const std::string arg = argv[i];
		auto next = [&]() -> std::string_view {
			if (++i == argc) throw std::invalid_argument("Missing value for " + arg);
			return argv[i];
		};
		auto reject_duplicate = [&](bool seen) {
			if (seen) throw std::invalid_argument("Duplicate option " + arg);
		};

		if (arg == "--check")
		{
			reject_duplicate(args.check);
			args.check = true;
		}
		else if (arg == "--resolution")
		{
			reject_duplicate(args.overrides.resolution.has_value());
			const auto size = next();
			const auto x = size.find_first_of("xX");
			const auto width = positive_integer(size.substr(0, x), arg);
			const auto height = positive_integer(x == size.npos ? next() : size.substr(x + 1), arg);
			args.overrides.resolution = scenes::render_overrides::size{width, height};
		}
		else if (arg == "--samples" || arg == "--max-depth")
		{
			auto& field = arg == "--samples" ? args.overrides.samples : args.overrides.max_depth;
			reject_duplicate(field.has_value());
			field = positive_integer(next(), arg);
		}
		else if (!arg.empty() && arg.front() == '-') throw std::invalid_argument("Unknown option " + arg);
		else if (args.scene_file.empty())
		{
			if (arg.empty()) throw std::invalid_argument("Missing scene file.");
			args.scene_file = arg;
		}
		else if (args.output_file.empty())
		{
			if (arg.empty()) throw std::invalid_argument("Missing output file.");
			args.output_file = arg;
		}
		else throw std::invalid_argument("Too many arguments.");
	}
	if (args.scene_file.empty()) throw std::invalid_argument("Missing scene file.");
	if (args.check && !args.output_file.empty()) throw std::invalid_argument("--check does not take an output file.");
	if (!args.check && args.output_file.empty()) throw std::invalid_argument("Missing output file.");
	return args;
}

static void check_output_path(const scenes::scene& scene, const std::filesystem::path& output)
{
	namespace fs = std::filesystem;
	if (!output.has_filename() || fs::is_directory(output))
		throw std::invalid_argument("Expected an output file, got " + output.string());
	if (!fs::exists(output)) return;
	for (const auto& input : scene.inputs)
		if (fs::equivalent(input, output))
			throw std::invalid_argument("Output file conflicts with scene input " + input.string());
}

int main(int argc, char** argv) try
{
	if (argc == 2 && std::string_view(argv[1]) == "--help") return usage();
	arguments args;
	try { args = parse_arguments(argc, argv); }
	catch (const std::invalid_argument& error) { return usage(error.what()); }

	const auto s = scenes::load(args.scene_file, args.overrides);
	std::cout << s.graph << std::flush;
	if (args.check) return EXIT_SUCCESS;

	namespace fs = std::filesystem;
	const auto& output_file = args.output_file;
	check_output_path(s, output_file);
	if (output_file.has_parent_path()) fs::create_directories(output_file.parent_path());
	// Check writability before tracing, preserving any previous image until encoding.
	if (!std::ofstream(output_file, std::ios::binary | std::ios::app))
		throw std::runtime_error("Cannot open output file " + output_file.string());

	using clock = std::chrono::steady_clock;
	const auto start = clock::now();
	const auto image = renderer::render(s);
	const auto rendered = clock::now();
	std::cout << "render and merge " << std::chrono::duration<double>(rendered - start).count() << " s\n";

	// The destination may have changed during a long render.
	check_output_path(s, output_file);
	image.save_png(output_file);
	std::cout << "output " << output_file.lexically_normal().string() << " in "
		<< std::chrono::duration<double>(clock::now() - rendered).count() << " s\n";

	return EXIT_SUCCESS;
}
catch (const std::exception& e)
{
	std::cerr << "Render failed: " << e.what() << std::endl;
	return EXIT_FAILURE;
}
