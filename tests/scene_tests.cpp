#include "scene/scene.h"
#include "scene/format.h"
#include "material/material.h"
#include <algorithm>
#include <fstream>
#include <stdexcept>
#include <vector>

namespace
{
	namespace fs = std::filesystem;
	// The test runner compiles this file by absolute path and changes working directory.
	const auto scene_dir = fs::path(__FILE__).parent_path().parent_path() / "assets/scenes";
	const std::string version = "Version " + std::to_string(SCENE_FORMAT_VERSION) + "\n";
	const std::string render = R"(Render {
		resolution [13 9]
		samples 7
		max_depth 3
		background [0.1 0.2 0.3]
	}
	)";
	const std::string camera = R"(Camera : perspective {
		position [0 2 -6]
		look_at [1 0 0]
		up [0 1 0]
		vfov 45
		aperture 0.1
		focus_distance 6
		shutter [0 1]
	}
	)";
	const auto settings = render + camera;

	void check(bool ok, const std::string& message)
	{
		if (!ok) throw std::runtime_error(message);
	}

	void check_bounds(const std::shared_ptr<hittable>& h, vec3 lo, vec3 hi)
	{
		aabb b;
		check(h->bounding_box(0, 0, b) && (b.minimum - lo).length() < 1e-6 &&
			(b.maximum - hi).length() < 1e-6, "Incorrect scene bounds");
	}

	void demo()
	{
		auto s = scenes::load(scene_dir / "demo.scene");
		check(s.width == 1200 && s.height == 1200 && s.samples == 1024 && s.max_depth == 50 &&
			s.position.z == -800 && s.vfov == 40, "Demo settings");
		check(s.world->list.size() == 3 && s.targets && s.targets->list.size() == 3, "Demo instances and targets");
		check_bounds(s.targets->list[0], {213, 553.9999, 227}, {343, 554.0001, 332});
		check_bounds(s.targets->list[1], {225, 260, 225}, {485, 420, 485});
		const vec3 center(184.86596558, 120.24672, 170.66511377), radius(center.y, center.y, center.y);
		check_bounds(s.targets->list[2], center - radius, center + radius);
		check(s.graph.find("objects/bunny.prefab") != std::string::npos &&
			s.graph.find("Shape mesh -> \"crystal\"") != std::string::npos &&
			s.graph.find("SamplingProxy sphere") != std::string::npos, "Resolved scene graph");
	}

	void book_scenes()
	{
		const auto first = scenes::load(scene_dir / "book1.scene");
		check(first.width == 1200 && first.height == 800 && first.vfov == 20 && first.aperture == 0.1 &&
			first.shutter_open == 0 && first.shutter_close == 1 && first.background.g == 0.8, "Book 1 camera and sky");
		check(!first.targets && first.world->list.size() == 5 &&
			first.graph.find("World (BVH, 483 objects)") != std::string::npos, "Book 1 sphere field");
		check_bounds(first.world->list[2], {-1, 0, -1}, {1, 2, 1});

		const auto second = scenes::load(scene_dir / "book2.scene");
		check(second.width == 800 && second.height == 800 && second.position.x == 478 &&
			second.shutter_open == 0 && second.shutter_close == 1, "Book 2 camera");
		check(!second.targets && second.world->list.size() == 11 &&
			second.graph.find("World (BVH, 400 objects)") != std::string::npos &&
			second.graph.find("World (BVH, 1000 objects)") != std::string::npos, "Book 2 ground and sphere cluster");
		check_bounds(second.world->list[1], {123, 553.9999, 147}, {423, 554.0001, 412});
		check_bounds(second.world->list[5], {290, 80, 75}, {430, 220, 215});
		check_bounds(second.world->list[6], {290, 80, 75}, {430, 220, 215});
		check_bounds(second.world->list[7], {-5000, -5000, -5000}, {5000, 5000, 5000});

		const auto third = scenes::load(scene_dir / "book3.scene");
		check(third.width == 600 && third.height == 600 && third.world->list.size() == 3 &&
			third.targets && third.targets->list.size() == 2, "Book 3 room, box and glass sphere");
		check_bounds(third.targets->list[0], {213, 553.9999, 227}, {343, 554.0001, 332});
		check_bounds(third.targets->list[1], {100, 0, 100}, {280, 180, 280});
	}

	void bunny_scene(const std::string& name, const std::string& surface)
	{
		const auto s = scenes::load(scene_dir / name);
		check(s.width == 1200 && s.height == 1200 && s.world->list.size() == 2 &&
			s.targets && s.targets->list.size() == 1, name + " room and light");
		check(s.graph.find("objects/bunny.prefab") != std::string::npos &&
			s.graph.find("Shape mesh -> \"" + surface + "\"") != std::string::npos, name + " bunny surface");
	}

	void accelerated_group()
	{
		std::ofstream file("dense.scene");
		file << version << settings << R"(
			Material "m" : dielectric { ior 1.5 }
			World { Group {
				Translate 0 2 0
				Shape : moving_sphere {
					from [0 0 0] to [0 4 0] time [0 1] radius 1
					material "m" importance_sample true
				}
				SamplingProxy : box { min bounds.min max bounds.max }
		)";
		for (int i = 1; i < SCENE_BVH_MIN_OBJECTS; ++i)
			file << "Shape : sphere { center [" << 3 * i << " 0 0] radius 1 material \"m\" }\n";
		file << "} }";
		file.close();

		const auto s = scenes::load("dense.scene");
		check(s.graph.find("Group (BVH,") != std::string::npos, "Dense group should use a BVH");
		check(s.targets && s.targets->list.size() == 2, "BVH should preserve individual sampling targets");
		check_bounds(s.targets->list[0], {-1, 1, -1}, {1, 3, 1});
		check_bounds(s.targets->list[1], {-1, 1, -1}, {3 * (SCENE_BVH_MIN_OBJECTS - 1) + 1, 7, 1});
		hit_result hit{};
		auto intersects = [&](double time) {
			return s.world->hit(ray({0, 6, -3}, {0, 0, 1}, time), 0.001, 10, hit);
		};
		check(!intersects(0) && intersects(1), "BVH must include motion throughout the shutter interval");
	}

	void coincident_spheres()
	{
		std::ofstream file("coincident.scene");
		file << version << settings << "Material \"m\" : dielectric { ior 1.5 }\nWorld {\n";
		for (int i = 0; i < 5000; ++i)
			file << "Shape : sphere { center [0 0 0] radius 1 material \"m\" }\n";
		file << "}";
		file.close();

		const auto s = scenes::load("coincident.scene");
		check(s.graph.find("World (BVH, 5000 objects)") != std::string::npos, "Coincident sphere BVH");
		check_bounds(s.world, {-1, -1, -1}, {1, 1, 1});
		hit_result hit{};
		check(s.world->hit(ray({0, 0, -3}, {0, 0, 1}), .001, 10, hit) && hit.frac == 2,
			"Equal-cost BVH splits must preserve intersections");
	}

	void instances()
	{
		fs::create_directory("parts");
		std::ofstream("parts/panel.obj") << "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
		std::ofstream("parts/panel.prefab") << version << R"(
			Material "surface" : metal { albedo [1 1 1] }
			Parameter "finish" : material "surface"
			World { Shape : mesh { file "panel.obj" material $finish } }
		)";
		std::ofstream("parts/group.prefab") << version << R"(
			Parameter "outer" : material
			Parameter "offset" : vec3 [1 0 0]
			World {
				Instance "panel.prefab" {
					Translate $offset
					Set "finish" $outer
					SamplingProxy : box { min bounds.min max bounds.max }
				}
				Instance "panel.prefab"
			}
		)";
		std::ofstream("instances.scene") << version << camera << R"(
			# A same-named material in panel.prefab must not shadow this override.
			Parameter "spp" : int 7
			Render { resolution [13 9] samples $spp max_depth 3 background [0.1 0.2 0.3] }
			Material "surface" : dielectric { ior 1.5 }
			World {
				Group {
					Translate 10 0 0
					Instance "parts/group.prefab" {
						Scale 2
						Set "outer" "surface"
						Set "offset" [3 0 0]
					}
				}
			}
		)";
		auto s = scenes::load("instances.scene");
		check(s.width == 13 && s.height == 9 && s.samples == 7 && s.max_depth == 3 && s.background.g == 0.2 &&
			s.position.z == -6 && s.look_at.x == 1 && s.up.y == 1 && s.vfov == 45 && s.aperture == 0.1 &&
			s.focus_distance == 6 && s.shutter_open == 0 && s.shutter_close == 1,
			"Root settings and typed integer");
		check(s.targets && s.targets->list.size() == 1, "Nested sampling proxy");
		check_bounds(s.targets->list.front(), {16, 0, -.0002}, {18, 2, .0002});
		hit_result h{};
		auto hit = [&](double x) { return s.world->hit(ray({x, .5, 1}, {0, 0, -1}, .5), .001, 100, h); };
		check(hit(16.5) && dynamic_cast<dielectric*>(h.mat.get()), "Forwarded material with parent transforms");
		check(hit(10.5) && dynamic_cast<metal*>(h.mat.get()), "Shared OBJ keeps independent default material");
		check(!hit(17.9), "Sampling proxy must stay invisible");
	}

	void sampling()
	{
		std::ofstream("samples.scene") << version << settings << R"(
			Texture "white" : solid { color [1 1 1] }
			Parameter "paint" : texture "white"
			Parameter "sample" : bool true
			Material "matte" : lambertian { albedo $paint }
			World {
				Group {
					Translate 0 3 0
					Scale 2 1 1
					Shape : sphere {
						center [0 0 0] radius 1 material "matte"
						importance_sample $sample
					}
					SamplingProxy : sphere { center bounds.center radius bounds.min_extent }
				}
			}
		)";
		auto s = scenes::load("samples.scene");
		check(s.targets && s.targets->list.size() == 2, "Group sampling");
		check_bounds(s.targets->list[1], {-1, 2, -1}, {1, 4, 1});
		const vec3 center(0, 3, 0);
		auto ellipsoid = s.targets->list[0];
		check(std::abs(ellipsoid->pdf(center, {1, 0, 0}, 0) - 1 / M_PI) < 1e-10,
			"Scaled importance sampler must transform the solid angle PDF");
		check(std::abs((ellipsoid->random(center, 0) / vec3(2, 1, 1)).length() - 1) < 1e-10,
			"Scaled sample direction");
	}

	// Exercise typed dispatch, including forward references, union-valued fields,
	// a transformed medium boundary and proxy evaluation over the shutter.
	void handler_tables()
	{
		std::ofstream("pixel.pgm", std::ios::binary) << "P5\n1 1\n255\n" << '\x7f';
		std::ofstream("handlers.scene") << version << settings << R"(
			World {
				Shape : moving_sphere {
					material "polished"
					from [0 0 0] to [2 0 0] time [0 1] radius 1
					SamplingProxy : box { min bounds.min max bounds.max }
				}
				Shape : box {
					min [0 0 0] max [2 4 6] material "glass"
					SamplingProxy : sphere { center bounds.center radius bounds.max_extent }
				}
				Medium : uniform {
					albedo "checker" density 0.3
					Translate [4 0 0]
					Boundary : sphere {
						center [0 0 0] radius 1
						Translate 0 2 0
						importance_sample true
					}
				}
				Medium : cloud {
					Scale [2 2 2]
					Noise : perlin_worley { space local frequency 0.125 coverage 0.7 }
					density 0.1 albedo [1 1 1]
					Boundary : box { min [0 0 0] max [1 2 3] }
				}
				Shape : rectangle {
					x [-1 1] y $height z $interval normal [0 1 0]
					material "light"
					Rotate 90 [0 1 0]
				}
			}
			Parameter "height" : float 2
			Parameter "interval" : vec2 [0 5]
			Material "polished" : glossy { albedo "checker" roughness 0.2 metallic 0.6 refractive -0.7 }
			Material "glass" : dielectric { ior 1.4 }
			Material "light" : diffuse_light { emission "image" }
			Texture "checker" : checker { even [0 0 0] odd "noise" scale [1 1 1] }
			Texture "noise" : perlin { scale [0 1 0] turbulence 2 }
			Texture "image" : image { file "pixel.pgm" }
		)";
		auto s = scenes::load("handlers.scene");
		check(s.world->list.size() == 5 && s.targets && s.targets->list.size() == 3, "Registered scene handlers");
		check_bounds(s.targets->list[0], {-1, -1, -1}, {3, 1, 1});
		check_bounds(s.targets->list[1], {-2, -1, 0}, {4, 5, 6});
		check_bounds(s.targets->list[2], {3, 1, -1}, {5, 3, 1});
		check_bounds(s.world->list[3], {}, {2, 4, 6});
		check_bounds(s.world->list[4], {0, 1.9999, -1}, {5, 2.0001, 1});
	}

	void expect_failure(const std::string& path, const std::string& expected)
	{
		try { scenes::load(path); }
		catch (const std::runtime_error& error)
		{
			std::string diagnostic = error.what();
			check(diagnostic.find(expected) != std::string::npos &&
				(diagnostic.find(".scene(") != std::string::npos || diagnostic.find(".prefab(") != std::string::npos ||
					diagnostic.find(path + ":") == 0), "Unexpected diagnostic for " + expected + " in " + diagnostic);
			return;
		}
		throw std::runtime_error("Expected load error for " + expected);
	}

	void invalid(const std::string& body, const std::string& expected, const std::string& header = settings)
	{
		std::ofstream("invalid.scene") << version << header << body;
		expect_failure("invalid.scene", expected);
	}

	void schemas()
	{
		const std::string surface = R"(Material "m" : lambertian { albedo [1 1 1] })";
		auto shape = [&](const std::string& fields, const std::string& error) {
			invalid(surface + " World { Shape : sphere { " + fields + " } }", error);
		};
		shape("radius 1 material \"m\"", "missing center");
		shape("center [0 0 0] material \"m\"", "missing radius");
		shape("center [0 0 0] radius 1", "missing material");
		shape("center [0 0 0] radius 1 material \"missing\"", "unknown Material");
		shape("center [0 0 0] radius 1 radius 2 material \"m\"", "duplicate");
		shape("center [0 0 0] radius 1 material \"m\" extra 3", "unexpected in Shape");
		shape("center [0 0] radius 1 material \"m\"", "expected vec3");
		shape("center [0 0 0] radius bounds.radius material \"m\"", "only valid in SamplingProxy");
		shape("center [0 0 0] radius 1 material \"m\" importance_sample 1", "expected bool");
		invalid("Material \"m\" : metal { albedo [1 1 1] fuzz false } World {}", "expected float");
		invalid("Material \"m\" : glow {} World {}", "unknown material type");
		invalid("Texture \"t\" : image {} World {}", "missing file");
		invalid("World { Shape : pyramid {} }", "unknown shape");
		invalid("World { Instance \"parts/panel.prefab\" { Set \"finish\" 0 Set \"finish\" 1 } }", "duplicate");
		invalid("Parameter \"c\" : color [1 0 0] World { Shape : sphere { center $c radius 1 material \"m\" } }",
			"expected vec3", settings + surface);
		invalid(R"(World { Medium : uniform { albedo [1 1 1] density 1
			Boundary : sphere { center [0 0 0] radius 1 material "m" } } })", "unexpected in Boundary");
		invalid(R"(World { Instance "parts/panel.prefab" {
			SamplingProxy : sphere { center bounds.center radius 1 material "m" } } })", "unexpected in SamplingProxy");
	}

	void asset_roles()
	{
		const std::string world = "World { Instance \"parts/panel.prefab\" }";
		invalid(world, "missing Render", camera);
		invalid(world, "missing Camera", render);
		for (std::string field : {"resolution", "samples", "max_depth", "background", "position", "look_at",
			"up", "vfov", "aperture", "focus_distance", "shutter"})
		{
			auto partial = settings;
			const auto pos = partial.find(field + " ");
			partial.erase(pos, partial.find('\n', pos) - pos);
			invalid(world, "missing " + field, partial);
		}

		expect_failure("parts/panel.prefab", "root must be a .scene");
		invalid("World { Instance \"instances.scene\" }", "Instance requires a .prefab");
		const std::string nested = "World { Instance \"wrong.prefab\" }";
		std::ofstream("wrong.prefab") << version << render << world;
		invalid(nested, "Render: unexpected in prefab");
		std::ofstream("wrong.prefab") << version << camera << world;
		invalid(nested, "Camera: unexpected in prefab");
		std::ofstream("wrong.prefab") << version << "World { Instance \"./parts/../wrong.prefab\" }";
		invalid(nested, "circular prefab");
		std::ofstream("wrong.prefab") << "Version " << SCENE_FORMAT_VERSION + 1 << '\n' << world;
		invalid(nested, "expected Version");
		std::ofstream("wrong.scene") << "Version " << SCENE_FORMAT_VERSION + 1 << '\n' << settings << world;
		expect_failure("wrong.scene", "expected Version");
	}

	void resource_limits()
	{
		// Count a material and its texture as well as the chain of color parameters.
		auto write_chain = [](int length, bool reversed) {
			std::vector<std::string> declarations{
				"Material \"m\" : lambertian { albedo \"paint\" }",
				"Texture \"paint\" : solid { color $p0 }"
			};
			for (int i = 0; i < length - 2; ++i)
			{
				const auto next = i == length - 3 ? "[1 1 1]" : "$p" + std::to_string(i + 1);
				declarations.push_back("Parameter \"p" + std::to_string(i) + "\" : color " + next);
			}
			if (reversed) std::reverse(declarations.begin(), declarations.end());
			std::ofstream file("resources.scene");
			file << version << settings;
			for (const auto& d : declarations) file << d << '\n';
			file << "World { Shape : sphere { center [0 0 0] radius 1 material \"m\" } }";
		};
		for (bool reversed : {false, true})
		{
			write_chain(SCENE_MAX_RESOURCE_DEPTH, reversed);
			scenes::load("resources.scene");
			write_chain(SCENE_MAX_RESOURCE_DEPTH + 1, reversed);
			expect_failure("resources.scene", "resource nesting exceeds");
		}
		write_chain(5001, false);
		expect_failure("resources.scene", "resource nesting exceeds");
	}

	void nesting_limits()
	{
		std::string blocks = "Instance \"parts/panel.prefab\"";
		for (int i = 0; i < SCENE_MAX_BLOCK_DEPTH; ++i) blocks = "Group { " + blocks + " }";
		invalid("World { " + blocks + " }", "block nesting exceeds");

		for (int i = 0; i < SCENE_MAX_FILE_DEPTH; ++i)
			std::ofstream(std::to_string(i) + ".prefab") << version << "World { Instance \"" << i + 1 << ".prefab\" }";
		invalid("World { Instance \"0.prefab\" }", "file nesting exceeds");
	}
}

void scene_tests()
{
	demo();
	book_scenes();
	bunny_scene("sah_bvh.scene", "porcelain");
	bunny_scene("glossy.scene", "gold");
	accelerated_group();
	coincident_spheres();
	instances();
	sampling();
	invalid("World {", "unclosed block");
	handler_tables();
	schemas();
	asset_roles();
	resource_limits();
	nesting_limits();
	invalid("World { Instance \"missing.prefab\" }", "cannot open");
	invalid("World { Instance \"parts/group.prefab\" }", "required parameter");
	invalid("World { Instance \"parts/panel.prefab\" { Set \"unknown\" 1 } }", "unknown Parameter");
	invalid("World { Instance \"parts/panel.prefab\" { Set \"finish\" 0 } }", "expected material");
	invalid("Parameter \"x\" : float 1 Parameter \"x\" : float 2 World {}", "duplicate");
	invalid("Parameter \"a\" : float $b Parameter \"b\" : float $a World {}", "circular resource");
	invalid("World {}", "positive", camera + "Render { resolution [1 1] samples 0 max_depth 1 background [0 0 0] }");
	invalid("World {}", "unexpected", render + "Camera : perspective { vfvo 45 }");
	invalid("World { Instance \"parts/panel.prefab\" { Scale 0 } }", "scale cannot be zero");
	invalid("World { Instance \"parts/panel.prefab\" { SamplingProxy : sphere { center bounds.center radius 0 } } }", "proxy radius");
	invalid("World { Instance \"parts/panel.prefab\" { SamplingProxy : sphere { center bounds.center radius bounds.foo } } }", "unknown bounds");
	invalid("Parameter \"x\" : float bounds.center.y World {}", "only valid in SamplingProxy");
}
