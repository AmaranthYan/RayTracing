#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <future>
#include <iostream>
#include <stdexcept>
#include "3d/bvh.h"
#include "hittable/medium.h"
#include "hittable/mesh.h"
#include "material/glossy.h"
#include "parallel/parallel_tracer.h"
#include "render/path_tracer.h"

void scene_tests();

namespace
{
	using std::make_shared;
	constexpr double infinity = std::numeric_limits<double>::infinity();
	const vec3 white(1, 1, 1);

	void check(bool condition, const char* description)
	{
		if (!condition) throw std::runtime_error(description);
	}

	bool near(const vec3& a, const vec3& b)
	{
		return (a - b).length() < 1e-9;
	}

	void geometry()
	{
		hit_result h{};
		auto moving = make_shared<moving_sphere>(vec3(), vec3(0, .5, 0), 0, 1, .2, nullptr);
		const ray r({0, .45, -1}, {0, 0, 1}, .9);
		bvh shutter({moving}, 0, 1);
		check(shutter.hit(r, r.min_t(), infinity, h) && near(h.norm, {0, 0, -1}) && std::isfinite(h.v),
			"Motion blur must use the full shutter and time-dependent normals");

		auto unit = make_shared<sphere>(vec3(), 1.);
		scale ellipsoid(unit, {-2, 1, 1});
		aabb box;
		check(ellipsoid.bounding_box(0, 0, box) && near(box.minimum, {-2, -1, -1}), "Negative scale bounds");
		check(ellipsoid.hit(ray({sqrt(2.), 2, 0}, {0, -1, 0}), ray::epsilon, infinity, h) &&
			near(h.norm, vec3::unit(h.pos * vec3(.25, 1, 1))), "Inverse-transpose normal");

		xy_rect blocker(-1, 1, -1, 1, .01, false, nullptr);
		for (double length : {1., 555.})
		{
			const ray toward(vec3(), {0, 0, length});
			check(blocker.hit(toward, toward.min_t(), infinity, h) &&
				blocker.pdf(vec3(), toward.dir(), 0) > 0, "World-space cutoff must be direction independent");
		}
	}

	void sampling()
	{
		// The scaled rectangle is closer than ray::epsilon in local coordinates only.
		const vec3 point(0, 0, .01), down(0, 0, -1);
		auto tiny = make_shared<xy_rect>(-1e-5, 1e-5, -1e-5, 1e-5, 0, true, nullptr);
		scale light(tiny, {1000, 1000, 1000});
		xy_rect direct(-.01, .01, -.01, .01, 0, true, nullptr);
		check(std::abs(light.pdf(point, down, 0) - .25) < 1e-10, "Scaled light PDF at normal incidence");
		check(light.pdf(point, -down, 0) == 0 && light.pdf(point, {1, 0, 0}, 0) == 0 &&
			light.pdf({}, down, 0) == 0, "Backward, parallel and zero-distance light samples");
		for (int i = 0; i < 1000; ++i)
		{
			const auto d = light.random(point, 0);
			const double density = light.pdf(point, d, 0);
			check(density > 0 && std::abs(density - direct.pdf(point, d, 0)) < 1e-10,
				"Scaled and equivalent world-space lights must agree on sampled directions");
		}
		scale box(make_shared<aligned_box>(vec3(-1e-5, -1e-5, -1e-5), vec3(1e-5, 1e-5, 0), nullptr),
			{1000, 1000, 1000});
		check(box.pdf(point, down, 0) > 0, "Scaled box faces must remain sampleable");

		sphere ball(vec3(), 1.);
		for (double x : {0., .5, 1., 2.})
		{
			const vec3 p(x, 0, 0);
			for (int j = 0; j < 1000; ++j)
			{
				const vec3 d = ball.random(p, 0);
				const double pdf = ball.pdf(p, d, 0);
				check(std::abs(d.length() - 1.) < 1e-9 && pdf > 0 && std::isfinite(pdf), "Sphere sample and PDF");
				if (x <= 1.)
					check(std::abs(pdf * M_PI * (x < 1. ? 4 : 2) - 1) < 1e-9, "Interior or surface PDF");
			}
		}
		check(ball.pdf({1, 0, 0}, {1, 0, 0}, 0) == 0, "Outward hemisphere at sphere surface");

		int axial = 0;
		constexpr int count = 100000;
		for (int j = 0; j < count; ++j)
		{
			const auto d = vec3::random_unit_disk();
			axial += std::abs(d.x) > 2 * std::abs(d.y);
		}
		check(std::abs(double(axial) / count - 2 * atan(.5) / M_PI) < .01, "Uniform lens azimuth");
	}

	void mixed_sampling()
	{
		// At shutter close the light and cosine sampler cover disjoint hemispheres.
		const vec3 origin(4, 0, 0), normal(0, 0, 1);
		const moving_sphere target({4, 0, 3}, {4, 0, -3}, 0, 1, 1, nullptr);
		const pdf::cosine surface{normal};
		check(pdf::sample(surface, 0, &target, origin, 1).direction.z < 0 &&
			pdf::sample(surface, 1, &target, origin, 1).direction.z >= 0, "Mixture endpoints and shutter time");
		for (double tm : {0., 1.})
		{
			for (int i = 0; i < 500; ++i)
			{
				const auto [dir, density] = pdf::sample(surface, .25, &target, origin, tm);
				const auto expected = .25 * pdf::value(surface, dir) + .75 * target.pdf(origin, dir, tm);
				check(density > 0 && std::abs(density - expected) < 1e-10,
					"Generated direction must use the full weighted density");
			}
		}
	}

	// This sampler is local to the test. No registration in the renderer is needed.
	struct fixed_pdf { vec3 direction; double density; };

	PDF_VALUE(fixed_pdf, p, dir) { return p.density; }
	PDF_GENERATE(fixed_pdf, p) { return p.direction; }

	struct test_diffuse : lambertian
	{
		test_diffuse() : lambertian(white) {}
		double density = 0.5;

		bool scatter(const scatter_context& ctx, scatter_record& out) const override
		{
			return scatter_with_pdf(ctx, out, fixed_pdf{ctx.hit.norm, density});
		}
	};

	void material_sampling()
	{
		hit_result hit{};
		hit.pos = {4, 0, 0};
		hit.norm = {0, 0, 1};
		const ray incident(hit.pos + hit.norm, -hit.norm, .5);
		const moving_sphere light({0, 0, 3}, {8, 0, 3}, 0, 1, 1, nullptr);
		scatter_record record{};
		auto verify = [&](const material& surface, const auto& sampler, double rate, double density) {
			check(std::abs(pdf::value(sampler, hit.norm) - density) < 1e-10,
				"Material density at normal incidence");
			const hittable* options[] = {nullptr, &light};
			for (const hittable* targets : options)
			{
				bool accepted = false;
				for (int i = 0; i < 32; ++i)
				{
					// GGX can reflect below the surface, terminating that path.
					if (!surface.scatter({incident, hit, targets}, record)) continue;
					accepted = true;
					const auto& r = record.scattered;
					check(near(r.ori(), hit.pos) && r.tm() == incident.tm(), "Scattered origin and time");
					double p = pdf::value(sampler, r.dir());
					if (targets) p = rate * p + (1 - rate) * targets->pdf(hit.pos, r.dir(), incident.tm());
					check(near(record.weight, surface.brdf_cos(incident, hit, r) / p),
						"Scatter weight must use the full sampling density");
				}
				check(accepted, "Expected a valid material sample");
			}
		};

		// GGX with roughness zero has alpha = 1/4 and p(n) = 1 / (4 pi alpha^2).
		verify(glossy(white, 0, .4, .5), pdf::ggx{hit.norm, hit.norm, 1. / 16}, .875, 4 / M_PI);
		verify(lambertian(white), pdf::cosine{hit.norm}, .5, 1 / M_PI);
		verify(isotropic(white), pdf::uniform{}, .5, 1 / (4 * M_PI));

		test_diffuse custom;
		check(custom.scatter({incident, hit}, record) && near(record.scattered.dir(), hit.norm) &&
			near(record.weight, white * (2 / M_PI)), "Material with a local PDF");
		const auto copy = record;
		for (double invalid : {0., -1., infinity})
		{
			custom.density = invalid;
			check(!custom.scatter({incident, hit}, record), "Reject invalid densities");
		}
		check(isotropic(white).scatter({incident, hit}, record) && near(copy.weight, white * (2 / M_PI)),
			"A copied scatter record must retain its sampled weight");
	}

	void glossy_material()
	{
		const vec3 n(0, 0, 1), red(1, 0, 0);
		check(near(glossy::fresnel(n, n, 1.5, red, 1.), red), "Metal Fresnel endpoint");
		check(near(glossy::fresnel(n, n, 1.5, red, 0.), .04 * white), "Dielectric Fresnel endpoint");

		// Integrate the cosine-weighted BRDF under unit illumination at grazing incidence.
		const glossy gold({1., .78, .34}, 0., .4, -.7);
		hit_result h{};
		h.norm = n;
		const double z = .05;
		const ray eye(vec3(), {-sqrt(1. - z*z), 0, -z});
		vec3 sum;
		constexpr int rows = 128, columns = 512;
		for (int j = 0; j < rows; ++j)
		{
			double mu = (j + .5) / rows, s = sqrt(1. - mu * mu);
			for (int k = 0; k < columns; ++k)
			{
				const double phi = 2 * M_PI * (k + .5) / columns;
				sum += gold.brdf_cos(eye, h, ray(vec3(), {s*cos(phi), s*sin(phi), mu}));
			}
		}
		const vec3 reflected = sum * (2 * M_PI / (rows * columns));
		check((reflected - vec3(.812, .733, .507)).length() < .005, "Gold hemispherical reflectance");
	}

	struct ConstantOne
	{
		double turbulence(vec3, int = 0) const { return 1.; }
	};

	void transmittance(const hittable& volume, const ray& r, double limit, double length)
	{
		constexpr int trials = 100000;
		int hits = 0;
		for (int j = 0; j < trials; ++j)
		{
			hit_result h{};
			h.u = h.v = -999.;
			if (volume.hit(r, r.min_t(), limit, h))
			{
				++hits;
				check(h.u == 0 && h.v == 0 && h.mat && h.frac >= r.min_t() && h.frac <= limit,
					"Medium must initialize a hit within the visible segment");
			}
		}
		check(std::abs(double(hits) / trials - (1. - exp(-length))) < .01, "Unit-density free paths");
	}

	void media()
	{
		auto boundary = make_shared<sphere>(vec3(), 1.);
		auto fog = make_shared<uniform_medium>(boundary, 1., white);
		ConstantOne noise;
		cloud<ConstantOne, ConstantOne> clouds(boundary, 1., white, noise, noise);
		const ray outside({0, 0, -2}, {0, 0, 1}), inside(vec3(), {0, 0, 1});
		for (const hittable* volume : std::array<const hittable*, 2>{fog.get(), &clouds})
		{
			transmittance(*volume, outside, 2., 1.);
			transmittance(*volume, inside, .5, .5 - ray::epsilon);
			transmittance(*volume, outside, infinity, 2.);
		}
		transmittance(bvh({fog}, 0, 0), outside, infinity, 2.);

		auto regions = make_shared<hittable_list>();
		regions->add_hittable(boundary);
		regions->add_hittable(make_shared<sphere>(vec3(0, 0, 4), 1.));
		// First sphere contributes two units, second contributes half a unit.
		transmittance(uniform_medium(regions, 1., white), ray({0, 0, -2}, {0, 0, 2}), 2.75, 2.5);
	}

	void assets()
	{
		// The test runner supplies an isolated working directory for these fixtures.
		std::ofstream("gray.pgm", std::ios::binary) << "P5\n3 1\n255\n" << "\x14\x64\xc8";
		image_texture copy;
		{
			image_texture gray("gray.pgm");
			copy = gray;
		}
		check(near(copy.sample(0, 1, {}) * 255, 20 * white) &&
			near(copy.sample(1, 1, {}) * 255, 200 * white), "Grayscale expansion and copy lifetime");

		mesh model;
		hit_result h{};
		const ray r({.25, .25, 1}, {0, 0, -1});
		check(!model.hit(r, 0, infinity, h) && !model.load_from_obj("x"), "Empty mesh");
		const char* geometry =
			"v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nvt 1 0\nvt 0 1\n"
			"vn 0 0 1\nvn .8 0 .6\nvn 0 .8 .6\n";
		std::ofstream("valid.obj") << geometry << "f -3/-3/-3 -2/-2/-2 -1/-1/-1\n";
		check(model.load_from_obj("valid.obj") && model.hit(r, 0, infinity, h) &&
			near(h.norm, vec3::unit({.2, .2, .8})) && h.u == .25 && h.v == .25,
			"Relative OBJ indices, normalized shading normal and UVs");

		for (auto face : {"0 2 3", "1 2 4", "1 2", "1 2 3 1", "1/1 2 3", "1//8 2//2 3//3", "1 2 a"})
		{
			std::ofstream("bad.obj") << geometry << "f " << face << '\n';
			check(!model.load_from_obj("bad.obj") && model.hit(r, 0, infinity, h),
				"Invalid OBJ reload must preserve the previous mesh");
		}
	}

	void render(const parallel_tracer& tracer, unsigned w, unsigned h, unsigned samples)
	{
		std::vector<unsigned> writes(w * h);
		std::atomic<unsigned> rays{0};
		const camera cam({0, 0, -5}, vec3(), {0, 1, 0}, 45, 1, 0, 5);
		tracer.render(w, h, cam, 0, 0, samples,
			[&](const ray&) { ++rays; return white; },
			[&](size_t pixel, vec3 value) {
				check(pixel < writes.size() && near(value, white), "Invalid output pixel");
				++writes[pixel];
			});
		check(rays == samples * w * h, "Each frame must use the requested sample budget");
		for (auto count : writes) check(count == 1, "Exactly one valid output per pixel");
	}

	void worker_failure()
	{
		const camera cam({0, 0, -5}, vec3(), {0, 1, 0}, 45, 1, 0, 5);
		std::atomic<unsigned> calls{0};
		std::promise<void> second_started, first_exited;
		auto ready = second_started.get_future();
		auto cancelled = first_exited.get_future();
		try
		{
			parallel_tracer(2).render(256, 128, cam, 0, 1, 64,
				[&](const ray&) {
					// Hold the second worker inside its first sample until failure is published.
					const unsigned call = ++calls;
					if (call == 1)
					{
						first_exited.set_value_at_thread_exit();
						check(ready.wait_for(std::chrono::seconds(5)) == std::future_status::ready,
							"Second worker did not start");
						throw std::runtime_error("shader failed");
					}
					if (call == 2)
					{
						second_started.set_value();
						check(cancelled.wait_for(std::chrono::seconds(5)) == std::future_status::ready,
							"First worker did not exit");
					}
					return white;
				},
				[](size_t, vec3) {});
		}
		catch (const std::runtime_error& error)
		{
			check(std::string(error.what()) == "shader failed", "Worker exception");
			check(calls == 2, "Failed worker must cancel outstanding sample batches immediately");
			return;
		}
		throw std::runtime_error("Missing worker exception");
	}

	struct emitting_mirror : material
	{
		mutable int visits = 0;

		vec3 emit(const ray&, const hit_result&) const override
		{
			++visits;
			return {.125, 0, 0};
		}

		bool scatter(const scatter_context& ctx, scatter_record& record) const override
		{
			record = {ray(ctx.hit.pos, -ctx.incoming.dir(), ctx.incoming.tm()), {.5, 1, 1}};
			return true;
		}
	};

	void rendered_image()
	{
		scenes::scene s{};
		s.width = 3;
		s.height = 1;
		s.samples = 5;
		s.max_depth = 1;
		s.position = {0, 0, -5};
		s.up = {0, 1, 0};
		s.vfov = 45;
		s.focus_distance = 5;
		s.world = make_shared<hittable_list>();
		auto verify = [&](vec3 background, unsigned workers, vec3 expected) {
			s.background = background;
			renderer::render(s, workers).save_png("background.png");
			int w, h, channels;
			auto pixels = std::unique_ptr<stbi_uc, decltype(&stbi_image_free)>(
				stbi_load("background.png", &w, &h, &channels, STBI_rgb), stbi_image_free);
			check(pixels && w == s.width && h == s.height && channels == 3, "PNG dimensions");
			for (int i = 0; i < w * h * channels; ++i)
				check(pixels.get()[i] == expected[i % 3], "Rendered RGB value");
		};
		verify({0, 0.25, 1}, 0, {0, 128, 255});
		verify({4, -1, 0.0625}, 3, {255, 0, 64});

		// A diffuse hit at the depth limit contributes no sky. One more bounce
		// returns the sky multiplied by the albedo (cosine-weighted sampling).
		s.world->add_hittable(make_shared<xy_rect>(-100, 100, -100, 100, 0, false,
			make_shared<lambertian>(vec3(.2, .4, .8))));
		verify(white, 1, {});
		s.max_depth = 2;
		verify(white, 1, {114, 161, 228});

		// A camera inside this mirror cannot escape. Its red emission sums to
		// .125 * (1 + .5 + .25 + ...) = .25, or 128 after gamma correction.
		s.world->list.clear();
		auto mirror = make_shared<emitting_mirror>();
		s.world->add_hittable(make_shared<sphere>(s.position, 10, mirror));
		s.width = s.samples = 1;
		s.max_depth = 1000000;
		verify(white, 1, {128, 0, 0});
		check(mirror->visits == s.max_depth, "Deep paths must honor the requested bounce count");
		std::filesystem::remove("background.png");
	}
}

int main() try
{
	geometry();
	sampling();
	mixed_sampling();
	material_sampling();
	glossy_material();
	media();
	assets();
	scene_tests();

	const parallel_tracer tracer(4, 8);
	render(tracer, 2, 2, 1);
	render(tracer, 4, 2, 7);
	render(tracer, 97, 41, 8);
	render(tracer, 1, 1, 3);
	render(parallel_tracer(0, 2), 5, 3, 2);
	render(parallel_tracer(7, 5), 23, 17, 11);
	worker_failure();
	rendered_image();
	std::cout << "All regression checks passed.\n";
	return 0;
}
catch (const std::exception& e)
{
	std::cerr << "Regression check failed: " << e.what() << '\n';
	return 1;
}
