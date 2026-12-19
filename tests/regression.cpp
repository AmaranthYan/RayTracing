#include <atomic>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include "3d/bvh.h"
#include "hittable/medium.h"
#include "hittable/mesh.h"
#include "material/glossy.h"
#include "parallel/parallel_tracer.h"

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

	std::atomic<unsigned> rays{0};

	vec3 shade(const ray&, const std::shared_ptr<hittable>&, const std::shared_ptr<hittable>&, int)
	{
		++rays;
		return white;
	}

	void capture(size_t pixel, vec3 value, void* data)
	{
		auto& writes = *static_cast<std::vector<unsigned>*>(data);
		if (pixel >= writes.size() || !near(value, white)) writes[0] += 2;
		else ++writes[pixel];
	}

	template<unsigned Samples>
	void render(parallel_tracer<4, 8>& tracer, unsigned w, unsigned h)
	{
		std::vector<unsigned> writes(w * h);
		rays = 0;
		const camera cam({0, 0, -5}, vec3(), {0, 1, 0}, 45, 1, 0, 5);
		tracer.render<Samples, 5>(w, h, cam, nullptr, nullptr, 0, 0, &writes);
		check(rays == Samples * w * h, "Each frame must use the requested sample budget");
		for (auto count : writes) check(count == 1, "Exactly one valid output per pixel");
	}
}

int main() try
{
	geometry();
	sampling();
	glossy_material();
	media();
	assets();

	parallel_tracer<4, 8> tracer(shade, capture);
	render<1>(tracer, 2, 2);
	render<7>(tracer, 4, 2);
	render<8>(tracer, 97, 41);
	render<3>(tracer, 1, 1);
	std::cout << "All regression checks passed.\n";
	return 0;
}
catch (const std::exception& e)
{
	std::cerr << "Regression check failed: " << e.what() << '\n';
	return 1;
}
