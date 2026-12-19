#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>
#include "../camera.h"
#include "../hittable/hittable.h"

template<unsigned THREADS, unsigned BUFFER = 32768>
class parallel_tracer
{
	static_assert(THREADS > 0 && BUFFER > 0, "Rendering requires workers and buffer space");

public:
	using ray_shader = vec3(*)(const ray& r, const std::shared_ptr<hittable>& world, const std::shared_ptr<hittable>& lights, int depth);
	using data_writer = void(*)(size_t pixel, vec3 color, void* data);

	parallel_tracer(ray_shader trace_func, data_writer output_func) : trace(trace_func), output(output_func) {}

	template<unsigned SAMPLES, unsigned DEPTH>
	void render(unsigned width, unsigned height, const camera& cam, const std::shared_ptr<hittable>& world, const std::shared_ptr<hittable>& lights, double time0, double time1, void* out);

private:
	struct pixel_work
	{
		size_t index;
		std::atomic<unsigned> claimed{ 0 };
		std::atomic<unsigned> done{ 0 };
		std::array<vec3, THREADS> sums;
	};

	ray_shader trace;
	data_writer output;
};

template<unsigned THREADS, unsigned BUFFER>
template<unsigned SAMPLES, unsigned DEPTH>
void parallel_tracer<THREADS, BUFFER>::render(unsigned width, unsigned height, const camera& cam, const std::shared_ptr<hittable>& world, const std::shared_ptr<hittable>& lights, double time0, double time1, void* out)
{
	static_assert(SAMPLES > 0, "At least one sample per pixel is required");
	if (!width || !height) return;
	if (width > std::numeric_limits<size_t>::max() / height)
		throw std::overflow_error("Image dimensions overflow the pixel index");

	const size_t pixels = static_cast<size_t>(width) * height;
	constexpr unsigned jobs = SAMPLES < THREADS ? SAMPLES : THREADS;
	constexpr unsigned retired = std::numeric_limits<unsigned>::max();

	// Each frame starts with fresh counters and only as many slots as it can use.
	std::vector<pixel_work> buffer(std::min<size_t>(pixels, BUFFER));
	for (size_t i = 0; i < buffer.size(); ++i)
		buffer[i].index = i;

	auto render_pixel = [&]()
	{
		size_t finished = 0;
		while (finished < buffer.size())
		{
			finished = 0;
			for (auto& pixel : buffer)
			{
				auto slot = pixel.claimed.load(std::memory_order_relaxed);
				while (slot < jobs && !pixel.claimed.compare_exchange_weak(slot, slot + 1, std::memory_order_acquire)) {}
				if (slot >= jobs)
				{
					finished += slot == retired;
					continue;
				}

				const auto x = pixel.index % width;
				const auto y = height - 1 - pixel.index / width;
				const unsigned count = SAMPLES / jobs + (slot < SAMPLES % jobs);
				vec3 sum;
				for (unsigned s = 0; s < count; ++s)
				{
					double u = (x + drand()) / width;
					double v = (y + drand()) / height;
					auto sample = trace(cam.get_ray(u, v, time0, time1), world, lights, DEPTH);
					for (int c = 0; c < 3; ++c)
						if (std::isfinite(sample[c])) sum[c] += sample[c];
				}

				pixel.sums[slot] = sum;
				pixel.done.fetch_add(1, std::memory_order_release);
			}
		}
	};

	std::array<std::thread, THREADS> workers;
	for (auto& worker : workers)
		worker = std::thread(render_pixel);

	// Only this thread writes output. All jobs publish their sums before reuse.
	size_t completed = 0;
	auto last_report = std::chrono::steady_clock::now();
	while (completed < pixels)
	{
		for (auto& pixel : buffer)
		{
			if (pixel.done.load(std::memory_order_acquire) != jobs) continue;

			const size_t index = pixel.index;
			vec3 sum;
			for (unsigned slot = 0; slot < jobs; ++slot)
				sum += pixel.sums[slot];

			const bool more = pixels - index > buffer.size();
			if (more) pixel.index += buffer.size();
			pixel.done.store(0, std::memory_order_relaxed);
			pixel.claimed.store(more ? 0 : retired, std::memory_order_release);

			output(index, sum / SAMPLES, out);
			++completed;
		}

		const auto now = std::chrono::steady_clock::now();
		if (completed == pixels || now - last_report >= std::chrono::seconds(1))
		{
			std::cout << "rendering progress " << 100.0 * completed / pixels << "%" << std::endl;
			last_report = now;
		}
	}

	for (auto& worker : workers)
		worker.join();
}
