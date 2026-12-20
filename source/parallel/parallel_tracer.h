#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <exception>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>
#include <vector>
#include "../camera.h"

class parallel_tracer
{
public:
	explicit parallel_tracer(unsigned workers, size_t capacity = 32768)
		: worker_count(std::max(1u, workers)), buffer_size(capacity)
	{
		if (!capacity) throw std::invalid_argument("Rendering requires buffer space");
	}

	template<class Trace, class Write>
	void render(unsigned width, unsigned height, const camera& cam, double time0, double time1,
		unsigned samples, Trace trace, Write output) const;

private:
	struct pixel_work
	{
		size_t index;
		std::atomic<unsigned> claimed{0};
		std::atomic<unsigned> done{0};
		vec3* sums;
	};

	unsigned worker_count;
	size_t buffer_size;
};

template<class Trace, class Write>
void parallel_tracer::render(unsigned width, unsigned height, const camera& cam, double time0, double time1,
	unsigned samples, Trace trace, Write output) const
{
	if (!samples) throw std::invalid_argument("Positive sample count required");
	if (!width || !height) return;
	if (width > std::numeric_limits<size_t>::max() / height)
		throw std::overflow_error("Image dimensions overflow the pixel index");

	const size_t pixels = static_cast<size_t>(width) * height;
	const unsigned jobs = std::min(samples, worker_count);
	constexpr unsigned retired = std::numeric_limits<unsigned>::max();

	// Each frame starts with fresh counters and only as many slots as it can use.
	std::vector<pixel_work> buffer(std::min(pixels, buffer_size));
	if (buffer.size() > std::vector<vec3>().max_size() / jobs)
		throw std::length_error("Sample buffer is too large");
	std::vector<vec3> sums(buffer.size() * jobs);
	for (size_t i = 0; i < buffer.size(); ++i)
	{
		buffer[i].index = i;
		buffer[i].sums = sums.data() + i * jobs;
	}

	std::atomic<bool> stop{false};
	auto render_pixels = [&]()
	{
		size_t finished = 0;
		while (finished < buffer.size() && !stop.load(std::memory_order_relaxed))
		{
			finished = 0;
			for (auto& pixel : buffer)
			{
				if (stop.load(std::memory_order_relaxed)) return;
				auto slot = pixel.claimed.load(std::memory_order_relaxed);
				while (slot < jobs && !pixel.claimed.compare_exchange_weak(slot, slot + 1, std::memory_order_acquire)) {}
				if (slot >= jobs)
				{
					finished += slot == retired;
					continue;
				}

				const auto x = pixel.index % width;
				const auto y = height - 1 - pixel.index / width;
				const unsigned count = samples / jobs + (slot < samples % jobs);
				vec3 sum;
				for (unsigned s = 0; s < count; ++s)
				{
					// A single slot can contain thousands of samples.
					if (stop.load(std::memory_order_relaxed)) return;
					double u = (x + drand()) / width;
					double v = (y + drand()) / height;
					const auto sample = trace(cam.get_ray(u, v, time0, time1));
					for (int c = 0; c < 3; ++c)
						if (std::isfinite(sample[c])) sum[c] += sample[c];
				}

				pixel.sums[slot] = sum;
				pixel.done.fetch_add(1, std::memory_order_release);
			}
		}
	};

	auto merge = [&]()
	{
		// Only this thread writes output. All jobs publish their sums before reuse.
		size_t completed = 0;
		auto last_report = std::chrono::steady_clock::now();
		while (completed < pixels && !stop.load(std::memory_order_relaxed))
		{
			for (auto& pixel : buffer)
			{
				if (pixel.done.load(std::memory_order_acquire) != jobs) continue;
				if (stop.load(std::memory_order_relaxed)) return;

				const size_t index = pixel.index;
				vec3 sum;
				for (unsigned slot = 0; slot < jobs; ++slot)
					sum += pixel.sums[slot];

				const bool more = pixels - index > buffer.size();
				if (more) pixel.index += buffer.size();
				pixel.done.store(0, std::memory_order_relaxed);
				pixel.claimed.store(more ? 0 : retired, std::memory_order_release);

				output(index, sum / samples);
				++completed;
			}

			const auto now = std::chrono::steady_clock::now();
			if (completed == pixels || now - last_report >= std::chrono::seconds(1))
			{
				std::cout << "rendering progress " << 100.0 * completed / pixels << "%" << std::endl;
				last_report = now;
			}
		}
	};

	// A failed launch, shader or writer must still release every joinable worker.
	const size_t count = std::min<size_t>(worker_count, sums.size());
	std::cout << "Rendering with " << count << (count == 1 ? " worker thread\n" : " worker threads\n");
	std::vector<std::thread> workers;
	workers.reserve(count);
	std::exception_ptr failure;
	auto run = [&](auto& task) {
		try { task(); }
		catch (...)
		{
			if (!stop.exchange(true)) failure = std::current_exception();
		}
	};
	auto dispatch = [&]() {
		for (size_t i = 0; i < count && !stop.load(std::memory_order_relaxed); ++i)
			workers.emplace_back([&]() { run(render_pixels); });
		merge();
	};
	run(dispatch);
	for (auto& worker : workers) worker.join();
	if (failure) std::rethrow_exception(failure);
}
