#define STB_IMAGE_WRITE_IMPLEMENTATION
#define _CRT_SECURE_NO_WARNINGS 1

#include "image.h"
#include "../lib/stb_image_write.h"
#include <fstream>
#include <limits>
#include <stdexcept>

namespace renderer
{
	image::image(unsigned w, unsigned h) : width(w), height(h)
	{
		constexpr unsigned max_bytes = std::numeric_limits<int>::max();
		if (!w || !h || w > (max_bytes - 1) / 3 || h > max_bytes / (w * 3 + 1))
			throw std::length_error("Invalid PNG dimensions");
		pixels.resize(static_cast<size_t>(w) * h * 3);
	}

	void image::set_pixel(size_t index, vec3 linear)
	{
		if (index >= pixels.size() / 3) throw std::out_of_range("Invalid pixel index");
		// Gamma 2 correction after averaging the linear samples.
		for (int c = 0; c < 3; ++c)
		{
			const double value = std::sqrt(std::max(0.0, linear[c]));
			pixels[3 * index + c] = static_cast<unsigned char>(std::min(255.0, value * 256));
		}
	}

	void image::save_png(const std::filesystem::path& path) const
	{
		// Check the actual write and close too. stb's file helper ignores both errors.
		std::ofstream file(path, std::ios::binary);
		auto write = [](void* context, void* bytes, int count)
		{
			static_cast<std::ofstream*>(context)->write(static_cast<const char*>(bytes), count);
		};
		const bool encoded = file && stbi_write_png_to_func(write, &file, width, height, 3, pixels.data(), width * 3);
		file.close();
		if (!encoded || !file) throw std::runtime_error("Failed to write " + path.string());
	}
}
