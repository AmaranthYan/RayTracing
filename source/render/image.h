#pragma once

#include <filesystem>
#include <vector>
#include "../math/vec3.h"

namespace renderer
{
	class image
	{
	public:
		image(unsigned width, unsigned height);
		void set_pixel(size_t index, vec3 linear);
		void save_png(const std::filesystem::path& file) const;

	private:
		unsigned width, height;
		std::vector<unsigned char> pixels;
	};
}
