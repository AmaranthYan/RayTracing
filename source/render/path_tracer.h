#pragma once

#include "image.h"
#include "../scene/scene.h"
#include <thread>

namespace renderer
{
	image render(const scenes::scene& scene, unsigned workers = std::thread::hardware_concurrency());
}
