#pragma once

#include "hittable.h"

class mesh : public hittable
{
public:
	mesh() = default;
	mesh(const char* file, const std::shared_ptr<material>& m);
	// Instances share immutable triangles and their BVH, with a separate surface.
	mesh(const mesh& geometry, const std::shared_ptr<material>& m) : mat(m), faces(geometry.faces) {}

	bool load_from_obj(const char* obj_file);

	virtual bool hit(const ray& r, double t_min, double t_max, hit_result& res) const override;
	virtual bool bounding_box(double tm0, double tm1, aabb& bbox) const override;

private:
	std::shared_ptr<material> mat;
	std::shared_ptr<hittable> faces;
};
