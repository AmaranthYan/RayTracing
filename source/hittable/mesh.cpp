#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include "mesh.h"
#include "../3d/bvh.h"

namespace
{
	// Positive OBJ indices start at one. Negative ones count back from the
	// records defined before this face, with -1 denoting the most recent.
	bool read_index(std::istream& input, size_t count, int& index)
	{
		int value;
		if (!(input >> value) || value == 0 || count > std::numeric_limits<int>::max())
			return false;
		index = value > 0 ? value - 1 : static_cast<int>(count) + value;
		return index >= 0 && static_cast<size_t>(index) < count;
	}
}

mesh::mesh(const char* file, const std::shared_ptr<material>& m) : mat(m)
{
	if (!load_from_obj(file))
		throw std::runtime_error(std::string("Cannot load mesh ") + (file ? file : "(null)"));
}

bool mesh::load_from_obj(const char* obj_file)
{
	const std::string path = obj_file ? obj_file : "";
	if (path.size() < 4 || path.compare(path.size() - 4, 4, ".obj") != 0)
	{
		std::cerr << "Expected an OBJ file, got " << path << std::endl;
		return false;
	}

	std::ifstream fs(path);
	if (!fs)
	{
		std::cerr << "Failed to open " << path << std::endl;
		return false;
	}

	// Triangles retain their own shared references. A failed reload must not
	// invalidate either the previous BVH or meshes sharing its geometry.
	auto vertices = std::make_shared<std::vector<vec3>>();
	auto normals = std::make_shared<std::vector<vec3>>();
	auto uvs = std::make_shared<std::vector<triangle::text_coord>>();
	std::vector<std::shared_ptr<hittable>> triangles;
	size_t line_number = 0;
	auto fail = [&](const char* reason)
	{
		std::cerr << path << '(' << line_number << ") " << reason << std::endl;
		return false;
	};

	std::string line;
	while (std::getline(fs, line))
	{
		++line_number;
		std::istringstream record(line.substr(0, line.find('#')));
		std::string type;
		if (!(record >> type)) continue;

		if (type == "v" || type == "vn")
		{
			vec3 v;
			if (!(record >> v.x >> v.y >> v.z) || !std::isfinite(v.length_sqr()))
				return fail("Invalid vertex or normal");
			(type == "v" ? vertices : normals)->push_back(v);
		}
		else if (type == "vt")
		{
			double u, v;
			if (!(record >> u >> v) || !std::isfinite(u) || !std::isfinite(v))
				return fail("Invalid texture coordinates");
			uvs->emplace_back(u, v);
		}
		else if (type == "f")
		{
			int vi[3], ti[3] = { -1, -1, -1 }, ni[3] = { -1, -1, -1 };
			std::string token;
			for (int i = 0; i < 3; ++i)
			{
				if (!(record >> token)) return fail("Face has fewer than three corners");
				std::istringstream corner(token);
				if (!read_index(corner, vertices->size(), vi[i])) return fail("Invalid vertex index");

				// Accept v, v/vt, v//vn and v/vt/vn.
				if (corner.peek() == '/')
				{
					corner.get();
					if (corner.peek() != '/' && !read_index(corner, uvs->size(), ti[i]))
						return fail("Invalid texture index");
					if (corner.peek() == '/')
					{
						corner.get();
						if (!read_index(corner, normals->size(), ni[i])) return fail("Invalid normal index");
					}
				}
				if (corner.peek() != std::char_traits<char>::eof()) return fail("Invalid face index");
				if ((ti[i] < 0) != (ti[0] < 0) || (ni[i] < 0) != (ni[0] < 0))
					return fail("Inconsistent attributes within a face");
			}
			if (record >> token) return fail("Only triangular OBJ faces are supported");

			if (ni[0] >= 0 && ti[0] >= 0)
				triangles.push_back(std::make_shared<triangle>(vertices, vi, normals, ni, uvs, ti, nullptr));
			else if (ni[0] >= 0)
				triangles.push_back(std::make_shared<triangle>(vertices, vi, normals, ni, nullptr));
			else if (ti[0] >= 0)
				triangles.push_back(std::make_shared<triangle>(vertices, vi, uvs, ti, nullptr));
			else
				triangles.push_back(std::make_shared<triangle>(vertices, vi, nullptr));
		}
	}

	if (fs.bad()) return fail("Read error");
	if (triangles.empty()) return fail("No triangles found");

	// Static OBJ faces remain valid throughout any scene's shutter interval.
	auto tree = std::make_shared<bvh>(triangles, std::numeric_limits<double>::lowest(), std::numeric_limits<double>::max());
#ifdef DEBUG_BVH
	bvh::_debug_tint(tree, DEBUG_BVH_LEVEL);
#endif
	faces = tree;
	return true;
}

bool mesh::hit(const ray& r, double t_min, double t_max, hit_result& res) const
{
	if (!faces || !faces->hit(r, t_min, t_max, res)) return false;
	if (!res.mat) res.mat = mat; // Preserve any DEBUG_BVH tint.
	return true;
}

bool mesh::bounding_box(double tm0, double tm1, aabb& bbox) const
{
	return faces && faces->bounding_box(tm0, tm1, bbox);
}
