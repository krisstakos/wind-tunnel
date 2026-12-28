#pragma once
#include "mesh.hpp"
#include <cstdint>

struct VoxelInfo {
	size_t solid_cells = 0;
	size_t frontal_cells = 0; // cells in the silhouette seen from the wind (x) direction
	bool watertight = true;   // false if the model has holes and had to be patched up
	bool clipped = false;     // part of the model is outside of the tunnel
};

// Fill mask (nx*ny*nz, x fastest) with 1 inside of the mesh. "points" are the triangle corners in cell units,
// relative to the center of the tunnel. Runs on the CPU, so the cost barely depends on the triangle count.
VoxelInfo voxelize(const std::vector<Vec3>& points, int nx, int ny, int nz, uint8_t* mask);
