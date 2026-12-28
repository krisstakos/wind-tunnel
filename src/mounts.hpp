#pragma once
#include "mesh.hpp"

// A place on the model that is made for a fan: an opening in a flat surface, or four screw holes in a square.
// Coordinates are those of the mesh (longest side = 1).
struct Mount {
	Vec3 center, normal, u; // on the surface; pointing away from the material; along one side of the fan frame
	float size = 140;       // mm, fitting standard fan
	bool screws = false;    // screw holes for exactly this fan
	bool enclosed = false;  // inside of the model, for example the inner side of a wall
};
std::vector<Mount> find_mounts(const TriMesh& mesh, float mm); // mm: length of the longest side; best places first
