#pragma once
#include "sim.hpp"
#include <string>

// Everything that is needed to get back to the same picture: a small text file, one "key value" per line.
struct Setup {
	Settings s;
	std::string model;      // path of the 3D model, empty for an example
	int example = 0;        // Shape, if there is no model file
	int up_axis = 0;
	int quality = 1;
	float width=0.5f, height=0.5f; // tunnel, relative to its length
	Vec3 position_mm;       // of the model, from the middle of the tunnel
	float unit_mm = 0;      // mm per unit of the model file; with it, a model file that was changed keeps its scale
	Vec3 model_center;      // in file units; with it, fans stay in place when the model file was changed
	CameraState camera;
};

std::string write_setup(const Setup& setup);
Setup read_setup(const std::string& text); // throws std::runtime_error if this is no setup
void save_setup(const std::string& path, const Setup& setup); // replaces the file in one go; throws std::runtime_error
Setup load_setup(const std::string& path); // throws std::runtime_error
