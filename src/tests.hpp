#pragma once
#include "sim.hpp"
#include <functional>
#include <string>

int run_tests(const std::string& only); // "" runs all

struct ScriptApp { // what the script can do besides using mouse and settings
	std::function<void(const std::string&)> open;
	std::function<void(float, float)> tunnel;
	std::function<void()> duct;
	std::function<int()> tab; // open tab: 2 fans, 3 model, 4 tunnel
	std::function<void(const std::string&)> save, load; // setups
	std::function<Vec3(Vec3)> cube; // screen position of a point (-1..1) on the view cube
};
// scripted session for --test-ui
bool run_script_step(int frame, float width, float height, Sim& sim, Settings& s, const ScriptApp& app);
std::string script_screenshot(int frame);
bool script_done(int frame);
