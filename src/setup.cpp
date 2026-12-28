#include "setup.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

using std::string;

static const char* const header = "wind-tunnel setup 1";

template<class F> static void visit(Fan& f, F&& field) {
	field("x", f.position.x); field("y", f.position.y); field("z", f.position.z);
	field("turn", f.turn); field("tilt", f.tilt); field("spin", f.spin); field("size", f.size);
	field("airflow", f.airflow); field("pressure", f.pressure); field("speed", f.speed);
}
template<class F> static void visit(Setup& a, F&& field) {
	Settings& s = a.s;
	field("model", a.model); field("example", a.example); field("up_axis", a.up_axis);
	field("unit_mm", a.unit_mm);
	field("center_x", a.model_center.x); field("center_y", a.model_center.y); field("center_z", a.model_center.z);
	field("quality", a.quality); field("tunnel_width", a.width); field("tunnel_height", a.height);
	field("wind_on", s.wind_on); field("wind", s.wind); field("density", s.density); field("viscosity", s.viscosity);
	field("real_size_m", s.real_size); field("size", s.size); field("ground", s.ground);
	field("x_mm", a.position_mm.x); field("y_mm", a.position_mm.y); field("z_mm", a.position_mm.z);
	field("yaw", s.yaw); field("pitch", s.pitch); field("roll", s.roll);
	field("fan_frames", s.fan_frames); field("swirl", s.swirl);
	field("see_through", s.see_through); field("show_model", s.show_model); field("show_arrows", s.show_arrows);
	field("show_streamlines", s.show_streamlines); field("show_vortices", s.show_vortices); field("show_slice", s.show_slice);
	field("surface_pressure", s.surface_pressure); field("show_cells", s.show_cells); field("slice_pressure", s.slice_pressure);
	field("slice_axis", s.slice_axis); field("slice_pos", s.slice_pos); field("arrows", s.arrows); field("arrow_size", s.arrow_size);
	field("arrows_near_model", s.arrows_near_model); field("color_max", s.color_max); field("vortex_detail", s.vortex_detail);
	field("camera_rx", a.camera.rx); field("camera_ry", a.camera.ry); field("camera_zoom", a.camera.zoom);
	field("camera_x", a.camera.focus.x); field("camera_y", a.camera.focus.y); field("camera_z", a.camera.focus.z);
}

struct Writer {
	string out;
	void operator()(const char* key, const string& v) { out += string(key)+" "+v+"\n"; }
	void operator()(const char* key, float v) { char b[48]; snprintf(b, sizeof(b), "%.9g", v); (*this)(key, string(b)); }
	void operator()(const char* key, int v) { (*this)(key, std::to_string(v)); }
	void operator()(const char* key, bool v) { (*this)(key, string(v ? "1" : "0")); }
};
struct Reader { // sets the one field that is called key
	const string &key, &value;
	void operator()(const char* k, string& v) const { if(key==k) v = value; }
	void operator()(const char* k, float& v) const { if(key==k) { const float x = strtof(value.c_str(), nullptr); if(std::isfinite(x)) v = x; } }
	void operator()(const char* k, int& v) const { if(key==k) v = atoi(value.c_str()); }
	void operator()(const char* k, bool& v) const { if(key==k) v = atoi(value.c_str())!=0; }
};

string write_setup(const Setup& setup) {
	Setup a = setup;
	Writer w;
	w.out = string(header)+"\n";
	visit(a, w);
	for(Fan& f : a.s.fans) {
		w.out += "fan\n";
		visit(f, w);
	}
	return w.out;
}

Setup read_setup(const string& text) {
	std::istringstream in(text);
	string line;
	auto next = [&] {
		if(!std::getline(in, line)) return false;
		if(!line.empty()&&line.back()=='\r') line.pop_back();
		return true;
	};
	if(!next()||line!=header) throw std::runtime_error("this is not a wind tunnel setup");
	Setup a;
	Fan* fan = nullptr;
	while(next()) {
		if(line=="fan") {
			if((int)a.s.fans.size()>=Sim::MAX_FANS) break;
			a.s.fans.emplace_back();
			fan = &a.s.fans.back();
			continue;
		}
		const size_t k = line.find(' ');
		if(k==string::npos) continue;
		const string key=line.substr(0, k), value=line.substr(k+1);
		if(fan) visit(*fan, Reader{key, value});
		else visit(a, Reader{key, value});
	}
	// the file may have been edited by hand
	auto limit = [](auto& v, auto lo, auto hi) { v = std::clamp(v, lo, hi); };
	Settings& s = a.s;
	limit(a.example, 0, (int)SHAPE_COUNT-1); limit(a.up_axis, 0, 1); limit(a.quality, 0, 3);
	limit(a.width, 0.2f, 1.5f); limit(a.height, 0.2f, 1.5f);
	limit(s.wind, 0.1f, 100.0f); limit(s.density, 0.05f, 2000.0f); limit(s.viscosity, 1e-6f, 100.0f);
	limit(s.real_size, 0.001f, 1000.0f); limit(s.size, 0.05f, 6.0f);
	limit(s.swirl, 0.0f, 0.6f); limit(s.slice_axis, 0, 2); limit(s.slice_pos, -0.5f, 0.5f); limit(s.arrows, 100, 20000);
	limit(s.arrow_size, 0.3f, 3.0f); limit(s.color_max, 0.5f, 3.0f); limit(s.vortex_detail, 0.0f, 1.0f);
	for(Fan& f : s.fans) { limit(f.size, 10.0f, 1000.0f); limit(f.airflow, 1.0f, 100000.0f); limit(f.pressure, 1.0f, 500.0f); limit(f.speed, 0.0f, 1.0f); }
	return a;
}

void save_setup(const string& path, const Setup& setup) {
	namespace fs = std::filesystem;
	std::error_code ec;
	fs::create_directories(fs::path(path).parent_path(), ec);
	const string part = path+".part";
	{
		std::ofstream f(part, std::ios::binary);
		f << write_setup(setup);
		f.close();
		if(!f) { fs::remove(part, ec); throw std::runtime_error("can't write "+path); }
	}
	fs::rename(part, path, ec);
	if(ec) throw std::runtime_error("can't write "+path);
}

Setup load_setup(const string& path) {
	std::ifstream f(path, std::ios::binary);
	if(!f) throw std::runtime_error("can't open the file");
	std::stringstream text;
	text << f.rdbuf();
	Setup a = read_setup(text.str());
	if(!a.model.empty()) { // moved together with the setup?
		namespace fs = std::filesystem;
		std::error_code ec;
		const fs::path beside = fs::path(path).parent_path()/fs::path(a.model).filename();
		if(!fs::exists(a.model, ec)&&fs::exists(beside, ec)) a.model = beside.string();
	}
	return a;
}
