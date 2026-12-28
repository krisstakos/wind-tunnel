#include "sim.hpp"
#include "mounts.hpp"
#include "setup.hpp"
#include "tests.hpp"
#include "imgui.h"
#include "imgui_internal.h"
#include "backends/imgui_impl_glfw.h"
#include "backends/imgui_impl_opengl3.h"
#include "lodepng.hpp"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <mutex>
#include <stdexcept>
#include <thread>
#ifndef GL_CLAMP_TO_EDGE
#define GL_CLAMP_TO_EDGE 0x812F
#endif
#ifndef GL_BGRA
#define GL_BGRA 0x80E1
#endif
#ifndef GL_TEXTURE_SWIZZLE_A
#define GL_TEXTURE_SWIZZLE_A 0x8E45
#endif

using std::string;
typedef std::chrono::steady_clock Clock;
static double seconds_since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now()-t).count(); }

struct Quality { const char* name; int nx, ny, nz; const char* hint; };
static const Quality qualities[] = {
	{ "Fast",     192,  96,  96, "1.8 million cells. Best for playing around." },
	{ "Balanced", 256, 128, 128, "4.2 million cells." },
	{ "Fine",     336, 176, 160, "9.5 million cells. The flow moves slowly." },
	{ "Ultra",    432, 208, 208, "18.7 million cells. For patient people and pretty pictures." },
};
struct Fluid { const char* name; float density, viscosity; };
static const Fluid fluids[] = { // about 20 degrees C
	{ "Air", 1.204f, 1.82e-5f }, { "Water", 998.0f, 1.0e-3f }, { "Olive oil", 911.0f, 0.084f }, { "Honey", 1420.0f, 10.0f }, { "Helium", 0.166f, 1.96e-5f },
};

struct App {
	Sim sim;
	Settings s;
	int quality=1, wanted_quality=1;
	struct Shape2 { float w, h; bool operator!=(const Shape2& o) const { return w!=o.w||h!=o.h; } };
	Shape2 aspect={0.5f, 0.5f}, wanted_aspect={0.5f, 0.5f}, edited_aspect={0.5f, 0.5f}; // tunnel width and height / length
	bool paused = false;
	float speed = 1.0f;
	double ms_per_step = 4.0;
	string message;
	bool message_is_error = false;
	Clock::time_point message_time;
	int up_axis = 0; // 0 = as in the file, 1 = y up
	string model_path;
	Shape example = SHAPE_CAR; // if there is no model_path
	string setup_dir;  // where setups are kept
	string setup_name; // the one that was opened or saved last
	string autosaved;  // content of the last automatic save
	Clock::time_point autosave_time = Clock::now();
	bool restoring = false; // a setup waits for the tunnel to be rebuilt
	Setup restore;
	bool show_axes = true;
	bool want_save = false; // open the save window
	char name_input[96] = "";
	GLuint texture = 0;
	// file dialog result, filled by a background thread
	std::mutex dialog_mutex;
	string dialog_result;
	std::atomic<bool> dialog_open{false};
	// mouse
	enum Drag { NONE, ORBIT, MOVE, ROTATE, PAN, CUBE, FAN_MOVE, FAN_DEPTH, FAN_SIZE } drag = NONE;
	Vec3 grab_point, grab_position;
	int fan = 0; // selected
	enum Tab { NO_TAB, WIND, FANS, MODEL, TUNNEL, VIEW } tab=WIND, show_tab=NO_TAB; // show_tab: open this one next
	Vec3 cube_target;        // view that a click on the cube leads to, 0 0 0: none
	bool cube_dragged = false;
	Fan grab_fan; // as it was when the mouse button went down
	bool snapped=false, placing=false; // placing: the next click on the model puts the selected fan there
	std::vector<Mount> mounts; // places for fans on the model
	float mounts_mm = -1;      // real size they were searched for
	float shown_turn = 0;
	bool want_shot = false;

	void say(const string& text, bool error=false) {
		message = text;
		message_is_error = error;
		message_time = Clock::now();
		if(error) fprintf(stderr, "%s\n", text.c_str());
	}
	void fit_model() { // choose a size and position that leaves room for the air to go around
		s.yaw = s.pitch = s.roll = 0;
		fit_tunnel();
	}
	void fit_tunnel() { // make the tunnel large enough for the whole model, however it is rotated
		const Mat3 R = rotation(s.roll, s.pitch, s.yaw);
		const Vec3 m = sim.mesh().half;
		auto extent = [&](int i) { return 2.0f*(fabsf(R.m[i][0])*m.x+fabsf(R.m[i][1])*m.y+fabsf(R.m[i][2])*m.z); };
		const float along = s.wind_on ? 0.32f : 0.45f, across = s.wind_on ? 0.40f : 0.65f; // still air needs less room around the model
		s.size = std::min({along/std::max(extent(0), 0.01f), across*aspect.w/std::max(extent(1), 0.01f), across*aspect.h/std::max(extent(2), 0.01f), along});
		s.position = {s.wind_on ? -0.18f : 0.0f, 0, 0};
	}
	void scale_tunnel(float size) { // keeps the middle of the tunnel at the same place of the model
		size = std::clamp(size, 0.05f, 6.0f);
		const float k = size/s.size;
		s.position = k*s.position;
		s.size = size;
	}
	void inspect(Vec3 point) { // shrink the tunnel around a point on the model
		const float k = std::min(2.5f*s.size, 6.0f)/s.size;
		const Vec3 p = point-sim.model_origin();
		s.size *= k;
		s.position = {-k*p.x/sim.nx(), -k*p.y/sim.ny(), -k*p.z/sim.nz()};
		const float height = k*(point.z+0.5f*sim.nz()); // of the point above the ground
		if(s.ground&&height>0.6f*sim.nz()) s.ground = false;
		sim.apply(s);
		sim.restart();
		sim.reset_camera();
		say("Tunnel zoomed in. Double-click again to go closer, or use \"Fit whole model\".");
	}
	float mm() const { return 1000.0f*s.real_size; } // model units -> mm
	Mat3 model_rotation() const { return rotation(s.roll, s.pitch, s.yaw); }
	void put_fan_on_side(Fan& f, int side) { // side: 0..5 = -x +x -y +y -z +z of the tunnel; outside of the model, blowing in
		const Mat3 R = model_rotation();
		const Vec3 m = mm()*sim.mesh().half;
		const int i = side/2;
		const float half = fabsf(R.m[i][0])*m.x+fabsf(R.m[i][1])*m.y+fabsf(R.m[i][2])*m.z; // of the rotated model
		const float sign = side&1 ? 1 : -1;
		const Vec3 out = {i==0 ? sign : 0, i==1 ? sign : 0, i==2 ? sign : 0};
		f.position = (half+0.5f*f.thickness())*(R.back()*out);
		f.aim(R.back()*(-1.0f*out));
		f.align(R.back()*Vec3{i==0 ? 0.0f : 1.0f, i==0 ? 1.0f : 0.0f, 0});
	}
	void find_places() {
		if(mounts_mm==mm()) return;
		mounts_mm = mm();
		mounts = find_mounts(sim.mesh(), mounts_mm);
	}
	Vec3 mounted_position(const Mount& m, float thickness) const { return mm()*m.center+(0.5f*thickness)*m.normal; }
	Vec3 mount_on_screen(const Mount& m) const { return sim.model_origin()+(s.size*sim.nx())*(model_rotation()*m.center); } // center in cells
	bool taken(const Mount& m, int except=-1) const { // by another fan
		for(int i=0; i<(int)s.fans.size(); i++) if(i!=except&&length(s.fans[i].position-mounted_position(m, s.fans[i].thickness()))<0.4f*std::max(m.size, s.fans[i].size)) return true;
		return false;
	}
	void mount(Fan& f, const Mount& m) const { // keeps blowing in or out as it did
		Vec3 axis, u, v;
		f.axes(axis, u, v);
		const bool out = dot(axis, m.normal)>0.5f;
		if(m.screws||f.size<0.95f*m.size||f.size>1.3f*m.size) resize_fan(f, m.size);
		f.aim((out ? 1.0f : -1.0f)*m.normal);
		f.align(m.u);
		f.position = mounted_position(m, f.thickness());
	}
	void snap_to_next_place(Fan& f) { // the closest one, or the next in the list if it is already on one
		find_places();
		int now=-1, best=-1;
		float distance = 1e30f;
		const int n = (int)mounts.size();
		for(int i=0; i<n; i++) if(length(f.position-mounted_position(mounts[i], f.thickness()))<1) now = i;
		if(now>=0) { for(int k=1; k<n&&best<0; k++) if(!taken(mounts[(now+k)%n], fan)) best = (now+k)%n; }
		else for(int pass=0; pass<2&&best<0; pass++) for(int i=0; i<n; i++) { // first those on the outside
			const float d = length(f.position-mounted_position(mounts[i], f.thickness()));
			if(mounts[i].enclosed==(pass==1)&&d<distance&&!taken(mounts[i], fan)) { distance = d; best = i; }
		}
		if(best>=0) mount(f, mounts[best]);
		else if(now>=0) say("This is the only free opening for a fan.");
		else say("No opening or screw holes for a fan found. Use \"Place by click\" for any flat spot.");
	}
	void place_on_surface(Fan& f, Vec3 point, Vec3 normal) { // both in tunnel coordinates (cells)
		const Mat3 back = model_rotation().back();
		const Vec3 n = back*normal, p = (1000*sim.cell_size())*(back*(point-sim.model_origin()));
		find_places();
		for(const Mount& m : mounts) if(dot(m.normal, n)>0.99f&&!taken(m, fan)) {
			const Vec3 r = p-mm()*m.center;
			if(fabsf(dot(r, n))<1.5f&&length(r)<0.75f*m.size) { mount(f, m); return; }
		}
		Vec3 axis, u, v;
		f.axes(axis, u, v);
		f.aim((dot(axis, n)>0.5f ? 1.0f : -1.0f)*n);
		const Vec3 x={1, 0, 0}, y={0, 1, 0};
		f.align(fabsf(n.x)<0.7f ? x-dot(x, n)*n : y-dot(y, n)*n);
		f.position = p+(0.5f*f.thickness())*n;
	}
	void add_fan(bool beside, int place=-1) { // place: index into mounts, or -1 for the best free one
		if((int)s.fans.size()>=Sim::MAX_FANS) return;
		Fan f;
		if(beside&&!s.fans.empty()) { // copy the selected fan, on the free side
			f = s.fans[fan];
			Vec3 axis, u, v;
			f.axes(axis, u, v);
			auto taken = [&](Vec3 p) { for(const Fan& o : s.fans) if(length(o.position-p)<0.6f*f.size) return true; return false; };
			Vec3 right=f.position+f.size*u, left=f.position-f.size*u;
			while(taken(right)) right = right+f.size*u;
			while(taken(left)) left = left-f.size*u;
			f.position = length(right)<=length(left) ? right : left; // the one closer to the middle of the model
		} else {
			if(!s.fans.empty()) f = s.fans[fan]; // same kind of fan
			put_fan_on_side(f, 0);
			find_places();
			for(int i=0; i<(int)mounts.size()&&place<0; i++) if(!mounts[i].enclosed&&!taken(mounts[i])) place = i;
			if(place>=0&&place<(int)mounts.size()) { put_fan_on_side(f, 0); f.aim(-1.0f*mounts[place].normal); mount(f, mounts[place]); }
		}
		if(s.fans.empty()) { // first fan: switch from wind tunnel to still room
			s.wind_on = false;
			s.see_through = true;
			s.ground = false;
			fit_tunnel();
			sim.apply(s);
			sim.restart();
			if(sim.ready()) sim.reset_camera();
			say("Wind is off, so only the fans move the air. Drag a fan near an opening and it snaps on.");
		}
		s.fans.push_back(f);
		fan = (int)s.fans.size()-1;
		show_tab = FANS;
	}
	static void resize_fan(Fan& f, float size) { // the airflow of similar fans grows with their area
		size = std::clamp(size, 10.0f, 1000.0f);
		f.airflow *= size*size/(f.size*f.size);
		f.size = size;
	}
	void set_mesh(TriMesh mesh) {
		mounts_mm = -1;
		mounts.clear();
		placing = false;
		sim.set_mesh(std::move(mesh));
		fit_model();
		sim.apply(s);
		sim.restart();
		if(sim.ready()) sim.reset_camera();
	}
	// ---- setups
	static constexpr const char* last_session = "Last session";
	string setup_path(const string& name) const { return setup_dir+"/"+name+".tunnel"; }
	Vec3 tunnel_mm() const { return (1000.0f*sim.cell_size())*Vec3{(float)sim.nx(), (float)sim.ny(), (float)sim.nz()}; }
	Vec3 position_mm() const { const Vec3 t = tunnel_mm(); return {s.position.x*t.x, s.position.y*t.y, s.position.z*t.z}; }
	void set_position_mm(Vec3 p) { const Vec3 t = tunnel_mm(); s.position = {p.x/t.x, p.y/t.y, p.z/t.z}; }
	Setup setup() const {
		Setup a;
		a.s = s;
		a.model = model_path;
		a.example = example;
		a.up_axis = up_axis;
		a.quality = quality;
		a.width = aspect.w;
		a.height = aspect.h;
		a.position_mm = position_mm();
		if(!model_path.empty()&&sim.mesh().source_size>0) {
			a.unit_mm = mm()/sim.mesh().source_size;
			a.model_center = sim.mesh().source_center;
		}
		a.camera = sim.camera_state();
		return a;
	}
	void save(string name) {
		for(char& c : name) if(c=='/'||(unsigned char)c<32) c = '-';
		while(!name.empty()&&(name.back()==' '||name.back()=='.')) name.pop_back();
		while(!name.empty()&&(name[0]==' '||name[0]=='.')) name.erase(0, 1);
		if(name.empty()) { say("Type a name for the setup.", true); return; }
		try {
			save_setup(setup_path(name), setup());
			setup_name = name;
			say("Saved the setup \""+name+"\"");
		} catch(const std::exception& e) { say(string("Saving failed: ")+e.what(), true); }
	}
	void autosave() { // so that closing the window never loses anything
		if(seconds_since(autosave_time)<2||!sim.ready()||restoring||setup_dir.empty()) return;
		autosave_time = Clock::now();
		Setup a = setup();
		a.camera = CameraState(); // looking around is no change
		const string text = write_setup(a);
		if(autosaved.empty()) { autosaved = text; return; } // nothing was changed yet
		if(text==autosaved) return;
		const string path = setup_path(last_session);
		if(!autosave_started) { // keep the one of the session before
			std::error_code ec;
			std::filesystem::rename(path, setup_path("Session before last"), ec);
			autosave_started = true;
		}
		try { save_setup(path, setup()); autosaved = text; }
		catch(const std::exception& e) { if(!autosave_failed) say(string("Automatic saving failed: ")+e.what(), true); autosave_failed = true; }
	}
	bool autosave_started=false, autosave_failed=false;
	void open_setup(const string& path) {
		Setup a;
		try { a = load_setup(path); }
		catch(const std::exception& e) { say(std::filesystem::path(path).filename().string()+": "+e.what(), true); return; }
		if(a.model.empty()) load_shape((Shape)a.example);
		else {
			const int old_axis = up_axis;
			up_axis = a.up_axis;
			if(!open(a.model)) { up_axis = old_axis; say("The 3D model of this setup can't be opened: "+a.model, true); return; }
			const TriMesh& m = sim.mesh();
			if(a.unit_mm>0) { // the model file may have been changed since
				const float length = a.s.real_size/a.s.size; // of the tunnel
				const Vec3 moved = a.unit_mm*(a.model_center-m.source_center);
				a.s.real_size = std::clamp(0.001f*a.unit_mm*m.source_size, 0.001f, 1000.0f);
				a.s.size = std::clamp(a.s.real_size/length, 0.05f, 6.0f);
				for(Fan& f : a.s.fans) f.position = f.position+moved;
				a.position_mm = a.position_mm-rotation(a.s.roll, a.s.pitch, a.s.yaw)*moved;
			}
		}
		const string name = std::filesystem::path(path).stem().string();
		setup_name = name==last_session||name=="Session before last" ? "" : name;
		restore = a;
		restoring = true;
		wanted_quality = a.quality;
		wanted_aspect = edited_aspect = {a.width, a.height};
		if(wanted_quality==quality&&!(wanted_aspect!=aspect)) finish_restore(); // else create() does it
	}
	void finish_restore() {
		restoring = false;
		s = restore.s;
		sim.apply(s); // position_mm needs the new cell size
		set_position_mm(restore.position_mm);
		sim.apply(s);
		sim.restart();
		sim.reset_camera();
		sim.set_camera_state(restore.camera);
		fan = 0;
		show_tab = s.fans.empty() ? MODEL : FANS;
		say(setup_name.empty() ? "Opened the last session" : "Opened the setup \""+setup_name+"\"");
	}
	bool open(const string& path) {
		if(std::filesystem::path(path).extension()==".tunnel") { open_setup(path); return true; }
		try {
			TriMesh m = load_mesh(path);
			if(up_axis==1) m.y_up_to_z_up();
			s.real_size = std::clamp(m.unit*m.source_size, 0.001f, 1000.0f);
			char size[64];
			snprintf(size, sizeof(size), m.unit==1.0f ? ", %.3g m long" : ", %.4g mm long if the file is in mm", m.unit==1.0f ? s.real_size : 1000*s.real_size);
			const string info = m.name+": "+std::to_string(m.triangles())+" triangles"+size;
			s.fans.clear();
			s.wind_on = true;
			model_path = path;
			s.ground = false;
			set_mesh(std::move(m));
			setup_name.clear();
			say("Loaded "+info);
			return true;
		} catch(const std::exception& e) {
			const size_t k = path.find_last_of('/');
			say(path.substr(k==string::npos ? 0 : k+1)+": "+e.what(), true);
		}
		return false;
	}
	void load_shape(Shape shape) {
		static const float sizes[SHAPE_COUNT] = { 4.3f, 0.2f, 1.0f, 1.0f, 1.0f, 0.5f, 0.428f };
		model_path.clear();
		setup_name.clear();
		example = shape;
		s.real_size = sizes[shape];
		s.ground = shape==SHAPE_CAR;
		s.fans.clear();
		s.wind_on = true;
		s.see_through = false;
		set_mesh(make_shape(shape));
		if(shape==SHAPE_DUCT) {
			for(int i=0; i<3; i++) add_fan(i>0);
			fan = 0;
		}
	}
	void show_file_dialog() {
		if(dialog_open.exchange(true)) return;
		std::thread([this] {
			string result;
			int status = -1;
			if(FILE* p = popen("zenity --file-selection --title='Open 3D model' --file-filter='3D models and setups | *.stl *.STL *.obj *.OBJ *.glb *.GLB *.gltf *.tunnel' --file-filter='All files | *' 2>/dev/null", "r")) {
				char b[4096];
				while(fgets(b, sizeof(b), p)) result += b;
				status = pclose(p);
			}
			while(!result.empty()&&result.back()=='\n') result.pop_back();
			std::lock_guard<std::mutex> lock(dialog_mutex);
			dialog_result = status==0x7F00 ? "?" : result; // 127: zenity is not installed
			dialog_open = false;
		}).detach();
	}
	bool create() {
		string error;
		const Quality& preset = qualities[wanted_quality];
		struct { int nx, ny, nz; } q = { preset.nx, preset.ny, preset.nz };
		if(wanted_aspect!=Shape2{0.5f, 0.5f}) { // same number of cells, other shape
			const double nx = std::cbrt((double)q.nx*q.ny*q.nz/(wanted_aspect.w*wanted_aspect.h));
			auto cells = [](double n) { return std::max(32, 8*(int)(n/8.0+0.25)); };
			q = { cells(nx), cells(nx*wanted_aspect.w), cells(nx*wanted_aspect.h) };
		}
		if(!sim.create(q.nx, q.ny, q.nz, error)) {
			say(error, true);
			wanted_quality = quality;
			wanted_aspect = edited_aspect = aspect;
			if(restoring&&sim.ready()) finish_restore();
			return false;
		}
		quality = wanted_quality;
		s.position.y *= aspect.w/wanted_aspect.w;
		s.position.z *= aspect.h/wanted_aspect.h;
		aspect = wanted_aspect;
		ms_per_step = 4.0*q.nx*q.ny*q.nz/4.2e6;
		sim.apply(s);
		sim.reset_camera();
		if(restoring) finish_restore();
		return true;
	}
};

// ---------------------------------------------------------------- user interface

static void style() {
	ImGuiStyle& st = ImGui::GetStyle();
	ImGui::StyleColorsDark();
	st.WindowRounding=0; st.FrameRounding=5; st.GrabRounding=5; st.PopupRounding=6;
	st.WindowBorderSize=0; st.FramePadding={8, 5}; st.ItemSpacing={8, 7}; st.WindowPadding={14, 12};
	ImVec4* c = st.Colors;
	c[ImGuiCol_WindowBg] = {0.085f, 0.105f, 0.135f, 1};
	c[ImGuiCol_PopupBg] = {0.10f, 0.12f, 0.155f, 1};
	c[ImGuiCol_FrameBg] = {0.15f, 0.185f, 0.235f, 1};
	c[ImGuiCol_FrameBgHovered] = {0.19f, 0.235f, 0.30f, 1};
	c[ImGuiCol_FrameBgActive] = {0.22f, 0.27f, 0.35f, 1};
	c[ImGuiCol_Button] = {0.18f, 0.24f, 0.32f, 1};
	c[ImGuiCol_ButtonHovered] = {0.23f, 0.33f, 0.45f, 1};
	c[ImGuiCol_ButtonActive] = {0.16f, 0.42f, 0.62f, 1};
	c[ImGuiCol_SliderGrab] = c[ImGuiCol_CheckMark] = {0.30f, 0.72f, 0.95f, 1};
	c[ImGuiCol_SliderGrabActive] = {0.5f, 0.85f, 1, 1};
	c[ImGuiCol_Header] = {0.13f, 0.165f, 0.215f, 1};
	c[ImGuiCol_HeaderHovered] = {0.18f, 0.24f, 0.32f, 1};
	c[ImGuiCol_HeaderActive] = {0.2f, 0.28f, 0.38f, 1};
	c[ImGuiCol_TextDisabled] = {0.60f, 0.66f, 0.74f, 1};
}
static void hint(const char* text) {
	if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayNormal|ImGuiHoveredFlags_NoSharedDelay)) ImGui::SetTooltip("%s", text);
}
static bool slider(const char* label, float* v, float lo, float hi, const char* format, const char* tip=nullptr, ImGuiSliderFlags flags=0) {
	ImGui::TextUnformatted(label);
	if(tip) hint(tip);
	ImGui::SetNextItemWidth(-1);
	ImGui::PushID(label);
	const bool changed = ImGui::SliderFloat("##v", v, lo, hi, format, flags|ImGuiSliderFlags_AlwaysClamp);
	hint(tip ? tip : "Ctrl+click to type a number");
	ImGui::PopID();
	return changed;
}
static string force_text(float newton) {
	char b[64];
	const float a = fabsf(newton);
	if(a>=1000) snprintf(b, sizeof(b), "%.2f kN", newton/1000);
	else if(a>=1) snprintf(b, sizeof(b), "%.1f N", newton);
	else snprintf(b, sizeof(b), "%.2f mN", newton*1000);
	return b;
}
static string time_text(double s) {
	char b[64];
	if(s>=1) snprintf(b, sizeof(b), "%.2f s", s);
	else if(s>=1e-3) snprintf(b, sizeof(b), "%.2f ms", s*1e3);
	else snprintf(b, sizeof(b), "%.2f us", s*1e6);
	return b;
}

static Vec3 position_limit(const App& app) { // the model may go as far as its far end just reaching the tunnel
	const Sim& sim = app.sim;
	if(!sim.ready()) return {0.5f, 0.5f, 0.5f};
	const Vec3 h = sim.model_half_size();
	return {std::max(0.5f, 0.45f+h.x/sim.nx()), std::max(0.5f, 0.45f+h.y/sim.ny()), std::max(0.5f, 0.45f+h.z/sim.nz())};
}

static const ImU32 axis_colors[3] = { IM_COL32(255, 105, 95, 255), IM_COL32(115, 220, 105, 255), IM_COL32(105, 165, 255, 255) };
static const char* const axis_names[3] = { "X", "Y", "Z" };

static bool xyz(const char* label, Vec3& mm, Vec3 limit, float width, bool lock_z=false) { // three numbers in a row
	ImGui::TextUnformatted(label);
	ImGui::PushID(label);
	bool changed = false;
	float* const v[3] = { &mm.x, &mm.y, &mm.z };
	const float l[3] = { limit.x, limit.y, limit.z };
	const float name=14, field=(width-3*name-2*8)/3;
	for(int i=0; i<3; i++) {
		if(i) ImGui::SameLine(0, 8);
		ImGui::PushID(i);
		ImGui::AlignTextToFramePadding();
		ImGui::PushStyleColor(ImGuiCol_Text, axis_colors[i]);
		ImGui::TextUnformatted(axis_names[i]);
		ImGui::PopStyleColor();
		ImGui::SameLine(0, name-ImGui::CalcTextSize(axis_names[i]).x);
		ImGui::SetNextItemWidth(field);
		ImGui::BeginDisabled(i==2&&lock_z);
		changed |= ImGui::DragFloat("##v", v[i], std::max(0.002f*l[i], 0.1f), -l[i], l[i], l[i]<20 ? "%.2f" : "%.1f", ImGuiSliderFlags_AlwaysClamp);
		ImGui::EndDisabled();
		hint("Click to type a number, or drag left and right.");
		ImGui::PopID();
	}
	ImGui::PopID();
	return changed;
}

static void panel(App& app, float width, float height) {
	Settings& s = app.s;
	Sim& sim = app.sim;
	ImGui::SetNextWindowPos({0, 0});
	ImGui::SetNextWindowSize({width, height});
	ImGui::Begin("panel", nullptr, ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoResize|ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoCollapse|ImGuiWindowFlags_NoSavedSettings);
	const float gap = ImGui::GetStyle().ItemSpacing.x;
	float full=ImGui::GetContentRegionAvail().x, half=(full-gap)/2;

	if(ImGui::Button("Open 3D model...", {full, 36})) app.show_file_dialog();
	hint("STL, OBJ, GLB or glTF. You can also drop a file on the window.");
	ImGui::SetNextItemWidth(half);
	if(ImGui::BeginCombo("##examples", "Examples")) {
		for(int i=0; i<SHAPE_COUNT; i++) if(ImGui::Selectable(shape_names[i])) app.load_shape((Shape)i);
		ImGui::EndCombo();
	}
	ImGui::SameLine();
	ImGui::SetNextItemWidth(half);
	if(ImGui::Combo("##up", &app.up_axis, "Z is up\0Y is up\0")&&!app.model_path.empty()) { const string p=app.model_path; app.open(p); }
	hint("Which direction is up in STL and OBJ files. Change it if your model lies on its side.");
	if(ImGui::Button("Save setup...", {half, 0})||app.want_save) {
		app.want_save = false;
		string name = !app.setup_name.empty() ? app.setup_name : std::filesystem::path(sim.mesh().name).stem().string();
		snprintf(app.name_input, sizeof(app.name_input), "%s", name.c_str());
		ImGui::OpenPopup("save");
	}
	hint("Keeps the model, all fans, all settings and the view. Ctrl+S");
	if(ImGui::BeginPopup("save")) {
		ImGui::TextUnformatted("Name of this setup");
		if(ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
		ImGui::SetNextItemWidth(300);
		bool ok = ImGui::InputText("##name", app.name_input, sizeof(app.name_input), ImGuiInputTextFlags_EnterReturnsTrue|ImGuiInputTextFlags_AutoSelectAll);
		std::error_code ec;
		const bool exists = app.name_input[0]&&std::filesystem::exists(app.setup_path(app.name_input), ec);
		ok |= ImGui::Button(exists ? "Replace the existing one" : "Save");
		ImGui::SameLine();
		const bool cancel = ImGui::Button("Cancel");
		if(ok) app.save(app.name_input);
		if(ok||cancel) ImGui::CloseCurrentPopup();
		ImGui::EndPopup();
	}
	ImGui::SameLine();
	ImGui::SetNextItemWidth(half);
	if(ImGui::BeginCombo("##setups", "Open setup")) {
		namespace fs = std::filesystem;
		std::vector<std::pair<fs::file_time_type, fs::path>> files;
		std::error_code ec;
		for(fs::directory_iterator i(app.setup_dir, ec), end; !ec&&i!=end; i.increment(ec)) {
			std::error_code e;
			if(i->path().extension()==".tunnel") files.push_back({i->last_write_time(e), i->path()});
		}
		std::sort(files.begin(), files.end(), [](const auto& a, const auto& b) { return a.first>b.first; }); // newest first
		for(const auto& f : files) if(ImGui::Selectable(f.second.stem().c_str(), f.second.stem()==app.setup_name)) app.open_setup(f.second.string());
		if(files.empty()) ImGui::TextDisabled("Nothing saved yet");
		ImGui::EndCombo();
	}
	ImGui::TextDisabled("%s", app.setup_name.empty() ? sim.mesh().name.c_str() : (app.setup_name+"  ("+sim.mesh().name+")").c_str());

	if(ImGui::Button(app.paused ? "Resume" : "Pause", {half, 0})) app.paused = !app.paused;
	hint("Space");
	ImGui::SameLine();
	if(ImGui::Button("Restart flow", {half, 0})) sim.restart();

	auto tab = [&](const char* name, App::Tab id) {
		if(!ImGui::BeginTabItem(name, nullptr, app.show_tab==id ? ImGuiTabItemFlags_SetSelected : 0)) return false;
		if(app.show_tab==id) app.show_tab = App::NO_TAB;
		app.tab = id;
		ImGui::BeginChild("content", {0, -2.6f*ImGui::GetTextLineHeightWithSpacing()});
		full = ImGui::GetContentRegionAvail().x; // the scrollbar takes some space
		half = (full-gap)/2;
		return true;
	};
	auto end_tab = [] { ImGui::EndChild(); ImGui::EndTabItem(); };
	if(ImGui::BeginTabBar("tabs")) {
	if(tab("Wind", App::WIND)) {
		char b[64];
		if(ImGui::Checkbox("Wind", &s.wind_on)) { app.fit_tunnel(); sim.apply(s); sim.restart(); sim.reset_camera(); }
		hint("Off: still air, only fans move it.");
		ImGui::BeginDisabled(!s.wind_on);
		snprintf(b, sizeof(b), "%%.1f m/s  (%.0f km/h)", s.wind*3.6f);
		slider("Wind speed", &s.wind, 0.1f, 100.0f, b, nullptr, ImGuiSliderFlags_Logarithmic);
		ImGui::EndDisabled();
		int current = -1;
		for(int i=0; i<IM_ARRAYSIZE(fluids); i++) if(s.density==fluids[i].density&&s.viscosity==fluids[i].viscosity) current = i;
		ImGui::TextUnformatted("Fluid");
		ImGui::SetNextItemWidth(-1);
		if(ImGui::BeginCombo("##fluid", current>=0 ? fluids[current].name : "Custom")) {
			for(int i=0; i<IM_ARRAYSIZE(fluids); i++) if(ImGui::Selectable(fluids[i].name, i==current)) { s.density=fluids[i].density; s.viscosity=fluids[i].viscosity; }
			ImGui::EndCombo();
		}
		slider("Density", &s.density, 0.05f, 2000.0f, "%.3f kg/m3", "Denser fluid pushes harder on the model.", ImGuiSliderFlags_Logarithmic);
		slider("Viscosity", &s.viscosity, 1e-6f, 100.0f, "%.3g Pa s", "How thick the fluid is. Honey is about 500,000 times thicker than air.", ImGuiSliderFlags_Logarithmic);
		end_tab();
	}
	if(tab("Fans", App::FANS)) {
		const bool full_up = (int)s.fans.size()>=Sim::MAX_FANS;
		ImGui::BeginDisabled(full_up);
		if(ImGui::Button("Add fan", {half, 0})) app.add_fan(false);
		ImGui::SameLine();
		ImGui::BeginDisabled(s.fans.empty());
		if(ImGui::Button("Copy beside", {half, 0})) app.add_fan(true);
		hint("Another fan like the selected one, right next to it.");
		ImGui::EndDisabled();
		ImGui::EndDisabled();
		app.fan = std::clamp(app.fan, 0, std::max((int)s.fans.size()-1, 0));
		if(s.fans.empty()) ImGui::TextWrapped("Add a fan to blow air through a duct or a case. Leave the fan itself out of your 3D model, only keep the opening for it.");
		else {
			for(int i=0; i<(int)s.fans.size(); i++) {
				if(i%4) ImGui::SameLine();
				char name[16];
				snprintf(name, sizeof(name), "Fan %d", i+1);
				const bool on = i==app.fan;
				if(on) ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
				if(ImGui::Button(name, {(full-3*gap)/4, 0})) app.fan = i;
				if(on) ImGui::PopStyleColor();
			}
			ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
			ImGui::TextWrapped("Drag a fan: move, snaps to openings. Corner: resize. Shift+drag: forward / back. Ctrl: no snapping.");
			ImGui::PopStyleColor();
			Fan& f = s.fans[app.fan];
			ImGui::TextUnformatted("Size");
			const float bw = (full-4*gap)/5;
			static const int sizes[] = { 80, 92, 120, 140, 200 };
			for(int i=0; i<5; i++) {
				if(i) ImGui::SameLine();
				if(ImGui::Button(std::to_string(sizes[i]).c_str(), {bw, 0})) App::resize_fan(f, (float)sizes[i]);
			}
			float size = f.size;
			ImGui::SetNextItemWidth(-1);
			if(ImGui::SliderFloat("##fansize", &size, 20, 500, "%.0f mm", ImGuiSliderFlags_Logarithmic|ImGuiSliderFlags_AlwaysClamp)) App::resize_fan(f, size);
			hint("Outer size of the frame. Or drag a corner of the fan. The airflow is adjusted to the new area.");
			if(ImGui::Button("Snap to opening", {half, 0})) app.snap_to_next_place(f);
			hint("Finds the openings and screw holes for fans in the model, centers and aligns the fan and puts it flat on the surface. Press again for the next opening.");
			ImGui::SameLine();
			if(ImGui::Button(app.placing ? "Click the model" : "Place by click", {half, 0})) app.placing = !app.placing;
			hint("Then click any flat spot on the model.");
			ImGui::TextUnformatted("Put on this side, blowing in");
			static const char* const sides[] = { "-X", "+X", "-Y", "+Y", "-Z", "+Z" };
			for(int i=0; i<6; i++) {
				if(i) ImGui::SameLine(0, 4);
				if(ImGui::Button(sides[i], {(full-20)/6, 0})) app.put_fan_on_side(f, i);
			}
			const Vec3 h = app.mm()*sim.mesh().half;
			const float room = 2*f.size;
			// Fans are stored relative to the model, but shown along the X, Y, Z of the tunnel, so that all axes agree.
			const Mat3 R=app.model_rotation(), back=R.back();
			Vec3 place = R*f.position;
			for(float* x : {&place.x, &place.y, &place.z}) if(fabsf(*x)<0.005f) *x = 0;
			const float reach = std::max({h.x, h.y, h.z})+room;
			if(xyz("Position (mm from model middle)", place, {reach, reach, reach}, full)) f.position = back*place;
			Vec3 axis, u, v;
			f.axes(axis, u, v);
			Fan world;
			world.turn = app.shown_turn;
			world.aim(R*axis);
			app.shown_turn = world.turn;
			bool aimed = slider("Turn (around Z)", &world.turn, -180, 180, "%.0f deg", "0: blows toward +X, 90: toward +Y");
			aimed |= slider("Tilt (up)", &world.tilt, -90, 90, "%.0f deg", "90: blows toward +Z, straight up");
			if(aimed) {
				app.shown_turn = world.turn;
				world.axes(axis, u, v);
				f.aim(back*axis);
				f.align(back*u);
			}
			if(ImGui::Button("Reverse airflow", {half, 0})) { f.aim(-1.0f*axis); f.align(u); }
			ImGui::SameLine();
			if(ImGui::Button("Delete fan", {half, 0})) s.fans.erase(s.fans.begin()+app.fan);
		}
		if(!s.fans.empty()) {
			app.fan = std::clamp(app.fan, 0, (int)s.fans.size()-1);
			Fan& f = s.fans[app.fan];
			char b[64];
			snprintf(b, sizeof(b), "%%.0f m3/h  (%.0f CFM)", f.airflow/1.699f);
			slider("Airflow (data sheet)", &f.airflow, 1, 2000, b, "Without resistance, as printed in the data sheet.", ImGuiSliderFlags_Logarithmic);
			snprintf(b, sizeof(b), "%%.1f Pa  (%.2f mmH2O)", f.pressure/9.807f);
			slider("Static pressure (data sheet)", &f.pressure, 1, 500, b, "How hard it can push against resistance. 1 mmH2O = 9.8 Pa.", ImGuiSliderFlags_Logarithmic);
			float percent = 100*f.speed;
			if(slider("Speed", &percent, 0, 100, "%.0f %%")) f.speed = 0.01f*percent;
			if(s.fans.size()>1&&ImGui::Button("Use this size, airflow and speed for all", {full, 0})) for(Fan& o : s.fans) { o.size=f.size; o.airflow=f.airflow; o.pressure=f.pressure; o.speed=f.speed; }
			if(ImGui::TreeNode("More")) {
				ImGui::Checkbox("Solid frame and hub", &s.fan_frames);
				hint("Turn off if your 3D model already contains the fan frame.");
				slider("Spin", &f.spin, -45, 45, "%.0f deg", "Turns the square frame around its own axis.");
				slider("Swirl", &s.swirl, 0, 0.6f, "%.2f", "How much the blades spin the air.");
				ImGui::TreePop();
			}
		}
		end_tab();
	}
	if(tab("Model", App::MODEL)) {
		slider("Real length", &s.real_size, 0.01f, 100.0f, "%.3g m", "Length of the longest side in the real world. Affects forces and turbulence.", ImGuiSliderFlags_Logarithmic);
		ImGui::Checkbox("Stand on ground", &s.ground);
		const Vec3 lim = position_limit(app);
		if(sim.ready()) {
			const Vec3 t = app.tunnel_mm();
			Vec3 p = app.position_mm();
			if(xyz("Position (mm from tunnel middle)", p, {lim.x*t.x, lim.y*t.y, lim.z*t.z}, full, s.ground)) app.set_position_mm(p);
		}
		slider("Turn (around Z)", &s.yaw, -180, 180, "%.0f deg");
		slider("Nose up / down (around Y)", &s.pitch, -180, 180, "%.0f deg");
		slider("Roll (around X)", &s.roll, -180, 180, "%.0f deg");
		auto quarter = [&](const char* name, float& angle) {
			if(ImGui::Button(name, {(full-2*gap)/3, 0})) { angle += 90; if(angle>180) angle -= 360; }
		};
		quarter("Turn 90", s.yaw); ImGui::SameLine();
		quarter("Pitch 90", s.pitch); ImGui::SameLine();
		quarter("Roll 90", s.roll);
		if(ImGui::Button("Reset placement", {full, 0})) app.fit_model();
		end_tab();
	}
	if(tab("Tunnel", App::TUNNEL)) {
		float length = s.real_size/s.size;
		if(slider("Length (X)", &length, s.real_size/6.0f, s.real_size/0.05f, "%.3g m", "A small tunnel around one part of the model shows much finer detail there. Width and height follow.", ImGuiSliderFlags_Logarithmic)) app.scale_tunnel(s.real_size/length);
		auto side = [&](const char* name, float& ratio) {
			float meters = ratio*length;
			if(slider(name, &meters, 0.2f*length, 1.5f*length, "%.3g m", "Applied when you let go. The number of cells stays the same.")) ratio = std::clamp(meters/length, 0.2f, 1.5f);
			if(!ImGui::IsAnyItemActive()&&app.edited_aspect!=app.wanted_aspect) app.wanted_aspect = app.edited_aspect;
		};
		side("Width (Y)", app.edited_aspect.w);
		side("Height (Z)", app.edited_aspect.h);
		ImGui::TextDisabled("Smallest visible detail: %.2g cm", 100.0f*length/std::max(sim.nx(), 1));
		if(ImGui::Button("Fit whole model", {half, 0})) { app.fit_tunnel(); sim.apply(s); sim.reset_camera(); }
		ImGui::SameLine();
		if(ImGui::Button("Reset shape", {half, 0})) app.edited_aspect = {0.5f, 0.5f};
		ImGui::SeparatorText("Quality and speed");
		ImGui::SetNextItemWidth(-1);
		if(ImGui::BeginCombo("##quality", qualities[app.quality].name)) {
			for(int i=0; i<IM_ARRAYSIZE(qualities); i++) {
				const Quality& q = qualities[i];
				const bool fits = sim.memory_needed_mb(q.nx, q.ny, q.nz)<=sim.memory_available_mb();
				if(ImGui::Selectable(q.name, i==app.quality, fits ? 0 : ImGuiSelectableFlags_Disabled)) app.wanted_quality = i;
				hint(fits ? q.hint : "Needs more video memory than your graphics card has.");
			}
			ImGui::EndCombo();
		}
		slider("Playback speed", &app.speed, 0.05f, 1.0f, "%.2f", "Lower for slow motion.");
		end_tab();
	}
	if(tab("View", App::VIEW)) {
		ImGui::Checkbox("Flow arrows", &s.show_arrows);
		if(s.show_arrows) {
			ImGui::Indent();
			ImGui::SetNextItemWidth(-1);
			ImGui::SliderInt("##count", &s.arrows, 100, 20000, "%d arrows", ImGuiSliderFlags_Logarithmic|ImGuiSliderFlags_AlwaysClamp);
			ImGui::SetNextItemWidth(-1);
			ImGui::SliderFloat("##arrowsize", &s.arrow_size, 0.3f, 3.0f, "size %.1f", ImGuiSliderFlags_AlwaysClamp);
			ImGui::Checkbox("Only near the model", &s.arrows_near_model);
			ImGui::Unindent();
		}
		ImGui::Checkbox("Vortices", &s.show_vortices);
		hint("Surfaces around swirling air.");
		if(s.show_vortices) {
			ImGui::Indent();
			ImGui::SetNextItemWidth(-1);
			ImGui::SliderFloat("##vortex", &s.vortex_detail, 0, 1, "detail %.2f", ImGuiSliderFlags_AlwaysClamp);
			ImGui::Unindent();
		}
		ImGui::Checkbox("Slice", &s.show_slice);
		ImGui::SameLine(half+gap);
		ImGui::Checkbox("Streamlines", &s.show_streamlines);
		if(s.show_slice||s.show_streamlines) {
			ImGui::Indent();
			ImGui::SetNextItemWidth(-1);
			ImGui::Combo("##axis", &s.slice_axis, "Across X (faces the wind)\0Across Y (upright, along the wind)\0Across Z (flat)\0");
			ImGui::SetNextItemWidth(-1);
			{
				const Vec3 t = app.tunnel_mm();
				const float l = s.slice_axis==0 ? t.x : s.slice_axis==1 ? t.y : t.z;
				float at = s.slice_pos*l;
				static const char* const formats[] = { "X = %.0f mm", "Y = %.0f mm", "Z = %.0f mm" };
				if(ImGui::SliderFloat("##slicepos", &at, -0.5f*l, 0.5f*l, formats[s.slice_axis], ImGuiSliderFlags_AlwaysClamp)) s.slice_pos = at/l;
			}
			if(s.show_slice) ImGui::Checkbox("Slice shows pressure", &s.slice_pressure);
			ImGui::Unindent();
		}
		ImGui::Checkbox("Model", &s.show_model);
		ImGui::SameLine(half+gap);
		ImGui::Checkbox("Pressure on it", &s.surface_pressure);
		hint("Red: the air pushes on the surface. Blue: suction.");
		if(s.show_model) {
			ImGui::Checkbox("See-through", &s.see_through);
			hint("Glass model, to look at the air inside.");
			ImGui::SameLine(half+gap);
			bool cells = s.show_cells||!sim.smooth_available();
			ImGui::BeginDisabled(!sim.smooth_available());
			if(ImGui::Checkbox("Show grid cells", &cells)) s.show_cells = cells;
			ImGui::EndDisabled();
			hint("The simulation builds your model from small cubes. This shows them. Higher quality makes them smaller.");
		}
		ImGui::Checkbox("X, Y, Z axes", &app.show_axes);
		hint("Fans: counted from the middle of the model. Everything else: from the middle of the tunnel.");
		slider("Color range", &s.color_max, 0.5f, 3.0f, "up to %.1f x wind or fan");
		if(ImGui::Button("Reset camera", {half, 0})) sim.reset_camera();
		ImGui::SameLine();
		if(ImGui::Button("Save picture", {half, 0})) app.want_shot = true;
		end_tab();
	}
	ImGui::EndTabBar();
	}
	ImGui::Spacing();
	ImGui::TextDisabled("Powered by FluidX3D, non-commercial use\n(c) Dr. Moritz Lehmann");
	ImGui::End();
}

static ImU32 rainbow(float x) { // same colors as colorscale_rainbow() in kernel.cpp
	x = std::clamp(6.0f*(1.0f-x), 0.0f, 6.0f);
	float r=0, g=0, b=0;
	if(x<1.2f) { r=1; g=x*0.83333333f; }
	else if(x<2) { r=2.5f-x*1.25f; g=1; }
	else if(x<3) { g=1; b=x-2; }
	else if(x<4) { g=4-x; b=1; }
	else if(x<5) { r=x*0.4f-1.6f; b=3-x*0.5f; }
	else { r=2.4f-x*0.4f; b=3-x*0.5f; }
	return ImGui::ColorConvertFloat4ToU32({r, g, b, 1});
}

struct View { // where the picture is on screen
	float x, y, w, h, scale;
	ImVec2 screen(float px, float py) const { return {x+0.5f*w+(px-0.5f*Sim::WIDTH)*scale, y+0.5f*h+(py-0.5f*Sim::HEIGHT)*scale}; }
	ImVec2 picture(ImVec2 p) const { return {(p.x-x-0.5f*w)/scale+0.5f*Sim::WIDTH, (p.y-y-0.5f*h)/scale+0.5f*Sim::HEIGHT}; }
};

// View cube in the corner: shows how the camera is turned. Drag it to turn freely, click a side, edge or corner to look from there.
static const float cube_radius = 64;
static ImVec2 cube_point(const Sim& sim, const View& v, Vec3 p) { // p: -1..1
	Vec3 right, down, toward;
	sim.camera_axes(right, down, toward);
	return {v.x+v.w-cube_radius-6+34*dot(p, right), v.y+cube_radius+4+34*dot(p, down)};
}
static bool view_cube(App& app, const View& v, bool draw) { // draws it, or handles clicks; true if the mouse is on it
	ImGuiIO& io = ImGui::GetIO();
	Sim& sim = app.sim;
	ImDrawList* d = ImGui::GetBackgroundDrawList();
	Vec3 right, down, toward;
	sim.camera_axes(right, down, toward);
	const ImVec2 c = cube_point(sim, v, {0, 0, 0});
	const ImVec2 mouse = io.MousePos;
	if(app.drag==App::CUBE&&!draw) {
		app.cube_dragged = app.cube_dragged||hypotf(mouse.x-io.MouseClickedPos[0].x, mouse.y-io.MouseClickedPos[0].y)>4;
		if(app.cube_dragged) sim.orbit(3*io.MouseDelta.x, 3*io.MouseDelta.y);
		else if(ImGui::IsMouseReleased(0)&&length(app.cube_target)>0) sim.look_from(app.cube_target);
		return true;
	}
	const bool near = !io.WantCaptureMouse&&app.drag==App::NONE&&hypotf(mouse.x-c.x, mouse.y-c.y)<cube_radius;
	if(draw) d->AddCircleFilled(c, cube_radius-2, IM_COL32(16, 21, 29, near||app.drag==App::CUBE ? 235 : 190), 48);
	auto unit = [](int axis, float sign) { return Vec3{axis==0 ? sign : 0, axis==1 ? sign : 0, axis==2 ? sign : 0}; };
	Vec3 target;
	bool hit = false;
	string tip;
	Vec3 corner;
	bool on_corner = false;
	for(int k=0; near&&k<8; k++) {
		const Vec3 p = {k&1 ? 1.0f : -1.0f, k&2 ? 1.0f : -1.0f, k&4 ? 1.0f : -1.0f};
		if(dot(p, toward)<0.2f) continue;
		const ImVec2 q = cube_point(sim, v, p);
		if(hypotf(q.x-mouse.x, q.y-mouse.y)<8) { corner = target = p; on_corner = hit = true; tip = "View from this corner"; }
	}
	ImVec2 edge_a, edge_b;
	bool on_edge = false;
	float nearest = 6;
	for(int axis=0; near&&!on_corner&&axis<3; axis++) for(int k=0; k<4; k++) { // edges parallel to this axis
		const Vec3 side1=unit((axis+1)%3, k&1 ? 1 : -1), side2=unit((axis+2)%3, k&2 ? 1 : -1), along=unit(axis, 1);
		if(std::max(dot(side1, toward), dot(side2, toward))<0.02f) continue; // behind the cube
		const ImVec2 a=cube_point(sim, v, side1+side2-along), b=cube_point(sim, v, side1+side2+along);
		const float x=b.x-a.x, y=b.y-a.y, l=x*x+y*y;
		if(l<100) continue; // points at the viewer
		const float t = std::clamp(((mouse.x-a.x)*x+(mouse.y-a.y)*y)/l, 0.0f, 1.0f);
		const float distance = hypotf(mouse.x-a.x-t*x, mouse.y-a.y-t*y);
		if(distance>=nearest) continue;
		nearest = distance;
		edge_a = a;
		edge_b = b;
		target = side1+side2;
		on_edge = hit = true;
		tip = "View from this edge";
	}
	for(int axis=0; axis<3; axis++) for(float sign : {-1.0f, 1.0f}) {
		const Vec3 n = unit(axis, sign);
		const float facing = dot(n, toward);
		if(facing<0.02f) continue;
		const Vec3 a=unit((axis+1)%3, 1), b=unit((axis+2)%3, 1);
		const ImVec2 q[4] = { cube_point(sim, v, n-a-b), cube_point(sim, v, n+a-b), cube_point(sim, v, n+a+b), cube_point(sim, v, n-a+b) };
		bool inside = near&&!on_corner&&!on_edge;
		float turn = 0;
		for(int i=0; i<4; i++) {
			const float side = (q[(i+1)%4].x-q[i].x)*(mouse.y-q[i].y)-(q[(i+1)%4].y-q[i].y)*(mouse.x-q[i].x);
			if(i==0) turn = side;
			else if(side*turn<=0) inside = false;
		}
		const string name = string(sign>0 ? "+" : "-")+axis_names[axis];
		if(inside) {
			const bool there = facing>0.999f; // already looking at this side: turn to the other one
			target = there ? unit(axis, -sign) : n;
			hit = true;
			tip = "View from "+(there ? string(sign>0 ? "-" : "+")+axis_names[axis] : name);
		}
		if(!draw) continue;
		const ImVec4 k = ImGui::ColorConvertU32ToFloat4(axis_colors[axis]);
		const float light = (sign>0 ? 0.62f : 0.36f)*(0.55f+0.45f*facing)+(inside ? 0.25f : 0);
		d->AddConvexPolyFilled(q, 4, ImGui::ColorConvertFloat4ToU32({k.x*light, k.y*light, k.z*light, 1}));
		d->AddPolyline(q, 4, IM_COL32(225, 232, 240, inside ? 255 : 120), ImDrawFlags_Closed, inside ? 2.0f : 1.0f);
		if(facing>0.3f) {
			const ImVec2 z=ImGui::CalcTextSize(name.c_str()), m=cube_point(sim, v, n);
			d->AddText({m.x-0.5f*z.x, m.y-0.5f*z.y}, IM_COL32_WHITE, name.c_str());
		}
	}
	if(draw&&on_edge) d->AddLine(edge_a, edge_b, IM_COL32(255, 210, 90, 255), 5);
	if(draw&&on_corner) d->AddCircleFilled(cube_point(sim, v, corner), 6, IM_COL32(255, 210, 90, 255));
	if(draw&&near) { // below the cube, not on top of it
		ImGui::SetNextWindowPos({v.x+v.w-8, v.y+2*cube_radius+8}, ImGuiCond_Always, {1, 0});
		ImGui::SetTooltip(hit ? "%s\nDrag to turn freely" : "Drag to turn freely", tip.c_str());
	}
	if(!draw&&near&&ImGui::IsMouseClicked(0)) {
		app.drag = App::CUBE;
		app.cube_dragged = false;
		app.cube_target = hit ? target : Vec3();
	}
	return near;
}

static void overlay(App& app, const View& v, bool busy) {
	Sim& sim = app.sim;
	const Settings& s = app.s;
	ImDrawList* d = ImGui::GetBackgroundDrawList();
	const ImU32 text=IM_COL32(225, 232, 240, 255), dim=IM_COL32(150, 165, 185, 255);
	d->PushClipRect({v.x, v.y}, {v.x+v.w, v.y+v.h});
	d->AddImage((ImTextureID)(intptr_t)app.texture, v.screen(0, 0), v.screen(Sim::WIDTH, Sim::HEIGHT));
	auto line = [&](Vec3 a, Vec3 b, ImU32 c, float t=1.0f) {
		float x0, y0, x1, y1;
		if(sim.project(a, x0, y0)&&sim.project(b, x1, y1)) d->AddLine(v.screen(x0, y0), v.screen(x1, y1), c, t);
	};
	const Vec3 h = {0.5f*sim.nx(), 0.5f*sim.ny(), 0.5f*sim.nz()};
	const ImU32 edge = IM_COL32(120, 150, 185, 90);
	for(int i=0; i<4; i++) {
		const float a=i&1 ? 1 : -1, b=i&2 ? 1 : -1;
		line({-h.x, a*h.y, b*h.z}, {h.x, a*h.y, b*h.z}, edge);
		line({a*h.x, -h.y, b*h.z}, {a*h.x, h.y, b*h.z}, edge);
		line({a*h.x, b*h.y, -h.z}, {a*h.x, b*h.y, h.z}, edge);
	}
	if(s.ground) for(int i=1; i<8; i++) {
		const ImU32 c = IM_COL32(120, 150, 185, 35);
		line({-h.x+i*h.x/4, -h.y, -h.z}, {-h.x+i*h.x/4, h.y, -h.z}, c);
		if(i<4) line({-h.x, -h.y+i*h.y/2, -h.z}, {h.x, -h.y+i*h.y/2, -h.z}, c);
	}
	for(int i=0; i<(int)s.fans.size(); i++) {
		const FanPose f = sim.fan_pose(s.fans[i]);
		const bool on = i==app.fan;
		const ImU32 c = on ? IM_COL32(255, 210, 90, 255) : IM_COL32(120, 215, 255, 190);
		const float t = on ? 2.0f : 1.3f;
		const Vec3 back=f.center-(0.5f*f.depth)*f.axis, front=f.center+(0.5f*f.depth)*f.axis;
		auto corner = [&](Vec3 o, int k) { return o+((k==0||k==3 ? -1 : 1)*f.half)*f.u+((k<2 ? -1 : 1)*f.half)*f.v; };
		for(int k=0; k<4; k++) {
			line(corner(back, k), corner(back, (k+1)%4), c, t);
			line(corner(front, k), corner(front, (k+1)%4), c, t);
			line(corner(back, k), corner(front, k), c, t);
			float x, y;
			if(on&&sim.project(corner(f.center, k), x, y)) d->AddCircleFilled(v.screen(x, y), 5, c); // resize handles
		}
		for(int k=0; k<32; k++) {
			auto at = [&](int j) { return f.center+(0.94f*f.half*cosf(0.19634954f*j))*f.u+(0.94f*f.half*sinf(0.19634954f*j))*f.v; };
			line(at(k), at(k+1), c, 1);
		}
		const Vec3 tip = f.center+(1.1f*f.half)*f.axis; // blowing direction
		line(f.center, tip, c, t);
		line(tip, tip-(0.3f*f.half)*f.axis+(0.2f*f.half)*f.u, c, t);
		line(tip, tip-(0.3f*f.half)*f.axis-(0.2f*f.half)*f.u, c, t);
		float x, y;
		char name[16];
		snprintf(name, sizeof(name), "%d", i+1);
		if(sim.project(corner(front, 2), x, y)) { const ImVec2 q=v.screen(x, y); d->AddText({q.x+7, q.y-18}, c, name); }
	}
	if(app.tab==App::FANS&&sim.ready()) { // free places for fans
		for(const Mount& m : app.mounts) {
			if(m.enclosed||app.taken(m)) continue;
			const Mat3 R = app.model_rotation();
			const Vec3 c = app.mount_on_screen(m);
			float x, y;
			if(!sim.project(c, x, y)) continue;
			const ImVec2 q = v.screen(x, y);
			const Vec3 n=R*m.normal, a=R*m.u, b=cross(n, a);
			const float r = 0.47f*m.size/(1000*sim.cell_size());
			const bool over = app.drag==App::NONE&&hypotf(q.x-ImGui::GetIO().MousePos.x, q.y-ImGui::GetIO().MousePos.y)<13;
			const ImU32 col = over ? IM_COL32(255, 210, 90, 255) : IM_COL32(120, 235, 190, 230);
			for(int k=0; k<48; k+=2) {
				auto at = [&](int j) { return c+(r*cosf(0.13089969f*j))*a+(r*sinf(0.13089969f*j))*b; };
				line(at(k), at(k+1), col, 2);
			}
			d->AddCircleFilled(q, over ? 11 : 9, IM_COL32(16, 21, 29, 220));
			d->AddCircle(q, over ? 11 : 9, col, 0, 2);
			d->AddLine({q.x-4, q.y}, {q.x+5, q.y}, col, 2);
			d->AddLine({q.x, q.y-4}, {q.x, q.y+5}, col, 2);
			if(over) ImGui::SetTooltip("Click to put a %.0f mm fan here", m.size);
		}
	}
	if(app.placing) { // where it would go
		const ImVec2 q = ImGui::GetIO().MousePos;
		d->AddCircle(q, 14, IM_COL32(255, 210, 90, 255), 0, 2);
	}
	if(app.show_axes&&sim.ready()) { // coordinate system that the open settings use
		const bool of_model = app.tab==App::FANS;
		const Vec3 o = of_model ? sim.model_origin() : Vec3();
		const Vec3 m = sim.model_half_size();
		const float extra = 0.3f*std::max({m.x, m.y, m.z});
		const float reach[3] = { of_model ? m.x+extra : 0.9f*h.x, of_model ? m.y+extra : 0.9f*h.y, of_model ? m.z+extra : 0.9f*h.z };
		const float cell = 1000*sim.cell_size(); // mm
		const float rough = std::max({reach[0], reach[1], reach[2]})*cell/4;
		const float power = powf(10, floorf(log10f(rough))), f = rough/power;
		const float step = power*(f<1.5f ? 1 : f<3.5f ? 2 : f<7.5f ? 5 : 10); // 1, 2, 5, 10, ...
		const bool meters = step>=1000;
		for(int i=0; i<3; i++) {
			const Vec3 a = {i==0 ? 1.0f : 0.0f, i==1 ? 1.0f : 0.0f, i==2 ? 1.0f : 0.0f};
			const ImU32 c=axis_colors[i], faint=(c&~IM_COL32_A_MASK)|IM_COL32(0, 0, 0, 110);
			line(o, o+reach[i]*a, c, 2);
			line(o, o-reach[i]*a, faint, 1);
			float x0, y0, x1, y1;
			if(!sim.project(o, x0, y0)||!sim.project(o+reach[i]*a, x1, y1)) continue;
			const ImVec2 p0=v.screen(x0, y0), p1=v.screen(x1, y1);
			const float px = hypotf(p1.x-p0.x, p1.y-p0.y);
			if(px<25) continue; // points at the viewer
			const ImVec2 e={(p1.x-p0.x)/px, (p1.y-p0.y)/px}, side={-e.y, e.x};
			d->AddTriangleFilled({p1.x+11*e.x, p1.y+11*e.y}, {p1.x+5*side.x, p1.y+5*side.y}, {p1.x-5*side.x, p1.y-5*side.y}, c);
			d->AddText({p1.x+22*e.x-5, p1.y+22*e.y-8}, c, axis_names[i]);
			const float spacing = px*step/(reach[i]*cell);
			const int every = std::max(1, (int)ceilf(34/std::max(spacing, 1.0f))); // room for the numbers
			for(int k=-(int)(reach[i]*cell/step); k<=(int)(reach[i]*cell/step); k++) {
				float x, y;
				if(k==0||!sim.project(o+(k*step/cell)*a, x, y)) continue;
				const ImVec2 q = v.screen(x, y);
				const ImU32 col = k>0 ? c : faint;
				d->AddLine({q.x-4*side.x, q.y-4*side.y}, {q.x+4*side.x, q.y+4*side.y}, col, 1.5f);
				if(k%every) continue;
				char b[32];
				snprintf(b, sizeof(b), meters ? "%g m" : "%g", meters ? k*step/1000 : k*step);
				const ImVec2 z = ImGui::CalcTextSize(b);
				d->AddText({q.x+(7+0.5f*z.x)*(side.x<0 ? -side.x : side.x)-0.5f*z.x, q.y+(7+0.5f*z.y)*(side.x<0 ? -side.y : side.y)-0.5f*z.y}, col, b);
			}
		}
	}
	if(app.drag==App::MOVE||app.drag>=App::FAN_MOVE) { // numbers while dragging
		char b[128];
		const bool of_fan = app.drag!=App::MOVE&&app.fan<(int)s.fans.size();
		const Vec3 p = of_fan ? app.model_rotation()*s.fans[app.fan].position : app.position_mm();
		if(app.drag==App::FAN_SIZE&&of_fan) snprintf(b, sizeof(b), "%.0f mm", s.fans[app.fan].size);
		else snprintf(b, sizeof(b), "X %.0f   Y %.0f   Z %.0f mm", p.x, p.y, p.z);
		if(app.snapped&&app.drag==App::FAN_MOVE) snprintf(b, sizeof(b), "Snapped, %.0f mm fan", s.fans[app.fan].size);
		const ImVec2 q=ImGui::GetIO().MousePos, z=ImGui::CalcTextSize(b);
		d->AddRectFilled({q.x+16, q.y+14}, {q.x+32+z.x, q.y+26+z.y}, IM_COL32(16, 21, 29, 230), 6);
		d->AddText({q.x+24, q.y+20}, text, b);
	}
	if(s.wind_on) { // wind direction
		const float L = 0.16f*h.x;
		const Vec3 a={-h.x-1.5f*L, 0, 0}, b={-h.x-0.3f*L, 0, 0};
		const ImU32 c = IM_COL32(90, 200, 255, 220);
		line(a, b, c, 3);
		line(b, {b.x-0.3f*L, 0, 0.2f*L}, c, 3);
		line(b, {b.x-0.3f*L, 0, -0.2f*L}, c, 3);
		float x, y;
		if(sim.project({a.x, 0, 0.35f*L}, x, y)) d->AddText(v.screen(x, y), c, "wind");
	}
	if(app.drag==App::MOVE||app.drag==App::ROTATE) {
		const Vec3 c=sim.model_center(), m=sim.model_half_size();
		for(int i=0; i<4; i++) {
			const float a=i&1 ? 1 : -1, b=i&2 ? 1 : -1;
			const ImU32 col = IM_COL32(255, 210, 90, 200);
			line(c+Vec3{-m.x, a*m.y, b*m.z}, c+Vec3{m.x, a*m.y, b*m.z}, col);
			line(c+Vec3{a*m.x, -m.y, b*m.z}, c+Vec3{a*m.x, m.y, b*m.z}, col);
			line(c+Vec3{a*m.x, b*m.y, -m.z}, c+Vec3{a*m.x, b*m.y, m.z}, col);
		}
	}

	const float pad = 16;
	const ImU32 card = IM_COL32(16, 21, 29, 215);
	const float lh = ImGui::GetTextLineHeight()+5;
	{ // results
		const Forces& f = sim.forces();
		char rows[12][2][64];
		int n = 0;
		auto row = [&](const char* a, const string& b) { snprintf(rows[n][0], 64, "%s", a); snprintf(rows[n][1], 64, "%s", b.c_str()); n++; };
		char b[64];
		if(!s.fans.empty()) {
			float total=0, possible=0;
			for(size_t i=0; i<sim.fan_results().size()&&i<s.fans.size(); i++) {
				const FanResult& r = sim.fan_results()[i];
				snprintf(b, sizeof(b), "%.0f m3/h, %.1f Pa", r.airflow, r.pressure);
				row(("Fan "+std::to_string(i+1)).c_str(), b);
				total += r.airflow;
				possible += s.fans[i].airflow*s.fans[i].speed;
			}
			snprintf(b, sizeof(b), "%.0f m3/h (%.0f CFM)", total, total/1.699f); row("All fans", b);
			snprintf(b, sizeof(b), "%.0f %%", possible>0 ? 100*total/possible : 0.0f); row("Of what they could do", sim.fans_settling() ? "settling..." : b);
		}
		if(s.wind_on) {
		row("Drag", f.valid ? force_text(f.drag) : "measuring...");
		row(f.valid&&f.lift<0 ? "Downforce" : "Lift", f.valid ? force_text(fabsf(f.lift)) : "measuring...");
		snprintf(b, sizeof(b), "%.2f", f.cd); row("Drag coefficient", f.valid ? b : "-");
		snprintf(b, sizeof(b), "%.3g m2", f.frontal_area); row("Frontal area", f.valid ? b : "-");
		}
		snprintf(b, sizeof(b), "%.2g", sim.reynolds()); row("Reynolds number", b);
		row("Simulated time", time_text(sim.simulated_seconds()));
		const float w=250, ox=v.x+pad, oy=v.y+pad;
		d->AddRectFilled({ox, oy}, {ox+w, oy+n*lh+34}, card, 8);
		for(int i=0; i<n; i++) {
			d->AddText({ox+12, oy+9+i*lh}, dim, rows[i][0]);
			d->AddText({ox+w-12-ImGui::CalcTextSize(rows[i][1]).x, oy+9+i*lh}, text, rows[i][1]);
		}
		d->AddText({ox+12, oy+9+n*lh}, dim, "Rough estimates, for comparing");
	}
	{ // color scale
		const float w=240, ox=v.x+v.w-pad-w-24-2*cube_radius, oy=v.y+pad; // the view cube is in the corner
		const bool pressure = (s.show_slice&&s.slice_pressure)||s.surface_pressure;
		d->AddRectFilled({ox, oy}, {ox+w+24, oy+(pressure ? 98 : 58)}, card, 8);
		if(pressure) d->AddText({ox+12, oy+60}, dim, "Pressure: red/orange = high,\nblue = low (suction)");
		for(int i=0; i<60; i++) d->AddRectFilled({ox+12+i*w/60, oy+30}, {ox+12+(i+1)*w/60+1, oy+38}, rainbow((i+0.5f)/60));
		d->AddText({ox+12, oy+8}, text, "Flow speed (m/s)");
		char b[32];
		for(int i=0; i<=2; i++) {
			snprintf(b, sizeof(b), "%.3g", 0.5f*i*s.color_max*sim.reference_speed());
			d->AddText({ox+12+0.5f*i*(w-ImGui::CalcTextSize(b).x), oy+40}, dim, b);
		}
	}
	// notes
	const char* note = nullptr;
	float smallest_fan = 1e9f;
	for(const Fan& f : s.fans) smallest_fan = std::min(smallest_fan, 2*sim.fan_pose(f).half);
	if(smallest_fan<14) note = "The fans are only a few cells wide. Shorten the tunnel or raise the quality for better results.";
	else if(sim.viscosity_limited()) note = "This fluid is too thick for the grid: the flow shown is less sticky than in reality.";
	else if(sim.voxels().solid_cells==0) note = "The model is outside of the tunnel. Use \"Fit whole model\".";
	else if(sim.voxels().clipped) note = "Only part of the model is inside. The wind arrives as if the rest of the model wasn't there.";
	else if(s.wind_on&&sim.voxels().frontal_cells>0.2*sim.ny()*sim.nz()) note = "The model blocks a lot of the tunnel, so forces read too high. Make the tunnel larger.";
	else if(!sim.voxels().watertight) note = "The model has holes. They were patched, so check that its shape looks right.";
	float ny = v.y+v.h-pad;
	auto bubble = [&](const char* t, ImU32 c) {
		const ImVec2 z = ImGui::CalcTextSize(t);
		ny -= z.y+16;
		const float ox = v.x+0.5f*(v.w-z.x);
		d->AddRectFilled({ox-14, ny}, {ox+z.x+14, ny+z.y+14}, card, 8);
		d->AddText({ox, ny+7}, c, t);
		ny -= 6;
	};
	if(seconds_since(app.message_time)<(app.message_is_error ? 12 : 4)&&!app.message.empty()) bubble(app.message.c_str(), app.message_is_error ? IM_COL32(255, 130, 110, 255) : text);
	if(note) bubble(note, IM_COL32(255, 210, 120, 255));
	bubble("Double-click the model: inspect that part   |   Drag it or a fan: move   |   Right-drag: rotate it   |   Drag background: look around   |   Wheel: zoom   |   Middle-drag: shift", dim);
	if(busy) bubble("Preparing the tunnel...", IM_COL32(90, 200, 255, 255));
	if(sim.ready()) view_cube(app, v, true);
	d->PopClipRect();
}

static void mouse(App& app, const View& v, bool blocked) { // blocked: something else is under the mouse
	ImGuiIO& io = ImGui::GetIO();
	Sim& sim = app.sim;
	const ImVec2 p = v.picture(io.MousePos);
	const bool inside = !blocked&&!io.WantCaptureMouse&&io.MousePos.x>=v.x;
	if(inside&&io.MouseWheel!=0) sim.zoom(io.MouseWheel);
	if(app.placing&&app.s.fans.empty()) app.placing = false;
	if(app.placing&&ImGui::IsKeyPressed(ImGuiKey_Escape, false)) app.placing = false;
	if(inside&&app.drag==App::NONE&&app.placing&&ImGui::IsMouseClicked(0)) {
		Vec3 point, normal;
		if(!sim.hit_model(p.x, p.y, point, &normal)) { app.say("Click on the model."); return; }
		app.place_on_surface(app.s.fans[app.fan], point, normal);
		app.placing = false;
		return;
	}
	if(inside&&app.drag==App::NONE&&app.tab==App::FANS&&ImGui::IsMouseClicked(0)&&(int)app.s.fans.size()<Sim::MAX_FANS) {
		for(int i=0; i<(int)app.mounts.size(); i++) { // the + in a free opening
			float x, y;
			if(app.mounts[i].enclosed||app.taken(app.mounts[i])||!sim.project(app.mount_on_screen(app.mounts[i]), x, y)) continue;
			const ImVec2 q = v.screen(x, y);
			if(hypotf(q.x-io.MousePos.x, q.y-io.MousePos.y)<13) { app.add_fan(false, i); return; }
		}
	}
	// fans come first: they are often in front of or inside the model
	if(inside&&app.drag==App::NONE&&ImGui::IsMouseClicked(0)) {
		auto fan_at = [&](int i, Vec3& point) { // where the mouse ray goes through the fan
			const FanPose f = sim.fan_pose(app.s.fans[i]);
			Vec3 o, d;
			sim.ray(p.x, p.y, o, d);
			const float k = dot(d, f.axis);
			if(fabsf(k)<0.02f) return -1.0f;
			const float t = dot(f.center-o, f.axis)/k;
			point = o+t*d;
			const Vec3 r = point-f.center;
			return t>0&&std::max(fabsf(dot(r, f.u)), fabsf(dot(r, f.v)))<=1.05f*f.half ? t : -1.0f;
		};
		if(app.fan<(int)app.s.fans.size()) { // corner of the selected fan: resize
			const FanPose f = sim.fan_pose(app.s.fans[app.fan]);
			for(int k=0; k<4; k++) {
				float x, y;
				if(!sim.project(f.center+((k&1 ? 1 : -1)*f.half)*f.u+((k&2 ? 1 : -1)*f.half)*f.v, x, y)) continue;
				const ImVec2 q = v.screen(x, y);
				if(hypotf(q.x-io.MousePos.x, q.y-io.MousePos.y)<11) { app.drag = App::FAN_SIZE; }
			}
		}
		float nearest = 1e30f;
		int hit = 0;
		for(int i=0; app.drag==App::NONE&&i<(int)app.s.fans.size(); i++) {
			Vec3 point;
			const float t = fan_at(i, point);
			if(t>0&&t<nearest) { nearest = t; hit = i; app.grab_point = point; }
		}
		Vec3 on_model, o, d;
		sim.ray(p.x, p.y, o, d);
		if(nearest<1e30f&&!app.s.see_through&&app.s.show_model&&sim.hit_model(p.x, p.y, on_model)&&dot(on_model-o, d)<nearest-2) nearest = 1e30f; // hidden behind the model
		if(app.drag==App::FAN_SIZE) app.show_tab = App::FANS;
		if(nearest<1e30f) {
			app.show_tab = App::FANS;
			app.fan = hit;
			app.drag = io.KeyShift ? App::FAN_DEPTH : App::FAN_MOVE;
			app.grab_position = app.s.fans[app.fan].position;
			app.grab_fan = app.s.fans[app.fan];
			app.snapped = false;
			app.find_places();
			if(io.KeyShift) app.grab_point = {io.MousePos.x, io.MousePos.y, 0};
		}
	}
	if(app.drag>=App::FAN_MOVE&&app.fan<(int)app.s.fans.size()) {
		Fan& f = app.s.fans[app.fan];
		if(app.drag==App::FAN_MOVE) f = app.grab_fan; // always start from where it was, also after snapping
		const FanPose q = sim.fan_pose(f);
		const float mm = 1000*sim.cell_size();
		Vec3 axis, u, w; // relative to the model
		f.axes(axis, u, w);
		Vec3 o, d;
		sim.ray(p.x, p.y, o, d);
		const float k = dot(d, q.axis);
		if(app.drag==App::FAN_DEPTH) { // along the blowing direction: follow the axis on the screen
			float x0, y0, x1, y1;
			if(sim.project(q.center, x0, y0)&&sim.project(q.center+q.axis, x1, y1)) {
				const ImVec2 s0=v.screen(x0, y0), s1=v.screen(x1, y1);
				const float ax=s1.x-s0.x, ay=s1.y-s0.y, l=ax*ax+ay*ay;
				if(l>0.01f) f.position = app.grab_position+(mm*((io.MousePos.x-app.grab_point.x)*ax+(io.MousePos.y-app.grab_point.y)*ay)/l)*axis;
			}
		} else if(fabsf(k)>0.02f) {
			const Vec3 point = o+(dot(q.center-o, q.axis)/k)*d;
			if(app.drag==App::FAN_SIZE) {
				const Vec3 r = point-q.center;
				App::resize_fan(f, std::round(2*mm*std::max(fabsf(dot(r, q.u)), fabsf(dot(r, q.v)))));
			} else {
				const Vec3 m = point-app.grab_point;
				f.position = app.grab_position+(mm*dot(m, q.u))*u+(mm*dot(m, q.v))*w;
				for(const Fan& other : app.s.fans) { // snap to neighbors that blow the same way
					if(&other==&f||other.turn!=f.turn||other.tilt!=f.tilt||other.spin!=f.spin||io.KeyCtrl) continue;
					const float reach = 0.08f*f.size, side = 0.5f*(f.size+other.size);
					const Vec3 r = f.position-other.position;
					if(length(r)>2.0f*side) continue;
					for(const Vec3& e : {u, w}) {
						const float x = dot(r, e);
						for(float target : {-side, 0.0f, side}) if(fabsf(x-target)<reach) { f.position = f.position+(target-x)*e; break; }
					}
				}
				// snap to an opening when the fan gets close to it on the screen
				app.snapped = false;
				const bool moved = hypotf(io.MousePos.x-io.MouseClickedPos[0].x, io.MousePos.y-io.MouseClickedPos[0].y)>5;
				float px, py, nearest = 32;
				if(moved&&!io.KeyCtrl&&sim.project(sim.fan_pose(f).center, px, py)) {
					const ImVec2 at = v.screen(px, py);
					int best = -1;
					for(int i=0; i<(int)app.mounts.size(); i++) {
						const Mount& m = app.mounts[i];
						Fan test = f;
						test.position = app.mounted_position(m, f.thickness());
						if(app.taken(m, app.fan)||!sim.project(sim.fan_pose(test).center, px, py)) continue;
						const ImVec2 z = v.screen(px, py);
						const float distance = hypotf(z.x-at.x, z.y-at.y)+(m.enclosed ? 12 : 0); // rather outside than inside
						if(distance<nearest) { nearest = distance; best = i; }
					}
					if(best>=0) { app.mount(f, app.mounts[best]); app.snapped = true; }
				}
			}
		}
	}
	if(inside&&app.drag==App::NONE&&ImGui::IsMouseDoubleClicked(0)) {
		Vec3 point;
		if(sim.hit_model(p.x, p.y, point)) {
			app.inspect(point);
			app.show_tab = App::TUNNEL;
			app.drag = App::NONE;
			return;
		}
	}
	if(inside&&app.drag==App::NONE) {
		if(ImGui::IsMouseClicked(0)) {
			if(sim.hit_model(p.x, p.y, app.grab_point)) { app.drag = App::MOVE; app.grab_position = app.s.position; app.show_tab = App::MODEL; }
			else app.drag = App::ORBIT;
		} else if(ImGui::IsMouseClicked(1)) { app.drag = App::ROTATE; app.show_tab = App::MODEL; }
		else if(ImGui::IsMouseClicked(2)) app.drag = App::PAN;
	}
	if(app.drag==App::ORBIT) sim.orbit(io.MouseDelta.x, io.MouseDelta.y);
	if(app.drag==App::PAN) sim.pan(io.MouseDelta.x/v.scale, io.MouseDelta.y/v.scale);
	if(app.drag==App::ROTATE) {
		auto wrap = [](float a) { return a>180 ? a-360 : a<-180 ? a+360 : a; };
		app.s.yaw = wrap(app.s.yaw+0.5f*io.MouseDelta.x);
		app.s.pitch = wrap(app.s.pitch-0.5f*io.MouseDelta.y);
	}
	if(app.drag==App::MOVE) { // keep the grabbed point under the cursor
		Vec3 o, d, eye, forward;
		sim.ray(p.x, p.y, o, d);
		sim.ray(0.5f*Sim::WIDTH, 0.5f*Sim::HEIGHT, eye, forward);
		const Vec3 normal = app.s.ground ? Vec3{0, 0, 1} : forward; // slide on the ground, or parallel to the screen
		const float k = dot(d, normal);
		if(fabsf(k)>0.05f) {
			const float t = dot(app.grab_point-o, normal)/k;
			if(t>0) {
				const Vec3 m = o+t*d-app.grab_point;
				const Vec3 l = position_limit(app);
				app.s.position.x = std::clamp(app.grab_position.x+m.x/sim.nx(), -l.x, l.x);
				app.s.position.y = std::clamp(app.grab_position.y+m.y/sim.ny(), -l.y, l.y);
				if(!app.s.ground) app.s.position.z = std::clamp(app.grab_position.z+m.z/sim.nz(), -l.z, l.z);
			}
		}
	}
	const int button = app.drag==App::ROTATE ? 1 : app.drag==App::PAN ? 2 : 0;
	if(!ImGui::IsMouseDown(button)) app.drag = App::NONE;
}

static bool save_png(const string& path, const std::vector<unsigned char>& rgb, int w, int h) {
	return lodepng::encode(path, rgb, (unsigned)w, (unsigned)h, LCT_RGB)==0;
}
static bool save_window(const string& path, int w, int h) {
	std::vector<unsigned char> a((size_t)w*h*3), b(a.size());
	glPixelStorei(GL_PACK_ALIGNMENT, 1);
	glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, a.data());
	for(int y=0; y<h; y++) memcpy(&b[(size_t)y*w*3], &a[(size_t)(h-1-y)*w*3], (size_t)w*3);
	return save_png(path, b, w, h);
}

struct Script { // --test-ui: drives the real window code without a visible window
	bool active = false;
	string prefix;
};

static int run_window(App& app, const string& file, const Script& script) {
	glfwSetErrorCallback([](int, const char* text) { fprintf(stderr, "Window system: %s\n", text); });
	if(!glfwInit()) { fprintf(stderr, "Can't open a window.\n"); return 1; }
	glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
	glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
	glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
	if(script.active) glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
	GLFWwindow* window = glfwCreateWindow(1500, 900, "Wind Tunnel", nullptr, nullptr);
	if(!window) { glfwTerminate(); return 1; }
	glfwMakeContextCurrent(window);
	glfwSwapInterval(script.active ? 0 : 1);
	glfwSetWindowUserPointer(window, &app);
	glfwSetDropCallback(window, [](GLFWwindow* w, int n, const char** paths) {
		if(n>0) ((App*)glfwGetWindowUserPointer(w))->open(paths[0]);
	});
	IMGUI_CHECKVERSION();
	ImGui::CreateContext();
	ImGuiIO& io = ImGui::GetIO();
	io.IniFilename = nullptr;
	io.ConfigDragClickToInputText = true;
	for(const char* font : {"/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/usr/share/fonts/TTF/DejaVuSans.ttf", "/usr/share/fonts/dejavu-sans-fonts/DejaVuSans.ttf"}) {
		if(FILE* f = fopen(font, "rb")) { fclose(f); io.Fonts->AddFontFromFileTTF(font, 15); break; }
	}
	style();
	ImGui_ImplGlfw_InitForOpenGL(window, !script.active);
	ImGui_ImplOpenGL3_Init("#version 330");
	glGenTextures(1, &app.texture);
	glBindTexture(GL_TEXTURE_2D, app.texture);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_SWIZZLE_A, GL_ONE);
	const std::vector<int> blank((size_t)Sim::WIDTH*Sim::HEIGHT, 0x0C1118);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, Sim::WIDTH, Sim::HEIGHT, 0, GL_BGRA, GL_UNSIGNED_BYTE, blank.data());

	View last_view = {};
	int frame = 0;
	bool shown_busy = false;
	double fps_time = 0;
	int fps_frames = 0;
	Clock::time_point last_frame = Clock::now();
	bool failed = false;
	while(!glfwWindowShouldClose(window)) {
		glfwPollEvents();
		{
			std::lock_guard<std::mutex> lock(app.dialog_mutex);
			if(app.dialog_result=="?") app.say("Install \"zenity\" for the file dialog, or drop a file on the window.", true);
			else if(!app.dialog_result.empty()) app.open(app.dialog_result);
			app.dialog_result.clear();
		}
		const bool busy = !app.sim.ready()||app.wanted_quality!=app.quality||app.wanted_aspect!=app.aspect;
		if(busy&&shown_busy) { // the notice has been on screen for one frame, now do the slow part
			if(!app.create()&&!app.sim.ready()) { failed = true; break; }
			shown_busy = false;
			if(frame<=2&&!file.empty()) app.open(file);
			continue;
		}
		ImGui_ImplOpenGL3_NewFrame();
		ImGui_ImplGlfw_NewFrame();
		if(script.active) failed |= !run_script_step(frame, io.DisplaySize.x, io.DisplaySize.y, app.sim, app.s, {[&](const string& f) { app.open(f); }, [&](float w, float h) { app.edited_aspect = app.wanted_aspect = {w, h}; app.want_shot = false; }, [&] { app.load_shape(SHAPE_DUCT); }, [&] { return (int)app.tab; }, [&](const string& name) { app.save(name); }, [&](const string& name) { app.open_setup(app.setup_path(name)); }, [&](Vec3 p) { const ImVec2 q = cube_point(app.sim, last_view, p); return Vec3{q.x, q.y, 0}; }});
		ImGui::NewFrame();
		const float W=io.DisplaySize.x, H=io.DisplaySize.y, side=310;
		View v = { side, 0, std::max(W-side, 1.0f), std::max(H, 1.0f), 1 };
		v.scale = std::max(v.w/Sim::WIDTH, v.h/Sim::HEIGHT);
		last_view = v;
		if(app.tab==App::FANS&&!busy) app.find_places();
		panel(app, side, H);
		if(!busy) {
			app.sim.animate_camera(io.DeltaTime);
			mouse(app, v, view_cube(app, v, false));
			if(io.KeyCtrl&&ImGui::IsKeyPressed(ImGuiKey_S, false)) {
				if(app.setup_name.empty()) app.want_save = true;
				else app.save(app.setup_name);
			}
			if(!io.WantTextInput&&ImGui::IsKeyPressed(ImGuiKey_Space, false)) app.paused = !app.paused;
			if(!io.WantTextInput&&app.tab==App::FANS&&app.fan<(int)app.s.fans.size()&&ImGui::IsKeyPressed(ImGuiKey_Delete, false)) app.s.fans.erase(app.s.fans.begin()+app.fan);
			app.sim.apply(app.s);
			if(!app.paused) {
				const Clock::time_point t = Clock::now();
				const int steps = std::clamp((int)(app.speed*16.0/app.ms_per_step), 1, 60);
				app.sim.step(steps, frame%4==0);
				app.ms_per_step += 0.1*(1000.0*seconds_since(t)/steps-app.ms_per_step);
			}
			app.autosave();
			if(app.sim.take_blowup()) app.say("The simulation became unstable and was restarted. Try less wind or a thicker fluid.", true);
			if(const int* pixels = app.sim.render()) {
				glBindTexture(GL_TEXTURE_2D, app.texture);
				glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, Sim::WIDTH, Sim::HEIGHT, GL_BGRA, GL_UNSIGNED_BYTE, pixels);
			}
		}
		overlay(app, v, busy);
		shown_busy = busy;
		ImGui::Render();
		int fw, fh;
		glfwGetFramebufferSize(window, &fw, &fh);
		glViewport(0, 0, fw, fh);
		glClearColor(0.047f, 0.067f, 0.094f, 1);
		glClear(GL_COLOR_BUFFER_BIT);
		ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
		if(app.want_shot) {
			app.want_shot = false;
			std::error_code ec; // "pictures" folder next to the program
			const std::filesystem::path dir = std::filesystem::read_symlink("/proc/self/exe", ec).parent_path()/"pictures";
			std::filesystem::create_directories(dir, ec);
			char stamp[64];
			const time_t now = time(nullptr);
			strftime(stamp, sizeof(stamp), "%Y-%m-%d_%H-%M-%S.png", localtime(&now));
			const string path = (dir/stamp).string();
			if(save_window(path, fw, fh)) app.say("Saved "+path);
			else app.say("Can't save "+path, true);
		}
		if(script.active) {
			const string name = script_screenshot(frame);
			if(!name.empty()&&!save_window(script.prefix+name+".png", fw, fh)) failed = true;
			if(script_done(frame)) glfwSetWindowShouldClose(window, 1);
		}
		glfwSwapBuffers(window);
		frame++;
		fps_frames++;
		fps_time += seconds_since(last_frame);
		last_frame = Clock::now();
		if(fps_time>=1) {
			char b[128];
			snprintf(b, sizeof(b), "Wind Tunnel - %.0f fps, %.0f steps/s", fps_frames/fps_time, 1000.0/app.ms_per_step);
			glfwSetWindowTitle(window, b);
			if(script.active) printf("%s\n", b);
			fps_time = fps_frames = 0;
		}
	}
	if(failed) fprintf(stderr, "%s\n", app.message.c_str());
	ImGui_ImplOpenGL3_Shutdown();
	ImGui_ImplGlfw_Shutdown();
	ImGui::DestroyContext();
	glfwDestroyWindow(window);
	glfwTerminate();
	return failed ? 1 : 0;
}

int main(int argc, char** argv) {
	string file;
	Script script;
	for(int i=1; i<argc; i++) {
		const string a = argv[i];
		if(a=="--test") return run_tests(i+1<argc ? argv[i+1] : "");
		if(a=="--test-ui"&&i+1<argc) { script.active = true; script.prefix = argv[++i]; }
		else if(a=="--help"||a=="-h") { printf("Usage: wind-tunnel [model.stl|.obj|.glb|.gltf|setup.tunnel]\n       wind-tunnel --test [name]\n"); return 0; }
		else file = a;
	}
	App app;
	app.s.real_size = 4.3f;
	app.sim.set_mesh(make_shape(SHAPE_CAR));
	app.fit_model();
	std::error_code ec;
	app.setup_dir = script.active ? script.prefix+"setups" : (std::filesystem::read_symlink("/proc/self/exe", ec).parent_path()/"setups").string();
	return run_window(app, file, script);
}
