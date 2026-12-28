#include "tests.hpp"
#include "mounts.hpp"
#include <filesystem>
#include "setup.hpp"
#include "imgui.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <unistd.h>

using std::string;

static int failures = 0;
static void check(bool ok, const char* what, double value, const char* expected) {
	printf("  %s  %s: %.4g (expected %s)\n", ok ? "ok  " : "FAIL", what, value, expected);
	fflush(stdout);
	if(!ok) failures++;
}

static std::vector<Vec3> scaled(const TriMesh& m, float s, const Mat3& R=Mat3()) {
	std::vector<Vec3> p = m.v;
	for(Vec3& v : p) v = s*(R*v);
	return p;
}

static void test_voxels() {
	const int n = 96;
	std::vector<uint8_t> mask((size_t)n*n*n);
	auto at = [&](int x, int y, int z) { return (int)mask[x+n*(y+n*(size_t)z)]; };
	VoxelInfo i = voxelize(scaled(make_shape(SHAPE_SPHERE), 60), n, n, n, mask.data());
	check(std::fabs(i.solid_cells/(4.18879*30*30*30)-1)<0.02, "sphere volume ratio", i.solid_cells/(4.18879*30*30*30), "1 +- 2%");
	check(std::fabs(i.frontal_cells/(3.14159*30*30)-1)<0.02, "sphere silhouette ratio", i.frontal_cells/(3.14159*30*30), "1 +- 2%");
	i = voxelize(scaled(make_shape(SHAPE_CUBE), 40), n, n, n, mask.data());
	check(i.solid_cells==64000, "cube cells", i.solid_cells, "64000");
	for(int s=0; s<SHAPE_COUNT; s++) {
		i = voxelize(scaled(make_shape((Shape)s), 80, rotation(13, 27, 41)), n, n, n, mask.data());
		check(i.watertight&&i.solid_cells>500, shape_names[s], i.solid_cells, "watertight, > 500 cells");
	}
	voxelize(scaled(make_shape(SHAPE_CAR), 80), n, n, n, mask.data());
	int hollow = 0;
	for(int x=20; x<70; x++) hollow += !at(x, n/2, n/2-3); // body and cabin overlap here
	check(hollow==0, "car: hollow cells where parts overlap", hollow, "0");
	TriMesh holed = make_shape(SHAPE_SPHERE);
	holed.v.resize(holed.v.size()-3*200); // cut away the bottom
	i = voxelize(scaled(holed, 60), n, n, n, mask.data());
	check(!i.watertight&&std::fabs(i.solid_cells/(4.18879*30*30*30)-1)<0.06, "sphere with a hole, volume ratio", i.solid_cells/(4.18879*30*30*30), "1 +- 6%, reported as leaky");
	const std::vector<Vec3> plate = {{0.3f,-20,-20},{0.3f,20,-20},{0.3f,20,20},{0.3f,-20,-20},{0.3f,20,20},{0.3f,-20,20}};
	i = voxelize(plate, n, n, n, mask.data());
	check(i.solid_cells>=1521&&i.solid_cells<=1681, "zero-thickness plate cells", i.solid_cells, "about 1600");
	i = voxelize({{500,0,0},{501,0,0},{500,1,0}}, n, n, n, mask.data());
	check(i.solid_cells==0&&i.clipped, "model outside of the tunnel", i.solid_cells, "0");
}

static void test_files() {
	char dir[] = "/tmp/wind-tunnel-test-XXXXXX";
	if(!mkdtemp(dir)) { check(false, "temporary folder", 0, "created"); return; }
	std::vector<string> made;
	auto write = [&](const string& name, const string& data) {
		made.push_back(string(dir)+"/"+name);
		std::ofstream(made.back(), std::ios::binary)<<data;
		return made.back();
	};
	auto check_count = [&](const string& path, int expected, const char* what) {
		int n = -1;
		try { n = (int)load_mesh(path).triangles(); } catch(const std::exception& e) { printf("        %s\n", e.what()); }
		check(n==expected, what, n, std::to_string(expected).c_str());
	};
	auto triangles = [&](const string& path) -> int {
		try { return (int)load_mesh(path).triangles(); }
		catch(const std::exception& e) { printf("        %s\n", e.what()); return -1; }
	};
	const TriMesh cube = make_shape(SHAPE_CUBE);
	string bin(80, ' '), ascii = "solid x\n";
	memcpy(&bin[0], "solid", 5); // some exporters write this in binary files too
	const uint32_t n = (uint32_t)cube.triangles();
	bin.append((const char*)&n, 4);
	for(uint32_t t=0; t<n; t++) {
		bin.append(12, '\0');
		bin.append((const char*)&cube.v[3*t], 36);
		bin.append(2, '\0');
		ascii += "facet normal 0 0 0\nouter loop\n";
		for(int k=0; k<3; k++) ascii += "vertex "+std::to_string(cube.v[3*t+k].x)+" "+std::to_string(cube.v[3*t+k].y)+" "+std::to_string(cube.v[3*t+k].z)+"\n";
		ascii += "endloop\nendfacet\n";
	}
	check_count(write("a.stl", bin), (int)n, "binary STL triangles");
	check_count(write("b.STL", ascii+"endsolid\n"), (int)n, "ASCII STL triangles");
	check_count(write("c.obj", "# x\nv 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvt 0 0\nvn 0 0 1\nf 1/1/1 2/1/1 3/1/1 4/1/1\nf -4//1 -3//1 -2//1\r\n"), 3, "OBJ triangles");
	// one triangle (0,0,0) (1,0,0) (0,2,0), node scaled by 3
	const string gltf = R"({"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[0]}],"nodes":[{"mesh":0,"scale":[3,3,3]}],"meshes":[{"primitives":[{"attributes":{"POSITION":0}}]}],"accessors":[{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3","min":[0,0,0],"max":[1,2,0]}],"bufferViews":[{"buffer":0,"byteLength":36}],"buffers":[{"byteLength":36,"uri":"data:application/octet-stream;base64,AAAAAAAAAAAAAAAAAACAPwAAAAAAAAAAAAAAAAAAAEAAAAAA"}]})";
	try {
		const TriMesh m = load_mesh(write("d.gltf", gltf));
		check(m.triangles()==1&&std::fabs(m.source_size-6)<1e-5&&m.half.z>m.half.x, "glTF size", m.source_size, "6, y-up turned to z-up");
	} catch(const std::exception& e) { check(false, e.what(), 0, "no error"); }
	int rejected = 0;
	rejected += triangles(write("e.stl", "not a model"))==-1;
	rejected += triangles(write("f.stl", bin.substr(0, 300)))==-1;
	rejected += triangles(write("g.glb", "glTF junk"))==-1;
	rejected += triangles(write("h.obj", "v 0 0 0\nf 1 2 3\n"))==-1;
	rejected += triangles(write("i.txt", "x"))==-1;
	rejected += triangles(string(dir)+"/missing.stl")==-1;
	check(rejected==6, "damaged files rejected", rejected, "6");
	for(const string& p : made) unlink(p.c_str());
	rmdir(dir);
}

static void test_mounts() { // finding places for fans
	std::error_code ec;
	const std::filesystem::path data = std::filesystem::read_symlink("/proc/self/exe", ec).parent_path()/"testdata";
	TriMesh plate;
	try { plate = load_mesh((data/"fan-plate-120.stl").string()); } catch(const std::exception& e) { check(false, e.what(), 0, "test file"); return; }
	std::vector<Mount> m = find_mounts(plate, plate.source_size);
	check(m.size()==2&&m[0].screws&&m[0].size==120, "tilted plate: sides with 120 mm screw holes", m.size(), "2");
	if(m.empty()) return;
	const Vec3 n = {-0.27165f, 0.58256f, 0.76604f}, top = {305.7632f, -200.5283f, 58.9725f}; // from how the file was made
	float off=1e9f, angle=0;
	for(const Mount& a : m) if(dot(a.normal, n)>0) { off = length(plate.source_size*a.center+plate.source_center-top); angle = dot(a.normal, n); }
	check(off<0.05f, "distance from the true center (mm)", off, "< 0.05");
	check(angle>0.99999f, "flat on the surface, cos(angle)", angle, "1");
	Fan f;
	f.aim(-1.0f*n);
	f.align(m[0].u);
	Vec3 axis, u, v;
	f.axes(axis, u, v);
	check(dot(axis, n)<-0.99999f, "fan blows into the opening, cos(angle)", dot(axis, n), "-1");
	check(std::max(std::fabs(dot(u, m[0].u)), std::fabs(dot(v, m[0].u)))>0.9999f, "frame is parallel to the screw holes", 1, "1");
	for(Vec3& p : plate.v) p = {-p.x, p.y, p.z}; // inside out
	const std::vector<Mount> mirrored = find_mounts(plate, plate.source_size);
	check(mirrored.size()==2&&!mirrored[0].enclosed, "inside out file", mirrored.size(), "2");
	m = find_mounts(make_duct(false), 428);
	int three = 0;
	for(const Mount& a : m) three += a.size==140&&!a.enclosed&&a.normal.x<-0.99f&&std::fabs(a.center.z)<1e-3f;
	check(three==3, "long duct opening: places for 140 mm fans", three, "3");
	check(find_mounts(make_shape(SHAPE_CAR), 4300).empty()&&find_mounts(make_shape(SHAPE_SPHERE), 200).empty(), "none on car and sphere", 1, "1");
}

static void test_setup() { // saving and opening
	Setup a;
	a.model = "/some folder/my duct v2.stl";
	a.quality=2; a.width=0.4f; a.height=0.9f; a.unit_mm=25.4f; a.position_mm={-12.5f, 3, 700.25f};
	a.s.wind_on=false; a.s.real_size=0.4281f; a.s.yaw=-33.3f; a.s.arrows=4321; a.s.slice_axis=2; a.s.viscosity=1.7e-5f;
	for(int i=0; i<3; i++) { Fan f; f.position={-162.5f, 140.0f*i, 0.1f}; f.turn=15*i; f.airflow=101.3f+i; f.speed=0.7f; a.s.fans.push_back(f); }
	char dir[] = "/tmp/wind-tunnel-test-XXXXXX";
	if(!mkdtemp(dir)) { check(false, "temporary folder", 0, "created"); return; }
	const string path = string(dir)+"/a.tunnel";
	auto fails = [&](const string& p) { try { load_setup(p); return false; } catch(const std::exception&) { return true; } };
	bool same = false;
	try { save_setup(path, a); save_setup(path, a); const Setup b = load_setup(path); same = write_setup(b)==write_setup(a)&&b.s.fans==a.s.fans&&b.model==a.model; } catch(const std::exception& e) { printf("        %s\n", e.what()); }
	check(same, "setup is the same after saving and opening", same, "1");
	std::ofstream(string(dir)+"/b.tunnel")<<"solid x\n";
	check(fails(string(dir)+"/b.tunnel")&&fails(string(dir)+"/missing.tunnel"), "other files are refused", 1, "1");
	const Setup odd = read_setup("wind-tunnel setup 1\nquality 99\nwind nan\nsize 0\nfuture_key 5\nnonsense\nfan\nsize -5\n");
	check(odd.quality==3&&odd.s.wind==20&&odd.s.size>0&&odd.s.fans.size()==1&&odd.s.fans[0].size==10, "bad values are corrected", odd.quality, "3");
	bool refused = false;
	try { save_setup("/proc/nope/a.tunnel", a); } catch(const std::exception&) { refused = true; }
	check(refused, "failed saving is reported", refused, "1");
	for(const char* f : {"/a.tunnel", "/b.tunnel"}) unlink((string(dir)+f).c_str());
	check(rmdir(dir)==0, "no files left behind", 1, "1");
}

static Settings sphere_settings(float reynolds) {
	Settings s;
	s.wind=60; s.density=1; s.real_size=1; s.viscosity=60/reynolds;
	s.ground=false; s.size=0.125f; s.position={-0.2f, 0, 0};
	return s;
}
static void run_lengths(Sim& sim, const Settings& s, double lengths) { // let the wind travel this many model lengths
	for(int steps=(int)(lengths*s.size*sim.nx()/sim.lattice_wind()); steps>0; steps-=20) sim.step(std::min(steps, 20));
}
static bool start(Sim& sim, int nx, int ny, int nz, Shape shape, const Settings& s) {
	string error;
	if(!sim.create(nx, ny, nz, error)) { check(false, error.c_str(), 0, "a graphics card"); return false; }
	if(shape!=SHAPE_COUNT) sim.set_mesh(make_shape(shape));
	sim.apply(s);
	sim.restart();
	return true;
}

static void test_empty() {
	Sim sim;
	if(!start(sim, 192, 96, 96, SHAPE_COUNT, sphere_settings(1000))) return;
	float u[3];
	sim.step(300);
	sim.velocity(96, 48, 48, u);
	check(std::fabs(u[0]/sim.lattice_wind()-1)<0.002, "empty tunnel: speed / wind", u[0]/sim.lattice_wind(), "1");
}

static void test_sphere100() { // reference: standard drag curve of a sphere (Clift et al.)
	Sim sim;
	Settings s = sphere_settings(100);
	if(!start(sim, 256, 128, 128, SHAPE_SPHERE, s)) return;
	run_lengths(sim, s, 12);
	check(std::fabs(sim.forces().cd-1.09)<0.17, "sphere drag coefficient at Re 100", sim.forces().cd, "1.09 +- 15%");
	check(std::fabs(sim.forces().cl)<0.03, "sphere lift coefficient", sim.forces().cl, "0");
	const float drag = sim.forces().drag;
	s.density = 2; s.viscosity *= 2; // same flow, twice the density
	sim.apply(s);
	run_lengths(sim, s, 4);
	check(std::fabs(sim.forces().drag/drag-2)<0.1, "drag ratio at twice the density", sim.forces().drag/drag, "2");
}

static void test_sphere1000() {
	Sim sim;
	Settings s = sphere_settings(1000);
	if(!start(sim, 256, 128, 128, SHAPE_SPHERE, s)) return;
	run_lengths(sim, s, 16);
	check(sim.forces().cd>0.38&&sim.forces().cd<0.65, "sphere drag coefficient at Re 1000", sim.forces().cd, "0.47, coarse grids read high");
}

static void test_moving() { // move the model through the running simulation
	Sim sim;
	Settings s = sphere_settings(1000);
	if(!start(sim, 192, 96, 96, SHAPE_SPHERE, s)) return;
	float u[3];
	sim.step(100);
	const int cx = (int)((0.5f+s.position.x)*192);
	check(sim.flag(cx, 48, 48)==0x41, "cell inside the sphere", sim.flag(cx, 48, 48), "65 (model)");
	for(int i=0; i<20; i++) { s.position.x+=0.01f; s.position.z+=0.01f; s.yaw+=5; sim.apply(s); sim.step(10); }
	check(sim.flag(cx, 48, 48)==0, "old place after moving", sim.flag(cx, 48, 48), "0 (air)");
	const int nx=(int)((0.5f+s.position.x)*192), nz=(int)((0.5f+s.position.z)*96);
	check(sim.flag(nx, 48, nz)==0x41, "new place after moving", sim.flag(nx, 48, nz), "65 (model)");
	run_lengths(sim, s, 12);
	const float moved = sim.forces().cd;
	sim.restart(); // same place, but without the history of moving there
	run_lengths(sim, s, 12);
	check(std::fabs(moved/sim.forces().cd-1)<0.12, "drag after moving / drag when placed there", moved/sim.forces().cd, "1 +- 12%");
	printf("        drag coefficients: %.3f and %.3f\n", moved, sim.forces().cd);
	s.position.x = -0.5f; // through the inlet and back
	sim.apply(s); sim.step(50);
	s.position.x = 0;
	sim.apply(s); sim.step(200);
	check(sim.flag(0, 48, nz)==2, "inlet repaired", sim.flag(0, 48, nz), "2 (inflow)");
	const bool finite = sim.velocity(150, 48, 48, u);
	check(finite&&!sim.take_blowup(), "flow still stable, speed", u[0], "a finite number");
}

static void test_picture() { // the smooth model must cover the same pixels as the grid cells, without holes
	Sim sim;
	Settings s;
	s.show_arrows = false; s.ground = false; s.yaw = 33; s.pitch = 20; s.roll = 10;
	if(!start(sim, 192, 96, 96, SHAPE_CUBE, s)) return;
	std::vector<char> seen[2];
	for(int shape : {(int)SHAPE_CUBE, (int)SHAPE_CAR, (int)SHAPE_WING}) {
		sim.set_mesh(make_shape((Shape)shape));
		for(int cells=0; cells<2; cells++) {
			s.show_cells = cells;
			sim.apply(s);
			const int* p = sim.render();
			seen[cells].resize((size_t)Sim::WIDTH*Sim::HEIGHT);
			for(size_t i=0; i<seen[cells].size(); i++) seen[cells][i] = (p[i]&0xFFFFFF)!=0x0C1118;
		}
		size_t both=0, any=0, holes=0;
		for(size_t i=1; i+1<seen[0].size(); i++) {
			both += seen[0][i]&&seen[1][i];
			any += seen[0][i]||seen[1][i];
			holes += !seen[0][i]&&seen[0][i-1]&&seen[0][i+1];
		}
		const string name = string(shape_names[shape])+": overlap of smooth model and grid cells";
		check(sim.smooth_available()&&any>10000&&(double)both/any>0.88, name.c_str(), any ? (double)both/any : 0, "> 0.88");
		check(holes==0, "  single-pixel holes", holes, "0");
	}
}

static void test_car() {
	Sim sim;
	Settings s;
	s.real_size = 4.3f;
	if(!start(sim, 192, 96, 96, SHAPE_CAR, s)) return;
	run_lengths(sim, s, 8);
	check(sim.forces().cd>0.2&&sim.forces().cd<1.5, "car drag coefficient", sim.forces().cd, "0.3 to 0.5 for a real car, blocky grids read high");
}

static void test_inspect() { // only a part of a big model is inside of an oddly shaped tunnel
	Sim sim;
	Settings s;
	s.real_size=4.3f; s.size=1.5f; s.position={0.5f, 0.6f, 0}; // front corner of the car
	if(!start(sim, 208, 104, 80, SHAPE_CAR, s)) return;
	for(int i=0; i<60; i++) sim.step(20);
	check(sim.voxels().clipped&&sim.voxels().solid_cells>1000, "cells of the part", sim.voxels().solid_cells, "> 1000");
	float u[3];
	const bool finite = sim.velocity(150, 20, 40, u);
	check(finite&&!sim.take_blowup()&&u[0]>0, "speed beside the part / wind", u[0]/sim.lattice_wind(), "> 0, stable");
	check(sim.flag(0, 32, 50)==2&&sim.flag(207, 32, 50)==2, "tunnel ends stay open", sim.flag(0, 32, 50), "2");
}

// Fans. The duct is 300 mm long and gets narrower, see make_duct().
static Settings fan_settings() {
	Settings s;
	s.wind_on = false;
	s.ground = false;
	s.real_size = 0.428f;
	s.size = 0.42f;
	s.position = {-0.05f, 0, 0};
	return s;
}
static float run_fan_test(Sim& sim, const Settings& s, int steps) { // average share of the possible airflow
	sim.apply(s);
	sim.restart();
	for(int i=0; i<steps/20; i++) sim.step(20);
	double airflow=0, possible=0;
	for(int i=0; i<50; i++) {
		sim.step(20);
		for(const FanResult& r : sim.fan_results()) airflow += r.airflow/50;
	}
	for(const Fan& f : s.fans) possible += f.airflow*f.speed;
	return (float)(airflow/possible);
}
static void add_three(Settings& s) {
	for(int i=-1; i<=1; i++) {
		Fan f;
		f.position = {-150-12.5f, 140.0f*i, 0};
		s.fans.push_back(f);
	}
}
static void test_fan() { // one fan in an empty room
	Sim sim;
	Settings s = fan_settings();
	string error;
	if(!sim.create(192, 96, 96, error)) { check(false, error.c_str(), 0, "created"); return; }
	Fan f;
	f.position = {0, 0, 0};
	s.fans = {f};
	const float open = run_fan_test(sim, s, 2200);
	check(open>0.75f&&open<1.15f, "free fan, share of the data sheet airflow", open, "0.75 to 1.15");
	s.fans[0].speed = 0.5f;
	const float half = run_fan_test(sim, s, 2200);
	check(std::fabs(half/open-1)<0.12f, "same share at half speed, ratio", half/open, "1 +- 12%");
	s.fans[0].speed = 1;
	s.fans[0].turn = 180;
	const float turned = run_fan_test(sim, s, 2200);
	check(std::fabs(turned/open-1)<0.05f, "same share when blowing the other way, ratio", turned/open, "1 +- 5%");
	check(!sim.take_blowup(), "stable", 1, "1");
}
static void test_tilted() { // the same fan at an angle to the grid
	Sim sim;
	Settings s = fan_settings();
	string error;
	if(!sim.create(192, 96, 96, error)) { check(false, error.c_str(), 0, "created"); return; }
	s.fans = {Fan()};
	const float open = run_fan_test(sim, s, 2200);
	s.fans[0].turn = 35;
	s.fans[0].tilt = 20;
	const float angled = run_fan_test(sim, s, 2200);
	check(std::fabs(angled/open-1)<0.15f, "same share at an angle to the grid, ratio", angled/open, "1 +- 15%");
	check(!sim.take_blowup(), "stable", 1, "1");
}
static void test_duct() { // three fans on a duct
	Sim sim;
	Settings s = fan_settings();
	string error;
	if(!sim.create(192, 96, 96, error)) { check(false, error.c_str(), 0, "created"); return; }
	sim.set_mesh(make_duct(false));
	add_three(s);
	const float share = run_fan_test(sim, s, 3600);
	double in = 0;
	for(const FanResult& r : sim.fan_results()) in += r.airflow;
	const Vec3 c=sim.model_center(), h=sim.model_half_size();
	const double middle = sim.flow_through((int)(c.x+0.5f*sim.nx())), end = sim.flow_through((int)(c.x+0.9f*h.x+0.5f*sim.nx()));
	check(share>0.3f&&share<0.98f, "open duct, share of the data sheet airflow", share, "0.3 to 0.98");
	check(std::fabs(middle/in-1)<0.12, "air in the middle of the duct / through the fans", middle/in, "1 +- 12%");
	check(std::fabs(end/in-1)<0.12, "air at the outlet / through the fans", end/in, "1 +- 12%");
	const auto& r = sim.fan_results();
	check(std::fabs(r[0].airflow/r[2].airflow-1)<0.15f, "outer fans are alike, ratio", r[0].airflow/r[2].airflow, "1 +- 15%");
	check(!sim.take_blowup(), "stable", 1, "1");
}
static void test_closed() { // no way out: the fans must reach their highest pressure and move nothing
	Sim sim;
	Settings s = fan_settings();
	string error;
	if(!sim.create(192, 96, 96, error)) { check(false, error.c_str(), 0, "created"); return; }
	sim.set_mesh(make_duct(true));
	add_three(s);
	const float share = run_fan_test(sim, s, 3600);
	check(std::fabs(share)<0.10f, "closed duct, share of the data sheet airflow", share, "0 +- 0.1");
	float pressure = 0;
	for(const FanResult& r : sim.fan_results()) pressure += r.pressure/3;
	check(pressure>17, "static pressure (Pa)", pressure, "close to 20, the highest of the fan");
	check(!sim.take_blowup(), "stable", 1, "1");
}

static void test_wing() {
	Sim sim;
	Settings s;
	s.ground=false; s.size=0.25f; s.real_size=1; s.wind=60;
	if(!start(sim, 192, 96, 96, SHAPE_WING, s)) return;
	run_lengths(sim, s, 7);
	check(sim.forces().lift>0, "nose-up wing: lift", sim.forces().lift, "> 0");
	s.pitch = -16;
	sim.apply(s);
	run_lengths(sim, s, 7);
	check(sim.forces().lift<0, "nose-down wing: lift", sim.forces().lift, "< 0");
}

static void test_stress() {
	Sim sim;
	Settings s;
	s.wind=100; s.density=998; s.viscosity=1e-6f; s.real_size=100; // fastest wind, thinnest fluid
	if(!start(sim, 192, 96, 96, SHAPE_CAR, s)) return;
	for(int i=0; i<120; i++) sim.step(20);
	check(!sim.take_blowup()&&sim.forces().valid&&sim.forces().cd>0.1&&sim.forces().cd<2, "extreme settings stay stable, drag coefficient", sim.forces().cd, "0.1 to 2");
	s.viscosity=100; s.wind=0.1f; s.real_size=0.01f; // thickest
	sim.apply(s);
	for(int i=0; i<25; i++) sim.step(20);
	check(sim.viscosity_limited()&&!sim.take_blowup(), "very thick fluid stays stable, Re", sim.reynolds(), "limited");
}

int run_tests(const string& only) {
	const struct { const char* name; void (*run)(); } tests[] = { {"voxels", test_voxels}, {"files", test_files}, {"setup", test_setup}, {"mounts", test_mounts}, {"picture", test_picture}, {"empty", test_empty}, {"sphere100", test_sphere100}, {"sphere1000", test_sphere1000}, {"moving", test_moving}, {"car", test_car}, {"inspect", test_inspect}, {"fan", test_fan}, {"tilted", test_tilted}, {"duct", test_duct}, {"closed", test_closed}, {"wing", test_wing}, {"stress", test_stress} };
	bool found = false;
	for(auto& t : tests) if(only.empty()||only==t.name) {
		found = true;
		const auto t0 = std::chrono::steady_clock::now();
		printf("\n%s\n", t.name);
		t.run();
		printf("  (%.1f s)\n", std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count());
	}
	if(!found) { printf("There is no test named %s\n", only.c_str()); return 2; }
	printf("\n%s\n", failures ? "SOME TESTS FAILED" : "All tests passed");
	return failures ? 1 : 0;
}

// ---------------------------------------------------------------- scripted window session

static Vec3 before;
bool run_script_step(int f, float w, float h, Sim& sim, Settings& s, const ScriptApp& app) {
	ImGuiIO& io = ImGui::GetIO();
	bool ok = true;
	auto expect = [&](bool condition, const char* what) { printf("  %s  %s\n", condition ? "ok  " : "FAIL", what); ok = ok&&condition; };
	auto on_screen = [&](Vec3 p) { // same mapping as in run_window()
		float x=0, y=0;
		sim.project(p, x, y);
		const float side=310, vw=w-side, k=std::max(vw/Sim::WIDTH, h/Sim::HEIGHT);
		return ImVec2(side+0.5f*vw+(x-0.5f*Sim::WIDTH)*k, 0.5f*h+(y-0.5f*Sim::HEIGHT)*k);
	};
	static ImVec2 p;
	if(f==160) { before = s.position; p = on_screen(sim.model_center()); io.AddMousePosEvent(p.x, p.y); }
	if(f==162) io.AddMouseButtonEvent(0, true);
	if(f>162&&f<=182) io.AddMousePosEvent(p.x+5*(f-162), p.y);
	if(f==185) { io.AddMouseButtonEvent(0, false); expect(s.position.x>before.x+0.03f, "dragging the model moves it"); }
	if(f==187) { before.x = s.yaw; io.AddMouseButtonEvent(1, true); }
	if(f>187&&f<=197) io.AddMousePosEvent(p.x+100+6*(f-187), p.y);
	if(f==200) { io.AddMouseButtonEvent(1, false); expect(s.yaw>before.x+10, "right-drag turns the model"); }
	if(f==202) { s.show_slice = true; s.surface_pressure = true; }
	if(f==300) { s = Settings(); s.ground=true; s.real_size=4.3f; s.size=0.3f; s.show_vortices = true; s.show_arrows = false; }
	if(f==420) { s.show_vortices = false; s.show_streamlines = true; s.slice_axis = 1; }
	if(f==440) { app.open("/nonexistent/model.stl"); }
	if(f==482) { if(const char* m=getenv("WT_TEST_MODEL")) { s.show_slice=false; s.show_arrows=true; s.surface_pressure=true; app.open(m); expect(sim.mesh().triangles()>0, "model file loaded"); } }
	if(f==460) { s.show_streamlines=false; s.show_slice=true; s.slice_pressure=true; }
	static float size_before;
	if(f==690) { // double-click the model
		s.show_arrows=true; s.show_slice=false; s.surface_pressure=true;
		size_before = s.size;
	}
	if(f==692) { p = on_screen(sim.model_center()+Vec3{0, 0, 0.7f*sim.model_half_size().z}); io.AddMousePosEvent(p.x, p.y); }
	if(f==694||f==698) io.AddMouseButtonEvent(0, true);
	if(f==696||f==700) io.AddMouseButtonEvent(0, false);
	if(f==702) { expect(s.size>2.4f*size_before, "double-click shrinks the tunnel"); expect(sim.voxels().solid_cells>0, "clicked part is inside"); }
	if(f==790) app.tunnel(0.25f, 0.8f);
	if(f==795) expect(sim.nz()>3*sim.ny(), "tunnel shape changes");
	if(f==704) expect(app.tab()==4, "inspecting opens the tunnel settings");
	if(f==855) { s = Settings(); app.tunnel(0.5f, 0.5f); }
	if(f==860) app.duct();
	if(f==864) { expect(s.fans.size()==3&&!s.wind_on, "duct example has 3 fans and no wind"); expect(std::fabs(s.fans[0].position.y+s.fans[1].position.y+s.fans[2].position.y)<1, "they sit side by side in the middle"); expect(app.tab()==2, "fan settings open"); }
	if(f>870&&f<990) sim.step(20); // fill the duct with moving air
	if(f==1005) { before = s.fans[2].position; p = on_screen(sim.fan_pose(s.fans[2]).center); io.AddMousePosEvent(p.x, p.y); }
	if(f==1007) io.AddMouseButtonEvent(0, true);
	if(f>1007&&f<=1027) io.AddMousePosEvent(p.x, p.y-4*(f-1007));
	if(f==1030) { io.AddMouseButtonEvent(0, false); expect(length(s.fans[2].position-before)>20, "dragging a fan moves it"); }
	if(f==1032) { size_before = s.fans[2].size; const FanPose q = sim.fan_pose(s.fans[2]); p = on_screen(q.center+q.half*q.u+q.half*q.v); before = {p.x-on_screen(q.center).x, p.y-on_screen(q.center).y, 0}; io.AddMousePosEvent(p.x, p.y); }
	if(f==1034) io.AddMouseButtonEvent(0, true);
	if(f>1034&&f<=1044) io.AddMousePosEvent(p.x+0.04f*(f-1034)*before.x, p.y+0.04f*(f-1034)*before.y);
	if(f==1047) { io.AddMouseButtonEvent(0, false); expect(std::fabs(s.fans[2].size/size_before-1.4f)<0.1f, "dragging a corner resizes a fan"); }
	if(f==1052) { p = on_screen(sim.model_center()+Vec3{0.85f*sim.model_half_size().x, 0, 0}); io.AddMousePosEvent(p.x, p.y); }
	if(f==1054) io.AddMouseButtonEvent(0, true);
	if(f==1056) io.AddMouseButtonEvent(0, false);
	if(f==1060) expect(app.tab()==3, "clicking the model opens its settings");
	static Settings kept;
	static Vec3 kept_place, kept_view;
	Vec3 right, down, toward;
	sim.camera_axes(right, down, toward);
	auto click = [&](int from, Vec3 side) { // on the view cube
		if(f==from) { const Vec3 q = app.cube(side); io.AddMousePosEvent(q.x, q.y); }
		if(f==from+2) io.AddMouseButtonEvent(0, true);
		if(f==from+4) io.AddMouseButtonEvent(0, false);
	};
	click(1105, {0, 0, 1});
	if(f==1150) expect(toward.z>0.9999f&&right.x>0.9999f, "view cube: from above, X to the right");
	click(1152, {0, 0, 1});
	if(f==1200) expect(toward.z<-0.9999f, "view cube: second click shows the other side");
	if(f==1202) sim.reset_camera();
	click(1204, {-1, 0, 0});
	if(f==1250) expect(toward.x<-0.9999f&&down.z<-0.9999f, "view cube: from -X, Z up");
	if(f==1252) sim.reset_camera();
	click(1254, {-1, -1, 1});
	if(f==1300) { expect(std::fabs(toward.x+0.57735f)<0.001f&&std::fabs(toward.y+0.57735f)<0.001f, "view cube: corner"); }
	if(f==1302) { s.yaw = 20; app.tunnel(0.6f, 0.4f); }
	if(f==1310) { s.position.y = 0.1f; s.fans[1].speed = 0.6f; }
	if(f==1312) { kept = s; kept_place = sim.model_origin(); kept_view = toward; app.save("ui test"); app.tunnel(0.5f, 0.5f); }
	if(f==1320) { s = Settings(); sim.reset_camera(); }
	if(f==1325) app.load("ui test");
	if(f==1335) {
		expect(s.fans==kept.fans&&s.yaw==kept.yaw&&!s.wind_on, "opened setup has the same fans and settings");
		expect(length(sim.model_origin()-kept_place)<0.05f&&length(toward-kept_view)<0.001f, "same place, tunnel and view");
	}
	static std::vector<Mount> places;
	auto place = [&](int i) { return on_screen(sim.model_origin()+(s.size*sim.nx())*(rotation(s.roll, s.pitch, s.yaw)*places[i].center)); };
	auto on_place = [&](const Fan& a, int i) { return length(a.position-(1000*s.real_size*places[i].center+(0.5f*a.thickness())*places[i].normal))<0.1f; };
	if(f==1350) app.duct();
	if(f==1354) { places = find_mounts(sim.mesh(), 1000*s.real_size); expect(places.size()>=3, "openings found"); expect(on_place(s.fans[0], 0), "new fans sit on the openings"); s.fans.resize(1); s.yaw = 30; }
	if(f==1358) { p = place(1); io.AddMousePosEvent(p.x, p.y); }
	if(f==1361) io.AddMouseButtonEvent(0, true);
	if(f==1363) io.AddMouseButtonEvent(0, false);
	if(f==1366) expect(s.fans.size()==2&&on_place(s.fans[1], 1), "click on an opening puts a fan there");
	if(f==1370) { p = on_screen(sim.fan_pose(s.fans[1]).center); io.AddMousePosEvent(p.x, p.y); }
	if(f==1372) io.AddMouseButtonEvent(0, true);
	if(f>1372&&f<=1382) { const ImVec2 q = place(2), z = place(1); io.AddMousePosEvent(p.x+(q.x-z.x+12)*(f-1372)/10, p.y+(q.y-z.y+9)*(f-1372)/10); }
	if(f==1386) { expect(s.fans.size()==2&&on_place(s.fans[1], 2), "dragged fan snaps to the next opening"); io.AddMouseButtonEvent(0, false); }
	auto press = [&](int from, float x, float y) {
		if(f==from) io.AddMousePosEvent(x, y);
		if(f==from+2) io.AddMouseButtonEvent(0, true);
		if(f==from+4) io.AddMouseButtonEvent(0, false);
	};
	click(1420, {0, -1, 1});
	if(f==1460) expect(std::fabs(toward.y+0.70711f)<0.001f&&std::fabs(toward.z-0.70711f)<0.001f, "view cube: edge between -Y and +Z");
	if(f==1462) { p = {app.cube({0, 0, 0}).x, app.cube({0, 0, 0}).y}; io.AddMousePosEvent(p.x, p.y); kept_view = toward; }
	if(f==1464) io.AddMouseButtonEvent(0, true);
	if(f>1464&&f<=1474) io.AddMousePosEvent(p.x+3*(f-1464), p.y+(f-1464));
	if(f==1477) { io.AddMouseButtonEvent(0, false); kept_place = toward; expect(length(toward-kept_view)>0.2f, "view cube: dragging turns the view"); }
	if(f==1500) expect(length(toward-kept_place)<0.001f, "view cube: it stays at the dragged angle");
	press(1390, 79, 419); // "Snap to opening"
	if(f==1397) {
		bool on_any = false;
		for(int i=0; i<(int)places.size(); i++) on_any = on_any||(i!=2&&on_place(s.fans[1], i));
		expect(on_any, "button: snaps to the next free opening");
	}
	press(1400, 216, 419); // "Place by click"
	if(f==1407) p = on_screen(sim.model_center()+Vec3{0, 0, sim.model_half_size().z*0.75f});
	press(1408, p.x, p.y);
	if(f==1416) {
		const FanPose q = sim.fan_pose(s.fans[1]);
		expect(q.axis.z<-0.95f, "button: fan placed on top of the model by a click");
		const float bottom = q.center.z-0.5f*0.001f*s.fans[1].thickness()/sim.cell_size();
		expect(bottom>0&&bottom<sim.model_half_size().z+0.5f, "it touches the surface");
	}
	return ok;
}
string script_screenshot(int f) {
	return f==150 ? "1-arrows" : f==195 ? "2-rotate" : f==290 ? "3-slice-pressure" : f==415 ? "4-vortices" : f==445 ? "5-streamlines-error" : f==480 ? "6-pressure-slice" : f==680 ? "7-file" : f==785 ? "8-inspect" : f==850 ? "9-shape" : f==1000 ? "10-fans" : f==1050 ? "11-fan-resized" : f==1100 ? "12-model-tab" : f==1149 ? "13-top" : f==1301 ? "14-corner" : f==1345 ? "15-restored" : f==1360 ? "16-openings" : f==1385 ? "17-snapped" : f==1419 ? "18-placed" : f==1424 ? "19-edge" : f==1501 ? "20-turned" : "";
}
bool script_done(int f) { return f>=1502; }
