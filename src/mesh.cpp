#include "mesh.hpp"
#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <memory>
#include <stdexcept>
#define CGLTF_IMPLEMENTATION
#include "cgltf.h"

using std::string;
using std::vector;

static constexpr size_t MAX_TRIANGLES = 20000000;

Mat3 Mat3::operator*(const Mat3& b) const {
	Mat3 r;
	for(int i=0; i<3; i++) for(int j=0; j<3; j++) r.m[i][j] = m[i][0]*b.m[0][j]+m[i][1]*b.m[1][j]+m[i][2]*b.m[2][j];
	return r;
}
Mat3 rotation(float roll, float pitch, float yaw) {
	const float d = 3.14159265f/180.0f;
	const float cr=cosf(roll*d), sr=sinf(roll*d), cp=cosf(pitch*d), sp=sinf(pitch*d), cy=cosf(yaw*d), sy=sinf(yaw*d);
	const Mat3 X = {{{1,0,0},{0,cr,-sr},{0,sr,cr}}}, Y = {{{cp,0,sp},{0,1,0},{-sp,0,cp}}}, Z = {{{cy,-sy,0},{sy,cy,0},{0,0,1}}};
	return Z*Y*X;
}

void TriMesh::normalize() {
	vector<Vec3> ok;
	ok.reserve(v.size());
	auto finite = [](Vec3 p) { return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z); };
	for(size_t i=0; i+2<v.size(); i+=3) if(finite(v[i])&&finite(v[i+1])&&finite(v[i+2])) ok.insert(ok.end(), {v[i], v[i+1], v[i+2]});
	v.swap(ok);
	if(v.empty()) throw std::runtime_error("The file contains no triangles.");
	Vec3 lo=v[0], hi=v[0];
	for(const Vec3& p : v) {
		lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
		hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
	}
	const Vec3 size=hi-lo, center=0.5f*(lo+hi);
	source_size = std::max({size.x, size.y, size.z});
	if(!(source_size>0.0f)||!std::isfinite(source_size)) throw std::runtime_error("The model has no size.");
	for(Vec3& p : v) p = (1.0f/source_size)*(p-center);
	half = (0.5f/source_size)*size;
	source_center = center;
}
void TriMesh::y_up_to_z_up() {
	auto turn = [](Vec3 p) { return Vec3{p.x, -p.z, p.y}; };
	for(Vec3& p : v) p = turn(p);
	half = {half.x, half.z, half.y};
	source_center = turn(source_center);
}

static vector<char> read_file(const string& path) {
	std::ifstream f(path, std::ios::binary|std::ios::ate);
	if(!f) throw std::runtime_error("Can't open the file.");
	const std::streamoff n = f.tellg();
	if(n<=0) throw std::runtime_error("The file is empty.");
	vector<char> data((size_t)n);
	f.seekg(0);
	if(!f.read(data.data(), n)) throw std::runtime_error("Can't read the file.");
	return data;
}

static void load_stl(const vector<char>& d, vector<Vec3>& v) {
	if(d.size()>=84) { // binary: 80 byte header, count, 50 bytes per triangle
		uint32_t n;
		memcpy(&n, d.data()+80, 4);
		const bool ascii_like = memcmp(d.data(), "solid", 5)==0;
		const uint64_t need = 84ull+50ull*n;
		if(n>0 && (need==d.size() || (!ascii_like&&need<=d.size()))) {
			if(n>MAX_TRIANGLES) throw std::runtime_error("The model has too many triangles (limit: 20 million).");
			v.resize(3ull*n);
			for(size_t i=0; i<n; i++) memcpy(&v[3*i], d.data()+84+50*i+12, 36);
			return;
		}
	}
	const string s(d.begin(), d.end()); // ASCII
	for(size_t p=s.find("vertex"); p!=string::npos; p=s.find("vertex", p)) {
		p += 6;
		const char* c = s.c_str()+p;
		float f[3];
		for(float& x : f) {
			char* e;
			x = strtof(c, &e);
			if(e==c) throw std::runtime_error("The STL file is damaged.");
			c = e;
		}
		v.push_back({f[0], f[1], f[2]});
	}
	if(v.empty()||v.size()%3!=0) throw std::runtime_error("This is not a valid STL file, or it is damaged.");
}

static void load_obj(const vector<char>& d, vector<Vec3>& out) {
	const string s(d.begin(), d.end());
	vector<Vec3> pos;
	const char* c = s.c_str();
	const char* const end = c+s.size();
	while(c<end) {
		const char* e = (const char*)memchr(c, '\n', end-c);
		if(!e) e = end;
		string line(c, e);
		c = e+1;
		while(!line.empty()&&line.back()=='\\'&&c<end) { // continued line
			line.pop_back();
			e = (const char*)memchr(c, '\n', end-c);
			if(!e) e = end;
			line.append(c, e);
			c = e+1;
		}
		const size_t b = line.find_first_not_of(" \t");
		if(b==string::npos||b+1>=line.size()||!isspace((unsigned char)line[b+1])) continue;
		const char* q = line.c_str()+b+1;
		if(line[b]=='v') {
			Vec3 p;
			char* n;
			p.x = strtof(q, &n); p.y = strtof(n, &n); p.z = strtof(n, &n);
			pos.push_back(p);
		} else if(line[b]=='f') {
			vector<Vec3> face;
			while(true) {
				char* n;
				const long i = strtol(q, &n, 10);
				if(n==q) break;
				const long k = i>0 ? i-1 : (long)pos.size()+i;
				if(i==0||k<0||k>=(long)pos.size()) throw std::runtime_error("The OBJ file refers to points that don't exist.");
				face.push_back(pos[k]);
				q = n;
				while(*q&&!isspace((unsigned char)*q)) q++; // skip /texture/normal
			}
			for(size_t i=2; i<face.size(); i++) out.insert(out.end(), {face[0], face[i-1], face[i]});
		}
	}
}

static void load_gltf(const string& path, vector<Vec3>& out) {
	cgltf_options options = {};
	cgltf_data* raw = nullptr;
	if(cgltf_parse_file(&options, path.c_str(), &raw)!=cgltf_result_success) throw std::runtime_error("This is not a valid glTF/GLB file.");
	std::unique_ptr<cgltf_data, void(*)(cgltf_data*)> data(raw, cgltf_free);
	if(cgltf_load_buffers(&options, raw, path.c_str())!=cgltf_result_success) throw std::runtime_error("Can't load the glTF data. If it is a .gltf with a separate .bin file, keep both together.");
	if(cgltf_validate(raw)!=cgltf_result_success) throw std::runtime_error("The glTF file is damaged.");
	bool compressed = false;
	auto add = [&](const cgltf_node* node) {
		if(!node->mesh) return;
		float m[16];
		cgltf_node_transform_world(node, m);
		for(size_t i=0; i<node->mesh->primitives_count; i++) {
			const cgltf_primitive& p = node->mesh->primitives[i];
			if(p.has_draco_mesh_compression) { compressed = true; continue; }
			if(p.type!=cgltf_primitive_type_triangles&&p.type!=cgltf_primitive_type_triangle_strip&&p.type!=cgltf_primitive_type_triangle_fan) continue;
			const cgltf_accessor* a = cgltf_find_accessor(&p, cgltf_attribute_type_position, 0);
			if(!a) continue;
			const size_t n = p.indices ? p.indices->count : a->count;
			auto at = [&](size_t k) -> Vec3 {
				const size_t j = p.indices ? cgltf_accessor_read_index(p.indices, k) : k;
				float f[3] = {0, 0, 0};
				if(j<a->count) cgltf_accessor_read_float(a, j, f, 3);
				return {m[0]*f[0]+m[4]*f[1]+m[8]*f[2]+m[12], m[1]*f[0]+m[5]*f[1]+m[9]*f[2]+m[13], m[2]*f[0]+m[6]*f[1]+m[10]*f[2]+m[14]};
			};
			if(p.type==cgltf_primitive_type_triangles) for(size_t k=0; k+2<n; k+=3) out.insert(out.end(), {at(k), at(k+1), at(k+2)});
			else if(p.type==cgltf_primitive_type_triangle_strip) for(size_t k=0; k+2<n; k++) out.insert(out.end(), {at(k), at(k+1+k%2), at(k+2-k%2)});
			else for(size_t k=1; k+1<n; k++) out.insert(out.end(), {at(0), at(k), at(k+1)});
			if(out.size()>3*MAX_TRIANGLES) throw std::runtime_error("The model has too many triangles (limit: 20 million).");
		}
	};
	const cgltf_scene* scene = raw->scene ? raw->scene : raw->scenes_count ? raw->scenes : nullptr;
	if(scene) {
		std::function<void(const cgltf_node*)> walk = [&](const cgltf_node* n) {
			add(n);
			for(size_t i=0; i<n->children_count; i++) walk(n->children[i]);
		};
		for(size_t i=0; i<scene->nodes_count; i++) walk(scene->nodes[i]);
	} else {
		for(size_t i=0; i<raw->nodes_count; i++) add(&raw->nodes[i]);
	}
	if(out.empty()&&compressed) throw std::runtime_error("This GLB uses Draco compression, which isn't supported. Export it again without compression.");
	for(Vec3& p : out) p = {p.x, -p.z, p.y}; // glTF is always y-up
}

TriMesh load_mesh(const string& path) {
	const size_t dot=path.find_last_of('.'), slash=path.find_last_of('/');
	string ext = dot==string::npos ? "" : path.substr(dot+1);
	for(char& c : ext) c = (char)tolower((unsigned char)c);
	TriMesh mesh;
	mesh.name = path.substr(slash==string::npos ? 0 : slash+1);
	if(ext=="stl") load_stl(read_file(path), mesh.v);
	else if(ext=="obj") load_obj(read_file(path), mesh.v);
	else if(ext=="glb"||ext=="gltf") { load_gltf(path, mesh.v); mesh.unit = 1.0f; }
	else throw std::runtime_error("Unsupported file type. Use STL, OBJ, GLB or glTF.");
	if(mesh.triangles()>MAX_TRIANGLES) throw std::runtime_error("The model has too many triangles (limit: 20 million).");
	mesh.normalize();
	return mesh;
}

// ---------------------------------------------------------------- drawing

vector<float> make_display_mesh(const TriMesh& mesh, size_t max_triangles) {
	const vector<Vec3>& v = mesh.v;
	const size_t n = v.size();
	if(n/3>max_triangles) return {};
	// find corners that share a position
	vector<std::pair<uint64_t, uint32_t>> order(n);
	auto grid = [](float x) { return (uint64_t)((x+0.5f)*1048575.0f+0.5f)&0x1FFFFF; };
	for(size_t i=0; i<n; i++) order[i] = {grid(v[i].x)<<42|grid(v[i].y)<<21|grid(v[i].z), (uint32_t)i};
	std::sort(order.begin(), order.end());
	vector<Vec3> face(n/3), normal(n); // face normals, length = 2x area
	for(size_t t=0; t<n/3; t++) face[t] = cross(v[3*t+1]-v[3*t], v[3*t+2]-v[3*t]);
	for(size_t s=0; s<n;) {
		size_t e = s;
		while(e<n&&order[e].first==order[s].first) e++;
		for(size_t i=s; i<e; i++) {
			const Vec3 f = face[order[i].second/3];
			const float lf = length(f);
			Vec3 sum = f;
			const size_t from=i>s+64 ? i-64 : s, to=std::min(e, from+129); // limit the work for points with very many neighbors
			for(size_t k=from; k<to; k++) {
				const Vec3 g = face[order[k].second/3];
				if(k!=i&&dot(f, g)>0.8f*lf*length(g)) sum = sum+g; // less than 37 degrees apart: smooth
			}
			const float l = length(sum);
			normal[order[i].second] = l>0 ? (1.0f/l)*sum : Vec3{0, 0, 1};
		}
		s = e;
	}
	// Split at the middle of the longest edge. Neighbors split shared edges at the same point, so no gaps appear.
	struct Corner { Vec3 p, n; };
	struct Tri { Corner c[3]; };
	const float longest = 1.0f/64.0f;
	vector<float> out;
	out.reserve(18*(n/3));
	vector<Tri> stack;
	for(size_t t=0; t<n/3; t++) {
		if(!(length(face[t])>0)) continue;
		stack.push_back({{{v[3*t], normal[3*t]}, {v[3*t+1], normal[3*t+1]}, {v[3*t+2], normal[3*t+2]}}});
		while(!stack.empty()) {
			const Tri q = stack.back();
			stack.pop_back();
			int k = 0;
			float l[3];
			for(int i=0; i<3; i++) { l[i] = length(q.c[(i+1)%3].p-q.c[i].p); if(l[i]>l[k]) k = i; }
			if(l[k]>longest) {
				const Corner &a=q.c[k], &b=q.c[(k+1)%3], &c=q.c[(k+2)%3];
				const Corner m = {0.5f*(a.p+b.p), 0.5f*(a.n+b.n)};
				stack.push_back({{a, m, c}});
				stack.push_back({{m, b, c}});
				continue;
			}
			if(out.size()/18>=max_triangles) return {};
			for(const Corner& c : q.c) out.insert(out.end(), {c.p.x, c.p.y, c.p.z});
			for(const Corner& c : q.c) out.insert(out.end(), {c.n.x, c.n.y, c.n.z});
		}
	}
	return out;
}

// ---------------------------------------------------------------- built-in shapes

const char* const shape_names[SHAPE_COUNT] = { "Car", "Sphere", "Cube", "Cylinder", "Wing", "Cone", "Duct with 3 fans" };

typedef vector<std::pair<float, float>> Profile;

// Extrude a counter-clockwise star-shaped x/z profile (seen from -y) along y.
static void extrude(vector<Vec3>& v, const Profile& p, float y0, float y1) {
	float cx=0, cz=0;
	for(auto& q : p) { cx += q.first/p.size(); cz += q.second/p.size(); }
	for(size_t i=0; i<p.size(); i++) {
		const auto a=p[i], b=p[(i+1)%p.size()];
		const Vec3 a0={a.first, y0, a.second}, b0={b.first, y0, b.second}, a1={a.first, y1, a.second}, b1={b.first, y1, b.second};
		v.insert(v.end(), {a0, b0, Vec3{cx, y0, cz}, b1, a1, Vec3{cx, y1, cz}, a0, a1, b1, a0, b1, b0});
	}
}
static Profile circle(float x, float z, float r, int n) {
	Profile p;
	for(int i=0; i<n; i++) p.push_back({x+r*cosf(6.2831853f*i/n), z+r*sinf(6.2831853f*i/n)});
	return p;
}

TriMesh make_duct(bool closed) {
	TriMesh m;
	m.name = shape_names[SHAPE_DUCT];
	const float X0=-150, X1=150, wall=4;
	auto ring = [&](float x, float w, float h) { return std::vector<Vec3>{{x, -w/2, -h/2}, {x, w/2, -h/2}, {x, w/2, h/2}, {x, -w/2, h/2}}; };
	const vector<Vec3> oa=ring(X0, 420+2*wall, 140+2*wall), ob=ring(X1, 420+2*wall, 60+2*wall);
	const float xi = closed ? X1-3*wall : X1; // a closed duct has an end wall
	const float hi = closed ? 140-80*(xi-X0)/(X1-X0) : 60;
	const vector<Vec3> ia=ring(X0, 420, 140), ib=ring(xi, 420, hi);
	auto quad = [&](Vec3 a, Vec3 b, Vec3 c, Vec3 d) { m.v.insert(m.v.end(), {a, b, c, a, c, d}); };
	for(int i=0; i<4; i++) {
		const int j = (i+1)%4;
		quad(oa[i], ob[i], ob[j], oa[j]);
		quad(ia[i], ia[j], ib[j], ib[i]);
		quad(oa[i], oa[j], ia[j], ia[i]);
		if(!closed) quad(ob[i], ib[i], ib[j], ob[j]);
	}
	if(closed) {
		quad(ob[0], ob[3], ob[2], ob[1]);
		quad(ib[0], ib[1], ib[2], ib[3]);
	}
	m.normalize();
	return m;
}

TriMesh make_shape(Shape shape) {
	if(shape==SHAPE_DUCT) return make_duct(false);
	TriMesh m;
	m.name = shape_names[shape];
	vector<Vec3>& v = m.v;
	switch(shape) {
		case SHAPE_CAR: { // nose points at the wind (-x)
			extrude(v, {{-2.10f,0.30f},{2.10f,0.32f},{2.15f,0.85f},{2.00f,1.00f},{-1.00f,0.95f},{-2.00f,0.74f},{-2.15f,0.55f}}, -0.88f, 0.88f); // body
			extrude(v, {{-1.05f,0.90f},{1.90f,0.90f},{1.15f,1.40f},{0.30f,1.46f},{-0.30f,1.42f}}, -0.72f, 0.72f); // cabin
			for(float x : {-1.30f, 1.30f}) for(float y : {-0.90f, 0.66f}) extrude(v, circle(x, 0.33f, 0.33f, 32), y, y+0.24f);
			break;
		}
		case SHAPE_SPHERE: {
			const int n=64, k=32;
			auto at = [&](int i, int j) -> Vec3 {
				const float a=6.2831853f*(i%n)/n, b=3.14159265f*j/k;
				return {sinf(b)*cosf(a), sinf(b)*sinf(a), cosf(b)};
			};
			for(int j=0; j<k; j++) for(int i=0; i<n; i++) {
				if(j<k-1) v.insert(v.end(), {at(i, j), at(i, j+1), at(i+1, j+1)});
				if(j>0) v.insert(v.end(), {at(i, j), at(i+1, j+1), at(i+1, j)});
			}
			break;
		}
		case SHAPE_CUBE: extrude(v, {{-1,-1},{1,-1},{1,1},{-1,1}}, -1, 1); break;
		case SHAPE_CYLINDER: extrude(v, circle(0, 0, 0.5f, 64), -1.5f, 1.5f); break;
		case SHAPE_WING: { // NACA 0015 section, 8 degrees nose-up
			Profile p;
			const int n = 40;
			auto thickness = [](float x) { return 0.75f*(0.2969f*sqrtf(x)-0.1260f*x-0.3516f*x*x+0.2843f*x*x*x-0.1036f*x*x*x*x); };
			for(int i=0; i<n; i++) { const float x=0.5f-0.5f*cosf(3.14159265f*i/n); p.push_back({x, -thickness(x)}); }
			for(int i=n; i>0; i--) { const float x=0.5f-0.5f*cosf(3.14159265f*i/n); p.push_back({x, thickness(x)}); }
			extrude(v, p, -0.75f, 0.75f);
			const Mat3 R = rotation(0, 8, 0);
			for(Vec3& q : v) q = R*q;
			break;
		}
		case SHAPE_CONE: { // tip points at the wind
			const int n = 64;
			for(int i=0; i<n; i++) {
				const float a=6.2831853f*i/n, b=6.2831853f*((i+1)%n)/n;
				const Vec3 A={1, 0.5f*cosf(a), 0.5f*sinf(a)}, B={1, 0.5f*cosf(b), 0.5f*sinf(b)};
				v.insert(v.end(), {Vec3{-1, 0, 0}, B, A, Vec3{1, 0, 0}, A, B});
			}
			break;
		}
		default: break;
	}
	m.normalize();
	return m;
}
