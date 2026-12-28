#include "mounts.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>

using std::vector;

static const struct { float size, screws; } standard[] = { {40, 32}, {50, 40}, {60, 50}, {70, 60}, {80, 71.5f}, {92, 82.5f}, {120, 105}, {140, 124.5f}, {200, 154} };

static Vec3 unit(Vec3 a) { const float l = length(a); return l>0 ? (1.0f/l)*a : Vec3{0, 0, 0}; }
static float fan_for_opening(float d) { // smallest fan that covers it
	for(auto& s : standard) if(s.size>=0.97f*d) return s.size;
	return std::min(d, 1000.0f);
}

namespace {
struct Loop { // outline of a hole
	Vec3 center, u;
	float a=0, b=0; // extent along u and across, a>=b
	bool round = false;
};
}

static Loop measure(const vector<Vec3>& p, Vec3 n, float area) {
	Loop best;
	float smallest = 1e30f;
	for(size_t i=0; i<p.size(); i++) { // smallest rectangle around it, along one of its edges
		const Vec3 u=unit(p[(i+1)%p.size()]-p[i]), v=cross(n, u);
		if(length(u)==0) continue;
		float u0=1e30f, u1=-1e30f, v0=1e30f, v1=-1e30f;
		for(const Vec3& q : p) {
			const float x=dot(q-p[0], u), y=dot(q-p[0], v);
			u0=std::min(u0, x); u1=std::max(u1, x); v0=std::min(v0, y); v1=std::max(v1, y);
		}
		const float a=u1-u0, b=v1-v0;
		if(a*b>=0.9999f*smallest) continue;
		smallest = a*b;
		best.center = p[0]+(0.5f*(u0+u1))*u+(0.5f*(v0+v1))*v;
		best.a = std::max(a, b);
		best.b = std::min(a, b);
		best.u = a>=b ? u : v;
	}
	const float r = 0.25f*(best.a+best.b);
	best.round = p.size()>=8&&best.b>0.94f*best.a&&std::fabs(area/(3.14159265f*r*r)-1)<0.08f;
	return best;
}

vector<Mount> find_mounts(const TriMesh& mesh, float mm) {
	vector<Mount> found;
	const vector<Vec3>& p = mesh.v;
	const uint32_t nt = (uint32_t)(p.size()/3);
	if(nt==0||nt>1500000||!(mm>0)) return found;
	// corners that share a position get the same number
	vector<uint32_t> id(p.size());
	vector<Vec3> at;
	{
		std::unordered_map<uint64_t, uint32_t> known;
		known.reserve(p.size()/4);
		auto grid = [](float x) { return (uint64_t)((x+0.6f)*1000000.0f+0.5f)&0x1FFFFF; };
		for(size_t i=0; i<p.size(); i++) {
			const auto r = known.emplace(grid(p[i].x)<<42|grid(p[i].y)<<21|grid(p[i].z), (uint32_t)at.size());
			if(r.second) at.push_back(p[i]);
			id[i] = r.first->second;
		}
	}
	double volume = 0;
	vector<Vec3> normal(nt); // length = 2x area
	std::unordered_map<uint64_t, uint32_t> edges; // directed edge -> triangle
	edges.reserve(p.size());
	auto key = [](uint32_t a, uint32_t b) { return (uint64_t)a<<32|b; };
	for(uint32_t t=0; t<nt; t++) {
		normal[t] = cross(p[3*t+1]-p[3*t], p[3*t+2]-p[3*t]);
		volume += dot(p[3*t], cross(p[3*t+1], p[3*t+2]));
		for(int k=0; k<3; k++) edges[key(id[3*t+k], id[3*t+(k+1)%3])] = t;
	}
	const float outward = volume<0 ? -1.0f : 1.0f; // some files are inside out
	// flat surfaces: grow from the largest triangles
	vector<uint32_t> order(nt);
	for(uint32_t t=0; t<nt; t++) order[t] = t;
	std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) { return dot(normal[a], normal[a])>dot(normal[b], normal[b]); });
	vector<int32_t> region(nt, -1);
	int32_t regions = 0;
	const float flat = std::max(2e-5f, 0.05f/mm); // 0.05 mm
	for(const uint32_t seed : order) {
		if(region[seed]>=0) continue;
		const Vec3 n = unit(normal[seed]);
		if(length(n)==0) break;
		const int32_t r = regions++;
		vector<uint32_t> part{seed};
		region[seed] = r;
		float area = 0;
		for(size_t i=0; i<part.size(); i++) {
			const uint32_t t = part[i];
			area += 0.5f*length(normal[t]);
			for(int k=0; k<3; k++) {
				const auto e = edges.find(key(id[3*t+(k+1)%3], id[3*t+k]));
				if(e==edges.end()||region[e->second]>=0) continue;
				const uint32_t o = e->second;
				if(length(normal[o])>1e-9f&&dot(unit(normal[o]), n)<0.999f) continue;
				bool on_plane = true;
				for(int c=0; c<3; c++) on_plane = on_plane&&std::fabs(dot(p[3*o+c]-p[3*seed], n))<flat;
				if(!on_plane) continue;
				region[o] = r;
				part.push_back(o);
			}
		}
		if(area*mm*mm<60) continue; // mm^2
		// outlines: edges whose other side is not in the surface
		std::unordered_multimap<uint32_t, uint32_t> next;
		Vec3 longest;
		for(const uint32_t t : part) for(int k=0; k<3; k++) {
			const uint32_t a=id[3*t+k], b=id[3*t+(k+1)%3];
			const auto e = edges.find(key(b, a));
			if(e!=edges.end()&&region[e->second]==r) continue;
			next.emplace(a, b);
			if(length(at[b]-at[a])>length(longest)) longest = at[b]-at[a];
		}
		vector<Loop> openings, holes;
		while(!next.empty()) {
			auto e = next.begin();
			const uint32_t first = e->first;
			vector<Vec3> loop;
			uint32_t here = first;
			do {
				loop.push_back(at[here]);
				here = e->second;
				next.erase(e);
				e = next.find(here);
			} while(here!=first&&e!=next.end());
			if(here!=first||loop.size()<3) continue;
			float turn = 0;
			for(size_t i=1; i+1<loop.size(); i++) turn += 0.5f*dot(cross(loop[i]-loop[0], loop[i+1]-loop[0]), n);
			if(turn>=0) continue; // the outer edge runs the other way around than holes
			const Loop l = measure(loop, n, -turn);
			if(l.round&&l.a*mm>2.4f&&l.a*mm<9) holes.push_back(l);
			else if(l.b*mm>=30&&-turn>0.7f*l.a*l.b) openings.push_back(l);
		}
		const Vec3 out = outward*n;
		const size_t before = found.size();
		// four screw holes in a square
		for(size_t i=0; i<holes.size()&&holes.size()<400; i++) for(size_t j=i+1; j<holes.size(); j++) {
			const Vec3 d = holes[j].center-holes[i].center;
			for(auto& s : standard) {
				if(std::fabs(length(d)*mm-1.41421356f*s.screws)>3.0f) continue;
				const Vec3 m=0.5f*(holes[i].center+holes[j].center), across=0.5f*cross(n, d);
				Vec3 sum=holes[i].center+holes[j].center, side;
				int corners = 2;
				for(const float sign : {-1.0f, 1.0f}) for(const Loop& h : holes) if(length(h.center-m-sign*across)*mm<2.5f) { sum = sum+h.center; side = h.center; corners++; break; }
				if(corners!=4) continue;
				const Vec3 c = 0.25f*sum;
				bool known = false;
				for(size_t k=before; k<found.size(); k++) known = known||length(found[k].center-c)*mm<2;
				if(!known) found.push_back({c, out, unit(side-holes[i].center), s.size, true, false});
			}
		}
		// openings: one round or square one per fan, or a long one for several fans side by side
		for(const Loop& l : openings) {
			const int count = l.round ? 1 : (int)std::lround(l.a/l.b);
			if(count>4||(!l.round&&std::fabs(l.a/l.b-count)>0.15f)) continue;
			const float size = fan_for_opening((l.round ? 0.5f*(l.a+l.b) : l.b)*mm);
			for(int k=0; k<count; k++) {
				const Vec3 c = l.center+((k-0.5f*(count-1))*l.a/count)*l.u;
				bool known = false; // by its screw holes
				for(size_t i=before; i<found.size(); i++) known = known||length(found[i].center-c)*mm<0.25f*found[i].size;
				if(!known) found.push_back({c, out, l.round ? unit(longest) : l.u, size, false, false});
			}
		}
	}
	// something in front of the opening?
	for(Mount& m : found) {
		const Vec3 o = m.center+(0.5f/mm)*m.normal;
		for(uint32_t t=0; t<nt&&!m.enclosed; t++) {
			const Vec3 A=p[3*t], e1=p[3*t+1]-A, e2=p[3*t+2]-A, h=cross(m.normal, e2);
			const float a = dot(e1, h);
			if(std::fabs(a)<1e-12f) continue;
			const Vec3 s=o-A, q=cross(s, e1);
			const float x=dot(s, h)/a, y=dot(m.normal, q)/a;
			m.enclosed = x>=0&&y>=0&&x+y<=1&&dot(e2, q)/a>0;
		}
	}
	std::stable_sort(found.begin(), found.end(), [](const Mount& a, const Mount& b) {
		if(a.enclosed!=b.enclosed) return b.enclosed;
		if(a.screws!=b.screws) return a.screws;
		return a.size>b.size;
	});
	if(found.size()>64) found.resize(64);
	return found;
}
