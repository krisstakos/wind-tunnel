#include "voxelizer.hpp"
#include <algorithm>
#include <atomic>
#include <cstring>
#include <thread>

// Cast grid-aligned rays along all 3 axes. Every axis votes whether a cell is inside; the majority wins. Rays that hit
// a hole in the mesh abstain. Features thinner than a cell, which no cell center falls into, are kept as a 1-cell layer.

namespace {
struct Hit { uint32_t column; float h; int8_t sign; bool facing; };

void cast_axis(const std::vector<Vec3>& pts, int axis, const int n[3], std::vector<uint8_t>& votes, std::atomic<bool>& leaky) {
	const int a=axis, b=(axis+1)%3, c=(axis+2)%3; // ray direction, column coordinates
	const int nb=n[b], nc=n[c], na=n[a];
	const size_t stride[3] = { 1, (size_t)n[0], (size_t)n[0]*n[1] };
	std::vector<Hit> hits;
	hits.reserve(pts.size());
	auto get = [](const Vec3& v, int i) { return (double)(i==0 ? v.x : i==1 ? v.y : v.z); };
	// tiny offsets keep rays from going exactly through edges and corners
	const double ob=0.5*nb-0.5+1.37e-4, oc=0.5*nc-0.5+2.71e-4, oa=0.5*na-0.5;
	for(size_t t=0; t+2<pts.size(); t+=3) {
		double B[3], C[3], A[3];
		for(int k=0; k<3; k++) { A[k] = get(pts[t+k], a)+oa; B[k] = get(pts[t+k], b)+ob; C[k] = get(pts[t+k], c)+oc; }
		const double area = (B[1]-B[0])*(C[2]-C[0])-(B[2]-B[0])*(C[1]-C[0]);
		if(area==0.0) continue;
		const double nb_=(C[1]-C[0])*(A[2]-A[0])-(C[2]-C[0])*(A[1]-A[0]), nc_=(A[1]-A[0])*(B[2]-B[0])-(A[2]-A[0])*(B[1]-B[0]);
		const bool facing = area*area>0.3*(area*area+nb_*nb_+nc_*nc_); // the ray hits the surface at a steep angle
		const int b0=(int)std::ceil(std::clamp(std::min({B[0],B[1],B[2]}), 0.0, (double)nb)), b1=(int)std::floor(std::clamp(std::max({B[0],B[1],B[2]}), -1.0, nb-1.0));
		const int c0=(int)std::ceil(std::clamp(std::min({C[0],C[1],C[2]}), 0.0, (double)nc)), c1=(int)std::floor(std::clamp(std::max({C[0],C[1],C[2]}), -1.0, nc-1.0));
		for(int ic=c0; ic<=c1; ic++) for(int ib=b0; ib<=b1; ib++) {
			// Edge functions are evaluated with a fixed edge direction, so both triangles that share an edge agree exactly.
			auto edge = [&](int i, int j) {
				const bool flip = B[i]>B[j]||(B[i]==B[j]&&C[i]>C[j]);
				if(flip) std::swap(i, j);
				const double e = (B[j]-B[i])*(ic-C[i])-(C[j]-C[i])*(ib-B[i]);
				return flip ? -e : e;
			};
			const double w0=edge(1, 2), w1=edge(2, 0), w2=edge(0, 1);
			if(!((w0>0&&w1>0&&w2>0)||(w0<0&&w1<0&&w2<0))) continue;
			hits.push_back({(uint32_t)(ib+ic*nb), (float)((w0*A[0]+w1*A[1]+w2*A[2])/(w0+w1+w2)), (int8_t)(area>0 ? 1 : -1), facing});
		}
	}
	std::sort(hits.begin(), hits.end(), [](const Hit& p, const Hit& q) { return p.column!=q.column ? p.column<q.column : p.h<q.h; });
	for(size_t s=0; s<hits.size();) {
		size_t e = s;
		int sum = 0;
		while(e<hits.size()&&hits[e].column==hits[s].column) sum += hits[e++].sign;
		const size_t base = (size_t)(hits[s].column%nb)*stride[b]+(size_t)(hits[s].column/nb)*stride[c];
		const bool consistent=sum==0, even=(e-s)%2==0; // consistent normals: use winding number, handles overlapping parts
		if(consistent||even) {
			int winding = 0;
			for(size_t k=s; k+1<e; k++) {
				winding += hits[k].sign;
				if(consistent ? winding!=0 : (k-s)%2==0) {
					const int h0=(int)std::ceil(std::clamp(hits[k].h, 0.0f, (float)na)), h1=(int)std::floor(std::clamp(hits[k+1].h, -1.0f, na-1.0f));
					for(int h=h0; h<=h1; h++) votes[base+h*stride[a]] |= 1;
					if(hits[k].facing&&hits[k+1].facing&&std::ceil(hits[k].h)>std::floor(hits[k+1].h)) { // wall between two cell centers
						const float mid = std::round(0.5f*(hits[k].h+hits[k+1].h));
						if(mid>=0&&mid<na) votes[base+(size_t)mid*stride[a]] |= 2;
					}
				}
			}
		} else {
			leaky = true;
			for(int h=0; h<na; h++) votes[base+h*stride[a]] |= (uint8_t)(16<<a); // abstain
		}
		s = e;
	}
	for(const Hit& hit : hits) { // remember where the surface is, for thin parts
		const float r = std::round(hit.h);
		if(r>=0&&r<na) votes[(hit.column%nb)*stride[b]+(hit.column/nb)*stride[c]+(size_t)r*stride[a]] |= 128;
	}
}
}

VoxelInfo voxelize(const std::vector<Vec3>& points, int nx, int ny, int nz, uint8_t* mask) {
	VoxelInfo info;
	const int n[3] = { nx, ny, nz };
	const size_t N = (size_t)nx*ny*nz;
	for(const Vec3& p : points) if(std::fabs(p.x)>0.5f*nx||std::fabs(p.y)>0.5f*ny||std::fabs(p.z)>0.5f*nz) { info.clipped = true; break; }
	std::vector<uint8_t> votes[3];
	std::atomic<bool> leaky{false};
	std::thread threads[3];
	for(int a=0; a<3; a++) threads[a] = std::thread([&, a] { votes[a].assign(N, 0); cast_axis(points, a, n, votes[a], leaky); });
	for(std::thread& t : threads) t.join();
	info.watertight = !leaky;
	for(size_t i=0; i<N; i++) {
		int yes=0, voters=0;
		for(int a=0; a<3; a++) {
			if(votes[a][i]&(16<<a)) continue;
			voters++;
			yes += votes[a][i]&1;
		}
		mask[i] = 2*yes>voters||((votes[0][i]|votes[1][i]|votes[2][i])&2);
	}
	const size_t sy=nx, sz=(size_t)nx*ny;
	std::vector<size_t> thin;
	for(int z=0; z<nz; z++) for(int y=0; y<ny; y++) for(int x=0; x<nx; x++) {
		const size_t i = x+y*sy+z*sz;
		if(mask[i]||!((votes[0][i]|votes[1][i]|votes[2][i])&128)) continue;
		const bool touches_solid = (x>0&&mask[i-1])||(x<nx-1&&mask[i+1])||(y>0&&mask[i-sy])||(y<ny-1&&mask[i+sy])||(z>0&&mask[i-sz])||(z<nz-1&&mask[i+sz]);
		if(!touches_solid) thin.push_back(i);
	}
	for(size_t i : thin) mask[i] = 1;
	// Air also moves diagonally between cells: close gaps where a thin wall only touches at the edges of its cells.
	const size_t step[3] = { 1, sy, sz };
	for(int z=0; z+1<nz; z++) for(int y=0; y+1<ny; y++) for(int x=0; x+1<nx; x++) {
		const size_t i = x+y*sy+z*sz;
		for(int a=0; a<3; a++) {
			const size_t p=step[a], q=step[(a+1)%3];
			if(mask[i]&&mask[i+p+q]&&!mask[i+p]&&!mask[i+q]) mask[i+p] = 1;
			else if(!mask[i]&&!mask[i+p+q]&&mask[i+p]&&mask[i+q]) mask[i] = 1;
		}
	}
	for(int z=0; z<nz; z++) for(int y=0; y<ny; y++) {
		const uint8_t* row = mask+y*sy+z*sz;
		size_t k = 0;
		for(int x=0; x<nx; x++) k += row[x];
		info.solid_cells += k;
		info.frontal_cells += k>0;
	}
	return info;
}
