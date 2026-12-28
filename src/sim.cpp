#include "lbm.hpp"
#include "sim.hpp"
#include <chrono>

struct Sim::Impl {
	Device_Info device;
	bool has_device = false;
	LBM* lbm = nullptr;
	LBM_Domain* domain() const { return lbm->lbm_domain[0]; }
	~Impl() { delete lbm; }
};

static Vec3 to_vec3(const float3& v) { return {v.x, v.y, v.z}; }

Sim::Sim() : impl_(new Impl) {
	::camera = Camera(WIDTH, HEIGHT, 60u);
	const vector<Device_Info> devices = get_devices(false);
	if(!devices.empty()) {
		impl_->device = select_device_with_most_flops(devices);
		impl_->has_device = true;
	}
}
Sim::~Sim() = default;
bool Sim::ready() const { return impl_->lbm!=nullptr; }
size_t Sim::memory_available_mb() const { return impl_->has_device ? impl_->device.memory : 0; }
std::string Sim::device_name() const { return impl_->has_device ? impl_->device.name : "none"; }
size_t Sim::memory_needed_mb(int nx, int ny, int nz) const {
	return (size_t)nx*ny*nz*(bytes_per_cell_device()+1u)/1048576u+64u; // +1 for the model mask, +64 MB for picture and arrows
}

bool Sim::create(int nx, int ny, int nz, std::string& error) {
	// FluidX3D exits the whole program on errors, so check everything that can go wrong before calling it.
	if(!impl_->has_device) { error = "No OpenCL device found. Install the OpenCL driver for your graphics card."; return false; }
	if(memory_needed_mb(nx, ny, nz)>memory_available_mb()) { error = "This quality needs more video memory than your graphics card has."; return false; }
	delete impl_->lbm;
	impl_->lbm = nullptr;
	n_[0]=nx; n_[1]=ny; n_[2]=nz;
	display_dirty_ = true;
	impl_->lbm = new LBM(uint3((uint)nx, (uint)ny, (uint)nz), 1u, 1u, 1u, 0.01f);
	reset_camera();
	restart();
	return true;
}

void Sim::restart() {
	model_dirty_ = wind_dirty_ = restart_tracers_ = true;
	time_ = 0;
	forces_ = Forces();
	filter_weight_ = steps_since_change_ = 0;
	if(!ready()) return;
	update_units();
	LBM& lbm = *impl_->lbm;
	const uint Nx=lbm.get_Nx(), Ny=lbm.get_Ny(), Nz=lbm.get_Nz();
	const float wind = wind_u_;
	fan_ramp_ = 0;
	fan_results_.assign(s_.fans.size(), FanResult());
	parallel_for(lbm.get_N(), [&](ulong n) {
		uint x=0u, y=0u, z=0u;
		lbm.coordinates(n, x, y, z);
		lbm.rho[n] = 1.0f;
		lbm.u.x[n] = wind; lbm.u.y[n] = 0.0f; lbm.u.z[n] = 0.0f;
		lbm.flags[n] = x==0u||x==Nx-1u||y==0u||y==Ny-1u||z==0u||z==Nz-1u ? TYPE_E : 0u;
	});
	lbm.reset();
	lbm.run(0u);
}

void Sim::set_mesh(TriMesh mesh) {
	mesh_ = std::move(mesh);
	display_ = make_display_mesh(mesh_, 4000000);
	display_dirty_ = true;
	model_dirty_ = true;
}

void Sim::apply(const Settings& s) {
	const Settings o = s_;
	s_ = s;
	if(s.wind_on!=o.wind_on||s.fans!=o.fans) wind_dirty_ = true;
	bool fans_moved = s.fans.size()!=o.fans.size()||s.fan_frames!=o.fan_frames||s.swirl!=o.swirl||(!s.fans.empty()&&s.real_size!=o.real_size);
	for(size_t i=0; !fans_moved&&i<s.fans.size(); i++) fans_moved = !s.fans[i].same_place(o.fans[i]);
	if(fans_moved) model_dirty_ = true;
	if(s.wind!=o.wind||s.density!=o.density||s.viscosity!=o.viscosity||s.real_size!=o.real_size||s.size!=o.size) wind_dirty_ = true;
	if(s.position.x!=o.position.x||s.position.y!=o.position.y||s.position.z!=o.position.z||s.yaw!=o.yaw||s.pitch!=o.pitch||s.roll!=o.roll||s.size!=o.size||s.ground!=o.ground) model_dirty_ = true;
	if(!ready()) return;
	if(wind_dirty_) update_units();
	if(model_dirty_) place_model();
	if(wind_dirty_||model_dirty_) {
		impl_->domain()->wt_apply(wind_u_, s_.ground);
		steps_since_change_ = 0;
		filter_weight_ = 0;
		forces_.valid = false;
	}
	wind_dirty_ = model_dirty_ = false;
}

// Real speeds are mapped to a lattice speed that rises with the wind, so stronger wind also looks faster. Time step and
// lattice viscosity follow from that, which keeps the Reynolds number right for every combination of settings.
void Sim::update_units() {
	const float L = s_.size*(float)n_[0]; // model length in cells
	speed_ = s_.wind_on ? std::max(s_.wind, 0.01f) : 0.0f;
	u_ = 0.03f+0.08f*std::sqrt(std::min(speed_/60.0f, 1.0f));
	float fan_size = 0.0f;
	for(const Fan& f : s_.fans) {
		const float v = f.speed*f.airflow/3600.0f/fan_area(f);
		if(v>speed_) { speed_ = v; u_ = 0.065f+0.02f*std::min(v/10.0f, 1.0f); fan_size = 0.001f*f.size; } // jets get faster than the fan, so keep a reserve
	}
	speed_ = std::max(speed_, 0.01f);
	const float size = fan_size>0.0f ? fan_size : s_.real_size; // what the Reynolds number refers to
	dx_ = s_.real_size/L;
	dt_ = dx_*u_/speed_;
	wind_u_ = s_.wind_on ? s_.wind*dt_/dx_ : 0.0f;
	reynolds_ = s_.density*speed_*size/s_.viscosity;
	float nu = u_*(size/dx_)/reynolds_;
	viscosity_limited_ = nu>0.5f;
	if(viscosity_limited_) { nu = 0.5f; reynolds_ = u_*(size/dx_)/nu; }
	nu = std::max(nu, 3E-4f); // below this the grid can't resolve the turbulence anyway and only shows checkerboard noise
	if(ready()) impl_->lbm->set_fx(1.0f/(3.0f*nu+0.5f)); // relaxation rate, see kernel.cpp
}

void Sim::place_model() {
	const auto t0 = std::chrono::steady_clock::now();
	const Mat3 R = rotation(s_.roll, s_.pitch, s_.yaw);
	const float L = s_.size*(float)n_[0];
	placed_.resize(mesh_.v.size());
	Vec3 lo={1E9f, 1E9f, 1E9f}, hi={-1E9f, -1E9f, -1E9f};
	for(size_t i=0; i<placed_.size(); i++) {
		const Vec3 p = placed_[i] = L*(R*mesh_.v[i]);
		lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
		hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
	}
	if(placed_.empty()) lo = hi = {0, 0, 0};
	Vec3 offset = {s_.position.x*n_[0], s_.position.y*n_[1], s_.position.z*n_[2]};
	if(s_.ground) offset.z = -0.5f*n_[2]+1.0f-lo.z; // stand on the ground, which is 1 cell thick
	for(Vec3& p : placed_) p = p+offset;
	float* m = impl_->domain()->wt_transform;
	for(int i=0; i<3; i++) for(int j=0; j<3; j++) m[4*i+j] = L*R.m[i][j];
	m[3]=offset.x; m[7]=offset.y; m[11]=offset.z;
	offset_ = offset;
	center_ = offset+0.5f*(lo+hi);
	half_ = 0.5f*(hi-lo);
	voxels_ = voxelize(placed_, n_[0], n_[1], n_[2], impl_->domain()->wt_mask.data());
	place_fans();
	voxelize_ms_ = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now()-t0).count();
}

float Sim::fan_area(const Fan& f) { // blades between hub (30% of the size) and tip (94%)
	const float d = 0.001f*f.size;
	return 0.7853982f*(0.94f*0.94f-0.30f*0.30f)*d*d;
}

void Fan::axes(Vec3& axis, Vec3& u, Vec3& v) const {
	const float a=radians(turn), b=radians(tilt), c=cosf(radians(spin)), s=sinf(radians(spin));
	axis = {cosf(b)*cosf(a), cosf(b)*sinf(a), sinf(b)};
	const Vec3 u0={-sinf(a), cosf(a), 0.0f}, v0=cross(axis, u0);
	u = c*u0+s*v0;
	v = cross(axis, u);
}
void Fan::aim(Vec3 d) {
	d = (1.0f/length(d))*d;
	for(float* x : {&d.x, &d.y, &d.z}) if(std::fabs(*x)<1E-5f) *x = 0.0f;
	const float flat = std::sqrt(d.x*d.x+d.y*d.y);
	tilt = degrees(std::atan2(d.z, flat));
	if(flat>1E-4f) turn = degrees(std::atan2(d.y, d.x)); // straight up or down: keep it
}
void Fan::align(Vec3 edge) {
	Vec3 axis, u, v;
	spin = 0;
	axes(axis, u, v);
	const float a = degrees(std::atan2(dot(edge, v), dot(edge, u)));
	spin = a-90.0f*std::round(a/90.0f); // the frame is square
	if(std::fabs(spin)<0.01f) spin = 0;
}

FanPose Sim::fan_pose(const Fan& f) const {
	const Mat3 R = rotation(s_.roll, s_.pitch, s_.yaw);
	const float mm = 0.001f/dx_;
	Vec3 axis, u, v;
	f.axes(axis, u, v);
	FanPose p;
	p.center = offset_+mm*(R*f.position);
	p.axis = R*axis;
	p.u = R*u;
	p.v = R*v;
	p.half = 0.5f*mm*f.size;
	p.depth = std::max(mm*f.thickness(), 3.0f); // at least 3 cells, thinner ones don't work well
	return p;
}

// Fans go into the mask after the model: 1 = frame and hub, 2 = blades. The model wins where both overlap.
void Sim::place_fans() {
	LBM_Domain* d = impl_->domain();
	const size_t count = std::min(s_.fans.size(), (size_t)MAX_FANS);
	vector<uint> cells;
	vector<Vec3> force;
	fan_ids_.clear();
	fan_cells_.assign(count, 0);
	fan_unit_.assign(count, 0.0f);
	fan_results_.resize(count);
	uchar* mask = d->wt_mask.data();
	for(size_t i=0; i<count; i++) {
		const FanPose p = fan_pose(s_.fans[i]);
		const float info[8] = { p.center.x, p.center.y, p.center.z, p.axis.x, p.axis.y, p.axis.z, 2.0f*p.half, p.depth };
		for(int k=0; k<8; k++) d->wt_fans[8*i+k] = info[k];
		const float reach = 1.5f*p.half+p.depth+2.0f;
		int lo[3], hi[3];
		const float c[3] = { p.center.x, p.center.y, p.center.z };
		for(int k=0; k<3; k++) {
			lo[k] = std::max((int)std::floor(c[k]-reach+0.5f*n_[k]), 1);
			hi[k] = std::min((int)std::ceil(c[k]+reach+0.5f*n_[k]), n_[k]-2);
		}
		for(int z=lo[2]; z<=hi[2]; z++) for(int y=lo[1]; y<=hi[1]; y++) for(int x=lo[0]; x<=hi[0]; x++) {
			const Vec3 r = Vec3{x+0.5f-0.5f*n_[0], y+0.5f-0.5f*n_[1], z+0.5f-0.5f*n_[2]}-p.center;
			const float a=dot(r, p.axis), b=dot(r, p.u), e=dot(r, p.v), radius=std::sqrt(b*b+e*e);
			if(std::fabs(a)>0.5f*p.depth||std::max(std::fabs(b), std::fabs(e))>p.half+0.3f) continue;
			const size_t n = (size_t)x+((size_t)y+(size_t)z*n_[1])*n_[0];
			if(mask[n]!=0) continue;
			if(radius>0.94f*p.half||radius<0.30f*p.half) {
				if(s_.fan_frames) mask[n] = 1;
				continue;
			}
			mask[n] = 2;
			const Vec3 around = (1.0f/radius)*(e*p.u-b*p.v);
			cells.push_back((uint)n);
			force.push_back(p.axis+(s_.swirl*radius/p.half)*around);
			fan_ids_.push_back((uint8_t)i);
			fan_cells_[i]++;
		}
		if(fan_cells_[i]>0) fan_unit_[i] = fan_area(s_.fans[i])/(dx_*dx_)/(float)fan_cells_[i]; // pressure x area, spread over the cells
	}
	vector<float> blocks(3*cells.size());
	for(size_t i=0; i<cells.size(); i++) { blocks[i]=force[i].x; blocks[cells.size()+i]=force[i].y; blocks[2*cells.size()+i]=force[i].z; }
	d->wt_fan_count = (uint)count;
	d->wt_set_fans(cells, blocks, fan_ids_);
	d->wt_fan_share = count==0||cells.empty() ? 0.0f : s_.wind_on ? 0.5f : 1.0f;
}

// Data sheet curve: static pressure falls in a straight line from its maximum at zero airflow to zero at full airflow.
// On top comes the pressure that accelerates the air through the fan.
void Sim::run_fans(int steps) {
	LBM_Domain* d = impl_->domain();
	if(fan_ids_.empty()) return;
	d->wt_run_fans();
	vector<double> sum(fan_cells_.size(), 0.0);
	for(size_t i=0; i<fan_ids_.size(); i++) sum[fan_ids_[i]] += d->wt_fan_speed[i];
	fan_ramp_ = std::min(fan_ramp_+(float)steps/300.0f, 1.0f); // spin up slowly, a sudden start is a shock wave
	const float blend = 1.0f-std::exp(-(float)steps/60.0f);
	for(size_t i=0; i<fan_cells_.size(); i++) {
		const Fan& f = s_.fans[i];
		FanResult& r = fan_results_[i];
		if(fan_cells_[i]==0) { r = FanResult(); continue; }
		const float area = fan_area(f);
		const float speed = (float)(sum[i]/fan_cells_[i])*dx_/dt_;
		if(!std::isfinite(speed)) continue; // measure() handles this
		r.airflow += blend*(speed*area*3600.0f-r.airflow);
		const float full = f.speed*f.airflow, max_pressure = f.pressure*f.speed*f.speed;
		const float v = r.airflow/3600.0f/area;
		r.pressure = full>0.0f ? std::clamp(max_pressure*(1.0f-r.airflow/full), -max_pressure, max_pressure) : 0.0f;
		const float total = fan_ramp_*std::max(r.pressure+(v>0.0f ? 0.5f*s_.density*v*v : 0.0f), 0.0f);
		const float lattice = total/s_.density*(dt_/dx_)*(dt_/dx_);
		d->wt_fan_strength[i] = std::min(lattice, 0.05f)*fan_unit_[i];
	}
}

void Sim::step(int steps, bool measure_forces) {
	if(!ready()||steps<=0) return;
	if(model_dirty_||wind_dirty_) apply(s_);
	LBM& lbm = *impl_->lbm;
	LBM_Domain* d = impl_->domain();
	// arrows near the model start in a window around its silhouette
	const bool near = s_.arrows_near_model&&!placed_.empty();
	float cy=0.0f, cz=0.0f, ry=0.5f*n_[1], rz=0.5f*n_[2];
	auto window = [](float& c, float& r, float middle, float half) { // cut off what is outside of the tunnel
		const float lo=std::max(middle-half, -r), hi=std::min(middle+half, r);
		if(hi-lo>4.0f) { c = 0.5f*(lo+hi); r = 0.5f*(hi-lo); }
	};
	if(near) {
		window(cy, ry, center_.y, 1.35f*half_.y+4.0f);
		window(cz, rz, center_.z, 1.35f*half_.z+4.0f);
	}
	if(restart_tracers_) {
		lbm.update_fields();
		d->wt_advect(0.0f, -1, seed_++, cy, cz, ry, rz, true, u_);
		restart_tracers_ = false;
	}
	for(int done=0; done<steps;) {
		const int k = std::min(steps-done, std::max(1, (int)(0.8f/u_))); // move arrows less than one cell at a time
		lbm.run((ulong)k);
		done += k;
		lbm.update_fields();
		if(!s_.wind_on) d->wt_open();
		run_fans(k);
		trail_distance_ += k*u_;
		int slot = -1;
		if(trail_distance_>=1.6f) { // add a point to the trails
			trail_distance_ = 0.0f;
			trail_slot_ = trail_slot_%((int)LBM_Domain::wt_history-1)+1;
			slot = trail_slot_;
		}
		d->wt_advect((float)k, slot, seed_++, cy, cz, ry, rz, false, u_);
	}
	d->finish_queue();
	time_ += (double)steps*dt_;
	steps_since_change_ += steps;
	steps_since_measure_ += steps;
	if(measure_forces) measure();
}

void Sim::measure() {
	const float3 F = impl_->lbm->object_force(TYPE_S|TYPE_X);
	if(!std::isfinite(F.x)||!std::isfinite(F.y)||!std::isfinite(F.z)) {
		blowup_ = true;
		restart();
		return;
	}
	if(voxels_.frontal_cells==0) { forces_ = Forces(); return; }
	// The first moments after a change are a pressure shock, not aerodynamics: ignore them, then average.
	const double settle = std::min(s_.size, 1.0f)*n_[0]/u_; // time in which the wind moves one model length
	if(steps_since_change_<settle) { filter_weight_ = steps_since_measure_ = 0; return; }
	const float unit = s_.density*dx_*dx_*dx_*dx_/(dt_*dt_); // lattice force -> N
	const double delta = steps_since_measure_;
	steps_since_measure_ = 0;
	filter_weight_ = std::min(6.0*settle, filter_weight_+delta); // running average, then sliding over 6 model lengths
	const float a = (float)std::min(1.0, delta/filter_weight_);
	auto mix = [&](float& value, float sample) { value += a*(sample-value); };
	mix(forces_.drag, F.x*unit);
	mix(forces_.side, F.y*unit);
	mix(forces_.lift, F.z*unit);
	forces_.valid = true;
	forces_.frontal_area = (float)voxels_.frontal_cells*dx_*dx_;
	const float q = 0.5f*s_.density*s_.wind*s_.wind*forces_.frontal_area;
	forces_.cd = s_.wind_on ? forces_.drag/q : 0.0f;
	forces_.cl = s_.wind_on ? forces_.lift/q : 0.0f;
}

bool Sim::take_blowup() {
	const bool b = blowup_;
	blowup_ = false;
	return b;
}

const int* Sim::render() {
	if(!ready()) return nullptr;
	LBM& lbm = *impl_->lbm;
	float dynamic_pressure = 0.5f*u_*u_; // lattice units, density 1
	for(const Fan& f : s_.fans) dynamic_pressure = std::max(dynamic_pressure, 0.5f*f.pressure*f.speed*f.speed/s_.density*(dt_/dx_)*(dt_/dx_));
	::camera.wt_scale[0] = 1.0f/(u_*s_.color_max);
	::camera.wt_scale[1] = 0.5f/(3.0f*dynamic_pressure); // pressure = density/3
	const float L = s_.size*(float)n_[0];
	::camera.wt_scale[2] = sq(u_/L)*std::pow(10.0f, 2.2f-2.0f*s_.vortex_detail);
	::camera.wt_scale[3] = s_.surface_pressure ? 0.8f/dynamic_pressure : 0.0f;
	::camera.wt_scale[4] = s_.arrow_size*(float)n_[0]/256.0f;
	LBM_Domain* d = impl_->domain();
	if(display_dirty_) {
		smooth_ = d->wt_set_mesh(display_.data(), display_.size()/18);
		display_dirty_ = false;
	}
	d->wt_smooth = smooth_&&!s_.show_cells;
	d->wt_ghost = s_.see_through;
	if(s_.surface_pressure) {
		if(d->wt_smooth) lbm.update_fields();
		else lbm.update_force_field();
	}
	int modes = 0;
	if(s_.show_model) modes |= VIS_FLAG_SURFACE;
	if(s_.show_arrows) modes |= VIS_PARTICLES;
	if(s_.show_streamlines) modes |= VIS_STREAMLINES;
	if(s_.show_vortices) modes |= VIS_Q_CRITERION;
	if(s_.show_slice) modes |= VIS_FIELD;
	auto& g = lbm.graphics;
	g.visualization_modes = modes;
	g.field_mode = s_.slice_pressure&&s_.show_slice ? 1 : 0;
	g.slice_mode = s_.show_slice||s_.show_streamlines ? s_.slice_axis+1 : 0;
	int* const slice[3] = { &g.slice_x, &g.slice_y, &g.slice_z };
	for(int i=0; i<3; i++) *slice[i] = std::clamp((int)((0.5f+s_.slice_pos)*n_[i]), 1, n_[i]-2);
	impl_->domain()->wt_active = (uint)std::clamp(s_.arrows, 0, (int)LBM_Domain::wt_tracers_N);
	return g.draw_frame();
}

void Sim::reset_camera() {
	turning_ = false;
	::camera.free = false;
	::camera.fov = 45.0f;
	::camera.rx = radians(-28.0);
	::camera.ry = radians(158.0);
	::camera.set_zoom(0.30f*(float)n_[0]);
	::camera.wt_focus = placed_.empty()||voxels_.clipped ? float3(0.0f) : float3(center_.x+0.10f*n_[0], center_.y, center_.z+0.04f*n_[0]);
	::camera.update_matrix();
}
CameraState Sim::camera_state() const {
	const Camera& c = ::camera;
	const float k = 1.0f/(float)n_[0];
	return { (float)c.rx, (float)c.ry, c.zoom*(float)n_[0], k*to_vec3(c.wt_focus) };
}
void Sim::set_camera_state(const CameraState& s) {
	if(s.zoom<=0.0f||!ready()) return;
	turning_ = false;
	::camera.rx = s.rx;
	::camera.ry = std::clamp((double)s.ry, 0.5*pi, 1.5*pi);
	::camera.zoom = s.zoom/(float)n_[0];
	const Vec3 f = (float)n_[0]*s.focus;
	::camera.wt_focus = float3(f.x, f.y, f.z);
	zoom(0.0f); // limits and matrix
}
void Sim::look_from(Vec3 d) {
	d = (1.0f/length(d))*d;
	const bool vertical = std::fabs(d.z)>0.999f; // then +x is on the right
	turn_rx_ = vertical ? 0.0f : std::atan2(d.x, -d.y);
	turn_ry_ = (float)pi-std::asin(std::clamp(d.z, -1.0f, 1.0f));
	turning_ = true;
}
void Sim::animate_camera(float seconds) {
	if(!turning_) return;
	const double k = 1.0-std::exp(-12.0*std::min(seconds, 0.1f));
	const double dx=std::remainder(turn_rx_-::camera.rx, 2.0*pi), dy=turn_ry_-::camera.ry; // the short way around
	if(std::fabs(dx)+std::fabs(dy)<0.002) {
		::camera.rx = turn_rx_;
		::camera.ry = turn_ry_;
		turning_ = false;
	} else {
		::camera.rx += k*dx;
		::camera.ry += k*dy;
	}
	::camera.update_matrix();
}
void Sim::camera_axes(Vec3& right, Vec3& down, Vec3& toward) const {
	const Camera& c = ::camera;
	right = {c.R.xx, c.R.xy, c.R.xz};
	down = {c.R.yx, c.R.yy, c.R.yz};
	toward = {c.R.zx, c.R.zy, c.R.zz};
}
void Sim::orbit(float dx, float dy) {
	turning_ = false;
	::camera.rx = std::fmod(::camera.rx-radians(0.3*dx), 2.0*pi);
	::camera.ry = std::clamp(::camera.ry-radians(0.3*dy), 0.5*pi, 1.5*pi);
	::camera.update_matrix();
}
void Sim::pan(float dx, float dy) {
	Camera& c = ::camera;
	const float3 X=float3(c.R.xx, c.R.xy, c.R.xz), Y=float3(c.R.yx, c.R.yy, c.R.yz);
	c.wt_focus = c.wt_focus-(dx/c.zoom)*X-(dy/c.zoom)*Y;
	const float l = (float)n_[0];
	c.wt_focus = float3(std::clamp(c.wt_focus.x, -l, l), std::clamp(c.wt_focus.y, -l, l), std::clamp(c.wt_focus.z, -l, l));
}
void Sim::zoom(float amount) {
	const float fit = 0.5f*(float)HEIGHT/(float)n_[0];
	::camera.zoom = std::clamp(::camera.zoom*std::exp(0.12f*amount), 0.6f*fit, 30.0f*fit);
	::camera.update_matrix();
}
bool Sim::project(Vec3 p, float& x, float& y) const { // same as convert() in kernel.cpp
	p = p-to_vec3(::camera.wt_focus);
	const Camera& c = ::camera;
	const float z = c.R.zx*p.x+c.R.zy*p.y+c.R.zz*p.z;
	const float s = c.zoom*c.dis/(c.dis-z*c.zoom);
	if(s<=0.0f) return false;
	x = (c.R.xx*p.x+c.R.xy*p.y+c.R.xz*p.z)*s+0.5f*WIDTH;
	y = (c.R.yx*p.x+c.R.yy*p.y+c.R.yz*p.z)*s+0.5f*HEIGHT;
	return true;
}
void Sim::ray(float x, float y, Vec3& origin, Vec3& direction) const {
	const Camera& c = ::camera;
	const Vec3 X={c.R.xx, c.R.xy, c.R.xz}, Y={c.R.yx, c.R.yy, c.R.yz}, Z={c.R.zx, c.R.zy, c.R.zz};
	origin = (c.dis/c.zoom)*Z;
	direction = ((x-0.5f*WIDTH)/c.zoom)*X+((y-0.5f*HEIGHT)/c.zoom)*Y-origin;
	direction = (1.0f/length(direction))*direction;
	origin = origin+to_vec3(c.wt_focus);
}
bool Sim::hit_model(float x, float y, Vec3& point, Vec3* normal) const {
	Vec3 o, d;
	ray(x, y, o, d);
	float best = 1E30f;
	size_t hit = 0;
	for(size_t i=0; i+2<placed_.size(); i+=3) { // Moeller-Trumbore
		const Vec3 a=placed_[i], e1=placed_[i+1]-a, e2=placed_[i+2]-a, h=cross(d, e2);
		const float g = dot(e1, h);
		if(g==0.0f) continue;
		const Vec3 w=o-a, q=cross(w, e1);
		const float s=dot(w, h)/g, t=dot(d, q)/g, r=dot(e2, q)/g;
		if(!(s>=0.0f&&t>=0.0f&&s+t<=1.0f&&r>0.0f&&r<best)) continue;
		const Vec3 p = o+r*d;
		if(std::fabs(p.x)<=0.5f*n_[0]&&std::fabs(p.y)<=0.5f*n_[1]&&std::fabs(p.z)<=0.5f*n_[2]) { best = r; hit = i; } // only what is inside of the tunnel
	}
	if(best>=1E30f) return false;
	point = o+best*d;
	if(normal) {
		const Vec3 n = cross(placed_[hit+1]-placed_[hit], placed_[hit+2]-placed_[hit]);
		*normal = ((dot(n, d)>0 ? -1.0f : 1.0f)/length(n))*n;
	}
	return true;
}

uint8_t Sim::flag(int x, int y, int z) const {
	LBM_Domain* d = impl_->domain();
	d->flags.read_from_device();
	return d->flags[(ulong)x+((ulong)y+(ulong)z*n_[1])*n_[0]];
}
double Sim::flow_through(int x) const {
	LBM& lbm = *impl_->lbm;
	lbm.update_fields();
	lbm.u.read_from_device();
	double sum = 0;
	for(int z=1; z<n_[2]-1; z++) for(int y=1; y<n_[1]-1; y++) {
		const Vec3 r = Vec3{0, y+0.5f-0.5f*n_[1], z+0.5f-0.5f*n_[2]}-center_;
		if(std::fabs(r.y)>half_.y||std::fabs(r.z)>half_.z) continue;
		const ulong n = (ulong)x+((ulong)y+(ulong)z*n_[1])*n_[0];
		if((flag(x, y, z)&0x03)!=0x01) sum += lbm.u.x[n];
	}
	return sum*dx_/dt_*dx_*dx_*3600.0;
}

bool Sim::velocity(int x, int y, int z, float out[3]) const {
	LBM_Domain* d = impl_->domain();
	impl_->lbm->update_fields();
	d->u.read_from_device();
	const ulong n = (ulong)x+((ulong)y+(ulong)z*n_[1])*n_[0];
	out[0]=d->u.x[n]; out[1]=d->u.y[n]; out[2]=d->u.z[n];
	return std::isfinite(out[0]+out[1]+out[2]);
}
