#pragma once
#include "mesh.hpp"
#include "voxelizer.hpp"
#include <memory>
#include <string>

// An axial fan. Position and direction are relative to the model, so fans move along with it.
struct Fan {
	Vec3 position;            // center, mm from the middle of the model
	float turn=0, tilt=0;     // blowing direction in degrees: turn 0 = +x, 90 = +y; tilt 90 = up
	float spin = 0;           // of the square frame around that direction
	float size = 140;         // outer size of the square frame, mm
	float airflow = 140;      // m^3/h without resistance, as in the data sheet
	float pressure = 20;      // highest static pressure in Pa, as in the data sheet
	float speed = 1;          // 0..1 of full speed
	bool operator==(const Fan& o) const {
		return same_place(o)&&airflow==o.airflow&&pressure==o.pressure&&speed==o.speed;
	}
	bool same_place(const Fan& o) const {
		return position.x==o.position.x&&position.y==o.position.y&&position.z==o.position.z&&turn==o.turn&&tilt==o.tilt&&spin==o.spin&&size==o.size;
	}
	float thickness() const { return size*0.3f<25.0f ? size*0.3f : 25.0f; } // mm
	void axes(Vec3& axis, Vec3& u, Vec3& v) const; // blowing direction and the edges of the frame, relative to the model
	void aim(Vec3 axis); // set the blowing direction
	void align(Vec3 edge); // turn the frame until one of its edges is parallel to this
};
struct FanPose { // in cells
	Vec3 center, axis, u, v; // axis: blowing direction; u, v: along the edges of the frame
	float half=0, depth=0;   // half of the frame size, thickness
};
struct FanResult {
	float airflow = 0;  // m^3/h, really delivered
	float pressure = 0; // Pa, static pressure the fan works against
};

// Everything the user can change. All of it applies to the running simulation.
struct Settings {
	// wind and fluid (SI units)
	bool wind_on = true;           // false: still air, only fans
	float wind = 20.0f;            // m/s
	float density = 1.204f;        // kg/m^3
	float viscosity = 1.82e-5f;    // dynamic viscosity, Pa*s
	float real_size = 4.0f;        // real length of the longest side of the model, m
	bool ground = true;
	// model placement: position in fractions of the tunnel size, 0 = center
	Vec3 position = {-0.18f, 0.0f, 0.0f};
	float yaw=0, pitch=0, roll=0;  // degrees
	float size = 0.3f;             // longest side as a fraction of the tunnel length; above 1 only a part is inside
	// fans
	std::vector<Fan> fans;
	bool fan_frames = true;        // solid frame and hub around the blades
	float swirl = 0.25f;           // sideways push of the blades, as a share of the forward push
	// view
	bool see_through = false;      // glass model
	bool show_model=true, show_arrows=true, show_streamlines=false, show_vortices=false, show_slice=false;
	bool surface_pressure = false;
	bool show_cells = false;       // draw the grid cells the simulation uses instead of the smooth model
	bool slice_pressure = false;   // slice shows pressure instead of speed
	int slice_axis = 1;            // 0 = x, 1 = y, 2 = z
	float slice_pos = 0.0f;        // -0.5..0.5
	int arrows = 1500;
	float arrow_size = 1.0f;
	bool arrows_near_model = true;
	float color_max = 1.5f;        // top of the color scale, in multiples of the wind speed
	float vortex_detail = 0.35f;    // 0..1
};

struct Forces {
	bool valid = false;
	float drag=0, side=0, lift=0;  // N, smoothed
	float cd=0, cl=0;              // coefficients, based on the frontal area
	float frontal_area = 0;        // m^2
};

struct CameraState {
	float rx=0, ry=0, zoom=0; // zoom 0: not set
	Vec3 focus; // both relative to the tunnel length
};

class Sim {
public:
	static constexpr int MAX_FANS = 8;
	static constexpr int WIDTH=1600, HEIGHT=960; // size of the rendered picture

	Sim();
	~Sim();
	bool create(int nx, int ny, int nz, std::string& error); // (re)allocates the grid, takes 1-3 s
	bool ready() const;
	size_t memory_needed_mb(int nx, int ny, int nz) const;
	size_t memory_available_mb() const;
	std::string device_name() const;

	void set_mesh(TriMesh mesh);
	const TriMesh& mesh() const { return mesh_; }
	bool smooth_available() const { return smooth_; } // false if the model is too detailed to draw directly
	void apply(const Settings& s); // pushes changed settings to the GPU
	void restart();                // start again with undisturbed wind
	void step(int steps, bool measure_forces=true);
	const int* render();           // WIDTH*HEIGHT pixels, 0xRRGGBB

	// camera
	void orbit(float dx, float dy);
	void zoom(float amount);
	void pan(float dx, float dy);  // pixels of the picture
	void reset_camera();
	bool project(Vec3 p, float& x, float& y) const; // cells relative to the center -> pixels
	void ray(float x, float y, Vec3& origin, Vec3& direction) const;
	bool hit_model(float x, float y, Vec3& point, Vec3* normal=nullptr) const; // normal: toward the viewer

	// information
	int nx() const { return n_[0]; }
	int ny() const { return n_[1]; }
	int nz() const { return n_[2]; }
	Vec3 model_origin() const { return offset_; } // where the middle of the unrotated model is, in cells
	Vec3 model_center() const { return center_; }
	Vec3 model_half_size() const { return half_; } // of the axis-aligned bounding box, in cells
	const VoxelInfo& voxels() const { return voxels_; }
	const Forces& forces() const { return forces_; }
	CameraState camera_state() const;
	void set_camera_state(const CameraState& c);
	void look_from(Vec3 direction); // turn the camera smoothly until it looks from this side
	void animate_camera(float seconds);
	void camera_axes(Vec3& right, Vec3& down, Vec3& toward) const; // toward: from the model to the camera
	bool fans_settling() const { return steps_since_change_*(double)dt_<1.5*s_.real_size/speed_; } // the air is still speeding up
	const std::vector<FanResult>& fan_results() const { return fan_results_; }
	FanPose fan_pose(const Fan& fan) const;
	float cell_size() const { return dx_; } // m
	float reference_speed() const { return speed_; } // m/s: wind, or the air speed in the fastest fan
	static float fan_area(const Fan& fan); // m^2 swept by the blades
	float reynolds() const { return reynolds_; }
	bool viscosity_limited() const { return viscosity_limited_; } // fluid is too thick for this grid
	double simulated_seconds() const { return time_; }
	float seconds_per_step() const { return dt_; }
	bool take_blowup(); // true once after the simulation became unstable and was restarted
	float last_voxelize_ms() const { return voxelize_ms_; }
	float lattice_wind() const { return u_; }
	double flow_through(int x) const; // for tests: m^3/h in +x direction through the air cells of the model's cross-section at x
	uint8_t flag(int x, int y, int z) const; // for tests
	bool velocity(int x, int y, int z, float out[3]) const; // for tests, slow

private:
	struct Impl;
	std::unique_ptr<Impl> impl_;
	int n_[3] = {0, 0, 0};
	TriMesh mesh_;
	std::vector<float> display_; // see make_display_mesh()
	bool display_dirty_=true, smooth_=false;
	std::vector<Vec3> placed_; // triangles in cell units
	Settings s_;
	bool model_dirty_=true, wind_dirty_=true, restart_tracers_=true, blowup_=false;
	Vec3 offset_, center_, half_;
	VoxelInfo voxels_;
	Forces forces_;
	std::vector<FanResult> fan_results_;
	bool turning_ = false; // camera
	float turn_rx_=0, turn_ry_=0;
	std::vector<float> fan_unit_; // lattice force per cell for a pressure of 1
	std::vector<int> fan_cells_;  // number of cells per fan
	std::vector<uint8_t> fan_ids_;
	float wind_u_=0.1f, speed_=1, fan_ramp_=0; // lattice wind; reference speed in m/s
	void place_fans();
	void run_fans(int steps);
	float u_=0.1f, dx_=1, dt_=1, reynolds_=0, voxelize_ms_=0;
	bool viscosity_limited_ = false;
	double time_ = 0;
	double steps_since_change_ = 0;
	double steps_since_measure_=0, filter_weight_=0;
	float trail_distance_ = 0;
	int trail_slot_ = 1;
	unsigned seed_ = 1;
	void place_model();
	void update_units();
	void measure();
};
