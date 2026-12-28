#pragma once
#include <cmath>
#include <string>
#include <vector>

struct Vec3 {
	float x=0, y=0, z=0;
};
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
inline Vec3 operator*(float s, Vec3 a) { return {s*a.x, s*a.y, s*a.z}; }
inline float dot(Vec3 a, Vec3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) { return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x}; }
inline float length(Vec3 a) { return std::sqrt(dot(a, a)); }

struct Mat3 {
	float m[3][3] = {{1,0,0},{0,1,0},{0,0,1}};
	Vec3 operator*(Vec3 v) const {
		return {m[0][0]*v.x+m[0][1]*v.y+m[0][2]*v.z, m[1][0]*v.x+m[1][1]*v.y+m[1][2]*v.z, m[2][0]*v.x+m[2][1]*v.y+m[2][2]*v.z};
	}
	Mat3 operator*(const Mat3& b) const;
	Mat3 back() const { // the opposite rotation
		Mat3 r;
		for(int i=0; i<3; i++) for(int j=0; j<3; j++) r.m[i][j] = m[j][i];
		return r;
	}
};
Mat3 rotation(float roll_deg, float pitch_deg, float yaw_deg); // about x, then y, then z

// Triangle soup, z up, centered on its bounding box, longest side = 1.
struct TriMesh {
	std::string name;
	std::vector<Vec3> v; // 3 entries per triangle
	Vec3 half;           // half extents after normalizing
	float source_size = 0; // longest side in file units
	Vec3 source_center;    // middle in file units
	float unit = 0.001f;   // size of a file unit in meters: a guess (mm) for STL and OBJ, exact for glTF
	size_t triangles() const { return v.size()/3; }
	void normalize(); // center and scale; throws if the mesh is empty or degenerate
	void y_up_to_z_up();
};

TriMesh load_mesh(const std::string& path); // .stl .obj .glb .gltf; throws std::runtime_error with a readable message

// Triangles for drawing: smooth normals except at sharp edges, long triangles split so colors can vary along them.
// 18 floats per triangle: 3 corners, 3 normals. Empty if it would need more than max_triangles.
std::vector<float> make_display_mesh(const TriMesh& mesh, size_t max_triangles);

enum Shape { SHAPE_CAR, SHAPE_SPHERE, SHAPE_CUBE, SHAPE_CYLINDER, SHAPE_WING, SHAPE_CONE, SHAPE_DUCT, SHAPE_COUNT };
extern const char* const shape_names[SHAPE_COUNT];
TriMesh make_shape(Shape shape);
TriMesh make_duct(bool closed); // 428 mm wide duct for three 140 mm fans on its -x side, narrowing to 60 mm; closed: no outlet
