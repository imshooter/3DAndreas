#pragma once

#include <cstdint>

extern "C" {

struct RustEngine;

typedef uint32_t RustShape;
typedef uint64_t RustBody;

struct RustSettings {
	float gravity;
	float contactDistance;
	bool colandreas;
};

struct RustSphereFields {
	float centre[3];
	float radius;
	uint8_t surface;
};

struct RustBoxFields {
	float low[3];
	float high[3];
	uint8_t surface;
};

struct RustModelFields {
	const RustSphereFields* spheres;
	uint32_t sphereCount;
	const RustBoxFields* boxes;
	uint32_t boxCount;
	const float (*vertices)[3];
	uint32_t vertexCount;
	const uint32_t (*triangles)[3];
	const uint8_t* triangleSurfaces;
	uint32_t triangleCount;
};

struct RustMeasures {
	float volume;
	float reach;
};

struct RustTagFields {
	uint8_t kind;
	uint32_t index;
	uint8_t collides;
	int32_t world;
	int32_t interior;
};

struct RustBodyFields {
	RustTagFields tag;
	uint8_t motion;
	uint8_t layer;
	bool sensor;
	float position[3];
	float rotation[4];
	RustShape shape;
	float mass;
	float friction;
	float restitution;
	float linearDamping;
	float angularDamping;
	float gravityScale;
	bool ccd;
	bool canSleep;
	bool rotates;
};

struct RustPose {
	float position[3];
	float rotation[4];
};

struct RustVelocity {
	float linear[3];
	float angular[3];
};

struct RustBounds {
	float low[3];
	float high[3];
};

struct RustWater {
	float level;
	float buoyancy;
	float linearDrag;
	float angularDrag;
};

struct RustSide {
	RustBody body;
	uint8_t kind;
	uint32_t index;
};

struct RustCollision {
	RustSide body;
	RustSide other;
	float point[3];
	float speed;
};

struct RustCrossing {
	RustSide zone;
	RustSide body;
	bool entered;
};

struct RustEvents {
	const RustCollision* collisions;
	uint32_t collisionCount;
	const RustCrossing* crossings;
	uint32_t crossingCount;
	const RustSide* stops;
	uint32_t stopCount;
};

struct RustBodies {
	const RustSide* bodies;
	uint32_t count;
};

struct RustReach {
	uint8_t flags;
	int32_t world;
	int32_t interior;
	RustBody ignore[2];
};

struct RustHit {
	RustSide side;
	float point[3];
	float normal[3];
	uint8_t surface;
	float fraction;
	bool back;
};

RustEngine* a3d_rust_start(const RustSettings* settings);
void a3d_rust_stop(RustEngine* engine);

RustShape a3d_rust_static_model_shape(RustEngine* engine, const RustModelFields* model);
RustShape a3d_rust_dynamic_model_shape(RustEngine* engine, const RustModelFields* model);
RustShape a3d_rust_sphere_shape(RustEngine* engine, float radius, const float* offset, uint8_t surface);
RustShape a3d_rust_box_shape(RustEngine* engine, const float* size, const float* offset, uint8_t surface);
RustShape a3d_rust_cylinder_shape(RustEngine* engine, float halfHeight, float radius, uint8_t axis, const float* offset, uint8_t surface);
RustShape a3d_rust_capsule_shape(RustEngine* engine, float halfHeight, float radius, uint8_t surface);
void a3d_rust_forget_shape(RustEngine* engine, RustShape shape);
RustMeasures a3d_rust_measure_shape(const RustEngine* engine, RustShape shape);

bool a3d_rust_add_piece(RustEngine* engine, uint32_t placement, RustShape shape, const float* position, const float* rotation, int32_t interior);
void a3d_rust_set_piece_enabled(RustEngine* engine, uint32_t placement, bool enabled);
void a3d_rust_hide_piece(RustEngine* engine, uint32_t placement, const int32_t* worlds, uint32_t count);
void a3d_rust_wake_around_piece(RustEngine* engine, uint32_t placement);

RustBody a3d_rust_add_body(RustEngine* engine, const RustBodyFields* fields);
void a3d_rust_remove_body(RustEngine* engine, RustBody body);
void a3d_rust_set_body_tag(RustEngine* engine, RustBody body, const RustTagFields* fields);
bool a3d_rust_body_pose(const RustEngine* engine, RustBody body, RustPose* output);
void a3d_rust_set_body_pose(RustEngine* engine, RustBody body, const float* position, const float* rotation, bool wake);
bool a3d_rust_body_velocity(const RustEngine* engine, RustBody body, RustVelocity* output);
void a3d_rust_set_body_velocity(RustEngine* engine, RustBody body, const float* linear, const float* angular, bool wake);
bool a3d_rust_body_center_of_mass(const RustEngine* engine, RustBody body, float* output);
bool a3d_rust_body_bounds(const RustEngine* engine, RustBody body, RustBounds* output);
void a3d_rust_apply_impulse(RustEngine* engine, RustBody body, const float* impulse);
void a3d_rust_add_force(RustEngine* engine, RustBody body, const float* force);
void a3d_rust_set_body_motion(RustEngine* engine, RustBody body, uint8_t motion);
void a3d_rust_move_kinematic(RustEngine* engine, RustBody body, const float* position, const float* rotation);
void a3d_rust_set_planar(RustEngine* engine, RustBody body, bool planar);
void a3d_rust_set_gravity_scale(RustEngine* engine, RustBody body, float scale);
void a3d_rust_set_damping(RustEngine* engine, RustBody body, float linear, float angular);
void a3d_rust_set_friction(RustEngine* engine, RustBody body, float friction);
void a3d_rust_set_restitution(RustEngine* engine, RustBody body, float restitution);
void a3d_rust_wake_body(RustEngine* engine, RustBody body);
void a3d_rust_sleep_body(RustEngine* engine, RustBody body);
bool a3d_rust_is_awake(const RustEngine* engine, RustBody body);
void a3d_rust_wake_around_body(RustEngine* engine, RustBody body);
float a3d_rust_sweep_body(const RustEngine* engine, RustBody body, const float* motion);
bool a3d_rust_float_body(RustEngine* engine, RustBody body, const RustWater* water, float elapsed);

void a3d_rust_step(RustEngine* engine, float elapsed, RustEvents* output);
void a3d_rust_awake_bodies(RustEngine* engine, RustBodies* output);

bool a3d_rust_cast_ray(const RustEngine* engine, const float* from, const float* to, const RustReach* reach, RustHit* output);
uint32_t a3d_rust_cast_ray_all(const RustEngine* engine, const float* from, const float* to, const RustReach* reach, RustHit* hits, uint32_t size);
bool a3d_rust_sweep_sphere(const RustEngine* engine, float radius, const float* from, const float* to, const RustReach* reach, RustHit* output);
uint32_t a3d_rust_overlap_shape(const RustEngine* engine, RustShape shape, const float* position, const float* rotation, const RustReach* reach, RustSide* found, uint32_t size);
bool a3d_rust_in_solid_map(const RustEngine* engine, const float* point, const RustReach* reach);

}

#ifdef _MSC_VER
static_assert(sizeof(RustSettings) == 12, "the layout matches the Rust core");
static_assert(sizeof(RustSphereFields) == 20, "the layout matches the Rust core");
static_assert(sizeof(RustBoxFields) == 28, "the layout matches the Rust core");
static_assert(sizeof(RustMeasures) == 8, "the layout matches the Rust core");
static_assert(sizeof(RustTagFields) == 20, "the layout matches the Rust core");
static_assert(sizeof(RustBodyFields) == 84, "the layout matches the Rust core");
static_assert(sizeof(RustPose) == 28, "the layout matches the Rust core");
static_assert(sizeof(RustVelocity) == 24, "the layout matches the Rust core");
static_assert(sizeof(RustBounds) == 24, "the layout matches the Rust core");
static_assert(sizeof(RustWater) == 16, "the layout matches the Rust core");
static_assert(sizeof(RustSide) == 16, "the layout matches the Rust core");
static_assert(sizeof(RustCollision) == 48, "the layout matches the Rust core");
static_assert(sizeof(RustCrossing) == 40, "the layout matches the Rust core");
static_assert(sizeof(RustReach) == 32, "the layout matches the Rust core");
static_assert(sizeof(RustHit) == 56, "the layout matches the Rust core");
#endif
