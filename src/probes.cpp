#include "physics.hpp"

#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <cmath>

namespace physics {

namespace {

constexpr float ProbeReach = 2000.0f;
constexpr int SpotAttempts = 16;
constexpr float MinimumUpright = 0.7f;
constexpr float SpotLift = 0.05f;
constexpr float TrajectoryStep = 1.0f / 30.0f;
constexpr float FullTurn = 6.28318531f;

bool firstSurface(Vector3 from, float reach, int world, int interior, bool& behind, float& distance) {
	Vector3 to = from + Vector3(0.0f, 0.0f, reach);
	RustReach map = reachOf(world, CollideMap, interior);
	RustHit hit{};
	if (!a3d_rust_cast_ray(state().engine, glm::value_ptr(from), glm::value_ptr(to), &map, &hit)) {
		return false;
	}
	behind = hit.back;
	distance = hit.fraction * std::abs(reach);
	return true;
}

bool inSolidPart(Vector3 point, int world, int interior) {
	RustReach map = reachOf(world, CollideMap, interior);
	return a3d_rust_in_solid_map(state().engine, glm::value_ptr(point), &map);
}

/**
 * @brief      Whether a sphere resting at a point touches anything.
 */
bool crowded(Vector3 centre, float radius, int world, int interior) {
	RustShape sphere = sphereOf(radius);
	bool touches = touching(sphere, centre, NoTurn, world, CollideAll, interior);
	a3d_rust_forget_shape(state().engine, sphere);
	return touches;
}

cell AMX_NATIVE_CALL A3D_IsPointInsideMap(AMX* amx, const cell* params) {
	float depth = 0.0f;
	if (!insideMap(readVector(params, 1), params[5], optional(params, 6, -1), depth)) {
		return false;
	}
	writeFloat(amx, params[4], depth);
	return true;
}

cell AMX_NATIVE_CALL A3D_FindRandomPoint(AMX* amx, const cell* params) {
	State& s = state();
	Vector3 centre = readVector(params, 1);
	float radius = std::max(readFloat(params, 4), 0.0f);
	float height = readFloat(params, 8);
	float clearance = readFloat(params, 9);
	int world = params[10];
	int interior = optional(params, 11, -1);
	if (height <= 0.0f || clearance < 0.0f) {
		return false;
	}
	std::uniform_real_distribution<float> unit(0.0f, 1.0f);
	for (int attempt = 0; attempt != SpotAttempts; ++attempt) {
		float angle = unit(s.random) * FullTurn;
		float distance = radius * std::sqrt(unit(s.random));
		Vector3 column(centre.x + std::cos(angle) * distance, centre.y + std::sin(angle) * distance, centre.z);
		QueryHit hit;
		if (!castRay(column + Vector3(0.0f, 0.0f, height), column - Vector3(0.0f, 0.0f, height), world, CollideMap | CollideStatic, hit, interior)) {
			continue;
		}
		if (hit.normal.z < MinimumUpright) {
			continue;
		}
		Vector3 ground = hit.point;
		float level;
		if (underWater(ground + Vector3(0.0f, 0.0f, SpotLift), level, world)) {
			continue;
		}
		if (clearance > 0.0f && crowded(hit.point + hit.normal * (clearance + SpotLift), clearance, world, interior)) {
			continue;
		}
		return writeVector(amx, params, 5, ground);
	}
	return false;
}

cell AMX_NATIVE_CALL A3D_PredictTrajectory(AMX* amx, const cell* params) {
	State& s = state();
	Vector3 start = readVector(params, 1);
	Vector3 velocity = readVector(params, 4);
	float radius = readFloat(params, 14);
	float gravity = readFloat(params, 15);
	float duration = readFloat(params, 16);
	int world = params[17];
	uint32_t flags = uint32_t(params[18]);
	int interior = optional(params, 19, -1);
	if (duration <= 0.0f) {
		return false;
	}
	Vector3 from = start;
	for (int step = 0; float(step) * TrajectoryStep < duration; ++step) {
		float time = float(step) * TrajectoryStep;
		float next = std::min(time + TrajectoryStep, duration);
		Vector3 to = start + velocity * next - Vector3(0.0f, 0.0f, 0.5f * gravity * next * next);
		QueryHit hit;
		bool met = radius > 0.0f ? sweepSphere(radius, from, to, world, flags, hit, interior) : castRay(from, to, world, flags, hit, interior);
		if (met) {
			Vector3 point = hit.point;
			float covered = glm::length(to - from);
			float share = covered > 0.0f ? glm::length(point - from) / covered : 0.0f;
			writeVector(amx, params, 7, point);
			writeFloat(amx, params[10], time + share * (next - time));
			writeCell(amx, params[11], cell(hit.type));
			writeCell(amx, params[12], hit.id);
			writeCell(amx, params[13], hit.material);
			return true;
		}
		if (to.z < s.settings.floor) {
			return false;
		}
		from = to;
	}
	return false;
}

const AMX_NATIVE_INFO natives[] = {
	{ "A3D_IsPointInsideMap", A3D_IsPointInsideMap },
	{ "A3D_FindRandomPoint", A3D_FindRandomPoint },
	{ "A3D_PredictTrajectory", A3D_PredictTrajectory },
};

}

bool insideMap(Vector3 point, int world, int interior, float& depth) {
	if (state().engine == nullptr) {
		return false;
	}
	if (inSolidPart(point, world, interior)) {
		depth = 0.0f;
		return true;
	}
	bool behind = false;
	float above = 0.0f;
	if (!firstSurface(point, ProbeReach, world, interior, behind, above) || !behind) {
		return false;
	}
	bool under = false;
	float below = 0.0f;
	if (firstSurface(point, -ProbeReach, world, interior, under, below) && !under) {
		return false;
	}
	depth = above;
	return true;
}

void registerProbeNatives(IPawnScript& script) {
	script.Register(natives, int(sizeof natives / sizeof natives[0]));
}

}
