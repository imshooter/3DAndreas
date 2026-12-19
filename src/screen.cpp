#include "physics.hpp"

#include <cmath>

namespace physics {

namespace {

constexpr float ScreenWidth = 640.0f;
constexpr float ScreenHeight = 448.0f;
constexpr float NearPlane = 0.1f;
constexpr float DefaultFieldOfView = 70.0f;
constexpr float DefaultAspectRatio = 4.0f / 3.0f;
constexpr float DegreesToRadians = 3.14159265f / 180.0f;

struct View {
	Vector3 position;
	Vector3 front;
	Vector3 right;
	Vector3 up;
	float wide = 1.0f;
	float tall = 1.0f;
	int world = 0;
	int interior = 0;
};

/**
 * The view of the player a native names first, and the player.
 */
bool viewer(const cell* params, View& view, host::PlayerView& player) {
	host::AimView aim;
	if (!host::player(params[1], player) || !host::aim(params[1], aim)) {
		return false;
	}
	float length = glm::length(aim.front);
	if (length <= 0.0f) {
		return false;
	}
	view.position = aim.position;
	view.front = aim.front / length;
	Vector3 right = glm::cross(view.front, Vector3(0.0f, 0.0f, 1.0f));
	float side = glm::length(right);
	view.right = side > 0.0001f ? right / side : Vector3(1.0f, 0.0f, 0.0f);
	view.up = glm::cross(view.right, view.front);
	float fieldOfView = aim.zoom > 1.0f ? aim.zoom : DefaultFieldOfView;
	float aspectRatio = aim.aspect > 0.5f ? aim.aspect : DefaultAspectRatio;
	view.wide = std::tan(fieldOfView * 0.5f * DegreesToRadians);
	view.tall = view.wide / aspectRatio;
	view.world = player.world;
	view.interior = player.interior;
	return true;
}

bool project(const View& view, Vector3 point, float& x, float& y) {
	Vector3 offset = point - view.position;
	float depth = glm::dot(offset, view.front);
	if (depth < NearPlane) {
		return false;
	}
	x = ScreenWidth * 0.5f * (1.0f + glm::dot(offset, view.right) / depth / view.wide);
	y = ScreenHeight * 0.5f * (1.0f - glm::dot(offset, view.up) / depth / view.tall);
	return true;
}

bool onScreen(const View& view, Vector3 point, bool sight) {
	float x;
	float y;
	if (!project(view, point, x, y) || x < 0.0f || x > ScreenWidth || y < 0.0f || y > ScreenHeight) {
		return false;
	}
	return !sight || !blocked(view.position, point, view.world, CollideMap | CollideStatic, view.interior);
}

Vector3 throughScreen(const View& view, float x, float y) {
	float across = (x / (ScreenWidth * 0.5f) - 1.0f) * view.wide;
	float upward = (1.0f - y / (ScreenHeight * 0.5f)) * view.tall;
	return glm::normalize(view.front + view.right * across + view.up * upward);
}

cell AMX_NATIVE_CALL A3D_WorldToScreen(AMX* amx, const cell* params) {
	View view;
	host::PlayerView player;
	float x;
	float y;
	if (!viewer(params, view, player) || !project(view, readVector(params, 2), x, y)) {
		return false;
	}
	writeFloat(amx, params[5], x);
	return writeFloat(amx, params[6], y);
}

cell AMX_NATIVE_CALL A3D_ScreenToWorld(AMX* amx, const cell* params) {
	View view;
	host::PlayerView player;
	if (!viewer(params, view, player)) {
		return false;
	}
	return writeVector(amx, params, 4, throughScreen(view, readFloat(params, 2), readFloat(params, 3)));
}

cell AMX_NATIVE_CALL A3D_GetScreenTarget(AMX* amx, const cell* params) {
	View view;
	host::PlayerView player;
	if (!viewer(params, view, player)) {
		return false;
	}
	JPH::BodyID own;
	JPH::BodyID ride;
	ownBodies(player, own, ride);
	Vector3 end = view.position + throughScreen(view, readFloat(params, 2), readFloat(params, 3)) * readFloat(params, 10);
	QueryHit hit;
	if (!castRay(view.position, end, view.world, uint32_t(params[11]), false, hit, view.interior, 0, own, ride)) {
		return false;
	}
	writeVector(amx, params, 4, toPoint(hit.point));
	writeCell(amx, params[7], cell(hit.type));
	writeCell(amx, params[8], hit.id);
	writeCell(amx, params[9], hit.material);
	return true;
}

cell AMX_NATIVE_CALL A3D_IsPointOnScreen(AMX* amx, const cell* params) {
	View view;
	host::PlayerView player;
	return viewer(params, view, player) && onScreen(view, readVector(params, 2), params[5] != 0);
}

cell AMX_NATIVE_CALL A3D_GetPlayersOnScreen(AMX* amx, const cell* params) {
	View view;
	host::PlayerView player;
	if (!viewer(params, view, player)) {
		return 0;
	}
	bool sight = params[4] != 0;
	float range = readFloat(params, 5);
	std::vector<std::pair<float, int>> found;
	for (const host::PlayerView& other : host::players()) {
		if (other.id == player.id || !present(other) || other.world != view.world || other.interior != view.interior) {
			continue;
		}
		Vector3 target = other.position + Vector3(0.0f, 0.0f, ChestHeight);
		float distance = glm::distance(target, view.position);
		if (distance <= range && onScreen(view, target, sight)) {
			found.emplace_back(distance, other.id);
		}
	}
	return writeNearest(amx, found, params[2], params[3]);
}

cell AMX_NATIVE_CALL A3D_GetVehiclesOnScreen(AMX* amx, const cell* params) {
	View view;
	host::PlayerView player;
	if (!viewer(params, view, player) || !host::hasVehicles()) {
		return 0;
	}
	int ride = host::playerVehicle(player.id);
	bool sight = params[4] != 0;
	float range = readFloat(params, 5);
	std::vector<int> candidates;
	std::vector<std::pair<float, int>> found;
	vehiclesAround(view.position, range, candidates);
	for (int vehicleid : candidates) {
		host::VehicleView vehicle;
		if (vehicleid == ride || !host::vehicle(vehicleid, vehicle) || vehicle.world != view.world || vehicle.interior != view.interior) {
			continue;
		}
		Vector3 target = vehicle.position;
		float distance = glm::distance(target, view.position);
		if (distance <= range && onScreen(view, target, sight)) {
			found.emplace_back(distance, vehicle.id);
		}
	}
	return writeNearest(amx, found, params[2], params[3]);
}

cell AMX_NATIVE_CALL A3D_GetActorsOnScreen(AMX* amx, const cell* params) {
	View view;
	host::PlayerView player;
	if (!viewer(params, view, player) || !host::hasActors()) {
		return 0;
	}
	bool sight = params[4] != 0;
	float range = readFloat(params, 5);
	std::vector<int> candidates;
	std::vector<std::pair<float, int>> found;
	actorsAround(view.position, range + ChestHeight, candidates);
	for (int actorid : candidates) {
		host::ActorView actor;
		if (!host::actor(actorid, actor) || actor.world != view.world) {
			continue;
		}
		Vector3 target = actor.position + Vector3(0.0f, 0.0f, ChestHeight);
		float distance = glm::distance(target, view.position);
		if (distance <= range && onScreen(view, target, sight)) {
			found.emplace_back(distance, actor.id);
		}
	}
	return writeNearest(amx, found, params[2], params[3]);
}

const AMX_NATIVE_INFO natives[] = {
	{ "A3D_WorldToScreen", A3D_WorldToScreen },
	{ "A3D_ScreenToWorld", A3D_ScreenToWorld },
	{ "A3D_GetScreenTarget", A3D_GetScreenTarget },
	{ "A3D_IsPointOnScreen", A3D_IsPointOnScreen },
	{ "A3D_GetPlayersOnScreen", A3D_GetPlayersOnScreen },
	{ "A3D_GetVehiclesOnScreen", A3D_GetVehiclesOnScreen },
	{ "A3D_GetActorsOnScreen", A3D_GetActorsOnScreen },
};

}

void registerScreenNatives(AMX* amx) {
	amxapi::registerNatives(amx, natives, int(sizeof natives / sizeof natives[0]));
}

}
