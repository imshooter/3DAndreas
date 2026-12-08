#include "physics.hpp"

#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace physics {

namespace {

constexpr float DegreesToRadians = 3.14159265f / 180.0f;

/**
 * @brief      Room for the bodies an overlap finds on its first try; more are asked for again.
 */
constexpr uint32_t OverlapRoom = 64;

cell floatCell(float value) {
	return amx_ftoc(value);
}

void describe(const RustSide& side, QueryHit& hit) {
	hit.type = hitOf(Kind(side.kind));
	hit.id = numberOf(side);
}

void describe(const RustHit& found, QueryHit& hit) {
	describe(found.side, hit);
	hit.point = Vector3(found.point[0], found.point[1], found.point[2]);
	hit.normal = Vector3(found.normal[0], found.normal[1], found.normal[2]);
	hit.material = found.surface;
}

/**
 * @brief      A hit on the surface of the water, a share of the way along a segment.
 */
void waterHit(Vector3 from, Vector3 direction, float share, QueryHit& hit) {
	hit.point = from + direction * share;
	hit.normal = direction.z > 0.0f ? Vector3(0.0f, 0.0f, -1.0f) : Vector3(0.0f, 0.0f, 1.0f);
	hit.type = Hit::Water;
	hit.id = 0;
	hit.material = 0;
}

std::vector<RustSide> overlapping(RustShape shape, Vector3 position, const glm::quat& rotation, int world, uint32_t flags, int interior) {
	State& s = state();
	RustReach reach = reachOf(world, flags, interior);
	std::array<float, 4> turn = quaternionOf(rotation);
	std::vector<RustSide> found(OverlapRoom);
	uint32_t count = a3d_rust_overlap_shape(s.engine, shape, glm::value_ptr(position), turn.data(), &reach, found.data(), OverlapRoom);
	if (count > OverlapRoom) {
		found.resize(count);
		count = a3d_rust_overlap_shape(s.engine, shape, glm::value_ptr(position), turn.data(), &reach, found.data(), count);
	}
	found.resize(std::min<size_t>(count, found.size()));
	return found;
}

/**
 * @brief      What a shape made for one query overlaps; the shape goes once it is asked.
 */
std::vector<RustSide> overlappingOwn(RustShape shape, Vector3 position, const glm::quat& rotation, int world, uint32_t flags, int interior) {
	std::vector<RustSide> found = overlapping(shape, position, rotation, world, flags, interior);
	a3d_rust_forget_shape(state().engine, shape);
	return found;
}

cell writeOverlaps(AMX* amx, const std::vector<RustSide>& found, cell typesAddress, cell idsAddress, cell size) {
	cell* types = addressOf(amx, typesAddress);
	cell* ids = addressOf(amx, idsAddress);
	if (types == nullptr || ids == nullptr) {
		return 0;
	}
	cell count = std::min(cell(found.size()), std::max(size, cell(0)));
	for (cell index = 0; index != count; ++index) {
		QueryHit hit;
		describe(found[index], hit);
		types[index] = cell(hit.type);
		ids[index] = hit.id;
	}
	return count;
}

bool inPlace(int entityWorld, int entityInterior, int world, int interior) {
	if (world >= 0 && entityWorld != world) {
		return false;
	}
	return interior < 0 || entityInterior == interior;
}

bool inCone(Vector3 apex, Vector3 direction, float cosine, float range, Vector3 target, float& distance) {
	Vector3 offset = target - apex;
	distance = glm::length(offset);
	if (distance > range) {
		return false;
	}
	return distance <= 0.0f || glm::dot(offset / distance, direction) >= cosine;
}

}

bool castRay(Vector3 from, Vector3 to, int world, uint32_t flags, QueryHit& hit, int interior, RustBody first, RustBody second) {
	State& s = state();
	Vector3 direction = to - from;
	if (nearZero(direction)) {
		return false;
	}
	RustReach reach = reachOf(world, flags, interior, first, second);
	RustHit found{};
	bool met = a3d_rust_cast_ray(s.engine, glm::value_ptr(from), glm::value_ptr(to), &reach, &found);
	float water;
	if ((flags & CollideWater) != 0 && waterAlong(from, to, water) && (!met || water < found.fraction)) {
		waterHit(from, direction, water, hit);
		return true;
	}
	if (!met) {
		return false;
	}
	describe(found, hit);
	return true;
}

bool blocked(Vector3 from, Vector3 to, int world, uint32_t flags, int interior) {
	if (nearZero(to - from)) {
		return false;
	}
	float water;
	if ((flags & CollideWater) != 0 && waterAlong(from, to, water)) {
		return true;
	}
	RustReach reach = reachOf(world, flags, interior);
	RustHit found{};
	return a3d_rust_cast_ray(state().engine, glm::value_ptr(from), glm::value_ptr(to), &reach, &found);
}

bool sweepSphere(float radius, Vector3 from, Vector3 to, int world, uint32_t flags, QueryHit& hit, int interior) {
	State& s = state();
	Vector3 direction = to - from;
	if (radius <= 0.0f || nearZero(direction)) {
		return false;
	}
	RustReach reach = reachOf(world, flags, interior);
	RustHit found{};
	bool met = a3d_rust_sweep_sphere(s.engine, radius, glm::value_ptr(from), glm::value_ptr(to), &reach, &found);
	float water;
	if ((flags & CollideWater) != 0 && waterAlong(from, to, water, radius) && (!met || water < found.fraction)) {
		waterHit(from, direction, water, hit);
		return true;
	}
	if (!met) {
		return false;
	}
	describe(found, hit);
	hit.point = from + direction * found.fraction;
	return true;
}

bool touching(RustShape shape, Vector3 position, const glm::quat& rotation, int world, uint32_t flags, int interior) {
	RustReach reach = reachOf(world, flags, interior);
	std::array<float, 4> turn = quaternionOf(rotation);
	return a3d_rust_overlap_shape(state().engine, shape, glm::value_ptr(position), turn.data(), &reach, nullptr, 0) > 0;
}

cell writeNearest(AMX* amx, std::vector<std::pair<float, int>>& found, cell address, cell size) {
	cell* target = addressOf(amx, address);
	if (target == nullptr) {
		return 0;
	}
	std::sort(found.begin(), found.end());
	cell count = std::min(cell(found.size()), std::max(size, cell(0)));
	for (cell index = 0; index != count; ++index) {
		target[index] = found[index].second;
	}
	return count;
}

bool present(IPlayer& player) {
	PlayerState state = player.getState();
	return state != PlayerState_None && state != PlayerState_Wasted && state != PlayerState_Spectating;
}

bool mapBetween(Vector3 from, Vector3 to, int world) {
	return blocked(from, to, world, CollideMap);
}

void ownBodies(IPlayer& player, RustBody& own, RustBody& ride) {
	State& s = state();
	int playerid = player.getID();
	own = playerid < int(s.playerBodies.size()) ? s.playerBodies[playerid] : NoBody;
	ride = NoBody;
	IPlayerVehicleData* data = queryExtension<IPlayerVehicleData>(player);
	IVehicle* vehicle = data != nullptr ? data->getVehicle() : nullptr;
	if (vehicle != nullptr && vehicle->getID() < int(s.vehicleBodies.size())) {
		ride = s.vehicleBodies[vehicle->getID()];
	}
}

namespace {

cell AMX_NATIVE_CALL A3D_RayCast(AMX* amx, const cell* params) {
	QueryHit hit;
	if (!castRay(readVector(params, 1), readVector(params, 4), params[13], uint32_t(params[14]), hit, optional(params, 15, -1))) {
		return false;
	}
	writeVector(amx, params, 7, hit.point);
	writeCell(amx, params[10], cell(hit.type));
	writeCell(amx, params[11], hit.id);
	writeCell(amx, params[12], hit.material);
	return true;
}

cell AMX_NATIVE_CALL A3D_RayCastNormal(AMX* amx, const cell* params) {
	QueryHit hit;
	if (!castRay(readVector(params, 1), readVector(params, 4), params[16], uint32_t(params[17]), hit, optional(params, 18, -1))) {
		return false;
	}
	writeVector(amx, params, 7, hit.point);
	writeVector(amx, params, 10, hit.normal);
	writeCell(amx, params[13], cell(hit.type));
	writeCell(amx, params[14], hit.id);
	writeCell(amx, params[15], hit.material);
	return true;
}

cell AMX_NATIVE_CALL A3D_RayCastAll(AMX* amx, const cell* params) {
	cell* xs = addressOf(amx, params[7]);
	cell* ys = addressOf(amx, params[8]);
	cell* zs = addressOf(amx, params[9]);
	cell* types = addressOf(amx, params[10]);
	cell* ids = addressOf(amx, params[11]);
	cell* materials = addressOf(amx, params[12]);
	if (xs == nullptr || ys == nullptr || zs == nullptr || types == nullptr || ids == nullptr || materials == nullptr || params[13] <= 0) {
		return 0;
	}
	std::vector<QueryHit> hits(static_cast<size_t>(params[13]));
	int count = castRayAll(readVector(params, 1), readVector(params, 4), params[14], uint32_t(params[15]), optional(params, 16, -1), hits.data(), int(params[13]));
	for (int index = 0; index != count; ++index) {
		const QueryHit& hit = hits[size_t(index)];
		xs[index] = floatCell(hit.point.x);
		ys[index] = floatCell(hit.point.y);
		zs[index] = floatCell(hit.point.z);
		types[index] = cell(hit.type);
		ids[index] = hit.id;
		materials[index] = hit.material;
	}
	return count;
}

cell AMX_NATIVE_CALL A3D_IsLineOfSight(AMX* amx, const cell* params) {
	return !blocked(readVector(params, 1), readVector(params, 4), params[7], uint32_t(params[8]), optional(params, 9, -1));
}

cell AMX_NATIVE_CALL A3D_FindGround(AMX* amx, const cell* params) {
	Vector3 from = readVector(params, 1);
	float depth = readFloat(params, 7);
	QueryHit hit;
	if (depth <= 0.0f || !castRay(from, Vector3(from.x, from.y, from.z - depth), params[5], uint32_t(params[6]), hit, optional(params, 8, -1))) {
		return false;
	}
	return writeFloat(amx, params[4], hit.point.z);
}

cell AMX_NATIVE_CALL A3D_SweepSphere(AMX* amx, const cell* params) {
	Vector3 to = readVector(params, 5);
	QueryHit hit;
	if (!sweepSphere(readFloat(params, 1), readVector(params, 2), to, params[14], uint32_t(params[15]), hit, optional(params, 16, -1))) {
		writeVector(amx, params, 8, to);
		return false;
	}
	writeVector(amx, params, 8, hit.point);
	writeCell(amx, params[11], cell(hit.type));
	writeCell(amx, params[12], hit.id);
	writeCell(amx, params[13], hit.material);
	return true;
}

cell AMX_NATIVE_CALL A3D_OverlapSphere(AMX* amx, const cell* params) {
	float radius = readFloat(params, 4);
	if (radius <= 0.0f) {
		return 0;
	}
	std::vector<RustSide> found = overlappingOwn(sphereOf(radius), readVector(params, 1), NoTurn, params[8], uint32_t(params[9]), optional(params, 10, -1));
	return writeOverlaps(amx, found, params[5], params[6], params[7]);
}

cell AMX_NATIVE_CALL A3D_OverlapBox(AMX* amx, const cell* params) {
	Vector3 size = readVector(params, 1);
	if (size.x <= 0.0f || size.y <= 0.0f || size.z <= 0.0f) {
		return 0;
	}
	std::vector<RustSide> found = overlappingOwn(boxOf(size), readVector(params, 4), toQuat(readVector(params, 7)), params[13], uint32_t(params[14]), optional(params, 15, -1));
	return writeOverlaps(amx, found, params[10], params[11], params[12]);
}

cell AMX_NATIVE_CALL A3D_OverlapModel(AMX* amx, const cell* params) {
	RustShape shape = dynamicShape(params[1]);
	if (shape == NoShape) {
		return 0;
	}
	std::vector<RustSide> found = overlapping(shape, readVector(params, 2), toQuat(readVector(params, 5)), params[11], uint32_t(params[12]), optional(params, 13, -1));
	return writeOverlaps(amx, found, params[8], params[9], params[10]);
}

cell AMX_NATIVE_CALL A3D_IsModelColliding(AMX* amx, const cell* params) {
	RustShape shape = dynamicShape(params[1]);
	return shape != NoShape && touching(shape, readVector(params, 2), toQuat(readVector(params, 5)), params[8], uint32_t(params[9]), optional(params, 10, -1));
}

cell AMX_NATIVE_CALL A3D_GetPlayersInSphere(AMX* amx, const cell* params) {
	State& s = state();
	Vector3 centre = readVector(params, 1);
	float radius = readFloat(params, 4);
	bool sight = optional(params, 9, 0) != 0;
	std::vector<std::pair<float, int>> found;
	for (IPlayer* player : s.players->entries()) {
		if (!present(*player) || !inPlace(player->getVirtualWorld(), int(player->getInterior()), params[7], params[8])) {
			continue;
		}
		Vector3 position = player->getPosition();
		float distance = glm::distance(position, centre);
		if (distance > radius) {
			continue;
		}
		if (sight && blocked(centre, position + Vector3(0.0f, 0.0f, ChestHeight), params[7], CollideMap | CollideStatic, params[8])) {
			continue;
		}
		found.emplace_back(distance, player->getID());
	}
	return writeNearest(amx, found, params[5], params[6]);
}

cell AMX_NATIVE_CALL A3D_GetPlayersInCone(AMX* amx, const cell* params) {
	State& s = state();
	Vector3 apex = readVector(params, 1);
	Vector3 direction = readVector(params, 4);
	float length = glm::length(direction);
	float range = readFloat(params, 8);
	if (length <= 0.0f || range <= 0.0f) {
		return 0;
	}
	direction /= length;
	float cosine = std::cos(readFloat(params, 7) * DegreesToRadians);
	int world = params[11];
	bool sight = params[13] != 0;
	std::vector<std::pair<float, int>> found;
	for (IPlayer* player : s.players->entries()) {
		if (player->getID() == params[14] || !present(*player) || !inPlace(player->getVirtualWorld(), int(player->getInterior()), world, params[12])) {
			continue;
		}
		Vector3 target = player->getPosition() + Vector3(0.0f, 0.0f, ChestHeight);
		float distance;
		if (!inCone(apex, direction, cosine, range, target, distance)) {
			continue;
		}
		if (sight && blocked(apex, target, world, CollideMap | CollideStatic, params[12])) {
			continue;
		}
		found.emplace_back(distance, player->getID());
	}
	return writeNearest(amx, found, params[9], params[10]);
}

cell AMX_NATIVE_CALL A3D_GetVehiclesInSphere(AMX* amx, const cell* params) {
	State& s = state();
	if (s.vehicles == nullptr) {
		return 0;
	}
	Vector3 centre = readVector(params, 1);
	float radius = readFloat(params, 4);
	bool sight = optional(params, 9, 0) != 0;
	std::vector<std::pair<float, int>> found;
	for (IVehicle* vehicle : *s.vehicles) {
		if (!inPlace(vehicle->getVirtualWorld(), vehicle->getInterior(), params[7], params[8])) {
			continue;
		}
		Vector3 position = vehicle->getPosition();
		float distance = glm::distance(position, centre);
		if (distance > radius) {
			continue;
		}
		if (sight && blocked(centre, position, params[7], CollideMap | CollideStatic, params[8])) {
			continue;
		}
		found.emplace_back(distance, vehicle->getID());
	}
	return writeNearest(amx, found, params[5], params[6]);
}

cell AMX_NATIVE_CALL A3D_GetActorsInSphere(AMX* amx, const cell* params) {
	State& s = state();
	if (s.actors == nullptr) {
		return 0;
	}
	Vector3 centre = readVector(params, 1);
	float radius = readFloat(params, 4);
	int world = params[7];
	bool sight = params[8] != 0;
	std::vector<std::pair<float, int>> found;
	for (IActor* actor : *s.actors) {
		if (world >= 0 && actor->getVirtualWorld() != world) {
			continue;
		}
		Vector3 position = actor->getPosition();
		float distance = glm::distance(position, centre);
		if (distance > radius) {
			continue;
		}
		if (sight && blocked(centre, position + Vector3(0.0f, 0.0f, ChestHeight), world, CollideMap | CollideStatic)) {
			continue;
		}
		found.emplace_back(distance, actor->getID());
	}
	return writeNearest(amx, found, params[5], params[6]);
}

cell AMX_NATIVE_CALL A3D_GetActorsInCone(AMX* amx, const cell* params) {
	State& s = state();
	Vector3 apex = readVector(params, 1);
	Vector3 direction = readVector(params, 4);
	float length = glm::length(direction);
	float range = readFloat(params, 8);
	if (s.actors == nullptr || length <= 0.0f || range <= 0.0f) {
		return 0;
	}
	direction /= length;
	float cosine = std::cos(readFloat(params, 7) * DegreesToRadians);
	int world = params[11];
	bool sight = params[12] != 0;
	std::vector<std::pair<float, int>> found;
	for (IActor* actor : *s.actors) {
		if (world >= 0 && actor->getVirtualWorld() != world) {
			continue;
		}
		Vector3 target = actor->getPosition() + Vector3(0.0f, 0.0f, ChestHeight);
		float distance;
		if (!inCone(apex, direction, cosine, range, target, distance)) {
			continue;
		}
		if (sight && blocked(apex, target, world, CollideMap | CollideStatic)) {
			continue;
		}
		found.emplace_back(distance, actor->getID());
	}
	return writeNearest(amx, found, params[9], params[10]);
}

cell AMX_NATIVE_CALL A3D_CreateExplosion(AMX* amx, const cell* params) {
	State& s = state();
	Vector3 centre = readVector(params, 1);
	float radius = readFloat(params, 4);
	float force = readFloat(params, 5);
	if (!(radius > 0.0f) || !finite(radius) || !finite(centre) || !finite(force)) {
		return 0;
	}
	std::vector<RustSide> found = overlappingOwn(sphereOf(radius), centre, NoTurn, params[6], CollideObjects, optional(params, 7, -1));
	cell pushed = 0;
	for (const RustSide& side : found) {
		Vector3 mass;
		if (!a3d_rust_body_center_of_mass(s.engine, side.body, glm::value_ptr(mass))) {
			continue;
		}
		Vector3 offset = mass - centre;
		float distance = glm::length(offset);
		Vector3 direction = distance > 0.01f ? offset / distance : Vector3(0.0f, 0.0f, 1.0f);
		float share = 1.0f - distance / radius;
		if (share <= 0.0f) {
			continue;
		}
		Vector3 impulse = direction * force * share;
		a3d_rust_apply_impulse(s.engine, side.body, glm::value_ptr(impulse));
		++pushed;
	}
	return pushed;
}

cell AMX_NATIVE_CALL A3D_GetPlayerTarget(AMX* amx, const cell* params) {
	State& s = state();
	IPlayer* player = s.players->get(params[1]);
	if (player == nullptr) {
		return false;
	}
	const PlayerAimData& aim = player->getAimData();
	float length = glm::length(aim.camFrontVector);
	if (length <= 0.0f) {
		return false;
	}
	RustBody own;
	RustBody ride;
	ownBodies(*player, own, ride);
	Vector3 end = aim.camPos + aim.camFrontVector / length * readFloat(params, 8);
	QueryHit hit;
	if (!castRay(aim.camPos, end, player->getVirtualWorld(), uint32_t(params[9]), hit, int(player->getInterior()), own, ride)) {
		return false;
	}
	writeVector(amx, params, 2, hit.point);
	writeCell(amx, params[5], cell(hit.type));
	writeCell(amx, params[6], hit.id);
	writeCell(amx, params[7], hit.material);
	return true;
}

const AMX_NATIVE_INFO natives[] = {
	{ "A3D_RayCast", A3D_RayCast },
	{ "A3D_RayCastNormal", A3D_RayCastNormal },
	{ "A3D_RayCastAll", A3D_RayCastAll },
	{ "A3D_IsLineOfSight", A3D_IsLineOfSight },
	{ "A3D_FindGround", A3D_FindGround },
	{ "A3D_SweepSphere", A3D_SweepSphere },
	{ "A3D_OverlapSphere", A3D_OverlapSphere },
	{ "A3D_OverlapBox", A3D_OverlapBox },
	{ "A3D_OverlapModel", A3D_OverlapModel },
	{ "A3D_IsModelColliding", A3D_IsModelColliding },
	{ "A3D_GetPlayersInSphere", A3D_GetPlayersInSphere },
	{ "A3D_GetPlayersInCone", A3D_GetPlayersInCone },
	{ "A3D_GetVehiclesInSphere", A3D_GetVehiclesInSphere },
	{ "A3D_GetActorsInSphere", A3D_GetActorsInSphere },
	{ "A3D_GetActorsInCone", A3D_GetActorsInCone },
	{ "A3D_CreateExplosion", A3D_CreateExplosion },
	{ "A3D_GetPlayerTarget", A3D_GetPlayerTarget },
};

}

int castRayAll(Vector3 from, Vector3 to, int world, uint32_t flags, int interior, QueryHit* hits, int size) {
	State& s = state();
	Vector3 direction = to - from;
	if (s.engine == nullptr || hits == nullptr || size <= 0 || nearZero(direction)) {
		return 0;
	}
	RustReach reach = reachOf(world, flags, interior);
	std::vector<RustHit> found(static_cast<size_t>(size));
	uint32_t crossed = a3d_rust_cast_ray_all(s.engine, glm::value_ptr(from), glm::value_ptr(to), &reach, found.data(), uint32_t(size));
	float water;
	bool wet = (flags & CollideWater) != 0 && waterAlong(from, to, water);
	int count = std::min(int(crossed) + (wet ? 1 : 0), size);
	size_t next = 0;
	for (int index = 0; index != count; ++index) {
		QueryHit& hit = hits[index];
		hit = QueryHit();
		if (wet && (next == crossed || water < found[next].fraction)) {
			waterHit(from, direction, water, hit);
			wet = false;
		} else {
			describe(found[next++], hit);
		}
	}
	return count;
}

void registerQueryNatives(IPawnScript& script) {
	script.Register(natives, int(sizeof natives / sizeof natives[0]));
}

}
