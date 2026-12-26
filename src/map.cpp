#include "physics.hpp"

#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <utility>

namespace physics {

namespace {

constexpr float GameFrames = 50.0f;
constexpr unsigned MaxFaceVertices = 256;
constexpr uint32_t NoPlacement = UINT32_MAX;

/**
 * Whether the centre of mass of a hull, the origin of its points, stands over one of its faces.
 */
bool standsOver(const JPH::ConvexHullShape& hull, unsigned face) {
	unsigned vertices[MaxFaceVertices];
	unsigned count = std::min(hull.GetFaceVertices(face, MaxFaceVertices, vertices), MaxFaceVertices);
	const JPH::Plane& plane = hull.GetPlanes()[face];
	JPH::Vec3 normal = plane.GetNormal();
	JPH::Vec3 centre = -normal * plane.GetConstant();
	for (unsigned index = 0; index != count; ++index) {
		JPH::Vec3 from = hull.GetPoint(vertices[index]);
		JPH::Vec3 to = hull.GetPoint(vertices[(index + 1) % count]);
		if ((to - from).Cross(centre - from).Dot(normal) < 0.0f) {
			return false;
		}
	}
	return true;
}

/**
 * The turn nearest to `turn` in which a hull lies on one of its faces on level ground: of the faces
 * its centre of mass stands over, the one turned nearest straight down, brought straight down.
 */
JPH::Quat restingTurn(const JPH::ConvexHullShape& hull, JPH::QuatArg turn) {
	JPH::Vec3 down = turn.Conjugated() * -JPH::Vec3::sAxisZ();
	const JPH::Array<JPH::Plane>& planes = hull.GetPlanes();
	int best = -1;
	float nearest = -2.0f;
	for (unsigned face = 0; face != hull.GetNumFaces(); ++face) {
		float facing = planes[face].GetNormal().Dot(down);
		if (facing > nearest && standsOver(hull, face)) {
			best = int(face);
			nearest = facing;
		}
	}
	if (best < 0) {
		return turn;
	}
	return (turn * JPH::Quat::sFromTo(planes[size_t(best)].GetNormal(), down)).Normalized();
}

bool nearPlacement(uint32_t index, Vector3 centre, float radius, int interior) {
	State& s = state();
	const Placement& placement = s.placements[index];
	if (s.placementBodies[index].IsInvalid() || (!s.colAndreas && interior >= 0 && placement.interior != interior)) {
		return false;
	}
	Vector3 offset(placement.x - centre.x, placement.y - centre.y, placement.z - centre.z);
	return glm::dot(offset, offset) <= radius * radius;
}

void chainPlacements() {
	State& s = state();
	s.nextPlacements.resize(s.placements.size(), NoPlacement);
	for (uint32_t index = uint32_t(s.placements.size()); index-- != 0;) {
		int modelid = s.placements[index].modelid;
		if (modelid < 0) {
			continue;
		}
		if (size_t(modelid) >= s.firstPlacements.size()) {
			s.firstPlacements.resize(size_t(modelid) + 1, NoPlacement);
		}
		s.nextPlacements[index] = std::exchange(s.firstPlacements[size_t(modelid)], index);
	}
}

/**
 * Calls `act` with every map object of a model, of all of them for `-1`, that stands within a radius
 * of a point, as the first parameters of the native give them, and counts those it is `true` for.
 */
template <typename Act>
cell countBuildings(const cell* params, const Act& act) {
	State& s = state();
	int modelid = params[1];
	Vector3 centre = readVector(params, 2);
	float radius = readFloat(params, 5);
	int interior = optional(params, 7, -1);
	cell count = 0;
	auto visit = [&](uint32_t index) {
		count += nearPlacement(index, centre, radius, interior) && act(index);
	};
	if (modelid == -1) {
		for (uint32_t index = 0; index != uint32_t(s.placements.size()); ++index) {
			visit(index);
		}
		return count;
	}
	if (s.nextPlacements.empty()) {
		chainPlacements();
	}
	if (modelid < 0 || size_t(modelid) >= s.firstPlacements.size()) {
		return 0;
	}
	for (uint32_t index = s.firstPlacements[size_t(modelid)]; index != NoPlacement; index = s.nextPlacements[index]) {
		visit(index);
	}
	return count;
}

/**
 * The virtual world a script gives, any under `-1` standing for every one too.
 */
int worldOf(cell world) {
	return std::max(int(world), -1);
}

/**
 * Tells the navigation mesh whether people may walk where a map object stood.
 */
void openWalk(uint32_t index, const std::vector<Removal>& held) {
	state().walkUpdates.buildingChanged(index, std::any_of(held.begin(), held.end(), [](const Removal& removal) {
		return removal.world <= 0 && removal.walkable;
	}));
}

bool removeBuilding(uint32_t index, int world, AMX* owner, bool walkable) {
	State& s = state();
	if (world >= 0 && s.placementRemoved[index] != 0) {
		return false;
	}
	std::vector<Removal>& held = s.removals[index];
	bool known = false;
	bool mine = false;
	for (Removal& removal : held) {
		if (removal.world == world) {
			known = true;
			if (removal.owner == owner) {
				mine = true;
				removal.walkable = removal.walkable || walkable;
			}
		}
	}
	if (!mine) {
		held.push_back({ owner, world, walkable });
	}
	openWalk(index, held);
	if (known) {
		return false;
	}
	JPH::BodyID id = s.placementBodies[index];
	wakeAround(id);
	if (world < 0) {
		s.system->GetBodyInterface().RemoveBody(id);
		s.placementRemoved[index] = 1;
	} else {
		s.placementHidden[index] = 1;
	}
	return true;
}

bool settleBuilding(uint32_t index, const std::vector<Removal>& held) {
	State& s = state();
	openWalk(index, held);
	bool removed = false;
	bool hidden = false;
	for (const Removal& removal : held) {
		removed = removed || removal.world < 0;
		hidden = hidden || removal.world >= 0;
	}
	JPH::BodyID id = s.placementBodies[index];
	if (s.placementRemoved[index] != 0 && !removed) {
		s.system->GetBodyInterface().AddBody(id, JPH::EActivation::DontActivate);
		++s.unsorted;
		s.placementRemoved[index] = 0;
	}
	s.placementHidden[index] = hidden ? 1 : 0;
	if (s.placementRemoved[index] != 0) {
		return false;
	}
	wakeAround(id);
	return true;
}

bool restoreBuilding(uint32_t index, int world) {
	State& s = state();
	auto found = s.removals.find(index);
	if (found == s.removals.end()) {
		return false;
	}
	std::vector<Removal>& held = found->second;
	size_t before = held.size();
	held.erase(std::remove_if(held.begin(), held.end(), [world](const Removal& removal) {
		return world < 0 || removal.world == world;
	}), held.end());
	if (held.size() == before) {
		return false;
	}
	bool restored = settleBuilding(index, held);
	if (held.empty()) {
		s.removals.erase(found);
	}
	return restored;
}

const Surface* surfaceAt(cell material) {
	State& s = state();
	return material < 0 || material >= cell(s.surfaces.size()) ? nullptr : &s.surfaces[size_t(material)];
}

cell AMX_NATIVE_CALL A3D_RemoveBuilding(AMX* amx, const cell* params) {
	int world = worldOf(params[6]);
	bool walkable = optional(params, 8, 1) != 0;
	return countBuildings(params, [&](uint32_t index) { return removeBuilding(index, world, amx, walkable); });
}

cell AMX_NATIVE_CALL A3D_RestoreBuilding(AMX* amx, const cell* params) {
	int world = worldOf(params[6]);
	return countBuildings(params, [&](uint32_t index) { return restoreBuilding(index, world); });
}

cell AMX_NATIVE_CALL A3D_GetWaterLevel(AMX* amx, const cell* params) {
	float level;
	if (!waterLevel(readFloat(params, 1), readFloat(params, 2), level)) {
		return false;
	}
	return writeFloat(amx, params[3], level);
}

cell AMX_NATIVE_CALL A3D_IsPointInWater(AMX* amx, const cell* params) {
	Vector3 point = readVector(params, 1);
	float level;
	if (!underWater(point, level, optional(params, 5, -1))) {
		return false;
	}
	writeFloat(amx, params[4], level - point.z);
	return true;
}

cell AMX_NATIVE_CALL A3D_GetModelBoundingBox(AMX* amx, const cell* params) {
	const Model* model = findModel(params[1]);
	Vector3 rotation(optionalFloat(params, 8, 0.0f), optionalFloat(params, 9, 0.0f), optionalFloat(params, 10, 0.0f));
	if (model == nullptr || !finite(rotation)) {
		return false;
	}
	const Bounds& bounds = model->bounds;
	JPH::Quat turn = toJolt(rotation);
	JPH::Vec3 low = JPH::Vec3::sReplicate(1e30f);
	JPH::Vec3 high = JPH::Vec3::sReplicate(-1e30f);
	for (int corner = 0; corner != 8; ++corner) {
		JPH::Vec3 point = turn * JPH::Vec3((corner & 1) ? bounds.maxX : bounds.minX, (corner & 2) ? bounds.maxY : bounds.minY, (corner & 4) ? bounds.maxZ : bounds.minZ);
		low = JPH::Vec3::sMin(low, point);
		high = JPH::Vec3::sMax(high, point);
	}
	writeVector(amx, params, 2, Vector3(low.GetX(), low.GetY(), low.GetZ()));
	writeVector(amx, params, 5, Vector3(high.GetX(), high.GetY(), high.GetZ()));
	return true;
}

cell AMX_NATIVE_CALL A3D_GetModelVisualBox(AMX* amx, const cell* params) {
	const std::vector<Corner>* hull = findHull(params[1]);
	Vector3 rotation(optionalFloat(params, 8, 0.0f), optionalFloat(params, 9, 0.0f), optionalFloat(params, 10, 0.0f));
	if (hull == nullptr || hull->empty() || !finite(rotation)) {
		return false;
	}
	JPH::Quat turn = toJolt(rotation);
	JPH::Vec3 low = JPH::Vec3::sReplicate(1e30f);
	JPH::Vec3 high = JPH::Vec3::sReplicate(-1e30f);
	for (const Corner& corner : *hull) {
		JPH::Vec3 point = turn * JPH::Vec3(corner.x, corner.y, corner.z);
		low = JPH::Vec3::sMin(low, point);
		high = JPH::Vec3::sMax(high, point);
	}
	writeVector(amx, params, 2, Vector3(low.GetX(), low.GetY(), low.GetZ()));
	writeVector(amx, params, 5, Vector3(high.GetX(), high.GetY(), high.GetZ()));
	return true;
}

cell AMX_NATIVE_CALL A3D_GetModelRestRotation(AMX* amx, const cell* params) {
	Vector3 rotation = readVector(params, 2);
	const JPH::Shape* shape = finite(rotation) ? findDrawnShape(params[1]) : nullptr;
	if (shape == nullptr) {
		return false;
	}
	JPH::Quat turn = toJolt(rotation);
	if (shape->GetSubType() == JPH::EShapeSubType::ConvexHull) {
		turn = restingTurn(static_cast<const JPH::ConvexHullShape&>(*shape), turn);
	}
	writeVector(amx, params, 5, toEuler(turn));
	return true;
}

cell AMX_NATIVE_CALL A3D_GetModelBoundingSphere(AMX* amx, const cell* params) {
	const Model* model = findModel(params[1]);
	if (model == nullptr) {
		return false;
	}
	const Bounds& bounds = model->bounds;
	writeVector(amx, params, 2, Vector3(bounds.centreX, bounds.centreY, bounds.centreZ));
	writeFloat(amx, params[5], bounds.radius);
	return true;
}

cell AMX_NATIVE_CALL A3D_GetModelPhysics(AMX* amx, const cell* params) {
	const Model* model = findModel(params[1]);
	if (model == nullptr || (model->flags & ModelDynamic) == 0) {
		return false;
	}
	const Dynamics& dynamics = model->dynamics;
	float buoyancy = dynamics.percentSubmerged > 0.0f ? 100.0f / dynamics.percentSubmerged : 0.0f;
	float damping = dynamics.airResistance > 0.0f && dynamics.airResistance < 1.0f ? -GameFrames * std::log(dynamics.airResistance) : 0.0f;
	writeFloat(amx, params[2], dynamics.mass);
	writeFloat(amx, params[3], dynamics.elasticity);
	writeFloat(amx, params[4], buoyancy);
	writeFloat(amx, params[5], damping);
	return true;
}

cell AMX_NATIVE_CALL A3D_GetMaterialName(AMX* amx, const cell* params) {
	const Surface* surface = surfaceAt(params[1]);
	cell* target = addressOf(amx, params[2]);
	if (surface == nullptr || target == nullptr || params[3] <= 0) {
		return false;
	}
	amxapi::setString(target, surface->name.c_str(), false, size_t(params[3]));
	return true;
}

cell AMX_NATIVE_CALL A3D_GetMaterialFlags(AMX* amx, const cell* params) {
	const Surface* surface = surfaceAt(params[1]);
	return surface == nullptr ? 0 : cell(surface->flags);
}

const AMX_NATIVE_INFO natives[] = {
	{ "A3D_RemoveBuilding", A3D_RemoveBuilding },
	{ "A3D_RestoreBuilding", A3D_RestoreBuilding },
	{ "A3D_GetWaterLevel", A3D_GetWaterLevel },
	{ "A3D_IsPointInWater", A3D_IsPointInWater },
	{ "A3D_GetModelBoundingBox", A3D_GetModelBoundingBox },
	{ "A3D_GetModelVisualBox", A3D_GetModelVisualBox },
	{ "A3D_GetModelRestRotation", A3D_GetModelRestRotation },
	{ "A3D_GetModelBoundingSphere", A3D_GetModelBoundingSphere },
	{ "A3D_GetModelPhysics", A3D_GetModelPhysics },
	{ "A3D_GetMaterialName", A3D_GetMaterialName },
	{ "A3D_GetMaterialFlags", A3D_GetMaterialFlags },
};

}

uint32_t materialFlags(int material) {
	const Surface* surface = surfaceAt(material);
	return surface == nullptr ? 0 : uint32_t(surface->flags);
}

bool modelMoves(int modelid) {
	const Model* model = findModel(modelid);
	return model != nullptr && (model->flags & ModelDynamic) != 0;
}

bool mapHidden(uint32_t placement, int world) {
	State& s = state();
	if (world < 0 || placement >= s.placementHidden.size() || s.placementHidden[placement] == 0) {
		return false;
	}
	auto found = s.removals.find(placement);
	return found != s.removals.end() && std::any_of(found->second.begin(), found->second.end(), [world](const Removal& removal) {
		return removal.world == world;
	});
}

void dropPlacementChains() {
	State& s = state();
	if (!s.nextPlacements.empty()) {
		s.firstPlacements = {};
		s.nextPlacements = {};
	}
}

void forgetRemovals(AMX* amx) {
	State& s = state();
	for (auto entry = s.removals.begin(); entry != s.removals.end();) {
		std::vector<Removal>& held = entry->second;
		size_t before = held.size();
		held.erase(std::remove_if(held.begin(), held.end(), [amx](const Removal& removal) {
			return removal.owner == amx;
		}), held.end());
		if (held.size() != before) {
			settleBuilding(entry->first, held);
		}
		entry = held.empty() ? s.removals.erase(entry) : std::next(entry);
	}
}

void registerMapNatives(AMX* amx) {
	amxapi::registerNatives(amx, natives, int(sizeof natives / sizeof natives[0]));
}

}
