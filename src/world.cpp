#include "physics.hpp"
#include "hull.hpp"

#include <Jolt/Core/Factory.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/PhysicsMaterial.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/RegisterTypes.h>

#include <algorithm>
#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <thread>

#include <gtaquat.hpp>

namespace physics {

namespace {

constexpr JPH::ObjectLayer StaticLayer = 0;
constexpr JPH::ObjectLayer MovingLayer = 1;
constexpr JPH::ObjectLayer PlayerLayer = 2;
constexpr JPH::ObjectLayer MapLayer = 3;
constexpr JPH::ObjectLayer RestingLayer = 4;
constexpr uint32_t ClumpChunk = 0x10;
constexpr uint32_t ExtensionChunk = 0x03;
constexpr uint32_t CollisionChunk = 0x0253F2FF;
constexpr int CollisionChunkDepth = 2;

const JPH::BroadPhaseLayer StaticBroadPhase(0);
const JPH::BroadPhaseLayer MovingBroadPhase(1);
const JPH::BroadPhaseLayer MapBroadPhase(2);

/**
 * Players, vehicles and actors have a tree of their own, or each step one of them takes would build that of all
 * the physics objects again, the sleeping ones included.
 */
const JPH::BroadPhaseLayer PlayerBroadPhase(3);

/**
 * So do the physics objects that sleep, whose tree is only built again as some of them wake or come to rest.
 */
const JPH::BroadPhaseLayer RestingBroadPhase(4);

constexpr float MinimumHalfExtent = 0.005f;

/**
 * Two bodies keep the contacts they had until one goes a millimetre or turns `SameTurn` radians from the other.
 * Found again each step, they come out elsewhere each time, which has a tower sway more and more.
 */
constexpr float SameTurn = 0.009f;
constexpr uint64_t WorthSorting = 2'000'000;
constexpr size_t MaxMeshMaterials = 32;
constexpr unsigned MaxBuildThreads = 16;

/**
 * The flag of glass in `A3D_MATERIAL` of 3DAndreas.inc.
 */
constexpr uint32_t MaterialGlass = 1u << 8;

class BroadPhaseLayers final : public JPH::BroadPhaseLayerInterface {
public:
	JPH::uint GetNumBroadPhaseLayers() const override {
		return 5;
	}

	JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override {
		switch (layer) {
		case StaticLayer:
			return StaticBroadPhase;
		case PlayerLayer:
			return PlayerBroadPhase;
		case MapLayer:
			return MapBroadPhase;
		case RestingLayer:
			return RestingBroadPhase;
		default:
			return MovingBroadPhase;
		}
	}

#if defined JPH_EXTERNAL_PROFILE || defined JPH_PROFILE_ENABLED
	const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override {
		if (layer == MapBroadPhase) {
			return "map";
		}
		if (layer == PlayerBroadPhase) {
			return "player";
		}
		if (layer == RestingBroadPhase) {
			return "resting";
		}
		return layer == StaticBroadPhase ? "static" : "moving";
	}
#endif
};

bool isOfObjects(JPH::BroadPhaseLayer layer) {
	return layer == MovingBroadPhase || layer == RestingBroadPhase;
}

bool isOfObjects(JPH::ObjectLayer layer) {
	return layer == MovingLayer || layer == RestingLayer;
}

/**
 * Lets queries pass over the map, for what the columns already answered.
 */
class WithoutMap final : public JPH::BroadPhaseLayerFilter {
public:
	bool ShouldCollide(JPH::BroadPhaseLayer layer) const override {
		return layer != MapBroadPhase;
	}
};

const WithoutMap withoutMapFilter;

/**
 * Let a query see only what may move, and of that only players, vehicles and actors.
 */
class OnlyMoving final : public JPH::BroadPhaseLayerFilter {
public:
	bool ShouldCollide(JPH::BroadPhaseLayer layer) const override {
		return isOfObjects(layer) || layer == PlayerBroadPhase;
	}
};

class OnlyPlayerLayer final : public JPH::BroadPhaseLayerFilter {
public:
	bool ShouldCollide(JPH::BroadPhaseLayer layer) const override {
		return layer == PlayerBroadPhase;
	}
};

const OnlyMoving onlyMovingFilter;
const OnlyPlayerLayer onlyPlayerLayerFilter;

class LayerBroadPhaseFilter final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
	bool ShouldCollide(JPH::ObjectLayer layer, JPH::BroadPhaseLayer broadPhase) const override {
		return isOfObjects(layer) || isOfObjects(broadPhase);
	}
};

class LayerPairFilter final : public JPH::ObjectLayerPairFilter {
public:
	bool ShouldCollide(JPH::ObjectLayer first, JPH::ObjectLayer second) const override {
		return isOfObjects(first) || isOfObjects(second);
	}
};

uint32_t collisionBit(Kind kind) {
	switch (kind) {
	case Kind::Map:
		return CollideMap;
	case Kind::Object:
		return CollideObjects;
	case Kind::Static:
		return CollideStatic;
	case Kind::Player:
		return CollidePlayers;
	case Kind::Vehicle:
	case Kind::Tail:
		return CollideVehicles;
	case Kind::Actor:
		return CollideActors;
	case Kind::Zone:
		return CollideAll;
	}
	return CollideAll;
}

bool accepts(const JPH::CollisionGroup& self, const JPH::CollisionGroup& other) {
	Kind kind = Kind(self.GetSubGroupID() >> 8);
	Kind otherKind = Kind(other.GetSubGroupID() >> 8);
	if (kind == Kind::Zone || otherKind == Kind::Zone) {
		return true;
	}
	return (self.GetSubGroupID() & collisionBit(otherKind)) != 0;
}

class WorldFilter final : public JPH::GroupFilter {
public:
	bool CanCollide(const JPH::CollisionGroup& first, const JPH::CollisionGroup& second) const override {
		const State& s = state();
		JPH::CollisionGroup::GroupID one = first.GetGroupID();
		JPH::CollisionGroup::GroupID other = second.GetGroupID();
		if ((one & MapGroup) != 0) {
			return (other & MapGroup) == 0 && mapMatches(one & ~MapGroup, s.bodyContexts[other]) && accepts(first, second) && accepts(second, first);
		}
		if ((other & MapGroup) != 0) {
			return mapMatches(other & ~MapGroup, s.bodyContexts[one]) && accepts(first, second) && accepts(second, first);
		}
		return s.bodyContexts[one].matches(s.bodyContexts[other]) && accepts(first, second) && accepts(second, first) && !hinged(one, other);
	}
};

class SurfaceMaterial final : public JPH::PhysicsMaterial {
public:
	SurfaceMaterial() {
		SetEmbedded();
	}
};

SurfaceMaterial surfaceMaterials[SurfaceCount];

BroadPhaseLayers broadPhaseLayers;
LayerBroadPhaseFilter layerBroadPhaseFilter;
LayerPairFilter layerPairFilter;

float multiplyBounce(const JPH::Body& first, const JPH::SubShapeID&, const JPH::Body& second, const JPH::SubShapeID&) {
	return first.GetRestitution() * second.GetRestitution();
}

void trace(const char* format, ...) {
	char text[512];
	va_list arguments;
	va_start(arguments, format);
	std::vsnprintf(text, sizeof text, format, arguments);
	va_end(arguments);
	host::print("[3DAndreas] %s", text);
}

JPH::ShapeRefC finishCompound(JPH::StaticCompoundShapeSettings& compound) {
	if (compound.mSubShapes.empty()) {
		return nullptr;
	}
	if (compound.mSubShapes.size() == 1) {
		const JPH::CompoundShapeSettings::SubShapeSettings& part = compound.mSubShapes.front();
		if (part.mPosition.IsNearZero()) {
			return part.mShapePtr;
		}
		JPH::RotatedTranslatedShapeSettings moved(part.mPosition, part.mRotation, part.mShapePtr);
		JPH::ShapeSettings::ShapeResult result = moved.Create();
		return result.IsValid() ? result.Get() : nullptr;
	}
	JPH::ShapeSettings::ShapeResult result = compound.Create();
	return result.IsValid() ? result.Get() : nullptr;
}

JPH::Vec3 boxCentre(const Box& box) {
	return JPH::Vec3(box.minX + box.maxX, box.minY + box.maxY, box.minZ + box.maxZ) * 0.5f;
}

JPH::Vec3 boxHalf(const Box& box) {
	return (JPH::Vec3(box.maxX - box.minX, box.maxY - box.minY, box.maxZ - box.minZ) * 0.5f).Abs();
}

JPH::Vec3 pointOf(const Vertex& vertex) {
	return JPH::Vec3(vertex.x / VertexScale, vertex.y / VertexScale, vertex.z / VertexScale);
}

JPH::ShapeRefC meshShape(const Model& model) {
	JPH::VertexList vertices;
	vertices.reserve(model.vertices.size());
	for (const Vertex& vertex : model.vertices) {
		vertices.push_back(JPH::Float3(vertex.x / VertexScale, vertex.y / VertexScale, vertex.z / VertexScale));
	}
	int slots[SurfaceCount];
	std::fill(std::begin(slots), std::end(slots), -1);
	JPH::PhysicsMaterialList materials;
	JPH::IndexedTriangleList triangles;
	triangles.reserve(model.faces.size());
	for (const Face& face : model.faces) {
		int& slot = slots[face.material];
		if (slot < 0 && materials.size() == MaxMeshMaterials) {
			slot = 0;
		}
		if (slot < 0) {
			slot = int(materials.size());
			materials.push_back(surfaceMaterial(face.material));
		}
		triangles.push_back(JPH::IndexedTriangle(face.a, face.c, face.b, JPH::uint32(slot)));
	}
	JPH::MeshShapeSettings settings(std::move(vertices), std::move(triangles), std::move(materials));
	if (settings.mIndexedTriangles.empty()) {
		return nullptr;
	}
	JPH::ShapeSettings::ShapeResult result = settings.Create();
	return result.IsValid() ? result.Get() : nullptr;
}

JPH::ShapeRefC buildStatic(const Model& model) {
	JPH::StaticCompoundShapeSettings compound;
	for (const Sphere& sphere : model.spheres) {
		if (sphere.radius > 0.0f) {
			compound.AddShape(JPH::Vec3(sphere.x, sphere.y, sphere.z), JPH::Quat::sIdentity(), sphereShape(sphere.radius, sphere.material));
		}
	}
	for (const Box& box : model.boxes) {
		compound.AddShape(boxCentre(box), JPH::Quat::sIdentity(), boxShape(boxHalf(box), box.material));
	}
	if (!model.faces.empty()) {
		JPH::ShapeRefC mesh = meshShape(model);
		if (mesh != nullptr) {
			compound.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), mesh);
		}
	}
	return finishCompound(compound);
}

uint8_t firstSurface(const Model& model) {
	if (!model.faces.empty()) {
		return model.faces.front().material;
	}
	if (!model.boxes.empty()) {
		return model.boxes.front().material;
	}
	return model.spheres.empty() ? 0 : model.spheres.front().material;
}

JPH::ShapeRefC buildDynamic(const Model& model) {
	if (model.faces.empty() && model.spheres.size() + model.boxes.size() == 1) {
		JPH::StaticCompoundShapeSettings single;
		if (!model.spheres.empty()) {
			const Sphere& sphere = model.spheres.front();
			single.AddShape(JPH::Vec3(sphere.x, sphere.y, sphere.z), JPH::Quat::sIdentity(), sphereShape(sphere.radius, sphere.material));
		} else {
			const Box& box = model.boxes.front();
			single.AddShape(boxCentre(box), JPH::Quat::sIdentity(), boxShape(boxHalf(box), box.material));
		}
		return finishCompound(single);
	}
	JPH::Array<JPH::Vec3> points;
	points.reserve(model.vertices.size() + model.boxes.size() * 8 + model.spheres.size() * 6);
	for (const Vertex& vertex : model.vertices) {
		points.push_back(pointOf(vertex));
	}
	for (const Box& box : model.boxes) {
		JPH::Vec3 centre = boxCentre(box);
		JPH::Vec3 half = boxHalf(box);
		for (int corner = 0; corner != 8; ++corner) {
			points.push_back(centre + JPH::Vec3(corner & 1 ? half.GetX() : -half.GetX(), corner & 2 ? half.GetY() : -half.GetY(), corner & 4 ? half.GetZ() : -half.GetZ()));
		}
	}
	for (const Sphere& sphere : model.spheres) {
		for (int axis = 0; axis != 3; ++axis) {
			JPH::Vec3 offset = JPH::Vec3::sZero();
			offset.SetComponent(axis, sphere.radius);
			points.push_back(JPH::Vec3(sphere.x, sphere.y, sphere.z) + offset);
			points.push_back(JPH::Vec3(sphere.x, sphere.y, sphere.z) - offset);
		}
	}
	if (points.size() < 4) {
		return nullptr;
	}
	uint8_t surface = firstSurface(model);
	JPH::ConvexHullShapeSettings hull(points, 0.02f, surfaceMaterial(surface));
	JPH::ShapeSettings::ShapeResult result = hull.Create();
	if (result.IsValid()) {
		return result.Get();
	}
	JPH::AABox bounds;
	for (JPH::Vec3 point : points) {
		bounds.Encapsulate(point);
	}
	JPH::StaticCompoundShapeSettings single;
	single.AddShape(bounds.GetCenter(), JPH::Quat::sIdentity(), boxShape(bounds.GetExtent(), surface));
	return finishCompound(single);
}

JPH::ShapeRefC buildDescribed(const ModelSettings& settings, uint8_t surface) {
	JPH::Ref<JPH::Shape> shape;
	JPH::Quat rotation = JPH::Quat::sIdentity();
	if (settings.shape == ModelShape::Sphere) {
		shape = sphereShape(settings.radius, surface);
	} else if (settings.shape == ModelShape::Box) {
		shape = boxShape(JPH::Vec3(settings.size.x, settings.size.y, settings.size.z) * 0.5f, surface);
	} else if (settings.shape == ModelShape::Cylinder) {
		shape = cylinderShape(settings.height * 0.5f, settings.radius, surface);
		if (settings.axis == 0) {
			rotation = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 0.5f * JPH::JPH_PI);
		} else if (settings.axis == 2) {
			rotation = JPH::Quat::sRotation(JPH::Vec3::sAxisX(), 0.5f * JPH::JPH_PI);
		}
	} else {
		return nullptr;
	}
	JPH::Vec3 offset(settings.offset.x, settings.offset.y, settings.offset.z);
	if (offset.IsNearZero() && rotation.IsClose(JPH::Quat::sIdentity())) {
		return shape;
	}
	JPH::RotatedTranslatedShapeSettings moved(offset, rotation, shape);
	JPH::ShapeSettings::ShapeResult result = moved.Create();
	return result.IsValid() ? result.Get() : nullptr;
}

void buildPlacedShapes() {
	State& s = state();
	std::vector<int> ids;
	ids.reserve(s.placements.size());
	for (const Placement& placement : s.placements) {
		if (s.staticShapes.count(placement.modelid) == 0 && s.models.count(placement.modelid) != 0) {
			ids.push_back(placement.modelid);
		}
	}
	std::sort(ids.begin(), ids.end());
	ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
	std::sort(ids.begin(), ids.end(), [&](int first, int second) {
		return s.models.at(first).faces.size() > s.models.at(second).faces.size();
	});
	std::vector<JPH::ShapeRefC> shapes(ids.size());
	std::atomic<size_t> next(0);
	auto work = [&]() {
		for (size_t index = next++; index < ids.size(); index = next++) {
			shapes[index] = buildStatic(s.models.at(ids[index]));
		}
	};
	unsigned count = std::clamp(unsigned(std::max(s.settings.threads, 1)), 1u, MaxBuildThreads);
	std::vector<std::thread> threads;
	for (unsigned index = 1; index < count; ++index) {
		threads.emplace_back(work);
	}
	work();
	for (std::thread& thread : threads) {
		thread.join();
	}
	for (size_t index = 0; index != ids.size(); ++index) {
		s.staticShapes.emplace(ids[index], shapes[index]);
	}
}

bool findCollisionChunk(const std::vector<char>& data, size_t at, size_t end, int depth, size_t& begin, size_t& size) {
	while (end - at >= 12) {
		uint32_t header[3];
		std::memcpy(header, data.data() + at, sizeof header);
		size_t inner = at + 12;
		if (header[1] > end - inner) {
			return false;
		}
		if (header[0] == CollisionChunk) {
			begin = inner;
			size = header[1];
			return true;
		}
		if ((header[0] == ClumpChunk || header[0] == ExtensionChunk) && depth != CollisionChunkDepth && findCollisionChunk(data, inner, inner + header[1], depth + 1, begin, size)) {
			return true;
		}
		at = inner + header[1];
	}
	return false;
}

/**
 * The model file of a custom model of the server, from the folder of its artwork.
 */
bool readCustomFile(int modelid, std::vector<char>& data) {
	std::string path;
	if (!host::customModelFile(modelid, path)) {
		return false;
	}
	readFile(path, data);
	return true;
}

}

const Model* findModel(int modelid) {
	State& s = state();
	auto found = s.models.find(modelid);
	if (found != s.models.end()) {
		return &found->second;
	}
	std::vector<char> data;
	if (s.customWithoutCollision.count(modelid) != 0 || !readCustomFile(modelid, data)) {
		return nullptr;
	}
	size_t begin;
	size_t size;
	CollisionEntry entry;
	size_t used;
	if (!findCollisionChunk(data, 0, data.size(), 0, begin, size) || !readCollision(data.data() + begin, size, entry, used)) {
		s.customWithoutCollision.insert(modelid);
		return nullptr;
	}
	cleanModel(entry.model);
	return &s.models.emplace(modelid, std::move(entry.model)).first->second;
}

const JPH::Shape* findDrawnShape(int modelid) {
	State& s = state();
	auto found = s.drawnShapes.find(modelid);
	if (found != s.drawnShapes.end()) {
		return found->second.GetPtr();
	}
	const std::vector<Corner>* hull = findHull(modelid);
	if (hull == nullptr || hull->empty()) {
		return nullptr;
	}
	JPH::Array<JPH::Vec3> points;
	JPH::AABox bounds;
	for (const Corner& corner : *hull) {
		points.push_back(JPH::Vec3(corner.x, corner.y, corner.z));
		bounds.Encapsulate(points.back());
	}
	JPH::ConvexHullShapeSettings settings(points, 0.0f);
	JPH::ShapeSettings::ShapeResult result = settings.Create();
	JPH::ShapeRefC shape;
	if (result.IsValid()) {
		shape = result.Get();
	} else {
		JPH::Vec3 half = JPH::Vec3::sMax(bounds.GetExtent(), JPH::Vec3::sReplicate(MinimumHalfExtent));
		shape = new JPH::RotatedTranslatedShape(bounds.GetCenter(), JPH::Quat::sIdentity(), new JPH::BoxShape(half, 0.0f));
	}
	return s.drawnShapes.emplace(modelid, shape).first->second.GetPtr();
}

const std::vector<Corner>* findHull(int modelid) {
	State& s = state();
	auto found = s.hulls.find(modelid);
	if (found != s.hulls.end()) {
		return &found->second;
	}
	std::vector<char> data;
	if (s.customWithoutDrawing.count(modelid) != 0 || !readCustomFile(modelid, data)) {
		return nullptr;
	}
	std::vector<Corner> points;
	if (!readDrawing(data.data(), data.size(), false, points)) {
		s.customWithoutDrawing.insert(modelid);
		return nullptr;
	}
	return &s.hulls.emplace(modelid, convexHull(points)).first->second;
}

State& state() {
	static State* instance = new State();
	return *instance;
}

JPH::Ref<JPH::Shape> sphereShape(float radius, uint8_t surface) {
	return new JPH::SphereShape(std::max(radius, MinimumHalfExtent), surfaceMaterial(surface));
}

JPH::Ref<JPH::Shape> boxShape(JPH::Vec3Arg half, uint8_t surface) {
	JPH::Vec3 safe = JPH::Vec3::sMax(half, JPH::Vec3::sReplicate(MinimumHalfExtent));
	return new JPH::BoxShape(safe, std::min(JPH::cDefaultConvexRadius, safe.ReduceMin()), surfaceMaterial(surface));
}

JPH::Ref<JPH::Shape> cylinderShape(float half, float radius, uint8_t surface) {
	half = std::max(half, MinimumHalfExtent);
	radius = std::max(radius, MinimumHalfExtent);
	return new JPH::CylinderShape(half, radius, std::min({ JPH::cDefaultConvexRadius, half, radius }), surfaceMaterial(surface));
}

JPH::ObjectLayer staticLayer() {
	return StaticLayer;
}

const JPH::BroadPhaseLayerFilter& withoutMap() {
	return withoutMapFilter;
}

JPH::ObjectLayer movingLayer() {
	return MovingLayer;
}

JPH::ObjectLayer restingLayer() {
	return RestingLayer;
}

JPH::ObjectLayer playerLayer() {
	return PlayerLayer;
}

const JPH::BroadPhaseLayerFilter& onlyMoving() {
	return onlyMovingFilter;
}

const JPH::BroadPhaseLayerFilter& onlyPlayerLayer() {
	return onlyPlayerLayerFilter;
}

uint64_t userData(Kind kind, int index) {
	return (uint64_t(kind) << 32) | uint32_t(index);
}

Kind kindOf(uint64_t data) {
	return Kind(uint32_t(data >> 32));
}

int indexOf(uint64_t data) {
	return int(uint32_t(data));
}

JPH::CollisionGroup bodyGroup(const JPH::BodyID& id, Kind kind, uint32_t collisions) {
	State& s = state();
	return JPH::CollisionGroup(s.worlds, id.GetIndex(), (uint32_t(kind) << 8) | (collisions & CollideAll));
}

JPH::BodyID addBody(const JPH::BodyCreationSettings& settings, int world, int interior, JPH::EActivation activation) {
	State& s = state();
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	JPH::Body* body = bodies.CreateBody(settings);
	if (body == nullptr) {
		if (!s.fullAnnounced) {
			s.fullAnnounced = true;
			host::warn("[3DAndreas] The world is full: there is room for %i bodies besides the map objects, and what comes after them has no collision. Raise extra_bodies.", s.settings.extraBodies);
		}
		return JPH::BodyID();
	}
	JPH::BodyID id = body->GetID();
	s.bodyContexts[id.GetIndex()] = { world, interior };
	Kind kind = kindOf(settings.mUserData);
	body->SetCollisionGroup(bodyGroup(id, kind, kind == Kind::Tail ? CollideObjects : CollideAll));
	rememberBody(id, settings.mUserData);
	bodies.AddBody(id, activation);
	++s.unsorted;
	return id;
}

const JPH::NarrowPhaseQuery& worldQuery() {
	State& s = state();
	s.detours += s.unsorted;
	if (s.detours > WorthSorting) {
		s.system->OptimizeBroadPhase();
		s.unsorted = 0;
		s.detours = 0;
	}
	return s.system->GetNarrowPhaseQuery();
}

bool mapMatches(uint32_t placement, const Context& context) {
	const State& s = state();
	const int interior = s.placements[placement].interior;
	return (s.colAndreas || context.interior < 0 || interior == context.interior || interior == EveryInterior)
		&& !mapHidden(placement, context.world);
}

void wakeAround(const JPH::BodyID& id) {
	State& s = state();
	++s.changes;
	if (s.dynamics == 0) {
		return;
	}
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	JPH::AABox box = bodies.GetTransformedShape(id).GetWorldSpaceBounds();
	box.ExpandBy(JPH::Vec3::sReplicate(0.1f));
	bodies.ActivateBodiesInAABox(box, onlyMoving(), {});
}

void rememberBody(const JPH::BodyID& id, uint64_t data) {
	State& s = state();
	if (id.GetIndex() < s.userDataById.size()) {
		s.userDataById[id.GetIndex()] = data;
	}
}

uint64_t recalledData(const JPH::BodyID& id) {
	State& s = state();
	return id.GetIndex() < s.userDataById.size() ? s.userDataById[id.GetIndex()] : 0;
}

JPH::Quat toJolt(Vector3 euler) {
	GTAQuat rotation(euler);
	return JPH::Quat(-rotation.q.x, -rotation.q.y, -rotation.q.z, rotation.q.w).Normalized();
}

float wrapDegrees(float angle) {
	angle = glm::mod(angle, 360.0f);
	return angle < 360.0f ? angle : 0.0f;
}

Vector3 toEuler(JPH::QuatArg rotation) {
	Vector3 euler = GTAQuat(rotation.GetW(), -rotation.GetX(), -rotation.GetY(), -rotation.GetZ()).ToEuler();
	return Vector3(wrapDegrees(euler.x), wrapDegrees(euler.y), wrapDegrees(euler.z));
}

Vector3 toTilt(JPH::QuatArg rotation) {
	JPH::Mat44 turn = JPH::Mat44::sRotation(rotation);
	float side = std::clamp(turn(0, 2), -1.0f, 1.0f);
	bool locked = std::abs(side) > 0.99999f;
	float x = locked ? std::atan2(turn(2, 1), turn(1, 1)) : std::atan2(-turn(1, 2), turn(2, 2));
	float z = locked ? 0.0f : std::atan2(-turn(0, 1), turn(0, 0));
	return Vector3(wrapDegrees(glm::degrees(x)), wrapDegrees(glm::degrees(std::asin(side))), wrapDegrees(glm::degrees(z)));
}

const JPH::PhysicsMaterial* surfaceMaterial(uint8_t surface) {
	return &surfaceMaterials[surface];
}

uint8_t surfaceOf(const JPH::PhysicsMaterial* material) {
	uintptr_t address = reinterpret_cast<uintptr_t>(material);
	uintptr_t first = reinterpret_cast<uintptr_t>(&surfaceMaterials[0]);
	if (address < first || address >= first + sizeof surfaceMaterials) {
		return 0;
	}
	return uint8_t(static_cast<const SurfaceMaterial*>(material) - surfaceMaterials);
}

void startWorld(int maxBodies) {
	State& s = state();
	JPH::RegisterDefaultAllocator();
	JPH::Trace = trace;
	JPH::Factory::sInstance = new JPH::Factory();
	JPH::RegisterTypes();
	s.temp = std::make_unique<JPH::TempAllocatorImplWithMallocFallback>(32 * 1024 * 1024);
	s.jobs = std::make_unique<JPH::JobSystemThreadPool>(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, std::max(s.settings.threads, 0));
	s.worlds = new WorldFilter();
	s.userDataById.assign(size_t(maxBodies), 0);
	s.bodyContexts.assign(size_t(maxBodies), Context());
	s.system = std::make_unique<JPH::PhysicsSystem>();
	s.system->Init(JPH::uint(maxBodies), 0, 65536, 20480, broadPhaseLayers, layerBroadPhaseFilter, layerPairFilter);
	s.system->SetGravity(JPH::Vec3(0.0f, 0.0f, -StandardGravity));
	JPH::PhysicsSettings settings;
	settings.mMinVelocityForRestitution = s.settings.bounceSpeed;
	settings.mSpeculativeContactDistance = s.settings.contactDistance;
	settings.mUseBodyPairContactCache = s.settings.contactCache;
	settings.mBodyPairCacheCosMaxDeltaRotationDiv2 = std::cos(0.5f * SameTurn);
	s.system->SetPhysicsSettings(settings);
	s.system->SetCombineRestitution(multiplyBounce);
}

void stopWorld() {
	State& s = state();
	s.columns.clear();
	s.system.reset();
	s.jobs.reset();
	s.temp.reset();
	s.staticShapes.clear();
	s.dynamicShapes.clear();
	s.vehicleShapes.clear();
	s.roomyShapes.clear();
	s.playerShape = nullptr;
	s.worlds = nullptr;
	JPH::UnregisterTypes();
	delete JPH::Factory::sInstance;
	JPH::Factory::sInstance = nullptr;
}

/**
 * Gives the panes the game breaks as glass the surface GLASS. Their collision says DEFAULT or even
 * concrete, and only the flags of their line in the .ide files tell them apart from a wall.
 */
void glazePanes() {
	State& s = state();
	auto glass = std::find_if(s.surfaces.begin(), s.surfaces.end(), [](const Surface& surface) { return surface.name == "GLASS"; });
	if (glass == s.surfaces.end()) {
		return;
	}
	uint8_t pane = uint8_t(glass - s.surfaces.begin());
	auto glaze = [pane](uint8_t& material) {
		if ((materialFlags(material) & MaterialGlass) == 0) {
			material = pane;
		}
	};
	for (int modelid : { 1649, 1651, 3034, 3850, 3851, 3857, 3858, 3859, 19325, 19466 }) {
		auto found = s.models.find(modelid);
		if (found == s.models.end()) {
			continue;
		}
		for (Face& face : found->second.faces) {
			glaze(face.material);
		}
		for (Box& box : found->second.boxes) {
			glaze(box.material);
		}
	}
}

bool loadDatabase(const std::string& path) {
	State& s = state();
	Database database;
	if (!readDatabase(path, database)) {
		return false;
	}
	s.colAndreas = database.colAndreas;
	s.models = std::move(database.models);
	s.placements = std::move(database.placements);
	s.surfaces = std::move(database.surfaces);
	s.waters = std::move(database.waters);
	s.hulls = std::move(database.hulls);
	glazePanes();
	indexWater();
	loadWalkNodes(database.walks);
	loadRoutes(std::move(database.roads), std::move(database.walks));
	return true;
}

int buildMap() {
	State& s = state();
	buildPlacedShapes();
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	std::vector<JPH::BodyID> created;
	created.reserve(s.placements.size());
	s.placementBodies.assign(s.placements.size(), JPH::BodyID());
	s.placementRemoved.assign(s.placements.size(), 0);
	s.placementHidden.assign(s.placements.size(), 0);
	s.removals.clear();
	for (uint32_t index = 0; index != uint32_t(s.placements.size()); ++index) {
		const Placement& placement = s.placements[index];
		JPH::ShapeRefC shape = staticShape(placement.modelid);
		if (shape == nullptr) {
			continue;
		}
		JPH::Quat rotation = JPH::Quat(placement.qx, placement.qy, placement.qz, -placement.qw).Normalized();
		JPH::BodyCreationSettings settings(shape, JPH::RVec3(placement.x, placement.y, placement.z), rotation, JPH::EMotionType::Static, MapLayer);
		settings.mUserData = userData(Kind::Map, placement.modelid);
		settings.mRestitution = 1.0f;
		settings.mCollisionGroup = JPH::CollisionGroup(s.worlds, MapGroup | index, (uint32_t(Kind::Map) << 8) | CollideAll);
		JPH::Body* body = bodies.CreateBody(settings);
		if (body == nullptr) {
			break;
		}
		rememberBody(body->GetID(), settings.mUserData);
		created.push_back(body->GetID());
		s.placementBodies[index] = body->GetID();
	}
	if (!created.empty()) {
		JPH::BodyInterface::AddState add = bodies.AddBodiesPrepare(created.data(), int(created.size()));
		bodies.AddBodiesFinalize(created.data(), int(created.size()), add, JPH::EActivation::DontActivate);
		s.system->OptimizeBroadPhase();
	}
	s.mapBodies = int(created.size());
	return s.mapBodies;
}

void indexMap() {
	State& s = state();
	std::vector<Columns::Piece> pieces(s.placements.size());
	for (size_t index = 0; index != s.placements.size(); ++index) {
		if (index < s.placementBodies.size() && !s.placementBodies[index].IsInvalid()) {
			pieces[index] = { findModel(s.placements[index].modelid), s.placements[index] };
		}
	}
	s.columns.build(std::move(pieces));
}

JPH::ShapeRefC staticShape(int modelid) {
	State& s = state();
	auto cached = s.staticShapes.find(modelid);
	if (cached != s.staticShapes.end()) {
		return cached->second;
	}
	const Model* model = findModel(modelid);
	if (model == nullptr) {
		return nullptr;
	}
	JPH::ShapeRefC shape = buildStatic(*model);
	s.staticShapes.emplace(modelid, shape);
	return shape;
}

JPH::ShapeRefC dynamicShape(int modelid) {
	State& s = state();
	auto cached = s.dynamicShapes.find(modelid);
	if (cached != s.dynamicShapes.end()) {
		return cached->second;
	}
	const Model* model = findModel(modelid);
	const ModelSettings* settings = findModelSettings(modelid);
	JPH::ShapeRefC shape;
	if (settings != nullptr && settings->shape != ModelShape::Collision) {
		shape = buildDescribed(*settings, model == nullptr ? 0 : firstSurface(*model));
	} else if (model != nullptr) {
		shape = buildDynamic(*model);
	} else {
		return nullptr;
	}
	s.dynamicShapes.emplace(modelid, shape);
	return shape;
}

}
