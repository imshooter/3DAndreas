#include "physics.hpp"
#include "vehicledata.hpp"
#include "vehicleshapes.hpp"

#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>

#include <Server/Components/Vehicles/vehicle_models.hpp>

#include <algorithm>
#include <cmath>

namespace physics {

namespace {

constexpr float VehicleTeleport = 30.0f;
constexpr float StillVehicle = 0.01f;
constexpr float ThereSquared = 0.000001f;

/**
 * The shape of a vehicle model: the convex hull of its collision in the game, or the box of its size in
 * open.mp, which is larger and as tall from end to end, for a model with no collision.
 */
JPH::ShapeRefC vehicleShape(int model) {
	State& s = state();
	auto found = s.vehicleShapes.find(model);
	if (found != s.vehicleShapes.end()) {
		return found->second;
	}
	int index = model - 400;
	Vector3 size;
	JPH::ShapeRefC shape;
	if (index >= 0 && index < int(VehicleShapeStarts.size()) - 1 && VehicleShapeStarts[size_t(index) + 1] - VehicleShapeStarts[size_t(index)] >= 4) {
		JPH::Array<JPH::Vec3> points;
		for (size_t i = VehicleShapeStarts[size_t(index)]; i != VehicleShapeStarts[size_t(index) + 1]; ++i) {
			points.push_back(JPH::Vec3(float(VehicleShapePoints[i][0]), float(VehicleShapePoints[i][1]), float(VehicleShapePoints[i][2])) * 0.01f);
		}
		JPH::ConvexHullShapeSettings settings(points, JPH::cDefaultConvexRadius, surfaceMaterial(SurfaceCar));
		JPH::ShapeSettings::ShapeResult result = settings.Create();
		if (result.IsValid()) {
			shape = result.Get();
		}
	}
	if (shape == nullptr && Impl::getVehicleModelInfo(model, VehicleModelInfo_Size, size) && size.x > 0.0f && size.y > 0.0f && size.z > 0.0f) {
		JPH::Vec3 half(size.x * 0.5f, size.y * 0.5f, size.z * 0.5f);
		shape = new JPH::BoxShape(half, std::min(JPH::cDefaultConvexRadius, half.ReduceMin()), surfaceMaterial(SurfaceCar));
	}
	s.vehicleShapes.emplace(model, shape);
	return shape;
}

void createVehicleBody(int vehicleid, const JPH::Shape* shape, int model, Vector3 position, JPH::QuatArg rotation, int world, int interior) {
	State& s = state();
	JPH::BodyCreationSettings settings(shape, JPH::RVec3(position.x, position.y, position.z), rotation, JPH::EMotionType::Kinematic, playerLayer());
	settings.mUserData = userData(Kind::Vehicle, vehicleid);
	settings.mRestitution = 1.0f;
	JPH::BodyID id = addBody(settings, world, interior, JPH::EActivation::DontActivate);
	s.vehicleBodies[vehicleid] = id;
	s.vehicleModels[vehicleid] = model;
	s.vehicleWorlds[vehicleid] = world;
	s.vehicleInteriors[vehicleid] = interior;
	s.vehiclePositions[vehicleid] = position;
	s.vehicleMoving[vehicleid] = 0;
}

}

const A3D::VehicleTraits* vehicleTraits(int modelid) {
	int index = modelid - 400;
	return index >= 0 && index < int(VehicleTraitsTable.size()) && VehicleTraitsTable[size_t(index)].height > 0.0f ? &VehicleTraitsTable[size_t(index)] : nullptr;
}

JPH::Quat vehicleRotation(const GTAQuat& rotation) {
	JPH::Quat quat(-rotation.q.x, -rotation.q.y, -rotation.q.z, rotation.q.w);
	return quat.LengthSq() > 0.0f ? quat.Normalized() : JPH::Quat::sIdentity();
}

void updateVehicles(float elapsed) {
	State& s = state();
	if (s.vehicles == nullptr || !s.settings.vehicles) {
		return;
	}
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	for (IVehicle* vehicle : *s.vehicles) {
		int vehicleid = vehicle->getID();
		if (vehicleid >= int(s.vehicleBodies.size())) {
			s.vehicleBodies.resize(vehicleid + 1);
			s.vehicleModels.resize(vehicleid + 1, -1);
			s.vehicleWorlds.resize(vehicleid + 1, -1);
			s.vehicleInteriors.resize(vehicleid + 1, -1);
			s.vehiclePositions.resize(vehicleid + 1);
			s.vehicleRotations.resize(vehicleid + 1);
			s.vehicleSeenAt.resize(vehicleid + 1, 0.0);
			s.vehicleMoving.resize(vehicleid + 1, 0);
			s.vehicleNear.resize(vehicleid + 1, 1);
		}
		int model = vehicle->getModel();
		int world = vehicle->getVirtualWorld();
		int interior = vehicle->getInterior();
		JPH::BodyID& id = s.vehicleBodies[vehicleid];
		if (!id.IsInvalid() && (s.vehicleModels[vehicleid] != model || s.vehicleWorlds[vehicleid] != world || s.vehicleInteriors[vehicleid] != interior)) {
			removeVehicle(vehicleid);
		}
		Vector3 position = vehicle->getPosition();
		GTAQuat synced = vehicle->getRotation();
		if (id.IsInvalid()) {
			JPH::ShapeRefC shape = vehicleShape(model);
			if (shape != nullptr) {
				createVehicleBody(vehicleid, shape, model, position, vehicleRotation(synced), world, interior);
				s.vehicleRotations[vehicleid] = synced.q;
				s.vehicleSeenAt[vehicleid] = s.now;
			}
			continue;
		}
		bool fresh = position != s.vehiclePositions[vehicleid] || synced.q != s.vehicleRotations[vehicleid];
		if (!livelyNear(position, world, interior, s.vehicleNear[vehicleid])) {
			if (fresh || s.vehicleMoving[vehicleid] != 0) {
				s.vehiclePositions[vehicleid] = position;
				s.vehicleRotations[vehicleid] = synced.q;
				s.vehicleSeenAt[vehicleid] = s.now;
				s.vehicleMoving[vehicleid] = 0;
				bodies.SetLinearAndAngularVelocity(id, JPH::Vec3::sZero(), JPH::Vec3::sZero());
				bodies.DeactivateBody(id);
				bodies.SetPositionAndRotation(id, JPH::RVec3(position.x, position.y, position.z), vehicleRotation(synced), JPH::EActivation::DontActivate);
			}
			continue;
		}
		if (fresh) {
			float distance = glm::distance(position, s.vehiclePositions[vehicleid]);
			s.vehiclePositions[vehicleid] = position;
			s.vehicleRotations[vehicleid] = synced.q;
			s.vehicleSeenAt[vehicleid] = s.now;
			if (distance > VehicleTeleport) {
				s.vehicleMoving[vehicleid] = 0;
				bodies.SetPositionAndRotation(id, JPH::RVec3(position.x, position.y, position.z), vehicleRotation(synced), JPH::EActivation::DontActivate);
				continue;
			}
		}
		double since = s.now - s.vehicleSeenAt[vehicleid];
		Vector3 velocity = vehicle->getVelocity();
		JPH::RVec3 target = carriedPosition(position, velocity, since);

		if (!fresh && (since >= SyncLead || glm::length(velocity) * GameVelocity < StillVehicle)) {
			if (s.vehicleMoving[vehicleid] == 0) {
				continue;
			}
			bool there = (bodies.GetPosition(id) - target).LengthSq() < ThereSquared;
			bodies.MoveKinematic(id, target, vehicleRotation(synced), elapsed);
			s.vehicleMoving[vehicleid] = there ? 0 : 1;
			continue;
		}
		s.vehicleMoving[vehicleid] = 1;
		bodies.MoveKinematic(id, target, vehicleRotation(synced), elapsed);
	}
}

void removeVehicle(int vehicleid) {
	State& s = state();
	if (vehicleid < 0 || vehicleid >= int(s.vehicleBodies.size()) || s.vehicleBodies[vehicleid].IsInvalid()) {
		return;
	}
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	bodies.RemoveBody(s.vehicleBodies[vehicleid]);
	bodies.DestroyBody(s.vehicleBodies[vehicleid]);
	rememberBody(s.vehicleBodies[vehicleid], 0);
	s.vehicleBodies[vehicleid] = JPH::BodyID();
	s.vehicleModels[vehicleid] = -1;
	s.vehicleWorlds[vehicleid] = -1;
	s.vehicleInteriors[vehicleid] = -1;
}

}
