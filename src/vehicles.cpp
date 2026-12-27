#include "physics.hpp"
#include "vehicledata.hpp"
#include "vehicleshapes.hpp"

#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseQuery.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>

#include <Server/Components/Vehicles/vehicle_models.hpp>

#include <algorithm>
#include <cmath>

namespace physics {

namespace {

/**
 * What a search for vehicles widens by beyond how far the bodies of vehicles may be from the places
 * the server has for them.
 */
constexpr float LeadSlack = 1.0f;
constexpr float StillVehicle = 0.01f;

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
	s.vehicleSeenAt[vehicleid] = s.now;
	s.vehicleMoving[vehicleid] = 0;
	wakeAround(id);
}

}

const A3D::VehicleTraits* vehicleTraits(int modelid) {
	int index = modelid - 400;
	return index >= 0 && index < int(VehicleTraitsTable.size()) && VehicleTraitsTable[size_t(index)].height > 0.0f ? &VehicleTraitsTable[size_t(index)] : nullptr;
}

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
		shape = boxShape(JPH::Vec3(size.x, size.y, size.z) * 0.5f, SurfaceCar);
	}
	s.vehicleShapes.emplace(model, shape);
	return shape;
}

JPH::Quat vehicleRotation(const glm::quat& rotation) {
	JPH::Quat quat(-rotation.x, -rotation.y, -rotation.z, rotation.w);
	float length = quat.LengthSq();
	return length > 0.0f && finite(length) ? quat.Normalized() : JPH::Quat::sIdentity();
}

void updateVehicles(float elapsed) {
	State& s = state();
	if (!host::hasVehicles() || !s.settings.vehicles) {
		return;
	}
	const std::vector<host::VehicleView>& vehicles = host::vehicles(true);
	float fastestSquared = 0.0f;
	s.vehicleBehind = 0.0f;
	s.bodilessVehicles.clear();
	for (const host::VehicleView& vehicle : vehicles) {
		int vehicleid = vehicle.id;
		if (vehicleid >= int(s.vehicleBodies.size())) {
			s.vehicleBodies.resize(vehicleid + 1);
			s.vehicleModels.resize(vehicleid + 1, -1);
			s.vehicleWorlds.resize(vehicleid + 1, -1);
			s.vehicleInteriors.resize(vehicleid + 1, -1);
			s.vehiclePositions.resize(vehicleid + 1);
			s.vehicleRotations.resize(vehicleid + 1);
			s.vehicleSeenAt.resize(vehicleid + 1, 0.0);
			s.vehiclePace.resize(vehicleid + 1);
			s.vehicleMoving.resize(vehicleid + 1, 0);
			s.vehicleNear.resize(vehicleid + 1, 1);
		}
		int model = vehicle.model;
		int world = vehicle.world;
		int interior = vehicle.interior;
		JPH::BodyID& id = s.vehicleBodies[vehicleid];
		if (!id.IsInvalid() && (s.vehicleModels[vehicleid] != model || s.vehicleWorlds[vehicleid] != world || s.vehicleInteriors[vehicleid] != interior)) {
			removeVehicle(vehicleid);
		}
		Vector3 position = vehicle.position;
		const glm::quat& synced = vehicle.rotation;
		Vector3 velocity = metresPerSecond(vehicle.velocity);
		fastestSquared = std::max(fastestSquared, glm::dot(velocity, velocity));
		if (id.IsInvalid()) {
			JPH::ShapeRefC shape = vehicleShape(model);
			if (shape != nullptr && placeable(position)) {
				createVehicleBody(vehicleid, shape, model, position, vehicleRotation(synced), world, interior);
				s.vehicleRotations[vehicleid] = synced;
			}
			if (id.IsInvalid()) {
				s.bodilessVehicles.push_back(vehicleid);
			}
			continue;
		}
		bool fresh = position != s.vehiclePositions[vehicleid] || synced != s.vehicleRotations[vehicleid];
		if (fresh && !placeable(position)) {
			removeVehicle(vehicleid);
			s.bodilessVehicles.push_back(vehicleid);
			continue;
		}
		bool wasNear = s.vehicleNear[vehicleid] != 0;
		bool pushes = livelyNear(position, world, interior, s.vehicleNear[vehicleid]) || holds(id);
		if (fresh) {
			if (pushes) {
				double time = s.now - s.vehicleSeenAt[vehicleid];
				s.vehiclePace[vehicleid].speed = paceBetween(s.vehiclePositions[vehicleid], position, time);
				s.vehiclePace[vehicleid].turn = turnBetween(vehicleRotation(s.vehicleRotations[vehicleid]), vehicleRotation(synced), time);
			}
			s.vehiclePositions[vehicleid] = position;
			s.vehicleRotations[vehicleid] = synced;
			s.vehicleSeenAt[vehicleid] = s.now;
		}
		if (!pushes) {
			if (fresh || s.vehicleMoving[vehicleid] != 0) {
				s.vehicleMoving[vehicleid] = 0;
				placeBody(id, JPH::RVec3(position.x, position.y, position.z), vehicleRotation(synced), wasNear);
			}
			continue;
		}
		if (!wasNear) {
			wakeAround(id);
		}
		double since = s.now - s.vehicleSeenAt[vehicleid];
		float speed = glm::length(velocity);
		bool still = !fresh && (since >= SyncLead || speed < StillVehicle);
		if (still && s.vehicleMoving[vehicleid] == 0) {
			continue;
		}
		Pace pace = s.vehiclePace[vehicleid];
		pace.speed = std::max(pace.speed, speed);
		float behind = followBody(id, carriedPosition(position, velocity, since), vehicleRotation(synced), pace, elapsed, still, s.vehicleMoving[vehicleid]);
		s.vehicleBehind = std::max(s.vehicleBehind, behind);
	}
	s.vehicleSpeed = std::sqrt(fastestSquared);
	s.vehiclesReadAt = std::chrono::steady_clock::now();
}

void addVehicle(int vehicleid) {
	State& s = state();
	if (std::find(s.bodilessVehicles.begin(), s.bodilessVehicles.end(), vehicleid) == s.bodilessVehicles.end()) {
		s.bodilessVehicles.push_back(vehicleid);
	}
}

void vehiclesAround(Vector3 centre, float radius, std::vector<int>& vehicles) {
	State& s = state();
	vehicles.clear();
	host::readVehicles();
	if (!s.settings.vehicles || s.system == nullptr) {
		for (const host::VehicleView& vehicle : host::vehicles()) {
			vehicles.push_back(vehicle.id);
		}
		return;
	}
	float since = std::chrono::duration<float>(std::chrono::steady_clock::now() - s.vehiclesReadAt).count();
	float lead = s.vehicleSpeed * (float(SyncLead) + since) + s.vehicleBehind + LeadSlack;
	JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> collector;
	s.system->GetBroadPhaseQuery().CollideSphere(JPH::Vec3(centre.x, centre.y, centre.z), radius + lead, collector, onlyMoving(), onlyPlayerLayer());
	for (const JPH::BodyID& id : collector.mHits) {
		uint64_t data = recalledData(id);
		int vehicleid = indexOf(data);
		if (kindOf(data) == Kind::Vehicle && vehicleid >= 0 && vehicleid < int(s.vehicleBodies.size()) && s.vehicleBodies[size_t(vehicleid)] == id) {
			vehicles.push_back(vehicleid);
		}
	}
	vehicles.insert(vehicles.end(), s.bodilessVehicles.begin(), s.bodilessVehicles.end());
	std::sort(vehicles.begin(), vehicles.end());
	vehicles.erase(std::unique(vehicles.begin(), vehicles.end()), vehicles.end());
}

void removeVehicle(int vehicleid) {
	State& s = state();
	s.bodilessVehicles.erase(std::remove(s.bodilessVehicles.begin(), s.bodilessVehicles.end(), vehicleid), s.bodilessVehicles.end());
	if (vehicleid < 0 || vehicleid >= int(s.vehicleBodies.size()) || s.vehicleBodies[vehicleid].IsInvalid()) {
		return;
	}
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	if (holds(s.vehicleBodies[vehicleid])) {
		loosenJoints(s.vehicleBodies[vehicleid]);
	}
	wakeAround(s.vehicleBodies[vehicleid]);
	bodies.RemoveBody(s.vehicleBodies[vehicleid]);
	bodies.DestroyBody(s.vehicleBodies[vehicleid]);
	rememberBody(s.vehicleBodies[vehicleid], 0);
	s.vehicleBodies[vehicleid] = JPH::BodyID();
	s.vehicleModels[vehicleid] = -1;
	s.vehicleWorlds[vehicleid] = -1;
	s.vehicleInteriors[vehicleid] = -1;
}

}
