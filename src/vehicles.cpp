#include "physics.hpp"

#include <glm/gtc/type_ptr.hpp>

#include <Server/Components/Vehicles/vehicle_models.hpp>

#include <algorithm>
#include <cmath>

namespace physics {

namespace {

constexpr float VehicleTeleport = 30.0f;
constexpr float StillVehicle = 0.01f;
constexpr float ThereSquared = 0.000001f;

RustShape vehicleShape(int model) {
	State& s = state();
	auto found = s.vehicleShapes.find(model);
	if (found != s.vehicleShapes.end()) {
		return found->second;
	}
	Vector3 size;
	RustShape shape = NoShape;
	if (Impl::getVehicleModelInfo(model, VehicleModelInfo_Size, size) && size.x > 0.0f && size.y > 0.0f && size.z > 0.0f) {
		float centre[3]{ 0.0f, 0.0f, 0.0f };
		shape = a3d_rust_box_shape(s.engine, glm::value_ptr(size), centre, SurfaceCar);
	}
	s.vehicleShapes.emplace(model, shape);
	return shape;
}

void createVehicleBody(int vehicleid, RustShape shape, int model, Vector3 position, const glm::quat& rotation, int world, int interior) {
	State& s = state();
	RustBodyFields fields = bodyFields(Kind::Vehicle, vehicleid, shape, Motion::Kinematic, Layer::Player, position, rotation, world, interior);
	fields.restitution = 1.0f;
	s.vehicleBodies[vehicleid] = a3d_rust_add_body(s.engine, &fields);
	s.vehicleModels[vehicleid] = model;
	s.vehicleWorlds[vehicleid] = world;
	s.vehicleInteriors[vehicleid] = interior;
	s.vehiclePositions[vehicleid] = position;
	s.vehicleMoving[vehicleid] = 0;
}

}

glm::quat vehicleRotation(const GTAQuat& rotation) {
	glm::quat quat(rotation.q.w, -rotation.q.x, -rotation.q.y, -rotation.q.z);
	return glm::dot(quat, quat) > 0.0f ? glm::normalize(quat) : NoTurn;
}

void updateVehicles() {
	State& s = state();
	if (s.vehicles == nullptr || !s.settings.vehicles) {
		return;
	}
	for (IVehicle* vehicle : *s.vehicles) {
		int vehicleid = vehicle->getID();
		if (vehicleid >= int(s.vehicleBodies.size())) {
			s.vehicleBodies.resize(vehicleid + 1, NoBody);
			s.vehicleModels.resize(vehicleid + 1, -1);
			s.vehicleWorlds.resize(vehicleid + 1, -1);
			s.vehicleInteriors.resize(vehicleid + 1, -1);
			s.vehiclePositions.resize(vehicleid + 1);
			s.vehicleRotations.resize(vehicleid + 1);
			s.vehicleSeenAt.resize(vehicleid + 1, 0.0);
			s.vehicleMoving.resize(vehicleid + 1, 0);
		}
		int model = vehicle->getModel();
		int world = vehicle->getVirtualWorld();
		int interior = vehicle->getInterior();
		RustBody& id = s.vehicleBodies[vehicleid];
		if (id != NoBody && (s.vehicleModels[vehicleid] != model || s.vehicleWorlds[vehicleid] != world || s.vehicleInteriors[vehicleid] != interior)) {
			removeVehicle(vehicleid);
		}
		Vector3 position = vehicle->getPosition();
		GTAQuat synced = vehicle->getRotation();
		if (id == NoBody) {
			RustShape shape = vehicleShape(model);
			if (shape != NoShape) {
				createVehicleBody(vehicleid, shape, model, position, vehicleRotation(synced), world, interior);
				s.vehicleRotations[vehicleid] = synced.q;
				s.vehicleSeenAt[vehicleid] = s.now;
			}
			continue;
		}
		bool fresh = position != s.vehiclePositions[vehicleid] || synced.q != s.vehicleRotations[vehicleid];
		if (fresh) {
			float distance = glm::distance(position, s.vehiclePositions[vehicleid]);
			s.vehiclePositions[vehicleid] = position;
			s.vehicleRotations[vehicleid] = synced.q;
			s.vehicleSeenAt[vehicleid] = s.now;
			if (distance > VehicleTeleport) {
				s.vehicleMoving[vehicleid] = 0;
				setBodyPose(id, position, vehicleRotation(synced), false);
				continue;
			}
		}
		double since = s.now - s.vehicleSeenAt[vehicleid];
		Vector3 velocity = vehicle->getVelocity();
		Vector3 target = carriedPosition(position, velocity, since);
		if (!fresh && (since >= SyncLead || glm::length(velocity) * GameVelocity < StillVehicle)) {
			if (s.vehicleMoving[vehicleid] == 0) {
				continue;
			}
			Vector3 away = bodyPosition(id) - target;
			bool there = glm::dot(away, away) < ThereSquared;
			moveKinematic(id, target, vehicleRotation(synced));
			s.vehicleMoving[vehicleid] = there ? 0 : 1;
			continue;
		}
		s.vehicleMoving[vehicleid] = 1;
		moveKinematic(id, target, vehicleRotation(synced));
	}
}

void removeVehicle(int vehicleid) {
	State& s = state();
	if (vehicleid < 0 || vehicleid >= int(s.vehicleBodies.size()) || s.vehicleBodies[vehicleid] == NoBody) {
		return;
	}
	a3d_rust_remove_body(s.engine, s.vehicleBodies[vehicleid]);
	s.vehicleBodies[vehicleid] = NoBody;
	s.vehicleModels[vehicleid] = -1;
	s.vehicleWorlds[vehicleid] = -1;
	s.vehicleInteriors[vehicleid] = -1;
}

}
