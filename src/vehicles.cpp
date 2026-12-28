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

/**
 * What throws or pushes an object loses that much speed itself, by what both weigh. Its driver feels it
 * once it comes to `FeltKnock` metres a second, less what `DragTime` seconds make up for. What they send
 * shows a loss of `PlainKnock` within `KnockTime` seconds and their ping. A lesser one drowns in what their
 * engine does, and is taken to have come to them after `AnswerTime`. The car crumples as in the game, which
 * takes `Crumple` times as much from it as it gives to what it hits, but never throws it back for that.
 */
constexpr float FeltKnock = 1.0f;
constexpr float Crumple = 1.75f;
constexpr float PlainKnock = 3.0f;
constexpr float DragTime = 0.2f;
constexpr double KnockTime = 0.3;
constexpr double AnswerTime = 0.06;
constexpr float UnknownMass = 1500.0f;

/**
 * The body of a car gives, so what it hits leaves it with half its bounce.
 */
constexpr float VehicleBounce = 0.5f;

float vehicleMass(int modelid) {
	int index = modelid - 400;
	return index >= 0 && index < int(VehicleMassTable.size()) ? float(VehicleMassTable[size_t(index)]) : UnknownMass;
}

void createVehicleBody(int vehicleid, const JPH::Shape* shape, int model, Vector3 position, JPH::QuatArg rotation, int world, int interior) {
	State& s = state();
	JPH::BodyCreationSettings settings(shape, JPH::RVec3(position.x, position.y, position.z), rotation, JPH::EMotionType::Kinematic, playerLayer());
	settings.mUserData = userData(Kind::Vehicle, vehicleid);
	settings.mRestitution = VehicleBounce;
	settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
	settings.mMassPropertiesOverride.mMass = vehicleMass(model);
	settings.mGravityFactor = 0.0f;
	settings.mLinearDamping = 0.0f;
	settings.mAngularDamping = 0.0f;
	JPH::BodyID id = addBody(settings, world, interior, JPH::EActivation::DontActivate);
	s.vehicleBodies[vehicleid] = id;
	s.vehicleModels[vehicleid] = model;
	s.vehicleWorlds[vehicleid] = world;
	s.vehicleInteriors[vehicleid] = interior;
	s.vehiclePositions[vehicleid] = position;
	s.vehicleSeenAt[vehicleid] = s.now;
	s.vehicleMoving[vehicleid] = 0;
	s.vehicleKnocks[vehicleid] = Knock();
	wakeAround(id);
}

/**
 * Has a vehicle that would run into an object within the next step start it against that one, at the
 * speed it really goes. It would be half a metre into it otherwise, and strike it any way but ahead.
 */
void closeUp(const JPH::BodyID& id, Context around, Vector3 velocity, float elapsed) {
	JPH::BodyInterface& bodies = state().system->GetBodyInterface();
	JPH::Vec3 way = bodies.GetLinearVelocity(id) * elapsed;
	JPH::BodyID met;
	float free = freeWay(bodies.GetShape(id), bodies.GetWorldTransform(id), way, QueryFilter(around.world, CollideObjects, around.interior, id), onlyMoving(), &met);
	if (free < 1.0f && (way - bodies.GetLinearVelocity(met) * elapsed).Dot(way) > free * way.LengthSq()) {
		bodies.SetPosition(id, bodies.GetPosition(id) + way * free, JPH::EActivation::DontActivate);
		bodies.SetLinearVelocity(id, JPH::Vec3(velocity.x, velocity.y, velocity.z));
	}
}

/**
 * Whether the driver of a vehicle still goes on as if it had hit nothing.
 */
bool unfelt(Knock& knock, Vector3 velocity) {
	float whole = glm::dot(knock.change, knock.change);
	if (state().now >= knock.until || (whole > PlainKnock * PlainKnock && glm::dot(velocity - knock.before, knock.change) > 0.5f * whole)) {
		knock.until = 0.0;
	}
	return knock.until > 0.0;
}

/**
 * Tells the driver of a vehicle what it hits and pushes leaves of its speed.
 */
void knockBack(const Loose& loose, JPH::RVec3Arg place, JPH::Vec3Arg velocity) {
	State& s = state();
	Knock& knock = s.vehicleKnocks[size_t(loose.vehicleid)];
	JPH::Vec3 lost = velocity - loose.velocity;
	knock.drag = knock.drag * (1.0f - 1.0f / (DragTime * s.settings.rate)) + Vector3(lost.GetX(), lost.GetY(), 0.0f);
	host::VehicleView vehicle;
	if (glm::length(knock.drag) < FeltKnock || !host::vehicle(loose.vehicleid, vehicle, true) || vehicle.driver < 0) {
		return;
	}
	Vector3 before = knock.until > 0.0 ? knock.before + knock.change : metresPerSecond(vehicle.velocity);
	if (glm::length(before) < PushSpeed) {
		return;
	}
	Vector3 change = knock.drag;
	if (lost.Length() >= FeltKnock) {
		float whole = glm::length(change);
		change *= std::clamp(-glm::dot(before, change) / (whole * whole), 1.0f, Crumple);
	}
	double answer = host::ping(vehicle.driver) + (glm::length(change) > PlainKnock ? KnockTime : AnswerTime);
	knock = { before, change, Vector3(0.0f), place, s.now, s.now + answer };
	host::setVehicleVelocity(loose.vehicleid, (before + change) / GameVelocity);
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
			s.vehicleKnocks.resize(vehicleid + 1);
			s.vehicleDrivers.resize(vehicleid + 1, -1);
		}
		s.vehicleDrivers[vehicleid] = vehicle.driver;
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
		Knock& knock = s.vehicleKnocks[vehicleid];
		bool knocked = unfelt(knock, velocity);
		fastestSquared = std::max(fastestSquared, glm::dot(velocity, velocity));
		if (s.lookOut && (vehicle.driver >= 0 || glm::length(velocity) > StillVehicle)) {
			giveWay(vehicle, knocked ? knock.before + knock.change : velocity);
		}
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
		JPH::RVec3 target = carriedPosition(position, velocity, since, vehicle.driver >= 0 ? leadOf(vehicle.driver) : 0.0f);
		if (knocked) {
			target = knock.place + toJoltPoint((knock.before + knock.change) * float(s.now - knock.at));
		}
		if (!wasNear && !holds(id)) {
			placeBody(id, target, vehicleRotation(synced), false);
		}
		float behind = followBody(id, target, vehicleRotation(synced), pace, elapsed, still, s.vehicleMoving[vehicleid]);
		s.vehicleBehind = std::max(s.vehicleBehind, behind);
		if (vehicle.driver >= 0 && s.vehicleMoving[vehicleid] != 0 && !holds(id)) {
			JPH::BodyInterface& bodies = s.system->GetBodyInterface();
			closeUp(id, { world, interior }, knocked ? knock.before + knock.change : velocity, elapsed);
			s.looseVehicles.push_back({ vehicleid, bodies.GetLinearVelocity(id) });
			bodies.SetMotionType(id, JPH::EMotionType::Dynamic, JPH::EActivation::DontActivate);
		}
	}
	s.vehicleSpeed = std::sqrt(fastestSquared);
	s.vehiclesReadAt = std::chrono::steady_clock::now();
}

void settleKnocks() {
	State& s = state();
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	for (const Loose& loose : s.looseVehicles) {
		JPH::BodyID id = s.vehicleBodies[size_t(loose.vehicleid)];
		knockBack(loose, bodies.GetPosition(id), bodies.GetLinearVelocity(id));
		bodies.SetMotionType(id, JPH::EMotionType::Kinematic, JPH::EActivation::DontActivate);
	}
	s.looseVehicles.clear();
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
	float lead = s.vehicleSpeed * (float(SyncLead) + MostLead + since) + s.vehicleBehind + LeadSlack;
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
