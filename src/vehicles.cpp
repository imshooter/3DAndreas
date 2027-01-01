#include "physics.hpp"
#include "vehicledata.hpp"
#include "vehicleshapes.hpp"

#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseQuery.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>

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

/**
 * What is in the way of a vehicle leaves `Room` metres before it is reached, and `RoomTime` seconds more, as
 * nobody knows to the centimetre where its driver has it, and what they touch holds them back. So nothing comes
 * closer than `RoomBeside` metres to its sides and its top, and what it closes up to is left `RoomPace` metres a
 * second faster at most. One slower than `RoomSpeed` metres a second goes where its driver has it go by their keys.
 */
constexpr float Room = 0.08f;
constexpr float RoomTime = 0.01f;
constexpr float RoomBeside = 0.06f;
constexpr float RoomPace = 1.0f;
constexpr float RoomSpeed = 1.0f;
constexpr int KeyGas = 8;
constexpr int KeyBrake = 32;

/**
 * What lies on a vehicle or against it may hold it on the screen of its driver, however light it is. One that stays
 * slower than `RoomSpeed` for `HeldTime` seconds with the gas on goes ahead of where they have it to push that out
 * of its way, by `FreePace` metres a second up to `MostFreed`, and as slowly back.
 */
constexpr float HeldTime = 0.3f;
constexpr float FreePace = 1.0f;
constexpr float MostFreed = 0.5f;

/**
 * What a driver sends comes sooner or later by some thousandths of a second, and a body that went by that would push
 * in jolts. So it goes by how long they took to get there, and makes up for `HeardShare` of what that is off each
 * time, unless it is more than `Unsteady` seconds.
 */
constexpr double HeardShare = 0.1;
constexpr double Unsteady = 0.03;

/**
 * What weighs less than this share of a vehicle takes nothing from it.
 */
constexpr float LightShare = 0.05f;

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
 * The convex hull of the collision of a model, or `nullptr` for one without a collision. With `room` it is that many
 * metres wider on both sides and higher, and what drives on land goes straight down below its widest, to halfway
 * between its bottom and the ground: a front that leans over what it pushes, or ends above the middle of that, would
 * press it into the ground and go over it.
 */
JPH::ShapeRefC hullOf(int model, float room = 0.0f) {
	int index = model - 400;
	if (index < 0 || index >= int(VehicleShapeStarts.size()) - 1 || VehicleShapeStarts[size_t(index) + 1] - VehicleShapeStarts[size_t(index)] < 4) {
		return nullptr;
	}
	std::vector<JPH::Vec3> rooms{ JPH::Vec3::sZero() };
	if (room > 0.0f) {
		rooms = { JPH::Vec3(-room, 0.0f, 0.0f), JPH::Vec3(room, 0.0f, 0.0f), JPH::Vec3(-room, 0.0f, room), JPH::Vec3(room, 0.0f, room) };
	}
	JPH::Array<JPH::Vec3> points;
	float lowest = 0.0f;
	for (size_t i = VehicleShapeStarts[size_t(index)]; i != VehicleShapeStarts[size_t(index) + 1]; ++i) {
		JPH::Vec3 point = JPH::Vec3(float(VehicleShapePoints[i][0]), float(VehicleShapePoints[i][1]), float(VehicleShapePoints[i][2])) * 0.01f;
		for (const JPH::Vec3& aside : rooms) {
			points.push_back(point + aside);
		}
		lowest = std::min(lowest, point.GetZ());
	}
	const VehicleTraits* traits = vehicleTraits(model);
	if (room > 0.0f && traits != nullptr) {
		float foot = std::min(lowest, 0.5f * (lowest - traits->height));
		for (size_t i = 0, count = points.size(); i != count; ++i) {
			points.push_back(JPH::Vec3(points[i].GetX(), points[i].GetY(), foot));
		}
	}
	JPH::ConvexHullShapeSettings settings(points, JPH::cDefaultConvexRadius, surfaceMaterial(SurfaceCar));
	JPH::ShapeSettings::ShapeResult result = settings.Create();
	return result.IsValid() ? result.Get() : JPH::ShapeRefC();
}

/**
 * The shape of a vehicle model with `RoomBeside` around it, for one that somebody drives. Its middle stays where it
 * is, for what holds it does so from there.
 */
JPH::ShapeRefC roomyShape(int model) {
	State& s = state();
	auto found = s.roomyShapes.find(model);
	if (found != s.roomyShapes.end()) {
		return found->second;
	}
	JPH::ShapeRefC shape = vehicleShape(model);
	if (JPH::ShapeRefC wide = hullOf(model, RoomBeside)) {
		shape = new JPH::OffsetCenterOfMassShape(wide, shape->GetCenterOfMass() - wide->GetCenterOfMass());
	}
	s.roomyShapes.emplace(model, shape);
	return shape;
}

void resize(const JPH::BodyID& id, const JPH::Shape* shape) {
	JPH::BodyInterface& bodies = state().system->GetBodyInterface();
	if (bodies.GetShape(id) != shape) {
		bodies.SetShape(id, shape, false, JPH::EActivation::DontActivate);
	}
}

/**
 * What lies close together cannot make way for a vehicle that goes on by more than `PartWay` metres at once. It ends up
 * in the vehicle and then behind its body, where the driver is yet to come. So the simulation takes such a step in
 * parts, `MostParts` at most.
 */
constexpr float PartWay = 0.2f;
constexpr int MostParts = 6;

/**
 * Has a vehicle that would run into an object within the next step start it against that one, at the
 * speed it really goes. It would be half a metre into it otherwise, and strike it any way but ahead.
 */
void closeUp(const JPH::BodyID& id, Context around, Vector3 velocity, Vector3 ahead, float elapsed) {
	JPH::BodyInterface& bodies = state().system->GetBodyInterface();
	JPH::Vec3 way = bodies.GetLinearVelocity(id) * elapsed;
	JPH::BodyID met;
	float free = freeWay(bodies.GetShape(id), bodies.GetWorldTransform(id), way, QueryFilter(around.world, CollideObjects, around.interior, id), onlyMoving(), &met);
	if (free < 1.0f) {
		state().parts = std::clamp(int(std::ceil(way.Length() / PartWay)), state().parts, MostParts);
	}
	if (free < 1.0f && (way - bodies.GetLinearVelocity(met) * elapsed).Dot(way) > free * way.LengthSq()) {
		bodies.SetPosition(id, bodies.GetPosition(id) + way * free, JPH::EActivation::DontActivate);
		velocity += ahead * std::clamp(way.Length() / elapsed - glm::length(velocity), 0.0f, RoomPace);
		bodies.SetLinearVelocity(id, JPH::Vec3(velocity.x, velocity.y, velocity.z));
	}
}

void removeTail(int vehicleid) {
	State& s = state();
	JPH::BodyID& tail = s.vehicleTails[size_t(vehicleid)];
	if (!tail.IsInvalid()) {
		wakeAround(tail);
		s.system->GetBodyInterface().RemoveBody(tail);
		s.system->GetBodyInterface().DestroyBody(tail);
		rememberBody(tail, 0);
		tail = JPH::BodyID();
	}
}

/**
 * Has a vehicle be where its driver has it too, for what comes down behind its body would lie in the car they see.
 */
void trail(int vehicleid, JPH::RVec3Arg place, JPH::QuatArg facing, Pace pace, float elapsed) {
	State& s = state();
	JPH::BodyID& tail = s.vehicleTails[size_t(vehicleid)];
	if (tail.IsInvalid()) {
		JPH::BodyCreationSettings settings(roomyShape(s.vehicleModels[size_t(vehicleid)]), place, facing, JPH::EMotionType::Kinematic, playerLayer());
		settings.mUserData = userData(Kind::Tail, vehicleid);
		settings.mRestitution = VehicleBounce;
		tail = addBody(settings, s.vehicleWorlds[size_t(vehicleid)], s.vehicleInteriors[size_t(vehicleid)], JPH::EActivation::DontActivate);
	}
	if (!tail.IsInvalid()) {
		uint8_t moving = 1;
		followBody(tail, place, facing, pace, elapsed, false, moving);
	}
}

/**
 * When a driver was at a place that is a `way` from the `last` one, which they went at a `pace`, by when it was heard.
 */
double steadied(double last, double heard, Vector3 way, Vector3 pace) {
	float squared = glm::dot(pace, pace);
	if (squared < RoomSpeed * RoomSpeed) {
		return heard;
	}
	double due = last + double(glm::dot(way, pace) / squared);
	return std::abs(heard - due) < Unsteady ? due + HeardShare * (heard - due) : heard;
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

/**
 * Where to a vehicle goes or its driver has it go, `0.0` when it is to stay.
 */
Vector3 wayOf(const host::VehicleView& vehicle, Vector3 velocity) {
	float speed = glm::length(velocity);
	if (speed > RoomSpeed) {
		return velocity / speed;
	}
	host::KeysView view;
	if (vehicle.driver < 0 || !host::keys(vehicle.driver, view)) {
		return Vector3(0.0f);
	}
	float goes = float((view.keys & KeyGas) != 0) - float((view.keys & KeyBrake) != 0);
	JPH::Vec3 ahead = vehicleRotation(vehicle.rotation) * JPH::Vec3(0.0f, goes, 0.0f);
	return Vector3(ahead.GetX(), ahead.GetY(), ahead.GetZ());
}

}

const VehicleTraits* vehicleTraits(int modelid) {
	int index = modelid - 400;
	return index >= 0 && index < int(VehicleTraitsTable.size()) && VehicleTraitsTable[size_t(index)].height > 0.0f ? &VehicleTraitsTable[size_t(index)] : nullptr;
}

JPH::ShapeRefC vehicleShape(int model) {
	State& s = state();
	auto found = s.vehicleShapes.find(model);
	if (found != s.vehicleShapes.end()) {
		return found->second;
	}
	Vector3 size;
	JPH::ShapeRefC shape = hullOf(model);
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

bool isLightFor(int vehicleid, const JPH::BodyID& id) {
	const JPH::Body* object = state().system->GetBodyLockInterfaceNoLock().TryGetBody(id);
	return object != nullptr && !object->IsStatic() && object->GetMotionPropertiesUnchecked()->GetInverseMassUnchecked() * LightShare * vehicleMass(state().vehicleModels[size_t(vehicleid)]) > 1.0f;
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
	s.pushers.clear();
	// The bodies are where the step leaves them, which ends before now.
	const double moment = s.now - s.accumulator;
	for (const host::VehicleView& vehicle : vehicles) {
		int vehicleid = vehicle.id;
		if (vehicleid >= int(s.vehicleBodies.size())) {
			s.vehicleBodies.resize(vehicleid + 1);
			s.vehicleTails.resize(vehicleid + 1);
			s.vehicleModels.resize(vehicleid + 1, -1);
			s.vehicleWorlds.resize(vehicleid + 1, -1);
			s.vehicleInteriors.resize(vehicleid + 1, -1);
			s.vehiclePositions.resize(vehicleid + 1);
			s.vehicleRotations.resize(vehicleid + 1);
			s.vehicleVelocities.resize(vehicleid + 1);
			s.vehicleSeenAt.resize(vehicleid + 1, 0.0);
			s.vehicleHeard.resize(vehicleid + 1);
			s.vehiclePace.resize(vehicleid + 1);
			s.vehicleSpins.resize(vehicleid + 1, JPH::Vec3::sZero());
			s.vehicleHeld.resize(vehicleid + 1, 0.0f);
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
		bool pushes = livelyNear(position, world, interior, s.vehicleNear[vehicleid], velocity) || holds(id);
		if (fresh) {
			const Heard& heard = s.vehicleHeard[vehicleid];
			Vector3 mean = 0.5f * (s.vehicleVelocities[vehicleid] + velocity);
			double at = heard.position == position ? steadied(s.vehicleSeenAt[vehicleid], heard.at, position - s.vehiclePositions[vehicleid], mean) : s.now;
			if (pushes) {
				double time = at - s.vehicleSeenAt[vehicleid];
				s.vehiclePace[vehicleid].speed = paceBetween(s.vehiclePositions[vehicleid], position, time);
				JPH::Quat before = vehicleRotation(s.vehicleRotations[vehicleid]);
				JPH::Quat turned = (vehicleRotation(synced) * before.Conjugated()).EnsureWPositive();
				float turn = turnBetween(before, vehicleRotation(synced), time);
				s.vehiclePace[vehicleid].turn = turn;
				s.vehicleSpins[vehicleid] = turned.GetXYZ().NormalizedOr(JPH::Vec3::sZero()) * turn;
			}
			s.vehicleSeenAt[vehicleid] = at;
			s.vehiclePositions[vehicleid] = position;
			s.vehicleRotations[vehicleid] = synced;
			s.vehicleVelocities[vehicleid] = velocity;
		}
		if (pushes && vehicle.driven) {
			s.pushers.push_back(vehicleid);
		}
		if (!pushes || vehicle.driver < 0 || holds(id)) {
			removeTail(vehicleid);
		}
		if (pushes || wasNear) {
			resize(id, pushes && vehicle.driven ? roomyShape(model) : vehicleShape(model));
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
		double since = moment - s.vehicleSeenAt[vehicleid];
		float speed = glm::length(velocity);
		Vector3 way = vehicle.driven ? wayOf(vehicle, velocity) : Vector3(0.0f);
		bool stuck = way != Vector3(0.0f) && speed <= RoomSpeed;
		s.vehicleHeld[vehicleid] = std::clamp(s.vehicleHeld[vehicleid] + (stuck ? elapsed : -elapsed), 0.0f, HeldTime + MostFreed / FreePace);
		float freed = std::max(s.vehicleHeld[vehicleid] - HeldTime, 0.0f) * FreePace;
		bool still = !fresh && (since >= SyncLead || speed < StillVehicle) && way == Vector3(0.0f);
		if (still && s.vehicleMoving[vehicleid] == 0) {
			removeTail(vehicleid);
			continue;
		}
		Pace pace = s.vehiclePace[vehicleid];
		pace.speed = std::max(pace.speed, speed);
		float lead = leadOf(vehicle);
		float ping = vehicle.driver >= 0 ? host::ping(vehicle.driver) : 0.0f;
		auto turned = [&](float ahead) {
			return (turnBy(s.vehicleSpins[vehicleid], since < SyncLead ? float(since) + ahead : 0.0f) * vehicleRotation(synced)).Normalized();
		};
		JPH::RVec3 target = carriedPosition(position + way * (Room + RoomTime * speed + freed), velocity, since, lead);
		JPH::Quat facing = turned(lead);
		if (knocked) {
			target = knock.place + toJoltPoint((knock.before + knock.change) * float(s.now - knock.at));
		}
		if (!wasNear && !holds(id)) {
			placeBody(id, target, facing, false);
		}
		float behind = followBody(id, target, facing, pace, elapsed, still, s.vehicleMoving[vehicleid]);
		s.vehicleBehind = std::max(s.vehicleBehind, behind);
		if (vehicle.driver >= 0 && !holds(id)) {
			trail(vehicleid, carriedPosition(position, velocity, since, ping), turned(ping), pace, elapsed);
		}
		if (vehicle.driven && s.vehicleMoving[vehicleid] != 0 && !holds(id)) {
			JPH::BodyInterface& bodies = s.system->GetBodyInterface();
			closeUp(id, { world, interior }, knocked ? knock.before + knock.change : velocity, way, elapsed);
			s.looseVehicles.push_back({ vehicleid, bodies.GetLinearVelocity(id) });
			bodies.SetMotionType(id, JPH::EMotionType::Dynamic, JPH::EActivation::DontActivate);
		}
	}
	s.vehicleSpeed = std::sqrt(fastestSquared);
	s.vehiclesReadAt = std::chrono::steady_clock::now();
}

void hearDrivers() {
	State& s = state();
	host::VehicleView vehicle;
	for (int vehicleid : s.pushers) {
		Heard& heard = s.vehicleHeard[size_t(vehicleid)];
		if (host::vehicle(vehicleid, vehicle) && vehicle.position != heard.position) {
			heard = { vehicle.position, s.now };
		}
	}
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
	s.system->GetBroadPhaseQuery().CollideSphere(JPH::Vec3(centre.x, centre.y, centre.z), radius + lead, collector, onlyPlayerLayer(), {});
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
	removeTail(vehicleid);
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
