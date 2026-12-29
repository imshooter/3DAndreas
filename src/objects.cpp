#include "physics.hpp"

#include <Jolt/Physics/Body/BodyInterface.h>

#include <algorithm>

namespace physics {

namespace {

/**
 * What the game asks of an object before it moves it, in the columns of object.dat.
 */
constexpr float ImmovableMass = 99998.0f;

constexpr int CarrierModel = 19300;

/**
 * From how many metres away something that turns shows that it does so behind its place.
 */
constexpr float Aside = 0.1f;

/**
 * While carriers are short, every `ShareEvery` seconds what is within `CarriedWithin` metres of a player gets
 * one of those farther than `SparedBeyond` from everybody. The clients miss an object for a frame as it gets or
 * loses one, which nobody sees from there. `RoomForOthers` objects of each player are left to the scripts.
 */
constexpr double ShareEvery = 0.5;
constexpr float CarriedWithin = 80.0f;
constexpr float SparedBeyond = 120.0f;
constexpr int RoomForOthers = 100;

void own(int objectid, int index) {
	State& s = state();
	if (objectid >= int(s.objectBodies.size())) {
		s.objectBodies.resize(size_t(objectid) + 1, -1);
	}
	s.objectBodies[size_t(objectid)] = index;
}

void disown(int objectid) {
	State& s = state();
	if (objectid >= 0 && objectid < int(s.objectBodies.size())) {
		s.objectBodies[size_t(objectid)] = -1;
	}
}

/**
 * The moves of a carried body are best of what it turns about, or else of its middle.
 */
JPH::Vec3 placeOfMoves(const Body& body) {
	const Joint* joint = pivotOf(body);
	return joint != nullptr ? joint->offset : state().system->GetBodyInterfaceNoLock().GetShape(body.id)->GetCenterOfMass();
}

/**
 * Whether a body turns about a place away from the origin of its object. The game turns an object a frame
 * behind its place, so that one would not stay where it is.
 */
bool turnsAside(const Body& body) {
	const Joint* joint = pivotOf(body);
	if (joint == nullptr) {
		return false;
	}
	JPH::Vec3 aside = joint->offset;
	if (joint->kind == JointKind::Hinge) {
		aside = (joint->closed.Conjugated() * joint->axis).Cross(aside);
	}
	return aside.Length() > Aside;
}

bool wantsCarrier(const Body& body) {
	const State& s = state();
	const Joint* hinge = findJoint(body.hinge);
	if (s.settings.carriers <= 0 || !host::tellsApart() || (hinge != nullptr && hinge->swings)) {
		return false;
	}
	return gameMoves(body.modelid) ? s.settings.vehicles : turnsAside(body);
}

bool someoneWithin(const Body& body, float distance) {
	const std::vector<Watcher>& watchers = state().watchers;
	return std::any_of(watchers.begin(), watchers.end(), [&](const Watcher& watcher) { return glm::distance(watcher.position, placeNow(body.shown)) < distance; });
}

/**
 * Where `point` of the object of a body is as it is shown now, which is not quite where the body is.
 */
Vector3 shownPoint(const Body& body, JPH::Vec3Arg point) {
	JPH::Vec3 apart = turnNow(body.shown) * (point - body.pivot);
	return placeNow(body.shown) + Vector3(apart.GetX(), apart.GetY(), apart.GetZ());
}

void carry(Body& body) {
	State& s = state();
	if (body.carrierid < 0 && (int(s.carriedBodies.size()) >= s.settings.carriers || host::objectRoom() <= RoomForOthers)) {
		s.carriersShort = true;
		return;
	}
	uniteViews(body);
	JPH::Vec3 pivot = placeOfMoves(body);
	Vector3 place = shownPoint(body, pivot);
	Vector3 rotation = anglesOf(body.shown, turnNow(body.shown));
	if (body.carrierid < 0) {
		int carrierid = host::createObject(CarrierModel, place, rotation, 0.0f);
		if (carrierid < 0) {
			return;
		}
		body.carrierid = carrierid;
		own(carrierid, slotOf(body));
		s.carriedBodies.push_back(slotOf(body));
	} else {
		host::stopObject(body.carrierid);
		host::placeObject(body.carrierid, place, rotation);
	}
	host::attachObject(body.objectid, body.carrierid, Vector3(-pivot.GetX(), -pivot.GetY(), -pivot.GetZ()));
	body.pivot = pivot;
	body.adrift = false;
	restShown(body, place, rotation);
}

void dropCarrier(Body& body) {
	State& s = state();
	int carrierid = body.carrierid;
	if (carrierid < 0) {
		return;
	}
	body.carrierid = -1;
	s.carriedBodies.erase(std::remove(s.carriedBodies.begin(), s.carriedBodies.end(), slotOf(body)), s.carriedBodies.end());
	disown(carrierid);
	host::destroyObject(carrierid);
	body.pivot = JPH::Vec3::sZero();
}

void letGo(Body& body) {
	uniteViews(body);
	Vector3 place = shownPoint(body, JPH::Vec3::sZero());
	Vector3 rotation = anglesOf(body.shown, turnNow(body.shown));
	host::detachObject(body.objectid, place, rotation);
	dropCarrier(body);
	body.adrift = false;
	restShown(body, place, rotation);
}

}

void shareCarriers() {
	State& s = state();
	if (!s.carriersShort || s.now < s.carriersDue || s.watchers.empty()) {
		return;
	}
	s.carriersDue = s.now + ShareEvery;
	s.carriersShort = false;
	std::vector<int> spare;
	for (int index : s.carriedBodies) {
		if (gameMoves(s.bodies[size_t(index)].modelid) && !someoneWithin(s.bodies[size_t(index)], SparedBeyond)) {
			spare.push_back(index);
		}
	}
	for (Body& body : s.bodies) {
		if (!body.used || body.sync != Sync::Object || body.carrierid >= 0 || !wantsCarrier(body)) {
			continue;
		}
		if (someoneWithin(body, CarriedWithin)) {
			carry(body);
			if (body.carrierid < 0 && !spare.empty()) {
				letGo(s.bodies[size_t(spare.back())]);
				spare.pop_back();
				carry(body);
			}
		}
		s.carriersShort |= body.carrierid < 0;
	}
}

bool gameMoves(int modelid) {
	const Model* model = findModel(modelid);
	return model != nullptr && (model->flags & ModelDynamic) != 0 && model->dynamics.mass < ImmovableMass;
}

void showBody(int index) {
	State& s = state();
	Body* body = findBody(index);
	if (body == nullptr || body->kind != Kind::Object || body->modelid < 0 || body->sync != Sync::None || !host::hasObjects()) {
		return;
	}
	const JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	Vector3 position = toPoint(bodies.GetPosition(body->id));
	Vector3 rotation = toEuler(bodies.GetRotation(body->id));
	int objectid = host::createObject(body->modelid, position, rotation, s.settings.drawDistance);
	if (objectid < 0) {
		return;
	}
	restShown(*body, position, rotation);
	own(objectid, index);
	body->objectid = objectid;
	body->sync = Sync::Object;
	regrip(*body);
}

void hideBody(Body& body) {
	if (body.sync != Sync::Object) {
		return;
	}
	uniteViews(body);
	int objectid = body.objectid;
	body.sync = Sync::None;
	body.objectid = -1;
	body.adrift = false;
	disown(objectid);
	host::destroyObject(objectid);
	dropCarrier(body);
}

void regrip(Body& body) {
	if (body.sync != Sync::Object) {
		return;
	}
	if (!wantsCarrier(body)) {
		if (body.carrierid >= 0) {
			letGo(body);
		}
	} else if (body.carrierid < 0 || !placeOfMoves(body).IsClose(body.pivot)) {
		carry(body);
	}
}

int moverOf(const Body& body) {
	return body.carrierid >= 0 ? body.carrierid : body.objectid;
}

void loseObject(int objectid) {
	State& s = state();
	s.strays.erase(std::remove(s.strays.begin(), s.strays.end(), objectid), s.strays.end());
	if (objectid < 0 || objectid >= int(s.objectBodies.size()) || s.objectBodies[size_t(objectid)] < 0) {
		return;
	}
	int index = s.objectBodies[size_t(objectid)];
	disown(objectid);
	Body* body = findBody(index);
	if (body == nullptr || body->sync != Sync::Object || (body->objectid != objectid && body->carrierid != objectid)) {
		return;
	}
	uniteViews(*body);
	if (body->carrierid >= 0) {
		int other = body->objectid == objectid ? body->carrierid : body->objectid;
		disown(other);
		s.strays.push_back(other);
		s.carriedBodies.erase(std::remove(s.carriedBodies.begin(), s.carriedBodies.end(), index), s.carriedBodies.end());
	}
	body->sync = Sync::None;
	body->objectid = -1;
	body->carrierid = -1;
	body->adrift = false;
	body->pivot = JPH::Vec3::sZero();
	s.orphans.push_back(index);
}

void reshowBodies() {
	State& s = state();
	std::vector<int> strays;
	strays.swap(s.strays);
	for (int objectid : strays) {
		host::destroyObject(objectid);
	}
	if (s.restarted) {
		for (int index : s.orphans) {
			Body* body = findBody(index);
			if (body == nullptr || body->sync != Sync::None) {
				continue;
			}
			showBody(index);
			if (body->sync == Sync::Object) {
				syncTeleport(*body);
			}
		}
	}
	s.orphans.clear();
	s.restarted = false;
}

}
