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
 * A streamer that did not show a carrier to somebody is not asked for another for so many seconds.
 */
constexpr double StreamedRetry = 5.0;

/**
 * From how many metres away something that turns shows that it does so behind its place.
 */
constexpr float Aside = 0.1f;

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

/**
 * Where `point` of the object of a body is as it is shown now, which is not quite where the body is.
 */
Vector3 shownPoint(const Body& body, JPH::Vec3Arg point) {
	JPH::Vec3 apart = turnNow(body.shown) * (point - body.pivot);
	return placeNow(body.shown) + Vector3(apart.GetX(), apart.GetY(), apart.GetZ());
}

void dropCarrier(Body& body) {
	State& s = state();
	int carrierid = body.carrierid;
	if (carrierid < 0) {
		return;
	}
	body.carrierid = -1;
	s.carriedBodies.erase(std::remove(s.carriedBodies.begin(), s.carriedBodies.end(), slotOf(body)), s.carriedBodies.end());
	if (body.sync != Sync::Script) {
		disown(carrierid);
		host::destroyObject(carrierid);
	}
	body.pivot = JPH::Vec3::sZero();
}

/**
 * Makes the carrier of a body, where its moves are of.
 */
bool makeCarrier(Body& body) {
	uniteViews(body);
	Vector3 place = shownPoint(body, placeOfMoves(body));
	Vector3 rotation = anglesOf(body.shown, turnNow(body.shown));
	bool streamed = body.sync == Sync::Script;
	int carrierid = streamed ? makeStreamedCarrier(body, CarrierModel, place, rotation) : host::createObject(CarrierModel, place, rotation, 0.0f);
	if (carrierid < 0) {
		return false;
	}
	body.carrierid = carrierid;
	state().carriedBodies.push_back(slotOf(body));
	if (!streamed) {
		own(carrierid, slotOf(body));
	}
	return true;
}

/**
 * Has a body go along with the carrier just made for it.
 */
void takeAlong(Body& body) {
	State& s = state();
	JPH::Vec3 pivot = placeOfMoves(body);
	Vector3 place = shownPoint(body, pivot);
	Vector3 rotation = anglesOf(body.shown, turnNow(body.shown));
	Vector3 offset(-pivot.GetX(), -pivot.GetY(), -pivot.GetZ());
	if (body.sync == Sync::Object) {
		host::attachObject(body.objectid, body.carrierid, offset);
	} else if (!carryStreamed(body, offset)) {
		dropCarrier(body);
		s.streamedAfter = s.now + StreamedRetry;
		s.carriersShort = true;
		return;
	}
	body.pivot = pivot;
	body.adrift = false;
	restShown(body, place, rotation);
}

/**
 * Has the moves of a carried body be of another place of it.
 */
void moveCarrier(Body& body) {
	if (body.sync == Sync::Script) {
		letGo(body);
		carry({ slotOf(body) });
		return;
	}
	uniteViews(body);
	host::stopObject(body.carrierid);
	host::placeObject(body.carrierid, shownPoint(body, placeOfMoves(body)), anglesOf(body.shown, turnNow(body.shown)));
	takeAlong(body);
}

}

bool wantsCarrier(const Body& body) {
	const State& s = state();
	const Joint* hinge = findJoint(body.hinge);
	if (s.settings.carriers <= 0 || !body.split || (hinge != nullptr && hinge->swings)) {
		return false;
	}
	return gameMoves(body.shownModel) ? s.settings.vehicles : turnsAside(body);
}

void letGo(Body& body) {
	uniteViews(body);
	Vector3 place = shownPoint(body, JPH::Vec3::sZero());
	Vector3 rotation = anglesOf(body.shown, turnNow(body.shown));
	if (body.sync == Sync::Script) {
		letGoStreamed(body, place, rotation);
	} else {
		host::detachObject(body.objectid, place, rotation);
	}
	dropCarrier(body);
	body.adrift = false;
	restShown(body, place, rotation);
}

void carry(const std::vector<int>& indices) {
	State& s = state();
	std::vector<int> made;
	for (int index : indices) {
		if (makeCarrier(s.bodies[size_t(index)])) {
			made.push_back(index);
		}
	}
	for (int index : made) {
		takeAlong(s.bodies[size_t(index)]);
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
	body->shownModel = body->modelid;
	body->sync = Sync::Object;
	body->split = host::tellsApart();
	bool waits = wantsCarrier(*body);
	int objectid = host::createObject(body->modelid, position, rotation, s.settings.drawDistance, !waits);
	if (objectid < 0) {
		body->sync = Sync::None;
		return;
	}
	restShown(*body, position, rotation);
	own(objectid, index);
	body->objectid = objectid;
	if (waits) {
		s.freshBodies.push_back(index);
	}
}

void hideBody(Body& body) {
	if (body.sync == Sync::Script && body.carrierid >= 0) {
		letGo(body);
	}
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
	if (body.sync == Sync::None) {
		return;
	}
	if (!wantsCarrier(body)) {
		if (body.carrierid >= 0) {
			letGo(body);
		}
	} else if (body.carrierid >= 0 && !placeOfMoves(body).IsClose(body.pivot)) {
		moveCarrier(body);
	} else if (body.carrierid < 0) {
		std::vector<int> one{ slotOf(body) };
		if (gameMoves(body.shownModel) || !plentyFor(one)) {
			state().freshBodies.push_back(one.front());
		} else {
			carry(one);
		}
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
