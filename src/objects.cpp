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
 * What a streamer shows is put before its carrier for all who are so many metres from it. Where that failed it is
 * not tried again for `OrderedRetry` seconds.
 */
constexpr float OrderedWithin = 20.0f;
constexpr double OrderedRetry = 5.0;

/**
 * An object made anew takes as much of a connection as so many of the other messages about one, and `StandMessages`
 * more where its carrier stands meanwhile.
 */
constexpr int TurnMessages = 2;
constexpr int StandMessages = 3;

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
	body.light = false;
	s.carriedBodies.erase(std::remove(s.carriedBodies.begin(), s.carriedBodies.end(), slotOf(body)), s.carriedBodies.end());
	if (body.sync != Sync::Script) {
		disown(carrierid);
		host::destroyObject(carrierid);
	}
	body.pivot = JPH::Vec3::sZero();
}

/**
 * Whether a player has the object of a body after what carries it, which took a lower id.
 */
bool comesLast(const Body& body, int playerid) {
	int seen = idFor(body, body.objectid, playerid);
	return seen >= 0 && idFor(body, body.carrierid, playerid) < seen;
}

/**
 * Whether a body may push somebody, so that its carrier stands as it is made anew.
 */
bool isGentle(const Body& body) {
	return state().now < body.tameUntil && !stands(body.shown);
}

/**
 * How a carrier is turned: as what it holds, or not at all when that is held light.
 */
Vector3 turnOfCarrier(const Body& body, bool light) {
	return light ? Vector3(0.0f) : anglesOf(body.shown, turnNow(body.shown));
}

/**
 * Makes the carrier of a body, where its moves are of.
 */
bool makeCarrier(Body& body, bool light) {
	rememberViews(body);
	Vector3 place = shownPoint(body, placeOfMoves(body));
	Vector3 rotation = turnOfCarrier(body, light);
	bool streamed = body.sync == Sync::Script;
	int carrierid = streamed ? makeStreamedCarrier(body, CarrierModel, place, rotation) : host::createObject(CarrierModel, place, rotation, 0.0f);
	if (carrierid < 0) {
		partViews(body);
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
 * Has the server take the object of a carried body to be somewhere. A client has it there for a frame as it makes
 * it anew, before it goes along with its carrier.
 */
void settle(const Body& body, Vector3 place, Vector3 rotation) {
	if (body.sync == Sync::Script) {
		host::silently([&] {
			moveStreamed(body, body.objectid, place, 0.0f, rotation, 0.0f);
		});
	} else {
		host::settleObject(body.objectid, place, rotation);
	}
}

/**
 * Has a body go along with its carrier, which was just made or put there for it.
 */
void takeAlong(Body& body, bool light) {
	State& s = state();
	JPH::Vec3 pivot = placeOfMoves(body);
	JPH::Quat turn = turnNow(body.shown);
	Vector3 place = shownPoint(body, pivot);
	Vector3 rotation = anglesOf(body.shown, turn);
	JPH::Vec3 apart = light ? turn * -pivot : -pivot;
	Vector3 offset(apart.GetX(), apart.GetY(), apart.GetZ());
	Vector3 tilt = light ? toTilt(turn) : Vector3(0.0f);
	settle(body, shownPoint(body, JPH::Vec3::sZero()), rotation);
	if (body.sync == Sync::Object) {
		host::attachObject(body.objectid, body.carrierid, offset, tilt, !light);
	} else if (!carryStreamed(body, offset, tilt, !light)) {
		dropCarrier(body);
		s.streamedAfter = s.now + StreamedRetry;
		s.carriersShort = true;
		return;
	}
	body.pivot = pivot;
	body.light = light;
	body.untold = false;
	body.adrift = false;
	restShown(body, place, rotation);
	partViews(body);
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
	rememberViews(body);
	Vector3 place = shownPoint(body, JPH::Vec3::sZero());
	Vector3 rotation = anglesOf(body.shown, turnNow(body.shown));
	if (body.sync == Sync::Script) {
		letGoStreamed(body, place, rotation);
	} else {
		host::detachObject(body.objectid, place, rotation);
	}
	dropCarrier(body);
	body.loose = false;
	body.adrift = false;
	body.anewAt = state().now;
	restShown(body, place, rotation);
	partViews(body);
}

void letLoose(Body& body) {
	letGo(body);
	body.loose = true;
	state().looseBodies.push_back(slotOf(body));
}

void carry(const std::vector<int>& indices, bool light) {
	State& s = state();
	int last = -1;
	for (int index : indices) {
		const Body& body = s.bodies[size_t(index)];
		last = body.sync == Sync::Object ? std::max(last, body.objectid) : last;
	}
	std::vector<int> taken = last >= 0 ? host::takeIds(last) : std::vector<int>();
	std::vector<int> made;
	for (int index : indices) {
		Body& body = s.bodies[size_t(index)];
		body.loose = false;
		if (makeCarrier(body, light)) {
			made.push_back(index);
		}
	}
	host::freeIds(taken);
	for (int index : made) {
		takeAlong(s.bodies[size_t(index)], light);
	}
}

void putFirst(Body& body, int playerid) {
	State& s = state();
	if (body.sync != Sync::Script || body.carrierid < 0 || s.now < body.orderedFrom || !comesLast(body, playerid)) {
		return;
	}
	bool light = body.light;
	letGo(body);
	std::vector<std::pair<int, std::vector<int>>> taken;
	for (const Watcher& watcher : s.watchers) {
		if (glm::distance(watcher.position, placeNow(body.shown)) < OrderedWithin) {
			taken.emplace_back(watcher.playerid, host::takeIds(idFor(body, body.objectid, watcher.playerid), watcher.playerid));
		}
	}
	carry({ slotOf(body) }, light);
	for (const auto& [watcherid, ids] : taken) {
		host::freeIds(ids, watcherid);
	}
	if (comesLast(body, playerid)) {
		body.orderedFrom = s.now + OrderedRetry;
	}
}

void holdAnew(Body& body, bool light) {
	rememberViews(body);
	Vector3 place = shownPoint(body, placeOfMoves(body));
	Vector3 rotation = turnOfCarrier(body, light);
	if (body.sync == Sync::Script) {
		moveStreamed(body, body.carrierid, place, 0.0f, rotation, 0.0f);
	} else {
		host::stopObject(body.carrierid);
		host::placeObject(body.carrierid, place, rotation);
	}
	bool adrift = body.adrift;
	takeAlong(body, light);
	body.adrift = body.adrift || adrift;
}

void showAnew(Body& body) {
	if (body.light) {
		turnAlong(body, turnNow(body.shown), FLT_MAX);
	} else if (body.carrierid >= 0) {
		// Its carrier goes on, so nobody sees it.
		Vector3 offset(-body.pivot.GetX(), -body.pivot.GetY(), -body.pivot.GetZ());
		settle(body, shownPoint(body, JPH::Vec3::sZero()), anglesOf(body.shown, turnNow(body.shown)));
		if (body.sync == Sync::Script) {
			carryStreamed(body, offset, Vector3(0.0f), true);
		} else {
			host::attachObject(body.objectid, body.carrierid, offset, Vector3(0.0f), true);
		}
	} else {
		bool loose = body.loose;
		letGo(body);
		body.loose = loose;
	}
	body.health = WholeHealth;
}

bool turnAlong(Body& body, JPH::QuatArg turn, float within, Rank rank) {
	std::vector<int> players;
	int messages = isGentle(body) ? TurnMessages + StandMessages : TurnMessages;
	bool waits = false;
	bool untold = false;
	int runner = runnerInto(body);
	for (const Watcher& watcher : state().watchers) {
		if (turnsUnseen(body, watcher.playerid)) {
			continue;
		}
		bool sees = glm::distance(watcher.position, placeNow(body.shown)) < within;
		if (sees && watcher.playerid != runner && (within == FLT_MAX || body.sync == Sync::Script || takeRoom(watcher.playerid, messages, rank))) {
			players.push_back(watcher.playerid);
		} else {
			waits = waits || sees;
			untold = true;
		}
	}
	if (waits && players.empty()) {
		return false;
	}
	body.untold = untold;
	Shown& shown = body.shown;
	shown.rotation = anglesOf(shown, turn);
	shown.heading = shown.turnedFrom = toJolt(shown.rotation);
	body.turnedAt = state().now;
	if (body.echo != nullptr) {
		body.echo->shown.rotation = shown.rotation;
		body.echo->shown.heading = body.echo->shown.turnedFrom = shown.heading;
	}
	if (!turnsOnItsWay(body)) {
		shown.copies = { shown.rotation, shown.heading, shown.heading };
		if (body.echo != nullptr) {
			body.echo->shown.copies = shown.copies;
		}
	}
	showTurned(body, players);
	return !players.empty();
}

void showTurned(const Body& body, const std::vector<int>& players) {
	JPH::Vec3 apart = body.shown.heading * -body.pivot;
	Vector3 offset(apart.GetX(), apart.GetY(), apart.GetZ());
	Vector3 tilt = toTilt(body.shown.heading);
	bool gently = isGentle(body);
	settle(body, placeNow(body.shown) + offset, body.shown.rotation);
	if (gently) {
		halt(body, players);
	}
	if (body.sync == Sync::Object) {
		host::turnAttached(body.objectid, offset, tilt, players);
	} else if (!players.empty()) {
		carryStreamed(body, offset, tilt, false);
	}
	if (gently) {
		goOn(body, players);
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
	body.loose = false;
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
		body.loose = false;
	} else if (body.carrierid >= 0 && (body.light ? hangs(body) : !placeOfMoves(body).IsClose(body.pivot))) {
		holdAnew(body, false);
	} else if (body.carrierid < 0 && (!body.loose || hangs(body))) {
		std::vector<int> one{ slotOf(body) };
		if (gameMoves(body.shownModel) || !plentyFor(one)) {
			state().freshBodies.push_back(one.front());
		} else {
			carry(one);
		}
	}
}

bool hangs(const Body& body) {
	return body.hinge != InvalidJoint || body.ropes > 0;
}

int moverOf(const Body& body) {
	return body.carrierid >= 0 ? body.carrierid : body.objectid;
}

Vector3 turnOfMover(const Body& body, Vector3 rotation) {
	return body.light ? Vector3(0.0f) : rotation;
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
	body->light = false;
	body->loose = false;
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
