#include "physics.hpp"

#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseQuery.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>

#include <algorithm>
#include <cmath>

namespace physics {

namespace {

/**
 * What a vehicle may be within `Berth` metres of in `Approach` seconds, which leaves the word time to reach
 * the players, stands aside, and for `FreeTime` seconds after that. What is farther from it in `Glance`
 * seconds, by `PartingSpeed` metres a second, is out of its way. What it rammed stays carried for the next
 * hits of `RamTime` seconds. Who shows a body off its way sees it leap as it stands aside, so that waits
 * until they do not or it is pressing: `Pressing` seconds before a hit of `BumpSpeed` metres a second. Who is
 * on foot may touch the copy, which the game then moves by itself, so theirs waits no longer than `LingerTime`.
 */
constexpr float Berth = 0.5f;
constexpr float Approach = 0.6f;
constexpr float Glance = 0.1f;
constexpr float PartingSpeed = 0.5f;
constexpr float Pressing = 0.35f;
constexpr float BumpSpeed = 1.5f;
constexpr double FreeTime = 0.6;
constexpr double RamTime = 2.0;
constexpr double LingerTime = 0.3;

/**
 * The game takes what is carried for a wall, which hurts a player it comes at faster than `HarmSpeed` metres
 * a second, a ball too. Nobody runs faster than `FastestFeet`.
 */
constexpr float HarmSpeed = 6.0f;
constexpr float FastestFeet = 10.0f;

/**
 * A copy is made `OutOfSight`, for the game knocks away one that a moving object is in, and from then on goes
 * twice as fast. It is ready to be drawn after `SwapTime` seconds and takes the place of the carried one,
 * which goes there, from one frame to the next. One that is destroyed is missed a frame before the other is
 * drawn where it was put, so it goes there first.
 */
constexpr double SwapTime = 0.04;
constexpr float OutOfSight = -1000.0f;

/**
 * As far as the server shows players a vehicle, in metres.
 */
constexpr float SeenFrom = 200.0f;

/**
 * How much sooner than they see someone reach it the others see a body leave, so that on their screens
 * nothing runs into it first.
 */
constexpr float Early = 0.045f;

/**
 * Nobody sees that something goes by a clock that is `Slip` too fast or too slow, so what moves gets as late
 * as it is to be, or catches up, by that much of the time. It is touched no longer after `TouchTime` seconds.
 */
constexpr float Slip = 0.2f;
constexpr double TouchTime = 0.1;

/**
 * Two views of a body are one again once they show it `Alike` metres from each other, and a copy is given
 * back once its player shows it no farther than that from where it is taken to be. Who joins the ones
 * who move it is there in `JoinTime` seconds at least.
 */
constexpr float Alike = 0.02f;
constexpr float JoinTime = 0.05f;

/**
 * How much of its way a move may find done as it begins, which only makes it that much slower.
 */
constexpr float HeadStart = 0.15f;

/**
 * How long after its last move the server puts an object there itself, so the last player saw it arrive.
 */
constexpr double SettleTime = 0.2;

constexpr float ContactReach = 0.05f;

bool has(const std::vector<int>& players, int playerid) {
	return std::find(players.begin(), players.end(), playerid) != players.end();
}

bool watching(int playerid) {
	const std::vector<Watcher>& watchers = state().watchers;
	return std::any_of(watchers.begin(), watchers.end(), [playerid](const Watcher& watcher) { return watcher.playerid == playerid; });
}

std::vector<int> onlookers(const Body& body) {
	std::vector<int> players;
	for (const Watcher& watcher : state().watchers) {
		if (glm::distance(watcher.position, placeNow(body.shown)) < SeenFrom) {
			players.push_back(watcher.playerid);
		}
	}
	return players;
}

StandIn* standInOf(const Body& body, int playerid) {
	std::vector<StandIn>& standIns = state().standIns;
	int index = slotOf(body);
	auto found = std::find_if(standIns.begin(), standIns.end(), [&](const StandIn& standIn) {
		return standIn.phys == index && standIn.playerid == playerid && standIn.stage != Stage::Leaves;
	});
	return found == standIns.end() ? nullptr : &*found;
}

void setApart(const Body& body) {
	std::vector<int>& apart = state().apart;
	if (!has(apart, slotOf(body))) {
		apart.push_back(slotOf(body));
	}
}

/**
 * Where the origin of an object is from the place its moves are of.
 */
Vector3 originFrom(const Body& body, JPH::QuatArg turn) {
	JPH::Vec3 way = turn * -body.pivot;
	return Vector3(way.GetX(), way.GetY(), way.GetZ());
}

/**
 * The same move of the copy of a body, which goes by its own origin.
 */
Move copied(const Body& body, const Move& move, JPH::QuatArg turnedFrom) {
	return { move.from + originFrom(body, turnedFrom), move.target + originFrom(body, toJolt(move.rotation)), move.rotation, move.seconds, move.ahead, move.off };
}

void tell(const host::Audience& audience, int objectid, const Move& move, float frame) {
	if (move.ahead > 0.0f) {
		host::tellPlace(audience, objectid, move.from);
	}
	host::tellStop(audience, objectid);
	host::tellMove(audience, objectid, move.from, move.target, move.rotation, move.toldSpeed(frame));
	if (move.ahead > 0.0f) {
		host::tellPlace(audience, objectid, move.from + (move.target - move.from) * move.ahead);
	}
}

/**
 * Tells one player a move of the carried object or the copy of a body.
 */
void tellOne(const Body& body, int playerid, int objectid, const Move& move, float frame) {
	int shown = idFor(body, objectid, playerid);
	if (shown >= 0) {
		tell({ playerid, {} }, shown, move, frame);
	}
}

/**
 * What the frames of a player who sees a body take. Where that is not known most have long ones, but it
 * must not fall behind the vehicle that pushes it, which touched it less than `TouchTime` seconds ago.
 */
float frameFor(const Body& body, int playerid) {
	float frame = frameOf(playerid);
	return frame > 0.0f ? frame : body.heldUntil - state().now > RamTime - TouchTime ? QuickFrame : UsualFrame;
}

/**
 * Brings the carried object or the copy of a body to where a player is shown it, on the move it is in.
 */
void bring(const Body& body, int playerid, int objectid, const Shown& shown) {
	host::Audience player{ playerid, {} };
	int seen = idFor(body, objectid, playerid);
	if (seen < 0) {
		return;
	}
	JPH::Quat turn = turnNow(shown);
	Move rest{ placeNow(shown), shown.to, shown.rotation, float(shown.sentAt + shown.duration - state().now), 0.0f };
	if (objectid != moverOf(body)) {
		rest = copied(body, rest, turn);
	}
	host::tellStop(player, seen);
	host::tellPlace(player, seen, rest.from);
	host::tellTurn(player, seen, anglesOf(shown, turn));
	if (!stands(shown) && rest.from != rest.target) {
		host::tellMove(player, seen, rest.from, rest.target, rest.rotation, rest.toldSpeed(frameFor(body, playerid)));
	}
}

void giveCopies(const Body& body, const std::vector<int>& players, bool pressing) {
	State& s = state();
	Vector3 place = placeNow(body.shown);
	std::vector<int> originals;
	for (int playerid : players) {
		if (StandIn* standIn = standInOf(body, playerid)) {
			standIn->until = s.now + FreeTime;
			standIn->pressing = standIn->pressing || pressing;
			continue;
		}
		bool streamed = body.sync == Sync::Script;
		if (streamed || originals.empty()) {
			originals = host::withAttached(idFor(body, body.objectid, playerid), streamed ? playerid : -1);
		}
		std::vector<int> copies = host::copyObjects(playerid, originals, streamed, Vector3(place.x, place.y, OutOfSight));
		if (!copies.empty()) {
			s.standIns.push_back({ slotOf(body), playerid, originals, std::move(copies), s.now + SwapTime, s.now + FreeTime, pressing });
		}
	}
}

/**
 * What is attached only follows its carrier a frame later, after the game had it run into what is there, so
 * it is sent away by itself too.
 */
void sendAway(const StandIn& standIn, const std::vector<int>& objectids) {
	const Body& body = *findBody(standIn.phys);
	Vector3 place = placeNow(body.shown);
	for (int objectid : objectids) {
		int seen = idFor(body, objectid, standIn.playerid);
		if (seen >= 0) {
			host::tellPlace({ standIn.playerid, {} }, seen, Vector3(place.x, place.y, OutOfSight));
		}
	}
}

void takePlace(StandIn& standIn) {
	const Body& body = *findBody(standIn.phys);
	const Shown& shown = shownTo(body, standIn.playerid);
	int mover = idFor(body, moverOf(body), standIn.playerid);
	if (mover >= 0) {
		host::tellStop({ standIn.playerid, {} }, mover);
	}
	sendAway(standIn, { moverOf(body) });
	sendAway(standIn, standIn.originals);
	bring(body, standIn.playerid, standIn.objectids.front(), shown);
	standIn.stage = Stage::Stands;
}

void leave(StandIn& standIn) {
	if (standIn.stage == Stage::Stands) {
		host::tellStop({ standIn.playerid, {} }, standIn.objectids.front());
		sendAway(standIn, standIn.objectids);
	}
	standIn.stage = Stage::Leaves;
	standIn.until = state().now + SwapTime;
}

void giveBack(StandIn& standIn) {
	if (standIn.stage == Stage::Leaves) {
		return;
	}
	bool stood = standIn.stage == Stage::Stands;
	leave(standIn);
	if (stood) {
		const Body& body = *findBody(standIn.phys);
		const Shown& shown = shownTo(body, standIn.playerid);
		host::Audience player{ standIn.playerid, {} };
		JPH::Quat turn = turnNow(shown);
		bring(body, standIn.playerid, moverOf(body), shown);
		int seen = idFor(body, body.objectid, standIn.playerid);
		if (seen >= 0) {
			host::tellPlace(player, seen, placeNow(shown) + originFrom(body, turn));
			host::tellTurn(player, seen, anglesOf(shown, turn));
		}
	}
}

bool lingers(const StandIn& standIn) {
	State& s = state();
	return s.now >= standIn.until + LingerTime && !s.playerBodies[size_t(standIn.playerid)].IsInvalid();
}

bool shownInPlace(const StandIn& standIn) {
	return mostOff(shownTo(*findBody(standIn.phys), standIn.playerid)) < Alike;
}

void updateStandIns() {
	State& s = state();
	for (auto at = s.standIns.begin(); at != s.standIns.end();) {
		bool over = s.now >= at->until && (at->stage != Stage::Stands || shownInPlace(*at) || lingers(*at));
		if (over && at->stage == Stage::Leaves) {
			host::destroyCopies(at->playerid, at->objectids);
			at = s.standIns.erase(at);
			continue;
		}
		if (over) {
			giveBack(*at);
		} else if (at->stage == Stage::Comes && s.now >= at->at && (at->pressing || shownInPlace(*at))) {
			takePlace(*at);
		}
		++at;
	}
}

float gapTo(const JPH::AABox& box, JPH::Vec3Arg point) {
	return (point - box.GetClosestPoint(point)).Length();
}

/**
 * Whether what is `from` a box and goes at `velocity`, both by its axes, gets within `wide` metres of it in
 * so many seconds.
 */
bool nears(const JPH::AABox& box, JPH::Vec3Arg from, JPH::Vec3Arg velocity, float wide, float seconds = Approach) {
	if (gapTo(box, from + velocity * Glance) > gapTo(box, from) + PartingSpeed * Glance) {
		return false;
	}
	float enters = 0.0f;
	float leaves = seconds;
	for (int axis = 0; axis != 3; ++axis) {
		float low = box.mMin[axis] - wide - from[axis];
		float high = box.mMax[axis] + wide - from[axis];
		if (std::abs(velocity[axis]) < 0.001f) {
			if (low > 0.0f || high < 0.0f) {
				return false;
			}
			continue;
		}
		float first = low / velocity[axis];
		float last = high / velocity[axis];
		enters = std::max(enters, std::min(first, last));
		leaves = std::min(leaves, std::max(first, last));
	}
	return enters <= leaves;
}

bool presses(const JPH::AABox& box, JPH::Vec3Arg from, JPH::Vec3Arg velocity, float wide) {
	return velocity.Length() > BumpSpeed && nears(box, from, velocity, wide, Pressing);
}

void addMover(Body& body, int playerid) {
	Echo& echo = *body.echo;
	if (has(echo.movers, playerid)) {
		return;
	}
	Vector3 from = placeNow(echo.shown);
	if (glm::distance(from, placeNow(body.shown)) > Alike) {
		Move move{ from, body.shown.to, body.shown.rotation, std::max(float(body.shown.sentAt + body.shown.duration - state().now), JoinTime), 0.0f };
		const StandIn* standIn = standInOf(body, playerid);
		if (standIn != nullptr && standIn->stage == Stage::Stands) {
			tellOne(body, playerid, standIn->objectids.front(), copied(body, move, turnNow(echo.shown)), frameFor(body, playerid));
		} else {
			tellOne(body, playerid, moverOf(body), move, frameFor(body, playerid));
		}
	}
	echo.movers.push_back(playerid);
}

Echo& startEcho(Body& body) {
	body.echo = std::make_unique<Echo>();
	body.echo->shown = body.shown;
	setApart(body);
	return *body.echo;
}

bool rests(const Echo& echo) {
	return echo.words.empty() && stands(echo.shown);
}

void touchedBy(Body& body, int playerid) {
	State& s = state();
	if (!body.split || swingsByItself(body) || !watching(playerid)) {
		return;
	}
	if (body.echo == nullptr) {
		std::vector<int> players = onlookers(body);
		if (std::all_of(players.begin(), players.end(), [playerid](int other) { return other == playerid; })) {
			return;
		}
		startEcho(body);
	}
	Echo& echo = *body.echo;
	addMover(body, playerid);
	echo.touchedAt = s.now;
	echo.lag = std::max(leadOf(playerid) - Early, 0.0f);
	if (rests(echo)) {
		echo.late = echo.lag;
	}
}

/**
 * Has the others see what a body touches as late as the body.
 */
void passOn(const Body& body) {
	State& s = state();
	const Echo& echo = *body.echo;
	JPH::AABox around = s.system->GetBodyInterfaceNoLock().GetTransformedShape(body.id).GetWorldSpaceBounds();
	around.ExpandBy(JPH::Vec3::sReplicate(ContactReach));
	JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> found;
	s.system->GetBroadPhaseQuery().CollideAABox(around, found, onlyMoving(), {});
	for (const JPH::BodyID& id : found.mHits) {
		uint64_t data = recalledData(id);
		if (id == body.id || kindOf(data) != Kind::Object || !s.system->WereBodiesInContact(body.id, id)) {
			continue;
		}
		Body& other = *findBody(indexOf(data));
		if (!other.split || swingsByItself(other)) {
			continue;
		}
		if (other.echo == nullptr) {
			startEcho(other).late = stands(other.shown) ? echo.late : 0.0f;
		}
		for (int playerid : echo.movers) {
			addMover(other, playerid);
		}
		if (echo.touchedAt > other.echo->touchedAt) {
			other.echo->touchedAt = echo.touchedAt;
			other.echo->lag = echo.lag;
		}
	}
}

/**
 * How much of a way what is `off` its start has done of it.
 */
float shareOf(Vector3 off, Vector3 way) {
	float length = glm::dot(way, way);
	return length > 0.0f ? glm::dot(off, way) / length : 0.0f;
}

/**
 * How far what goes `from` one place `to` another is off the way of the next move as that one begins. It may
 * be late for it, or ahead on it.
 */
Vector3 offWay(Vector3 from, Vector3 to, const Word& next) {
	Vector3 came = to - from;
	Vector3 goes = (next.target - next.from) * HeadStart;
	Vector3 off = to - next.from;
	off -= came * std::min(shareOf(off, came), 0.0f);
	return off - goes * std::clamp(shareOf(off, goes), 0.0f, 1.0f);
}

/**
 * Tells the others the moves of a body that are due to them. One that a hit or an edge broke off ends for
 * them on the way of the next one, which is known by then.
 */
void tellOthers(Body& body, float elapsed) {
	State& s = state();
	Echo& echo = *body.echo;
	bool touched = s.now - echo.touchedAt < TouchTime;
	float goal = touched ? echo.lag : 0.0f;
	echo.late = rests(echo) ? goal : std::clamp(goal, echo.late - Slip * elapsed, echo.late + Slip * elapsed);
	Vector3 from = placeNow(echo.shown);
	Vector3 target = echo.shown.to;
	float left = float(echo.shown.sentAt + echo.shown.duration - s.now);
	auto due = std::find_if(echo.words.begin(), echo.words.end(), [&](const Word& word) { return word.at + echo.late > s.now; });
	Word word;
	bool tells = due != echo.words.begin();
	if (tells) {
		word = *std::prev(due);
		echo.words.erase(echo.words.begin(), due);
		float room = Slip * float(word.until - word.at);
		left = std::max(float(word.until - s.now) + echo.late + std::clamp(goal - echo.late, -room, room), 1.0f / s.settings.rate);
		target = word.target;
	}
	const Word* next = echo.words.empty() ? nullptr : &echo.words.front();
	float comes = next == nullptr ? 0.0f : float(next->at - s.now) + echo.late;
	Vector3 ends = left > comes ? from + (target - from) * (comes / left) : target;
	Vector3 off = comes > 0.0f ? offWay(from, ends, *next) : Vector3(0.0f);
	if (glm::length(off) > body.syncError) {
		move(body, echo.shown, ends - off, comes, next->turnedFrom);
	} else if (tells) {
		move(body, echo.shown, word.target, left, word.turn, word.off);
	}
	if (!touched && echo.late == 0.0f && echo.words.empty() && glm::distance(placeNow(echo.shown), placeNow(body.shown)) < Alike) {
		body.echo.reset();
	}
}

/**
 * Puts the objects of a body that came to rest there for the server too.
 */
void settle(Body& body) {
	const State& s = state();
	int index = slotOf(body);
	bool copied = std::any_of(s.standIns.begin(), s.standIns.end(), [index](const StandIn& standIn) { return standIn.phys == index && standIn.stage == Stage::Stands; });
	if (copied || body.every > 0.0f || s.now < body.shown.sentAt + body.shown.duration + SettleTime) {
		return;
	}
	if (body.sync == Sync::Script) {
		moveStreamed(body, moverOf(body), body.shown.to, 0.0f, body.shown.rotation, 0.0f);
	} else {
		host::stopObject(moverOf(body));
		host::placeObject(moverOf(body), body.shown.to, body.shown.rotation);
	}
	body.adrift = false;
}

}

const Shown& shownTo(const Body& body, int playerid) {
	return body.echo == nullptr || has(body.echo->movers, playerid) ? body.shown : body.echo->shown;
}

float frameOfAll(const Body& body, const std::vector<int>& but) {
	float frames = 0.0f;
	int players = 0;
	for (int playerid : onlookers(body)) {
		if (!has(but, playerid)) {
			frames += frameFor(body, playerid);
			++players;
		}
	}
	return players > 0 ? frames / float(players) : UsualFrame;
}

void tellMove(Body& body, const Shown& shown, const Move& move) {
	State& s = state();
	const Echo* echo = body.echo.get();
	int objectid = moverOf(body);
	bool streamed = body.sync == Sync::Script;
	if (!streamed && !host::objectExists(objectid)) {
		return;
	}
	host::Audience others;
	for (StandIn& standIn : s.standIns) {
		if (standIn.phys != slotOf(body)) {
			continue;
		}
		bool sees = &shownTo(body, standIn.playerid) == &shown;
		if (sees && standIn.hit) {
			giveBack(standIn);
		}
		if (sees && standIn.stage == Stage::Stands) {
			tellOne(body, standIn.playerid, standIn.objectids.front(), copied(body, move, turnNow(shown)), frameFor(body, standIn.playerid));
		}
		if (standIn.stage == Stage::Stands) {
			others.but.push_back(standIn.playerid);
		}
	}
	if (echo == nullptr && others.but.empty() && !body.adrift) {
		if (streamed) {
			moveStreamed(body, objectid, move.target, move.toldSpeed(frameOfAll(body)), move.rotation, move.ahead);
			return;
		}
		if (move.ahead > 0.0f) {
			host::shiftObject(objectid, move.from);
		}
		// One that still goes for a client and no longer for the server would leap to the end of its last move.
		host::stopObject(objectid);
		host::moveObject(objectid, move.target, move.rotation, move.toldSpeed(frameOfAll(body)));
		if (move.ahead > 0.0f) {
			host::shiftObject(objectid, move.from + (move.target - move.from) * move.ahead);
		}
		return;
	}
	body.adrift = true;
	setApart(body);
	if (echo != nullptr && &shown == &body.shown) {
		for (int playerid : echo->movers) {
			if (!has(others.but, playerid)) {
				tellOne(body, playerid, objectid, move, frameFor(body, playerid));
			}
		}
		return;
	}
	if (echo != nullptr) {
		std::copy_if(echo->movers.begin(), echo->movers.end(), std::back_inserter(others.but), [&](int playerid) { return !has(others.but, playerid); });
	}
	if (!streamed) {
		tell(others, objectid, move, frameOfAll(body, others.but));
		return;
	}
	for (int playerid : onlookers(body)) {
		if (!has(others.but, playerid)) {
			tellOne(body, playerid, objectid, move, frameFor(body, playerid));
		}
	}
}

void giveWay(const host::VehicleView& vehicle, Vector3 velocity) {
	State& s = state();
	JPH::ShapeRefC shape = vehicleShape(vehicle.model);
	if (shape == nullptr || !placeable(vehicle.position)) {
		return;
	}
	const JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	Context around{ vehicle.world, vehicle.interior };
	JPH::Quat turn = vehicleRotation(vehicle.rotation);
	JPH::Quat back = turn.Conjugated();
	JPH::RVec3 middle = toJoltPoint(vehicle.position) + turn * shape->GetCenterOfMass();
	JPH::Vec3 pace(velocity.x, velocity.y, velocity.z);
	for (int index : s.carriedBodies) {
		Body& body = s.bodies[size_t(index)];
		if (body.hinge != InvalidJoint || !around.matches({ body.world, body.interior })) {
			continue;
		}
		JPH::Vec3 from(bodies.GetCenterOfMassPosition(body.id) - middle);
		JPH::Vec3 comes = back * (bodies.GetLinearVelocity(body.id) - pace);
		if (!nears(shape->GetLocalBounds(), back * from, comes, body.reach + Berth) || !gameMoves(body.shownModel)) {
			continue;
		}
		if (s.now < body.heldUntil && pace.Length() >= PushSpeed) {
			body.heldUntil = std::max(body.heldUntil, s.now + FreeTime);
		} else {
			standAside(body, presses(shape->GetLocalBounds(), back * from, comes, body.reach));
		}
	}
}

void spare() {
	State& s = state();
	const JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	JPH::AABox ped = pedShape()->GetLocalBounds();
	for (int index : s.carriedBodies) {
		Body& body = s.bodies[size_t(index)];
		JPH::Vec3 velocity = bodies.GetLinearVelocity(body.id);
		if (velocity.Length() < HarmSpeed || body.hinge != InvalidJoint || !gameMoves(body.shownModel)) {
			continue;
		}
		JPH::RVec3 middle = bodies.GetCenterOfMassPosition(body.id);
		JPH::AABox around = JPH::AABox::sFromTwoPoints(JPH::Vec3(middle), JPH::Vec3(middle) + velocity * Approach);
		around.ExpandBy(JPH::Vec3::sReplicate(body.reach + Berth + FastestFeet * Approach));
		JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> found;
		s.system->GetBroadPhaseQuery().CollideAABox(around, found, onlyMoving(), onlyPlayerLayer());
		for (const JPH::BodyID& id : found.mHits) {
			uint64_t data = recalledData(id);
			Kind kind = kindOf(data);
			if ((kind != Kind::Player && kind != Kind::Actor) || !s.bodyContexts[id.GetIndex()].matches({ body.world, body.interior })) {
				continue;
			}
			JPH::Vec3 from(middle - bodies.GetCenterOfMassPosition(id));
			JPH::Vec3 way = (ped.GetClosestPoint(from) - from).NormalizedOr(JPH::Vec3::sZero());
			JPH::Vec3 comes = velocity - bodies.GetLinearVelocity(id);
			bool touches = s.system->WereBodiesInContact(body.id, id);
			if (touches || way.Dot(velocity) <= HarmSpeed || !nears(ped, from, comes, body.reach + Berth)) {
				continue;
			}
			bool pressing = presses(ped, from, comes, body.reach);
			if (kind == Kind::Actor) {
				standAside(body, pressing);
			} else if (watching(indexOf(data))) {
				giveCopies(body, { indexOf(data) }, pressing);
			}
		}
	}
}

void standAside(const Body& body, bool pressing) {
	if (body.carrierid < 0 || !gameMoves(body.shownModel)) {
		return;
	}
	giveCopies(body, onlookers(body), pressing);
}

void settleRams() {
	State& s = state();
	const JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	for (const Ram& ram : s.rams) {
		Body& body = *findBody(ram.phys);
		int playerid = ram.kind == Kind::Player ? ram.id : -1;
		if (ram.kind == Kind::Vehicle) {
			if (bodies.GetLinearVelocity(s.vehicleBodies[size_t(ram.id)]).Length() <= PushSpeed) {
				continue;
			}
			body.heldUntil = s.now + RamTime;
			playerid = s.vehicleDrivers[size_t(ram.id)];
		}
		for (StandIn& standIn : s.standIns) {
			if (standIn.phys == ram.phys && (playerid < 0 || standIn.playerid == playerid)) {
				giveBack(standIn);
			} else if (standIn.phys == ram.phys && ram.kind == Kind::Vehicle) {
				standIn.hit = true;
			}
		}
	}
	s.rams.clear();
}

void settleTouches() {
	State& s = state();
	for (const Touch& touch : s.touches) {
		touchedBy(*findBody(touch.phys), touch.playerid);
	}
	s.touches.clear();
	if (s.watchers.size() > 1 && !s.holders.empty() && host::tellsApart()) {
		for (const Joint& joint : s.joints) {
			bool pulls = joint.used && joint.constraint != nullptr && (joint.holder == Hit::Player || joint.holder == Hit::Vehicle);
			int playerid = !pulls ? -1 : joint.holder == Hit::Player ? joint.holderid : s.vehicleDrivers[size_t(joint.holderid)];
			if (playerid >= 0) {
				touchedBy(*findBody(joint.phys), playerid);
			}
		}
	}
	// What one passes on to is walked too, so a whole stack is told at once.
	for (size_t at = 0; at != s.apart.size(); ++at) {
		const Body& body = s.bodies[size_t(s.apart[at])];
		if (body.echo != nullptr && s.system->GetBodyInterfaceNoLock().IsActive(body.id)) {
			passOn(body);
		}
	}
}

void updateViews(double elapsed) {
	State& s = state();
	updateStandIns();
	for (size_t at = 0; at != s.apart.size();) {
		Body* body = findBody(s.apart[at]);
		if (body != nullptr && body->echo != nullptr) {
			tellOthers(*body, float(elapsed));
		} else if (body != nullptr && body->adrift) {
			settle(*body);
		}
		if (body != nullptr && (body->echo != nullptr || body->adrift)) {
			++at;
		} else {
			s.apart.erase(s.apart.begin() + std::ptrdiff_t(at));
		}
	}
}

void uniteViews(Body& body) {
	State& s = state();
	body.echo.reset();
	for (StandIn& standIn : s.standIns) {
		if (standIn.phys == slotOf(body) && standIn.stage != Stage::Leaves) {
			leave(standIn);
		}
	}
}

void forgetViewer(int playerid) {
	State& s = state();
	s.standIns.erase(std::remove_if(s.standIns.begin(), s.standIns.end(), [playerid](const StandIn& standIn) { return standIn.playerid == playerid; }), s.standIns.end());
	for (int index : s.apart) {
		Body* body = findBody(index);
		if (body != nullptr && body->echo != nullptr) {
			std::vector<int>& movers = body->echo->movers;
			movers.erase(std::remove(movers.begin(), movers.end(), playerid), movers.end());
		}
	}
	if (playerid >= 0 && playerid < int(s.playerThere.size())) {
		s.playerThere[size_t(playerid)] = 0;
		s.playerFrames[size_t(playerid)] = {};
	}
}

void greetViewer(int playerid) {
	State& s = state();
	for (int index : s.apart) {
		const Body* body = findBody(index);
		if (body != nullptr && body->adrift) {
			bring(*body, playerid, moverOf(*body), shownTo(*body, playerid));
		}
	}
}

}
