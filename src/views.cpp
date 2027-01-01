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
 * The moves of what a vehicle gets to in `Meeting` seconds go first, and `KeptShare` of all is kept for them.
 */
constexpr float Berth = 0.5f;
constexpr float Approach = 0.6f;
constexpr float Glance = 0.1f;
constexpr float PartingSpeed = 0.5f;
constexpr float Pressing = 0.35f;
constexpr float BumpSpeed = 1.5f;
constexpr float Meeting = 0.15f;
constexpr float KeptShare = 0.4f;
constexpr double FreeTime = 0.6;
constexpr double NearTime = 0.2;
constexpr double RamTime = 2.0;
constexpr double LingerTime = 0.3;

/**
 * For so many seconds after a vehicle touched an object the game of its driver may move that too.
 */
constexpr double BrushTime = 0.3;

/**
 * How far a vehicle may go before its driver hears of a move that got lost, for what is held to be out of its way.
 */
constexpr float LateWay = 1.0f;

/**
 * The game reads what it is told `ReadAfter` seconds after it moved its objects, as it simulates everything between
 * the two, and `ReadInCrowd` where many of them are, which are the ones that are held light or loose.
 */
constexpr float ReadAfter = 0.0013f;
constexpr float ReadInCrowd = 0.0033f;

/**
 * Nobody runs faster than this many metres a second.
 */
constexpr float FastestFeet = 10.0f;

/**
 * What somebody on foot gets within `Beside` metres of in `Touching` seconds is taken to touch them.
 */
constexpr float Beside = 0.3f;
constexpr float Touching = 0.35f;

/**
 * What is carried hurts somebody on foot from so many metres a second.
 */
constexpr float HurtsFrom = 1.0f;

/**
 * A copy is made `OutOfSight`, for the game knocks away one that a moving object is in, and from then on goes
 * twice as fast. It is ready to be drawn after `SwapTime` seconds and takes the place of the carried one,
 * which goes there, from one frame to the next. One that is destroyed is missed a frame before the other is
 * drawn where it was put, so it goes there first.
 */
constexpr double SwapTime = 0.04;
constexpr float OutOfSight = -1000.0f;

/**
 * The game turns an object by the share of its way that is behind it. That comes to hundreds for one that it pushes
 * off a way of millimetres, which would spin in its place. So what it may push is turned at once by the part of a
 * turn that a way of `ShortWay` metres would have left over, also when it should be turned so by now, as nobody
 * knows how far the game turned it.
 */
constexpr float ShortWay = 0.02f;

/**
 * As far as the server shows players a vehicle, in metres.
 */
constexpr float SeenFrom = 200.0f;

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
 * How long after its last move the server puts an object there itself, so the last player saw it arrive. A move that
 * got lost is sent again after three times the ping of its player, so it gets there before `LostPings` of them. Which
 * are due is looked at every `SettleEvery` seconds.
 */
constexpr double SettleTime = 0.2;
constexpr double SettleEvery = 0.05;
constexpr double LostPings = 4.0;

constexpr float ContactReach = 0.05f;

/**
 * Who is within `ToldWithin` metres of a body is told each move of it, and who is not once it is that much off
 * what they are shown that they see it, `Noticed` metres for each one they are away. They are looked after
 * every `FarEvery` seconds. Farther than `OutOfView` the game draws nothing, so there it is told as it rests.
 */
constexpr float ToldWithin = 60.0f;
constexpr float Noticed = 0.1f / ToldWithin;
constexpr float FarEvery = 0.1f;
constexpr float OutOfView = 1000.0f;

/**
 * Who sees a body no farther than `JoinWithin` metres from where the others do is told the same moves again: more
 * than that and it is inside of others on their screen, which the game throws apart. What is not on its way is
 * brought there no faster than `JoinSpeed` metres a second, as fast as that looks from `JoinFrom` metres away, or
 * in `JoinWhile` seconds. Who was just told a move of their own gets no other before that is due, unless they see
 * the body `OwnWithin` metres from there.
 */
constexpr float JoinWithin = 0.1f;
constexpr float OwnWithin = 0.2f;
constexpr float JoinSpeed = 3.0f;
constexpr float JoinFrom = 15.0f;
constexpr float JoinWhile = 0.5f;

/**
 * How many messages a move takes, and to bring an object to where it is wherever it was.
 */
constexpr int MoveMessages = 2;
constexpr int BringMessages = 4;

bool has(const std::vector<int>& players, int playerid) {
	return std::find(players.begin(), players.end(), playerid) != players.end();
}

const Watcher* watcherOf(int playerid) {
	const std::vector<Watcher>& watchers = state().watchers;
	auto found = std::find_if(watchers.begin(), watchers.end(), [playerid](const Watcher& watcher) { return watcher.playerid == playerid; });
	return found == watchers.end() ? nullptr : &*found;
}

bool watching(int playerid) {
	return watcherOf(playerid) != nullptr;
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

Owed* owedTo(Body& body, int playerid) {
	auto found = std::find_if(body.owed.begin(), body.owed.end(), [playerid](const Owed& owed) { return owed.playerid == playerid; });
	return found == body.owed.end() ? nullptr : &*found;
}

void forgive(Body& body, int playerid) {
	body.owed.erase(std::remove_if(body.owed.begin(), body.owed.end(), [playerid](const Owed& owed) { return owed.playerid == playerid; }), body.owed.end());
}

void owe(Body& body, int playerid, const Shown& shown, bool lost = false) {
	std::vector<int>& owing = state().owing;
	if (body.owed.empty() && !has(owing, slotOf(body))) {
		owing.push_back(slotOf(body));
	}
	body.owed.push_back({ playerid, shown, lost });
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
	Move theirs = move;
	theirs.from += originFrom(body, turnedFrom);
	theirs.target += originFrom(body, toJolt(move.turnOfCopies));
	theirs.rotation = move.turnOfCopies;
	return theirs;
}

/**
 * How something the game may push is turned before a move that is shorter than `ShortWay`, if at all.
 */
bool turnsFirst(const Body& body, int objectid, JPH::QuatArg from, const Move& move, Vector3& turned) {
	float way = glm::distance(move.from, move.target);
	JPH::Quat to = toJolt(move.rotation);
	if (way >= ShortWay || objectid == body.carrierid || !gameMoves(body.shownModel)) {
		return false;
	}
	turned = anglesOf(body.shown, from.SLERP(to, 1.0f - way / ShortWay).Normalized());
	return true;
}

void tell(const host::Audience& audience, int objectid, const Move& move, float behind, const Vector3* turned = nullptr) {
	if (move.ahead > 0.0f) {
		host::tellPlace(audience, objectid, move.from);
	}
	host::tellMove(audience, objectid, turned, move.from, move.target, move.rotation, move.toldSpeed(behind));
	if (move.ahead > 0.0f) {
		host::tellPlace(audience, objectid, move.from + (move.target - move.from) * move.ahead);
	}
}

/**
 * Tells one player a move of the carried object or the copy of a body.
 */
void tellOne(const Body& body, int playerid, int objectid, const Shown& shown, const Move& move, float behind) {
	int seen = idFor(body, objectid, playerid);
	if (seen >= 0) {
		Vector3 turned;
		tell({ playerid, {}, true, move.fleeting }, seen, move, behind, turnsFirst(body, objectid, turnNow(shown), move, turned) ? &turned : nullptr);
	}
}

/**
 * What is left of a frame of a player who sees a body once their game reads its move. Where their frames are not
 * known most have long ones, but it must not fall behind the vehicle that pushes it, which touched it less than
 * `TouchTime` seconds ago.
 */
float restOfFrame(const Body& body, int playerid) {
	float frame = frameOf(playerid);
	if (frame <= 0.0f) {
		frame = body.heldUntil - state().now > RamTime - TouchTime ? QuickFrame : UsualFrame;
	}
	return frame - (body.light || body.loose ? ReadInCrowd : ReadAfter);
}

/**
 * What is left of the move that something is shown on.
 */
Move restOf(const Shown& shown) {
	return { placeNow(shown), shown.to, shown.rotation, float(shown.sentAt + shown.duration - state().now), 0.0f };
}

/**
 * Brings the carried object or the copy of a body to where a player is shown it, on the move it is in.
 */
void bring(const Body& body, int playerid, int objectid, const Shown& told) {
	host::Audience player{ playerid, {} };
	int seen = idFor(body, objectid, playerid);
	if (seen < 0) {
		return;
	}
	const Shown shown = objectid == moverOf(body) ? told : ofCopies(told);
	JPH::Quat turn = turnNow(shown);
	Move rest = restOf(shown);
	if (objectid != moverOf(body)) {
		rest.turnOfCopies = shown.rotation;
		rest = copied(body, rest, turn);
	}
	Vector3 rotation = anglesOf(shown, turn);
	if (objectid == moverOf(body)) {
		rest.rotation = turnOfMover(body, rest.rotation);
		rotation = turnOfMover(body, rotation);
	}
	host::tellStop(player, seen);
	host::tellPlace(player, seen, rest.from);
	turnsFirst(body, objectid, turn, rest, rotation);
	host::tellTurn(player, seen, rotation);
	if (!stands(shown) && rest.from != rest.target) {
		host::tellMove(player, seen, nullptr, rest.from, rest.target, rest.rotation, rest.toldSpeed(restOfFrame(body, playerid)));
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
	Body& body = *findBody(standIn.phys);
	const Shown& shown = shownTo(body, standIn.playerid);
	int mover = idFor(body, moverOf(body), standIn.playerid);
	forgive(body, standIn.playerid);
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
		if (standIn.turned) {
			showTurned(body, { standIn.playerid });
		} else if (seen >= 0) {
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

/**
 * Whether the middle of a body is past the end that a vehicle goes with.
 */
bool isAhead(const Body& body, const JPH::BodyID& vehicle) {
	const JPH::BodyInterface& bodies = state().system->GetBodyInterfaceNoLock();
	JPH::Quat back = bodies.GetRotation(vehicle).Conjugated();
	JPH::Vec3 from = back * JPH::Vec3(bodies.GetCenterOfMassPosition(body.id) - bodies.GetCenterOfMassPosition(vehicle));
	JPH::AABox box = bodies.GetShape(vehicle)->GetLocalBounds();
	return (back * bodies.GetLinearVelocity(vehicle)).GetY() > 0.0f ? from.GetY() > box.mMax.GetY() : from.GetY() < box.mMin.GetY();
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

bool presses(const JPH::AABox& box, JPH::Vec3Arg from, JPH::Vec3Arg velocity, float wide, float early = 0.0f) {
	return velocity.Length() > BumpSpeed && nears(box, from, velocity, wide, Pressing + early);
}

/**
 * How much later than others a player may hear of what got lost on its way to them.
 */
float lateFor(int playerid) {
	return playerid >= 0 ? float(LostPings) * host::ping(playerid) : 0.0f;
}

void keepCopies(const Body& body) {
	for (StandIn& standIn : state().standIns) {
		if (standIn.phys == slotOf(body)) {
			standIn.until = std::max(standIn.until, state().now + NearTime);
		}
	}
}

/**
 * Who is on foot where a body may get to in `seconds`, or may get to it.
 */
std::vector<JPH::BodyID> onItsWay(const Body& body, JPH::Vec3Arg velocity, float seconds) {
	const State& s = state();
	JPH::Vec3 middle(s.system->GetBodyInterfaceNoLock().GetCenterOfMassPosition(body.id));
	JPH::AABox around = JPH::AABox::sFromTwoPoints(middle, middle + velocity * seconds);
	around.ExpandBy(JPH::Vec3::sReplicate(body.reach + Berth + FastestFeet * seconds));
	JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> found;
	s.system->GetBroadPhaseQuery().CollideAABox(around, found, onlyPlayerLayer(), {});
	std::vector<JPH::BodyID> feet;
	std::copy_if(found.mHits.begin(), found.mHits.end(), std::back_inserter(feet), [&](const JPH::BodyID& id) {
		Kind kind = kindOf(recalledData(id));
		return (kind == Kind::Player || kind == Kind::Actor) && s.bodyContexts[id.GetIndex()].matches({ body.world, body.interior });
	});
	return feet;
}

void addMover(Body& body, int playerid) {
	Echo& echo = *body.echo;
	if (has(echo.movers, playerid)) {
		return;
	}
	const Owed* owed = owedTo(body, playerid);
	Vector3 from = placeNow(owed != nullptr ? owed->shown : echo.shown);
	forgive(body, playerid);
	if (glm::distance(from, placeNow(body.shown)) > Alike) {
		Move move{ from, body.shown.to, body.shown.rotation, std::max(float(body.shown.sentAt + body.shown.duration - state().now), JoinTime), 0.0f, 0.0f, false, false, body.shown.copies.rotation };
		const StandIn* standIn = standInOf(body, playerid);
		if (standIn != nullptr && standIn->stage == Stage::Stands) {
			Shown copies = ofCopies(echo.shown);
			tellOne(body, playerid, standIn->objectids.front(), copies, copied(body, move, turnNow(copies)), restOfFrame(body, playerid));
		} else {
			move.rotation = turnOfMover(body, move.rotation);
			tellOne(body, playerid, moverOf(body), echo.shown, move, restOfFrame(body, playerid));
		}
	}
	echo.movers.push_back(playerid);
}

Echo& startEcho(Body& body) {
	body.echo = std::make_unique<Echo>();
	state().echoes = true;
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
 * How far off one way to show a body is from another `at` a time, by its place or its turn.
 */
float apartAt(const Body& body, const Shown& one, const Shown& other, double at, bool turns = true) {
	float turned = !turns || body.light || body.round ? 0.0f : angleBetween(turnAt(one, at), turnAt(other, at)) * body.lever;
	return std::max(glm::distance(placeAt(one, at), placeAt(other, at)), turned);
}

/**
 * How much of what a player is owed of a body `far` from them they would notice before they are looked after
 * again, or nothing.
 */
float noticed(const Body& body, const Owed& owed, float far) {
	const Shown& shown = shownTo(body, owed.playerid);
	double now = state().now;
	float off = owed.lost ? FLT_MAX : std::max(apartAt(body, owed.shown, shown, now), apartAt(body, owed.shown, shown, now + FarEvery, false));
	return off > std::max(Noticed * far, now < owed.nextAt ? OwnWithin : 0.0f) ? off / std::max(far, 1.0f) : 0.0f;
}

/**
 * How many metres a second a player may see a body go that is `off` from its place and `far` from them.
 */
float joinPace(float far, float off = 0.0f) {
	return std::max(JoinSpeed * std::max(far / JoinFrom, 1.0f), off / JoinWhile);
}

/**
 * Tells a player what they are owed of a body, which goes on from where they see it. Who `may` join the others and
 * sees it about where they do is owed nothing from then on. Who has a connection for a `load` times less than there
 * is to tell gets longer moves.
 */
bool pay(Body& body, int playerid, float far, bool may, float load) {
	Owed& owed = *owedTo(body, playerid);
	const Shown& shown = shownTo(body, playerid);
	float off = apartAt(body, owed.shown, shown, state().now);
	if (!owed.lost && stands(shown) && stands(owed.shown) && off < Alike) {
		forgive(body, playerid);
		return true;
	}
	bool goes = body.echo == nullptr && body.every > 0.0f;
	if (!owed.lost && !goes && !stands(owed.shown) && glm::distance(owed.shown.to, shown.to) < Alike) {
		return true;
	}
	bool joins = may && (owed.lost || off < JoinWithin);
	float pace = joinPace(far, off);
	if (!takeRoom(playerid, owed.lost ? BringMessages : MoveMessages, rankOf(body), !owed.lost && isFollowed(body))) {
		return false;
	}
	if (owed.lost) {
		bring(body, playerid, moverOf(body), shown);
		owed.shown = shown;
		owed.lost = false;
	} else if (goes && !joins && far < ToldWithin) {
		owed.nextAt = state().now + moveOwn(body, owed.shown, std::max(load, 1.0f), pace);
	} else {
		float seconds = std::max({ float(shown.sentAt + shown.duration - state().now), JoinTime, off / pace });
		move(body, owed.shown, shown.to, seconds, shown.heading);
	}
	if (joins) {
		forgive(body, playerid);
	}
	return true;
}

/**
 * Who is told the next move of a body that they are `shown`, of all `but` some. The rest are owed it. Who was owed
 * others and still sees the body about there goes on with this one.
 */
std::vector<int> whoHears(Body& body, const Shown& shown, const std::vector<int>& but) {
	const State& s = state();
	std::vector<uint8_t> out(s.playerThere.size(), 0);
	for (int playerid : but) {
		out[size_t(playerid)] = 1;
	}
	Vector3 place = placeNow(shown);
	std::vector<int> players;
	for (const Owed& owed : body.owed) {
		out[size_t(owed.playerid)] = 1;
		const Watcher* watcher = watcherOf(owed.playerid);
		if (body.echo == nullptr && !owed.lost && watcher != nullptr && glm::distance(watcher->position, place) < ToldWithin && apartAt(body, owed.shown, shown, s.now) < JoinWithin && takeRoom(owed.playerid, MoveMessages, rankOf(body), isFollowed(body))) {
			players.push_back(owed.playerid);
		}
	}
	for (int playerid : players) {
		forgive(body, playerid);
	}
	for (const Watcher& watcher : s.watchers) {
		if (out[size_t(watcher.playerid)] != 0) {
			continue;
		}
		if (!body.split || (glm::distance(watcher.position, place) < ToldWithin && takeRoom(watcher.playerid, MoveMessages, rankOf(body), isFollowed(body)))) {
			players.push_back(watcher.playerid);
		} else {
			owe(body, watcher.playerid, shown);
		}
	}
	return players;
}

/**
 * How long after its last move a body may still get one that was lost on its way to a player.
 */
double waitsFor() {
	double wait = SettleTime;
	for (const Watcher& watcher : state().watchers) {
		wait = std::max(wait, LostPings * double(host::ping(watcher.playerid)));
	}
	return wait;
}

/**
 * Puts the objects of a body that came to rest there for the server too, and for who was not told of it. Who sees
 * it may still see it on its way, later than was worked out, so to them it goes there. So it does for who may have
 * got a lost move after the last one, for up to `wait` seconds.
 */
void settle(Body& body, double wait) {
	const State& s = state();
	int index = slotOf(body);
	double restsAt = body.shown.sentAt + body.shown.duration;
	if (body.every > 0.0f || s.now < restsAt + wait) {
		return;
	}
	if (std::any_of(s.standIns.begin(), s.standIns.end(), [index](const StandIn& standIn) { return standIn.phys == index && standIn.stage == Stage::Stands; })) {
		return;
	}
	int objectid = moverOf(body);
	Vector3 rotation = turnOfMover(body, body.shown.rotation);
	std::vector<int> unseeing;
	std::vector<std::pair<int, float>> seeing;
	for (const Owed& owed : body.owed) {
		const Watcher* watcher = watcherOf(owed.playerid);
		float far = watcher != nullptr ? glm::distance(watcher->position, body.shown.to) : FLT_MAX;
		if (far > OutOfView) {
			unseeing.push_back(owed.playerid);
		} else if (s.now < owed.nextAt || noticed(body, owed, far) > 0.0f) {
			return;
		} else {
			seeing.emplace_back(owed.playerid, joinPace(far));
		}
	}
	for (const Watcher& watcher : s.watchers) {
		if (owedTo(body, watcher.playerid) == nullptr && (body.shown.fleeting || resentSince(watcher.playerid, body.shown.sentAt))) {
			seeing.emplace_back(watcher.playerid, joinPace(glm::distance(watcher.position, body.shown.to)));
		}
	}
	host::Audience others;
	for (const Watcher& watcher : s.watchers) {
		if (!has(unseeing, watcher.playerid)) {
			others.but.push_back(watcher.playerid);
		}
	}
	if (body.sync == Sync::Script) {
		moveStreamed(body, objectid, body.shown.to, 0.0f, rotation, 0.0f);
	} else {
		host::settleObject(objectid, body.shown.to, rotation);
		host::tellStop(others, objectid);
		host::tellPlace(others, objectid, body.shown.to);
		host::tellTurn(others, objectid, rotation);
		for (auto [playerid, pace] : seeing) {
			host::Audience player{ playerid, {} };
			host::tellMove(player, objectid, nullptr, body.shown.to, body.shown.to, rotation, pace);
		}
	}
	body.owed.clear();
	body.adrift = false;
}

}

const Shown& shownTo(const Body& body, int playerid) {
	return body.echo == nullptr || has(body.echo->movers, playerid) ? body.shown : body.echo->shown;
}

/**
 * How a player sees a body, who may still be owed its last moves.
 */
const Shown& seenBy(const Body& body, int playerid) {
	auto owed = std::find_if(body.owed.begin(), body.owed.end(), [playerid](const Owed& one) { return one.playerid == playerid; });
	return owed != body.owed.end() ? owed->shown : shownTo(body, playerid);
}

/**
 * How far from where a body is a player sees it.
 */
JPH::Vec3 behindFor(const Body& body, int playerid) {
	const JPH::BodyInterface& bodies = state().system->GetBodyInterfaceNoLock();
	return JPH::Vec3(toJoltPoint(placeNow(seenBy(body, playerid))) - bodies.GetPosition(body.id)) - bodies.GetRotation(body.id) * body.pivot;
}

void halt(const Body& body, const std::vector<int>& players) {
	for (int playerid : players) {
		int seen = idFor(body, moverOf(body), playerid);
		if (seen >= 0) {
			host::tellStop({ playerid, {}, true, seenBy(body, playerid).fleeting }, seen);
		}
	}
}

void goOn(const Body& body, const std::vector<int>& players) {
	for (int playerid : players) {
		const Shown& shown = seenBy(body, playerid);
		if (!stands(shown)) {
			Move rest = restOf(shown);
			rest.rotation = turnOfMover(body, rest.rotation);
			rest.fleeting = shown.fleeting;
			tellOne(body, playerid, moverOf(body), shown, rest, restOfFrame(body, playerid));
		}
	}
}

float frameSeen(const Body& body) {
	Vector3 place = placeNow(body.shown);
	float frames = 0.0f;
	int players = 0;
	for (const Watcher& watcher : state().watchers) {
		float frame = frameOf(watcher.playerid);
		if (frame > 0.0f && glm::distance(watcher.position, place) < SeenFrom) {
			frames += frame;
			++players;
		}
	}
	return players > 0 ? frames / float(players) : ClientFrame;
}

float restOfFrames(const Body& body, const std::vector<int>& but) {
	float rests = 0.0f;
	int players = 0;
	for (int playerid : onlookers(body)) {
		if (!has(but, playerid)) {
			rests += restOfFrame(body, playerid);
			++players;
		}
	}
	return players > 0 ? rests / float(players) : UsualFrame;
}

void tellMove(Body& body, const Shown& shown, const Move& move) {
	State& s = state();
	const Echo* echo = body.echo.get();
	int objectid = moverOf(body);
	bool streamed = body.sync == Sync::Script;
	if (!streamed && !host::objectExists(objectid)) {
		return;
	}
	Move own = move;
	own.rotation = turnOfMover(body, move.rotation);
	auto alone = std::find_if(body.owed.begin(), body.owed.end(), [&shown](const Owed& owed) { return &owed.shown == &shown; });
	if (alone != body.owed.end()) {
		tellOne(body, alone->playerid, objectid, shown, own, restOfFrame(body, alone->playerid));
		return;
	}
	int brusher = move.anew ? s.vehicleDrivers[size_t(body.brushedBy)] : -1;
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
			Shown copies = ofCopies(shown);
			JPH::Quat turn = turnNow(copies);
			Move theirs = copied(body, move, turn);
			float behind = restOfFrame(body, standIn.playerid);
			bool anew = move.anew && (brusher < 0 || brusher == standIn.playerid) && standIn.objectids.size() == 1;
			if (!anew || !host::tellAnew(standIn.playerid, standIn.objectids.front(), anglesOf(copies, turn), theirs.from, theirs.target, theirs.rotation, theirs.toldSpeed(behind))) {
				tellOne(body, standIn.playerid, standIn.objectids.front(), copies, theirs, behind);
			}
		}
		if (standIn.stage == Stage::Stands) {
			others.but.push_back(standIn.playerid);
		}
	}
	bool moves = echo != nullptr && &shown == &body.shown;
	if (echo != nullptr && !moves) {
		std::copy_if(echo->movers.begin(), echo->movers.end(), std::back_inserter(others.but), [&](int playerid) { return !has(others.but, playerid); });
	}
	std::vector<int> hearers = moves ? std::vector<int>() : whoHears(body, shown, others.but);
	bool all = body.owed.empty();
	if (echo == nullptr && others.but.empty() && all && !body.adrift && (streamed || !host::tellsApart())) {
		if (streamed) {
			moveStreamed(body, objectid, own.target, own.toldSpeed(restOfFrames(body)), own.rotation, own.ahead);
			return;
		}
		if (own.ahead > 0.0f) {
			host::shiftObject(objectid, own.from);
		}
		// One that still goes for a client and no longer for the server would leap to the end of its last move.
		host::stopObject(objectid);
		Vector3 turned;
		if (turnsFirst(body, objectid, turnNow(shown), own, turned)) {
			host::turnObject(objectid, turned);
		}
		host::moveObject(objectid, own.target, own.rotation, own.toldSpeed(restOfFrames(body)));
		if (own.ahead > 0.0f) {
			host::shiftObject(objectid, own.from + (own.target - own.from) * own.ahead);
		}
		return;
	}
	others.unordered = true;
	others.fleeting = own.fleeting;
	body.adrift = true;
	setApart(body);
	if (!streamed && body.carrierid < 0 && &shown == &body.shown) {
		host::moveSilently(objectid, own.from, own.target, own.rotation, own.toldSpeed(restOfFrames(body)));
	}
	if (moves) {
		for (int playerid : echo->movers) {
			if (!has(others.but, playerid)) {
				tellOne(body, playerid, objectid, shown, own, restOfFrame(body, playerid));
			}
		}
		return;
	}
	if (!streamed && all) {
		Vector3 turned;
		tell(others, objectid, own, restOfFrames(body, others.but), turnsFirst(body, objectid, turnNow(shown), own, turned) ? &turned : nullptr);
		return;
	}
	for (int playerid : hearers) {
		tellOne(body, playerid, objectid, shown, own, restOfFrame(body, playerid));
	}
}

void tellOwed() {
	State& s = state();
	s.owing.erase(std::remove_if(s.owing.begin(), s.owing.end(), [&s](int index) { return !s.bodies[size_t(index)].used || s.bodies[size_t(index)].owed.empty(); }), s.owing.end());
	if (s.owing.empty()) {
		return;
	}
	struct Debt {
		int playerid;
		int index;
		float seen;
		float far;
	};
	std::vector<Debt> debts;
	std::vector<const Watcher*> watchers(s.playerThere.size(), nullptr);
	std::vector<float> wants(s.playerThere.size(), 0.0f);
	for (const Watcher& watcher : s.watchers) {
		watchers[size_t(watcher.playerid)] = &watcher;
	}
	const int every = std::max(int(FarEvery * s.settings.rate), 1);
	s.farTurn = (s.farTurn + 1) % every;
	for (int index : s.owing) {
		const Body& body = s.bodies[size_t(index)];
		Vector3 place = placeNow(body.shown);
		for (const Owed& owed : body.owed) {
			const Watcher* watcher = watchers[size_t(owed.playerid)];
			if (watcher == nullptr) {
				continue;
			}
			float far = glm::distance(watcher->position, place);
			bool near = far < ToldWithin;
			if (!near && (owed.playerid % every != s.farTurn || far > OutOfView)) {
				continue;
			}
			debts.push_back({ owed.playerid, index, noticed(body, owed, far), far });
			wants[size_t(owed.playerid)] += near && body.every > 0.0f ? 1.0f / body.every : 0.0f;
		}
	}
	std::sort(debts.begin(), debts.end(), [](const Debt& first, const Debt& second) { return first.playerid != second.playerid ? first.playerid < second.playerid : first.seen > second.seen; });
	int full = -1;
	for (const Debt& debt : debts) {
		if (debt.playerid == full) {
			continue;
		}
		float load = wants[size_t(debt.playerid)] / movesFor(debt.playerid);
		bool may = debt.far < ToldWithin && load <= 1.0f;
		if (((may && s.bodies[size_t(debt.index)].every <= 0.0f) || debt.seen > 0.0f) && !pay(s.bodies[size_t(debt.index)], debt.playerid, debt.far, may, load)) {
			full = debt.playerid;
		}
	}
}

float outrunsFrom(int playerid) {
	return std::min(FastVehicle, LateWay / std::max(lateFor(playerid), 0.001f));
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
	float soon = Meeting + leadOf(vehicle);
	float early = lateFor(vehicle.driver);
	bool outruns = pace.Length() >= outrunsFrom(vehicle.driver);
	bool late = pace.Length() * early >= LateWay;
	std::vector<int> movable = s.carriedBodies;
	movable.insert(movable.end(), s.looseBodies.begin(), s.looseBodies.end());
	for (int index : movable) {
		Body& body = s.bodies[size_t(index)];
		if (!body.used || body.hinge != InvalidJoint || !around.matches({ body.world, body.interior })) {
			continue;
		}
		JPH::Vec3 from(bodies.GetCenterOfMassPosition(body.id) - middle);
		JPH::Vec3 comes = back * (bodies.GetLinearVelocity(body.id) - pace);
		if (!gameMoves(body.shownModel)) {
			continue;
		}
		if (!nears(shape->GetLocalBounds(), back * from, comes, body.reach + Berth, Approach + early)) {
			// One that flies ahead is caught up with again.
			if (outruns && from.Dot(pace) > 0.0f && gapTo(shape->GetLocalBounds(), back * from) < pace.Length() * Approach) {
				keepCopies(body);
				if (late) {
					body.nearUntil = std::max(body.nearUntil, s.now + NearTime);
					body.anewFrom = s.now + NearTime;
				}
			}
			continue;
		}
		if (nears(shape->GetLocalBounds(), back * from, comes, body.reach + Berth, soon)) {
			body.firstUntil = s.firstUntil = s.now + Meeting;
		}
		body.nearUntil = s.now + (isAmongMany(body) ? NearTime : FreeTime);
		body.reachedAt = s.now + std::max(gapTo(shape->GetLocalBounds(), back * from) - body.reach, 0.0f) / std::max(comes.Length(), PushSpeed);
		if (late) {
			body.anewFrom = s.now + NearTime;
		}
		// A carrier would only make a wall of it by now.
		if (body.loose && (s.now < body.looseUntil || (outruns && body.reachedAt < s.now + Pressing + early))) {
			body.looseUntil = s.now + FreeTime;
		}
		if (s.now < body.heldUntil && pace.Length() >= PushSpeed) {
			body.heldUntil = std::max(body.heldUntil, s.now + FreeTime);
		} else {
			// One on its roof would brake it, however slow it is, and lies on nothing else there.
			bool over = pace.Length() >= PushSpeed && (back * from).GetZ() > shape->GetLocalBounds().mMax.GetZ();
			if (!outruns && !over) {
				continue;
			}
			standAside(body, presses(shape->GetLocalBounds(), back * from, comes, body.reach, early));
			// Without room for a copy it goes loose, which leaves the room of its carrier to the next one.
			if (outruns && body.light && !hasStandIn(body)) {
				letLoose(body);
				body.looseUntil = s.now + FreeTime;
			}
		}
	}
}

bool mayHurt(const Body& body) {
	const JPH::BodyInterface& bodies = state().system->GetBodyInterfaceNoLock();
	JPH::Vec3 velocity = bodies.GetLinearVelocity(body.id);
	if (velocity.Length() >= HarmSpeed) {
		return false;
	}
	JPH::AABox ped = pedShape()->GetLocalBounds();
	JPH::RVec3 middle = bodies.GetCenterOfMassPosition(body.id);
	int near = 0;
	for (const JPH::BodyID& id : onItsWay(body, velocity, Approach)) {
		JPH::Vec3 from(middle - bodies.GetCenterOfMassPosition(id));
		if (!nears(ped, from, velocity - bodies.GetLinearVelocity(id), body.reach + Beside)) {
			continue;
		}
		JPH::Vec3 way = (ped.GetClosestPoint(from) - from).NormalizedOr(JPH::Vec3::sZero());
		if (++near == 2 || way.Dot(velocity) > HurtsFrom) {
			return true;
		}
	}
	return false;
}

void spare() {
	State& s = state();
	const JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	JPH::AABox ped = pedShape()->GetLocalBounds();
	for (int index : s.carriedBodies) {
		Body& body = s.bodies[size_t(index)];
		JPH::Vec3 velocity = bodies.GetLinearVelocity(body.id);
		if (velocity.Length() < HarmSpeed || body.light || body.hinge != InvalidJoint || !gameMoves(body.shownModel)) {
			continue;
		}
		JPH::RVec3 middle = bodies.GetCenterOfMassPosition(body.id);
		for (const JPH::BodyID& id : onItsWay(body, velocity, Approach)) {
			uint64_t data = recalledData(id);
			JPH::Vec3 from(middle - bodies.GetCenterOfMassPosition(id));
			JPH::Vec3 way = (ped.GetClosestPoint(from) - from).NormalizedOr(JPH::Vec3::sZero());
			JPH::Vec3 comes = velocity - bodies.GetLinearVelocity(id);
			bool touches = s.system->WereBodiesInContact(body.id, id);
			if (touches || way.Dot(velocity) <= HarmSpeed || !nears(ped, from, comes, body.reach + Berth)) {
				continue;
			}
			bool pressing = presses(ped, from, comes, body.reach);
			if (kindOf(data) == Kind::Actor) {
				standAside(body, pressing);
			} else if (watching(indexOf(data))) {
				giveCopies(body, { indexOf(data) }, pressing);
			}
		}
	}
}

bool meetsSomeone(const Body& body, float wide) {
	const State& s = state();
	if (s.now < std::max(body.nearUntil, body.heldUntil)) {
		return true;
	}
	const JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	JPH::AABox ped = pedShape()->GetLocalBounds();
	JPH::Vec3 velocity = bodies.GetLinearVelocity(body.id);
	float reach = body.reach + Beside + wide;
	std::vector<JPH::BodyID> feet = onItsWay(body, velocity, Touching);
	return std::any_of(feet.begin(), feet.end(), [&](const JPH::BodyID& id) {
		uint64_t data = recalledData(id);
		int playerid = kindOf(data) == Kind::Player ? indexOf(data) : -1;
		float soon = Touching + (playerid >= 0 ? host::ping(playerid) : 0.0f);
		JPH::Vec3 from(bodies.GetCenterOfMassPosition(body.id) - bodies.GetCenterOfMassPosition(id));
		JPH::Vec3 comes = velocity - bodies.GetLinearVelocity(id);
		if (nears(ped, from, comes, reach, soon) || (wide > 0.0f && gapTo(ped, from) < reach)) {
			return true;
		}
		JPH::Vec3 behind = behindFor(body, playerid);
		return behind.Length() > Alike && nears(ped, from + behind, comes - behind / Touching, reach, soon);
	});
}

float waitOf(const Body& body) {
	float wait = farOf(body) / FastestFeet;
	double now = state().now;
	return body.reachedAt > now ? std::min(wait, float(body.reachedAt - now)) : wait;
}

void standAside(const Body& body, bool pressing) {
	if (body.carrierid < 0 || !gameMoves(body.shownModel)) {
		return;
	}
	giveCopies(body, onlookers(body), pressing);
}

Rank rankOf(const Body& body) {
	return state().now < body.firstUntil ? Rank::First : Rank::Usual;
}

float keptShare() {
	return state().now < state().firstUntil ? KeptShare : 0.0f;
}

bool hasStandIn(const Body& body) {
	const std::vector<StandIn>& standIns = state().standIns;
	return std::any_of(standIns.begin(), standIns.end(), [index = slotOf(body)](const StandIn& standIn) { return standIn.phys == index; });
}

bool turnsUnseen(const Body& body, int playerid) {
	StandIn* standIn = standInOf(body, playerid);
	if (standIn == nullptr || standIn->stage != Stage::Stands) {
		return false;
	}
	standIn->turned = true;
	return true;
}

int runnerInto(const Body& body) {
	const State& s = state();
	if (s.now >= body.brushedUntil) {
		return -1;
	}
	float pace = s.system->GetBodyInterfaceNoLock().GetLinearVelocity(s.vehicleBodies[size_t(body.brushedBy)]).Length();
	return pace >= FastVehicle ? s.vehicleDrivers[size_t(body.brushedBy)] : -1;
}

bool turnsOnItsWay(const Body& body) {
	return !body.light || hasStandIn(body);
}

void mendStandIns(const Body& body) {
	for (const StandIn& standIn : state().standIns) {
		if (standIn.phys != slotOf(body) || standIn.stage != Stage::Stands) {
			continue;
		}
		const Shown& shown = shownTo(body, standIn.playerid);
		Shown copies = ofCopies(shown);
		JPH::Quat turn = turnNow(copies);
		host::renewCopies(standIn.playerid, standIn.objectids, placeNow(shown) + originFrom(body, turn), anglesOf(copies, turn));
		bring(body, standIn.playerid, standIn.objectids.front(), shown);
	}
}

void settleRams() {
	State& s = state();
	const JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	for (const Ram& ram : s.rams) {
		Body& body = *findBody(ram.phys);
		int playerid = ram.kind == Kind::Player ? ram.id : -1;
		bool drives = ram.kind == Kind::Vehicle || ram.kind == Kind::Tail;
		// What a copy took goes with it, but in a crowd that stays and wears out on the others.
		if (drives && (!hasStandIn(body) || isAmongMany(body))) {
			mayBreak(body);
		}
		// The body of a vehicle goes ahead of where it is seen, which its tail does not.
		if (ram.kind == Kind::Tail || (drives && s.vehicleTails[size_t(ram.id)].IsInvalid() && !isAhead(body, s.vehicleBodies[size_t(ram.id)]))) {
			body.brushedUntil = s.now + BrushTime;
			body.brushedBy = ram.id;
		}
		if (ram.kind == Kind::Tail) {
			continue;
		}
		if (ram.kind == Kind::Vehicle) {
			if (bodies.GetLinearVelocity(s.vehicleBodies[size_t(ram.id)]).Length() <= PushSpeed) {
				continue;
			}
			if (ram.grazes || isAmongMany(body)) {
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
	bool settles = s.now >= s.settleDue;
	if (!settles && !s.echoes) {
		return;
	}
	if (settles) {
		s.settleDue = s.now + SettleEvery;
	}
	double wait = settles ? waitsFor() : 0.0;
	s.echoes = false;
	for (size_t at = 0; at != s.apart.size();) {
		Body* body = findBody(s.apart[at]);
		if (body != nullptr && body->echo != nullptr) {
			tellOthers(*body, float(elapsed));
		} else if (settles && body != nullptr && body->adrift) {
			settle(*body, wait);
		}
		if (body != nullptr && (body->echo != nullptr || body->adrift)) {
			s.echoes = s.echoes || body->echo != nullptr;
			++at;
		} else {
			s.apart.erase(s.apart.begin() + std::ptrdiff_t(at));
		}
	}
}

void uniteViews(Body& body) {
	State& s = state();
	body.echo.reset();
	body.owed.clear();
	for (StandIn& standIn : s.standIns) {
		if (standIn.phys == slotOf(body) && standIn.stage != Stage::Leaves) {
			leave(standIn);
		}
	}
}

void rememberViews(Body& body) {
	body.behind.clear();
	Vector3 place = placeNow(body.shown);
	auto add = [&body, place](int playerid, const Shown& shown) {
		const Watcher* watcher = watcherOf(playerid);
		Vector3 off = placeNow(shown) - place;
		if (watcher != nullptr && glm::length(off) > std::max(Noticed * glm::distance(watcher->position, place), Alike)) {
			body.behind.push_back({ playerid, off });
		}
	};
	for (const Owed& owed : body.owed) {
		if (!owed.lost) {
			add(owed.playerid, owed.shown);
		}
	}
	if (body.echo != nullptr && glm::distance(placeNow(body.echo->shown), place) > Alike) {
		for (const Watcher& watcher : state().watchers) {
			if (owedTo(body, watcher.playerid) == nullptr) {
				add(watcher.playerid, shownTo(body, watcher.playerid));
			}
		}
	}
	uniteViews(body);
}

void partViews(Body& body) {
	for (const Behind& behind : body.behind) {
		int seen = idFor(body, moverOf(body), behind.playerid);
		if (seen < 0) {
			continue;
		}
		Shown shown = body.shown;
		shown.from = shown.to = placeNow(shown) + behind.off;
		host::tellPlace({ behind.playerid, {} }, seen, shown.to);
		owe(body, behind.playerid, shown);
		body.adrift = true;
		setApart(body);
	}
	body.behind.clear();
}

void forgetViewer(int playerid) {
	State& s = state();
	s.standIns.erase(std::remove_if(s.standIns.begin(), s.standIns.end(), [playerid](const StandIn& standIn) { return standIn.playerid == playerid; }), s.standIns.end());
	for (int index : s.owing) {
		forgive(s.bodies[size_t(index)], playerid);
	}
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
		Body* body = findBody(index);
		if (body != nullptr && body->adrift) {
			forgive(*body, playerid);
			owe(*body, playerid, shownTo(*body, playerid), true);
		}
	}
}

}
