#include "physics.hpp"

#include "host.hpp"

#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseQuery.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>

#include <algorithm>
#include <iterator>
#include <utility>

namespace physics {

namespace {

/**
 * How often it is looked at how all are held, and while none moves and no player is within `AnewWithin` metres.
 */
constexpr double HoldEvery = 0.1;
constexpr double FarHoldEvery = 0.5;

/**
 * For so many seconds after something could have hurt somebody it is still held so that it does not.
 */
constexpr double TameTime = 0.6;

/**
 * The frames of the game take the longer for all that turn as they are carried the more of them are together, and
 * one of those wakes the loose ones it hits. So none does where `Crowded` are within `Crowd` metres of each other,
 * until there are fewer than `Sparse`.
 */
constexpr float Crowd = 8.0f;
constexpr int Crowded = 40;
constexpr int Sparse = 25;

/**
 * Each carried one that rests takes a little of the frames too, so only the `MostHeld` nearest to a player are, with
 * half of the carriers at most, and none of them farther than `TendedWithin` metres. The others that came to rest
 * within `AnewWithin` are made anew as they lie. No more than `MostSettled` are at once.
 */
constexpr size_t MostHeld = 120;
constexpr size_t MostSettled = 12;
constexpr float TendedWithin = 80.0f;
constexpr float AnewWithin = 300.0f;

/**
 * What moves faster than so many metres a second does move, and tumbles from so many radians a second.
 */
constexpr float Moves = 0.05f;
constexpr float Tumbles = 1.0f;

/**
 * What goes loose again is not to be touched even with so many metres more between.
 */
constexpr float Clear = 1.0f;

/**
 * How far below a body the ground is at least for it to fall.
 */
constexpr float Falls = 0.5f;

/**
 * How far off its turn, in radians, something held light is shown: near a player, more for each metre they are
 * away, at the most, and where it rests. It is turned on ahead by a part of that, so it is as often too late as
 * too early. Until it is `Overdue` times as much, only what the moves left free of a connection is taken for it.
 * Who is farther than `TurnedWithin` metres only sees it turned as it rests.
 */
constexpr float Askew = 0.01f;
constexpr float AskewAway = 0.003f;
constexpr float MostAskew = 0.25f;
constexpr float RestAskew = 0.01f;
constexpr float Ahead = 0.4f;
constexpr float LongestAhead = 0.05f;
constexpr float Overdue = 3.0f;
constexpr float TurnedWithin = 100.0f;
constexpr float TurnsASecond = 600.0f;
constexpr float OwedASecond = 60.0f;

/**
 * What a blow turned is shown to turn, not to have turned, and the simulation often takes back most of that in its
 * next step. So it turns each `TurnEvery` seconds, by a half of what is left or as far as it may be off.
 */
constexpr double TurnEvery = 1.0 / 60.0;

/**
 * How something is held, with how far the nearest player is and how soon somebody may be there. What rests held light
 * stays so whoever is near, so that is not looked at.
 */
struct Held {
	int index;
	float far;
	float wait;
	bool near;
	bool moves;
};

struct Turned {
	int index;
	float off;
	bool rests;
	JPH::Quat turn;
};

/**
 * Whether how a body is held may be chosen. What hangs turns about where it does, and what some have a copy of
 * waits until they do not.
 */
bool isFree(const Body& body) {
	return gameMoves(body.shownModel) && !hangs(body) && !hasStandIn(body);
}

bool isMoving(const Body& body) {
	const JPH::BodyInterface& bodies = state().system->GetBodyInterfaceNoLock();
	return bodies.IsActive(body.id) && (bodies.GetLinearVelocity(body.id).Length() > Moves || bodies.GetAngularVelocity(body.id).Length() * body.reach > Moves);
}

Held heldNow(const Body& body) {
	bool moves = isMoving(body);
	return { slotOf(body), farOf(body), waitOf(body), (moves || body.loose) && meetsSomeone(body), moves };
}

class Counting : public JPH::CollideShapeBodyCollector {
public:
	Counting(const Body& body, int enough) : body_(body), enough_(enough) {
	}

	void AddHit(const JPH::BodyID& id) override {
		const State& s = state();
		uint64_t data = recalledData(id);
		if (kindOf(data) != Kind::Object || !s.bodyContexts[id.GetIndex()].matches({ body_.world, body_.interior })) {
			return;
		}
		count_ += gameMoves(s.bodies[size_t(indexOf(data))].shownModel);
		if (isEnough()) {
			ForceEarlyOut();
		}
	}

	bool isEnough() const {
		return count_ >= enough_;
	}

private:
	const Body& body_;
	int enough_;
	int count_ = 0;
};

bool isCrowded(const Body& body, int enough) {
	const State& s = state();
	JPH::AABox around = s.system->GetBodyInterfaceNoLock().GetTransformedShape(body.id).GetWorldSpaceBounds();
	around.ExpandBy(JPH::Vec3::sReplicate(Crowd));
	Counting counting(body, enough);
	s.system->GetBroadPhaseQuery().CollideAABox(around, counting, onlyMoving(), {});
	return counting.isEnough();
}

/**
 * Whether something is to be held light so as not to hurt anybody on foot.
 */
bool isTame(Body& body) {
	double now = state().now;
	if (mayHurt(body)) {
		body.tameUntil = now + TameTime;
	}
	return now < body.tameUntil;
}

void goLoose(Body& body) {
	body.loose = true;
	state().looseBodies.push_back(slotOf(body));
}

/**
 * Which bodies stay where they are, by their slots: of these only what lies on something that does.
 */
std::vector<bool> stayingOf(std::vector<int> indices) {
	const State& s = state();
	const JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	auto heightOf = [&](int index) { return bodies.GetCenterOfMassPosition(s.bodies[size_t(index)].id).GetZ(); };
	std::sort(indices.begin(), indices.end(), [&](int a, int b) { return heightOf(a) < heightOf(b); });
	std::vector<bool> staying(s.bodies.size(), true);
	for (int index : indices) {
		staying[size_t(index)] = false;
	}
	for (int index : indices) {
		const Body& body = s.bodies[size_t(index)];
		JPH::BodyID met;
		bool lies = freeWay(bodies.GetShape(body.id), bodies.GetWorldTransform(body.id), JPH::Vec3(0.0f, 0.0f, -Falls), QueryFilter(body.world, metBy(body), body.interior, body.id), {}, &met) < 1.0f;
		uint64_t data = recalledData(met);
		staying[size_t(index)] = lies && (kindOf(data) != Kind::Object || staying[size_t(indexOf(data))]);
	}
	return staying;
}

/**
 * Whether something that lies loose moved since it was made. What the game had to push out of others on its way,
 * as it was shown late, never comes to rest there by itself and takes much of the frames.
 */
bool isWorn(const Body& body) {
	return body.loose && !state().system->GetBodyInterfaceNoLock().IsActive(body.id) && stands(body.shown) && body.shown.sentAt > body.anewAt;
}

/**
 * What rests nearest to those on foot. It is held as it is to be before they get there, as a change would be seen
 * once it moves.
 */
void listMet(std::vector<int>& met) {
	const State& s = state();
	for (const Watcher& watcher : s.watchers) {
		uint64_t data = recalledData(s.playerGaits[size_t(watcher.playerid)].nearest);
		const Body* body = kindOf(data) == Kind::Object ? findBody(indexOf(data)) : nullptr;
		if (body != nullptr && body->carrierid >= 0 && !body->light && isFree(*body) && !s.system->GetBodyInterfaceNoLock().IsActive(body->id)) {
			met.push_back(slotOf(*body));
		}
	}
}

/**
 * Puts what those on foot are nearest to before its carrier, of what a streamer shows.
 */
void putMetFirst() {
	const State& s = state();
	for (const Watcher& watcher : s.watchers) {
		uint64_t data = recalledData(s.playerGaits[size_t(watcher.playerid)].nearest);
		Body* body = kindOf(data) == Kind::Object ? findBody(indexOf(data)) : nullptr;
		if (body != nullptr && isFree(*body)) {
			putFirst(*body, watcher.playerid);
		}
	}
}

void forgetHeld(std::vector<int>& loose) {
	const std::vector<Body>& bodies = state().bodies;
	std::sort(loose.begin(), loose.end());
	loose.erase(std::unique(loose.begin(), loose.end()), loose.end());
	loose.erase(std::remove_if(loose.begin(), loose.end(), [&bodies](int index) { return !bodies[size_t(index)].used || !bodies[size_t(index)].loose; }), loose.end());
}

/**
 * How far off its turn something held light may be shown.
 */
float mostAskew(const Body& body) {
	return std::min(Askew + AskewAway * farOf(body), MostAskew);
}

/**
 * Turns only as far as is seen as one movement, or not at all so soon after the last time.
 */
bool eases(const Body& body, Turned& turned, float most) {
	float left = angleBetween(body.shown.heading, turned.turn);
	float part = std::max(0.5f * left, most) / std::max(left, most);
	turned.turn = body.shown.heading.SLERP(turned.turn, part);
	return state().now >= body.turnedAt + TurnEvery;
}

/**
 * How something held light is to be turned now, if it is to at all.
 */
bool isAskew(const Body& body, Turned& turned) {
	const JPH::BodyInterface& bodies = state().system->GetBodyInterfaceNoLock();
	turned.index = slotOf(body);
	turned.turn = bodies.GetRotation(body.id);
	turned.rests = !bodies.IsActive(body.id);
	float off = angleBetween(body.shown.heading, turned.turn);
	if (turned.rests || off < 0.5f * Askew) {
		turned.off = off / RestAskew;
		return turned.rests && (off > RestAskew || body.untold) && eases(body, turned, mostAskew(body));
	}
	float most = mostAskew(body);
	JPH::Vec3 spin = bodies.GetAngularVelocity(body.id);
	turned.off = off / (0.5f * most);
	turned.turn = (turnBy(spin, std::min(Ahead * most / std::max(spin.Length(), 0.001f), LongestAhead)) * turned.turn).Normalized();
	return turned.off > 1.0f && eases(body, turned, most);
}

/**
 * Whether there is a carrier for what somebody is near, if it takes that of something nobody gets to as soon.
 */
bool findRoom(const Held& held, CarrierRoom& room, std::vector<Held>::reverse_iterator& last, std::vector<Held>::reverse_iterator end) {
	State& s = state();
	const Body& body = s.bodies[size_t(held.index)];
	while (!room.take(body)) {
		last = std::find_if(last, end, [&](const Held& other) { return s.bodies[size_t(other.index)].sync == body.sync && isSpare(s.bodies[size_t(other.index)]); });
		if (last == end || last->wait <= held.wait) {
			return false;
		}
		Body& spared = s.bodies[size_t(last->index)];
		letLoose(spared);
		room.giveBack(spared);
		++last;
	}
	return true;
}

/**
 * Whether something held light may go loose as it tumbles. Later on it would be seen to turn all at once.
 */
bool breaksLoose(const Body& body) {
	return state().system->GetBodyInterfaceNoLock().GetAngularVelocity(body.id).Length() > Tumbles && isFree(body) && body.echo == nullptr && !meetsSomeone(body, Clear);
}

}

size_t mostLight() {
	return std::min(MostHeld, size_t(state().settings.carriers) / 2);
}

float farOf(const Body& body) {
	Vector3 place = placeNow(body.shown);
	float far = FLT_MAX;
	for (const Watcher& watcher : state().watchers) {
		far = std::min(far, glm::distance(watcher.position, place));
	}
	return far;
}

bool isSpare(const Body& body) {
	return body.light && isFree(body) && !meetsSomeone(body, Clear);
}

bool isAmongMany(const Body& body) {
	return isCrowded(body, body.light || body.loose ? Sparse : Crowded);
}

void takeOn(const std::vector<int>& indices, bool shown) {
	State& s = state();
	std::vector<std::pair<float, int>> soonest;
	std::transform(indices.begin(), indices.end(), std::back_inserter(soonest), [&s](int index) { return std::make_pair(waitOf(s.bodies[size_t(index)]), index); });
	std::sort(soonest.begin(), soonest.end());
	std::vector<int> turned;
	std::vector<int> light;
	std::vector<int> crowd;
	CarrierRoom room;
	for (const auto& [wait, index] : soonest) {
		Body& body = s.bodies[size_t(index)];
		bool alone = !gameMoves(body.shownModel) || hangs(body);
		if (!alone && (isCrowded(body, Crowded) || isTame(body))) {
			crowd.push_back(index);
		} else if (room.take(body) || alone) {
			turned.push_back(index);
		} else {
			goLoose(body);
		}
	}
	std::vector<bool> staying = stayingOf(shown ? std::vector<int>() : crowd);
	size_t rests = 0;
	for (int index : crowd) {
		Body& body = s.bodies[size_t(index)];
		bool near = !shown && meetsSomeone(body);
		bool stays = !shown && !near && staying[size_t(index)] && rests < mostLight() + MostSettled;
		if ((near || stays) && room.take(body)) {
			light.push_back(index);
			rests += stays;
		} else {
			goLoose(body);
		}
	}
	carry(turned);
	carry(light, true);
}

void tendSoon() {
	State& s = state();
	s.holdsDue = std::min(s.holdsDue, s.now + HoldEvery);
}

void tendHolds() {
	State& s = state();
	if (s.now < s.holdsDue) {
		return;
	}
	s.holdsDue = s.now + HoldEvery;
	putMetFirst();
	forgetHeld(s.looseBodies);
	std::vector<int> turning;
	std::vector<Held> all;
	for (int index : s.carriedBodies) {
		const Body& body = s.bodies[size_t(index)];
		if (!isFree(body)) {
			continue;
		}
		if (body.light) {
			all.push_back(heldNow(body));
		} else if (s.system->GetBodyInterfaceNoLock().IsActive(body.id)) {
			turning.push_back(index);
		}
	}
	for (int index : s.looseBodies) {
		if (isFree(s.bodies[size_t(index)]) && s.now >= s.bodies[size_t(index)].looseUntil) {
			all.push_back(heldNow(s.bodies[size_t(index)]));
		}
	}
	bool quiet = turning.empty() && std::none_of(all.begin(), all.end(), [](const Held& held) { return held.moves || held.near || held.far < AnewWithin; });
	if (quiet && std::none_of(s.carriedBodies.begin(), s.carriedBodies.end(), [&s](int index) { return farOf(s.bodies[size_t(index)]) < AnewWithin; })) {
		all.clear();
		s.holdsDue = s.now + FarHoldEvery;
	}
	std::sort(all.begin(), all.end(), [](const Held& a, const Held& b) { return a.wait < b.wait; });

	std::vector<int> turned;
	std::vector<int> light;
	CarrierRoom room;
	auto last = all.rbegin();
	size_t rests = 0;
	size_t settled = 0;
	for (const Held& held : all) {
		Body& body = s.bodies[size_t(held.index)];
		bool turns = held.near && held.moves && !isTame(body) && !isCrowded(body, Sparse);
		if (held.near && body.loose) {
			if (findRoom(held, room, last, all.rend())) {
				(turns ? turned : light).push_back(held.index);
			}
		} else if (turns) {
			holdAnew(body, false);
		} else if (!held.moves && body.loose && settled < MostSettled && rests < mostLight() && held.far < TendedWithin && room.take(body)) {
			light.push_back(held.index);
			++settled;
		} else if (isWorn(body) && settled < MostSettled && held.far < AnewWithin) {
			showAnew(body);
			++settled;
		} else if (!held.moves && body.light && rests > mostLight() + MostSettled && !meetsSomeone(body, Clear)) {
			letLoose(body);
			room.giveBack(body);
		}
		rests += !held.moves;
	}
	listMet(turning);
	for (int index : turning) {
		Body& body = s.bodies[size_t(index)];
		if (!body.light && (isTame(body) || isCrowded(body, Crowded))) {
			holdAnew(body, true);
		}
	}
	carry(turned);
	carry(light, true);
}

void turnHeld() {
	State& s = state();
	std::vector<Turned> askew;
	std::vector<int> tumbling;
	s.askew = false;
	for (int index : s.carriedBodies) {
		const Body& body = s.bodies[size_t(index)];
		if (!body.light) {
			continue;
		}
		Turned turned;
		bool turns = isAskew(body, turned);
		s.askew = s.askew || turned.off > 1.0f || body.untold;
		if (!turns) {
			continue;
		}
		if (!turned.rests && breaksLoose(body)) {
			tumbling.push_back(index);
		} else {
			askew.push_back(turned);
		}
	}
	for (int index : tumbling) {
		letLoose(s.bodies[size_t(index)]);
	}
	auto isLess = [](const Turned& a, const Turned& b) { return a.off < b.off; };
	std::make_heap(askew.begin(), askew.end(), isLess);
	int left = std::max(int(TurnsASecond / float(s.settings.rate)), 1);
	int owed = std::max(int(OwedASecond / float(s.settings.rate)), 1);
	while (left != 0 && !askew.empty()) {
		std::pop_heap(askew.begin(), askew.end(), isLess);
		const Turned& most = askew.back();
		// The next moves pay for the few that are off the most.
		if (s.budget < 1.0 && (owed == 0 || most.off < Overdue)) {
			break;
		}
		if (turnAlong(s.bodies[size_t(most.index)], most.turn, most.rests ? FLT_MAX : TurnedWithin, most.off < Overdue ? Rank::Last : Rank::Usual)) {
			--left;
			owed -= s.budget < 1.0;
			++s.updates;
			s.budget -= 1.0;
		}
		askew.pop_back();
	}
}

}
