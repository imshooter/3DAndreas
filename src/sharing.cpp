#include "physics.hpp"

#include "host.hpp"

#include <Jolt/Physics/Body/BodyLock.h>

#include <algorithm>
#include <iterator>
#include <limits>
#include <numeric>
#include <utility>

/**
 * Who gets a carrier while there are fewer than bodies that want one. The game has a carried object throw or
 * break those that are not, so what touches is a pile, in which all are carried or none is. As a pile loses its
 * carriers the clients make those that had none anew too, for what they may have been hit by. What is together with
 * many others is held light or loose, which does no harm to the rest, so a pile with such a crowd is never too
 * large: those that find no carrier go loose, and who is near gets what there is.
 */
namespace physics {

namespace {

/**
 * Every `ShareEvery` seconds the piles within `CarriedWithin` metres of a player get the carriers of those
 * farther than `SparedBeyond` from everybody. The clients miss an object for a frame as it gets or loses one,
 * which nobody sees from there.
 */
constexpr double ShareEvery = 0.5;
constexpr float CarriedWithin = 80.0f;
constexpr float SparedBeyond = 120.0f;

/**
 * A pile only gets carriers where `RoomToGive` more objects would still fit, of the server and of what a
 * streamer shows each player, and keeps them down to `RoomToKeep`. A streamer shows what is within
 * `StreamedWithin` metres.
 */
constexpr int RoomToGive = 100;
constexpr int RoomToKeep = 20;
constexpr float StreamedWithin = 300.0f;

/**
 * How far apart bodies of a pile are at most.
 */
constexpr float Apart = 0.1f;

struct Reaching {
	int index;
	JPH::AABox reach;
};

struct Pile {
	std::vector<int> bodies;
	int carried = 0;
	int streamed = 0;
	bool fresh = false;
	bool crowd = false;
	float nearest = std::numeric_limits<float>::max();

	bool whole() const {
		return carried == int(bodies.size());
	}
};

/**
 * How many more carriers there may be, objects the server has room for, and objects a streamer would show each
 * of the watchers, as if only crowds had carriers.
 */
struct Room {
	int carriers;
	int objects;
	std::vector<int> streamed;
};

/**
 * Whether a carrier holds a body or is kept for it.
 */
bool isServed(const Body& body) {
	return body.carrierid >= 0 || body.loose;
}

/**
 * How many carriers are kept for what is loose.
 */
int keptCount() {
	return int(std::min(state().looseBodies.size(), mostLight()));
}

bool isNear(const Watcher& watcher, const Body& body, float distance) {
	return glm::distance(watcher.position, placeNow(body.shown)) < distance;
}

/**
 * Where a body gets to before this is looked at again.
 */
JPH::AABox reachOf(const Body& body) {
	const JPH::Body& moving = *state().system->GetBodyLockInterfaceNoLock().TryGetBody(body.id);
	JPH::AABox reach = moving.GetWorldSpaceBounds();
	if (moving.IsActive()) {
		JPH::AABox later = reach;
		later.Translate(moving.GetLinearVelocity() * float(ShareEvery) + state().system->GetGravity() * float(0.5 * ShareEvery * ShareEvery));
		reach.Encapsulate(later);
	}
	reach.ExpandBy(JPH::Vec3::sReplicate(Apart));
	return reach;
}

int rootOf(std::vector<int>& above, int at) {
	while (above[size_t(at)] != at) {
		at = above[size_t(at)] = above[size_t(above[size_t(at)])];
	}
	return at;
}

std::vector<Pile> pilesOf(std::vector<Reaching>& loose) {
	const State& s = state();
	std::sort(loose.begin(), loose.end(), [](const Reaching& a, const Reaching& b) { return a.reach.mMin.GetX() < b.reach.mMin.GetX(); });
	std::vector<int> above(loose.size());
	std::iota(above.begin(), above.end(), 0);
	for (size_t i = 0; i != loose.size(); ++i) {
		const Body& body = s.bodies[size_t(loose[i].index)];
		for (size_t j = i + 1; j != loose.size() && loose[j].reach.mMin.GetX() <= loose[i].reach.mMax.GetX(); ++j) {
			const Body& other = s.bodies[size_t(loose[j].index)];
			if (loose[i].reach.Overlaps(loose[j].reach) && Context{ body.world, body.interior }.matches({ other.world, other.interior })) {
				above[size_t(rootOf(above, int(j)))] = rootOf(above, int(i));
			}
		}
	}
	std::vector<Pile> piles(loose.size());
	for (size_t i = 0; i != loose.size(); ++i) {
		const Body& body = s.bodies[size_t(loose[i].index)];
		Pile& pile = piles[size_t(rootOf(above, int(i)))];
		pile.bodies.push_back(loose[i].index);
		pile.carried += isServed(body);
		pile.streamed += body.sync == Sync::Script;
		for (const Watcher& watcher : s.watchers) {
			pile.nearest = std::min(pile.nearest, glm::distance(watcher.position, placeNow(body.shown)));
		}
	}
	piles.erase(std::remove_if(piles.begin(), piles.end(), [](const Pile& pile) { return pile.bodies.empty(); }), piles.end());
	return piles;
}

/**
 * How many of the bodies of a pile that a streamer shows each watcher is near.
 */
std::vector<int> streamedNear(const Pile& pile) {
	const State& s = state();
	std::vector<int> count(s.watchers.size(), 0);
	if (pile.streamed == 0) {
		return count;
	}
	for (int index : pile.bodies) {
		const Body& body = s.bodies[size_t(index)];
		for (size_t at = 0; at != count.size(); ++at) {
			count[at] += body.sync == Sync::Script && isNear(s.watchers[at], body, StreamedWithin);
		}
	}
	return count;
}

/**
 * What a streamer shows a player that is none of these bodies stays as it is, and those need their room.
 */
Room roomFor(const std::vector<Pile>& piles, int turning) {
	const State& s = state();
	int freed = 0;
	int global = 0;
	const Body* streamed = nullptr;
	std::vector<int> crates(s.watchers.size(), 0);
	std::vector<int> carriers(s.watchers.size(), 0);
	for (const Pile& pile : piles) {
		for (int index : pile.bodies) {
			const Body& body = s.bodies[size_t(index)];
			bool carried = body.carrierid >= 0;
			freed += carried && !pile.crowd;
			if (body.sync == Sync::Object) {
				global += carried && !pile.crowd;
				continue;
			}
			streamed = &body;
			for (size_t at = 0; at != s.watchers.size(); ++at) {
				if (isNear(s.watchers[at], body, StreamedWithin)) {
					crates[at] += carried && pile.crowd ? 2 : 1;
					carriers[at] += carried && !pile.crowd;
				}
			}
		}
	}
	Room room{ s.settings.carriers - int(s.carriedBodies.size()) + freed - turning, host::objectRoom() + global - turning, std::vector<int>(s.watchers.size(), 0) };
	for (size_t at = 0; streamed != nullptr && at != s.watchers.size(); ++at) {
		if (crates[at] > 0) {
			StreamRoom shown = roomOfStreamer(*streamed, s.watchers[at].playerid);
			room.streamed[at] = std::min(shown.most - crates[at], shown.left + carriers[at]);
		}
	}
	return room;
}

/**
 * Takes what a pile needs from the room, unless that is too little.
 */
bool fits(const Pile& pile, Room& room) {
	if (pile.crowd) {
		return true;
	}
	int size = int(pile.bodies.size());
	int global = size - pile.streamed;
	int left = pile.whole() ? RoomToKeep : RoomToGive;
	std::vector<int> streamed = streamedNear(pile);
	if (room.carriers < size || (global > 0 && room.objects - left < global) || (pile.streamed > 0 && !pile.whole() && state().now < state().streamedAfter)) {
		return false;
	}
	for (size_t at = 0; at != streamed.size(); ++at) {
		if (streamed[at] > 0 && room.streamed[at] - left < streamed[at]) {
			return false;
		}
	}
	room.carriers -= size;
	room.objects -= global;
	std::transform(room.streamed.begin(), room.streamed.end(), streamed.begin(), room.streamed.begin(), std::minus<int>());
	return true;
}

/**
 * Which piles come first.
 */
enum class Rank { Kept, Near, Carried, Fresh, None };

Rank rankOf(const Pile& pile) {
	if (pile.whole() && pile.nearest < SparedBeyond) {
		return Rank::Kept;
	}
	if (pile.nearest < CarriedWithin) {
		return Rank::Near;
	}
	return pile.carried > 0 ? Rank::Carried : pile.fresh ? Rank::Fresh : Rank::None;
}

/**
 * Whether some player is about to miss objects for the carriers a streamer shows.
 */
bool crowded() {
	State& s = state();
	auto streamed = std::find_if(s.carriedBodies.begin(), s.carriedBodies.end(), [&s](int index) { return s.bodies[size_t(index)].sync == Sync::Script; });
	return streamed != s.carriedBodies.end() && std::any_of(s.watchers.begin(), s.watchers.end(), [&](const Watcher& watcher) {
		return roomOfStreamer(s.bodies[size_t(*streamed)], watcher.playerid).left < RoomToKeep;
	});
}

/**
 * The bodies that wanted a carrier since the last step and have none.
 */
std::vector<int> freshOnes() {
	std::vector<int> fresh = std::exchange(state().freshBodies, {});
	std::sort(fresh.begin(), fresh.end());
	fresh.erase(std::unique(fresh.begin(), fresh.end()), fresh.end());
	fresh.erase(std::remove_if(fresh.begin(), fresh.end(), [](int index) {
		const Body* body = findBody(index);
		return body == nullptr || body->sync == Sync::None || body->carrierid >= 0;
	}), fresh.end());
	return fresh;
}

/**
 * Has those of crowds that nobody gets to soon go loose where there are too many carriers by now.
 */
void thinCrowds(const std::vector<Pile>& piles) {
	State& s = state();
	std::vector<std::pair<float, int>> spare;
	for (const Pile& pile : piles) {
		for (int index : pile.bodies) {
			if (pile.crowd && isSpare(s.bodies[size_t(index)])) {
				spare.emplace_back(waitOf(s.bodies[size_t(index)]), index);
			}
		}
	}
	std::sort(spare.rbegin(), spare.rend());
	CarrierRoom room;
	for (const auto& [wait, index] : spare) {
		Body& body = s.bodies[size_t(index)];
		if (room.isShort(body)) {
			room.giveBack(body);
			letLoose(body);
		}
	}
}

void sharePiles(const std::vector<int>& fresh) {
	State& s = state();
	auto isFresh = [&fresh](int index) { return std::binary_search(fresh.begin(), fresh.end(), index); };
	s.carriersShort = false;
	std::vector<Reaching> loose;
	std::vector<int> given;
	for (const Body& body : s.bodies) {
		if (!body.used || body.sync == Sync::None || !wantsCarrier(body)) {
			continue;
		}
		if (gameMoves(body.shownModel)) {
			loose.push_back({ slotOf(body), reachOf(body) });
		} else if (body.carrierid < 0) {
			bool near = std::any_of(s.watchers.begin(), s.watchers.end(), [&](const Watcher& watcher) { return isNear(watcher, body, CarriedWithin); });
			if (near || isFresh(slotOf(body))) {
				given.push_back(slotOf(body));
			}
			s.carriersShort |= !near;
		}
	}
	std::vector<Pile> piles = pilesOf(loose);
	for (Pile& pile : piles) {
		pile.fresh = std::all_of(pile.bodies.begin(), pile.bodies.end(), isFresh);
		pile.crowd = rankOf(pile) != Rank::None && std::any_of(pile.bodies.begin(), pile.bodies.end(), [&s](int index) { return isAmongMany(s.bodies[size_t(index)]); });
	}
	Room room = roomFor(piles, int(given.size()));
	std::sort(piles.begin(), piles.end(), [](const Pile& a, const Pile& b) { return std::make_pair(rankOf(a), a.nearest) < std::make_pair(rankOf(b), b.nearest); });
	for (const Pile& pile : piles) {
		bool carried = rankOf(pile) != Rank::None && fits(pile, room);
		s.carriersShort |= !carried;
		for (int index : pile.bodies) {
			Body& body = s.bodies[size_t(index)];
			if (carried && !isServed(body)) {
				given.push_back(index);
			} else if (!carried && pile.carried > 0 && !isFresh(index)) {
				letGo(body);
			}
		}
	}
	thinCrowds(piles);
	auto told = std::partition(given.begin(), given.end(), isFresh);
	takeOn({ given.begin(), told }, false);
	takeOn({ told, given.end() }, true);
}

}

CarrierRoom::CarrierRoom() : carriers_(state().settings.carriers - int(state().carriedBodies.size())), objects_(host::objectRoom() - RoomToKeep) {
}

bool CarrierRoom::take(const Body& body) {
	if (leftFor(body) <= 0) {
		return false;
	}
	changeBy(body, -1);
	return true;
}

void CarrierRoom::giveBack(const Body& body) {
	changeBy(body, 1);
}

bool CarrierRoom::isShort(const Body& body) {
	return leftFor(body) < 0;
}

void CarrierRoom::changeBy(const Body& body, int count) {
	const State& s = state();
	carriers_ += count;
	objects_ += body.sync == Sync::Object ? count : 0;
	for (size_t at = 0; at != streamed_.size(); ++at) {
		streamed_[at] += body.sync == Sync::Script && isNear(s.watchers[at], body, StreamedWithin) ? count : 0;
	}
}

int CarrierRoom::leftFor(const Body& body) {
	const State& s = state();
	if (body.sync == Sync::Object) {
		return std::min(carriers_, objects_);
	}
	if (streamed_.empty()) {
		std::transform(s.watchers.begin(), s.watchers.end(), std::back_inserter(streamed_), [&body](const Watcher& watcher) { return roomOfStreamer(body, watcher.playerid).left - RoomToKeep; });
	}
	int left = s.now < s.streamedAfter ? std::min(carriers_, 0) : carriers_;
	for (size_t at = 0; at != streamed_.size(); ++at) {
		left = isNear(s.watchers[at], body, StreamedWithin) ? std::min(left, streamed_[at]) : left;
	}
	return left;
}

bool plentyFor(const std::vector<int>& fresh) {
	State& s = state();
	int size = int(fresh.size());
	auto streamed = std::find_if(fresh.begin(), fresh.end(), [&s](int index) { return s.bodies[size_t(index)].sync == Sync::Script; });
	if (fresh.empty() || s.carriersShort || int(s.carriedBodies.size()) + keptCount() + size > s.settings.carriers || host::objectRoom() - keptCount() - RoomToGive < size) {
		return false;
	}
	return streamed == fresh.end() || (s.now >= s.streamedAfter && std::all_of(s.watchers.begin(), s.watchers.end(), [&](const Watcher& watcher) {
		return roomOfStreamer(s.bodies[size_t(*streamed)], watcher.playerid).left - RoomToGive >= 2 * size;
	}));
}

void shareCarriers() {
	State& s = state();
	std::vector<int> fresh = freshOnes();
	if (!fresh.empty()) {
		tendSoon();
	}
	bool due = s.now >= s.carriersDue && !s.watchers.empty();
	if (due) {
		s.carriersDue = s.now + ShareEvery;
		due = s.carriersShort || crowded();
	}
	std::vector<int> wanting;
	std::copy_if(fresh.begin(), fresh.end(), std::back_inserter(wanting), [&s](int index) { return wantsCarrier(s.bodies[size_t(index)]); });
	if (plentyFor(wanting)) {
		takeOn(wanting, false);
	} else if (due || !wanting.empty()) {
		sharePiles(wanting);
	}
	for (int index : fresh) {
		const Body& body = s.bodies[size_t(index)];
		if (body.sync == Sync::Object && body.carrierid < 0) {
			host::detachObject(body.objectid, placeNow(body.shown), anglesOf(body.shown, turnNow(body.shown)));
		}
	}
}

void moveCarriers() {
	State& s = state();
	for (int index : std::exchange(s.movedAway, {})) {
		Body* body = findBody(index);
		if (body != nullptr && body->sync == Sync::Script && body->carrierid >= 0) {
			letGo(*body);
			regrip(*body);
		}
	}
}

}
