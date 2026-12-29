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
 * carriers the clients make those that had none anew too, for what they may have been hit by.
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

/**
 * What moves faster than this many metres a second may soon touch others, so it waits for its carrier. The
 * frames of the game take twice as long with 300 carried bodies in a pile that moves, and as long as ever with
 * 200, so a pile gets no carriers that would have more than `MostMoving` move.
 */
constexpr float Restless = 0.2f;
constexpr int MostMoving = 100;

/**
 * What was just made or woken is as slow as what stands, so it only counts as standing after this many seconds.
 */
constexpr float Unsettled = 0.1f;

struct Reaching {
	int index;
	JPH::AABox reach;
};

struct Pile {
	std::vector<int> bodies;
	int carried = 0;
	int streamed = 0;
	bool moves = false;
	bool fresh = false;
	float nearest = std::numeric_limits<float>::max();

	bool whole() const {
		return carried == int(bodies.size());
	}
};

/**
 * How many more carriers there may be, objects the server has room for, carried bodies that move, and objects a
 * streamer would show each of the watchers, all but the moving ones as if no pile had a carrier.
 */
struct Room {
	int carriers;
	int objects;
	int moving;
	std::vector<int> streamed;
};

bool isMoving(const Body& body) {
	const JPH::BodyInterface& bodies = state().system->GetBodyInterfaceNoLock();
	bool hangs = body.hinge != InvalidJoint || body.ropes > 0;
	return bodies.GetLinearVelocity(body.id).Length() > Restless || (!hangs && body.restedFor < Unsettled && bodies.IsActive(body.id));
}

int movingCarried() {
	const State& s = state();
	return int(std::count_if(s.carriedBodies.begin(), s.carriedBodies.end(), [&s](int index) { return isMoving(s.bodies[size_t(index)]); }));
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
		pile.carried += body.carrierid >= 0;
		pile.streamed += body.sync == Sync::Script;
		pile.moves |= isMoving(body);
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
	int carried = 0;
	int global = 0;
	const Body* streamed = nullptr;
	std::vector<int> crates(s.watchers.size(), 0);
	std::vector<int> carriers(s.watchers.size(), 0);
	for (const Pile& pile : piles) {
		carried += pile.carried;
		for (int index : pile.bodies) {
			const Body& body = s.bodies[size_t(index)];
			if (body.sync == Sync::Object) {
				global += body.carrierid >= 0;
				continue;
			}
			streamed = &body;
			for (size_t at = 0; at != s.watchers.size(); ++at) {
				if (isNear(s.watchers[at], body, StreamedWithin)) {
					++crates[at];
					carriers[at] += body.carrierid >= 0;
				}
			}
		}
	}
	Room room{ s.settings.carriers - (int(s.carriedBodies.size()) - carried) - turning, host::objectRoom() + global - turning, MostMoving - movingCarried(), std::vector<int>(s.watchers.size(), 0) };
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
	int size = int(pile.bodies.size());
	int global = size - pile.streamed;
	int left = pile.whole() ? RoomToKeep : RoomToGive;
	int moving = !pile.whole() && (pile.moves || pile.fresh) ? size - pile.carried : 0;
	std::vector<int> streamed = streamedNear(pile);
	if (room.carriers < size || (moving > 0 && room.moving < moving) || (global > 0 && room.objects - left < global) || (pile.streamed > 0 && !pile.whole() && state().now < state().streamedAfter)) {
		return false;
	}
	for (size_t at = 0; at != streamed.size(); ++at) {
		if (streamed[at] > 0 && room.streamed[at] - left < streamed[at]) {
			return false;
		}
	}
	room.carriers -= size;
	room.objects -= global;
	room.moving -= moving;
	std::transform(room.streamed.begin(), room.streamed.end(), streamed.begin(), room.streamed.begin(), std::minus<int>());
	return true;
}

/**
 * Which piles come first. One that stands by itself gets no carriers as long as it moves.
 */
enum class Rank { Kept, Near, Carried, Fresh, None };

Rank rankOf(const Pile& pile) {
	if (pile.whole() && pile.nearest < SparedBeyond) {
		return Rank::Kept;
	}
	if (pile.nearest < CarriedWithin && (pile.carried > 0 || pile.fresh || !pile.moves)) {
		return Rank::Near;
	}
	return pile.carried > 0 ? Rank::Carried : pile.fresh ? Rank::Fresh : Rank::None;
}

/**
 * Of a rain with too many for all to be carried none is, or the first few would have the clients make all the
 * others anew as they land on each other.
 */
void keepLoose(std::vector<Pile>& piles, const Room& room) {
	int fresh = std::accumulate(piles.begin(), piles.end(), 0, [](int count, const Pile& pile) { return count + (pile.fresh ? int(pile.bodies.size()) : 0); });
	if (fresh <= room.moving) {
		return;
	}
	for (Pile& pile : piles) {
		pile.fresh = false;
	}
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
	}
	Room room = roomFor(piles, int(given.size()));
	keepLoose(piles, room);
	std::sort(piles.begin(), piles.end(), [](const Pile& a, const Pile& b) { return std::make_pair(rankOf(a), a.nearest) < std::make_pair(rankOf(b), b.nearest); });
	for (const Pile& pile : piles) {
		bool carried = rankOf(pile) != Rank::None && fits(pile, room);
		s.carriersShort |= !carried;
		for (int index : pile.bodies) {
			Body& body = s.bodies[size_t(index)];
			if (carried && body.carrierid < 0) {
				given.push_back(index);
			} else if (!carried && pile.carried > 0 && !isFresh(index)) {
				letGo(body);
			}
		}
	}
	carry(given);
}

}

bool plentyFor(const std::vector<int>& fresh) {
	State& s = state();
	int size = int(fresh.size());
	auto streamed = std::find_if(fresh.begin(), fresh.end(), [&s](int index) { return s.bodies[size_t(index)].sync == Sync::Script; });
	if (fresh.empty() || s.carriersShort || int(s.carriedBodies.size()) + size > s.settings.carriers || movingCarried() + size > MostMoving || host::objectRoom() - RoomToGive < size) {
		return false;
	}
	return streamed == fresh.end() || (s.now >= s.streamedAfter && std::all_of(s.watchers.begin(), s.watchers.end(), [&](const Watcher& watcher) {
		return roomOfStreamer(s.bodies[size_t(*streamed)], watcher.playerid).left - RoomToGive >= 2 * size;
	}));
}

void shareCarriers() {
	State& s = state();
	std::vector<int> fresh = freshOnes();
	bool due = s.now >= s.carriersDue && !s.watchers.empty();
	if (due) {
		s.carriersDue = s.now + ShareEvery;
		due = s.carriersShort || crowded();
	}
	std::vector<int> wanting;
	std::copy_if(fresh.begin(), fresh.end(), std::back_inserter(wanting), [&s](int index) { return wantsCarrier(s.bodies[size_t(index)]); });
	if (plentyFor(wanting)) {
		carry(wanting);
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
