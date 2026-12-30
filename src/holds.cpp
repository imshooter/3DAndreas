#include "physics.hpp"

#include "host.hpp"

#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseQuery.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>

#include <algorithm>

namespace physics {

namespace {

constexpr double HoldEvery = 0.1;

/**
 * The frames of the game take the longer for all that turn as they are carried the more of them are together. So
 * none does where `Crowded` are within `Crowd` metres of each other, until there are fewer than `Sparse`.
 */
constexpr float Crowd = 8.0f;
constexpr int Crowded = 40;
constexpr int Sparse = 25;

/**
 * Each carried one that rests takes a little of the frames too, so only the `MostHeld` nearest to a player are,
 * none of them farther than `TendedWithin` metres. `MostSettled` more are taken at once.
 */
constexpr size_t MostHeld = 120;
constexpr size_t MostSettled = 12;
constexpr float TendedWithin = 80.0f;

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
 * too early. Who is farther than `TurnedWithin` metres only sees it turned as it rests.
 */
constexpr float Askew = 0.05f;
constexpr float AskewAway = 0.005f;
constexpr float MostAskew = 0.25f;
constexpr float RestAskew = 0.01f;
constexpr float Ahead = 0.4f;
constexpr float LongestAhead = 0.05f;
constexpr float TurnedWithin = 100.0f;
constexpr float TurnsASecond = 600.0f;

struct Held {
	int index;
	float far;
	bool near;
	bool moves;
	bool tumbles;
};

struct Turned {
	int index;
	float off;
	bool rests;
	JPH::Quat turn;
};

float farOf(const Body& body) {
	float far = FLT_MAX;
	for (const Watcher& watcher : state().watchers) {
		far = std::min(far, glm::distance(watcher.position, placeNow(body.shown)));
	}
	return far;
}

/**
 * Whether how a body is held may be chosen. What hangs turns about where it does, and what some have a copy of
 * waits until they do not.
 */
bool isFree(const Body& body) {
	const std::vector<StandIn>& standIns = state().standIns;
	return gameMoves(body.shownModel) && !hangs(body) && std::none_of(standIns.begin(), standIns.end(), [index = slotOf(body)](const StandIn& standIn) { return standIn.phys == index; });
}

Held heldNow(const Body& body) {
	const JPH::BodyInterface& bodies = state().system->GetBodyInterfaceNoLock();
	bool active = bodies.IsActive(body.id);
	float spin = bodies.GetAngularVelocity(body.id).Length();
	bool moves = active && (bodies.GetLinearVelocity(body.id).Length() > Moves || spin * body.reach > Moves);
	return { slotOf(body), farOf(body), meetsSomeone(body), moves, active && spin > Tumbles };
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

bool falls(const Body& body) {
	const JPH::BodyInterface& bodies = state().system->GetBodyInterfaceNoLock();
	return freeWay(bodies.GetShape(body.id), bodies.GetWorldTransform(body.id), JPH::Vec3(0.0f, 0.0f, -Falls), QueryFilter(body.world, body.collisions, body.interior, body.id)) >= 1.0f;
}

void forgetHeld(std::vector<int>& loose) {
	const std::vector<Body>& bodies = state().bodies;
	std::sort(loose.begin(), loose.end());
	loose.erase(std::unique(loose.begin(), loose.end()), loose.end());
	loose.erase(std::remove_if(loose.begin(), loose.end(), [&bodies](int index) { return !bodies[size_t(index)].used || !bodies[size_t(index)].loose; }), loose.end());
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
		return turned.rests && off > RestAskew;
	}
	float most = std::min(Askew + AskewAway * farOf(body), MostAskew);
	JPH::Vec3 spin = bodies.GetAngularVelocity(body.id);
	turned.off = off / (0.5f * most);
	turned.turn = (turnBy(spin, std::min(Ahead * most / std::max(spin.Length(), 0.001f), LongestAhead)) * turned.turn).Normalized();
	return turned.off > 1.0f;
}

}

void takeOn(const std::vector<int>& indices, bool shown) {
	State& s = state();
	std::vector<int> turned;
	std::vector<int> light;
	for (int index : indices) {
		Body& body = s.bodies[size_t(index)];
		if (!gameMoves(body.shownModel) || hangs(body) || !isCrowded(body, Crowded)) {
			turned.push_back(index);
		} else if (shown || (falls(body) && !meetsSomeone(body))) {
			body.loose = true;
			s.looseBodies.push_back(index);
		} else {
			light.push_back(index);
		}
	}
	carry(turned);
	carry(light, true);
}

void tendHolds() {
	State& s = state();
	if (s.now < s.holdsDue) {
		return;
	}
	s.holdsDue = s.now + HoldEvery;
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
		if (isFree(s.bodies[size_t(index)])) {
			all.push_back(heldNow(s.bodies[size_t(index)]));
		}
	}
	std::sort(all.begin(), all.end(), [](const Held& a, const Held& b) { return a.far < b.far; });

	std::vector<int> turned;
	std::vector<int> light;
	size_t rests = 0;
	size_t settled = 0;
	for (const Held& held : all) {
		Body& body = s.bodies[size_t(held.index)];
		if (held.near && held.moves && !isCrowded(body, Sparse)) {
			if (body.loose) {
				turned.push_back(held.index);
			} else {
				holdAnew(body, false);
			}
		} else if (body.loose && held.near) {
			light.push_back(held.index);
		} else if (held.moves) {
			if (body.light && held.tumbles && body.echo == nullptr && !meetsSomeone(body, Clear)) {
				letLoose(body);
			}
		} else if (body.loose && rests < MostHeld && settled < MostSettled && held.far < TendedWithin) {
			light.push_back(held.index);
			++settled;
		} else if (body.light && rests > MostHeld + MostSettled && !meetsSomeone(body, Clear)) {
			letLoose(body);
		}
		rests += !held.moves;
	}
	if (turning.size() >= size_t(Crowded)) {
		for (int index : turning) {
			if (isCrowded(s.bodies[size_t(index)], Crowded)) {
				holdAnew(s.bodies[size_t(index)], true);
			}
		}
	}
	carry(turned);
	carry(light, true);
}

void turnHeld() {
	State& s = state();
	std::vector<Turned> askew;
	for (int index : s.carriedBodies) {
		Turned turned;
		if (s.bodies[size_t(index)].light && isAskew(s.bodies[size_t(index)], turned)) {
			askew.push_back(turned);
		}
	}
	size_t most = std::min(askew.size(), size_t(std::max(TurnsASecond / float(s.settings.rate), 1.0f)));
	std::partial_sort(askew.begin(), askew.begin() + std::ptrdiff_t(most), askew.end(), [](const Turned& a, const Turned& b) { return a.off > b.off; });
	for (size_t at = 0; at != most && s.budget >= 1.0; ++at) {
		turnAlong(s.bodies[size_t(askew[at].index)], askew[at].turn, askew[at].rests ? FLT_MAX : TurnedWithin);
		++s.updates;
		s.budget -= 1.0;
	}
}

}
