#include "physics.hpp"

#include "core.hpp"
#include "host.hpp"

#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseQuery.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>

#include <algorithm>

namespace physics {

namespace {

/**
 * The columns of object.dat for what the game hides as it breaks: from `SmashedEffect` on once its health is gone,
 * from `BreakableEffect` on at the first hit. A bullet takes `BulletHarm` times the multiplier of the model from the
 * health, and not every client counts the same, so half of it is enough here.
 */
constexpr int SmashedEffect = 20;
constexpr int BreakableEffect = 200;
constexpr float BulletHarm = 50.0f;
constexpr float Harmed = 0.5f * WholeHealth;

/**
 * What the client that breaks an object still does to it is over so many seconds after the server knows.
 */
constexpr double MendDelay = 0.1;
constexpr float MendsASecond = 600.0f;

bool breaks(const Body& body) {
	const Model* model = findModel(body.shownModel);
	return body.split && body.sync != Sync::None && model != nullptr && (model->flags & ModelDynamic) != 0 && model->dynamics.damageEffect >= SmashedEffect && !swingsByItself(body);
}

}

void mayBreak(Body& body) {
	State& s = state();
	if (!breaks(body)) {
		return;
	}
	if (body.health > 0.0f) {
		body.health = 0.0f;
		s.broken.push_back({ slotOf(body), body.id, s.now });
		return;
	}
	auto known = std::find_if(s.broken.begin(), s.broken.end(), [&body](const Broken& broken) { return broken.id == body.id; });
	if (known != s.broken.end() && known->copiesMended) {
		*known = { slotOf(body), body.id, s.now };
	}
}

void harm(Body& body, const Bullet& bullet) {
	const Model* model = findModel(body.shownModel);
	if (model == nullptr || !breaks(body)) {
		return;
	}
	float left = body.health - BulletHarm * model->dynamics.damageMultiplier * float(bullet.pellets);
	if (left <= Harmed || model->dynamics.damageEffect >= BreakableEffect) {
		mayBreak(body);
	} else {
		body.health = left;
	}
}

void blast(Vector3 centre, float radius) {
	JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> reached;
	state().system->GetBroadPhaseQuery().CollideSphere(JPH::Vec3(toJoltPoint(centre)), radius, reached, onlyMoving(), {});
	for (const JPH::BodyID& id : reached.mHits) {
		uint64_t data = recalledData(id);
		if (kindOf(data) == Kind::Object) {
			mayBreak(state().bodies[size_t(indexOf(data))]);
		}
	}
}

void mendBroken() {
	State& s = state();
	int most = std::max(int(MendsASecond / float(s.settings.rate)), 1);
	std::vector<Broken> left;
	for (Broken& broken : s.broken) {
		Body* body = findBody(broken.phys);
		if (body == nullptr || body->id != broken.id || body->sync == Sync::None) {
			continue;
		}
		bool copied = hasStandIn(*body);
		if (most == 0 || s.budget < 1.0 || s.now < std::max(broken.at + MendDelay, body->anewFrom) || runnerInto(*body) >= 0 || (copied && broken.copiesMended)) {
			left.push_back(broken);
			continue;
		}
		--most;
		++s.updates;
		s.budget -= 1.0;
		if (copied) {
			mendStandIns(*body);
			broken.copiesMended = true;
			left.push_back(broken);
		} else {
			showAnew(*body);
		}
	}
	s.broken.swap(left);
}

}
