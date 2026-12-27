#include "physics.hpp"

#include <Jolt/Physics/Body/BodyCreationSettings.h>

#include <algorithm>

namespace physics {

namespace {

void createActorBody(int actorid, Vector3 position, int world) {
	State& s = state();
	JPH::BodyCreationSettings settings(pedShape(), JPH::RVec3(position.x, position.y, position.z), JPH::Quat::sIdentity(), JPH::EMotionType::Kinematic, playerLayer());
	settings.mUserData = userData(Kind::Actor, actorid);
	settings.mRestitution = 1.0f;
	JPH::BodyID id = addBody(settings, world, -1, JPH::EActivation::DontActivate);
	s.actorBodies[actorid] = id;
	s.actorWorlds[actorid] = world;
	s.actorPositions[actorid] = position;
	s.actorSeenAt[actorid] = s.now;
	s.actorMoving[actorid] = 0;
	wakeAround(id);
}

}

void updateActors(float elapsed) {
	State& s = state();
	if (!host::hasActors()) {
		return;
	}
	s.bodilessActors.clear();
	for (const host::ActorView& actor : host::actors()) {
		int actorid = actor.id;
		if (actorid >= int(s.actorBodies.size())) {
			s.actorBodies.resize(actorid + 1);
			s.actorWorlds.resize(actorid + 1, -1);
			s.actorPositions.resize(actorid + 1);
			s.actorSeenAt.resize(actorid + 1, 0.0);
			s.actorPace.resize(actorid + 1);
			s.actorMoving.resize(actorid + 1, 0);
			s.actorNear.resize(actorid + 1, 1);
		}
		int world = actor.world;
		JPH::BodyID& id = s.actorBodies[actorid];
		if (!id.IsInvalid() && s.actorWorlds[actorid] != world) {
			removeActor(actorid);
		}
		Vector3 position = actor.position;
		if (id.IsInvalid()) {
			if (placeable(position)) {
				createActorBody(actorid, position, world);
			}
			if (id.IsInvalid()) {
				s.bodilessActors.push_back(actorid);
			}
			continue;
		}
		bool fresh = position != s.actorPositions[actorid];
		if (!fresh && s.actorMoving[actorid] == 0) {
			continue;
		}
		if (!placeable(position)) {
			removeActor(actorid);
			s.bodilessActors.push_back(actorid);
			continue;
		}
		if (fresh) {
			s.actorPace[actorid].speed = paceBetween(s.actorPositions[actorid], position, s.now - s.actorSeenAt[actorid]);
			s.actorPositions[actorid] = position;
			s.actorSeenAt[actorid] = s.now;
		}
		JPH::RVec3 target(position.x, position.y, position.z);
		if (!livelyNear(position, world, -1, s.actorNear[actorid]) && !holds(id)) {
			s.actorMoving[actorid] = 0;
			placeBody(id, target, JPH::Quat::sIdentity(), true);
			continue;
		}
		followBody(id, target, JPH::Quat::sIdentity(), s.actorPace[actorid], elapsed, !fresh, s.actorMoving[actorid]);
	}
}

void addActor(int actorid) {
	State& s = state();
	if (std::find(s.bodilessActors.begin(), s.bodilessActors.end(), actorid) == s.bodilessActors.end()) {
		s.bodilessActors.push_back(actorid);
	}
}

void actorsAround(Vector3 centre, float radius, std::vector<int>& actors) {
	State& s = state();
	actors.clear();
	host::readActors();
	if (s.system == nullptr) {
		for (const host::ActorView& actor : host::actors()) {
			actors.push_back(actor.id);
		}
		return;
	}
	float reach = radius * radius;
	for (int actorid = 0; actorid != int(s.actorBodies.size()); ++actorid) {
		Vector3 offset = s.actorPositions[size_t(actorid)] - centre;
		if (!s.actorBodies[size_t(actorid)].IsInvalid() && glm::dot(offset, offset) <= reach) {
			actors.push_back(actorid);
		}
	}
	actors.insert(actors.end(), s.bodilessActors.begin(), s.bodilessActors.end());
}

void removeActor(int actorid) {
	State& s = state();
	s.bodilessActors.erase(std::remove(s.bodilessActors.begin(), s.bodilessActors.end(), actorid), s.bodilessActors.end());
	if (actorid < 0 || actorid >= int(s.actorBodies.size()) || s.actorBodies[actorid].IsInvalid()) {
		return;
	}
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	if (holds(s.actorBodies[actorid])) {
		loosenJoints(s.actorBodies[actorid]);
	}
	wakeAround(s.actorBodies[actorid]);
	bodies.RemoveBody(s.actorBodies[actorid]);
	bodies.DestroyBody(s.actorBodies[actorid]);
	rememberBody(s.actorBodies[actorid], 0);
	s.actorBodies[actorid] = JPH::BodyID();
	s.actorWorlds[actorid] = -1;
}

}
