#include "physics.hpp"

#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseQuery.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>

#include <algorithm>

namespace physics {

namespace {

constexpr float ActorTeleport = 10.0f;

void createActorBody(int actorid, Vector3 position, int world) {
	State& s = state();
	JPH::BodyCreationSettings settings(pedShape(), JPH::RVec3(position.x, position.y, position.z), JPH::Quat::sIdentity(), JPH::EMotionType::Kinematic, playerLayer());
	settings.mUserData = userData(Kind::Actor, actorid);
	settings.mRestitution = 1.0f;
	JPH::BodyID id = addBody(settings, world, -1, JPH::EActivation::DontActivate);
	s.actorBodies[actorid] = id;
	s.actorWorlds[actorid] = world;
	s.actorPositions[actorid] = position;
	s.actorMoving[actorid] = 0;
}

}

void updateActors(float elapsed) {
	State& s = state();
	if (!host::hasActors()) {
		return;
	}
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	for (const host::ActorView& actor : host::actors()) {
		int actorid = actor.id;
		if (actorid >= int(s.actorBodies.size())) {
			s.actorBodies.resize(actorid + 1);
			s.actorWorlds.resize(actorid + 1, -1);
			s.actorPositions.resize(actorid + 1);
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
			createActorBody(actorid, position, world);
			continue;
		}
		JPH::RVec3 target(position.x, position.y, position.z);
		if (position == s.actorPositions[actorid]) {
			if (s.actorMoving[actorid] != 0) {
				s.actorMoving[actorid] = 0;
				bodies.MoveKinematic(id, target, JPH::Quat::sIdentity(), elapsed);
			}
			continue;
		}
		float distance = glm::distance(position, s.actorPositions[actorid]);
		s.actorPositions[actorid] = position;
		if (distance > ActorTeleport || !livelyNear(position, world, -1, s.actorNear[actorid])) {
			s.actorMoving[actorid] = 0;
			bodies.SetLinearAndAngularVelocity(id, JPH::Vec3::sZero(), JPH::Vec3::sZero());
			bodies.DeactivateBody(id);
			bodies.SetPosition(id, target, JPH::EActivation::DontActivate);
			continue;
		}
		s.actorMoving[actorid] = 1;
		bodies.MoveKinematic(id, target, JPH::Quat::sIdentity(), elapsed);
	}
	s.bodilessActors.clear();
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
	JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> collector;
	s.system->GetBroadPhaseQuery().CollideSphere(JPH::Vec3(centre.x, centre.y, centre.z), radius, collector, onlyMoving(), onlyPlayerLayer());
	for (const JPH::BodyID& id : collector.mHits) {
		uint64_t data = recalledData(id);
		int actorid = indexOf(data);
		if (kindOf(data) == Kind::Actor && actorid >= 0 && actorid < int(s.actorBodies.size()) && s.actorBodies[size_t(actorid)] == id) {
			actors.push_back(actorid);
		}
	}
	actors.insert(actors.end(), s.bodilessActors.begin(), s.bodilessActors.end());
	std::sort(actors.begin(), actors.end());
	actors.erase(std::unique(actors.begin(), actors.end()), actors.end());
}

void removeActor(int actorid) {
	State& s = state();
	s.bodilessActors.erase(std::remove(s.bodilessActors.begin(), s.bodilessActors.end(), actorid), s.bodilessActors.end());
	if (actorid < 0 || actorid >= int(s.actorBodies.size()) || s.actorBodies[actorid].IsInvalid()) {
		return;
	}
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	bodies.RemoveBody(s.actorBodies[actorid]);
	bodies.DestroyBody(s.actorBodies[actorid]);
	rememberBody(s.actorBodies[actorid], 0);
	s.actorBodies[actorid] = JPH::BodyID();
	s.actorWorlds[actorid] = -1;
}

}
