#include "physics.hpp"

namespace physics {

namespace {

constexpr float ActorTeleport = 10.0f;

void createActorBody(int actorid, Vector3 position, int world) {
	State& s = state();
	RustBodyFields fields = bodyFields(Kind::Actor, actorid, pedShape(), Motion::Kinematic, Layer::Player, position, NoTurn, world, -1);
	fields.restitution = 1.0f;
	s.actorBodies[actorid] = a3d_rust_add_body(s.engine, &fields);
	s.actorWorlds[actorid] = world;
	s.actorPositions[actorid] = position;
	s.actorMoving[actorid] = 0;
}

}

void updateActors() {
	State& s = state();
	if (s.actors == nullptr) {
		return;
	}
	for (IActor* actor : *s.actors) {
		int actorid = actor->getID();
		if (actorid >= int(s.actorBodies.size())) {
			s.actorBodies.resize(actorid + 1, NoBody);
			s.actorWorlds.resize(actorid + 1, -1);
			s.actorPositions.resize(actorid + 1);
			s.actorMoving.resize(actorid + 1, 0);
		}
		int world = actor->getVirtualWorld();
		RustBody& id = s.actorBodies[actorid];
		if (id != NoBody && s.actorWorlds[actorid] != world) {
			removeActor(actorid);
		}
		Vector3 position = actor->getPosition();
		if (id == NoBody) {
			createActorBody(actorid, position, world);
			continue;
		}
		if (position == s.actorPositions[actorid]) {
			if (s.actorMoving[actorid] != 0) {
				s.actorMoving[actorid] = 0;
				moveKinematic(id, position, NoTurn);
			}
			continue;
		}
		float distance = glm::distance(position, s.actorPositions[actorid]);
		s.actorPositions[actorid] = position;
		if (distance > ActorTeleport) {
			s.actorMoving[actorid] = 0;
			setBodyPosition(id, position, false);
			continue;
		}
		s.actorMoving[actorid] = 1;
		moveKinematic(id, position, NoTurn);
	}
}

void removeActor(int actorid) {
	State& s = state();
	if (actorid < 0 || actorid >= int(s.actorBodies.size()) || s.actorBodies[actorid] == NoBody) {
		return;
	}
	a3d_rust_remove_body(s.engine, s.actorBodies[actorid]);
	s.actorBodies[actorid] = NoBody;
	s.actorWorlds[actorid] = -1;
}

}
