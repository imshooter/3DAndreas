#include "physics.hpp"

#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <cmath>

namespace physics {

namespace {

constexpr float StillSpeed = 0.05f;
constexpr float StillMoveTime = 0.1f;
constexpr float MaximumTurn = 0.5f;
constexpr float Nudge = 0.003f;
constexpr float MaximumAcceleration = 25.0f;
constexpr double FreshVelocity = 0.2;
constexpr float FreeFallLow = 5.0f;
constexpr float FreeFallHigh = 15.0f;
constexpr double BurstTime = 0.25;
constexpr float RestMoveTime = 0.1f;
constexpr float RestTurn = 0.02f;
constexpr float SagShare = 0.8f;

struct Due {
	RustBody id;
	Body* body;
	float urgency;
	bool turned;
	bool moving;
	Vector3 acceleration;
};

/**
 * @brief      The turn a spin makes over some seconds, after a rotation.
 */
glm::quat spun(const glm::quat& rotation, Vector3 spin, float seconds) {
	return glm::normalize(glm::angleAxis(glm::length(spin) * seconds, glm::normalize(spin)) * rotation);
}

Vector3 clientPosition(const Body& body) {
	State& s = state();
	if (body.speed <= 0.0f || body.duration <= 0.0) {
		return body.to;
	}
	double progress = std::min(std::max((s.now - body.sentAt) / body.duration, 0.0), 1.0);
	return body.from + (body.to - body.from) * float(progress);
}

float clientProgress(const Body& body) {
	State& s = state();
	if (body.speed <= 0.0f || body.duration <= 0.0) {
		return 1.0f;
	}
	return float(std::min(std::max((s.now - body.sentAt) / body.duration, 0.0), 1.0));
}

Vector3 clientRotation(const Body& body) {
	State& s = state();
	if (body.speed <= 0.0f || body.duration <= 0.0) {
		return body.rotation;
	}
	double progress = std::min(std::max((s.now - body.sentAt) / body.duration, 0.0), 1.0);
	return body.turnedFrom + (body.rotation - body.turnedFrom) * float(progress);
}

float angleBetween(const glm::quat& first, const glm::quat& second) {
	return 2.0f * std::acos(std::min(std::abs(glm::dot(first, second)), 1.0f));
}

float settle(Vector3 velocity, Vector3 acceleration, float span) {
	float slowing = glm::dot(velocity, acceleration);
	return slowing < 0.0f ? std::min(span, glm::dot(velocity, velocity) / -slowing) : span;
}

Vector3 travel(Vector3 velocity, Vector3 acceleration, float span) {
	return velocity * span + acceleration * (0.5f * span * span);
}

float nearestAngle(float angle, float previous) {
	while (angle - previous > 180.0f) {
		angle -= 360.0f;
	}
	while (angle - previous < -180.0f) {
		angle += 360.0f;
	}
	return angle;
}

Vector3 nearestEuler(Vector3 euler, Vector3 previous) {
	return Vector3(nearestAngle(euler.x, previous.x), nearestAngle(euler.y, previous.y), nearestAngle(euler.z, previous.z));
}

void callMover(Body& body, Vector3 position, float speed, Vector3 rotation) {
	Script* script = ownerOf(body);
	if (script == nullptr) {
		return;
	}
	callPublic(*script, "@A3D_MoveDynamicObject", { cell(body.objectid), amx_ftoc(position.x), amx_ftoc(position.y), amx_ftoc(position.z), amx_ftoc(speed), amx_ftoc(rotation.x), amx_ftoc(rotation.y), amx_ftoc(rotation.z) });
}

void place(Body& body, Vector3 position, Vector3 rotation) {
	State& s = state();
	if (body.sync == Sync::Object && s.objects != nullptr) {
		IObject* object = s.objects->get(body.objectid);
		if (object == nullptr) {
			return;
		}
		if (object->isMoving()) {
			object->stop();
			++s.updates;
		}
		object->setPosition(position);
		object->setRotation(GTAQuat(rotation));
		s.updates += 2;
	} else if (body.sync == Sync::Script) {
		callMover(body, position, 0.0f, rotation);
		++s.updates;
	}
	body.from = position;
	body.to = position;
	body.offset = 0.0f;
	body.turnedFrom = rotation;
	body.rotation = rotation;
	body.heading = toQuat(rotation);
	body.speed = 0.0f;
	body.duration = 0.0;
	body.sentAt = s.now;
}

void move(Body& body, Vector3 client, Vector3 target, float speed, Vector3 rotation, float horizon) {
	State& s = state();
	Vector3 turnedFrom = clientRotation(body);
	if (body.sync == Sync::Object && s.objects != nullptr) {
		IObject* object = s.objects->get(body.objectid);
		if (object == nullptr) {
			return;
		}
		object->move(ObjectMoveData { target, rotation, speed });
	} else if (body.sync == Sync::Script) {
		callMover(body, target, speed, rotation);
	}
	++s.updates;
	body.from = client;
	body.to = target;
	body.turnedFrom = turnedFrom;
	body.rotation = rotation;
	body.heading = toQuat(rotation);
	body.speed = speed;
	body.duration = horizon;
	body.sentAt = s.now;
}

}

void syncBodies() {
	State& s = state();
	RustBodies awake{};
	a3d_rust_awake_bodies(s.engine, &awake);
	float horizon = s.settings.syncHorizon;
	double rate = double(s.settings.maxUpdates);
	s.budget = std::min(s.budget + rate * std::max(s.now - s.syncedAt, 0.0), rate * BurstTime);
	s.syncedAt = s.now;
	std::vector<Due> due;
	for (uint32_t at = 0; at != awake.count; ++at) {
		const RustSide& side = awake.bodies[at];
		RustBody id = side.body;
		if (Kind(side.kind) != Kind::Object) {
			continue;
		}
		Body* body = findBody(int(side.index));
		if (body == nullptr || body->id != id) {
			continue;
		}
		Vector3 current = bodyPosition(id);
		if (current.z < s.settings.floor) {
			a3d_rust_sleep_body(s.engine, id);
			continue;
		}
		if (body->sync == Sync::None) {
			continue;
		}
		Vector3 velocity = linearVelocity(id);
		Vector3 spin = angularVelocity(id);
		bool arrived = s.now >= body->sentAt + body->duration;
		bool moving = glm::length(velocity) > StillSpeed;
		Vector3 braking(0.0f);
		float falling = 0.0f;
		double since = s.now - body->velocityAt;
		if (body->velocityAt >= 0.0 && since > 0.0 && since < FreshVelocity) {
			Vector3 change = (velocity - body->lastVelocity) / float(since);
			if (change.z > -FreeFallHigh && change.z < -FreeFallLow) {
				falling = change.z;
			}
			change.z = 0.0f;
			if (glm::length(change) <= MaximumAcceleration) {
				braking = (change + body->braking) * 0.5f;
			}
		}
		body->braking = braking;
		if (glm::dot(Vector3(velocity.x, velocity.y, 0.0f), braking) >= 0.0f) {
			braking = Vector3(0.0f);
		}
		body->lastVelocity = velocity;
		body->velocityAt = s.now;
		glm::quat ahead = bodyRotation(id);
		double remaining = std::max(body->sentAt + body->duration - s.now, 0.0);
		if (glm::length(spin) > 0.001f) {
			ahead = spun(ahead, spin, float(remaining));
		}
		float allowed = body->syncError + body->offset * (1.0f - clientProgress(*body));
		float strayed = glm::distance(current, clientPosition(*body)) / allowed;
		float turned = angleBetween(ahead, body->heading) / std::min(body->syncError / body->reach, MaximumTurn);
		float urgency = std::max(std::max(strayed, turned), arrived && moving ? 1.0f : 0.0f);
		if (!nearZero(braking) && remaining > 0.0) {
			Vector3 stop = travel(velocity, braking, settle(velocity, braking, float(remaining)));
			Vector3 stopAt = current + Vector3(stop.x, stop.y, 0.0f);
			urgency = std::max(urgency, glm::distance(Vector3(stopAt.x, stopAt.y, 0.0f), Vector3(body->to.x, body->to.y, 0.0f)) / body->syncError);
		}
		if (urgency < 1.0f) {
			continue;
		}
		due.push_back({ id, body, urgency, turned >= 1.0f, moving, braking + Vector3(0.0f, 0.0f, falling) });
	}
	std::sort(due.begin(), due.end(), [](const Due& first, const Due& second) {
		return first.urgency > second.urgency;
	});
	for (const Due& entry : due) {
		if (s.budget < 1.0) {
			break;
		}
		Body* body = entry.body;
		Vector3 current = bodyPosition(entry.id);
		Vector3 velocity = linearVelocity(entry.id);
		glm::quat rotation = bodyRotation(entry.id);
		Vector3 spin = angularVelocity(entry.id);
		Vector3 client = clientPosition(*body);
		float span = settle(velocity, entry.acceleration, horizon);
		if (entry.acceleration.z < 0.0f) {
			span = std::min(span, std::sqrt(8.0f * SagShare * body->syncError / -entry.acceleration.z));
		}
		Vector3 motion = travel(velocity, entry.acceleration, span);
		float share = a3d_rust_sweep_body(s.engine, entry.id, glm::value_ptr(motion));
		float duration = std::max(span * share, 1.0f / s.settings.rate);
		if (!entry.moving) {
			duration = std::min(duration, StillMoveTime);
		}
		Vector3 target = current + motion * share;
		if (glm::length(spin) > 0.001f) {
			rotation = spun(rotation, spin, duration);
		}
		Vector3 euler = nearestEuler(toEuler(rotation), body->rotation);
		float distance = glm::distance(client, target);
		if (distance < Nudge) {
			if (!entry.turned) {
				continue;
			}
			target.z += Nudge;
			distance = glm::distance(client, target);
		}
		body->offset = glm::distance(client, current);
		move(*body, client, target, distance / duration, euler, duration);
		s.budget -= 1.0;
	}
}

void syncRest(Body& body) {
	State& s = state();
	Vector3 rest = bodyPosition(body.id);
	glm::quat rotation = bodyRotation(body.id);
	Vector3 euler = nearestEuler(toEuler(rotation), body.rotation);
	Vector3 client = clientPosition(body);
	float distance = glm::distance(client, rest);
	if (distance < Nudge) {
		if (angleBetween(rotation, toQuat(clientRotation(body))) > RestTurn) {
			place(body, rest, euler);
		}
		return;
	}
	body.offset = distance;
	move(body, client, rest, distance / RestMoveTime, euler, RestMoveTime);
	s.budget -= 1.0;
}

void syncTeleport(Body& body) {
	Vector3 euler = nearestEuler(toEuler(bodyRotation(body.id)), body.rotation);
	place(body, bodyPosition(body.id), euler);
}

void showBody(int index) {
	State& s = state();
	Body* body = findBody(index);
	if (body == nullptr || body->kind != Kind::Object || body->modelid < 0 || body->sync != Sync::None || s.objects == nullptr) {
		return;
	}
	IObject* object = s.objects->create(body->modelid, bodyPosition(body->id), toEuler(bodyRotation(body->id)), s.settings.drawDistance);
	if (object == nullptr) {
		return;
	}
	int objectid = object->getID();
	if (objectid >= int(s.objectBodies.size())) {
		s.objectBodies.resize(size_t(objectid) + 1, -1);
	}
	s.objectBodies[size_t(objectid)] = index;
	body->objectid = objectid;
	body->sync = Sync::Object;
}

void hideBody(Body& body) {
	State& s = state();
	if (body.sync != Sync::Object || s.objects == nullptr) {
		return;
	}
	int objectid = body.objectid;
	body.sync = Sync::None;
	body.objectid = -1;
	if (objectid >= 0 && objectid < int(s.objectBodies.size())) {
		s.objectBodies[size_t(objectid)] = -1;
	}
	s.objects->release(objectid);
}

void loseObject(int objectid) {
	State& s = state();
	if (objectid < 0 || objectid >= int(s.objectBodies.size()) || s.objectBodies[size_t(objectid)] < 0) {
		return;
	}
	int index = s.objectBodies[size_t(objectid)];
	s.objectBodies[size_t(objectid)] = -1;
	Body* body = findBody(index);
	if (body == nullptr || body->sync != Sync::Object || body->objectid != objectid) {
		return;
	}
	body->sync = Sync::None;
	body->objectid = -1;
	s.orphans.push_back(index);
}

void reshowBodies() {
	State& s = state();
	if (s.restarted) {
		for (int index : s.orphans) {
			Body* body = findBody(index);
			if (body == nullptr || body->sync != Sync::None) {
				continue;
			}
			showBody(index);
			if (body->sync == Sync::Object) {
				syncTeleport(*body);
			}
		}
	}
	s.orphans.clear();
	s.restarted = false;
}

}
