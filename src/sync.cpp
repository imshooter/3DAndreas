#include "physics.hpp"

#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/ShapeCast.h>

#include <algorithm>
#include <cmath>

namespace physics {

namespace {

constexpr float StillSpeed = 0.05f;
constexpr float GrazeCosine = 0.1f;
constexpr float StillMoveTime = 0.1f;
constexpr float MaximumTurn = 0.5f;
constexpr float ForesightShare = 0.33f;
constexpr float Nudge = 0.003f;
constexpr float MaximumAcceleration = 25.0f;
constexpr double FreshVelocity = 0.2;
constexpr float FreeFallLow = 5.0f;
constexpr float FreeFallHigh = 15.0f;
constexpr double BurstTime = 0.25;
constexpr float RestMoveTime = 0.1f;
constexpr float RestTurn = 0.02f;
constexpr float SagShare = 0.8f;

/**
 * From an object that got its shot to the word that brings it back, so the word is the last to arrive.
 */
constexpr double ReturnDelay = 0.25;

/**
 * The game turns an object by the share of its way it has gone, and far from the middle of the map no
 * frame takes it less than a quarter of a millimetre along X or Y. What turns and would go slower than
 * `CrawlSpeed` metres a second keeps its X and Y for that move, so all of its way is height.
 */
constexpr float CrawlSpeed = 0.03f;

/**
 * What the game asks of an object before a bullet throws it, in the columns of object.dat.
 */
constexpr float ImmovableMass = 99998.0f;
constexpr float UnharmedMultiplier = 99.9f;
constexpr int BreakableEffect = 200;

/**
 * The game turns an object along the shortest way to where a move ends, and a frame or two late, so
 * what a move turns and `ClientLag` seconds more of the spin stay within `LargestTurn` radians. A spin
 * that would need moves shorter than `SpinMoveTime` seconds shows as `BlurSpin`.
 */
constexpr float LargestTurn = 3.0f;
constexpr float ClientLag = 0.04f;
constexpr double ClientFrame = 0.0167;
constexpr float MostLaps = 720.0f;
constexpr float SpinMoveTime = 0.1f;
constexpr float BlurSpin = LargestTurn / (SpinMoveTime + ClientLag);

/**
 * `hangs` marks what swings from a hinge or a rope, whose speed bends all the way.
 */
struct Due {
	JPH::BodyID id;
	Body* body;
	float urgency;
	bool turned;
	bool moving;
	bool turning;
	bool hangs;
	JPH::Vec3 acceleration;
};

class FirstImpact final : public JPH::CastShapeCollector {
public:
	explicit FirstImpact(JPH::Vec3Arg motion) : heading_(motion.Normalized()) {
	}

	void AddHit(const JPH::ShapeCastResult& result) override {
		if (result.mFraction >= GetEarlyOutFraction() || result.mPenetrationAxis.IsNearZero()) {
			return;
		}
		if (heading_.Dot(result.mPenetrationAxis.Normalized()) <= GrazeCosine) {
			return;
		}
		share = result.mFraction;
		met = result.mBodyID2;
		UpdateEarlyOutFraction(result.mFraction);
	}

	float share = 1.0f;
	JPH::BodyID met;

private:
	JPH::Vec3 heading_;
};

float freeShare(const JPH::BodyID& id, const Body& body, JPH::Vec3Arg motion) {
	const JPH::BodyInterface& bodies = state().system->GetBodyInterfaceNoLock();
	JPH::RefConst<JPH::Shape> shape = bodies.GetShape(id);
	return freeWay(shape, bodies.GetWorldTransform(id), motion, QueryFilter(body.world, body.collisions, body.interior, id));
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

/**
 * The first frame of a move takes the object along but does not turn it yet.
 */
JPH::Quat clientRotation(const Body& body) {
	double elapsed = state().now - body.sentAt;
	if (elapsed >= body.duration) {
		return body.heading;
	}
	return body.turnedFrom.SLERP(body.heading, float(std::max(elapsed - ClientFrame, 0.0) / body.duration));
}

/**
 * How the last move took the body to be turned `seconds` from now.
 */
JPH::Quat foretold(const Body& body, double seconds) {
	return turnBy(body.spin, float(state().now + seconds - body.sentAt)) * body.real;
}

/**
 * What the client should turn to in a move of `seconds`, when it shows `shown` and the body is `real`.
 */
JPH::Quat turnShown(JPH::QuatArg shown, JPH::Quat real, JPH::Vec3 spin, float seconds) {
	float speed = spin.Length();
	if (speed > BlurSpin) {
		JPH::Quat behind = real * shown.Conjugated();
		real = behind * behind.GetTwist(spin / speed).Conjugated() * shown;
		spin *= BlurSpin / speed;
		speed = BlurSpin;
	}
	float room = (LargestTurn - speed * seconds) / angleBetween(shown, real);
	return (turnBy(spin, seconds) * (room < 1.0f ? shown.SLERP(real, room) : real)).Normalized();
}

float settle(JPH::Vec3Arg velocity, JPH::Vec3Arg acceleration, float span) {
	float slowing = velocity.Dot(acceleration);
	return slowing < 0.0f ? std::min(span, velocity.LengthSq() / -slowing) : span;
}

/**
 * How far the origin of an object gets, `arm` metres from the centre of mass it turns about.
 */
JPH::Vec3 travel(JPH::Vec3Arg velocity, JPH::Vec3Arg acceleration, JPH::Vec3Arg spin, JPH::Vec3Arg arm, float span) {
	JPH::Vec3 way = velocity * span + acceleration * (0.5f * span * span);
	return arm.IsNearZero() ? way : way + turnBy(spin, span) * arm - arm;
}

/**
 * The server takes an angle of -1000 degrees or less for no turn at all, so the laps never add up to it.
 */
float nearestAngle(float angle, float previous) {
	float nearest = angle + 360.0f * std::round((previous - angle) / 360.0f);
	return std::abs(nearest) <= MostLaps ? nearest : angle;
}

Vector3 nearestEuler(Vector3 euler, Vector3 previous) {
	return Vector3(nearestAngle(euler.x, previous.x), nearestAngle(euler.y, previous.y), nearestAngle(euler.z, previous.z));
}

/**
 * A move that covers no distance takes no time on the client, so what only turns also goes up or down.
 */
float nudged(float client, float target) {
	return client + (client > target ? -Nudge : Nudge);
}

void callMover(Body& body, Vector3 position, float speed, Vector3 rotation) {
	Script* script = ownerOf(body);
	if (script == nullptr) {
		return;
	}
	callPublic(*script, "@A3D_MoveDynamicObject", { cell(body.objectid), amx_ftoc(position.x), amx_ftoc(position.y), amx_ftoc(position.z), amx_ftoc(speed), amx_ftoc(rotation.x), amx_ftoc(rotation.y), amx_ftoc(rotation.z) });
}

/**
 * Has the client show a body still at a place from now on.
 */
void rest(Body& body, Vector3 position, Vector3 rotation) {
	body.from = position;
	body.to = position;
	body.offset = 0.0f;
	body.rotation = rotation;
	body.heading = toJolt(rotation);
	body.turnedFrom = body.heading;
	body.real = body.heading;
	body.spin = JPH::Vec3::sZero();
	body.speed = 0.0f;
	body.duration = 0.0;
	body.sentAt = state().now;
}

void place(Body& body, Vector3 position, Vector3 rotation) {
	State& s = state();
	if (body.sync == Sync::Object) {
		if (!host::objectExists(body.objectid)) {
			return;
		}
		if (host::objectMoving(body.objectid)) {
			host::stopObject(body.objectid);
			++s.updates;
		}
		host::placeObject(body.objectid, position, rotation);
		s.updates += 2;
	} else if (body.sync == Sync::Script) {
		callMover(body, position, 0.0f, rotation);
		++s.updates;
	}
	rest(body, position, rotation);
}

void move(Body& body, Vector3 client, Vector3 target, float duration, JPH::QuatArg real, JPH::Vec3Arg spin) {
	State& s = state();
	JPH::Quat turnedFrom = clientRotation(body);
	Vector3 rotation = nearestEuler(toEuler(turnShown(turnedFrom, real, spin, duration)), body.rotation);
	float speed = glm::distance(client, target) / duration;
	if (body.sync == Sync::Object) {
		if (!host::objectExists(body.objectid)) {
			return;
		}
		host::moveObject(body.objectid, target, rotation, speed);
	} else if (body.sync == Sync::Script) {
		callMover(body, target, speed, rotation);
	}
	++s.updates;
	body.from = client;
	body.to = target;
	body.rotation = rotation;
	body.turnedFrom = turnedFrom;
	body.heading = toJolt(rotation);
	body.real = real;
	body.spin = spin;
	body.speed = speed;
	body.duration = duration;
	body.sentAt = s.now;
}

bool gameThrows(int modelid) {
	const Model* model = findModel(modelid);
	if (model == nullptr || (model->flags & ModelDynamic) == 0) {
		return false;
	}
	const Dynamics& dynamics = model->dynamics;
	return dynamics.mass < ImmovableMass && dynamics.uprootLimit <= 0.0f && dynamics.damageMultiplier < UnharmedMultiplier && dynamics.damageEffect < BreakableEffect;
}

void rememberShot(int index, const Body& body) {
	State& s = state();
	if (std::none_of(s.shots.begin(), s.shots.end(), [&](const Shot& shot) { return shot.id == body.id; })) {
		s.shots.push_back({ index, body.id, s.now });
	}
}

}

JPH::Quat turnBy(JPH::Vec3Arg spin, float seconds) {
	float speed = spin.Length();
	return speed > 0.001f ? JPH::Quat::sRotation(spin / speed, speed * seconds) : JPH::Quat::sIdentity();
}

void syncBodies() {
	State& s = state();
	JPH::BodyIDVector active;
	s.system->GetActiveBodies(JPH::EBodyType::RigidBody, active);
	JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	float horizon = s.settings.syncHorizon;
	double interval = 1.0 / double(s.settings.rate);
	double rate = double(s.settings.maxUpdates);
	s.budget = std::min(s.budget + rate * std::max(s.now - s.syncedAt, 0.0), rate * BurstTime);
	s.syncedAt = s.now;
	std::vector<Due> due;
	for (const JPH::BodyID& id : active) {
		uint64_t data = bodies.GetUserData(id);
		if (kindOf(data) != Kind::Object) {
			continue;
		}
		Body* body = findBody(indexOf(data));
		if (body == nullptr) {
			continue;
		}
		JPH::RVec3 position = bodies.GetPosition(id);
		if (position.GetZ() < s.settings.floor) {
			bodies.SetLinearAndAngularVelocity(id, JPH::Vec3::sZero(), JPH::Vec3::sZero());
			bodies.DeactivateBody(id);
			continue;
		}
		if (body->sync == Sync::None || swingsByItself(*body)) {
			continue;
		}
		JPH::Vec3 velocity = bodies.GetLinearVelocity(id);
		Vector3 current = toPoint(position);
		JPH::Quat rotation = bodies.GetRotation(id);
		placeOnHinge(*body, current, rotation);
		JPH::Vec3 spin = bodies.GetAngularVelocity(id);
		bool arrives = s.now + interval > body->sentAt + body->duration;
		bool moving = velocity.Length() > StillSpeed;
		bool turning = spin.Length() * body->reach > StillSpeed;
		bool hinged = body->hinge != InvalidJoint;
		bool hangs = hinged || body->ropes > 0;
		JPH::Vec3 braking = JPH::Vec3::sZero();
		float falling = 0.0f;
		double since = s.now - body->velocityAt;
		if (body->velocityAt >= 0.0 && since > 0.0 && since < FreshVelocity) {
			JPH::Vec3 change = (velocity - body->lastVelocity) / float(since);
			if (!hangs) {
				if (change.GetZ() > -FreeFallHigh && change.GetZ() < -FreeFallLow) {
					falling = change.GetZ();
				}
				change.SetZ(0.0f);
			}
			if (change.Length() <= MaximumAcceleration) {
				braking = (change + body->braking) * 0.5f;
			}
		}
		body->braking = braking;
		if (!hangs && JPH::Vec3(velocity.GetX(), velocity.GetY(), 0.0f).Dot(braking) >= 0.0f) {
			braking = JPH::Vec3::sZero();
		}
		body->lastVelocity = velocity;
		body->velocityAt = s.now;
		double remaining = std::max(body->sentAt + body->duration - s.now, 0.0);
		float allowed = body->syncError + body->offset * (1.0f - clientProgress(*body));
		float strayed = glm::distance(current, clientPosition(*body)) / allowed;
		float turned = 0.0f;
		if (arrives) {
			turned = angleBetween(rotation, body->heading);
		} else if (spin.Length() <= BlurSpin) {
			float later = hinged ? 0.0f : angleBetween(turnBy(spin, float(remaining)) * rotation, foretold(*body, remaining));
			turned = std::max(angleBetween(rotation, foretold(*body, 0.0)), later * ForesightShare);
		}
		turned /= std::min(body->syncError / body->reach, MaximumTurn);
		float urgency = std::max(std::max(strayed, turned), arrives && (moving || turning) ? 1.0f : 0.0f);
		if (!hangs && !braking.IsNearZero() && remaining > 0.0) {
			JPH::Vec3 arm(position - bodies.GetCenterOfMassPosition(id));
			JPH::Vec3 stop = travel(velocity, braking, spin, arm, settle(velocity, braking, float(remaining)));
			Vector3 stopAt = current + Vector3(stop.GetX(), stop.GetY(), 0.0f);
			urgency = std::max(urgency, glm::distance(Vector3(stopAt.x, stopAt.y, 0.0f), Vector3(body->to.x, body->to.y, 0.0f)) / body->syncError);
		}
		if (urgency < 1.0f) {
			continue;
		}
		due.push_back({ id, body, urgency, turned >= 1.0f, moving, turning, hangs, braking + JPH::Vec3(0.0f, 0.0f, falling) });
	}
	std::sort(due.begin(), due.end(), [](const Due& first, const Due& second) {
		return first.urgency > second.urgency;
	});
	for (const Due& entry : due) {
		if (s.budget < 1.0) {
			break;
		}
		Body* body = entry.body;
		JPH::RVec3 position = bodies.GetPosition(entry.id);
		JPH::Vec3 velocity = bodies.GetLinearVelocity(entry.id);
		JPH::Quat rotation = bodies.GetRotation(entry.id);
		JPH::Vec3 spin = bodies.GetAngularVelocity(entry.id);
		Vector3 current = toPoint(position);
		placeOnHinge(*body, current, rotation);
		Vector3 client = clientPosition(*body);
		float sag = SagShare * body->syncError;
		float span = std::min(entry.hangs ? horizon : settle(velocity, entry.acceleration, horizon), std::max(LargestTurn / std::max(spin.Length(), 0.001f) - ClientLag, SpinMoveTime));
		float share = 1.0f;
		JPH::Vec3 motion;
		if (!foreseeHinge(*body, sag, span, motion, spin)) {
			JPH::Vec3 arm(position - bodies.GetCenterOfMassPosition(entry.id));
			JPH::Vec3 bend = (entry.hangs ? entry.acceleration : JPH::Vec3(0.0f, 0.0f, entry.acceleration.GetZ())) + spin.Cross(spin.Cross(arm));
			if (!bend.IsNearZero()) {
				span = std::max(std::min(span, std::sqrt(8.0f * sag / bend.Length())), 1.0f / s.settings.rate);
			}
			motion = travel(velocity, entry.acceleration, spin, arm, span);
			share = entry.moving ? freeShare(entry.id, *body, motion) : 1.0f;
		}
		float duration = std::max(span * share, 1.0f / s.settings.rate);
		if (!entry.moving && !entry.turning) {
			duration = std::min(duration, StillMoveTime);
		}
		Vector3 target = current + Vector3(motion.GetX(), motion.GetY(), motion.GetZ()) * share;
		if (entry.turning && glm::distance(Vector2(client), Vector2(target)) < CrawlSpeed * duration) {
			target.x = client.x;
			target.y = client.y;
		}
		if (glm::distance(client, target) < Nudge) {
			if (!entry.turned && !entry.turning) {
				continue;
			}
			target.z = nudged(client.z, target.z);
		}
		body->offset = glm::distance(client, current);
		move(*body, client, target, duration, rotation, spin);
		s.budget -= 1.0;
	}
}

void syncRest(Body& body) {
	State& s = state();
	if (body.sync == Sync::None || swingsByItself(body)) {
		return;
	}
	const JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	Vector3 rest = toPoint(bodies.GetPosition(body.id));
	JPH::Quat rotation = bodies.GetRotation(body.id);
	placeOnHinge(body, rest, rotation);
	Vector3 client = clientPosition(body);
	float distance = glm::distance(client, rest);
	if (distance < Nudge) {
		if (angleBetween(rotation, clientRotation(body)) <= RestTurn) {
			return;
		}
		rest.z = nudged(client.z, rest.z);
	}
	body.offset = distance;
	move(body, client, rest, RestMoveTime, rotation, JPH::Vec3::sZero());
	s.budget -= 1.0;
}

void syncTeleport(Body& body) {
	const JPH::BodyInterface& bodies = state().system->GetBodyInterfaceNoLock();
	place(body, toPoint(bodies.GetPosition(body.id)), nearestEuler(toEuler(bodies.GetRotation(body.id)), body.rotation));
}

void resumeSync(Body& body) {
	const JPH::BodyInterface& bodies = state().system->GetBodyInterfaceNoLock();
	rest(body, clientPosition(body), nearestEuler(toEuler(bodies.GetRotation(body.id)), body.rotation));
}

float freeWay(const JPH::Shape* shape, JPH::RMat44Arg from, JPH::Vec3Arg way, const JPH::BodyFilter& filter, const JPH::BroadPhaseLayerFilter& layers, JPH::BodyID* met) {
	if (way.IsNearZero()) {
		return 1.0f;
	}
	JPH::RShapeCast cast = JPH::RShapeCast::sFromWorldTransform(shape, JPH::Vec3::sReplicate(1.0f), from, way);
	JPH::ShapeCastSettings settings;
	FirstImpact impact(way);
	state().system->GetNarrowPhaseQuery().CastShape(cast, settings, from.GetTranslation(), impact, layers, {}, filter);
	if (met != nullptr) {
		*met = impact.met;
	}
	return impact.share;
}

void shootObject(int objectid, const Bullet& bullet) {
	State& s = state();
	if (objectid < 0 || objectid >= int(s.objectBodies.size())) {
		return;
	}
	int index = s.objectBodies[size_t(objectid)];
	const Body* body = findBody(index);
	if (body != nullptr && gameThrows(body->modelid)) {
		rememberShot(index, *body);
		shootDoor(*body, bullet);
	}
}

void shootObject(int modelid, Vector3 position, const Bullet& bullet) {
	if (!gameThrows(modelid)) {
		return;
	}
	for (int index = 0; index != int(state().bodies.size()); ++index) {
		const Body* body = findBody(index);
		if (body != nullptr && body->sync == Sync::Script && glm::distance(body->to, position) < Nudge) {
			rememberShot(index, *body);
			shootDoor(*body, bullet);
		}
	}
}

void returnShot() {
	State& s = state();
	if (s.shots.empty()) {
		return;
	}
	const JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	auto due = std::partition(s.shots.begin(), s.shots.end(), [&](const Shot& shot) { return s.now < shot.at + ReturnDelay; });
	for (auto shot = due; shot != s.shots.end(); ++shot) {
		Body* body = findBody(shot->phys);
		if (body == nullptr || body->id != shot->id || body->sync == Sync::None || swingsByItself(*body)) {
			continue;
		}
		if (body->duration > 0.0 && body->sentAt + body->duration > shot->at) {
			continue;
		}
		JPH::RVec3 at = bodies.GetPosition(body->id);
		Vector3 position(float(at.GetX()), float(at.GetY()), float(at.GetZ()));
		JPH::Quat rotation = bodies.GetRotation(body->id);
		Vector3 beside(position.x, position.y, position.z + Nudge);
		place(*body, beside, nearestEuler(toEuler(rotation), body->rotation));
		move(*body, beside, position, StillMoveTime, rotation, JPH::Vec3::sZero());
	}
	s.shots.erase(due, s.shots.end());
}

void showBody(int index) {
	State& s = state();
	Body* body = findBody(index);
	if (body == nullptr || body->kind != Kind::Object || body->modelid < 0 || body->sync != Sync::None || !host::hasObjects()) {
		return;
	}
	const JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	JPH::RVec3 position = bodies.GetPosition(body->id);
	int objectid = host::createObject(body->modelid, Vector3(float(position.GetX()), float(position.GetY()), float(position.GetZ())), toEuler(bodies.GetRotation(body->id)), s.settings.drawDistance);
	if (objectid < 0) {
		return;
	}
	if (objectid >= int(s.objectBodies.size())) {
		s.objectBodies.resize(size_t(objectid) + 1, -1);
	}
	s.objectBodies[size_t(objectid)] = index;
	body->objectid = objectid;
	body->sync = Sync::Object;
}

void hideBody(Body& body) {
	State& s = state();
	if (body.sync != Sync::Object) {
		return;
	}
	int objectid = body.objectid;
	body.sync = Sync::None;
	body.objectid = -1;
	if (objectid >= 0 && objectid < int(s.objectBodies.size())) {
		s.objectBodies[size_t(objectid)] = -1;
	}
	host::destroyObject(objectid);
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
