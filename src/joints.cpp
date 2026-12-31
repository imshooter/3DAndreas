#include "core.hpp"
#include "physics.hpp"

#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <Jolt/Physics/PhysicsStepListener.h>

#include <algorithm>
#include <cfloat>
#include <cmath>

namespace physics {

namespace {

/**
 * How the game closes a door: `DoorPull` radians a second squared for each radian it is open, `DoorReach`
 * radians at most, until it turns at `DoorSpeed`. It stops at `DoorOpening` degrees, comes back from there
 * with `DoorBounce` of its speed, and the air leaves it `DoorAir` of it every frame of the game.
 */
constexpr float DoorPull = 5.0f;
constexpr float DoorReach = 0.3f;
constexpr float DoorSpeed = 1.0f;
constexpr float DoorOpening = 108.0f;
constexpr float DoorBounce = 0.2f;
constexpr float DoorAir = 0.98f;
constexpr float GameFrames = 50.0f;

/**
 * The game gives every door the same moment of inertia about its hinges, in kilograms times square
 * metres, and the mean elasticity of a door and a ped.
 */
constexpr float DoorInertia = 5.0f;
constexpr float DoorElasticity = 0.075f;
constexpr float Upright = 0.999f;

/**
 * A bullet pushes a door straight into the face it hits, by `DoorShot` newton seconds, and each pellet of a
 * shotgun after the first by `PelletShare` of that.
 */
constexpr float DoorShot = 10.0f;
constexpr float PelletShare = 0.2f;

/**
 * Slower than `LatchSpeed` radians a second and within `LatchAngle` radians of closed, a hinge that closes
 * by itself stays there.
 */
constexpr float LatchSpeed = 0.5f;
constexpr float LatchAngle = 0.01f;

/**
 * What a script turns gets to its speed and loses it at `TurnPull` radians a second squared, as strong as
 * that takes, and a rope at `WindPull` metres a second squared, half of what a load falls at, so that
 * never hops as the rope stops. They are there within `Arrived` radians or metres. Slower than `Rests`
 * radians a second nothing turns.
 */
constexpr float TurnPull = 50.0f;
constexpr float WindPull = 5.0f;
constexpr float Arrived = 0.001f;
constexpr float Rests = 0.0001f;

/**
 * What stops a hinge that a script turns, so it gets on at less than `Stalls` of what it was to, has it push
 * half as hard after every step, down to `PressPull` radians a second squared. Once it gets on by `GetsOn` of
 * that, and at `UnderWay` of its speed, it is soon as strong as before.
 */
constexpr float PressPull = 1.0f;
constexpr float Stalls = 0.25f;
constexpr float GetsOn = 0.75f;
constexpr float UnderWay = 0.1f;

/**
 * A rope within `Slack` metres of its length is taut, and what is past it comes back by `Recovery` of that
 * in a step.
 */
constexpr float ShortestRope = 0.01f;
constexpr float Slack = 0.01f;
constexpr float Recovery = 0.2f;

/**
 * What holds an object gives a little, so a jerk spreads over about `GiveTime` seconds, however long a
 * step is.
 */
constexpr float GiveTime = 0.05f;

/**
 * A joint whose holder was gone takes hold again once its ends are `RejoinReach` metres apart at most.
 */
constexpr float RejoinReach = 1.0f;

/**
 * What hits a hinged object near its hinge has the whole of it against it, which takes the solver more rounds than
 * what is loose. What it rubs along, as a gate the ground, is less than `RubsCosine` in its way.
 */
constexpr JPH::uint VelocitySteps = 60;
constexpr JPH::uint PositionSteps = 8;
constexpr float RubsCosine = 0.1f;

/**
 * No end of what turns about a hinge goes `LookEvery` metres without a look at what is in its way. That is what it
 * would be in by `Graze` metres and was not before. Once it touches that the solver sees to the rest.
 */
constexpr float LookEvery = 0.1f;
constexpr float Graze = 0.04f;
constexpr float Touches = 0.02f;

/**
 * What a script turns stops where it touches somebody or a vehicle. These do not give, so near the hinge the solver
 * would take hundreds of rounds to stop it, and the game would show it go through a player. One who is in it by less
 * than `PlayerIn` metres stops it too.
 */
constexpr float PlayerIn = 0.35f;

constexpr float FullTurn = 2.0f * JPH::JPH_PI;

JPH::Body& bodyOf(const JPH::BodyID& id) {
	return *state().system->GetBodyLockInterfaceNoLock().TryGetBody(id);
}

JPH::Body& bodyOf(const Joint& joint) {
	return bodyOf(findBody(joint.phys)->id);
}

JPH::HingeConstraint& hingeOf(const Joint& joint) {
	return static_cast<JPH::HingeConstraint&>(*joint.constraint);
}

JPH::DistanceConstraint& ropeOf(const Joint& joint) {
	return static_cast<JPH::DistanceConstraint&>(*joint.constraint);
}

JPH::Vec3 toVec(Vector3 value) {
	return JPH::Vec3(value.x, value.y, value.z);
}

JPH::RVec3 heldAt(const JPH::Body& body, JPH::Vec3Arg offset) {
	return body.GetWorldTransform() * offset;
}

uint64_t pairOf(uint32_t first, uint32_t second) {
	return uint64_t(std::min(first, second)) << 32 | std::max(first, second);
}

/**
 * The body that holds a joint, `Body::sFixedToWorld` for the map, or `nullptr` while it has none in the
 * world of the object, as a player in a vehicle.
 */
JPH::Body* holderOf(const Joint& joint) {
	const State& s = state();
	auto among = [&](const std::vector<JPH::BodyID>& ids) {
		return joint.holderid >= 0 && joint.holderid < int(ids.size()) ? ids[size_t(joint.holderid)] : JPH::BodyID();
	};
	JPH::BodyID id;
	switch (joint.holder) {
	case Hit::Map:
		return &JPH::Body::sFixedToWorld;
	case Hit::Object:
	case Hit::Static:
		id = findBody(joint.holderid) != nullptr ? findBody(joint.holderid)->id : JPH::BodyID();
		break;
	case Hit::Player:
		id = among(s.playerBodies);
		break;
	case Hit::Vehicle:
		id = among(s.vehicleBodies);
		break;
	case Hit::Actor:
		id = among(s.actorBodies);
		break;
	case Hit::Water:
		break;
	}
	if (id.IsInvalid() || !s.bodyContexts[id.GetIndex()].matches(s.bodyContexts[findBody(joint.phys)->id.GetIndex()])) {
		return nullptr;
	}
	return &bodyOf(id);
}

/**
 * Where what holds a joint is, also before it has a body, as a vehicle a script made just now.
 */
bool placeOf(const Joint& joint, JPH::RMat44& place) {
	if (const JPH::Body* holder = holderOf(joint)) {
		place = holder->GetWorldTransform();
		return true;
	}
	host::PlayerView player;
	host::VehicleView vehicle;
	host::ActorView actor;
	Vector3 position;
	JPH::Quat rotation = JPH::Quat::sIdentity();
	if (joint.holder == Hit::Player && host::player(joint.holderid, player)) {
		position = player.position;
	} else if (joint.holder == Hit::Vehicle && host::vehicle(joint.holderid, vehicle, true)) {
		position = vehicle.position;
		rotation = vehicleRotation(vehicle.rotation);
	} else if (joint.holder == Hit::Actor && host::actor(joint.holderid, actor)) {
		position = actor.position;
	} else {
		return false;
	}
	place = JPH::RMat44::sRotationTranslation(rotation, toJoltPoint(position));
	return placeable(position);
}

/**
 * Has an object weigh, spin down, bounce and pass through the frame as the doors of the game do.
 */
void hangDoor(Body& object, Unhung& unhung) {
	JPH::Body& body = bodyOf(object.id);
	JPH::MotionProperties& motion = *body.GetMotionProperties();
	unhung = { object.mass, body.GetRestitution(), motion.GetLinearDamping(), motion.GetAngularDamping(), motion.GetGravityFactor(), object.collisions & (CollideMap | CollideStatic) };
	JPH::MassProperties one = body.GetShape()->GetMassProperties();
	one.ScaleToMass(1.0f);
	JPH::Vec3 middle = body.GetShape()->GetCenterOfMass();
	weighBody(object, std::clamp(DoorInertia / (one.mInertia(2, 2) + JPH::Square(middle.GetX()) + JPH::Square(middle.GetY())), LightestMass, HeaviestMass));
	float rate = state().settings.rate;
	float damping = (1.0f - std::pow(DoorAir, GameFrames / rate)) * rate;
	motion.SetLinearDamping(damping);
	motion.SetAngularDamping(damping);
	motion.SetGravityFactor(0.0f);
	body.SetRestitution(DoorElasticity);
	object.collisions &= ~unhung.collisions;
	regroupBody(object);
}

void takeDoorOff(Body& object, const Unhung& unhung) {
	JPH::Body& body = bodyOf(object.id);
	JPH::MotionProperties& motion = *body.GetMotionProperties();
	weighBody(object, unhung.mass);
	motion.SetLinearDamping(unhung.linearDamping);
	motion.SetAngularDamping(unhung.angularDamping);
	motion.SetGravityFactor(unhung.gravity);
	body.SetRestitution(unhung.bounce);
	object.collisions |= unhung.collisions;
	regroupBody(object);
}

void wake(const Joint& joint) {
	state().system->GetBodyInterface().ActivateBody(findBody(joint.phys)->id);
}

void tend(int index) {
	std::vector<int>& tended = state().tendedJoints;
	if (std::find(tended.begin(), tended.end(), index) == tended.end()) {
		tended.push_back(index);
	}
}

bool isPivot(const Joint& joint) {
	return std::max(joint.length, joint.target) <= ShortestRope;
}

void join(Joint& joint) {
	State& s = state();
	JPH::Body* holder = holderOf(joint);
	if (holder == nullptr) {
		return;
	}
	JPH::Body& body = bodyOf(joint);
	if (joint.kind == JointKind::Hinge) {
		JPH::HingeConstraintSettings settings;
		settings.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
		settings.mPoint1 = JPH::RVec3(joint.hold - holder->GetShape()->GetCenterOfMass());
		settings.mPoint2 = JPH::RVec3(joint.offset - body.GetShape()->GetCenterOfMass());
		settings.mHingeAxis1 = joint.axis;
		settings.mNormalAxis1 = joint.axis.GetNormalizedPerpendicular();
		settings.mHingeAxis2 = joint.closed.Conjugated() * joint.axis;
		settings.mNormalAxis2 = joint.closed.Conjugated() * settings.mNormalAxis1;
		settings.mLimitsMin = joint.lowest;
		settings.mLimitsMax = joint.highest;
		joint.constraint = static_cast<JPH::TwoBodyConstraint*>(settings.Create(*holder, body));
		++s.hinges;
	} else if (isPivot(joint)) {
		JPH::PointConstraintSettings settings;
		settings.mPoint1 = heldAt(*holder, joint.hold);
		settings.mPoint2 = heldAt(body, joint.offset);
		joint.constraint = static_cast<JPH::TwoBodyConstraint*>(settings.Create(*holder, body));
	} else {
		if (!joint.moving) {
			joint.length = joint.target;
		}
		JPH::DistanceConstraintSettings settings;
		settings.mPoint1 = heldAt(*holder, joint.hold);
		settings.mPoint2 = heldAt(body, joint.offset);
		settings.mMinDistance = 0.0f;
		settings.mMaxDistance = joint.length;
		joint.constraint = static_cast<JPH::TwoBodyConstraint*>(settings.Create(*holder, body));
	}
	joint.holderBody = holder->GetID();
	if (!joint.holderBody.IsInvalid()) {
		s.holders.insert(joint.holderBody.GetIndex());
		if (joint.kind == JointKind::Hinge) {
			s.hingedPairs.insert(pairOf(joint.holderBody.GetIndex(), body.GetID().GetIndex()));
		}
	}
	s.system->AddConstraint(joint.constraint);
	if (joint.kind == JointKind::Hinge) {
		weighBody(*findBody(joint.phys), findBody(joint.phys)->mass);
	}
	wake(joint);
}

void part(Joint& joint) {
	State& s = state();
	if (joint.constraint == nullptr) {
		return;
	}
	if (!joint.holderBody.IsInvalid()) {
		s.holders.erase(s.holders.find(joint.holderBody.GetIndex()));
		if (joint.kind == JointKind::Hinge) {
			s.hingedPairs.erase(s.hingedPairs.find(pairOf(joint.holderBody.GetIndex(), findBody(joint.phys)->id.GetIndex())));
		}
	}
	s.hinges -= joint.kind == JointKind::Hinge;
	s.system->RemoveConstraint(joint.constraint);
	joint.constraint = nullptr;
	if (joint.kind == JointKind::Hinge) {
		weighBody(*findBody(joint.phys), findBody(joint.phys)->mass);
	}
	wake(joint);
}

bool reaches(const Joint& joint) {
	const JPH::Body* holder = holderOf(joint);
	return holder != nullptr && float((heldAt(bodyOf(joint), joint.offset) - heldAt(*holder, joint.hold)).Length()) <= joint.length + RejoinReach;
}

/**
 * How far a step takes what spins about something `arm` metres away off its arc, as it goes straight.
 */
JPH::Vec3 straysBy(JPH::Vec3Arg spin, JPH::Vec3Arg arm, float step) {
	return arm + spin.Cross(arm) * step - turnBy(spin, step) * arm;
}

/**
 * What turns on a hinge right now. `arm` goes from the hinge to the middle of the body, and `inertia` is
 * how hard the body is to turn about the hinge.
 */
struct Axle {
	explicit Axle(const JPH::HingeConstraint& hinge)
		: holder(*hinge.GetBody1())
		, body(*hinge.GetBody2())
		, motion(*body.GetMotionProperties())
		, pivot(holder.GetCenterOfMassTransform() * hinge.GetLocalSpacePoint1())
		, axis(holder.GetRotation() * hinge.GetLocalSpaceHingeAxis1())
		, arm(body.GetRotation() * -hinge.GetLocalSpacePoint2())
		, mass(1.0f / motion.GetInverseMass())
		, inertia(axis.Dot(momentum(axis)) + mass * axis.Cross(arm).LengthSq()) {
	}

	JPH::Vec3 momentum(JPH::Vec3Arg spin) const {
		JPH::Quat frame = body.GetRotation() * motion.GetInertiaRotation();
		return frame * (frame.InverseRotate(spin) / motion.GetInverseInertiaDiagonal());
	}

	/**
	 * How fast the hinge turns, by the whole momentum about it, as a push on the middle of the body gives
	 * it no spin before the step.
	 */
	float turn() const {
		JPH::Vec3 drift = body.GetLinearVelocity() - holder.GetPointVelocity(body.GetCenterOfMassPosition());
		JPH::Vec3 spin = body.GetAngularVelocity() - holder.GetAngularVelocity();
		return (axis.Dot(momentum(spin)) + mass * axis.Dot(arm.Cross(drift))) / inertia;
	}

	void turnAt(float turn) {
		JPH::Vec3 spin = holder.GetAngularVelocity() + axis * turn;
		body.SetAngularVelocity(spin);
		body.SetLinearVelocity(holder.GetPointVelocity(pivot) + spin.Cross(arm));
	}

	/**
	 * Has the hinge turn `change` radians a second faster, which what holds it feels when it is loose.
	 * Returns the push the hinge gave the middle of the body for that.
	 */
	JPH::Vec3 hasten(float change) {
		if (holder.IsDynamic()) {
			change /= 1.0f + inertia * axis.Dot(holder.GetInverseInertia().Multiply3x3(axis));
			holder.AddAngularImpulse(axis * (-inertia * change));
		}
		body.SetAngularVelocity(body.GetAngularVelocity() + axis * change);
		return shove(axis.Cross(arm) * change);
	}

	/**
	 * Has the hinge turn by what the last step took the middle of the body off its arc. To take it out of what it is
	 * in, that moves it as if it were loose, which near the hinge turns it further in.
	 */
	void settle() {
		float turned = mass * axis.Dot(arm.Cross(JPH::Vec3(body.GetCenterOfMassPosition() - pivot) - arm)) / inertia;
		body.AddRotationStep(axis * turned);
		arm = turnBy(axis * turned, 1.0f) * arm;
	}

	/**
	 * Has the middle of the body start a step from where that, which takes it straight, ends on its arc.
	 */
	void aim(float turn, float step) {
		JPH::Vec3 lead = holder.GetAngularVelocity();
		JPH::Vec3 strays = straysBy(lead + axis * turn, arm, step) + straysBy(lead, JPH::Vec3(pivot - holder.GetCenterOfMassPosition()), step);
		body.AddPositionStep(JPH::Vec3(pivot - body.GetCenterOfMassPosition()) + arm - strays);
	}

	/**
	 * Has the middle of the body go on along its arc after a step, which turned the body and left the middle
	 * going the way it had `before`, when the arm was that. The next step would take it for less speed.
	 * Returns the push the hinge gave for it. Only for a holder nothing moves, as this pushes one side.
	 */
	JPH::Vec3 follow(JPH::Vec3Arg before) {
		return shove(body.GetAngularVelocity().Cross(arm - before));
	}

	JPH::Vec3 shove(JPH::Vec3Arg change) {
		JPH::Vec3 push = change * mass;
		if (holder.IsDynamic()) {
			holder.AddImpulse(-push, pivot);
		}
		body.SetLinearVelocity(body.GetLinearVelocity() + change);
		return push;
	}

	JPH::Body& holder;
	JPH::Body& body;
	const JPH::MotionProperties& motion;
	JPH::RVec3 pivot;
	JPH::Vec3 axis;
	JPH::Vec3 arm;
	float mass;
	float inertia;
};

float angleOf(const Joint& joint) {
	return joint.constraint == nullptr ? 0.0f : hingeOf(joint).GetCurrentAngle();
}

/**
 * How an object is turned while its hinge is at an angle.
 */
JPH::Quat turnedAt(const Joint& joint, float angle) {
	return (hingeOf(joint).GetBody1()->GetRotation() * JPH::Quat::sRotation(joint.axis, angle) * joint.closed).Normalized();
}

bool limited(const Joint& joint) {
	return joint.lowest > -JPH::JPH_PI || joint.highest < JPH::JPH_PI;
}

/**
 * How far a hinge is from where it is to be, the short way round when nothing stops it.
 */
float leftTo(const Joint& joint, float angle) {
	float left = joint.target - angle;
	return limited(joint) ? left : std::remainder(left, FullTurn);
}

/**
 * How fast to go in the next step to get `left` farther, at `speed` at most, and lose that at `pull` by then.
 */
float paceTo(float left, float speed, float pull, float step) {
	float half = 0.5f * pull * step;
	return std::copysign(std::min({ speed, std::abs(left) / step, std::sqrt(half * half + 2.0f * pull * std::abs(left)) - half }), left);
}

float changedBy(float pace, float wanted, float pull, float step) {
	return std::clamp(wanted, pace - pull * step, pace + pull * step);
}

/**
 * The milliseconds it takes to get `way` farther, from a stand to a stand, at `speed` at most.
 */
cell journey(float way, float speed, float pull) {
	float ramps = speed * speed / pull;
	return way > ramps ? milliseconds(way + ramps, speed) : milliseconds(2.0f * std::sqrt(way / pull), 1.0f);
}

/**
 * How fast a hinge at `angle` that turned at `turn` turns in its next step, by its own rules alone. One that
 * gets to a stop comes back from it for the rest of the step, and `rebound` is how fast it goes on after.
 */
float nextTurn(const Joint& joint, float angle, float turn, float& rebound, float step) {
	if (joint.held) {
		float pace = paceTo(leftTo(joint, angle), joint.speed, TurnPull, step);
		return joint.moving ? changedBy(turn, pace, joint.push, step) : pace;
	}
	if (rebound != 0.0f) {
		turn = rebound;
		rebound = 0.0f;
	}
	if (joint.pull > 0.0f) {
		if (std::abs(angle) < LatchAngle && std::abs(turn) < LatchSpeed) {
			return std::clamp(-angle / step, -0.5f * LatchSpeed, 0.5f * LatchSpeed);
		}
		if (angle > 0.0f ? turn > -joint.closing : turn < joint.closing) {
			turn -= joint.pull * std::clamp(angle, -DoorReach, DoorReach) * step;
		}
	}
	float next = angle + turn * step;
	if (joint.locked && angle * next < 0.0f) {
		return -angle / step;
	}
	if (limited(joint) && turn != 0.0f && (next > joint.highest || next < joint.lowest)) {
		float part = std::clamp(((next > joint.highest ? joint.highest : joint.lowest) - angle) / (turn * step), 0.0f, 1.0f);
		rebound = -joint.bounce * turn;
		return turn * part + rebound * (1.0f - part);
	}
	return turn;
}

/**
 * How much the weight of a body turns its hinge, in radians a second squared, as it hangs and once it
 * turned a quarter from there.
 */
void weightOn(const Axle& axle, JPH::Vec3Arg gravity, float& here, float& aside) {
	JPH::Vec3 weight = gravity * (axle.motion.GetGravityFactor() * axle.mass / axle.inertia);
	here = axle.axis.Dot(axle.arm.Cross(weight));
	aside = axle.axis.Dot(axle.axis.Cross(axle.arm).Cross(weight));
}

/**
 * How hard a hinge that a script turns pushes on, now that it turns at `turn`.
 */
float pushOn(const Joint& joint, float turn) {
	if (std::abs(joint.asked) < Rests) {
		return joint.push;
	}
	float share = turn / joint.asked;
	if (share < Stalls) {
		return std::max(0.5f * joint.push, PressPull);
	}
	return share > GetsOn && std::abs(turn) > UnderWay * joint.speed ? std::min(2.0f * joint.push, TurnPull) : joint.push;
}

/**
 * When what turns about a hinge at `spin` is stopped by what it is in after `seconds`, whether by somebody or a
 * vehicle that a script turns it against, who are `firm`, and whether it is in anything that `stands` there.
 */
class Halt final : public JPH::CollideShapeCollector {
public:
	Halt(JPH::RVec3Arg pivot, JPH::Vec3Arg spin, float seconds, bool turned) : reached(seconds), pivot_(pivot), spin_(spin), seconds_(seconds), turned_(turned) {}

	void AddHit(const JPH::CollideShapeResult& hit) override {
		Kind kind = kindOf(recalledData(hit.mBodyID2));
		bool holds = turned_ && (kind == Kind::Player || kind == Kind::Vehicle || kind == Kind::Tail || kind == Kind::Actor);
		if (!holds && hit.mPenetrationDepth <= Graze) {
			return;
		}
		const JPH::BodyInterface& bodies = state().system->GetBodyInterfaceNoLock();
		stands |= bodies.GetMotionType(hit.mBodyID2) == JPH::EMotionType::Static;
		JPH::Vec3 into = hit.mPenetrationAxis.Normalized();
		JPH::Vec3 way = spin_.Cross(hit.mContactPointOn1);
		float pace = into.Dot(way);
		float before = hit.mPenetrationDepth - pace * seconds_;
		float closes = pace - into.Dot(bodies.GetPointVelocity(hit.mBodyID2, pivot_ + hit.mContactPointOn1));
		bool meets = holds ? pace > RubsCosine * way.Length() : pace * seconds_ > Touches;
		if (closes <= 0.0f || !meets || before >= (holds && kind == Kind::Player ? PlayerIn : Graze)) {
			return;
		}
		float seconds = std::max(-before, 0.0f) / closes;
		if (seconds < reached) {
			reached = seconds;
			firm = holds;
		}
	}

	float reached;
	bool firm = false;
	bool stands = false;

private:
	JPH::RVec3 pivot_;
	JPH::Vec3 spin_;
	float seconds_;
	bool turned_;
};

/**
 * Whether anything but `self` is where only what moves may be.
 */
class Others final : public JPH::CollideShapeBodyCollector {
public:
	explicit Others(const JPH::BodyID& self) : self_(self) {}

	void AddHit(const JPH::BodyID& id) override {
		if (id != self_) {
			found = true;
			ForceEarlyOut();
		}
	}

	bool found = false;

private:
	JPH::BodyID self_;
};

/**
 * How many of the `seconds` a hinge that turns at `turn` may go on for, until something is in the way of its object.
 * Where what stands still was not before, only what moves is looked for again.
 */
float turnsFor(const Body& body, Joint& joint, const Axle& axle, float turn, float seconds, bool& firm) {
	const State& s = state();
	firm = false;
	float goes = std::abs(turn) * seconds * (body.reach + body.lever);
	float angle = angleOf(joint);
	if (joint.clearAt != s.changes || !s.travelling.empty() || !axle.holder.IsStatic() || angle < joint.clearFrom || angle > joint.clearTo) {
		joint.clearFrom = joint.clearTo = angle;
		joint.clearAt = s.changes;
	}
	float last = angle + turn * seconds;
	if (last >= joint.clearFrom && last <= joint.clearTo) {
		JPH::AABox around = axle.body.GetWorldSpaceBounds();
		around.ExpandBy(JPH::Vec3::sReplicate(goes));
		Others others(body.id);
		s.system->GetBroadPhaseQuery().CollideAABox(around, others, onlyMoving(), {});
		if (!others.found) {
			return seconds;
		}
	}
	int looks = int(std::ceil(goes / LookEvery));
	static const JPH::BroadPhaseLayerFilter everything;
	JPH::Quat rotation = turnedAt(joint, angle);
	JPH::Vec3 centre = rotation * (axle.body.GetShape()->GetCenterOfMass() - joint.offset);
	QueryFilter filter(body.world, body.collisions, body.interior, body.id, joint.holderBody);
	for (int look = 1; look <= looks; ++look) {
		float at = seconds * float(look) / float(looks);
		float to = angle + turn * at;
		bool clear = to >= joint.clearFrom && to <= joint.clearTo;
		JPH::Quat turned = JPH::Quat::sRotation(axle.axis, turn * at);
		Halt halt(axle.pivot, axle.axis * turn, at, joint.moving);
		s.system->GetNarrowPhaseQueryNoLock().CollideShape(axle.body.GetShape(), JPH::Vec3::sReplicate(1.0f), JPH::RMat44::sRotationTranslation(turned * rotation, axle.pivot + turned * centre), {}, axle.pivot, halt, clear ? onlyMoving() : everything, {}, filter);
		if (halt.reached < at) {
			firm = halt.firm;
			return halt.reached;
		}
		if (!clear) {
			joint.clearFrom = halt.stands ? FLT_MAX : std::min(joint.clearFrom, to);
			joint.clearTo = halt.stands ? -FLT_MAX : std::max(joint.clearTo, to);
		}
	}
	return seconds;
}

/**
 * How fast a hinge that turns at `turn` may do so for a step, so that what is thin and fast gets no farther than
 * where it touches what is in its way. It meets what the solver moves with all of its speed in the step after. On
 * what is firm it hardly pushes, until that is gone.
 */
float easedTo(const Body& body, Joint& joint, const Axle& axle, float turn, float step) {
	float goes = std::abs(turn) * step * (body.reach + body.lever);
	joint.eases = 0.0f;
	if (goes < Graze && !joint.moving) {
		return turn;
	}
	bool firm;
	float share = turnsFor(body, joint, axle, turn, step, firm) / step;
	if (firm) {
		joint.push = std::max(0.5f * joint.push, PressPull);
	} else if (joint.stopped) {
		joint.push = TurnPull;
	}
	joint.stopped = firm;
	if (firm) {
		return share * turn;
	}
	if (share * goes < Touches) {
		return turn;
	}
	joint.eases = turn - share * turn;
	return share * turn;
}

/**
 * Has a hinge follow its rules in the step to come.
 */
void turnHinge(Joint& joint, Axle& axle, float step, JPH::Vec3Arg gravity) {
	JPH::HingeConstraint& hinge = hingeOf(joint);
	if (!axle.holder.IsDynamic()) {
		axle.settle();
	}
	float angle = hinge.GetCurrentAngle();
	float turned = axle.turn();
	float turn = turned + joint.eases;
	joint.held |= joint.locked && std::abs(angle) < LatchAngle;
	joint.push = pushOn(joint, turn);
	float whole = nextTurn(joint, angle, turn, joint.rebound, step);
	float next = easedTo(*findBody(joint.phys), joint, axle, whole, step);
	hinge.SetNumVelocityStepsOverride(0);
	hinge.SetNumPositionStepsOverride(0);
	joint.asked = joint.moving && joint.eases == 0.0f ? next : 0.0f;
	hinge.SetMotorState(joint.held ? JPH::EMotorState::Velocity : JPH::EMotorState::Off);
	if (joint.held) {
		float here;
		float aside;
		weightOn(axle, gravity, here, aside);
		hinge.SetTargetAngularVelocity(next);
		if (joint.moving) {
			hinge.GetMotorSettings().SetTorqueLimits(-axle.inertia * (joint.push + std::max(here, 0.0f)), axle.inertia * (joint.push + std::max(-here, 0.0f)));
		} else {
			hinge.GetMotorSettings().SetTorqueLimit(FLT_MAX);
		}
	}
	joint.eased = axle.hasten(next - turned);
	if (!axle.holder.IsDynamic()) {
		axle.aim(next, step);
	}
}

/**
 * Winds a rope. What hangs from it gets away from its holder no faster than the rope gets longer, which
 * the constraint, that knows lengths and no speeds, does in jerks.
 */
void wind(Joint& joint, float step, JPH::Vec3Arg gravity) {
	JPH::DistanceConstraint& rope = ropeOf(joint);
	JPH::Body& holder = *rope.GetBody1();
	JPH::Body& body = *rope.GetBody2();
	JPH::RVec3 top = heldAt(holder, joint.hold);
	JPH::RVec3 end = heldAt(body, joint.offset);
	JPH::Vec3 way = JPH::Vec3(end - top);
	float distance = way.Length();
	float slack = joint.length - distance;
	float left = joint.target - joint.length;
	joint.pace = changedBy(joint.pace, paceTo(left, joint.speed, WindPull, step), WindPull, step);
	float change = std::abs(left - joint.pace * step) < Arrived ? left : joint.pace * step;
	joint.length += change;
	joint.eased = JPH::Vec3::sZero();
	// The constraint would pull once more by how far the end was before the step.
	rope.SetDistance(0.0f, std::max(joint.length, distance));
	if (slack + std::min(change, 0.0f) > Slack || distance < ShortestRope) {
		return;
	}
	way /= distance;
	auto ease = [&way](const JPH::Body& pulled, JPH::RVec3Arg at) {
		JPH::Vec3 turned = JPH::Vec3(at - pulled.GetCenterOfMassPosition()).Cross(way);
		return pulled.IsDynamic() ? pulled.GetMotionProperties()->GetInverseMass() + turned.Dot(pulled.GetInverseInertia().Multiply3x3(turned)) : 0.0f;
	};
	JPH::Vec3 falls = gravity * (body.GetMotionProperties()->GetGravityFactor() * step);
	float leaves = way.Dot(body.GetPointVelocity(end) - holder.GetPointVelocity(top) + falls);
	float most = (change + (slack < 0.0f ? Recovery * slack : slack)) / step;
	if (leaves <= most) {
		return;
	}
	joint.eased = way * ((most - leaves) / (ease(body, end) + ease(holder, top)));
	body.AddImpulse(joint.eased, end);
	if (holder.IsDynamic()) {
		holder.AddImpulse(-joint.eased, top);
	}
}

/**
 * Keeps the most a joint that may break has held since it was last asked, in newtons.
 */
void tally(Joint& joint, float step) {
	if (joint.constraint == nullptr) {
		return;
	}
	float held;
	switch (joint.constraint->GetSubType()) {
	case JPH::EConstraintSubType::Hinge:
		held = (hingeOf(joint).GetTotalLambdaPosition() + joint.eased).Length();
		break;
	case JPH::EConstraintSubType::Distance:
		held = std::abs(ropeOf(joint).GetTotalLambdaPosition()) + joint.eased.Length();
		break;
	default:
		held = static_cast<const JPH::PointConstraint&>(*joint.constraint).GetTotalLambdaPosition().Length();
		break;
	}
	joint.load += (held / step - joint.load) * std::min(step / GiveTime, 1.0f);
	joint.strain = std::max(joint.strain, joint.load);
	joint.eased = JPH::Vec3::sZero();
}

class Joints final : public JPH::PhysicsStepListener {
public:
	void OnStep(const JPH::PhysicsStepListenerContext& context) override {
		State& s = state();
		const JPH::PhysicsSystem& system = *context.mPhysicsSystem;
		finish(context.mDeltaTime);
		stepped_ = true;
		for (int index : s.tendedJoints) {
			Joint& joint = s.joints[size_t(index)];
			if (joint.kind == JointKind::Rope && joint.moving && joint.constraint != nullptr) {
				wind(joint, context.mDeltaTime, system.GetGravity());
			}
		}
		if (s.hinges == 0) {
			return;
		}
		const JPH::BodyID* active = system.GetActiveBodiesUnsafe(JPH::EBodyType::RigidBody);
		for (const JPH::BodyID* id = active; id != active + system.GetNumActiveBodies(JPH::EBodyType::RigidBody); ++id) {
			Joint* joint = hingeUnder(*id);
			if (joint == nullptr || joint->constraint == nullptr) {
				continue;
			}
			Axle axle(hingeOf(*joint));
			turnHinge(*joint, axle, context.mDeltaTime, system.GetGravity());
			if (!axle.holder.IsDynamic()) {
				turning_.push_back({ joint, axle.arm });
			}
		}
	}

	/**
	 * What a step leaves to do, before the next one of the same update too.
	 */
	void finish(float step) {
		State& s = state();
		for (const Turning& turning : turning_) {
			turning.joint->eased += Axle(hingeOf(*turning.joint)).follow(turning.arm);
		}
		turning_.clear();
		if (!stepped_) {
			return;
		}
		stepped_ = false;
		for (int index : s.brittleJoints) {
			tally(s.joints[size_t(index)], step);
		}
	}

private:
	struct Turning {
		Joint* joint;
		JPH::Vec3 arm;
	};

	std::vector<Turning> turning_;
	bool stepped_ = false;
};

Joints joints;

/**
 * Whether the game swings a door by the same rules, so there is nothing to tell the players.
 */
bool gameSwings(const Joint& joint) {
	const Model* model = findModel(findBody(joint.phys)->modelid);
	return joint.door && !joint.locked && joint.holder == Hit::Map && joint.axis.GetZ() > Upright
		&& joint.highest == glm::radians(DoorOpening) && joint.lowest == -joint.highest && joint.bounce == DoorBounce
		&& joint.pull == DoorPull && joint.closing == DoorSpeed && model != nullptr && model->dynamics.specialResponse == ResponseSwingDoor;
}

/**
 * Decides again who swings a door after its rules changed. The game takes over once it rests closed.
 */
void review(Joint& joint) {
	bool swings = gameSwings(joint);
	if (swings == joint.swings) {
		return;
	}
	if (joint.swings && !joint.driven) {
		resumeSync(*findBody(joint.phys));
	}
	joint.swings = swings;
	joint.driven = swings;
	regrip(*findBody(joint.phys));
}

/**
 * Works out again what a body turns about, how far what players see of it reaches from its middle, the ropes
 * it hangs from too, and what carries it.
 */
void reviewGrip(int index) {
	const State& s = state();
	Body& body = *findBody(index);
	JPH::Vec3 middle = s.system->GetBodyInterface().GetShape(body.id)->GetCenterOfMass();
	body.lever = body.reach;
	body.tie = InvalidJoint;
	for (size_t i = 0; i != s.joints.size(); ++i) {
		const Joint& joint = s.joints[i];
		if (!joint.used || joint.kind != JointKind::Rope || joint.phys != index) {
			continue;
		}
		body.lever = std::max(body.lever, (joint.offset - middle).Length());
		if (joint.constraint != nullptr && isPivot(joint) && (joint.holder == Hit::Map || joint.holder == Hit::Object)) {
			body.tie = int(i);
		}
	}
	regrip(body);
}

int createJoint(AMX* owner, Joint&& joint) {
	State& s = state();
	int index;
	if (!s.freeJoints.empty()) {
		index = s.freeJoints.back();
		s.freeJoints.pop_back();
	} else {
		index = int(s.joints.size());
		s.joints.emplace_back();
	}
	Joint& made = s.joints[size_t(index)];
	made = std::move(joint);
	made.used = true;
	made.owner = owner;
	Body& body = *findBody(made.phys);
	if (made.kind == JointKind::Hinge) {
		body.hinge = index;
		s.system->GetBodyInterface().SetMotionQuality(body.id, JPH::EMotionQuality::Discrete);
	} else {
		++body.ropes;
	}
	join(made);
	review(made);
	reviewGrip(made.phys);
	if (made.constraint == nullptr) {
		tend(index);
	}
	return index;
}

/**
 * Has a rope be as long as it is to be from now on.
 */
void layRope(Joint& joint) {
	joint.length = joint.target;
	joint.pace = 0.0f;
	if (joint.constraint != nullptr && joint.constraint->GetSubType() == JPH::EConstraintSubType::Distance) {
		ropeOf(joint).SetDistance(0.0f, joint.length);
	}
}

/**
 * Tells the script of an object that a hinge or a rope took it where it was to be.
 */
void arrive(Joint& joint) {
	State& s = state();
	joint.moving = false;
	if (joint.kind == JointKind::Rope) {
		layRope(joint);
	}
	std::lock_guard<std::mutex> guard(s.eventLock);
	s.arrivals.push_back({ joint.phys, findBody(joint.phys)->id });
}

bool isTended(Joint& joint) {
	if (joint.constraint == nullptr) {
		if (reaches(joint)) {
			join(joint);
			reviewGrip(joint.phys);
		}
		return joint.constraint == nullptr || joint.moving;
	}
	if (joint.moving && std::abs(joint.kind == JointKind::Rope ? joint.target - joint.length : leftTo(joint, angleOf(joint))) < Arrived) {
		arrive(joint);
	}
	if (joint.moving) {
		wake(joint);
	}
	return joint.moving;
}

Body* jointedBody(const cell* params) {
	Body* body = findBody(params[1]);
	return body != nullptr && body->kind == Kind::Object ? body : nullptr;
}

Body* unhingedBody(const cell* params) {
	Body* body = jointedBody(params);
	return body != nullptr && body->hinge == InvalidJoint ? body : nullptr;
}

Joint* hingeJoint(const cell* params) {
	Joint* joint = findJoint(params[1]);
	return joint != nullptr && joint->kind == JointKind::Hinge ? joint : nullptr;
}

Joint* ropeJoint(const cell* params) {
	Joint* joint = findJoint(params[1]);
	return joint != nullptr && joint->kind == JointKind::Rope ? joint : nullptr;
}

/**
 * A joint of the object a script names first, on what it names at `index`, and where that is now.
 */
bool readHolder(const cell* params, int index, Joint& joint, JPH::RMat44& place) {
	joint.phys = params[1];
	joint.holder = Hit(optional(params, index, cell(Hit::Map)));
	joint.holderid = optional(params, index + 1, 0);
	if (joint.holder == Hit::Static) {
		joint.holder = Hit::Object;
	}
	if (joint.holder == Hit::Object) {
		const Body* holder = findBody(joint.holderid);
		if (holder == nullptr || holder->kind == Kind::Zone || joint.holderid == joint.phys) {
			return false;
		}
	}
	return placeOf(joint, place);
}

/**
 * Hangs an object as it is now, which is closed, by the axis through a place of its holder. The hinge takes
 * hold beside the middle of the object, as one that swings held by a corner tilts.
 */
void hang(Joint& joint, JPH::RMat44Arg holder, JPH::Vec3Arg place, JPH::Vec3Arg axis) {
	const JPH::Body& body = bodyOf(joint);
	JPH::Vec3 middle = JPH::Vec3(holder.InversedRotationTranslation() * body.GetCenterOfMassPosition());
	joint.kind = JointKind::Hinge;
	joint.hold = place + axis * axis.Dot(middle - place);
	joint.axis = axis;
	joint.offset = JPH::Vec3(body.GetWorldTransform().InversedRotationTranslation() * (holder * joint.hold));
	joint.closed = (holder.GetQuaternion().Conjugated() * body.GetRotation()).Normalized();
}

bool readLimits(const cell* params, int index, Joint& joint) {
	float lowest = readFloat(params, index);
	float highest = readFloat(params, index + 1);
	if (!(lowest <= 0.0f) || !(highest >= 0.0f)) {
		return false;
	}
	joint.lowest = glm::radians(std::max(lowest, -180.0f));
	joint.highest = glm::radians(std::min(highest, 180.0f));
	return true;
}

cell AMX_NATIVE_CALL A3D_CreateHinge(AMX* amx, const cell* params) {
	Vector3 place = readVector(params, 2);
	JPH::Vec3 axis = toVec(readVector(params, 5));
	Joint joint;
	JPH::RMat44 holder;
	if (unhingedBody(params) == nullptr || !placeable(place) || !finite(axis.Length()) || axis.IsNearZero() || !readLimits(params, 8, joint) || !readHolder(params, 10, joint, holder)) {
		return InvalidJoint;
	}
	hang(joint, holder, toVec(place), axis.Normalized());
	return createJoint(amx, std::move(joint));
}

cell AMX_NATIVE_CALL A3D_CreateDoor(AMX* amx, const cell* params) {
	Body* body = unhingedBody(params);
	float opening = readFloat(params, 2);
	Joint joint;
	JPH::RMat44 holder;
	if (body == nullptr || !(opening >= 0.0f) || !readHolder(params, 3, joint, holder)) {
		return InvalidJoint;
	}
	JPH::RMat44 frame = holder.InversedRotationTranslation() * bodyOf(body->id).GetWorldTransform();
	hang(joint, holder, JPH::Vec3(frame.GetTranslation()), frame.GetAxisZ().Normalized());
	joint.highest = glm::radians(std::min(opening, 180.0f));
	joint.lowest = -joint.highest;
	joint.bounce = DoorBounce;
	joint.pull = DoorPull;
	joint.closing = DoorSpeed;
	joint.door = true;
	hangDoor(*body, joint.unhung);
	return createJoint(amx, std::move(joint));
}

cell AMX_NATIVE_CALL A3D_CreateRope(AMX* amx, const cell* params) {
	Body* body = jointedBody(params);
	Vector3 place = readVector(params, 2);
	float length = readFloat(params, 5);
	Vector3 offset = readVector(params, 6);
	Joint joint;
	JPH::RMat44 holder;
	if (body == nullptr || !placeable(place) || !placeable(offset) || !finite(length) || !readHolder(params, 9, joint, holder)) {
		return InvalidJoint;
	}
	joint.kind = JointKind::Rope;
	joint.hold = toVec(place);
	joint.offset = toVec(offset);
	float distance = float((heldAt(bodyOf(body->id), joint.offset) - holder * joint.hold).Length());
	joint.target = length > 0.0f ? std::max(length, ShortestRope) : distance;
	joint.length = std::max(joint.target, distance);
	return createJoint(amx, std::move(joint));
}

cell AMX_NATIVE_CALL A3D_DestroyJoint(AMX* amx, const cell* params) {
	return destroyJoint(params[1]);
}

cell AMX_NATIVE_CALL A3D_IsValidJoint(AMX* amx, const cell* params) {
	return findJoint(params[1]) != nullptr;
}

cell AMX_NATIVE_CALL A3D_GetHinge(AMX* amx, const cell* params) {
	const Body* body = findBody(params[1]);
	return body == nullptr ? InvalidJoint : body->hinge;
}

cell AMX_NATIVE_CALL A3D_SetJointStrength(AMX* amx, const cell* params) {
	Joint* joint = findJoint(params[1]);
	float strength = readFloat(params, 2);
	if (joint == nullptr || strength < 0.0f || !finite(strength)) {
		return false;
	}
	std::vector<int>& brittle = state().brittleJoints;
	brittle.erase(std::remove(brittle.begin(), brittle.end(), params[1]), brittle.end());
	joint->strength = strength;
	joint->load = 0.0f;
	joint->strain = 0.0f;
	joint->eased = JPH::Vec3::sZero();
	if (strength > 0.0f) {
		brittle.push_back(params[1]);
	}
	return true;
}

cell AMX_NATIVE_CALL A3D_GetHingeAngle(AMX* amx, const cell* params) {
	const Joint* joint = hingeJoint(params);
	float angle = joint == nullptr ? 0.0f : glm::degrees(angleOf(*joint));
	return amx_ftoc(angle);
}

cell AMX_NATIVE_CALL A3D_TurnHinge(AMX* amx, const cell* params) {
	Joint* joint = hingeJoint(params);
	float angle = glm::radians(readFloat(params, 2));
	float speed = glm::radians(readFloat(params, 3));
	if (joint == nullptr || !finite(angle) || !positive(speed)) {
		return 0;
	}
	joint->target = limited(*joint) ? std::clamp(angle, joint->lowest, joint->highest) : std::remainder(angle, FullTurn);
	joint->speed = speed;
	joint->push = TurnPull;
	joint->asked = 0.0f;
	joint->stopped = false;
	joint->rebound = 0.0f;
	joint->locked = true;
	joint->held = true;
	joint->moving = true;
	review(*joint);
	wake(*joint);
	tend(params[1]);
	return journey(std::abs(leftTo(*joint, angleOf(*joint))), speed, TurnPull);
}

cell AMX_NATIVE_CALL A3D_LockHinge(AMX* amx, const cell* params) {
	Joint* joint = hingeJoint(params);
	if (joint == nullptr) {
		return false;
	}
	float angle = angleOf(*joint);
	joint->locked = params[2] != 0;
	joint->held = joint->locked && joint->pull <= 0.0f;
	joint->moving = false;
	joint->target = joint->held ? angle : 0.0f;
	joint->speed = DoorSpeed;
	joint->rebound = 0.0f;
	review(*joint);
	wake(*joint);
	return true;
}

cell AMX_NATIVE_CALL A3D_IsHingeLocked(AMX* amx, const cell* params) {
	const Joint* joint = hingeJoint(params);
	return joint != nullptr && joint->locked;
}

cell AMX_NATIVE_CALL A3D_SetHingeLimits(AMX* amx, const cell* params) {
	Joint* joint = hingeJoint(params);
	float bounce = readFloat(params, 4);
	if (joint == nullptr || !(bounce >= 0.0f) || !(bounce <= 1.0f) || !readLimits(params, 2, *joint)) {
		return false;
	}
	joint->bounce = bounce;
	joint->target = std::clamp(joint->target, joint->lowest, joint->highest);
	if (joint->constraint != nullptr) {
		hingeOf(*joint).SetLimits(joint->lowest, joint->highest);
	}
	review(*joint);
	wake(*joint);
	return true;
}

cell AMX_NATIVE_CALL A3D_SetHingePull(AMX* amx, const cell* params) {
	Joint* joint = hingeJoint(params);
	float strength = glm::radians(readFloat(params, 2));
	float speed = glm::radians(readFloat(params, 3));
	if (joint == nullptr || !(strength >= 0.0f) || !finite(strength) || !(speed >= 0.0f) || !finite(speed)) {
		return false;
	}
	joint->pull = strength / DoorReach;
	joint->closing = speed;
	review(*joint);
	wake(*joint);
	return true;
}

cell AMX_NATIVE_CALL A3D_SetRopeLength(AMX* amx, const cell* params) {
	Joint* joint = ropeJoint(params);
	float length = readFloat(params, 2);
	float speed = readFloat(params, 3);
	if (joint == nullptr || !positive(length) || !(speed >= 0.0f) || !finite(speed)) {
		return 0;
	}
	bool pivot = isPivot(*joint);
	joint->target = std::max(length, ShortestRope);
	joint->speed = speed;
	joint->moving = speed > 0.0f && !isPivot(*joint);
	if (!joint->moving) {
		layRope(*joint);
	}
	if (joint->constraint != nullptr && pivot && !isPivot(*joint)) {
		part(*joint);
		join(*joint);
		reviewGrip(joint->phys);
	}
	wake(*joint);
	if (!joint->moving) {
		return 0;
	}
	tend(params[1]);
	return journey(std::abs(joint->target - joint->length), speed, WindPull);
}

cell AMX_NATIVE_CALL A3D_GetRopeLength(AMX* amx, const cell* params) {
	const Joint* joint = ropeJoint(params);
	float length = joint == nullptr ? 0.0f : joint->length;
	return amx_ftoc(length);
}

const AMX_NATIVE_INFO natives[] = {
	{ "A3D_CreateHinge", A3D_CreateHinge },
	{ "A3D_CreateDoor", A3D_CreateDoor },
	{ "A3D_CreateRope", A3D_CreateRope },
	{ "A3D_DestroyJoint", A3D_DestroyJoint },
	{ "A3D_IsValidJoint", A3D_IsValidJoint },
	{ "A3D_GetHinge", A3D_GetHinge },
	{ "A3D_SetJointStrength", A3D_SetJointStrength },
	{ "A3D_GetHingeAngle", A3D_GetHingeAngle },
	{ "A3D_TurnHinge", A3D_TurnHinge },
	{ "A3D_LockHinge", A3D_LockHinge },
	{ "A3D_IsHingeLocked", A3D_IsHingeLocked },
	{ "A3D_SetHingeLimits", A3D_SetHingeLimits },
	{ "A3D_SetHingePull", A3D_SetHingePull },
	{ "A3D_SetRopeLength", A3D_SetRopeLength },
	{ "A3D_GetRopeLength", A3D_GetRopeLength },
};

}

Joint* findJoint(int index) {
	State& s = state();
	return index >= 0 && index < int(s.joints.size()) && s.joints[size_t(index)].used ? &s.joints[size_t(index)] : nullptr;
}

Joint* hingeUnder(const JPH::BodyID& id) {
	uint64_t data = recalledData(id);
	const Body* body = kindOf(data) == Kind::Object ? findBody(indexOf(data)) : nullptr;
	return body == nullptr ? nullptr : findJoint(body->hinge);
}

bool destroyJoint(int index) {
	State& s = state();
	Joint* joint = findJoint(index);
	if (joint == nullptr) {
		return false;
	}
	Body& body = *findBody(joint->phys);
	if (joint->swings && !joint->driven) {
		resumeSync(body);
	}
	part(*joint);
	if (joint->kind == JointKind::Hinge) {
		body.hinge = InvalidJoint;
		s.system->GetBodyInterface().SetMotionQuality(body.id, JPH::EMotionQuality::LinearCast);
	} else {
		--body.ropes;
	}
	if (joint->door) {
		takeDoorOff(body, joint->unhung);
	}
	for (std::vector<int>* listed : { &s.tendedJoints, &s.brittleJoints }) {
		listed->erase(std::remove(listed->begin(), listed->end(), index), listed->end());
	}
	int phys = joint->phys;
	*joint = Joint();
	s.freeJoints.push_back(index);
	reviewGrip(phys);
	return true;
}

void destroyJointsOf(Hit holder, int holderid) {
	State& s = state();
	if (s.freeJoints.size() == s.joints.size()) {
		return;
	}
	for (int index = 0; index != int(s.joints.size()); ++index) {
		const Joint& joint = s.joints[size_t(index)];
		if (joint.used && ((joint.holder == holder && joint.holderid == holderid) || (holder == Hit::Object && joint.phys == holderid))) {
			destroyJoint(index);
		}
	}
}

bool holds(const JPH::BodyID& id) {
	const State& s = state();
	return !s.holders.empty() && s.holders.count(id.GetIndex()) != 0;
}

bool hinged(uint32_t first, uint32_t second) {
	const State& s = state();
	return !s.hingedPairs.empty() && s.hingedPairs.count(pairOf(first, second)) != 0;
}

void loosenJoints(const JPH::BodyID& id) {
	State& s = state();
	for (int index = 0; index != int(s.joints.size()); ++index) {
		Joint& joint = s.joints[size_t(index)];
		if (joint.constraint != nullptr && (joint.holderBody == id || findBody(joint.phys)->id == id)) {
			part(joint);
			tend(index);
			reviewGrip(joint.phys);
		}
	}
}

void carryHeld(const JPH::BodyID& holder, JPH::RMat44Arg before) {
	if (!holds(holder)) {
		return;
	}
	JPH::BodyInterface& bodies = state().system->GetBodyInterface();
	JPH::RMat44 way = bodyOf(holder).GetWorldTransform() * before.InversedRotationTranslation();
	std::vector<JPH::BodyID> carried = { holder };
	for (size_t at = 0; at != carried.size(); ++at) {
		for (const Joint& joint : state().joints) {
			if (joint.constraint == nullptr || joint.holderBody != carried[at]) {
				continue;
			}
			Body& body = *findBody(joint.phys);
			if (std::find(carried.begin(), carried.end(), body.id) != carried.end()) {
				continue;
			}
			carried.push_back(body.id);
			JPH::RMat44 place = way * bodyOf(body.id).GetWorldTransform();
			bodies.SetLinearAndAngularVelocity(body.id, JPH::Vec3::sZero(), JPH::Vec3::sZero());
			bodies.SetPositionAndRotation(body.id, place.GetTranslation(), place.GetQuaternion().Normalized(), JPH::EActivation::Activate);
			syncTeleport(body);
		}
	}
}

void rehang(const Body& body) {
	Joint* joint = findJoint(body.hinge);
	JPH::RMat44 holder;
	if (joint == nullptr || !placeOf(*joint, holder)) {
		return;
	}
	const JPH::Body& hung = bodyOf(body.id);
	JPH::Vec3 axis = joint->closed.Conjugated() * joint->axis;
	JPH::Quat closed = (holder.GetQuaternion().Conjugated() * hung.GetRotation()).Normalized();
	joint->hold = JPH::Vec3(holder.InversedRotationTranslation() * heldAt(hung, joint->offset));
	joint->axis = closed * axis;
	joint->closed = closed;
	joint->rebound = 0.0f;
	joint->target = 0.0f;
	if (joint->constraint != nullptr) {
		part(*joint);
		join(*joint);
	}
}

void bearOnHinge(const JPH::BodyID& id, const JPH::ContactManifold& manifold) {
	State& s = state();
	Joint* joint = hingeUnder(id);
	if (joint == nullptr || joint->constraint == nullptr) {
		return;
	}
	const JPH::HingeConstraint& hinge = hingeOf(*joint);
	JPH::Vec3 axis = hinge.GetBody2()->GetRotation() * hinge.GetLocalSpaceHingeAxis2();
	JPH::RVec3 pivot = hinge.GetBody2()->GetCenterOfMassTransform() * hinge.GetLocalSpacePoint2();
	bool rubs = true;
	for (JPH::uint i = 0; i != manifold.mRelativeContactPointsOn1.size(); ++i) {
		JPH::Vec3 way = axis.Cross(JPH::Vec3(manifold.GetWorldSpaceContactPointOn1(i) - pivot));
		rubs = rubs && std::abs(manifold.mWorldSpaceNormal.Dot(way)) <= RubsCosine * way.Length();
	}
	if (rubs) {
		return;
	}
	std::lock_guard<std::mutex> guard(s.eventLock);
	joint->constraint->SetNumVelocityStepsOverride(VelocitySteps);
	joint->constraint->SetNumPositionStepsOverride(PositionSteps);
}

void weighBody(Body& object, float mass) {
	JPH::Body& body = bodyOf(object.id);
	JPH::MotionProperties& motion = *body.GetMotionProperties();
	JPH::MassProperties properties = body.GetShape()->GetMassProperties();
	properties.ScaleToMass(mass);
	motion.SetMassProperties(motion.GetAllowedDOFs(), properties);
	object.mass = mass;
	const Joint* hinge = findJoint(object.hinge);
	if (hinge == nullptr || hinge->constraint == nullptr) {
		return;
	}
	JPH::Vec3 axis = hinge->closed.Conjugated() * hinge->axis;
	float about = 1.0f / axis.Dot(properties.mInertia.Multiply3x3(axis));
	float across = std::min(about, motion.GetInverseInertiaDiagonal().ReduceMin());
	motion.SetInverseInertia(JPH::Vec3(about, across, across), JPH::Quat::sFromTo(JPH::Vec3::sAxisX(), axis));
}

bool turnOnHinge(const Body& body, JPH::Vec3Arg spin) {
	Joint* joint = findJoint(body.hinge);
	if (joint == nullptr || joint->constraint == nullptr) {
		return false;
	}
	Axle axle(hingeOf(*joint));
	axle.turnAt(axle.axis.Dot(spin - axle.holder.GetAngularVelocity()));
	joint->rebound = 0.0f;
	return true;
}

bool moveOnHinge(const Body& body, JPH::Vec3Arg velocity) {
	Joint* joint = findJoint(body.hinge);
	if (joint == nullptr || joint->constraint == nullptr) {
		return false;
	}
	Axle axle(hingeOf(*joint));
	JPH::Vec3 way = axle.axis.Cross(axle.arm);
	if (!way.IsNearZero()) {
		axle.turnAt(way.Dot(velocity - axle.holder.GetPointVelocity(axle.body.GetCenterOfMassPosition())) / way.LengthSq());
		joint->rebound = 0.0f;
	}
	return true;
}

void updateJoints() {
	State& s = state();
	auto done = std::remove_if(s.tendedJoints.begin(), s.tendedJoints.end(), [&s](int index) { return !isTended(s.joints[size_t(index)]); });
	s.tendedJoints.erase(done, s.tendedJoints.end());
}

void breakJoints() {
	State& s = state();
	joints.finish(1.0f / s.settings.rate);
	std::vector<int> broken;
	for (int index : s.brittleJoints) {
		Joint& joint = s.joints[size_t(index)];
		if (joint.strain > joint.strength) {
			broken.push_back(index);
		}
		joint.strain = 0.0f;
	}
	for (int index : broken) {
		s.breaks.push_back({ index, s.joints[size_t(index)].phys, s.joints[size_t(index)].owner });
		destroyJoint(index);
	}
}

void listenJoints() {
	state().system->AddStepListener(&joints);
}

bool swingsByItself(const Body& body) {
	const Joint* joint = findJoint(body.hinge);
	return joint != nullptr && joint->swings && !joint->driven;
}

void driveDoor(Body& body) {
	if (swingsByItself(body)) {
		findJoint(body.hinge)->driven = true;
		resumeSync(body);
	}
}

void shootDoor(const Body& body, const Bullet& bullet) {
	const Joint* joint = findJoint(body.hinge);
	if (joint == nullptr || !joint->swings || !placeable(bullet.origin) || !placeable(bullet.offset)) {
		return;
	}
	JPH::Body& door = bodyOf(body.id);
	JPH::RVec3 from = toJoltPoint(bullet.origin);
	JPH::RRayCast flight(from, 2.0f * JPH::Vec3(heldAt(door, toVec(bullet.offset)) - from));
	JPH::TransformedShape shape = door.GetTransformedShape();
	JPH::RayCastResult hit;
	if (!shape.CastRay(flight, hit)) {
		return;
	}
	JPH::RVec3 point = flight.GetPointOnRay(hit.mFraction);
	JPH::Vec3 face = shape.GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, point);
	door.AddImpulse(face * -(DoorShot * (1.0f + PelletShare * float(bullet.pellets - 1))), point);
	state().system->GetBodyInterface().ActivateBody(body.id);
}

void settleDoor(const Body& body) {
	Joint* joint = findJoint(body.hinge);
	if (joint != nullptr && std::abs(angleOf(*joint)) < LatchAngle) {
		joint->driven = false;
	}
}

bool againstStop(const Body& body, JPH::RVec3Arg point, JPH::Vec3Arg way) {
	const Joint* joint = findJoint(body.hinge);
	if (joint == nullptr || joint->constraint == nullptr) {
		return false;
	}
	if (joint->held && !joint->moving) {
		return true;
	}
	Axle axle(hingeOf(*joint));
	float angle = angleOf(*joint);
	return limited(*joint) && (axle.axis.Dot(JPH::Vec3(point - axle.pivot).Cross(way)) > 0.0f ? angle > joint->highest - LatchAngle : angle < joint->lowest + LatchAngle);
}

const Joint* pivotOf(const Body& body) {
	const Joint* joint = findJoint(body.hinge != InvalidJoint ? body.hinge : body.tie);
	return joint != nullptr && joint->constraint != nullptr ? joint : nullptr;
}

JPH::Vec3 pivotVelocity(const Joint& joint) {
	const JPH::Body& holder = *joint.constraint->GetBody1();
	return holder.IsStatic() ? JPH::Vec3::sZero() : holder.GetPointVelocity(heldAt(holder, joint.hold));
}

void placeOnPivot(const Body& body, Vector3& position, JPH::Quat& rotation) {
	const Joint* joint = pivotOf(body);
	if (joint == nullptr) {
		return;
	}
	JPH::RVec3 pivot = heldAt(*joint->constraint->GetBody1(), joint->hold);
	if (joint->kind == JointKind::Hinge) {
		rotation = turnedAt(*joint, angleOf(*joint));
	} else {
		JPH::Vec3 middle = joint->constraint->GetBody2()->GetShape()->GetCenterOfMass();
		JPH::Vec3 arm = rotation * (middle - joint->offset);
		if (arm.Length() > body.reach) {
			rotation = (JPH::Quat::sFromTo(arm, JPH::Vec3(toJoltPoint(position) + rotation * middle - pivot)) * rotation).Normalized();
		}
	}
	position = toPoint(pivot - rotation * joint->offset);
}

JPH::Vec3 spinOnPivot(const Body& body, JPH::Vec3Arg arm, JPH::Vec3Arg velocity, JPH::Vec3Arg spin) {
	float square = arm.LengthSq();
	return square > body.reach * body.reach ? (arm.Cross(velocity) + arm * arm.Dot(spin)) / square : JPH::Vec3(spin);
}

float holderStops(int index) {
	const State& s = state();
	float soonest = FLT_MAX;
	if (s.travelling.empty()) {
		return soonest;
	}
	for (const Joint& joint : s.joints) {
		if (!joint.used || joint.phys != index || joint.holder != Hit::Object || joint.constraint == nullptr) {
			continue;
		}
		if (std::find(s.travelling.begin(), s.travelling.end(), joint.holderid) != s.travelling.end()) {
			const Body& holder = s.bodies[size_t(joint.holderid)];
			soonest = std::min(soonest, (holder.travelLength - holder.travelled) / holder.travelSpeed);
		}
	}
	return soonest;
}

bool foreseeHinge(const Body& body, float sag, float& seconds, JPH::Vec3& spin, bool& stops) {
	Joint* joint = findJoint(body.hinge);
	if (joint == nullptr || joint->constraint == nullptr) {
		return false;
	}
	Axle axle(hingeOf(*joint));
	if (!axle.holder.GetLinearVelocity().IsNearZero() || !axle.holder.GetAngularVelocity().IsNearZero()) {
		return false;
	}
	float here;
	float aside;
	weightOn(axle, state().system->GetGravity(), here, aside);
	float step = 1.0f / state().settings.rate;
	float middle = axle.mass * axle.axis.Cross(axle.arm).LengthSq() / axle.inertia;
	float air = 1.0f - step * (middle * axle.motion.GetLinearDamping() + (1.0f - middle) * axle.motion.GetAngularDamping());
	float angle = angleOf(*joint);
	JPH::Vec3 origin = turnedAt(*joint, angle) * -joint->offset;
	float wide = axle.axis.Cross(origin).Length();
	float loose = sag / (body.reach + wide);
	float widest = std::sqrt(8.0f * sag / std::max(wide, sag));
	float turn = axle.turn() + joint->eases;
	if (joint->moving && joint->push < TurnPull) {
		// What stands in its way goes on doing so.
		stops = std::abs(turn) < Rests;
		spin = axle.axis * (turn * joint->asked > 0.0f ? turn : 0.0f);
		return true;
	}
	float rebound = joint->rebound;
	float turned = 0.0f;
	float reached = 0.0f;
	float time = 0.0f;
	float slowest = -FLT_MAX;
	float fastest = FLT_MAX;
	// The longest straight move that strays from the swing by no more than `loose` on its way.
	for (int steps = 1; steps == 1 || float(steps) * step <= seconds; ++steps) {
		turn = nextTurn(*joint, std::remainder(angle + turned, FullTurn), turn, rebound, step);
		if (!joint->held) {
			turn = (turn + (here * std::cos(turned) + aside * std::sin(turned)) * step) * air;
		}
		turned += turn * step;
		float at = float(steps) * step;
		if (steps != 1 && (turned / at < slowest || turned / at > fastest || std::abs(turned) > widest)) {
			break;
		}
		reached = turned;
		time = at;
		slowest = std::max(slowest, (turned - loose) / at);
		fastest = std::min(fastest, (turned + loose) / at);
		stops = rebound != 0.0f || std::abs(turn) < Rests || (joint->locked && !joint->held && std::abs(angle + turned) < LatchAngle);
		if (stops) {
			break;
		}
	}
	spin = axle.axis * (reached / time);
	bool firm;
	seconds = turnsFor(body, *joint, axle, reached / time, time, firm);
	stops |= seconds < time;
	return true;
}

void registerJointNatives(AMX* amx) {
	amxapi::registerNatives(amx, natives, int(sizeof natives / sizeof natives[0]));
}

}
