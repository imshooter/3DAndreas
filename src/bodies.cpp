#include "physics.hpp"

#include <Jolt/Physics/Body/BodyActivationListener.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseQuery.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/PhysicsStepListener.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <limits>
#include <utility>

namespace physics {

namespace {

constexpr float PlayerHalfHeight = 0.55f;
constexpr float PlayerRadius = 0.35f;
constexpr int MaxStepsPerTick = 4;
constexpr float MinimumReach = 0.1f;
constexpr float MinimumTravel = 0.001f;

/**
 * The mass of a ped in the game.
 */
constexpr float PlayerMass = 70.0f;

/**
 * A ped who goes at an object by less than `LeaningSpeed` metres a second, or by `StandingSpeed` slower than it
 * comes, does not push it. The game has them stay where they are, so there it stops. Two of those with one between
 * them would crush it, so who leans on it gives in.
 */
constexpr float StandingSpeed = 0.5f;
constexpr float LeaningSpeed = 0.05f;

/**
 * The body of a player stands where the player is, to `PlayerSlack` metres, and goes as fast, so it pushes
 * no harder. One who stands still has it sleep, so a pile they are in may rest. What hangs on it goes along
 * when it is put more than `PlayerLeap` metres away.
 */
constexpr float PlayerSlack = 0.01f;
constexpr float PlayerLeap = 1.0f;

/**
 * How fast the peds of the game walk, jog and sprint, in metres a second, and the keys that say which.
 */
constexpr float WalkPace = 1.5f;
constexpr float JogPace = 5.4f;
constexpr float SprintPace = 9.0f;
constexpr int KeySprint = 8;
constexpr int KeyAim = 128;
constexpr int KeyWalk = 1024;

/**
 * A player who gets on at less than `HeldUp` of their pace is held up by an object within `LeanReach`
 * metres. Their body follows it for as far as they would go in `LeanLead` seconds.
 */
constexpr float HeldUp = 0.6f;
constexpr float LeanReach = 0.1f;
constexpr float LeanLead = 0.25f;

/**
 * The spin of an object takes its furthest point to `FastestEdge` metres a second at most, so a small
 * ball rolls as fast as it moves.
 */
constexpr float FastestEdge = 50.0f;

/**
 * A body rests once it stayed within `RestWay` metres for `RestAfter` seconds, without getting faster than
 * `RestPace`. Jolt keeps a pile awake as long as anything in it moves, and in one of hundreds something always
 * creeps and has others slip, so a share of `MayCreep` need not rest yet.
 */
constexpr float RestWay = 0.05f;
constexpr float RestAfter = 0.75f;
constexpr float RestPace = 0.2f;
constexpr float MayCreep = 0.15f;

/**
 * A pile more than `HighPile` bodies high sways until it falls with the usual steps of the solver, so it gets
 * `HighPileSteps`.
 */
constexpr float HighPile = 8.0f;
constexpr JPH::uint HighPileSteps = 20;

/**
 * Slower than `LazySpin` radians a second a body turns as if it were a ball. A step turns the momentum
 * of a faster one by `LargestTumble` radians at most, past which it would throw a thin wheel down.
 */
constexpr float LazySpin = 0.5f;
constexpr float LargestTumble = 0.5f;

/**
 * The body of a vehicle or an actor follows it at up to its pace and `CatchUpSpeed` metres and
 * `CatchUpTurn` radians a second more, and is there once within `There` of it, in metres and in
 * radians.
 */
constexpr float CatchUpSpeed = 2.0f;
constexpr float CatchUpTurn = 0.5f;
constexpr float There = 0.001f;

/**
 * By its places nothing goes faster than `FastestMoved` metres nor turns faster than `FastestTurned`
 * radians a second, so one that does was put there.
 */
constexpr float FastestMoved = 50.0f;
constexpr float FastestTurned = 4.0f * JPH::JPH_PI;

/**
 * What the simulation makes of a player waits for a step, a tick of the server and `ClientFrames` frames of
 * the client, besides their ping: `ClientReaction` seconds, with frames of `QuickFrame`. An object at rest
 * shows what a ped does to it `PedReaction` seconds after, and one that already moves `MovesLate` more.
 */
constexpr float ClientReaction = 0.085f;
constexpr float PedReaction = 0.015f;
constexpr float MovesLate = 0.025f;
constexpr float ClientFrames = 3.0f;

/**
 * A ped of the game turns by up to `QuickestTurn` radians a second, and gains or loses up to `QuickestGain`
 * metres a second in one. Slower than `Strolls` metres a second it has no way to turn from.
 */
constexpr float QuickestTurn = 8.0f;
constexpr float QuickestGain = 15.0f;
constexpr float Strolls = 0.5f;
constexpr float ShortestSync = 0.025f;

/**
 * An object within `MeetReach` metres of a player counts as one they may meet. How fast it goes is made up
 * for by `MeetGain` metres a second in each.
 */
constexpr float MeetReach = 3.0f;
constexpr float MeetGain = 66.0f;

/**
 * The simulation sees a hit in the step after, when a fast body may be deep in what it hit. Where one is within
 * `BlowReach` metres of a player, what goes `BlowShare` of its size in a step is led up to what it meets.
 */
constexpr float BlowReach = 0.35f;
constexpr float BlowShare = 0.15f;

/**
 * No game takes less than `ShortestFrame` or more than `LongestFrame` seconds for a frame.
 */
constexpr float ShortestFrame = 0.003f;
constexpr float LongestFrame = 0.1f;

/**
 * The highest drunk level the game shows nothing of, under which one that only counts frames is raised to it
 * again, and how many seconds the game gets to tell of a level that was set.
 */
constexpr int SoberLevel = 2000;
constexpr int LowLevel = 500;
constexpr double RaiseEvery = 2.0;

/**
 * A vehicle rams what it meets at more than `RamSpeed` metres a second, but for its load.
 */
constexpr float RamSpeed = 1.0f;

/**
 * As deep as what rests on something reaches into it, in metres. Deeper, it is being pressed.
 */
constexpr float PressedDepth = 0.02f;

/**
 * What goes along a face passes what stands no more than `Lip` metres over the lowest of it. It goes along when it
 * comes down on the face at `SlowFall` metres a second at most, or at `GrazingFall` of its pace. By their cosines
 * squared, a hit within `FaceOn` of the way a face looks is on the face and not on its edge, and a face within
 * `UprightFace` of straight up is ground.
 */
constexpr float Lip = 0.04f;
constexpr float SlowFall = 0.7f;
constexpr float GrazingFall = 0.25f;
constexpr float FaceOn = 0.9997f;
constexpr float UprightFace = 0.1f;
constexpr float SlowestBraked = 0.05f;

/**
 * What is hit straight on is within three degrees, whose cosine is `StraightOn`, of where the hit pushes. What is
 * not touched yet is `Apart` metres away at least.
 */
constexpr float StraightOn = 0.9986f;
constexpr float Apart = 0.0005f;

/**
 * The body of a player asleep away from every physics object, the only bodies it meets, moves once it
 * is `CalmShift` metres from its player, as queries need it no nearer. Physics objects are looked for
 * within `LivelyReach` metres of where one is and will be every `LookEvery` seconds, and in the way of vehicles
 * every `LookOutEvery`.
 */
constexpr float CalmShift = 0.05f;
constexpr float LivelyReach = 15.0f;
constexpr double LookEvery = 0.25;
constexpr double LookOutEvery = 0.1;

bool hitOf(uint64_t data, Hit& hit, int& hitid) {
	hitid = indexOf(data);
	switch (kindOf(data)) {
	case Kind::Map:
		hit = Hit::Map;
		return true;
	case Kind::Object:
		hit = Hit::Object;
		return true;
	case Kind::Static:
		hit = Hit::Static;
		return true;
	case Kind::Player:
		hit = Hit::Player;
		return true;
	case Kind::Vehicle:
		hit = Hit::Vehicle;
		return true;
	case Kind::Actor:
		hit = Hit::Actor;
		return true;
	case Kind::Tail:
	case Kind::Zone:
		return false;
	}
	return false;
}

void queueCollision(const JPH::Body& self, const JPH::Body& other, JPH::RVec3Arg point, float speed) {
	if (kindOf(self.GetUserData()) != Kind::Object) {
		return;
	}
	const Body* body = findBody(indexOf(self.GetUserData()));
	if (body == nullptr || speed < body->collisionSpeed) {
		return;
	}
	Collision collision;
	if (!hitOf(other.GetUserData(), collision.hit, collision.hitid)) {
		return;
	}
	collision.phys = indexOf(self.GetUserData());
	collision.id = self.GetID();
	collision.point = Vector3(float(point.GetX()), float(point.GetY()), float(point.GetZ()));
	collision.speed = speed;
	State& s = state();
	std::lock_guard<std::mutex> guard(s.eventLock);
	s.collisions.push_back(collision);
}

void queueCrossing(const JPH::BodyID& first, uint64_t firstData, const JPH::BodyID& second, uint64_t secondData, bool entered) {
	if (kindOf(firstData) != Kind::Zone) {
		if (kindOf(secondData) == Kind::Zone) {
			queueCrossing(second, secondData, first, firstData, entered);
		}
		return;
	}
	if (kindOf(secondData) != Kind::Object) {
		return;
	}
	State& s = state();
	std::lock_guard<std::mutex> guard(s.eventLock);
	s.crossings.push_back({ indexOf(firstData), first, indexOf(secondData), second, entered });
}

/**
 * Whether pushing an object `way` would take its middle through the map or a static object, or its hinge
 * past where it stops. What the simulation does not move, such as a vehicle over it or a gate that closes
 * on it, would press it out of the map.
 */
bool squeezes(const JPH::Body& pusher, const JPH::Body& object, JPH::RVec3Arg point, JPH::Vec3Arg way) {
	Kind kind = kindOf(pusher.GetUserData());
	if (kind == Kind::Object || kind == Kind::Map || kindOf(object.GetUserData()) != Kind::Object) {
		return false;
	}
	const Body* body = findBody(indexOf(object.GetUserData()));
	if (body == nullptr) {
		return false;
	}
	if (againstStop(*body, point, way)) {
		return true;
	}
	QueryFilter filter(body->world, (CollideMap | CollideStatic) & body->collisions, body->interior, pusher.GetID());
	JPH::RRayCast push(object.GetCenterOfMassPosition(), way);
	JPH::RayCastResult hit;
	return state().system->GetNarrowPhaseQueryNoLock().CastRay(push, hit, {}, {}, filter);
}

bool isRound(const JPH::Shape* shape) {
	if (shape->GetSubType() == JPH::EShapeSubType::RotatedTranslated) {
		shape = static_cast<const JPH::RotatedTranslatedShape*>(shape)->GetInnerShape();
	}
	return shape->GetSubType() == JPH::EShapeSubType::Sphere;
}

/**
 * Whether a body only comes to an edge that two faces of the ground share. Jolt has such a hit push the way the
 * next face looks, from a point ahead of the middle, and what rolls would hop there.
 */
bool rollsOn(const JPH::Body& body, const JPH::CollideShapeResult& hit) {
	JPH::Vec3 way = hit.mContactPointOn2 - hit.mContactPointOn1;
	if (isRound(body.GetShape())) {
		way = hit.mContactPointOn1;
		// In a sweep it is from where that began.
		if (std::abs(way.Length() - body.GetShape()->GetInnerRadius()) > Apart) {
			return false;
		}
	} else if (hit.mPenetrationDepth > -Apart) {
		return false;
	}
	return way.Dot(hit.mPenetrationAxis) < StraightOn * way.Length() * hit.mPenetrationAxis.Length();
}

class Contacts final : public JPH::ContactListener {
public:
	JPH::ValidateResult OnContactValidate(const JPH::Body& first, const JPH::Body& second, JPH::RVec3Arg, const JPH::CollideShapeResult& hit) override {
		if (!second.IsStatic()) {
			return JPH::ValidateResult::AcceptAllContactsForThisBodyPair;
		}
		return rollsOn(first, hit) || passesOver(*first.GetShape(), hit, first.GetLinearVelocity()) ? JPH::ValidateResult::RejectContact : JPH::ValidateResult::AcceptContact;
	}

	void OnContactAdded(const JPH::Body& first, const JPH::Body& second, const JPH::ContactManifold& manifold, JPH::ContactSettings& settings) override {
		if (first.IsSensor() || second.IsSensor()) {
			queueCrossing(first.GetID(), first.GetUserData(), second.GetID(), second.GetUserData(), true);
			return;
		}
		JPH::RVec3 point = manifold.GetWorldSpaceContactPointOn1(0);
		JPH::Vec3 apart = first.GetPointVelocity(point) - second.GetPointVelocity(point);
		float speed = apart.Dot(manifold.mWorldSpaceNormal);
		queueCollision(first, second, point, speed);
		queueCollision(second, first, point, speed);
		if (apart.LengthSq() > RamSpeed * RamSpeed) {
			bool grazes = speed <= RamSpeed || std::abs(manifold.mWorldSpaceNormal.GetZ()) >= LevelSide;
			ram(first, second, grazes);
			ram(second, first, grazes);
		}
		press(first, second, manifold, settings);
	}

	void OnContactPersisted(const JPH::Body& first, const JPH::Body& second, const JPH::ContactManifold& manifold, JPH::ContactSettings& settings) override {
		if (hasPlayer(first, second)) {
			settings.mCombinedRestitution = 0.0f;
		}
		press(first, second, manifold, settings);
	}

	void OnContactRemoved(const JPH::SubShapeIDPair& pair) override {
		uint64_t first = recalledData(pair.GetBody1ID());
		uint64_t second = recalledData(pair.GetBody2ID());
		if (kindOf(first) == Kind::Zone || kindOf(second) == Kind::Zone) {
			queueCrossing(pair.GetBody1ID(), first, pair.GetBody2ID(), second, false);
		}
	}

private:
	static void ram(const JPH::Body& runner, const JPH::Body& object, bool grazes) {
		Kind kind = kindOf(runner.GetUserData());
		if ((kind != Kind::Vehicle && kind != Kind::Tail && (grazes || (kind != Kind::Player && kind != Kind::Actor))) || kindOf(object.GetUserData()) != Kind::Object || !object.IsDynamic()) {
			return;
		}
		State& s = state();
		std::lock_guard<std::mutex> guard(s.eventLock);
		s.rams.push_back({ kind, indexOf(runner.GetUserData()), indexOf(object.GetUserData()), grazes || (kind == Kind::Vehicle && isLightFor(indexOf(runner.GetUserData()), object.GetID())) });
	}

	static void touch(const JPH::Body& toucher, const JPH::Body& object) {
		State& s = state();
		Kind kind = kindOf(toucher.GetUserData());
		if ((kind != Kind::Vehicle && kind != Kind::Player) || kindOf(object.GetUserData()) != Kind::Object || !object.IsDynamic()) {
			return;
		}
		int index = indexOf(toucher.GetUserData());
		int playerid = kind == Kind::Player ? index : s.vehicleDrivers[size_t(index)];
		if (playerid < 0) {
			return;
		}
		std::lock_guard<std::mutex> guard(s.eventLock);
		s.touches.push_back({ playerid, indexOf(object.GetUserData()) });
	}

	static bool hasPlayer(const JPH::Body& first, const JPH::Body& second) {
		return kindOf(first.GetUserData()) == Kind::Player || kindOf(second.GetUserData()) == Kind::Player;
	}

	static void press(const JPH::Body& first, const JPH::Body& second, const JPH::ContactManifold& manifold, JPH::ContactSettings& settings) {
		if (settings.mIsSensor) {
			return;
		}
		if (hasPlayer(first, second)) {
			// The place of a player lags behind what lifts them, so their feet would hold it down.
			if (manifold.mWorldSpaceNormal.GetZ() * (kindOf(first.GetUserData()) == Kind::Player ? -1.0f : 1.0f) > LevelSide) {
				settings.mIsSensor = true;
				return;
			}
			weigh(first, second, manifold.mWorldSpaceNormal, manifold.mPenetrationDepth, settings.mInvMassScale1, settings.mInvMassScale2, settings.mInvInertiaScale2, settings.mCombinedRestitution);
			weigh(second, first, -manifold.mWorldSpaceNormal, manifold.mPenetrationDepth, settings.mInvMassScale2, settings.mInvMassScale1, settings.mInvInertiaScale1, settings.mCombinedRestitution);
			// What rolls would jam between a rough leg and the ground.
			if (isRound(first.GetShape()) || isRound(second.GetShape())) {
				settings.mCombinedFriction = 0.0f;
			}
		}
		shrugOff(first, second, settings.mInvMassScale1, settings.mInvInertiaScale1);
		shrugOff(second, first, settings.mInvMassScale2, settings.mInvInertiaScale2);
		if (state().hinges != 0) {
			strike(first, second);
			strike(second, first);
			bearOnHinge(first.GetID(), manifold);
			bearOnHinge(second.GetID(), manifold);
		}
		if (manifold.mPenetrationDepth > PressedDepth) {
			JPH::RVec3 point = manifold.GetWorldSpaceContactPointOn1(0);
			JPH::Vec3 way = manifold.mWorldSpaceNormal * (manifold.mPenetrationDepth + PressedDepth);
			settings.mIsSensor = squeezes(first, second, point, way) || squeezes(second, first, point, -way);
		}
		// Nobody looks on where there is one player.
		if (state().watchers.size() > 1 && host::tellsApart()) {
			touch(first, second);
			touch(second, first);
		}
	}

	/**
	 * Gives a ped and an object the masses of the game, `way` being the one from the ped to the object. A gate goes
	 * as fast as the ped who is in it already: they would get past the middle of what is that thin before it had
	 * their speed, and push it back from there.
	 */
	static void weigh(const JPH::Body& ped, const JPH::Body& object, JPH::Vec3Arg way, float depth, float& pedMass, float& mass, float& inertia, float& bounce) {
		if (kindOf(ped.GetUserData()) != Kind::Player || kindOf(object.GetUserData()) != Kind::Object) {
			return;
		}
		if (!pushes(ped, object, way)) {
			pedMass = 0.0f;
			return;
		}
		const Joint* joint = hingeUnder(object.GetID());
		if (joint != nullptr && joint->door) {
			return;
		}
		if (joint != nullptr && depth > PressedDepth) {
			pedMass = 0.0f;
			bounce = 0.0f;
			return;
		}
		mass = 1.0f / PushedMass;
		inertia = 1.0f / PushedMass;
	}

	/**
	 * Has a vehicle lose nothing to what is light beside it, however many of those it goes through.
	 */
	static void shrugOff(const JPH::Body& vehicle, const JPH::Body& object, float& mass, float& inertia) {
		if (kindOf(vehicle.GetUserData()) != Kind::Vehicle || kindOf(object.GetUserData()) != Kind::Object || !vehicle.IsDynamic() || !object.IsDynamic()) {
			return;
		}
		if (isLightFor(indexOf(vehicle.GetUserData()), object.GetID())) {
			mass = 0.0f;
			inertia = 0.0f;
		}
	}

	/**
	 * Notes a door that a physics object pushes. The game, which swings it by itself, knows of none.
	 */
	static void strike(const JPH::Body& pusher, const JPH::Body& object) {
		Kind kind = kindOf(pusher.GetUserData());
		if ((kind != Kind::Object && kind != Kind::Static) || kindOf(object.GetUserData()) != Kind::Object) {
			return;
		}
		int index = indexOf(object.GetUserData());
		const Body* body = findBody(index);
		if (body == nullptr || !swingsByItself(*body)) {
			return;
		}
		State& s = state();
		std::lock_guard<std::mutex> guard(s.eventLock);
		s.struckDoors.push_back(index);
	}
};

class Activation final : public JPH::BodyActivationListener {
public:
	void OnBodyActivated(const JPH::BodyID& id, JPH::uint64 data) override {
		if (kindOf(data) != Kind::Object) {
			return;
		}
		State& s = state();
		s.bodies[size_t(indexOf(data))].restedFor = 0.0f;
		std::lock_guard<std::mutex> guard(s.eventLock);
		s.wokenOrRested.push_back(id);
	}

	void OnBodyDeactivated(const JPH::BodyID& id, JPH::uint64 data) override {
		if (kindOf(data) != Kind::Object) {
			return;
		}
		State& s = state();
		std::lock_guard<std::mutex> guard(s.eventLock);
		s.stops.push_back({ indexOf(data), id });
		s.wokenOrRested.push_back(id);
	}
};

/**
 * Keeps the momentum of what spins, not its axis: a plank tumbles, and a tyre stays up while it rolls. What is
 * round is at another point of itself each step, so the contacts of the last one are of no use to it.
 */
class Tumbling final : public JPH::PhysicsStepListener {
public:
	void OnStep(const JPH::PhysicsStepListenerContext& context) override {
		JPH::PhysicsSystem& system = *context.mPhysicsSystem;
		const JPH::BodyLockInterface& locks = system.GetBodyLockInterfaceNoLock();
		const bool hinges = state().hinges != 0;
		const JPH::BodyID* active = system.GetActiveBodiesUnsafe(JPH::EBodyType::RigidBody);
		for (const JPH::BodyID* id = active; id != active + system.GetNumActiveBodies(JPH::EBodyType::RigidBody); ++id) {
			JPH::Body* body = locks.TryGetBody(*id);
			float speed = body->GetAngularVelocity().Length();
			if (body->IsDynamic() && isRound(body->GetShape())) {
				system.GetBodyInterfaceNoLock().InvalidateContactCache(*id);
			}
			if (!body->IsDynamic() || speed < LazySpin || (hinges && hingeUnder(*id) != nullptr)) {
				continue;
			}
			const JPH::MotionProperties& motion = *body->GetMotionProperties();
			JPH::Quat frame = body->GetRotation() * motion.GetInertiaRotation();
			JPH::Vec3 inverse = motion.GetInverseInertiaDiagonal();
			JPH::Vec3 spin = frame.InverseRotate(body->GetAngularVelocity());
			JPH::Vec3 momentum = spin / inverse;
			JPH::Vec3 turned = momentum - spin.Cross(momentum) * std::min(context.mDeltaTime, LargestTumble / speed);
			body->SetAngularVelocityClamped(frame * (inverse * turned * (momentum.Length() / turned.Length())));
		}
	}
};

Contacts contacts;
Activation activation;
Tumbling tumbling;

void createPlayerBody(int playerid, Vector3 position, int world, int interior) {
	State& s = state();
	JPH::BodyCreationSettings settings(pedShape(), JPH::RVec3(position.x, position.y, position.z), JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic, playerLayer());
	settings.mUserData = userData(Kind::Player, playerid);
	settings.mRestitution = 1.0f;
	settings.mAllowedDOFs = JPH::EAllowedDOFs::TranslationX | JPH::EAllowedDOFs::TranslationY | JPH::EAllowedDOFs::TranslationZ;
	settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
	settings.mMassPropertiesOverride.mMass = PlayerMass;
	settings.mGravityFactor = 0.0f;
	settings.mLinearDamping = 0.0f;
	settings.mAllowSleeping = false;
	JPH::BodyID id = addBody(settings, world, interior, JPH::EActivation::Activate);
	s.playerBodies[playerid] = id;
	s.playerWorlds[playerid] = world;
	s.playerInteriors[playerid] = interior;
}

/**
 * Reads how a player turns and gains speed from the velocity they sent and the one before.
 */
void readGait(Gait& gait, Vector3 velocity) {
	float time = std::clamp(float(state().now - gait.at), ShortestSync, float(SyncLead));
	Vector3 last = gait.velocity;
	float before = std::hypot(last.x, last.y);
	float speed = std::hypot(velocity.x, velocity.y);
	bool goes = before > Strolls && speed > Strolls;
	float turned = goes ? std::atan2(last.x * velocity.y - last.y * velocity.x, last.x * velocity.x + last.y * velocity.y) : 0.0f;
	gait.velocity = velocity;
	gait.turn = std::clamp(turned / time, -QuickestTurn, QuickestTurn);
	gait.gain = std::clamp((speed - before) / time, -QuickestGain, QuickestGain);
	gait.at = state().now;
}

/**
 * How far a player who goes on turning and gaining speed gets in so many seconds, and their velocity by then.
 */
Vector3 strideOf(const Gait& gait, float seconds, Vector3& velocity) {
	velocity = gait.velocity;
	float speed = std::hypot(velocity.x, velocity.y);
	if (speed < Strolls) {
		return velocity * seconds;
	}
	auto turned = [&gait, speed](float time) {
		float share = std::max(speed + gait.gain * time, 0.0f) / speed;
		float sine = std::sin(gait.turn * time) * share;
		float cosine = std::cos(gait.turn * time) * share;
		return Vector3(gait.velocity.x * cosine - gait.velocity.y * sine, gait.velocity.x * sine + gait.velocity.y * cosine, gait.velocity.z);
	};
	velocity = turned(seconds);
	return turned(0.5f * seconds) * seconds;
}

/**
 * The velocity of the object a player may meet next, without what takes it away from them, or to them where
 * it is what comes.
 */
JPH::Vec3 paceOfMet(const Gait& gait, JPH::RVec3Arg place, Vector3 pace) {
	const JPH::Body* body = state().system->GetBodyLockInterfaceNoLock().TryGetBody(gait.nearest);
	if (body == nullptr || body->GetWorldSpaceBounds().GetSqDistanceTo(JPH::Vec3(place)) > MeetReach * MeetReach) {
		return JPH::Vec3::sZero();
	}
	JPH::Vec3 velocity = body->GetLinearVelocity();
	JPH::Vec3 way(body->GetCenterOfMassPosition() - place);
	velocity.SetZ(0.0f);
	way.SetZ(0.0f);
	way = way.NormalizedOr(JPH::Vec3::sZero());
	float goes = JPH::Vec3(pace.x, pace.y, 0.0f).Dot(way);
	float along = velocity.Dot(way);
	return velocity - way * (along < -std::max(goes, StandingSpeed) ? along : std::max(along - goes, 0.0f));
}

/**
 * The game stops a player at what only the server moves, and then they send no speed. Their body walks on
 * against it at the pace their keys ask for, as their ped does once it gives way.
 */
void leanOn(const host::PlayerView& player, const JPH::BodyID& id, JPH::RVec3Arg now, JPH::RVec3& target, JPH::Vec3& velocity) {
	host::KeysView view;
	if (player.bot || !host::keys(player.id, view) || (view.upDown == 0 && view.leftRight == 0) || !finite(view.facing)) {
		return;
	}
	bool aims = (view.keys & KeyAim) != 0;
	float pace = aims || (view.keys & KeyWalk) != 0 ? WalkPace : (view.keys & KeySprint) != 0 ? SprintPace : JogPace;
	float facing = JPH::DegreesToRadians(view.facing) + (aims ? std::atan2(-float(view.leftRight), -float(view.upDown)) : 0.0f);
	JPH::Vec3 way(-std::sin(facing), std::cos(facing), 0.0f);
	if (velocity.Dot(way) >= HeldUp * pace) {
		return;
	}
	JPH::RVec3 place = toJoltPoint(player.position);
	JPH::RVec3 from = place + way * std::clamp(way.Dot(JPH::Vec3(now - place)), 0.0f, pace * LeanLead);
	JPH::BodyID met;
	QueryFilter objects(player.world, CollideObjects, player.interior, id);
	if (freeWay(pedShape(), JPH::RMat44::sTranslation(from), way * LeanReach, objects, onlyMoving(), &met) >= 1.0f || swingsByItself(*findBody(indexOf(recalledData(met))))) {
		return;
	}
	if (blocked(player.position, toPoint(from + way * LeanReach), player.world, CollideMap | CollideStatic, player.interior)) {
		return;
	}
	target = from;
	velocity = way * pace;
}

/**
 * The game takes one off the drunk level each frame and tells of it once a second, so the frames are known
 * where a script keeps that up to count them, or `3dandreas.count_frames` does. What the server sets itself
 * counts nothing.
 */
void countFrames(const host::PlayerView& player) {
	double now = state().now;
	Frames& frames = state().playerFrames[size_t(player.id)];
	if (state().settings.countFrames && player.drunkLevel <= (player.counts ? LowLevel : 0) && now >= frames.raiseAt) {
		host::setDrunkLevel(player.id, SoberLevel);
		frames.raiseAt = now + RaiseEvery;
	}
	int gone = frames.level - player.drunkLevel;
	if (gone == 0) {
		return;
	}
	frames.level = player.drunkLevel;
	if (gone < 0) {
		frames.raiseAt = now + RaiseEvery;
	}
	if (gone < 0 || player.drunkLevel == 0) {
		frames.at = -1.0;
		return;
	}
	float seconds = float(now - frames.at) / float(gone);
	if (frames.at >= 0.0 && seconds > ShortestFrame && seconds < LongestFrame) {
		frames.seconds = frames.seconds > 0.0f ? (frames.seconds + seconds) * 0.5f : seconds;
	}
	frames.at = now;
}

bool isStruckBySome(const JPH::BodyID& id, float elapsed) {
	const JPH::PhysicsSystem& system = *state().system;
	JPH::AABox around = system.GetBodyLockInterfaceNoLock().TryGetBody(id)->GetWorldSpaceBounds();
	around.ExpandBy(JPH::Vec3::sReplicate(BlowReach));
	JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> found;
	system.GetBroadPhaseQuery().CollideAABox(around, found, onlyMoving(), {});
	return std::any_of(found.mHits.begin(), found.mHits.end(), [&](const JPH::BodyID& other) {
		return system.GetBodyInterfaceNoLock().GetLinearVelocity(other).Length() * elapsed > state().settings.contactDistance;
	});
}

/**
 * Has the simulation look closer at where fast bodies end up in a step.
 */
void lookCloser(bool closer) {
	JPH::PhysicsSystem& system = *state().system;
	JPH::PhysicsSettings settings = system.GetPhysicsSettings();
	float share = closer ? BlowShare : JPH::PhysicsSettings().mLinearCastThreshold;
	if (settings.mLinearCastThreshold != share) {
		settings.mLinearCastThreshold = share;
		system.SetPhysicsSettings(settings);
	}
}

void updatePlayers(float elapsed) {
	State& s = state();
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	bool struck = false;
	s.watchers.clear();
	for (const host::PlayerView& player : host::players()) {
		int playerid = player.id;
		if (playerid >= int(s.playerBodies.size())) {
			s.playerBodies.resize(playerid + 1);
			s.playerWorlds.resize(playerid + 1, -1);
			s.playerInteriors.resize(playerid + 1, -1);
			s.playerSeen.resize(playerid + 1);
			s.playerSeenAt.resize(playerid + 1, 0.0);
			s.playerPace.resize(playerid + 1);
			s.playerPaceEnds.resize(playerid + 1, 0.0);
			s.playerNear.resize(playerid + 1, 1);
			s.playerThere.resize(playerid + 1, 0);
			s.playerFrames.resize(playerid + 1);
			s.playerGaits.resize(playerid + 1);
		}
		bool there = !player.bot && player.state != host::PedState::None;
		if (there) {
			s.watchers.push_back({ playerid, player.position });
			countFrames(player);
		}
		if (there && s.playerThere[playerid] == 0) {
			greetViewer(playerid);
		}
		s.playerThere[playerid] = there;
		JPH::BodyID& id = s.playerBodies[playerid];
		if (player.state != host::PedState::OnFoot || !placeable(player.position)) {
			removePlayer(playerid);
			continue;
		}
		Vector3 position = player.position;
		int world = player.world;
		int interior = player.interior;
		if (!id.IsInvalid() && (s.playerWorlds[playerid] != world || s.playerInteriors[playerid] != interior)) {
			removePlayer(playerid);
		}
		Gait& gait = s.playerGaits[playerid];
		Vector3 sent = !player.bot ? metresPerSecond(player.velocity) : Vector3(0.0f);
		if (position != s.playerSeen[playerid] || sent != gait.velocity) {
			readGait(gait, sent);
		}
		if (position != s.playerSeen[playerid]) {
			double time = std::max(s.now - s.playerSeenAt[playerid], 0.001);
			bool walked = paceBetween(s.playerSeen[playerid], position, time) > 0.0f;
			s.playerPace[playerid] = walked ? (position - s.playerSeen[playerid]) / float(time) : Vector3(0.0f);
			s.playerPaceEnds[playerid] = s.now + std::min(time, SyncLead);
			s.playerSeen[playerid] = position;
			s.playerSeenAt[playerid] = s.now;
		}
		if (id.IsInvalid()) {
			createPlayerBody(playerid, position, world, interior);
			continue;
		}
		double since = s.now - s.playerSeenAt[playerid];
		bool pushes = livelyNear(position, world, interior, s.playerNear[playerid], Vector3(0.0f), &gait.nearest) || holds(id);
		JPH::RVec3 now = bodies.GetPosition(id);
		JPH::RVec3 target;
		Vector3 pace;
		if (player.bot) {
			// open.mp gives the velocity of its NPCs in metres a millisecond, so theirs is by their places.
			pace = s.now <= s.playerPaceEnds[playerid] ? s.playerPace[playerid] : Vector3(0.0f);
			target = carriedPosition(position, pace, since, 0.0f);
		} else {
			float ahead = pushes ? leadOf(playerid) : 0.0f;
			target = toJoltPoint(position + strideOf(gait, float(std::clamp(since, 0.0, SyncLead)) + ahead, pace));
			JPH::Vec3 change = (pushes ? paceOfMet(gait, now, pace) : JPH::Vec3::sZero()) - gait.met;
			gait.met += change * std::min(MeetGain * elapsed / std::max(change.Length(), There), 1.0f);
			target += gait.met * MovesLate;
		}
		bool awake = bodies.IsActive(id);
		if (!pushes) {
			if (awake) {
				bodies.SetLinearVelocity(id, JPH::Vec3::sZero());
				bodies.DeactivateBody(id);
			}
			if ((now - target).LengthSq() > CalmShift * CalmShift) {
				bodies.SetPosition(id, target, JPH::EActivation::DontActivate);
			}
			continue;
		}
		JPH::Vec3 velocity = since < SyncLead ? JPH::Vec3(pace.x, pace.y, pace.z) : JPH::Vec3::sZero();
		leanOn(player, id, now, target, velocity);
		struck = struck || isStruckBySome(id, elapsed);
		float behind = float((target - now).Length());
		if (!awake) {
			if (behind <= PlayerSlack && velocity.Length() <= RestPace) {
				continue;
			}
			bodies.ActivateBody(id);
		}
		if (behind > PlayerSlack) {
			bodies.SetPosition(id, target, JPH::EActivation::Activate);
			if (behind > PlayerLeap) {
				carryHeld(id, JPH::RMat44::sTranslation(now));
			}
		}
		bodies.SetLinearVelocity(id, velocity);
	}
	lookCloser(struck);
}

void applyAccelerations() {
	State& s = state();
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	for (int index : s.accelerated) {
		const Body* body = findBody(index);
		if (body != nullptr) {
			bodies.AddForce(body->id, body->acceleration * body->mass);
		}
	}
}

/**
 * Puts the piles to sleep of which only few bodies still creep, and has high ones worked out with more care.
 */
void settlePiles(float elapsed) {
	struct Pile {
		int bodies = 0;
		int creeping = 0;
		bool lively = false;
		float lowest = FLT_MAX;
		float highest = -FLT_MAX;
		float heights = 0.0f;

		bool isHigh() const {
			return (highest - lowest) * float(bodies) > HighPile * heights;
		}
	};
	State& s = state();
	const JPH::BodyLockInterface& bodies = s.system->GetBodyLockInterfaceNoLock();
	const JPH::BodyID* first = s.system->GetActiveBodiesUnsafe(JPH::EBodyType::RigidBody);
	const JPH::BodyID* last = first + s.system->GetNumActiveBodies(JPH::EBodyType::RigidBody);
	std::vector<Pile> piles(size_t(last - first));
	auto pileOf = [&piles](const JPH::Body& real) -> Pile* {
		uint32_t island = real.GetMotionProperties()->GetIslandIndexInternal();
		return island < piles.size() ? &piles[island] : nullptr;
	};
	for (const JPH::BodyID* id = first; id != last; ++id) {
		const JPH::Body& real = *bodies.TryGetBody(*id);
		Pile* pile = pileOf(real);
		if (pile == nullptr) {
			continue;
		}
		Kind kind = kindOf(real.GetUserData());
		if (kind != Kind::Object) {
			pile->lively |= kind != Kind::Player || real.GetLinearVelocity().Length() > RestPace;
			continue;
		}
		Body& body = s.bodies[size_t(indexOf(real.GetUserData()))];
		JPH::RVec3 place = real.GetCenterOfMassPosition();
		float same = real.GetRotation().Dot(body.restTurn);
		float way = JPH::Vec3(place - body.restPlace).Length() + 2.0f * std::sqrt(std::max(1.0f - same * same, 0.0f)) * body.reach;
		bool lively = body.hinge != InvalidJoint || body.ropes != 0 || !body.acceleration.IsNearZero() || real.GetLinearVelocity().Length() + real.GetAngularVelocity().Length() * body.reach > RestPace;
		if (body.restedFor == 0.0f || way > RestWay || lively) {
			body.restPlace = place;
			body.restTurn = real.GetRotation();
			body.restedFor = 0.0f;
		}
		body.restedFor += elapsed;
		++pile->bodies;
		pile->creeping += body.restedFor < RestAfter;
		pile->lively |= lively;
		const JPH::AABox& bounds = real.GetWorldSpaceBounds();
		pile->lowest = std::min(pile->lowest, bounds.mMin.GetZ());
		pile->highest = std::max(pile->highest, bounds.mMax.GetZ());
		pile->heights += bounds.GetSize().GetZ();
	}
	for (const JPH::BodyID* id = first; id != last; ++id) {
		JPH::Body& real = *bodies.TryGetBody(*id);
		const Pile* pile = pileOf(real);
		real.GetMotionProperties()->SetNumVelocityStepsOverride(pile != nullptr && pile->isHigh() ? HighPileSteps : 0);
	}
	std::vector<JPH::BodyID> still;
	std::copy_if(first, last, std::back_inserter(still), [&](const JPH::BodyID& id) {
		const Pile* pile = pileOf(*bodies.TryGetBody(id));
		return pile != nullptr && !pile->lively && float(pile->creeping) <= float(pile->bodies) * MayCreep;
	});
	if (!still.empty()) {
		s.system->GetBodyInterface().DeactivateBodies(still.data(), int(still.size()));
	}
}

void applyRollingFriction(float elapsed) {
	eachAwake([elapsed](Body& body, JPH::Body& real) {
		if (body.rollingFriction <= 0.0f) {
			return;
		}
		JPH::Vec3 linear = real.GetLinearVelocity();
		float flat = std::sqrt(linear.GetX() * linear.GetX() + linear.GetY() * linear.GetY());
		if (flat <= 0.0f) {
			return;
		}
		float scale = std::max(flat - body.rollingFriction * elapsed, 0.0f) / flat;
		linear.SetX(linear.GetX() * scale);
		linear.SetY(linear.GetY() * scale);
		real.SetLinearVelocityClamped(linear);
		real.SetAngularVelocityClamped(real.GetAngularVelocity() * scale);
	});
}

void applyTravel(float elapsed) {
	State& s = state();
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	for (int index : s.travelling) {
		Body& body = s.bodies[index];
		body.travelled = std::min(body.travelled + body.travelSpeed * elapsed, body.travelLength);
		float part = body.travelled / body.travelLength;
		JPH::RVec3 position = body.travelFrom + (body.travelTo - body.travelFrom) * part;
		bodies.MoveKinematic(body.id, position, body.travelTurnFrom.SLERP(body.travelTurnTo, part).Normalized(), elapsed);
	}
}

void settleTravel(int index) {
	const Body& body = state().bodies[index];
	JPH::BodyInterface& bodies = state().system->GetBodyInterface();
	bodies.SetLinearAndAngularVelocity(body.id, JPH::Vec3::sZero(), JPH::Vec3::sZero());
	if (body.kind == Kind::Static) {
		bodies.SetMotionType(body.id, JPH::EMotionType::Static, JPH::EActivation::DontActivate);
		state().walkUpdates.bodyChanged(index);
	}
}

void finishTravel() {
	State& s = state();
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	for (auto at = s.travelling.begin(); at != s.travelling.end();) {
		Body& body = s.bodies[*at];
		if (body.travelled < body.travelLength) {
			++at;
			continue;
		}
		bodies.SetPositionAndRotation(body.id, body.travelTo, body.travelTurnTo, JPH::EActivation::DontActivate);
		settleTravel(*at);
		{
			std::lock_guard<std::mutex> guard(s.eventLock);
			s.arrivals.push_back({ *at, body.id });
		}
		at = s.travelling.erase(at);
	}
}

/**
 * Moves what woke or came to rest over to the tree of those that do as it does.
 */
void sortRested() {
	State& s = state();
	JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	for (const JPH::BodyID& id : std::exchange(s.wokenOrRested, {})) {
		if (bodies.IsAdded(id)) {
			bodies.SetObjectLayer(id, bodies.IsActive(id) ? movingLayer() : restingLayer());
		}
	}
}

void dispatchEvents() {
	State& s = state();
	std::vector<Collision> collisions;
	std::vector<Stop> stops;
	std::vector<Stop> arrivals;
	std::vector<Crossing> crossings;
	std::vector<Break> breaks;
	breaks.swap(s.breaks);
	{
		std::lock_guard<std::mutex> guard(s.eventLock);
		collisions.swap(s.collisions);
		stops.swap(s.stops);
		arrivals.swap(s.arrivals);
		crossings.swap(s.crossings);
	}
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	for (const Crossing& crossing : crossings) {
		Body* zone = findBody(crossing.zone);
		Body* body = findBody(crossing.phys);
		if (zone == nullptr || zone->id != crossing.zoneId || body == nullptr || body->id != crossing.physId) {
			continue;
		}
		Script* script = ownerOf(*zone);
		if (script != nullptr) {
			callPublic(*script, crossing.entered ? "A3D_OnEntered" : "A3D_OnLeft", { cell(crossing.zone), cell(crossing.phys) });
		}
	}
	for (const Break& broken : breaks) {
		auto script = s.scripts.find(broken.owner);
		if (script != s.scripts.end()) {
			callPublic(script->second, "A3D_OnJointBroken", { cell(broken.joint), cell(broken.phys) });
		}
	}
	for (const Stop& arrival : arrivals) {
		Body* body = findBody(arrival.phys);
		if (body == nullptr || body->id != arrival.id) {
			continue;
		}
		Script* script = ownerOf(*body);
		if (script != nullptr) {
			callPublic(*script, "A3D_OnMoved", { cell(arrival.phys) });
		}
	}
	for (const Stop& stop : stops) {
		Body* body = findBody(stop.phys);
		if (body == nullptr || body->id != stop.id || bodies.IsActive(body->id)) {
			continue;
		}
		syncRest(*body);
		settleDoor(*body);
		Script* script = ownerOf(*body);
		if (script == nullptr) {
			continue;
		}
		JPH::RVec3 position = bodies.GetPosition(body->id);
		float x = float(position.GetX());
		float y = float(position.GetY());
		float z = float(position.GetZ());
		callPublic(*script, "A3D_OnStopped", { cell(stop.phys), amx_ftoc(x), amx_ftoc(y), amx_ftoc(z) });
	}
	for (const Collision& collision : collisions) {
		Body* body = findBody(collision.phys);
		if (body == nullptr || body->id != collision.id) {
			continue;
		}
		Script* script = ownerOf(*body);
		if (script == nullptr) {
			continue;
		}
		float x = collision.point.x;
		float y = collision.point.y;
		float z = collision.point.z;
		float speed = collision.speed;
		callPublic(*script, "A3D_OnCollided", { cell(collision.phys), cell(collision.hit), cell(collision.hitid), amx_ftoc(x), amx_ftoc(y), amx_ftoc(z), amx_ftoc(speed) });
	}
}

}

bool pushes(const JPH::Body& ped, const JPH::Body& object, JPH::Vec3Arg way) {
	return way.Dot(ped.GetLinearVelocity()) > std::max(LeaningSpeed, -way.Dot(object.GetLinearVelocity()) - StandingSpeed);
}

JPH::RVec3 carriedPosition(Vector3 position, Vector3 velocity, double since, float ahead) {
	return toJoltPoint(position + velocity * (float(std::min(since, SyncLead)) + ahead));
}

float leadOf(int playerid) {
	float frame = frameOf(playerid);
	float waits = frame > 0.0f ? ClientFrames * (frame - QuickFrame) : 0.0f;
	bool walks = playerid >= 0 && playerid < int(state().playerBodies.size()) && !state().playerBodies[playerid].IsInvalid();
	return std::min(host::ping(playerid) + (walks ? PedReaction : ClientReaction) + waits, MostLead);
}

float leadOf(const host::VehicleView& vehicle) {
	return vehicle.driver >= 0 ? leadOf(vehicle.driver) : vehicle.driven ? Early : 0.0f;
}

float frameOf(int playerid) {
	const std::vector<Frames>& frames = state().playerFrames;
	return playerid >= 0 && playerid < int(frames.size()) ? frames[size_t(playerid)].seconds : 0.0f;
}

float paceBetween(Vector3 from, Vector3 to, double time) {
	float pace = glm::distance(from, to) / float(std::max(time, 0.001));
	return pace <= FastestMoved ? pace : 0.0f;
}

float turnBetween(JPH::QuatArg from, JPH::QuatArg to, double time) {
	float pace = angleBetween(from, to) / float(std::max(time, 0.001));
	return pace <= FastestTurned ? pace : 0.0f;
}

float angleBetween(JPH::QuatArg first, JPH::QuatArg second) {
	JPH::Quat turn = first.Conjugated() * second;
	return 2.0f * std::atan2(turn.GetXYZ().Length(), std::abs(turn.GetW()));
}

void placeBody(const JPH::BodyID& id, JPH::RVec3Arg position, JPH::QuatArg rotation, bool wakes) {
	JPH::BodyInterface& bodies = state().system->GetBodyInterface();
	JPH::RMat44 before = holds(id) ? bodies.GetWorldTransform(id) : JPH::RMat44::sIdentity();
	if (wakes) {
		wakeAround(id);
	}
	bodies.SetLinearAndAngularVelocity(id, JPH::Vec3::sZero(), JPH::Vec3::sZero());
	bodies.SetPositionAndRotation(id, position, rotation, JPH::EActivation::DontActivate);
	if (wakes) {
		wakeAround(id);
		carryHeld(id, before);
	}
	bodies.DeactivateBody(id);
}

float followBody(const JPH::BodyID& id, JPH::RVec3Arg target, JPH::QuatArg rotation, Pace pace, float elapsed, bool still, uint8_t& moving) {
	JPH::BodyInterface& bodies = state().system->GetBodyInterface();
	JPH::RVec3 position;
	JPH::Quat facing;
	bodies.GetPositionAndRotation(id, position, facing);
	JPH::Vec3 way = JPH::Vec3(target - position);
	float behind = way.Length();
	float turn = angleBetween(facing, rotation);
	float speed = pace.speed + CatchUpSpeed;
	float turnSpeed = pace.turn + CatchUpTurn;
	bool there = behind < There && turn < There;
	bool lost = behind > speed * float(SyncLead) || turn > turnSpeed * float(SyncLead);
	moving = !still || !there;
	if (lost || moving == 0) {
		placeBody(id, target, rotation, lost);
		return 0.0f;
	}
	float part = std::min(speed * elapsed / std::max(behind, There), 1.0f);
	float turned = std::min(turnSpeed * elapsed / std::max(turn, There), 1.0f);
	bodies.MoveKinematic(id, position + way * part, facing.SLERP(rotation, turned).Normalized(), elapsed);
	return behind;
}

JPH::ShapeRefC pedShape() {
	State& s = state();
	if (s.playerShape == nullptr) {
		JPH::Ref<JPH::Shape> capsule = new JPH::CapsuleShape(PlayerHalfHeight, PlayerRadius, surfaceMaterial(SurfacePed));
		JPH::RotatedTranslatedShapeSettings upright(JPH::Vec3::sZero(), JPH::Quat::sRotation(JPH::Vec3::sAxisX(), 0.5f * JPH::JPH_PI), capsule);
		s.playerShape = upright.Create().Get();
	}
	return s.playerShape;
}

bool callPublic(Script& script, const char* name, const std::vector<cell>& arguments, cell* answer) {
	int index = -1;
	if (script.amx == nullptr || amxapi::findPublic(script.amx, name, &index) != AMX_ERR_NONE) {
		return false;
	}
	for (auto argument = arguments.rbegin(); argument != arguments.rend(); ++argument) {
		amxapi::push(script.amx, *argument);
	}
	cell result = 0;
	amxapi::exec(script.amx, &result, index);
	if (answer != nullptr) {
		*answer = result;
	}
	return true;
}

Script* ownerOf(const Body& body) {
	State& s = state();
	auto found = s.scripts.find(body.owner);
	return found == s.scripts.end() ? nullptr : &found->second;
}

bool passesOver(const JPH::Shape& shape, const JPH::CollideShapeResult& hit, JPH::Vec3Arg way) {
	if (hit.mShape2Face.size() < 3) {
		return false;
	}
	JPH::Vec3 corner = hit.mShape2Face[0];
	JPH::Vec3 up = (hit.mShape2Face[1] - corner).Cross(hit.mShape2Face[2] - corner);
	float facing = up.Dot(hit.mPenetrationAxis);
	if (facing * facing >= FaceOn * up.LengthSq() * hit.mPenetrationAxis.LengthSq()) {
		if (up.GetZ() * up.GetZ() > UprightFace * up.LengthSq()) {
			return false;
		}
		up = JPH::Vec3::sAxisZ();
	}
	up = up.NormalizedOr(JPH::Vec3::sZero());
	JPH::Vec3 into = hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero());
	float falls = -up.Dot(way);
	if (into.Dot(way) <= falls + SlowestBraked || falls > std::max(SlowFall, GrazingFall * (way + up * falls).Length())) {
		return false;
	}
	float top = up.Dot(corner);
	for (const JPH::Vec3& point : hit.mShape2Face) {
		top = std::max(top, up.Dot(point));
	}
	float low = up.Dot(hit.mContactPointOn1);
	if (hit.mShape1Face.empty()) {
		low -= shape.GetInnerRadius() * (1.0f + up.Dot(into));
	}
	for (const JPH::Vec3& point : hit.mShape1Face) {
		low = std::min(low, up.Dot(point));
	}
	return top - low <= std::min(Lip, -top);
}

void listen() {
	State& s = state();
	s.system->SetContactListener(&contacts);
	s.system->SetBodyActivationListener(&activation);
	s.system->AddStepListener(&tumbling);
	listenJoints();
}

Body* findBody(int index) {
	State& s = state();
	if (index < 0 || index >= int(s.bodies.size()) || !s.bodies[index].used) {
		return nullptr;
	}
	return &s.bodies[index];
}

int slotOf(const Body& body) {
	return int(&body - state().bodies.data());
}

int createBody(AMX* owner, const JPH::Shape* shape, int modelid, Vector3 position, JPH::QuatArg rotation, float mass, int world, int interior, Kind kind, const ModelSettings* model) {
	State& s = state();
	if (!placeable(position) || rotation.IsNaN() || !finite(mass)) {
		return InvalidPhys;
	}
	int index;
	if (!s.freeBodies.empty()) {
		index = s.freeBodies.back();
		s.freeBodies.pop_back();
	} else {
		index = int(s.bodies.size());
		s.bodies.emplace_back();
	}
	bool dynamic = kind == Kind::Object;
	bool zone = kind == Kind::Zone;
	s.dynamics += dynamic;
	if (!dynamic) {
		model = nullptr;
	}
	JPH::EMotionType motion = dynamic ? JPH::EMotionType::Dynamic : zone ? JPH::EMotionType::Kinematic : JPH::EMotionType::Static;
	JPH::BodyCreationSettings settings(shape, JPH::RVec3(position.x, position.y, position.z), rotation, motion, dynamic ? movingLayer() : staticLayer());
	settings.mUserData = userData(kind, index);
	settings.mFriction = model != nullptr ? model->friction.value_or(0.5f) : 0.5f;
	settings.mRestitution = !dynamic ? 1.0f : model != nullptr ? model->bounce.value_or(0.3f) : 0.3f;
	settings.mIsSensor = zone;
	settings.mAllowDynamicOrKinematic = kind == Kind::Static;
	if (dynamic) {
		settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
		settings.mMassPropertiesOverride.mMass = mass > 0.0f ? std::clamp(mass, LightestMass, HeaviestMass) : 1.0f;
		settings.mMotionQuality = JPH::EMotionQuality::LinearCast;
		settings.mGravityFactor = s.settings.gravity / StandardGravity;
		settings.mLinearDamping = model != nullptr ? model->linearDamping.value_or(0.1f) : 0.1f;
		settings.mAngularDamping = model != nullptr ? model->angularDamping.value_or(0.3f) : 0.3f;
		settings.mMaxAngularVelocity = std::max(settings.mMaxAngularVelocity, FastestEdge / shape->GetLocalBounds().GetExtent().Length());
	}
	JPH::BodyID id = addBody(settings, world, interior, dynamic || zone ? JPH::EActivation::Activate : JPH::EActivation::DontActivate);
	if (id.IsInvalid()) {
		s.dynamics -= dynamic;
		s.freeBodies.push_back(index);
		return InvalidPhys;
	}
	Body& body = s.bodies[index];
	body = Body();
	body.id = id;
	body.used = true;
	body.kind = kind;
	body.modelid = modelid;
	body.world = world;
	body.interior = interior;
	body.owner = owner;
	body.mass = dynamic ? settings.mMassPropertiesOverride.mMass : 0.0f;
	body.collisionSpeed = s.settings.collisionSpeed;
	restShown(body, position, toEuler(rotation));
	body.reach = std::max(shape->GetLocalBounds().GetExtent().Length(), MinimumReach);
	body.lever = body.reach;
	body.round = isRound(shape);
	body.syncError = s.settings.syncError;
	if (model != nullptr) {
		body.rollingFriction = model->rollingFriction.value_or(0.0f);
		body.syncError = model->syncError.value_or(body.syncError);
	}
	if (kind == Kind::Static) {
		wakeAround(id);
		s.walkUpdates.bodyChanged(index);
	}
	showBody(index);
	if (model != nullptr && model->buoyancy.value_or(0.0f) > 0.0f) {
		setBuoyancy(index, *model->buoyancy, model->drag);
	}
	return index;
}

bool destroyBody(int index) {
	State& s = state();
	Body* body = findBody(index);
	if (body == nullptr) {
		return false;
	}
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	if (body->hinge != InvalidJoint || body->ropes > 0 || holds(body->id) || !s.tendedJoints.empty()) {
		destroyJointsOf(Hit::Object, index);
	}
	if (body->kind != Kind::Zone) {
		wakeAround(body->id);
	}
	bodies.RemoveBody(body->id);
	bodies.DestroyBody(body->id);
	rememberBody(body->id, 0);
	hideBody(*body);
	if (body->kind == Kind::Static) {
		s.walkUpdates.bodyChanged(index);
	}
	s.dynamics -= body->kind == Kind::Object;
	*body = Body();
	s.accelerated.erase(std::remove(s.accelerated.begin(), s.accelerated.end(), index), s.accelerated.end());
	s.travelling.erase(std::remove(s.travelling.begin(), s.travelling.end(), index), s.travelling.end());
	s.freeBodies.push_back(index);
	return true;
}

void regroupBody(Body& body) {
	State& s = state();
	{
		JPH::BodyLockWrite lock(s.system->GetBodyLockInterface(), body.id);
		if (lock.Succeeded()) {
			s.bodyContexts[body.id.GetIndex()] = { body.world, body.interior };
			lock.GetBody().SetCollisionGroup(bodyGroup(body.id, body.kind, body.collisions));
		}
	}
	s.system->GetBodyInterface().InvalidateContactCache(body.id);
	wakeAround(body.id);
	if (body.kind == Kind::Static) {
		s.walkUpdates.bodyChanged(slotOf(body));
	}
}

void setAcceleration(int index, JPH::Vec3Arg acceleration) {
	State& s = state();
	Body* body = findBody(index);
	if (body == nullptr) {
		return;
	}
	body->acceleration = acceleration;
	s.accelerated.erase(std::remove(s.accelerated.begin(), s.accelerated.end(), index), s.accelerated.end());
	if (!acceleration.IsNearZero()) {
		s.accelerated.push_back(index);
	}
}

cell travel(int index, JPH::RVec3Arg target, float speed, JPH::QuatArg rotation) {
	State& s = state();
	stopTravel(index);
	Body& body = s.bodies[index];
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	JPH::RMat44 before = bodies.GetWorldTransform(body.id);
	JPH::RVec3 position = before.GetTranslation();
	float length = float((target - position).Length());
	bool pushes = body.kind != Kind::Zone;
	if (pushes) {
		wakeAround(body.id);
	}
	if (length < MinimumTravel) {
		bodies.SetPositionAndRotation(body.id, target, rotation, JPH::EActivation::DontActivate);
		if (body.kind == Kind::Static) {
			s.walkUpdates.bodyChanged(index);
		}
		if (pushes) {
			wakeAround(body.id);
		}
		carryHeld(body.id, before);
		std::lock_guard<std::mutex> guard(s.eventLock);
		s.arrivals.push_back({ index, body.id });
		return 0;
	}
	body.travelFrom = position;
	body.travelTo = target;
	body.travelTurnFrom = bodies.GetRotation(body.id);
	body.travelTurnTo = rotation;
	body.travelLength = length;
	// What the script moves with it has started, while the simulation still owes this much time.
	body.travelled = -speed * float(s.accumulator);
	body.travelSpeed = speed;
	if (body.kind == Kind::Static) {
		bodies.SetMotionType(body.id, JPH::EMotionType::Kinematic, JPH::EActivation::Activate);
		s.walkUpdates.bodyChanged(index);
	}
	s.travelling.push_back(index);
	return milliseconds(length, speed);
}

cell milliseconds(float way, float speed) {
	return cell(std::min(std::round(double(way) / double(speed) * 1000.0), double(std::numeric_limits<cell>::max())));
}

bool stopTravel(int index) {
	State& s = state();
	auto found = std::find(s.travelling.begin(), s.travelling.end(), index);
	if (found == s.travelling.end()) {
		return false;
	}
	s.travelling.erase(found);
	settleTravel(index);
	return true;
}

void forgetScript(AMX* amx) {
	State& s = state();
	for (int index = 0; index != int(s.joints.size()); ++index) {
		if (s.joints[size_t(index)].used && s.joints[size_t(index)].owner == amx) {
			destroyJoint(index);
		}
	}
	for (int index = 0; index != int(s.bodies.size()); ++index) {
		if (s.bodies[index].used && s.bodies[index].owner == amx) {
			destroyBody(index);
		}
	}
}

void removePlayer(int playerid) {
	State& s = state();
	if (playerid < 0 || playerid >= int(s.playerBodies.size()) || s.playerBodies[playerid].IsInvalid()) {
		return;
	}
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	if (holds(s.playerBodies[playerid])) {
		loosenJoints(s.playerBodies[playerid]);
	}
	bodies.RemoveBody(s.playerBodies[playerid]);
	bodies.DestroyBody(s.playerBodies[playerid]);
	rememberBody(s.playerBodies[playerid], 0);
	s.playerBodies[playerid] = JPH::BodyID();
	s.playerWorlds[playerid] = -1;
	s.playerInteriors[playerid] = -1;
}

bool livelyNear(Vector3 position, int world, int interior, uint8_t& lively, Vector3 velocity, JPH::BodyID* nearest) {
	State& s = state();
	if (s.dynamics == 0) {
		lively = 0;
		return false;
	}
	if (!s.lookAround) {
		return lively != 0;
	}
	JPH::Vec3 centre(position.x, position.y, position.z);
	JPH::AABox box(centre - JPH::Vec3::sReplicate(LivelyReach), centre + JPH::Vec3::sReplicate(LivelyReach));
	JPH::AABox later = box;
	later.Translate(JPH::Vec3(velocity.x, velocity.y, velocity.z) * (float(LookEvery + SyncLead) + MostLead));
	box.Encapsulate(later);
	JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> found;
	Context place{ world, interior };
	s.system->GetBroadPhaseQuery().CollideAABox(box, found, onlyMoving(), {});
	lively = 0;
	float closest = std::numeric_limits<float>::max();
	for (const JPH::BodyID& id : found.mHits) {
		if (kindOf(recalledData(id)) != Kind::Object || !s.bodyContexts[id.GetIndex()].matches(place)) {
			continue;
		}
		lively = 1;
		if (nearest == nullptr) {
			break;
		}
		float distance = s.system->GetBodyLockInterfaceNoLock().TryGetBody(id)->GetWorldSpaceBounds().GetSqDistanceTo(centre);
		if (distance < closest) {
			closest = distance;
			*nearest = id;
		}
	}
	return lively != 0;
}

void step(double elapsed) {
	State& s = state();
	if (s.restarted || !s.orphans.empty() || !s.strays.empty()) {
		reshowBodies();
	}
	dropPlacementChains();
	s.now += elapsed;
	hearDrivers();
	updateViews(elapsed);
	s.accumulator = std::min(s.accumulator + elapsed, 0.25);
	double interval = 1.0 / double(s.settings.rate);
	int steps = 0;
	while (s.accumulator >= interval && steps != MaxStepsPerTick) {
		s.accumulator -= interval;
		++steps;
	}
	if (steps == 0) {
		return;
	}
	auto start = std::chrono::steady_clock::now();
	float delta = float(steps * interval);
	s.lookAround = s.now >= s.lookDue;
	if (s.lookAround) {
		s.lookDue = s.now + LookEvery;
	}
	s.lookOut = (!s.carriedBodies.empty() || !s.looseBodies.empty()) && s.now >= s.lookOutDue;
	if (s.lookOut) {
		s.lookOutDue = s.now + LookOutEvery;
	}
	updatePlayers(delta);
	moveCarriers();
	shareCarriers();
	s.parts = 1;
	updateVehicles(delta);
	updateActors(delta);
	if (s.lookOut) {
		spare();
	}
	tendHolds();
	applyAccelerations();
	applyBuoyancy(delta);
	applyTravel(delta);
	updateJoints();
	auto advance = [&s, delta, steps]() {
		s.system->Update(delta, std::max(steps, s.parts), s.temp.get(), s.jobs.get());
		s.unsorted = 0;
		s.detours = 0;
		sortRested();
		settleRams();
		settleKnocks();
		settleTouches();
	};
	if (s.travelling.empty() && s.system->GetNumActiveBodies(JPH::EBodyType::RigidBody) == 0) {
		// Bodies added one at a time slow every search until an update rebuilds the broadphase.
		if (s.lookAround) {
			advance();
		}
		breakJoints();
		if (s.askew || s.lookOut) {
			turnHeld();
		}
		mendBroken();
		finishRests();
		tellOwed();
		returnShot();
		s.milliseconds += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
		dispatchEvents();
		return;
	}
	advance();
	finishTravel();
	applyRollingFriction(delta);
	settlePiles(delta);
	breakJoints();
	for (int index : s.struckDoors) {
		driveDoor(s.bodies[size_t(index)]);
	}
	s.struckDoors.clear();
	syncBodies();
	turnHeld();
	mendBroken();
	finishRests();
	tellOwed();
	returnShot();
	s.milliseconds += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
	dispatchEvents();
}

}
