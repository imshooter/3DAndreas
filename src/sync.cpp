#include "physics.hpp"

#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/ShapeCast.h>

#include <algorithm>
#include <cmath>

namespace physics {

namespace {

constexpr float StillSpeed = 0.05f;
constexpr float StillPull = 2.0f;
constexpr float StillMoveTime = 0.1f;
constexpr float RestTurn = 0.02f;
constexpr float RestEnd = 0.01f;
constexpr float RestSlack = 0.005f;
constexpr float GrazeCosine = 0.1f;
constexpr float Nudge = 0.003f;
constexpr double BurstTime = 0.25;

/**
 * A vehicle that runs into a heap has all of it move for half a second, in which what it is about to reach must not
 * wait. So that takes the moves nobody needed before, of up to `SparedTime` seconds.
 */
constexpr double SparedTime = 1.0;

/**
 * Of too many moves each gets the fewer the more there are, but not those a vehicle is about to reach before they are
 * too many by themselves. The others are left `LeastShare` of all at least.
 */
constexpr double LeastShare = 0.25;

/**
 * A move lasts `Lead` seconds longer than until the next one, so one that comes late finds the object on
 * its way. Short ones keep `LeadShare` of their time for that. What does not hang goes on for `LostLead`
 * seconds if its spin leaves room for that, as what was lost on the way to a player gets there no sooner.
 */
constexpr float Lead = 0.1f;
constexpr float LeadShare = 0.4f;
constexpr float LostLead = 0.3f;
constexpr float LongestMove = 1.0f;

/**
 * What brakes gets to where it stands by one move once that is no more than `LastMove` moves away. It is told so
 * at once when it brakes harder than it was taken to and would be shown `Overshoot` metres past that.
 */
constexpr float LastMove = 1.5f;
constexpr float Overshoot = 0.01f;

/**
 * Of the sync error, how far a move may cut the corner of what flies, and of what hangs, whose rope shows
 * a move that comes too often more than one that is too straight. What goes straight may also change its speed
 * by `PaceShare` from one move to the next, which nobody sees.
 */
constexpr float PathShare = 0.01f;
constexpr float SwingShare = 0.15f;
constexpr float PaceShare = 0.05f;

/**
 * A body gets a move at once this share of the sync error away from where its last one takes it, with what
 * its speed adds to that in `Foresight` seconds. Nobody sees `TurnSlack` seconds of a spin. Less than two
 * steps after its last move it waits for the second, unless it is `Shock` times as far.
 */
constexpr float SurpriseShare = 0.08f;
constexpr float Foresight = 0.04f;
constexpr float TurnSlack = 0.03f;
constexpr float Shock = 4.0f;

/**
 * The game turns nothing in the first frame of a move. What spins may stray and cut corners by `MissedShare`
 * of the way its far end misses in one more, so it halts less often.
 */
constexpr float MissedShare = 0.4f;

/**
 * What changes a velocity by more than `HardestPull` metres a second squared, or a spin by more than
 * `HardestTwist` radians, is a hit and tells nothing of what comes next. What hangs may swing harder than
 * that, but does so in the step before too. What only changes by its weight, within `FlightSlack`, flies,
 * and so does what a hit sent up at `RisingSpeed`. The next step often takes back the spin a hit gave, so only
 * `StruckSpin` of it is shown until then, as nobody sees it turn late but anybody sees it turn back.
 */
constexpr float HardestPull = 30.0f;
constexpr float HardestTwist = 100.0f;
constexpr float FlightSlack = 3.0f;
constexpr float RisingSpeed = 0.5f;
constexpr float StruckSpin = 0.5f;
constexpr double FreshTime = 0.2;

/**
 * What a body all but touches, within `Touch` metres, stops it only when it strikes it there at
 * `StrikeSpeed`. To the rest, and to what it does touch, the simulation has seen.
 */
constexpr float Touch = 0.02f;
constexpr float StrikeSpeed = 0.5f;

/**
 * What turns over an edge is looked at `LooksPast` seconds after its next move is due, as a client may be ahead.
 * `LandingLooks` halvings find when it comes down, on every corner that does within `LandsWithin` seconds, and in
 * `StandRounds` rounds over those it is as good as still. What it meets under it, by `Landing` of the way up at
 * least, does not give way to it. What meets anything is looked at again after `SecondLook` of its way there.
 */
constexpr float LooksPast = 0.05f;
constexpr float SecondLook = 0.6f;
constexpr int StandRounds = 8;
constexpr float Landing = 0.7f;
constexpr int LandingLooks = 8;
constexpr float LandsWithin = 0.03f;

/**
 * What rolls or slides hops and rocks at every edge of the ground. Slower than `HopSpeed` metres a second and
 * within `HopHeight` metres of the ground it is taken to go along it. What landed hard is up to `MostSunk`
 * metres in it for some steps, and is taken to be no deeper than `Sunk`, as what rests. Nothing rolls back on
 * ground whose normal goes up by `Level` at least.
 */
constexpr float HopSpeed = 0.8f;
constexpr float HopHeight = 0.02f;
constexpr float MostSunk = 0.15f;
constexpr float Sunk = 0.02f;
constexpr float Level = 0.999f;

/**
 * From when a body meets something to when its next move goes out, half a step and a tick of the server. The
 * move goes on for as much longer as takes it past the place by `CornerShare` of the sync error at most, as
 * who is ahead or hears late would halt there.
 */
constexpr float Reaction = 0.011f;
constexpr float CornerShare = 0.4f;

/**
 * An object that is off its body takes `CatchUp` seconds at least to be back on it, and slows down to
 * `SlowestWait` of its speed at most for that.
 */
constexpr float CatchUp = 0.12f;
constexpr float SlowestWait = 0.5f;

/**
 * Who may have touched an object with their vehicle gets it anew every `AnewEvery` seconds.
 */
constexpr double AnewEvery = 0.1;

/**
 * Farther than `NearView` metres from every player the moves of a body come less often, down to one in
 * `FarSlack`.
 */
constexpr float NearView = 60.0f;
constexpr float FarSlack = 3.0f;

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
 * No two messages take the same time to a client, so each change of speed leaves an object `Uneven` seconds
 * of it off its way until it ends a move. What stands gathers all of them there first, at `GatherSpeed`
 * metres a second, as a move that only turns it would make it leap there. Who is all but there turns it at once,
 * so that is by `GatherTurn` radians at most. What brakes does so by its last
 * move, which begins as it gets as slow as the farthest one off may go for `LastGather` seconds, so that
 * nobody shows it speed up again.
 */
constexpr float Uneven = 0.01f;
constexpr float GatherSpeed = 0.4f;
constexpr float LongestGather = 0.5f;
constexpr float GatherTurn = 0.1f;
constexpr float LastGather = 0.8f;

/**
 * What the game asks of an object before a bullet throws it, in the columns of object.dat.
 */
constexpr float UnharmedMultiplier = 99.9f;
constexpr int BreakableEffect = 200;

/**
 * The game turns an object along the shortest way to where a move ends, and a frame or two late, so
 * what a move turns and `ClientLag` seconds more of the spin stay within `LargestTurn` radians. A spin
 * that would need moves shorter than `SpinMoveTime` seconds shows as `BlurSpin`. What is round shows none
 * above `RoundSpin`, as nobody can tell how fast it turns but anybody sees its moves.
 */
constexpr float LargestTurn = 3.0f;
constexpr float ClientLag = 0.04f;
constexpr float MostLaps = 720.0f;
constexpr float SpinMoveTime = 0.14f;
constexpr float BlurSpin = LargestTurn / (SpinMoveTime + ClientLag);
constexpr float RoundSpin = 10.0f;

/**
 * The game moves its objects before it reads what it is told, so from the start of a move it takes one to be the
 * rest of a frame behind. For each metre that is, but not for less than `LeastBehind`, it goes `Hurry` faster, and
 * it is told to go slower by that. Nobody knows how long a frame is by less than `FrameSlack` seconds.
 */
constexpr float LeastBehind = 0.1f;
constexpr float Hurry = 0.1f;
constexpr float FrameSlack = 0.005f;

/**
 * A client that is ahead has nothing left to go when little is, and would show the whole turn of a move at
 * once. So what turns `LeapTurn` times as far as it goes, and has no more left than it went in `LeapTime`
 * seconds, is put where it is for all before it goes on.
 */
constexpr float LeapTime = 0.02f;
constexpr float LeapTurn = 4.0f;

/**
 * The next move of a body, `seconds` long, how soon the one after it comes, and where the body is now. It is
 * fast enough for who shows the body `off` its way.
 */
struct Plan {
	Vector3 from = Vector3(0.0f);
	JPH::Quat turnedFrom = JPH::Quat::sIdentity();
	Vector3 target = Vector3(0.0f);
	JPH::Quat turn = JPH::Quat::sIdentity();
	float seconds = StillMoveTime;
	float every = StillMoveTime;
	float off = 0.0f;
	bool halts = false;
};

struct Due {
	Body* body;
	Motion motion;
	float urgency;
	bool moving;
	bool first;
};

/**
 * What stops a body on its way: in how many seconds, which way it goes into it, what it is and where that touches
 * it, from its middle. Only the first is known when it is its holder that stops. What comes down flat stands on the
 * `corners` of that side too.
 */
struct Meeting {
	float seconds = FLT_MAX;
	JPH::Vec3 into = JPH::Vec3::sZero();
	JPH::BodyID with;
	JPH::Vec3 arm = JPH::Vec3::sZero();
	JPH::CollideShapeResult::Face corners;
};

/**
 * How a body goes on after a meeting.
 */
struct Onward {
	JPH::Vec3 velocity;
	JPH::Vec3 spin;
};

/**
 * The middle of what of a shape touches something at once, be it a face, an edge or a corner.
 */
JPH::Vec3 touchOf(const JPH::CollideShapeResult& hit, JPH::Vec3Arg into) {
	float first = -FLT_MAX;
	for (const JPH::Vec3& corner : hit.mShape1Face) {
		first = std::max(first, into.Dot(corner));
	}
	JPH::Vec3 sum = JPH::Vec3::sZero();
	float corners = 0.0f;
	for (const JPH::Vec3& corner : hit.mShape1Face) {
		if (into.Dot(corner) > first - Touch) {
			sum += corner;
			corners += 1.0f;
		}
	}
	return corners > 0.0f ? sum / corners : hit.mContactPointOn1;
}

class FirstImpact final : public JPH::CastShapeCollector {
public:
	/**
	 * What goes on by a `motion` passes what it touches already and lifts who stands on it. What is only `letDown`
	 * passes what it was lifted into too.
	 */
	FirstImpact(const JPH::Shape& shape, JPH::Vec3Arg way, JPH::RVec3Arg base, const Motion* motion, bool letDown) : base(base), shape_(shape), way_(way), length_(way.Length()), motion_(motion), passes_(motion != nullptr || letDown) {
	}

	void AddHit(const JPH::ShapeCastResult& result) override {
		// Jolt only guesses the axis of what overlaps from the start.
		if (result.mFraction >= GetEarlyOutFraction() || result.mPenetrationAxis.IsNearZero() || (passes_ && result.mFraction <= 0.0f)) {
			return;
		}
		JPH::Vec3 axis = result.mPenetrationAxis.Normalized();
		Kind kind = kindOf(recalledData(result.mBodyID2));
		if (motion_ != nullptr && (kind == Kind::Player ? axis.GetZ() > LevelSide : (kind == Kind::Map || kind == Kind::Static) && passesOver(shape_, result, motion_->velocity))) {
			return;
		}
		float deep = axis.Dot(way_);
		if (deep <= GrazeCosine * length_ || (motion_ != nullptr && deep * result.mFraction < Touch && !strikes(axis, base + result.mContactPointOn1, result.mBodyID2))) {
			return;
		}
		share = result.mFraction;
		into = axis;
		point = base + touchOf(result, axis);
		met = result.mBodyID2;
		corners = result.mShape1Face;
		part = result.mSubShapeID1;
		UpdateEarlyOutFraction(result.mFraction);
	}

	const JPH::RVec3 base;
	float share = 1.0f;
	JPH::Vec3 into = JPH::Vec3::sZero();
	JPH::CollideShapeResult::Face corners;
	JPH::SubShapeID part;
	JPH::RVec3 point = JPH::RVec3::sZero();
	JPH::BodyID met;

private:
	bool strikes(JPH::Vec3Arg axis, JPH::RVec3Arg at, const JPH::BodyID& other) const {
		JPH::Vec3 velocity = motion_->velocity + motion_->spin.Cross(JPH::Vec3(at - motion_->middle));
		return axis.Dot(velocity - state().system->GetBodyInterfaceNoLock().GetPointVelocity(other, at)) > StrikeSpeed;
	}

	const JPH::Shape& shape_;
	JPH::Vec3 way_;
	float length_;
	const Motion* motion_;
	bool passes_;
};

FirstImpact castShape(const JPH::Shape* shape, JPH::RMat44Arg from, JPH::Vec3Arg way, const JPH::BodyFilter& filter, const JPH::BroadPhaseLayerFilter& layers, const Motion* motion, bool letDown = false) {
	JPH::RShapeCast cast = JPH::RShapeCast::sFromWorldTransform(shape, JPH::Vec3::sReplicate(1.0f), from, way);
	JPH::ShapeCastSettings settings;
	settings.mCollectFacesMode = JPH::ECollectFacesMode::CollectFaces;
	JPH::RVec3 base = cast.mCenterOfMassStart.GetTranslation();
	FirstImpact impact(*shape, way, base, motion, letDown);
	state().system->GetNarrowPhaseQuery().CastShape(cast, settings, base, impact, layers, {}, filter);
	return impact;
}

/**
 * A step of the simulation pulls and twists a body before it moves it, so its way is half a step ahead.
 */
JPH::RVec3 middleAfter(const Motion& motion, float seconds) {
	float going = std::min(seconds, motion.halt);
	return motion.middle + (motion.velocity + motion.pull * (0.5f * (going + 1.0f / state().settings.rate))) * going;
}

JPH::Quat turnedAfter(const Motion& motion, float seconds) {
	float going = std::min(seconds, motion.halt);
	return turnBy(motion.spin + motion.twist * (0.5f * (going + 1.0f / state().settings.rate)), going);
}

JPH::Quat turnAfter(const Motion& motion, float seconds) {
	return (turnedAfter(motion, seconds) * motion.turn).Normalized();
}

Vector3 placeAfter(const Motion& motion, float seconds) {
	return toPoint(middleAfter(motion, seconds) + turnedAfter(motion, seconds) * motion.arm);
}

/**
 * What tells how a body goes on: what its velocity gained since the last sync. What rests on something
 * stops once that has braked it, and speeds up by it only if it did so before.
 */
void readPull(Body& body, const JPH::Body& real, Motion& motion) {
	const State& s = state();
	double since = motion.at - body.readAt;
	bool fresh = body.readAt >= 0.0 && since > 0.0 && since < FreshTime;
	float time = fresh ? float(since) : 1.0f / s.settings.rate;
	JPH::Vec3 before = fresh ? body.lastVelocity : JPH::Vec3::sZero();
	JPH::Vec3 change = (motion.velocity - before) / time;
	const JPH::MotionProperties& properties = *real.GetMotionProperties();
	JPH::Vec3 air = motion.velocity * -properties.GetLinearDamping();
	JPH::Vec3 fall = s.system->GetGravity() * properties.GetGravityFactor() + body.acceleration + air;
	JPH::Vec3 twist = (motion.spin - (fresh ? body.lastSpin : JPH::Vec3::sZero())) / time;
	JPH::Vec3 pull = change;
	bool goes = motion.velocity.Length() > StillSpeed;
	if (body.hinge != InvalidJoint || body.ropes > 0) {
		float pulled = std::min(change.Length(), (change - body.lastPull).Length());
		float twisted = std::min(twist.Length(), (twist - body.lastTwist).Length());
		motion.struck = pulled > HardestPull || twisted * body.lever > HardestPull;
		if (!motion.struck) {
			motion.pull = change;
			motion.twist = twist;
		}
	} else if (goes && (change - fall).Length() <= FlightSlack) {
		motion.flies = true;
		motion.pull = change;
		motion.twist = motion.spin * -properties.GetAngularDamping();
	} else if ((change - air).Length() > HardestPull || twist.Length() > HardestTwist) {
		motion.struck = true;
		motion.pull = motion.velocity.GetZ() > RisingSpeed ? fall : air;
		pull = motion.pull;
	} else {
		pull = (body.lastPull + change) * 0.5f;
		bool spinsUp = motion.spin.Dot(twist) > 0.0f && motion.spin.Dot(body.lastTwist) > 0.0f;
		if ((before + motion.velocity).Dot(pull) < 0.0f) {
			float braking = -motion.velocity.Dot(pull);
			motion.pull = pull;
			motion.halt = braking > 0.0f ? motion.velocity.LengthSq() / braking : 0.0f;
			motion.twist = motion.spin / -std::max(motion.halt, time);
		} else if (goes && motion.velocity.Dot(body.lastPull) > 0.0f) {
			motion.pull = pull;
			motion.gains = motion.velocity.Length() / std::max(pull.Length(), 0.001f);
		}
		if (spinsUp) {
			motion.twist = (body.lastTwist + twist) * 0.5f;
			motion.gains = std::min(motion.gains, motion.spin.Length() / motion.twist.Length());
		}
	}
	body.lastVelocity = motion.velocity;
	body.lastSpin = motion.spin;
	body.lastPull = pull;
	body.lastTwist = twist;
	body.readAt = motion.at;
}

/**
 * The fastest spin a body is shown with.
 */
float fastestSpin(const Body& body) {
	return body.round ? RoundSpin : BlurSpin;
}

/**
 * How many metres the far end of a body misses in the first frame of a move.
 */
float missedBy(const Body& body, const Motion& motion) {
	return std::min(motion.spin.Length(), fastestSpin(body)) * body.reach * body.frame;
}

/**
 * Whether anybody can tell how a body is turned.
 */
bool showsTurn(const Body& body) {
	return !body.round || body.hinge != InvalidJoint || body.ropes > 0;
}

/**
 * How far from its turn what rests may be shown, `RestTurn` radians and `RestEnd` metres of its far end at most.
 */
float restTurn(const Body& body) {
	return std::min(RestTurn, RestEnd / (body.hinge != InvalidJoint ? body.reach + body.lever : body.reach));
}

/**
 * Turns what is round the way it is shown, which nobody can tell, so no move of it has to make up for a turn.
 */
void repaint(const Body& body, Motion& motion) {
	if (showsTurn(body)) {
		return;
	}
	JPH::Quat turn = (turnedAfter(motion, float(state().now - motion.at)).Conjugated() * turnNow(body.shown)).Normalized();
	if (angleBetween(motion.turn, turn) <= RestTurn) {
		return;
	}
	motion.arm = turn * (motion.turn.Conjugated() * motion.arm);
	motion.turn = turn;
	// The body interface would start its sleep timer again, and it would roll on for as long as it is told of.
	JPH::Body& turned = *state().system->GetBodyLockInterfaceNoLock().TryGetBody(body.id);
	turned.SetPositionAndRotationInternal(motion.middle - turn * turned.GetShape()->GetCenterOfMass(), turn, false);
}

Motion readMotion(Body& body, const JPH::Body& real) {
	const State& s = state();
	Motion motion;
	motion.at = s.now - s.accumulator;
	motion.middle = real.GetCenterOfMassPosition();
	motion.velocity = real.GetLinearVelocity();
	motion.spin = real.GetAngularVelocity();
	Vector3 position = toPoint(real.GetPosition());
	motion.turn = real.GetRotation();
	placeOnPivot(body, position, motion.turn);
	JPH::RVec3 origin = toJoltPoint(position);
	const Joint* joint = pivotOf(body);
	if (joint != nullptr && (joint->kind == JointKind::Hinge || body.carrierid >= 0)) {
		motion.middle = origin + motion.turn * joint->offset;
		motion.centre = motion.turn * (real.GetShape()->GetCenterOfMass() - joint->offset);
		motion.velocity = pivotVelocity(*joint);
		if (joint->kind != JointKind::Hinge) {
			motion.spin = spinOnPivot(body, motion.centre, real.GetLinearVelocity() - motion.velocity, motion.spin);
		}
	}
	motion.arm = JPH::Vec3(origin + motion.turn * body.pivot - motion.middle);
	readPull(body, real, motion);
	return motion;
}

/**
 * Whether a body will be shown past where it stops before its next move is due, and would have to come back.
 */
bool overshoots(const Body& body, const Motion& motion) {
	const State& s = state();
	Vector3 way = body.shown.to - body.shown.from;
	float length = glm::length(way);
	if (motion.halt == FLT_MAX || length < Nudge) {
		return false;
	}
	Vector3 next = placeAt(body.shown, std::max(body.nextAt, s.now + 1.0 / double(s.settings.rate)));
	return glm::dot(next - placeAfter(motion, motion.halt), way) > Overshoot * length;
}

float surpriseOf(const Body& body, const Motion& motion) {
	return SurpriseShare * body.syncError + MissedShare * missedBy(body, motion);
}

/**
 * How far a body is, and will be when its next move is due, from where its last one takes it, in shares of
 * what it may be.
 */
float strayed(const Body& body, const Motion& motion) {
	const Motion& seen = body.motion;
	float since = float(motion.at - seen.at);
	float left = std::clamp(float(body.nextAt - state().now), 0.0f, Foresight);
	bool halted = since >= seen.halt;
	JPH::Vec3 velocity = halted ? JPH::Vec3::sZero() : seen.velocity + seen.pull * since;
	JPH::Vec3 gained = motion.velocity - velocity;
	if (seen.held) {
		gained.SetZ(0.0f);
	}
	float off = JPH::Vec3(motion.middle - middleAfter(seen, since)).Length() + gained.Length() * left;
	if (motion.spin.Length() <= fastestSpin(body) && turnsOnItsWay(body)) {
		JPH::Vec3 spin = halted ? JPH::Vec3::sZero() : seen.spin + seen.twist * since;
		JPH::Vec3 turning = motion.spin - spin;
		if (seen.held && !body.round) {
			turning = JPH::Vec3(0.0f, 0.0f, turning.GetZ());
		}
		float turned = angleBetween(motion.turn, turnAfter(seen, since)) + turning.Length() * left;
		off = std::max(off, (turned - TurnSlack * motion.spin.Length()) * body.lever);
	}
	float strays = off / surpriseOf(body, motion);
	return overshoots(body, motion) ? std::max(strays, 1.0f) : strays;
}

/**
 * How far off a body whose next move is late is seen, in the same shares. It stands once its last one is over, however
 * well that was worked out.
 */
float seenOff(const Body& body, const Motion& motion) {
	return glm::distance(placeNow(body.shown), placeAfter(motion, float(state().now - motion.at))) / surpriseOf(body, motion);
}

/**
 * Whether a body is deeper than that in something.
 */
bool isInside(const Body& body, float depth) {
	const State& s = state();
	const JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	JPH::ClosestHitCollisionCollector<JPH::CollideShapeCollector> deepest;
	s.system->GetNarrowPhaseQuery().CollideShape(bodies.GetShape(body.id), JPH::Vec3::sReplicate(1.0f), bodies.GetCenterOfMassTransform(body.id), {}, bodies.GetCenterOfMassPosition(body.id), deepest, {}, {}, QueryFilter(body.world, metBy(body), body.interior, body.id));
	return deepest.HadHit() && deepest.mHit.mPenetrationDepth > depth;
}

/**
 * What was fast enough may be inside of what it met in the last step, before the simulation takes it back
 * out in the next, so what nothing hit is followed from a step ago, and `seconds` may be negative. When it is
 * inside of nothing it only passed over an edge there, and what it is on its way out of it meets no more. What
 * turns is looked at again as it is turned when it gets there, for a corner of it may be the first to, and does
 * not meet what that corner only grazes as it goes up again.
 */
Meeting nextMeeting(const Body& body, const Motion& motion, float seconds) {
	const State& s = state();
	const JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	Meeting meeting;
	meeting.seconds = holderStops(slotOf(body));
	JPH::Vec3 way = JPH::Vec3(middleAfter(motion, seconds) - motion.middle) + turnedAfter(motion, seconds) * motion.centre - motion.centre;
	if (way.IsNearZero()) {
		return meeting;
	}
	JPH::Vec3 goes = motion.velocity + motion.spin.Cross(motion.centre);
	float ago = motion.struck ? 0.0f : 1.0f / s.settings.rate;
	JPH::Vec3 came = goes * ago;
	JPH::RefConst<JPH::Shape> shape = bodies.GetShape(body.id);
	JPH::RVec3 centre = motion.middle + motion.centre;
	Meeting stopped = meeting;
	JPH::Quat turn = turnAfter(motion, -ago);
	for (int looks = 0; looks != 2;) {
		JPH::RMat44 from = JPH::RMat44::sRotationTranslation(turn, centre - came - turn * shape->GetCenterOfMass());
		FirstImpact impact = castShape(shape, from, way + came, QueryFilter(body.world, metBy(body), body.interior, body.id), {}, &motion);
		if (impact.share >= 1.0f) {
			break;
		}
		float gap = impact.into.Dot(way + came) * impact.share - impact.into.Dot(came);
		float pace = impact.into.Dot(goes - bodies.GetPointVelocity(impact.met, impact.point));
		if (gap < 0.0f && (pace <= 0.0f || !isInside(body, -0.5f * gap))) {
			came = JPH::Vec3::sZero();
			turn = motion.turn;
			continue;
		}
		float pull = impact.into.Dot(motion.pull + motion.twist.Cross(motion.centre) + motion.spin.Cross(motion.spin.Cross(motion.centre)));
		float square = pace * pace + 2.0f * pull * gap;
		float fastest = square >= 0.0f ? pace + std::sqrt(square) : gap < 0.0f ? pace : 0.0f;
		float reaches = fastest > 0.0f ? std::max(2.0f * gap / fastest, -ago) : FLT_MAX;
		if (reaches >= stopped.seconds) {
			break;
		}
		JPH::Vec3 gone = (way + came) * impact.share;
		meeting = { reaches, impact.into, impact.met, JPH::Vec3(impact.point - impact.base) - gone, {} };
		for (const JPH::Vec3& corner : impact.corners) {
			if (impact.into.Dot(corner - gone - meeting.arm) > -Touch) {
				meeting.corners.push_back(corner - gone);
			}
		}
		JPH::Quat arrives = turnAfter(motion, reaches);
		if (body.round || angleBetween(turn, arrives) * body.reach <= Touch) {
			break;
		}
		turn = arrives;
		++looks;
	}
	if (meeting.with.IsInvalid()) {
		return meeting;
	}
	JPH::Vec3 turns = motion.spin + motion.twist * meeting.seconds;
	float closes = meeting.into.Dot(goes + turns.Cross(meeting.arm) - bodies.GetPointVelocity(meeting.with, centre + meeting.arm));
	return closes > GrazeCosine * goes.Length() ? meeting : stopped;
}

/**
 * When what turns comes down on another of its edges, if it does within `seconds`. A sweep along its way does not
 * see that, as it is on the ground already with the one it turns about, so it is let down from above as it is
 * turned by then. What went into the ground in the last step came down before. It does not come down on what comes
 * at it, as a car that drives into it does.
 */
Meeting nextLanding(const Body& body, const Motion& motion, float seconds) {
	Meeting landing;
	float falls = motion.spin.Length() * body.reach * seconds;
	if (body.round || falls <= Sunk + Touch) {
		return landing;
	}
	const State& s = state();
	const JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	JPH::RVec3 middle = middleAfter(motion, seconds) + turnedAfter(motion, seconds) * motion.centre;
	float fallen = float(motion.middle.GetZ() + motion.centre.GetZ() - middle.GetZ());
	JPH::Vec3 above(0.0f, 0.0f, std::max(fallen, 0.0f) + std::min(falls, 2.0f * body.reach) + MostSunk);
	JPH::Quat turn = turnAfter(motion, seconds);
	JPH::RefConst<JPH::Shape> shape = bodies.GetShape(body.id);
	JPH::RMat44 from = JPH::RMat44::sRotationTranslation(turn, middle + above - turn * shape->GetCenterOfMass());
	FirstImpact impact = castShape(shape, from, -above, QueryFilter(body.world, metBy(body) & ~CollidePlayers, body.interior, body.id), {}, nullptr, true);
	if (impact.share >= 1.0f) {
		return landing;
	}
	JPH::Quat back = turn.Conjugated();
	JPH::Vec3 arm = back * JPH::Vec3(impact.point - (middle + above * (1.0f - impact.share)));
	JPH::Vec3 other = bodies.GetPointVelocity(impact.met, impact.point);
	auto sinks = [&](JPH::Vec3Arg corner, float after) {
		JPH::RVec3 at = middleAfter(motion, after) + turnedAfter(motion, after) * motion.centre + turnAfter(motion, after) * corner;
		return impact.into.Dot(JPH::Vec3(at - impact.point) - other * after);
	};
	float before = -1.0f / s.settings.rate;
	float after = seconds;
	if (sinks(arm, after) <= Sunk) {
		return landing;
	}
	for (int look = 0; look != LandingLooks; ++look) {
		float between = 0.5f * (before + after);
		(sinks(arm, between) > 0.0f ? after : before) = between;
	}
	JPH::Quat lies = turnAfter(motion, after);
	JPH::Vec3 edge = lies * arm;
	JPH::Vec3 goes = motion.velocity + motion.pull * after + (motion.spin + motion.twist * after).Cross(edge);
	if (std::min(impact.into.Dot(goes), impact.into.Dot(goes - other)) <= StrikeSpeed) {
		return landing;
	}
	landing = { after, impact.into, impact.met, edge, {} };
	JPH::CollideShapeResult::Face face;
	shape->GetSupportingFace(impact.part, lies.Conjugated() * -impact.into, JPH::Vec3::sReplicate(1.0f), JPH::Mat44::sIdentity(), face);
	for (const JPH::Vec3& corner : face) {
		if (sinks(corner, after + LandsWithin) > 0.0f) {
			landing.corners.push_back(lies * corner);
		}
	}
	return landing;
}

/**
 * How a body goes on from what it meets, which takes what of its pace goes into it and turns it the more, and slows
 * it down the less, the farther from its middle it is. What is loose gives way, unless it is what the body lands on.
 */
Onward goOn(const Body& body, const Motion& motion, const Meeting& meeting) {
	const State& s = state();
	const JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	const JPH::BodyLockInterface& found = s.system->GetBodyLockInterfaceNoLock();
	const JPH::Body& real = *found.TryGetBody(body.id);
	const JPH::MotionProperties& properties = *real.GetMotionProperties();
	const JPH::Body& with = *found.TryGetBody(meeting.with);
	const bool ped = kindOf(with.GetUserData()) == Kind::Player;
	const bool pushed = ped && pushes(with, real, -meeting.into);
	const float lighter = pushed ? 1.0f / PushedMass : 1.0f;
	const JPH::MotionProperties* yields = with.IsDynamic() && meeting.into.GetZ() > -Landing && ped == pushed ? with.GetMotionProperties() : nullptr;
	JPH::Quat turn = turnAfter(motion, meeting.seconds);
	Onward onward = { motion.velocity + motion.pull * meeting.seconds, motion.spin + motion.twist * meeting.seconds };
	Onward other = { with.GetLinearVelocity(), with.GetAngularVelocity() };
	JPH::Vec3 apart(middleAfter(motion, meeting.seconds) - with.GetCenterOfMassPosition());
	auto goesThere = [&](JPH::Vec3Arg arm) { return onward.velocity + onward.spin.Cross(arm) - other.velocity - other.spin.Cross(apart + arm); };
	auto brake = [&](JPH::Vec3Arg arm, JPH::Vec3Arg way, float least, float most) {
		JPH::Vec3 turns = lighter * properties.MultiplyWorldSpaceInverseInertiaByVector(turn, arm.Cross(way));
		float gives = lighter * properties.GetInverseMass() + turns.Cross(arm).Dot(way);
		JPH::Vec3 turnsOther = JPH::Vec3::sZero();
		if (yields != nullptr) {
			turnsOther = yields->MultiplyWorldSpaceInverseInertiaByVector(with.GetRotation(), (apart + arm).Cross(way));
			gives += yields->GetInverseMass() + turnsOther.Cross(apart + arm).Dot(way);
		}
		float push = std::clamp(way.Dot(goesThere(arm)) / gives, least, most);
		onward.velocity -= way * (push * lighter * properties.GetInverseMass());
		onward.spin -= turns * push;
		if (yields != nullptr) {
			other.velocity += way * (push * yields->GetInverseMass());
			other.spin += turnsOther * push;
		}
		return push;
	};
	JPH::CollideShapeResult::Face corners = meeting.corners;
	if (corners.empty()) {
		corners.push_back(meeting.arm);
	}
	const float rubs = std::sqrt(bodies.GetFriction(body.id) * bodies.GetFriction(meeting.with));
	std::array<float, JPH::CollideShapeResult::Face::Capacity> pressed = {};
	float pressing = 0.0f;
	float rubbed = 0.0f;
	for (int round = 0; round != StandRounds; ++round) {
		for (JPH::uint i = 0; i != corners.size(); ++i) {
			float push = brake(corners[i], meeting.into, -pressed[i], FLT_MAX);
			pressed[i] += push;
			pressing += push;
		}
		JPH::Vec3 slides = goesThere(meeting.arm);
		slides -= meeting.into * meeting.into.Dot(slides);
		if (slides.Length() > StillSpeed) {
			rubbed += brake(meeting.arm, slides.Normalized(), 0.0f, std::max(rubs * pressing - rubbed, 0.0f));
		}
	}
	return onward;
}

/**
 * Takes a body out of the ground it landed in, and has what only hops go along it.
 */
void hold(const Body& body, Motion& motion) {
	const Motion& last = body.motion;
	JPH::Vec3 rocks = motion.spin - last.under * last.under.Dot(motion.spin);
	if (last.held && std::abs(last.under.Dot(motion.velocity)) < StillSpeed && std::abs(last.under.Dot(motion.pull)) < StillPull && (body.round || rocks.Length() * body.reach < StillSpeed)) {
		motion.held = true;
		motion.stays = last.stays;
		motion.under = last.under;
		return;
	}
	const JPH::BodyInterface& bodies = state().system->GetBodyInterfaceNoLock();
	JPH::RMat44 from = bodies.GetWorldTransform(body.id);
	from.SetTranslation(from.GetTranslation() + JPH::Vec3(0.0f, 0.0f, MostSunk));
	JPH::RefConst<JPH::Shape> shape = bodies.GetShape(body.id);
	FirstImpact impact = castShape(shape, from, JPH::Vec3(0.0f, 0.0f, -MostSunk - HopHeight), QueryFilter(body.world, metBy(body), body.interior, body.id), {}, nullptr, true);
	if (impact.share >= 1.0f) {
		return;
	}
	float sunk = MostSunk - impact.share * (MostSunk + HopHeight);
	motion.middle += JPH::Vec3(0.0f, 0.0f, std::max(sunk - Sunk, 0.0f));
	motion.under = impact.into;
	// What it lies on may go too, as a car does.
	float speed = impact.into.Dot(motion.velocity - bodies.GetPointVelocity(impact.met, impact.point));
	JPH::Vec3 turns = impact.into * impact.into.Dot(motion.spin);
	if (motion.flies && std::abs(speed) <= HopSpeed) {
		motion.pull -= impact.into * impact.into.Dot(motion.pull);
	}
	if (std::abs(speed) > HopSpeed || (!body.round && (motion.spin - turns).Length() * body.reach > HopSpeed)) {
		return;
	}
	motion.velocity -= impact.into * speed;
	motion.pull -= impact.into * impact.into.Dot(motion.pull);
	if (!body.round) {
		motion.spin = turns;
		motion.twist = impact.into * impact.into.Dot(motion.twist);
	}
	motion.held = true;
	motion.stays = !body.round || impact.into.GetZ() < -Level;
}

/**
 * What the client should turn to in a move of `seconds`, when it shows `shown` and the body is `real`.
 */
JPH::Quat turnShown(JPH::QuatArg shown, JPH::Quat real, JPH::Vec3 spin, float fastest, float seconds) {
	float speed = spin.Length();
	if (speed > fastest) {
		JPH::Quat behind = real * shown.Conjugated();
		real = behind * behind.GetTwist(spin / speed).Conjugated() * shown;
		spin *= fastest / speed;
		speed = fastest;
	}
	float room = (LargestTurn - speed * seconds) / angleBetween(shown, real);
	return (turnBy(spin, seconds) * (room < 1.0f ? shown.SLERP(real, room) : real)).Normalized();
}

/**
 * How far ahead of the place of an object its turn has to aim to be right on average. The game turns it a
 * frame behind its place, and not at all in the first frame of a move.
 */
float turnAhead(float seconds, float every, float frame) {
	return frame * (seconds / std::max(every - frame, frame) + 0.5f);
}

/**
 * How much less often moves of what is at a place may come, by how far the nearest player is.
 */
float farness(Vector3 place) {
	float nearest = FLT_MAX;
	for (const Watcher& watcher : state().watchers) {
		nearest = std::min(nearest, glm::distance(watcher.position, place));
	}
	return nearest == FLT_MAX ? 1.0f : std::clamp(nearest / NearView, 1.0f, FarSlack);
}

/**
 * Works out the next move of a body that moves or turns. `load` is how many times too many moves there
 * would be otherwise.
 */
Plan planMove(Body& body, Motion& motion, float load) {
	const State& s = state();
	const float step = 1.0f / s.settings.rate;
	const bool tethered = hangs(body);
	// What is carried is drawn a frame after what it hangs from.
	const float lag = float(s.now - motion.at) + (body.carrierid >= 0 && pivotOf(body) != nullptr ? body.frame : 0.0f);
	if (!tethered) {
		hold(body, motion);
	}
	const float slack = load * farness(toPoint(motion.middle));
	const float room = LargestTurn / std::clamp(motion.spin.Length(), 0.001f, fastestSpin(body)) - ClientLag;
	const float longest = std::max(std::min({ s.settings.syncHorizon * slack, LongestMove, room }), 3.0f * step);
	float lead = std::min(Lead, LeadShare * longest);
	float every = longest - lead;
	if (!tethered) {
		lead = std::max(lead, std::min(LostLead, room - every));
	}
	float end = every + lead;
	float now = lag;
	float past = 0.0f;
	Onward onward = { JPH::Vec3::sZero(), JPH::Vec3::sZero() };
	JPH::Vec3 into = JPH::Vec3::sZero();
	bool exact = false;
	bool halts = false;
	bool meets = false;
	float sag = tethered ? SwingShare * body.syncError : PathShare * body.syncError + MissedShare * missedBy(body, motion);
	float straight = lag + every;
	JPH::Vec3 average;
	if (foreseeHinge(body, sag, straight, average, exact)) {
		float gone = std::max(straight, lag + step);
		if (exact) {
			average *= straight / gone;
		}
		motion.twist = (average - motion.spin) * (2.0f / (gone + step));
		every = gone - lag;
		end = exact ? every : every + lead;
	} else {
		bool tied = !motion.centre.IsNearZero();
		JPH::Vec3 pull = motion.pull + motion.spin.Cross(motion.spin.Cross(motion.arm));
		float speed = motion.velocity.Length();
		float along = speed > StillSpeed ? std::abs(pull.Dot(motion.velocity)) / speed : 0.0f;
		float across = std::sqrt(std::max(pull.LengthSq() - along * along, 0.0f));
		auto lasts = [sag, slack](float bend) {
			return std::sqrt(8.0f * sag / std::max(bend, 0.001f)) * slack;
		};
		float bends = lasts(std::max(across, tied ? motion.twist.Length() * body.lever : 0.0f));
		float changes = std::max(lasts(along), PaceShare * speed / std::max(along, 0.001f));
		every = std::max(std::min({ every, motion.gains, bends, changes }), 2.0f * step);
		const bool jolted = motion.struck && tethered;
		if (jolted) {
			every = step;
		}
		end = every + lead;
		float halt = std::max(motion.halt - lag, step);
		float slides = LastGather * std::max(motion.velocity.Length(), body.round ? 0.0f : motion.spin.Length() * body.reach);
		if (halt <= LastMove * every || (motion.stays && halt <= LastGather && slides < mostOff(body.shown))) {
			every = halt;
			end = halt;
			exact = true;
			halts = true;
		}
		if (!exact && motion.halt < FLT_MAX) {
			// A client may be ahead, and would show it go past where it stops and come back.
			Vector3 start = placeAfter(motion, lag);
			float way = glm::distance(start, placeAfter(motion, lag + every));
			float whole = glm::distance(start, placeAfter(motion, motion.halt));
			end = std::clamp(every * whole / std::max(way, Nudge), every, end);
		}
		Meeting meeting = nextMeeting(body, motion, lag + end);
		Meeting landing = nextLanding(body, motion, std::min(lag + std::min(every + LooksPast, end), meeting.seconds));
		if (landing.seconds < meeting.seconds) {
			meeting = landing;
		}
		// What hangs would be seen to stop short, and back, at each edge that it scrapes or that pushes it.
		if (meeting.seconds < lag + end && !jolted) {
			halts = false;
			meets = true;
			uint64_t met = meeting.with.IsInvalid() ? 0 : recalledData(meeting.with);
			if (kindOf(met) == Kind::Vehicle && s.system->GetBodyInterfaceNoLock().GetLinearVelocity(meeting.with).Length() >= outrunsFrom(s.vehicleDrivers[size_t(indexOf(met))])) {
				standAside(body, true);
			}
			now = std::min(lag, meeting.seconds);
			end = meeting.seconds - now;
			exact = every >= end;
			if (exact) {
				// What hangs stops at what it met, or its rope would leave its place.
				if (!tethered && !meeting.into.IsNearZero()) {
					onward = goOn(body, motion, meeting);
				} else if (body.ropes == 0 || (!tied && meeting.into.IsNearZero())) {
					JPH::Vec3 along = motion.velocity + motion.pull * meeting.seconds;
					onward = { along - meeting.into * std::max(meeting.into.Dot(along), 0.0f), motion.spin };
				}
				// What it bounces off would send it into the ground.
				onward.velocity -= motion.under * std::max(motion.under.Dot(onward.velocity), 0.0f);
				into = meeting.into;
				every = end;
				past = std::max(Reaction, lag + step - meeting.seconds);
				if (onward.velocity.Length() > StillSpeed) {
					float changed = std::max((onward.velocity - motion.velocity).Length(), (onward.spin - motion.spin).Length() * body.lever);
					past = std::max(past, std::min(CornerShare * body.syncError / std::max(changed, 0.001f), lead));
				}
				if (!tethered && past > step) {
					// It may come down again before that.
					Motion after = motion;
					after.middle = middleAfter(motion, meeting.seconds);
					after.turn = turnAfter(motion, meeting.seconds);
					after.velocity = onward.velocity;
					after.spin = onward.spin;
					after.pull = after.twist = JPH::Vec3::sZero();
					after.halt = FLT_MAX;
					after.struck = true;
					float again = std::min(nextMeeting(body, after, past).seconds, past);
					past = std::max(std::min(nextLanding(body, after, again).seconds, again), step);
				}
			}
		}
	}
	if (motion.struck && !tethered) {
		motion.spin *= StruckSpin;
	}
	JPH::Vec3 spin = motion.spin + motion.twist * (now + 0.5f * every);
	Vector3 from = placeAfter(motion, now);
	auto goneOn = [&onward](float seconds) { return Vector3(onward.velocity.GetX(), onward.velocity.GetY(), onward.velocity.GetZ()) * seconds; };
	Vector3 shown = placeNow(body.shown);
	JPH::Quat turned = turnNow(ofCopies(body.shown));
	Plan plan;
	plan.from = from + goneOn(lag - now);
	plan.turnedFrom = turnAfter(motion, now);
	plan.target = every > 0.0f ? from + (placeAfter(motion, now + every) - from) * (end / every) : from;
	plan.target += goneOn(past);
	plan.seconds = std::max(now + end + past - lag, step);
	plan.every = past > 0.0f ? end + step : every;
	if (meets && end > 4.0f * step) {
		plan.every = std::min(plan.every, SecondLook * end);
	}
	float keeps = halts ? 0.0f : std::max(1.0f - plan.seconds / CatchUp, 0.0f);
	Vector3 behind = plan.from - shown;
	plan.halts = halts;
	JPH::Vec3 ahead(-keeps * JPH::Vec3(behind.x, behind.y, behind.z));
	if (exact && meets && !tethered) {
		// It gets to what it meets at its pace, as one late there would be seen to slow down short of it.
		JPH::Vec3 goes = motion.velocity + motion.pull * now;
		float late = std::clamp(-goes.Dot(ahead) / std::max(goes.LengthSq(), 0.001f), 0.0f, CatchUp);
		float spared = std::clamp(past + late - step - Reaction, 0.0f, std::min(past, late));
		ahead += goes * late;
		plan.target -= goneOn(spared);
		plan.seconds += late - spared;
	}
	// What is ahead of its body must not be shown inside of what that meets, nor of what it lies on.
	ahead -= into * std::max(into.Dot(ahead), 0.0f);
	ahead -= motion.under * std::max(motion.under.Dot(ahead), 0.0f);
	plan.target += Vector3(ahead.GetX(), ahead.GetY(), ahead.GetZ());
	Vector3 way = plan.target - shown;
	float whole = glm::length(way);
	float soon = std::max(CatchUp, plan.every);
	if (halts) {
		// It gets there no faster than it goes, and slowly back if it was shown past it.
		Vector3 goes(motion.velocity.GetX(), motion.velocity.GetY(), motion.velocity.GetZ());
		float pace = glm::dot(way, goes) > 0.0f ? std::max(glm::length(goes), StillSpeed) : GatherSpeed;
		plan.off = motion.stays ? mostOff(body.shown) : 0.0f;
		plan.seconds = std::max(plan.seconds, std::min((whole + plan.off) / pace, LastGather));
		plan.every = plan.seconds;
	} else if (plan.seconds > soon && whole > Nudge) {
		// It is to be back on its body long before the move ends, and to end no farther than that.
		float faster = 1.0f + glm::dot(behind, way) / (whole * whole) * (plan.seconds / soon - 1.0f);
		if (faster > 1.0f) {
			plan.seconds /= faster;
		} else {
			plan.target = shown + way * std::max(faster, SlowestWait);
		}
	}
	if (spin.Length() * body.reach > StillSpeed && glm::distance(Vector2(shown), Vector2(plan.target)) < CrawlSpeed * plan.seconds) {
		plan.target.x = shown.x;
		plan.target.y = shown.y;
	}
	bool travels = glm::distance(shown, plan.target) >= Nudge;
	float reached = exact ? end + past : plan.seconds + (travels ? turnAhead(plan.seconds, every, body.frame) : 0.0f);
	if (past > 0.0f) {
		spin = (spin * end + onward.spin * past) / reached;
	}
	plan.turn = turnShown(turned, plan.turnedFrom, spin, fastestSpin(body), reached);
	if (keeps > 0.0f) {
		plan.turn = (JPH::Quat::sIdentity().SLERP(turned * plan.turnedFrom.Conjugated(), keeps) * plan.turn).Normalized();
	}
	return plan;
}

/**
 * The server takes an angle of -1000 degrees or less for no turn at all, so the laps never add up to it.
 */
float nearestAngle(float angle, float previous) {
	float nearest = angle + 360.0f * std::round((previous - angle) / 360.0f);
	return std::abs(nearest) <= MostLaps ? nearest : angle;
}

/**
 * A move that covers no distance takes no time on the client, so what only turns also goes up or down.
 */
float nudged(float client, float target) {
	return client + (client > target ? -Nudge : Nudge);
}

/**
 * The server leaves what a carrier takes along where it was, so it is told where that rests, for scripts to
 * find it there.
 */
void tellRest(const Body& body, Vector3 position, Vector3 rotation) {
	if (body.carrierid < 0) {
		return;
	}
	JPH::Vec3 pivot = toJolt(rotation) * body.pivot;
	position -= Vector3(pivot.GetX(), pivot.GetY(), pivot.GetZ());
	if (body.sync == Sync::Script) {
		moveStreamed(body, body.objectid, position, 0.0f, rotation, 0.0f);
	} else {
		host::placeObject(body.objectid, position, rotation);
	}
	state().updates += 2;
}

void earnMoves() {
	State& s = state();
	double rate = double(s.settings.maxUpdates);
	double earned = s.budget + rate * std::max(s.now - s.syncedAt, 0.0);
	s.budget = std::min(earned, rate * BurstTime);
	s.spared = std::min(s.spared + earned - s.budget, rate * SparedTime);
	s.syncedAt = s.now;
}

void payMove(const Body& body) {
	State& s = state();
	(rankOf(body) == Rank::First && s.spared >= 1.0 ? s.spared : s.budget) -= 1.0;
}

void place(Body& body, Vector3 position, Vector3 rotation) {
	State& s = state();
	if (body.sync == Sync::Object) {
		int objectid = moverOf(body);
		if (!host::objectExists(objectid)) {
			return;
		}
		uniteViews(body);
		if (body.adrift || host::objectMoving(objectid)) {
			host::stopObject(objectid);
			++s.updates;
		}
		if (body.light && angleBetween(toJolt(rotation), body.shown.heading) > restTurn(body)) {
			restShown(body, position, rotation);
			holdAnew(body, true);
		} else {
			host::placeObject(objectid, position, turnOfMover(body, rotation));
		}
		s.updates += 2;
		tellRest(body, position, rotation);
	} else if (body.sync == Sync::Script) {
		uniteViews(body);
		if (body.light && angleBetween(toJolt(rotation), body.shown.heading) > restTurn(body)) {
			restShown(body, position, rotation);
			holdAnew(body, true);
		} else {
			moveStreamed(body, moverOf(body), position, 0.0f, turnOfMover(body, rotation), 0.0f);
		}
		body.adrift = false;
		++s.updates;
		tellRest(body, position, rotation);
	}
	restShown(body, position, rotation);
}

/**
 * Moves a body for who is told at once, and keeps the move for the others.
 */
void moveOn(Body& body, const Plan& plan) {
	State& s = state();
	move(body, body.shown, plan.target, plan.seconds, plan.turn, plan.off);
	if (body.echo != nullptr) {
		body.echo->words.push_back({ s.now, s.now + plan.seconds, plan.target, plan.turn, plan.off, plan.from, plan.turnedFrom });
	}
	++s.updates;
	payMove(body);
}

bool turnedAs(const Body& body, JPH::QuatArg shown, JPH::QuatArg turn) {
	return angleBetween(shown, turn) <= restTurn(body) || !turnsOnItsWay(body);
}

Plan staying(Vector3 place, JPH::QuatArg turn, float seconds = StillMoveTime, float off = 0.0f) {
	return { place, turn, place, turn, seconds, seconds, off };
}

float gatherTime(float off) {
	return std::clamp(off / GatherSpeed, StillMoveTime, LongestGather);
}

/**
 * Brings who shows a body `off` its way to where it stands.
 */
void gather(Body& body, Vector3 place, JPH::QuatArg turn, float off) {
	JPH::Quat shown = turnNow(ofCopies(body.shown));
	JPH::Quat turned = shown.SLERP(turn, std::min(GatherTurn / std::max(angleBetween(shown, turn), 0.001f), 1.0f)).Normalized();
	float seconds = gatherTime(glm::distance(placeNow(body.shown), place) + off);
	body.nextAt = state().now + seconds;
	moveOn(body, staying(place, turned, seconds, off));
}

/**
 * Where the place of a body its moves are of is, and how it is turned.
 */
Vector3 realPlace(const Body& body, JPH::Quat& turn) {
	const JPH::BodyInterface& bodies = state().system->GetBodyInterfaceNoLock();
	Vector3 position = toPoint(bodies.GetPosition(body.id));
	turn = bodies.GetRotation(body.id);
	placeOnPivot(body, position, turn);
	JPH::Vec3 pivot = turn * body.pivot;
	return position + Vector3(pivot.GetX(), pivot.GetY(), pivot.GetZ());
}

void tellNextRest() {
	State& s = state();
	if (s.untold.empty() || s.budget < 1.0) {
		return;
	}
	Rest rest = s.untold.front();
	s.untold.pop_front();
	const Body* body = findBody(rest.phys);
	if (body == nullptr || body->id != rest.id || body->carrierid < 0 || s.system->GetBodyInterfaceNoLock().IsActive(body->id)) {
		return;
	}
	JPH::Quat turn;
	Vector3 place = realPlace(*body, turn);
	tellRest(*body, place, toEuler(turn));
	s.budget -= 2.0;
}

/**
 * With what the moves leave, which players see. While they take everything one goes before them in each step.
 */
void tellRests() {
	State& s = state();
	while (!s.untold.empty() && s.budget > double(s.settings.maxUpdates) * BurstTime / 2.0) {
		tellNextRest();
	}
}

/**
 * Tells the next word of a body that sleeps, and whether another one is to follow.
 */
bool comeToRest(Body& body) {
	JPH::Quat turn;
	Vector3 rest = realPlace(body, turn);
	float off = mostOff(body.shown);
	if (off > Nudge) {
		gather(body, rest, turn, off);
		return true;
	}
	if (body.shown.gathers || glm::distance(body.shown.to, rest) >= Nudge || !turnedAs(body, body.shown.copies.heading, turn)) {
		moveOn(body, staying(rest, turn));
	}
	return false;
}

bool gameThrows(int modelid) {
	if (!gameMoves(modelid)) {
		return false;
	}
	const Dynamics& dynamics = findModel(modelid)->dynamics;
	return dynamics.uprootLimit <= 0.0f && dynamics.damageMultiplier < UnharmedMultiplier && dynamics.damageEffect < BreakableEffect;
}

void rememberShot(int index, const Body& body) {
	State& s = state();
	if (body.carrierid < 0 && std::none_of(s.shots.begin(), s.shots.end(), [&](const Shot& shot) { return shot.id == body.id; })) {
		s.shots.push_back({ index, body.id, s.now });
	}
}

}

float Move::toldSpeed(float behind) const {
	float goes = speed();
	float hurries = 2.0f * Hurry * behind;
	return goes * behind <= LeastBehind ? goes : (std::sqrt(1.0f + 2.0f * hurries * goes) - 1.0f) / hurries;
}

JPH::Quat turnBy(JPH::Vec3Arg spin, float seconds) {
	float speed = spin.Length();
	return speed > 0.001f ? JPH::Quat::sRotation(spin / speed, speed * seconds) : JPH::Quat::sIdentity();
}

Vector3 placeAt(const Shown& shown, double at) {
	double elapsed = at - shown.sentAt;
	return elapsed >= shown.duration ? shown.to : shown.from + (shown.to - shown.from) * float(std::max(elapsed, 0.0) / shown.duration);
}

Vector3 placeNow(const Shown& shown) {
	return placeAt(shown, state().now);
}

JPH::Quat turnAt(const Shown& shown, double at) {
	double elapsed = at - shown.sentAt;
	double turning = std::max(shown.placed ? elapsed : elapsed - shown.frame, 0.0);
	return elapsed >= shown.duration ? shown.heading : shown.turnedFrom.SLERP(shown.heading, float(turning / shown.duration));
}

JPH::Quat turnNow(const Shown& shown) {
	return turnAt(shown, state().now);
}

bool stands(const Shown& shown) {
	return state().now >= shown.sentAt + shown.duration;
}

float mostOff(const Shown& shown) {
	if (shown.gathers) {
		return shown.unsure * std::max(1.0f - float((state().now - shown.sentAt) / shown.duration), 0.0f);
	}
	return shown.fastest * Uneven + shown.unsure;
}

Vector3 anglesOf(const Shown& shown, JPH::QuatArg turn) {
	Vector3 angles = toEuler(turn);
	return Vector3(nearestAngle(angles.x, shown.rotation.x), nearestAngle(angles.y, shown.rotation.y), nearestAngle(angles.z, shown.rotation.z));
}

Shown ofCopies(const Shown& shown) {
	Shown copies = shown;
	copies.rotation = shown.copies.rotation;
	copies.turnedFrom = shown.copies.turnedFrom;
	copies.heading = shown.copies.heading;
	return copies;
}

Shown standing(Vector3 place, Vector3 rotation) {
	Shown shown;
	shown.from = place;
	shown.to = place;
	shown.rotation = rotation;
	shown.heading = toJolt(rotation);
	shown.turnedFrom = shown.heading;
	shown.copies = { rotation, shown.heading, shown.heading };
	shown.sentAt = state().now;
	return shown;
}

void restShown(Body& body, Vector3 place, Vector3 rotation) {
	body.shown = standing(place, rotation);
	body.nextAt = state().now;
	body.every = 0.0f;
}

bool isFollowed(const Body& body) {
	return body.every > 0.0f && body.every <= LostLead && !body.halts;
}

void move(Body& body, Shown& shown, Vector3 target, float seconds, JPH::QuatArg turn, float off) {
	Shown next;
	next.from = placeNow(shown);
	Shown copies = ofCopies(shown);
	next.copies.turnedFrom = turnNow(copies);
	next.copies.rotation = anglesOf(copies, turn);
	next.copies.heading = toJolt(next.copies.rotation);
	next.turnedFrom = turnNow(shown);
	next.rotation = body.light ? shown.rotation : anglesOf(shown, turn);
	next.heading = toJolt(next.rotation);
	next.sentAt = state().now;
	next.duration = seconds;
	next.frame = body.frame;
	float way = glm::distance(next.from, target);
	bool still = way < Nudge;
	bool leaps = showsTurn(body) && turnsOnItsWay(body) && way < shown.fastest * LeapTime && angleBetween(next.copies.turnedFrom, next.copies.heading) * body.lever > LeapTurn * way;
	if (still) {
		target.z = nudged(next.from.z, target.z);
	}
	next.to = target;
	float behind = mostOff(shown);
	next.gathers = off > 0.0f;
	next.placed = !next.gathers && (still || leaps || (shown.gathers && behind < Nudge));
	// The game turns an object by the way it had gone a frame before, so not at all in the first one.
	next.fleeting = isFollowed(body);
	Move told{ next.from, target, next.rotation, seconds, next.placed ? std::min(body.frame / seconds, 1.0f) : 0.0f, off, next.fleeting, false, next.copies.rotation };
	if (next.fleeting && &shown == &body.shown && next.sentAt < body.brushedUntil && next.sentAt >= body.anewAt + AnewEvery) {
		told.anew = true;
		body.anewAt = next.sentAt;
	}
	next.fastest = next.gathers ? 0.0f : std::max(told.speed(), next.placed ? 0.0f : shown.fastest);
	float hurries = shown.pace() * UsualFrame > LeastBehind ? Hurry * FrameSlack * shown.pace() : 0.0f;
	if (next.gathers) {
		next.unsure = off;
	} else if (!next.placed) {
		next.unsure = shown.gathers ? behind : shown.unsure + hurries * glm::distance(shown.from, next.from);
	}
	if (body.sync != Sync::None) {
		tellMove(body, shown, told);
	}
	shown = next;
}

float moveOwn(Body& body, Shown& shown, float load, float pace) {
	Motion motion = body.motion;
	std::swap(body.shown, shown);
	Plan plan = planMove(body, motion, load);
	std::swap(body.shown, shown);
	float seconds = std::max(plan.seconds, glm::distance(placeNow(shown), plan.from) / pace);
	move(body, shown, plan.target, seconds, plan.turn, plan.off);
	return plan.every;
}

void syncBodies() {
	State& s = state();
	JPH::BodyIDVector active;
	s.system->GetActiveBodies(JPH::EBodyType::RigidBody, active);
	const JPH::BodyLockInterface& bodies = s.system->GetBodyLockInterfaceNoLock();
	double step = 1.0 / double(s.settings.rate);
	earnMoves();
	tellNextRest();
	double most = double(s.settings.maxUpdates);
	double ofFirst = s.spared < 1.0 ? s.firstDemand : 0.0;
	float loadOfFirst = std::max(float(ofFirst / most), 1.0f);
	float load = std::max(float(s.demand / std::max(most - ofFirst, LeastShare * most)), 1.0f);
	s.demand = s.firstDemand = 0.0;
	std::vector<Due> due;
	for (const JPH::BodyID& id : active) {
		const JPH::Body& real = *bodies.TryGetBody(id);
		Body* body = kindOf(real.GetUserData()) == Kind::Object ? findBody(indexOf(real.GetUserData())) : nullptr;
		if (body == nullptr) {
			continue;
		}
		if (real.GetPosition().GetZ() < s.settings.floor) {
			JPH::BodyInterface& stopped = s.system->GetBodyInterfaceNoLock();
			stopped.SetLinearAndAngularVelocity(id, JPH::Vec3::sZero(), JPH::Vec3::sZero());
			stopped.DeactivateBody(id);
			continue;
		}
		if (body->sync == Sync::None || swingsByItself(*body)) {
			continue;
		}
		Motion motion = readMotion(*body, real);
		bool moving = motion.velocity.Length() > StillSpeed || motion.spin.Length() * body->reach > StillSpeed || motion.pull.Length() > StillPull || motion.twist.Length() * body->lever > StillPull;
		float urgency = strayed(*body, motion);
		if (body->every > 0.0f) {
			(rankOf(*body) == Rank::First ? s.firstDemand : s.demand) += 1.0 / double(body->every);
		}
		if (moving || body->every > 0.0f) {
			float late = float(s.now + 0.5 * step - body->nextAt);
			urgency = late >= 0.0f ? std::max({ urgency, 1.0f + late / Lead, seenOff(*body, motion) }) : urgency;
		} else if (s.now >= body->nextAt) {
			repaint(*body, motion);
			float lag = float(s.now - motion.at);
			bool rests = !body->shown.gathers && glm::distance(body->shown.to, placeAfter(motion, lag)) <= RestSlack && turnedAs(*body, body->shown.copies.heading, motion.turn);
			urgency = rests ? 0.0f : 1.0f;
		}
		bool early = s.now + 0.5 * step < body->nextAt && s.now - body->shown.sentAt < 1.5 * step;
		if (urgency < 1.0f || (urgency < Shock && early)) {
			continue;
		}
		due.push_back({ body, motion, urgency, moving, rankOf(*body) == Rank::First });
	}
	std::sort(due.begin(), due.end(), [](const Due& one, const Due& other) {
		return one.first != other.first ? one.first : one.urgency > other.urgency;
	});
	double burst = double(s.settings.maxUpdates) * BurstTime;
	double kept = std::max(std::min(double(keptShare()) * burst, burst - 1.0) - s.spared, 0.0);
	for (Due& entry : due) {
		if ((entry.first ? std::max(s.budget, s.spared) : s.budget - kept) < 1.0) {
			break;
		}
		Body& body = *entry.body;
		Motion& motion = entry.motion;
		Plan plan;
		float spread = entry.first ? loadOfFirst : load;
		repaint(body, motion);
		body.frame = frameSeen(body);
		if (entry.moving) {
			plan = planMove(body, motion, spread);
		} else {
			motion.velocity = motion.pull = motion.spin = motion.twist = JPH::Vec3::sZero();
			plan = staying(placeAfter(motion, 0.0f), motion.turn);
		}
		float turning = turnsOnItsWay(body) ? motion.spin.Length() * body.reach : 0.0f;
		float off = mostOff(body.shown);
		bool stays = glm::distance(placeNow(body.shown), plan.target) < Nudge;
		body.motion = motion;
		if ((stays || !entry.moving) && off > Nudge && (body.round || turning * gatherTime(off) < off)) {
			body.every = entry.moving ? gatherTime(off) / spread : 0.0f;
			body.halts = false;
			gather(body, plan.target, plan.turn, off);
			continue;
		}
		body.every = entry.moving ? plan.every / spread : 0.0f;
		body.nextAt = s.now + plan.every;
		body.halts = plan.halts;
		if (stays && !body.shown.gathers && turning <= StillSpeed && turnedAs(body, turnNow(ofCopies(body.shown)), plan.turn)) {
			continue;
		}
		moveOn(body, plan);
	}
}

void syncRest(Body& body) {
	State& s = state();
	if (body.sync == Sync::None || swingsByItself(body)) {
		return;
	}
	body.every = 0.0f;
	if (body.carrierid >= 0) {
		s.untold.push_back({ slotOf(body), body.id });
		tellRests();
	}
	if ((body.shown.gathers && s.now < body.nextAt) || comeToRest(body)) {
		s.resting.push_back({ slotOf(body), body.id });
	}
}

void finishRests() {
	State& s = state();
	earnMoves();
	tellRests();
	const JPH::BodyInterface& bodies = s.system->GetBodyInterfaceNoLock();
	s.resting.erase(std::remove_if(s.resting.begin(), s.resting.end(), [&](const Rest& rest) {
		Body* body = findBody(rest.phys);
		if (body == nullptr || body->id != rest.id || body->sync == Sync::None || bodies.IsActive(body->id)) {
			return true;
		}
		return s.now >= body->nextAt && !comeToRest(*body);
	}), s.resting.end());
}

void syncTeleport(Body& body) {
	JPH::Quat turn;
	Vector3 position = realPlace(body, turn);
	place(body, position, anglesOf(body.shown, turn));
}

void resumeSync(Body& body) {
	JPH::Quat turn;
	realPlace(body, turn);
	restShown(body, placeNow(body.shown), anglesOf(body.shown, turn));
}

float freeWay(const JPH::Shape* shape, JPH::RMat44Arg from, JPH::Vec3Arg way, const JPH::BodyFilter& filter, const JPH::BroadPhaseLayerFilter& layers, JPH::BodyID* met) {
	if (way.IsNearZero()) {
		return 1.0f;
	}
	FirstImpact impact = castShape(shape, from, way, filter, layers, nullptr);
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
	Body* body = findBody(index);
	if (body == nullptr) {
		return;
	}
	harm(*body, bullet);
	if (gameThrows(body->shownModel)) {
		rememberShot(index, *body);
		shootDoor(*body, bullet);
	}
}

void shootObject(int modelid, Vector3 position, const Bullet& bullet) {
	if (!gameMoves(modelid)) {
		return;
	}
	for (int index = 0; index != int(state().bodies.size()); ++index) {
		Body* body = findBody(index);
		if (body == nullptr || body->sync != Sync::Script || glm::distance(body->shown.to, position) >= Nudge) {
			continue;
		}
		harm(*body, bullet);
		if (gameThrows(modelid)) {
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
	auto due = std::partition(s.shots.begin(), s.shots.end(), [&](const Shot& shot) { return s.now < shot.at + ReturnDelay; });
	for (auto shot = due; shot != s.shots.end(); ++shot) {
		Body* body = findBody(shot->phys);
		if (body == nullptr || body->id != shot->id || body->sync == Sync::None || body->carrierid >= 0 || swingsByItself(*body)) {
			continue;
		}
		if (body->shown.duration > 0.0 && body->shown.sentAt + body->shown.duration > shot->at) {
			continue;
		}
		JPH::Quat turn;
		Vector3 position = realPlace(*body, turn);
		Vector3 beside(position.x, position.y, position.z + Nudge);
		place(*body, beside, anglesOf(body->shown, turn));
		moveOn(*body, staying(position, turn));
	}
	s.shots.erase(due, s.shots.end());
}

}
