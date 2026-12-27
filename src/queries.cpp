#include "physics.hpp"

#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/TransformedShape.h>

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace physics {

namespace {

constexpr float RefineDistance = 50.0f;
constexpr float RefineMargin = 1.0f;
constexpr int SurfaceBatch = 64;

/**
 * A contact stands in the way of a sweep when its normal faces the motion more than this, the
 * cosine of 84 degrees.
 */
constexpr float InTheWay = 0.1f;

/**
 * How far a contact may reach into the swept shape and still only touch it.
 */
constexpr float TouchDepth = 0.01f;

/**
 * As deep as ground is looked for. Along a longer ray it would come centimetres off.
 */
constexpr float DeepestGround = 1.0e5f;

/**
 * The cosine of the steepest ground a model put down rests on, 45 degrees, how far over the ground
 * under its middle it may end, and how far behind where it started it may go for that. It goes back
 * by steps that double, and then by halves of the last one.
 */
constexpr float SteepestRest = 0.7071f;
constexpr float LargestGap = 0.05f;
constexpr float FarthestBehind = 0.5f;
constexpr float FirstStepBack = 0.02f;
constexpr int FinerSteps = 3;

/**
 * How far short of what stops it a model carried ahead stays, so that it comes down clear of it.
 */
constexpr float Clearance = 0.001f;

/**
 * The game pushes what it blows away over its centre, by `ToppleHeight` of its radius, so the top goes
 * first. Nothing goes faster than `FastestThrown` metres a second.
 */
constexpr float ToppleHeight = 0.5f;
constexpr float FastestThrown = 500.0f;

/**
 * Whether there is a way to cast something along: some length, no longer than its square can hold.
 */
bool castable(JPH::Vec3Arg way) {
	return !way.IsNearZero() && finite(way.LengthSq());
}

uint32_t bitOf(Kind kind) {
	switch (kind) {
	case Kind::Map:
		return CollideMap;
	case Kind::Object:
		return CollideObjects;
	case Kind::Static:
		return CollideStatic;
	case Kind::Player:
		return CollidePlayers;
	case Kind::Vehicle:
		return CollideVehicles;
	case Kind::Actor:
		return CollideActors;
	case Kind::Zone:
		return 0;
	}
	return 0;
}

Hit hitOf(Kind kind) {
	switch (kind) {
	case Kind::Object:
		return Hit::Object;
	case Kind::Static:
		return Hit::Static;
	case Kind::Player:
		return Hit::Player;
	case Kind::Vehicle:
		return Hit::Vehicle;
	case Kind::Actor:
		return Hit::Actor;
	default:
		return Hit::Map;
	}
}

cell floatCell(float value) {
	return amx_ftoc(value);
}

void describe(const JPH::BodyID& id, QueryHit& hit) {
	uint64_t data = recalledData(id);
	hit.type = hitOf(kindOf(data));
	hit.id = indexOf(data);
}

void inspect(const JPH::BodyID& id, const JPH::SubShapeID& part, JPH::Vec3Arg direction, bool normal, QueryHit& hit) {
	State& s = state();
	JPH::BodyLockRead lock(s.system->GetBodyLockInterface(), id);
	if (!lock.Succeeded()) {
		return;
	}
	const JPH::Body& body = lock.GetBody();
	hit.material = surfaceOf(body.GetShape()->GetMaterial(part));
	if (!normal) {
		return;
	}
	hit.normal = body.GetWorldSpaceSurfaceNormal(part, hit.point);
	if (hit.normal.Dot(direction) > 0.0f) {
		hit.normal = -hit.normal;
	}
}

JPH::RayCastSettings raySettings() {
	JPH::RayCastSettings settings;
	settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
	settings.mBackFaceModeConvex = JPH::EBackFaceMode::IgnoreBackFaces;
	settings.mTreatConvexAsSolid = false;
	return settings;
}

/**
 * Whether the hit of a ray on something round is there, found again close up against that body
 * alone: along a long ray, Jolt finds the side of a sphere centimetres off and may graze one the
 * ray misses. A hit found again takes the fraction and the part of the close ray.
 */
bool confirmed(const JPH::RRayCast& ray, JPH::RayCastResult& hit) {
	float length = ray.mDirection.Length();
	if (hit.mFraction * length <= RefineDistance) {
		return true;
	}
	State& s = state();
	JPH::BodyLockRead lock(s.system->GetBodyLockInterface(), hit.mBodyID);
	if (!lock.Succeeded()) {
		return true;
	}
	const JPH::Body& body = lock.GetBody();
	JPH::SubShapeID remainder;
	const JPH::Shape* leaf = body.GetShape()->GetLeafShape(hit.mSubShapeID2, remainder);
	if (leaf == nullptr) {
		return true;
	}
	JPH::EShapeSubType type = leaf->GetSubType();
	if (type != JPH::EShapeSubType::Sphere && type != JPH::EShapeSubType::Capsule && type != JPH::EShapeSubType::TaperedCapsule && type != JPH::EShapeSubType::Cylinder) {
		return true;
	}
	float margin = RefineMargin / length;
	float before = hit.mFraction - margin;
	JPH::RRayCast close(ray.GetPointOnRay(before), ray.mDirection * (2.0f * margin));
	JPH::ClosestHitCollisionCollector<JPH::CastRayCollector> again;
	body.GetTransformedShape().CastRay(close, raySettings(), again);
	if (!again.HadHit()) {
		return false;
	}
	hit.mFraction = before + again.mHit.mFraction * 2.0f * margin;
	hit.mSubShapeID2 = again.mHit.mSubShapeID2;
	return true;
}

/**
 * The first `most` bodies a shape touches, done with each at its first touch.
 */
class TouchedCollector final : public JPH::CollideShapeCollector {
public:
	explicit TouchedCollector(size_t most) :
		most_(most) {
	}

	void AddHit(const JPH::CollideShapeResult& result) override {
		bodies.push_back(result.mBodyID2);
		ForceEarlyOut();
	}

	void OnBodyEnd() override {
		if (bodies.size() < most_) {
			ResetEarlyOutFraction();
		}
	}

	std::vector<JPH::BodyID> bodies;

private:
	size_t most_;
};

/**
 * Counts the surfaces of each shape that reach into a box, and writes as many as fit.
 */
class SurfaceCollector final : public JPH::TransformedShapeCollector {
public:
	SurfaceCollector(const JPH::AABox& box, A3D::Surface* surfaces, int size) :
		box_(box), surfaces_(surfaces), size_(surfaces == nullptr ? 0 : size) {
	}

	void AddHit(const JPH::TransformedShape& shape) override {
		describe(shape.mBodyID, hit_);
		owner_ = int(shape.mBodyID.GetIndexAndSequenceNumber());
		solid_ = shape.mShape->GetType() == JPH::EShapeType::Convex;
		if (shape.mShape->GetSubType() == JPH::EShapeSubType::Sphere) {
			const auto& ball = static_cast<const JPH::SphereShape&>(*shape.mShape);
			addRound(shape, JPH::Vec3::sZero(), ball.GetRadius(), ball.GetMaterial());
		} else if (shape.mShape->GetSubType() == JPH::EShapeSubType::Capsule) {
			const auto& capsule = static_cast<const JPH::CapsuleShape&>(*shape.mShape);
			addRound(shape, JPH::Vec3(0.0f, capsule.GetHalfHeightOfCylinder(), 0.0f), capsule.GetRadius(), capsule.GetMaterial());
		} else {
			addFlat(shape);
		}
	}

	int count = 0;

private:
	void addRound(const JPH::TransformedShape& shape, JPH::Vec3Arg half, float radius, const JPH::PhysicsMaterial* material) {
		JPH::Vec3 middle(shape.mShapePositionCOM);
		JPH::Vec3 end = shape.mShapeRotation * half;
		JPH::AABox around = JPH::AABox::sFromTwoPoints(middle - end, middle + end);
		around.ExpandBy(JPH::Vec3::sReplicate(radius));
		if (box_.Overlaps(around)) {
			add(middle - end, middle + end, middle + end, radius, material);
		}
	}

	/**
	 * Jolt gives the triangles near the box, a block at a time.
	 */
	void addFlat(const JPH::TransformedShape& shape) {
		JPH::Shape::GetTrianglesContext context;
		JPH::Float3 corners[SurfaceBatch * 3];
		const JPH::PhysicsMaterial* materials[SurfaceBatch];
		shape.GetTrianglesStart(context, box_, JPH::RVec3::sZero());
		while (int read = shape.GetTrianglesNext(context, SurfaceBatch, corners, materials)) {
			for (int index = 0; index != read; ++index) {
				JPH::Vec3 first(corners[index * 3]), second(corners[index * 3 + 1]), third(corners[index * 3 + 2]);
				if (crosses(first, second, third)) {
					add(first, second, third, 0.0f, materials[index]);
				}
			}
		}
	}

	bool crosses(JPH::Vec3Arg first, JPH::Vec3Arg second, JPH::Vec3Arg third) const {
		JPH::AABox around = JPH::AABox::sFromTwoPoints(first, second);
		around.Encapsulate(third);
		return box_.Overlaps(around) && box_.Overlaps(JPH::Plane::sFromPointsCCW(first, second, third));
	}

	void add(JPH::Vec3Arg first, JPH::Vec3Arg second, JPH::Vec3Arg third, float radius, const JPH::PhysicsMaterial* material) {
		if (count < size_) {
			surfaces_[count] = { { toPoint(first), toPoint(second), toPoint(third) }, radius, int(hit_.type), hit_.id, surfaceOf(material), owner_, solid_ };
		}
		++count;
	}

	QueryHit hit_;
	int owner_ = 0;
	bool solid_ = false;
	JPH::AABox box_;
	A3D::Surface* surfaces_;
	int size_;
};

std::vector<JPH::BodyID> overlapping(const JPH::Shape* shape, JPH::RMat44Arg transform, int world, uint32_t flags, int interior, size_t most) {
	JPH::CollideShapeSettings settings;
	settings.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
	TouchedCollector collector(most);
	QueryFilter filter(world, flags, interior);
	JPH::RMat44 centre = transform.PreTranslated(shape->GetCenterOfMass());
	worldQuery().CollideShape(shape, JPH::Vec3::sReplicate(1.0f), centre, settings, centre.GetTranslation(), collector, {}, {}, filter);
	return std::move(collector.bodies);
}

/**
 * Writes the bodies a shape touches into the arrays a script gave, as many as fit.
 */
cell writeOverlaps(AMX* amx, const JPH::Shape* shape, JPH::RMat44Arg transform, int world, uint32_t flags, int interior, cell typesAddress, cell idsAddress, cell size) {
	cell* types = addressOf(amx, typesAddress);
	cell* ids = addressOf(amx, idsAddress);
	if (types == nullptr || ids == nullptr || size <= 0) {
		return 0;
	}
	std::vector<JPH::BodyID> found = overlapping(shape, transform, world, flags, interior, size_t(size));
	for (size_t index = 0; index != found.size(); ++index) {
		QueryHit hit;
		describe(found[index], hit);
		types[index] = cell(hit.type);
		ids[index] = hit.id;
	}
	return cell(found.size());
}

bool inPlace(int entityWorld, int entityInterior, int world, int interior) {
	if (world >= 0 && entityWorld != world) {
		return false;
	}
	return interior < 0 || entityInterior == interior;
}

bool inCone(Vector3 apex, Vector3 direction, float cosine, float range, Vector3 target, float& distance) {
	Vector3 offset = target - apex;
	distance = glm::length(offset);
	if (!(distance <= range)) {
		return false;
	}
	return distance <= 0.0f || glm::dot(offset / distance, direction) >= cosine;
}

}

QueryFilter::QueryFilter(int world, uint32_t flags, int interior, JPH::BodyID first, JPH::BodyID second) :
	context_{ world, interior },
	flags_(flags),
	first_(first),
	second_(second) {
}

bool QueryFilter::ShouldCollideLocked(const JPH::Body& body) const {
	if (body.IsSensor() || body.GetID() == first_ || body.GetID() == second_) {
		return false;
	}
	if ((flags_ & bitOf(kindOf(body.GetUserData()))) == 0) {
		return false;
	}
	if (context_.world < 0 && context_.interior < 0) {
		return true;
	}
	JPH::CollisionGroup::GroupID group = body.GetCollisionGroup().GetGroupID();
	if ((group & MapGroup) != 0) {
		return mapMatches(group & ~MapGroup, context_);
	}
	return context_.matches(state().bodyContexts[group]);
}

JPH::RVec3 toJoltPoint(Vector3 point) {
	return JPH::RVec3(point.x, point.y, point.z);
}

Vector3 toPoint(JPH::RVec3Arg point) {
	return Vector3(float(point.GetX()), float(point.GetY()), float(point.GetZ()));
}

namespace {

/**
 * A collector that does not see the surfaces with any of the `through` flags of `A3D_MATERIAL`.
 */
template <typename Collector>
class PassingCollector final : public Collector {
public:
	explicit PassingCollector(uint32_t through) :
		through_(through) {
	}

	void AddHit(const JPH::RayCastResult& result) override {
		if (through_ == 0 || (materialFlags(surfaceOf(this->GetContext()->GetMaterial(result.mSubShapeID2))) & through_) == 0) {
			Collector::AddHit(result);
		}
	}

private:
	uint32_t through_;
};

/**
 * The nearest hit of a ray among the bodies `layers` and `filter` let through, past the surfaces
 * with the `through` flags: its fraction along the ray, and its point and result. Something round the ray only grazed is passed, and the search
 * goes on beyond it.
 */
bool nearestHit(const JPH::RRayCast& ray, const JPH::BroadPhaseLayerFilter& layers, const QueryFilter& filter, uint32_t through, float& fraction, JPH::RVec3& point, JPH::RayCastResult& result) {
	float margin = RefineMargin / ray.mDirection.Length();
	float start = 0.0f;
	while (start < 1.0f) {
		JPH::RRayCast rest(ray.GetPointOnRay(start), ray.mDirection * (1.0f - start));
		PassingCollector<JPH::ClosestHitCollisionCollector<JPH::CastRayCollector>> collector(through);
		worldQuery().CastRay(rest, raySettings(), collector, layers, {}, filter);
		if (!collector.HadHit()) {
			return false;
		}
		result = collector.mHit;
		bool there = confirmed(rest, result);
		fraction = start + result.mFraction * (1.0f - start);
		if (there) {
			result.mFraction = fraction;
			point = ray.GetPointOnRay(fraction);
			return true;
		}
		start = fraction + margin;
	}
	return false;
}

}

bool castRay(Vector3 from, Vector3 to, int world, uint32_t flags, bool normal, QueryHit& hit, int interior, uint32_t through, JPH::BodyID first, JPH::BodyID second) {
	JPH::Vec3 direction(to.x - from.x, to.y - from.y, to.z - from.z);
	if (!castable(direction)) {
		return false;
	}
	JPH::RRayCast ray(toJoltPoint(from), direction);
	QueryFilter filter(world, flags, interior, first, second);
	float fraction = 0.0f;
	JPH::RVec3 point;
	JPH::RayCastResult result;
	bool met = nearestHit(ray, JPH::BroadPhaseLayerFilter(), filter, through, fraction, point, result);
	float water;
	if ((flags & CollideWater) != 0 && waterAlong(from, to, water) && (!met || water < fraction)) {
		hit.point = ray.GetPointOnRay(water);
		hit.normal = direction.GetZ() > 0.0f ? -JPH::Vec3::sAxisZ() : JPH::Vec3::sAxisZ();
		hit.type = Hit::Water;
		hit.id = 0;
		hit.material = 0;
		return true;
	}
	if (!met) {
		return false;
	}
	hit.point = point;
	describe(result.mBodyID, hit);
	inspect(result.mBodyID, result.mSubShapeID2, direction, normal, hit);
	return true;
}

bool findGround(Vector3 from, float depth, int world, uint32_t flags, int interior, float& z) {
	State& s = state();
	if (!(depth > 0.0f)) {
		return false;
	}
	depth = std::min(depth, DeepestGround);
	Vector3 to(from.x, from.y, from.z - depth);
	Context context{ world, interior };
	auto visible = [&s, &context](uint32_t placement) {
		return s.placementRemoved[placement] == 0 && ((context.world < 0 && context.interior < 0) || mapMatches(placement, context));
	};
	bool found = false;
	float height = 0.0f;
	if ((flags & CollideMap) == 0 || !s.columns.highest(from.x, from.y, from.z, to.z, visible, found, height)) {
		QueryHit hit;
		if (!castRay(from, to, world, flags, false, hit, interior)) {
			return false;
		}
		z = float(hit.point.GetZ());
		return true;
	}
	JPH::RRayCast ray(toJoltPoint(from), JPH::Vec3(0.0f, 0.0f, -depth));
	uint32_t others = flags & ~(CollideMap | CollideWater);
	if (others != 0) {
		QueryFilter filter(world, others, interior);
		float fraction = 0.0f;
		JPH::RVec3 point;
		JPH::RayCastResult result;
		if (nearestHit(ray, withoutMap(), filter, 0, fraction, point, result) && (!found || float(point.GetZ()) > height)) {
			found = true;
			height = float(point.GetZ());
		}
	}
	float water;
	if ((flags & CollideWater) != 0 && waterAlong(from, to, water) && (!found || float(ray.GetPointOnRay(water).GetZ()) > height)) {
		found = true;
		height = float(ray.GetPointOnRay(water).GetZ());
	}
	if (!found) {
		return false;
	}
	z = height;
	return true;
}

bool blocked(Vector3 from, Vector3 to, int world, uint32_t flags, int interior, uint32_t through) {
	JPH::Vec3 direction(to.x - from.x, to.y - from.y, to.z - from.z);
	if (!castable(direction)) {
		return false;
	}
	float water;
	if ((flags & CollideWater) != 0 && waterAlong(from, to, water)) {
		return true;
	}
	PassingCollector<JPH::AnyHitCollisionCollector<JPH::CastRayCollector>> collector(through);
	QueryFilter filter(world, flags, interior);
	worldQuery().CastRay(JPH::RRayCast(toJoltPoint(from), direction), raySettings(), collector, {}, {}, filter);
	return collector.HadHit();
}

bool sweepSphere(float radius, Vector3 from, Vector3 to, int world, uint32_t flags, QueryHit& hit, int interior) {
	JPH::Vec3 direction(to.x - from.x, to.y - from.y, to.z - from.z);
	if (!positive(radius) || !castable(direction)) {
		return false;
	}
	JPH::SphereShape sphere(radius);
	sphere.SetEmbedded();
	JPH::RShapeCast cast = JPH::RShapeCast::sFromWorldTransform(&sphere, JPH::Vec3::sReplicate(1.0f), JPH::RMat44::sTranslation(toJoltPoint(from)), direction);
	JPH::ShapeCastSettings settings;
	settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
	JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> collector;
	QueryFilter filter(world, flags, interior);
	worldQuery().CastShape(cast, settings, toJoltPoint(from), collector, {}, {}, filter);
	float water;
	if ((flags & CollideWater) != 0 && waterAlong(from, to, water, radius) && (!collector.HadHit() || water < collector.mHit.mFraction)) {
		hit.point = cast.GetPointOnRay(water);
		hit.normal = direction.GetZ() > 0.0f ? -JPH::Vec3::sAxisZ() : JPH::Vec3::sAxisZ();
		hit.type = Hit::Water;
		hit.id = 0;
		hit.material = 0;
		return true;
	}
	if (!collector.HadHit()) {
		return false;
	}
	hit.point = cast.GetPointOnRay(collector.mHit.mFraction);
	describe(collector.mHit.mBodyID2, hit);
	inspect(collector.mHit.mBodyID2, collector.mHit.mSubShapeID2, direction, false, hit);
	return true;
}

/**
 * The nearest hit of a shape cast, past what the shape only touches without being in its way, such
 * as a wall it slides down or a floor it rises from. A face cast flat against a face comes with a
 * penetration axis that points anywhere, so a touch the axis leaves out is kept to be judged by the
 * surface it meets.
 */
class AheadCollector : public JPH::CastShapeCollector {
public:
	explicit AheadCollector(JPH::Vec3Arg direction) :
		direction_(direction.Normalized()) {
	}

	void AddHit(const JPH::ShapeCastResult& result) override {
		JPH::Vec3 axis = result.mPenetrationAxis;
		bool facing = !axis.IsNearZero() && axis.Normalized().Dot(direction_) >= InTheWay;
		if (!facing && result.mPenetrationDepth < TouchDepth) {
			touches_.push_back(result);
			return;
		}
		float early = result.GetEarlyOutFraction();
		if (!hadHit_ || early < hit_.GetEarlyOutFraction()) {
			UpdateEarlyOutFraction(early);
			hit_ = result;
			hadHit_ = true;
		}
	}

	/**
	 * Takes the nearest touch before the hit whose surface faces the cast by `InTheWay` or more, with
	 * the cast starting at `base`.
	 */
	void judgeTouches(JPH::RVec3Arg base) {
		State& s = state();
		std::sort(touches_.begin(), touches_.end(), [](const JPH::ShapeCastResult& a, const JPH::ShapeCastResult& b) {
			return a.mFraction < b.mFraction;
		});
		for (const JPH::ShapeCastResult& touch : touches_) {
			if (hadHit_ && touch.mFraction >= hit_.mFraction) {
				return;
			}
			JPH::BodyLockRead lock(s.system->GetBodyLockInterface(), touch.mBodyID2);
			JPH::Vec3 outward = lock.Succeeded() ? lock.GetBody().GetWorldSpaceSurfaceNormal(touch.mSubShapeID2, base + touch.mContactPointOn2) : JPH::Vec3::sZero();
			if ((touch.mIsBackFaceHit ? outward : -outward).Dot(direction_) >= InTheWay) {
				hit_ = touch;
				hadHit_ = true;
				return;
			}
		}
	}

	bool hadHit() const {
		return hadHit_;
	}

	const JPH::ShapeCastResult& hit() const {
		return hit_;
	}

private:
	JPH::Vec3 direction_;
	JPH::ShapeCastResult hit_;
	bool hadHit_ = false;
	std::vector<JPH::ShapeCastResult> touches_;
};

/**
 * Moves a shape turned by `rotation` from `from` towards `to` and finds where its position stands
 * when it first touches something in its way.
 */
bool sweepShape(const JPH::Shape* shape, Vector3 from, Vector3 to, JPH::QuatArg rotation, int world, uint32_t flags, QueryHit& hit, int interior) {
	JPH::Vec3 direction(to.x - from.x, to.y - from.y, to.z - from.z);
	if (!castable(direction)) {
		return false;
	}
	JPH::RShapeCast cast = JPH::RShapeCast::sFromWorldTransform(shape, JPH::Vec3::sReplicate(1.0f), JPH::RMat44::sRotationTranslation(rotation, toJoltPoint(from)), direction);
	JPH::ShapeCastSettings settings;
	settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
	settings.mBackFaceModeConvex = JPH::EBackFaceMode::CollideWithBackFaces;
	settings.mReturnDeepestPoint = true;
	AheadCollector collector(direction);
	QueryFilter filter(world, flags, interior);
	worldQuery().CastShape(cast, settings, toJoltPoint(from), collector, {}, {}, filter);
	collector.judgeTouches(toJoltPoint(from));
	if (!collector.hadHit()) {
		return false;
	}
	hit.point = toJoltPoint(from) + direction * collector.hit().mFraction;
	describe(collector.hit().mBodyID2, hit);
	inspect(collector.hit().mBodyID2, collector.hit().mSubShapeID2, direction, false, hit);
	return true;
}

bool touching(const JPH::Shape* shape, JPH::RMat44Arg transform, int world, uint32_t flags, int interior) {
	JPH::CollideShapeSettings settings;
	settings.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
	JPH::AnyHitCollisionCollector<JPH::CollideShapeCollector> collector;
	QueryFilter filter(world, flags, interior);
	JPH::RMat44 centre = transform.PreTranslated(shape->GetCenterOfMass());
	worldQuery().CollideShape(shape, JPH::Vec3::sReplicate(1.0f), centre, settings, centre.GetTranslation(), collector, {}, {}, filter);
	return collector.HadHit();
}

cell writeNearest(AMX* amx, std::vector<std::pair<float, int>>& found, cell address, cell size) {
	cell* target = addressOf(amx, address);
	if (target == nullptr) {
		return 0;
	}
	std::sort(found.begin(), found.end());
	cell count = std::min(cell(found.size()), std::max(size, cell(0)));
	for (cell index = 0; index != count; ++index) {
		target[index] = found[index].second;
	}
	return count;
}

bool present(const host::PlayerView& player) {
	return player.state != host::PedState::None && player.state != host::PedState::Wasted && player.state != host::PedState::Spectating;
}

bool mapBetween(Vector3 from, Vector3 to, int world) {
	return blocked(from, to, world, CollideMap);
}

void ownBodies(const host::PlayerView& player, JPH::BodyID& own, JPH::BodyID& ride) {
	State& s = state();
	own = player.id >= 0 && player.id < int(s.playerBodies.size()) ? s.playerBodies[player.id] : JPH::BodyID();
	int vehicleid = host::playerVehicle(player.id);
	ride = vehicleid >= 0 && vehicleid < int(s.vehicleBodies.size()) ? s.vehicleBodies[vehicleid] : JPH::BodyID();
}

namespace {

cell AMX_NATIVE_CALL A3D_RayCast(AMX* amx, const cell* params) {
	QueryHit hit;
	if (!castRay(readVector(params, 1), readVector(params, 4), params[13], uint32_t(params[14]), false, hit, optional(params, 15, -1), uint32_t(optional(params, 16, 0)))) {
		return false;
	}
	writeVector(amx, params, 7, toPoint(hit.point));
	writeCell(amx, params[10], cell(hit.type));
	writeCell(amx, params[11], hit.id);
	writeCell(amx, params[12], hit.material);
	return true;
}

cell AMX_NATIVE_CALL A3D_RayCastNormal(AMX* amx, const cell* params) {
	QueryHit hit;
	if (!castRay(readVector(params, 1), readVector(params, 4), params[16], uint32_t(params[17]), true, hit, optional(params, 18, -1), uint32_t(optional(params, 19, 0)))) {
		return false;
	}
	writeVector(amx, params, 7, toPoint(hit.point));
	writeVector(amx, params, 10, Vector3(hit.normal.GetX(), hit.normal.GetY(), hit.normal.GetZ()));
	writeCell(amx, params[13], cell(hit.type));
	writeCell(amx, params[14], hit.id);
	writeCell(amx, params[15], hit.material);
	return true;
}

cell AMX_NATIVE_CALL A3D_RayCastAll(AMX* amx, const cell* params) {
	cell* xs = addressOf(amx, params[7]);
	cell* ys = addressOf(amx, params[8]);
	cell* zs = addressOf(amx, params[9]);
	cell* types = addressOf(amx, params[10]);
	cell* ids = addressOf(amx, params[11]);
	cell* materials = addressOf(amx, params[12]);
	if (xs == nullptr || ys == nullptr || zs == nullptr || types == nullptr || ids == nullptr || materials == nullptr || params[13] <= 0) {
		return 0;
	}
	std::vector<QueryHit> hits = castRayAll(readVector(params, 1), readVector(params, 4), params[14], uint32_t(params[15]), optional(params, 16, -1), false, int(params[13]));
	for (size_t index = 0; index != hits.size(); ++index) {
		const QueryHit& hit = hits[index];
		xs[index] = floatCell(float(hit.point.GetX()));
		ys[index] = floatCell(float(hit.point.GetY()));
		zs[index] = floatCell(float(hit.point.GetZ()));
		types[index] = cell(hit.type);
		ids[index] = hit.id;
		materials[index] = hit.material;
	}
	return cell(hits.size());
}

cell AMX_NATIVE_CALL A3D_IsLineOfSight(AMX* amx, const cell* params) {
	return !blocked(readVector(params, 1), readVector(params, 4), params[7], uint32_t(params[8]), optional(params, 9, -1), uint32_t(optional(params, 10, 0)));
}

cell AMX_NATIVE_CALL A3D_FindGround(AMX* amx, const cell* params) {
	float z;
	if (!findGround(readVector(params, 1), readFloat(params, 7), params[5], uint32_t(params[6]), optional(params, 8, -1), z)) {
		return false;
	}
	return writeFloat(amx, params[4], z);
}

cell AMX_NATIVE_CALL A3D_SweepSphere(AMX* amx, const cell* params) {
	Vector3 to = readVector(params, 5);
	QueryHit hit;
	if (!sweepSphere(readFloat(params, 1), readVector(params, 2), to, params[14], uint32_t(params[15]), hit, optional(params, 16, -1))) {
		writeVector(amx, params, 8, to);
		return false;
	}
	writeVector(amx, params, 8, toPoint(hit.point));
	writeCell(amx, params[11], cell(hit.type));
	writeCell(amx, params[12], hit.id);
	writeCell(amx, params[13], hit.material);
	return true;
}

cell AMX_NATIVE_CALL A3D_SweepModel(AMX* amx, const cell* params) {
	Vector3 to = readVector(params, 5);
	Vector3 rotation = readVector(params, 8);
	const JPH::Shape* shape = finite(rotation) ? findDrawnShape(params[1]) : nullptr;
	QueryHit hit;
	if (shape == nullptr || !sweepShape(shape, readVector(params, 2), to, toJolt(rotation), params[17], uint32_t(params[18]), hit, optional(params, 19, -1))) {
		writeVector(amx, params, 11, to);
		return false;
	}
	writeVector(amx, params, 11, toPoint(hit.point));
	writeCell(amx, params[14], cell(hit.type));
	writeCell(amx, params[15], hit.id);
	writeCell(amx, params[16], hit.material);
	return true;
}

/**
 * How a drawn shape comes down on what lies under it.
 */
struct Descent {
	const JPH::Shape* shape;
	JPH::Quat turn;
	bool align;
	float depth;
	int world;
	uint32_t flags;
	int interior;
};

struct Rest {
	QueryHit hit;
	JPH::Quat turn;
	JPH::Vec3 normal;
	bool hangs;
};

/**
 * How far a shape reaches from its position against a direction.
 */
float reachAgainst(const JPH::Shape* shape, JPH::QuatArg turn, JPH::Vec3Arg direction) {
	JPH::Mat44 level = JPH::Mat44::sRotation(JPH::Quat::sFromTo(direction, JPH::Vec3::sAxisZ()) * turn);
	return -shape->GetWorldSpaceBounds(level.PreTranslated(shape->GetCenterOfMass()), JPH::Vec3::sReplicate(1.0f)).mMin.GetZ();
}

/**
 * Lowers a shape as `A3D_RestModel` describes. It hangs when what holds it is not the ground under
 * its middle, or that is too steep to hold it.
 */
bool descend(const Descent& descent, Vector3 from, Rest& rest) {
	Vector3 to(from.x, from.y, from.z - descent.depth);
	QueryHit ground;
	if (!castRay(from, to, descent.world, descent.flags, true, ground, descent.interior)) {
		return false;
	}
	rest.normal = ground.normal;
	rest.turn = descent.align ? (JPH::Quat::sFromTo(JPH::Vec3::sAxisZ(), ground.normal) * descent.turn).Normalized() : descent.turn;
	if (sweepShape(descent.shape, from, to, rest.turn, descent.world, descent.flags, rest.hit, descent.interior) && rest.hit.point != toJoltPoint(from)) {
		float height = float(rest.hit.point.GetZ() - ground.point.GetZ());
		rest.hangs = ground.normal.GetZ() < SteepestRest || height > reachAgainst(descent.shape, rest.turn, ground.normal) / ground.normal.GetZ() + LargestGap;
		return true;
	}
	rest.hit = ground;
	rest.hit.point += JPH::Vec3(0.0f, 0.0f, reachAgainst(descent.shape, rest.turn, JPH::Vec3::sAxisZ()));
	rest.hangs = true;
	return true;
}

bool settles(const Descent& descent, Vector3 from, Rest& rest) {
	return descend(descent, from, rest) && !rest.hangs;
}

Vector3 carry(const Descent& descent, Vector3 from, Vector3 to) {
	QueryHit stop;
	if (!sweepShape(descent.shape, from, to, descent.turn, descent.world, descent.flags, stop, descent.interior)) {
		return to;
	}
	Vector3 reached = toPoint(stop.point);
	return glm::distance(from, reached) > Clearance ? reached - glm::normalize(to - from) * Clearance : from;
}

/**
 * Brings a shape that hangs where it stopped on its way from `from` to `to` back, no farther than it
 * needs to have the ground under its middle, and behind `from` when there is no room for it there
 * either.
 */
void bringBack(const Descent& descent, Vector3 from, Vector3 to, Vector3 stopped, Rest& rest) {
	Vector3 ahead = glm::normalize(to - from);
	Vector3 behind = from - ahead * FarthestBehind;
	if (stopped != from) {
		behind = carry(descent, from, behind);
	} else if (blocked(from, behind, descent.world, descent.flags, descent.interior)) {
		return;
	} else {
		stopped = carry(descent, behind, to);
	}
	float length = glm::distance(behind, stopped);
	float hanging = 0.0f;
	float back = std::min(FirstStepBack, length);
	Rest nearer;
	while (!settles(descent, stopped - ahead * back, nearer)) {
		if (!(back < length)) {
			return;
		}
		hanging = back;
		back = std::min(back * 2.0f, length);
	}
	rest = nearer;
	for (int step = 0; step != FinerSteps; ++step) {
		float middle = (hanging + back) * 0.5f;
		if (settles(descent, stopped - ahead * middle, nearer)) {
			rest = nearer;
			back = middle;
		} else {
			hanging = middle;
		}
	}
}

bool writeRest(AMX* amx, const cell* params, int first, const Rest& rest) {
	writeVector(amx, params, first, toPoint(rest.hit.point));
	writeVector(amx, params, first + 3, toEuler(rest.turn));
	writeVector(amx, params, first + 6, toPoint(rest.normal));
	writeCell(amx, params[first + 9], cell(rest.hit.type));
	writeCell(amx, params[first + 10], rest.hit.id);
	writeCell(amx, params[first + 11], rest.hit.material);
	return true;
}

cell AMX_NATIVE_CALL A3D_RestModel(AMX* amx, const cell* params) {
	Vector3 from = readVector(params, 2);
	Vector3 rotation = readVector(params, 5);
	float depth = readFloat(params, 21);
	const JPH::Shape* shape = finite(from) && finite(rotation) && finite(depth) && depth > 0.0f ? findDrawnShape(params[1]) : nullptr;
	if (shape == nullptr) {
		return false;
	}
	Rest rest;
	return descend({ shape, toJolt(rotation), params[20] != 0, depth, params[22], uint32_t(params[23]) & ~CollideWater, params[24] }, from, rest) && writeRest(amx, params, 8, rest);
}

cell AMX_NATIVE_CALL A3D_PutDownModel(AMX* amx, const cell* params) {
	Vector3 from = readVector(params, 2);
	Vector3 to(readFloat(params, 5), readFloat(params, 6), from.z);
	Vector3 rotation = readVector(params, 7);
	float depth = readFloat(params, 23);
	const JPH::Shape* shape = finite(from) && finite(to) && finite(rotation) && finite(depth) && depth > 0.0f ? findDrawnShape(params[1]) : nullptr;
	if (shape == nullptr) {
		writeVector(amx, params, 10, to);
		return false;
	}
	Descent descent{ shape, toJolt(rotation), params[22] != 0, depth, params[24], uint32_t(params[25]) & ~CollideWater, params[26] };
	Vector3 carried = carry(descent, from, to);
	Rest rest;
	if (!descend(descent, carried, rest)) {
		writeVector(amx, params, 10, carried);
		return false;
	}
	if (from != to && (rest.hangs || carried == from)) {
		bringBack(descent, from, to, carried, rest);
	}
	return writeRest(amx, params, 10, rest);
}

cell AMX_NATIVE_CALL A3D_OverlapSphere(AMX* amx, const cell* params) {
	Vector3 centre = readVector(params, 1);
	float radius = readFloat(params, 4);
	if (!positive(radius) || !finite(centre)) {
		return 0;
	}
	JPH::SphereShape sphere(radius);
	sphere.SetEmbedded();
	return writeOverlaps(amx, &sphere, JPH::RMat44::sTranslation(toJoltPoint(centre)), params[8], uint32_t(params[9]), optional(params, 10, -1), params[5], params[6], params[7]);
}

/**
 * Where a script puts a shape, its position and rotation in the parameters from `first` on.
 */
bool readTransform(const cell* params, int first, JPH::RMat44& transform) {
	Vector3 position = readVector(params, first);
	Vector3 rotation = readVector(params, first + 3);
	if (!finite(position) || !finite(rotation)) {
		return false;
	}
	transform = JPH::RMat44::sRotationTranslation(toJolt(rotation), toJoltPoint(position));
	return true;
}

cell AMX_NATIVE_CALL A3D_OverlapBox(AMX* amx, const cell* params) {
	Vector3 size = readVector(params, 1);
	JPH::RMat44 transform;
	if (!positive(size) || !readTransform(params, 4, transform)) {
		return 0;
	}
	JPH::Vec3 half(size.x * 0.5f, size.y * 0.5f, size.z * 0.5f);
	JPH::BoxShape box(half, std::min(JPH::cDefaultConvexRadius, half.ReduceMin()));
	box.SetEmbedded();
	return writeOverlaps(amx, &box, transform, params[13], uint32_t(params[14]), optional(params, 15, -1), params[10], params[11], params[12]);
}

cell AMX_NATIVE_CALL A3D_OverlapModel(AMX* amx, const cell* params) {
	JPH::ShapeRefC shape = dynamicShape(params[1]);
	JPH::RMat44 transform;
	if (shape == nullptr || !readTransform(params, 2, transform)) {
		return 0;
	}
	return writeOverlaps(amx, shape, transform, params[11], uint32_t(params[12]), optional(params, 13, -1), params[8], params[9], params[10]);
}

cell AMX_NATIVE_CALL A3D_IsModelColliding(AMX* amx, const cell* params) {
	JPH::ShapeRefC shape = dynamicShape(params[1]);
	JPH::RMat44 transform;
	return shape != nullptr && readTransform(params, 2, transform) && touching(shape, transform, params[8], uint32_t(params[9]), optional(params, 10, -1));
}

cell AMX_NATIVE_CALL A3D_GetPlayersInSphere(AMX* amx, const cell* params) {
	Vector3 centre = readVector(params, 1);
	float radius = readFloat(params, 4);
	bool sight = optional(params, 9, 0) != 0;
	std::vector<std::pair<float, int>> found;
	for (const host::PlayerView& player : host::players()) {
		if (!present(player) || !inPlace(player.world, player.interior, params[7], params[8])) {
			continue;
		}
		Vector3 position = player.position;
		float distance = glm::distance(position, centre);
		if (!(distance <= radius)) {
			continue;
		}
		if (sight && blocked(centre, position + Vector3(0.0f, 0.0f, ChestHeight), params[7], CollideMap | CollideStatic, params[8])) {
			continue;
		}
		found.emplace_back(distance, player.id);
	}
	return writeNearest(amx, found, params[5], params[6]);
}

cell AMX_NATIVE_CALL A3D_GetPlayersInCone(AMX* amx, const cell* params) {
	Vector3 apex = readVector(params, 1);
	Vector3 direction = readVector(params, 4);
	float length = glm::length(direction);
	float range = readFloat(params, 8);
	if (!(length > 0.0f) || !(range > 0.0f)) {
		return 0;
	}
	direction /= length;
	float cosine = std::cos(JPH::DegreesToRadians(readFloat(params, 7)));
	int world = params[11];
	bool sight = params[13] != 0;
	std::vector<std::pair<float, int>> found;
	for (const host::PlayerView& player : host::players()) {
		if (player.id == params[14] || !present(player) || !inPlace(player.world, player.interior, world, params[12])) {
			continue;
		}
		Vector3 target = player.position + Vector3(0.0f, 0.0f, ChestHeight);
		float distance;
		if (!inCone(apex, direction, cosine, range, target, distance)) {
			continue;
		}
		if (sight && blocked(apex, target, world, CollideMap | CollideStatic, params[12])) {
			continue;
		}
		found.emplace_back(distance, player.id);
	}
	return writeNearest(amx, found, params[9], params[10]);
}

cell AMX_NATIVE_CALL A3D_GetVehiclesInSphere(AMX* amx, const cell* params) {
	if (!host::hasVehicles()) {
		return 0;
	}
	Vector3 centre = readVector(params, 1);
	float radius = readFloat(params, 4);
	bool sight = optional(params, 9, 0) != 0;
	std::vector<int> candidates;
	std::vector<std::pair<float, int>> found;
	vehiclesAround(centre, radius, candidates);
	for (int vehicleid : candidates) {
		host::VehicleView vehicle;
		if (!host::vehicle(vehicleid, vehicle) || !inPlace(vehicle.world, vehicle.interior, params[7], params[8])) {
			continue;
		}
		Vector3 position = vehicle.position;
		float distance = glm::distance(position, centre);
		if (!(distance <= radius)) {
			continue;
		}
		if (sight && blocked(centre, position, params[7], CollideMap | CollideStatic, params[8])) {
			continue;
		}
		found.emplace_back(distance, vehicle.id);
	}
	return writeNearest(amx, found, params[5], params[6]);
}

cell AMX_NATIVE_CALL A3D_GetActorsInSphere(AMX* amx, const cell* params) {
	if (!host::hasActors()) {
		return 0;
	}
	Vector3 centre = readVector(params, 1);
	float radius = readFloat(params, 4);
	int world = params[7];
	bool sight = params[8] != 0;
	std::vector<int> candidates;
	std::vector<std::pair<float, int>> found;
	actorsAround(centre, radius, candidates);
	for (int actorid : candidates) {
		host::ActorView actor;
		if (!host::actor(actorid, actor) || (world >= 0 && actor.world != world)) {
			continue;
		}
		Vector3 position = actor.position;
		float distance = glm::distance(position, centre);
		if (!(distance <= radius)) {
			continue;
		}
		if (sight && blocked(centre, position + Vector3(0.0f, 0.0f, ChestHeight), world, CollideMap | CollideStatic)) {
			continue;
		}
		found.emplace_back(distance, actor.id);
	}
	return writeNearest(amx, found, params[5], params[6]);
}

cell AMX_NATIVE_CALL A3D_GetActorsInCone(AMX* amx, const cell* params) {
	Vector3 apex = readVector(params, 1);
	Vector3 direction = readVector(params, 4);
	float length = glm::length(direction);
	float range = readFloat(params, 8);
	if (!host::hasActors() || !(length > 0.0f) || !(range > 0.0f)) {
		return 0;
	}
	direction /= length;
	float cosine = std::cos(JPH::DegreesToRadians(readFloat(params, 7)));
	int world = params[11];
	bool sight = params[12] != 0;
	std::vector<int> candidates;
	std::vector<std::pair<float, int>> found;
	actorsAround(apex, range + ChestHeight, candidates);
	for (int actorid : candidates) {
		host::ActorView actor;
		if (!host::actor(actorid, actor) || (world >= 0 && actor.world != world)) {
			continue;
		}
		Vector3 target = actor.position + Vector3(0.0f, 0.0f, ChestHeight);
		float distance;
		if (!inCone(apex, direction, cosine, range, target, distance)) {
			continue;
		}
		if (sight && blocked(apex, target, world, CollideMap | CollideStatic)) {
			continue;
		}
		found.emplace_back(distance, actor.id);
	}
	return writeNearest(amx, found, params[9], params[10]);
}

cell AMX_NATIVE_CALL A3D_CreateExplosion(AMX* amx, const cell* params) {
	State& s = state();
	Vector3 centre = readVector(params, 1);
	float radius = readFloat(params, 4);
	float force = readFloat(params, 5);
	if (!positive(radius) || !finite(centre) || !finite(force / LightestMass)) {
		return 0;
	}
	JPH::SphereShape sphere(radius);
	sphere.SetEmbedded();
	std::vector<JPH::BodyID> found = overlapping(&sphere, JPH::RMat44::sTranslation(toJoltPoint(centre)), params[6], CollideObjects, optional(params, 7, -1), s.bodies.size());
	JPH::BodyInterface& bodies = s.system->GetBodyInterface();
	cell pushed = 0;
	for (const JPH::BodyID& id : found) {
		JPH::Vec3 offset = JPH::Vec3(bodies.GetCenterOfMassPosition(id) - toJoltPoint(centre));
		float distance = offset.Length();
		JPH::Vec3 direction = distance > 0.01f ? offset / distance : JPH::Vec3::sAxisZ();
		float share = 1.0f - distance / radius;
		Body* body = findBody(indexOf(bodies.GetUserData(id)));
		if (share <= 0.0f || body == nullptr) {
			continue;
		}
		JPH::Vec3 speed = direction * std::clamp(force * share / body->mass, -FastestThrown, FastestThrown);
		JPH::Vec3 spin = JPH::Vec3::sAxisZ().Cross(speed) * (ToppleHeight * body->reach);
		if (!spin.IsNearZero()) {
			float ease = body->mass * spin.Dot(bodies.GetInverseInertia(id).Multiply3x3(spin)) / spin.LengthSq();
			spin *= std::min(ease, 1.0f);
		}
		driveDoor(*body);
		bodies.AddLinearAndAngularVelocity(id, speed, spin);
		++pushed;
	}
	return pushed;
}

cell AMX_NATIVE_CALL A3D_GetPlayerTarget(AMX* amx, const cell* params) {
	host::PlayerView player;
	host::AimView aim;
	if (!host::player(params[1], player) || !host::aim(params[1], aim)) {
		return false;
	}
	float length = glm::length(aim.front);
	if (length <= 0.0f) {
		return false;
	}
	JPH::BodyID own;
	JPH::BodyID ride;
	ownBodies(player, own, ride);
	Vector3 end = aim.position + aim.front / length * readFloat(params, 8);
	QueryHit hit;
	if (!castRay(aim.position, end, player.world, uint32_t(params[9]), false, hit, player.interior, 0, own, ride)) {
		return false;
	}
	writeVector(amx, params, 2, toPoint(hit.point));
	writeCell(amx, params[5], cell(hit.type));
	writeCell(amx, params[6], hit.id);
	writeCell(amx, params[7], hit.material);
	return true;
}

const AMX_NATIVE_INFO natives[] = {
	{ "A3D_RayCast", A3D_RayCast },
	{ "A3D_RayCastNormal", A3D_RayCastNormal },
	{ "A3D_RayCastAll", A3D_RayCastAll },
	{ "A3D_IsLineOfSight", A3D_IsLineOfSight },
	{ "A3D_FindGround", A3D_FindGround },
	{ "A3D_SweepSphere", A3D_SweepSphere },
	{ "A3D_SweepModel", A3D_SweepModel },
	{ "A3D_RestModel", A3D_RestModel },
	{ "A3D_PutDownModel", A3D_PutDownModel },
	{ "A3D_OverlapSphere", A3D_OverlapSphere },
	{ "A3D_OverlapBox", A3D_OverlapBox },
	{ "A3D_OverlapModel", A3D_OverlapModel },
	{ "A3D_IsModelColliding", A3D_IsModelColliding },
	{ "A3D_GetPlayersInSphere", A3D_GetPlayersInSphere },
	{ "A3D_GetPlayersInCone", A3D_GetPlayersInCone },
	{ "A3D_GetVehiclesInSphere", A3D_GetVehiclesInSphere },
	{ "A3D_GetActorsInSphere", A3D_GetActorsInSphere },
	{ "A3D_GetActorsInCone", A3D_GetActorsInCone },
	{ "A3D_CreateExplosion", A3D_CreateExplosion },
	{ "A3D_GetPlayerTarget", A3D_GetPlayerTarget },
};

}

std::vector<QueryHit> castRayAll(Vector3 from, Vector3 to, int world, uint32_t flags, int interior, bool normal, int size) {
	State& s = state();
	JPH::Vec3 direction(to.x - from.x, to.y - from.y, to.z - from.z);
	if (s.system == nullptr || size <= 0 || !castable(direction)) {
		return {};
	}
	JPH::RRayCast ray(toJoltPoint(from), direction);
	JPH::AllHitCollisionCollector<JPH::CastRayCollector> collector;
	QueryFilter filter(world, flags, interior);
	worldQuery().CastRay(ray, raySettings(), collector, {}, {}, filter);
	std::vector<JPH::RayCastResult> kept;
	for (JPH::RayCastResult result : collector.mHits) {
		if (confirmed(ray, result)) {
			kept.push_back(result);
		}
	}
	std::sort(kept.begin(), kept.end(), [](const JPH::RayCastResult& first, const JPH::RayCastResult& second) {
		return first.mFraction < second.mFraction;
	});
	float water;
	bool wet = (flags & CollideWater) != 0 && waterAlong(from, to, water);
	std::vector<QueryHit> hits(std::min(kept.size() + (wet ? 1 : 0), size_t(size)));
	size_t next = 0;
	for (QueryHit& hit : hits) {
		if (wet && (next == kept.size() || water < kept[next].mFraction)) {
			hit.point = ray.GetPointOnRay(water);
			hit.normal = direction.GetZ() > 0.0f ? -JPH::Vec3::sAxisZ() : JPH::Vec3::sAxisZ();
			hit.type = Hit::Water;
			wet = false;
		} else {
			const JPH::RayCastResult& result = kept[next++];
			hit.point = ray.GetPointOnRay(result.mFraction);
			describe(result.mBodyID, hit);
			inspect(result.mBodyID, result.mSubShapeID2, direction, normal, hit);
		}
	}
	return hits;
}

bool bodyState(int index, A3D::BodyState& body) {
	const Body* own = findBody(index);
	if (own == nullptr) {
		return false;
	}
	JPH::BodyLockRead lock(state().system->GetBodyLockInterface(), own->id);
	if (!lock.Succeeded()) {
		return false;
	}
	const JPH::Body& moved = lock.GetBody();
	JPH::RVec3 position = moved.GetPosition();
	JPH::Quat rotation = moved.GetRotation();
	JPH::Vec3 velocity = moved.GetPointVelocity(position);
	JPH::Vec3 spin = moved.GetAngularVelocity();
	body.position = toPoint(position);
	body.rotation = GTAQuat(rotation.GetW(), -rotation.GetX(), -rotation.GetY(), -rotation.GetZ());
	body.velocity = Vector3(velocity.GetX(), velocity.GetY(), velocity.GetZ());
	body.spin = glm::degrees(Vector3(spin.GetX(), spin.GetY(), spin.GetZ()));
	body.objectid = own->sync == Sync::Object ? own->objectid : InvalidObject;
	return true;
}

int surfacesWithin(Vector3 low, Vector3 high, int world, uint32_t flags, int interior, A3D::Surface* surfaces, int size) {
	JPH::AABox box(JPH::Vec3(low.x, low.y, low.z), JPH::Vec3(high.x, high.y, high.z));
	if (state().system == nullptr || !box.IsValid() || !finite(low) || !finite(high)) {
		return 0;
	}
	SurfaceCollector collector(box, surfaces, size);
	worldQuery().CollectTransformedShapes(box, collector, {}, {}, QueryFilter(world, flags, interior));
	return collector.count;
}

void registerQueryNatives(AMX* amx) {
	amxapi::registerNatives(amx, natives, int(sizeof natives / sizeof natives[0]));
}

}
