#include "physics.hpp"

#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>

#include <Server/Components/Vehicles/vehicle_models.hpp>

#include <algorithm>
#include <array>
#include <cmath>

namespace physics {

namespace {

enum class Part : int {
	FrontBumper,
	RearBumper,
	Roof,
	DriverSeat,
	PassengerSeat,
	DriverDoor,
	PassengerDoor,
	RearLeftDoor,
	RearRightDoor,
	PetrolCap,
	FrontLeftWheel,
	FrontRightWheel,
	RearLeftWheel,
	RearRightWheel,
	MiddleLeftWheel,
	MiddleRightWheel
};

/**
 * Why a vehicle does not fit at a place, the values of `A3D_FIT` in the include.
 */
enum class Fit : int {
	Fits,
	NotLand,
	NoGround,
	Uneven,
	Steep,
	Water,
	Taken
};

constexpr Part Wheels[] = { Part::FrontLeftWheel, Part::FrontRightWheel, Part::RearLeftWheel, Part::RearRightWheel, Part::MiddleLeftWheel, Part::MiddleRightWheel };

/**
 * Wheels in one line, as those of a bike, set no lean to a side.
 */
constexpr float InLine = 0.0001f;

/**
 * How far clear of its ground the body of a vehicle is tried for room, for a model whose body comes
 * nearer the ground than that.
 */
constexpr float RoomGap = 0.05f;


JPH::Vec3 joltVector(Vector3 vector) {
	return JPH::Vec3(vector.x, vector.y, vector.z);
}

Vector3 gameVector(JPH::Vec3Arg vector) {
	return Vector3(vector.GetX(), vector.GetY(), vector.GetZ());
}

bool modelInfo(int model, VehicleModelInfoType type, Vector3& value) {
	return Impl::getVehicleModelInfo(model, type, value) && (value.x != 0.0f || value.y != 0.0f || value.z != 0.0f);
}

bool partOffset(int model, int part, Vector3& offset) {
	Vector3 size;
	Vector3 info;
	if (!modelInfo(model, VehicleModelInfo_Size, size)) {
		return false;
	}
	switch (Part(part)) {
	case Part::FrontBumper:
		Impl::getVehicleModelInfo(model, VehicleModelInfo_FrontBumperZ, info);
		offset = Vector3(0.0f, size.y * 0.5f, info.z);
		return true;
	case Part::RearBumper:
		Impl::getVehicleModelInfo(model, VehicleModelInfo_RearBumperZ, info);
		offset = Vector3(0.0f, -size.y * 0.5f, info.z);
		return true;
	case Part::Roof:
		offset = Vector3(0.0f, 0.0f, size.z * 0.5f);
		return true;
	case Part::DriverSeat:
	case Part::PassengerSeat:
		if (!modelInfo(model, VehicleModelInfo_FrontSeat, info)) {
			return false;
		}
		offset = Vector3(Part(part) == Part::DriverSeat ? -std::abs(info.x) : std::abs(info.x), info.y, info.z);
		return true;
	case Part::DriverDoor:
	case Part::PassengerDoor:
		if (!modelInfo(model, VehicleModelInfo_FrontSeat, info)) {
			return false;
		}
		offset = Vector3(Part(part) == Part::DriverDoor ? -size.x * 0.5f : size.x * 0.5f, info.y, info.z);
		return true;
	case Part::RearLeftDoor:
	case Part::RearRightDoor:
		if (!modelInfo(model, VehicleModelInfo_RearSeat, info)) {
			return false;
		}
		offset = Vector3(Part(part) == Part::RearLeftDoor ? -size.x * 0.5f : size.x * 0.5f, info.y, info.z);
		return true;
	case Part::PetrolCap:
		if (!modelInfo(model, VehicleModelInfo_PetrolCap, info)) {
			return false;
		}
		offset = info;
		return true;
	case Part::FrontLeftWheel:
	case Part::FrontRightWheel:
		if (!modelInfo(model, VehicleModelInfo_WheelsFront, info)) {
			return false;
		}
		offset = Vector3(Part(part) == Part::FrontLeftWheel ? -std::abs(info.x) : std::abs(info.x), info.y, info.z);
		return true;
	case Part::RearLeftWheel:
	case Part::RearRightWheel:
		if (!modelInfo(model, VehicleModelInfo_WheelsRear, info)) {
			return false;
		}
		offset = Vector3(Part(part) == Part::RearLeftWheel ? -std::abs(info.x) : std::abs(info.x), info.y, info.z);
		return true;
	case Part::MiddleLeftWheel:
	case Part::MiddleRightWheel:
		if (!modelInfo(model, VehicleModelInfo_WheelsMid, info)) {
			return false;
		}
		offset = Vector3(Part(part) == Part::MiddleLeftWheel ? -std::abs(info.x) : std::abs(info.x), info.y, info.z);
		return true;
	}
	return false;
}

cell AMX_NATIVE_CALL A3D_GetOffsetPosition(AMX* amx, const cell* params) {
	JPH::Quat rotation = toJolt(readVector(params, 4));
	return writeVector(amx, params, 10, readVector(params, 1) + gameVector(rotation * joltVector(readVector(params, 7))));
}

cell AMX_NATIVE_CALL A3D_GetPositionOffset(AMX* amx, const cell* params) {
	JPH::Quat rotation = toJolt(readVector(params, 4));
	return writeVector(amx, params, 10, gameVector(rotation.Conjugated() * joltVector(readVector(params, 7) - readVector(params, 1))));
}

cell AMX_NATIVE_CALL A3D_GetOffsetRotation(AMX* amx, const cell* params) {
	JPH::Quat rotation = toJolt(readVector(params, 1)) * toJolt(readVector(params, 4));
	return writeVector(amx, params, 7, toEuler(rotation.Normalized()));
}

cell AMX_NATIVE_CALL A3D_GetLookRotation(AMX* amx, const cell* params) {
	Vector3 offset = readVector(params, 4) - readVector(params, 1);
	float flat = std::sqrt(offset.x * offset.x + offset.y * offset.y);
	if (flat <= 0.0f && offset.z == 0.0f) {
		return false;
	}
	JPH::Quat heading = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), std::atan2(-offset.x, offset.y));
	JPH::Quat pitch = JPH::Quat::sRotation(JPH::Vec3::sAxisX(), std::atan2(offset.z, flat));
	return writeVector(amx, params, 7, toEuler((heading * pitch).Normalized()));
}

/**
 * A vehicle and its rotation for Jolt.
 */
bool vehicleOf(cell vehicleid, host::VehicleView& vehicle, JPH::Quat& rotation) {
	if (!host::vehicle(vehicleid, vehicle, true)) {
		return false;
	}
	rotation = vehicleRotation(vehicle.rotation);
	return true;
}

cell AMX_NATIVE_CALL A3D_GetVehicleOffsetPosition(AMX* amx, const cell* params) {
	host::VehicleView vehicle;
	JPH::Quat rotation;
	if (!vehicleOf(params[1], vehicle, rotation)) {
		return false;
	}
	return writeVector(amx, params, 5, vehicle.position + gameVector(rotation * joltVector(readVector(params, 2))));
}

cell AMX_NATIVE_CALL A3D_GetVehiclePositionOffset(AMX* amx, const cell* params) {
	host::VehicleView vehicle;
	JPH::Quat rotation;
	if (!vehicleOf(params[1], vehicle, rotation)) {
		return false;
	}
	return writeVector(amx, params, 5, gameVector(rotation.Conjugated() * joltVector(readVector(params, 2) - vehicle.position)));
}

cell AMX_NATIVE_CALL A3D_GetVehiclePartPosition(AMX* amx, const cell* params) {
	host::VehicleView vehicle;
	JPH::Quat rotation;
	Vector3 offset;
	if (!vehicleOf(params[1], vehicle, rotation) || !partOffset(vehicle.model, params[2], offset)) {
		return false;
	}
	return writeVector(amx, params, 3, vehicle.position + gameVector(rotation * joltVector(offset)));
}

cell AMX_NATIVE_CALL A3D_GetVehicleRestHeight(AMX* amx, const cell* params) {
	const A3D::VehicleTraits* traits = vehicleTraits(params[1]);
	float height = traits != nullptr ? traits->height : 0.0f;
	return amx_ftoc(height);
}

cell AMX_NATIVE_CALL A3D_FitVehicle(AMX* amx, const cell* params) {
	int model = params[1];
	Vector3 place = readVector(params, 2);
	float angle = readFloat(params, 5);
	float slope = readFloat(params, 11);
	float step = readFloat(params, 12);
	float reach = readFloat(params, 13);
	JPH::Vec3 margins(std::max(readFloat(params, 14), 0.0f), std::max(readFloat(params, 15), 0.0f), 0.0f);
	int world = params[16];
	uint32_t flags = uint32_t(params[17]);
	int interior = params[18];
	auto answer = [amx, params](Fit fit) {
		writeCell(amx, params[10], cell(fit));
		return cell(fit == Fit::Fits);
	};
	const A3D::VehicleTraits* traits = vehicleTraits(model);
	JPH::ShapeRefC shape = traits != nullptr ? vehicleShape(model) : nullptr;
	if (shape == nullptr) {
		return answer(Fit::NotLand);
	}
	if (!finite(place) || !finite(angle) || !finite(reach) || reach <= 0.0f || !finite(gameVector(margins))) {
		return answer(Fit::NoGround);
	}
	JPH::Quat heading = toJolt(Vector3(0.0f, 0.0f, angle));
	uint32_t ground = flags & (CollideMap | CollideStatic | CollideObjects);
	float climb = std::tan(JPH::DegreesToRadians(std::clamp(slope, 0.0f, 89.0f)));
	std::array<Vector3, std::size(Wheels)> wheels;
	size_t count = 0;
	for (Part part : Wheels) {
		Vector3 offset;
		if (!partOffset(model, int(part), offset) || std::any_of(wheels.begin(), wheels.begin() + count, [offset](Vector3 wheel) { return wheel.x == offset.x && wheel.y == offset.y; })) {
			continue;
		}
		JPH::Vec3 aside = heading * JPH::Vec3(offset.x, offset.y, 0.0f);
		Vector3 under(place.x + aside.GetX(), place.y + aside.GetY(), place.z);
		float z;
		if (!findGround(under + Vector3(0.0f, 0.0f, reach), reach * 2.0f, world, ground, interior, z)) {
			return answer(Fit::NoGround);
		}
		float rise = std::max(step, 0.0f) + std::sqrt(offset.x * offset.x + offset.y * offset.y) * climb;
		float below;
		if (z > place.z + rise && findGround(under + Vector3(0.0f, 0.0f, rise), reach + rise, world, ground, interior, below)) {
			z = below;
		}
		wheels[count++] = Vector3(offset.x, offset.y, z);
	}
	if (count < 2) {
		return answer(Fit::NotLand);
	}

	auto plane = [&wheels, count](size_t skipped, bool& tilts) {
		Vector3 mean(0.0f);
		for (size_t i = 0; i != count; ++i) {
			mean += i != skipped ? wheels[i] : Vector3(0.0f);
		}
		mean /= float(count - (skipped < count ? 1 : 0));
		float uu = 0.0f;
		float vv = 0.0f;
		float uv = 0.0f;
		float ug = 0.0f;
		float vg = 0.0f;
		for (size_t i = 0; i != count; ++i) {
			Vector3 off = wheels[i] - mean;
			if (i == skipped) {
				continue;
			}
			uu += off.x * off.x;
			vv += off.y * off.y;
			uv += off.x * off.y;
			ug += off.x * off.z;
			vg += off.y * off.z;
		}
		float determinant = uu * vv - uv * uv;
		float across = determinant > InLine ? (ug * vv - vg * uv) / determinant : 0.0f;
		float along = determinant > InLine ? (vg * uu - ug * uv) / determinant : vv > InLine ? vg / vv : 0.0f;
		tilts = determinant > InLine;
		return Vector3(mean.z - across * mean.x - along * mean.y, across, along);
	};
	bool tilts;
	Vector3 surface = plane(count, tilts);
	float lean = std::sqrt(1.0f + surface.y * surface.y + surface.z * surface.z);
	JPH::Vec3 up = heading * JPH::Vec3(-surface.y, -surface.z, 1.0f).Normalized();
	JPH::Quat rotation = (JPH::Quat::sFromTo(JPH::Vec3::sAxisZ(), up) * heading).Normalized();
	float placeZ = surface.x + traits->height * lean;

	writeFloat(amx, params[6], placeZ);
	writeVector(amx, params, 7, toEuler(rotation));
	for (size_t i = 0; tilts && count > 3 && i != count; ++i) {
		bool others;
		Vector3 rest = plane(i, others);
		if (others && std::abs(wheels[i].z - (rest.x + rest.y * wheels[i].x + rest.z * wheels[i].y)) > step) {
			return answer(Fit::Uneven);
		}
	}
	if (std::acos(1.0f / lean) > JPH::DegreesToRadians(slope)) {
		return answer(Fit::Steep);
	}
	float clearance = traits->height + shape->GetLocalBounds().mMin.GetZ() + shape->GetCenterOfMass().GetZ();
	float level;
	bool under = waterLevel(place.x, place.y, level) && level > surface.x + std::max(clearance, 0.0f);
	if (under && (level <= placeZ || !mapBetween(Vector3(place.x, place.y, level), Vector3(place.x, place.y, placeZ), world))) {
		return answer(Fit::Water);
	}
	JPH::RVec3 centre = JPH::RVec3(place.x, place.y, placeZ) + up * std::max(RoomGap - clearance, 0.0f);
	JPH::RMat44 transform = JPH::RMat44::sRotationTranslation(rotation, centre);
	JPH::AABox bounds = shape->GetLocalBounds();
	JPH::Vec3 half = bounds.GetExtent() + margins;
	JPH::BoxShape box(half, std::min(JPH::cDefaultConvexRadius, half.ReduceMin()));
	box.SetEmbedded();
	bool boxed = margins.GetX() > 0.0f || margins.GetY() > 0.0f;
	const JPH::Shape* room = boxed ? static_cast<const JPH::Shape*>(&box) : shape.GetPtr();
	JPH::RMat44 roomPlace = boxed ? transform.PreTranslated(shape->GetCenterOfMass() + bounds.GetCenter()) : transform;
	if (touching(room, roomPlace, world, flags, interior)) {
		return answer(Fit::Taken);
	}
	if ((flags & CollideVehicles) == 0) {
		return answer(Fit::Fits);
	}
	State& s = state();
	JPH::CollideShapeSettings settings;
	host::readVehicles();
	for (int vehicleid : s.bodilessVehicles) {
		host::VehicleView vehicle;
		if (!host::vehicle(vehicleid, vehicle, true) || (world >= 0 && vehicle.world != world) || (interior >= 0 && vehicle.interior != interior)) {
			continue;
		}
		JPH::ShapeRefC other = vehicleShape(vehicle.model);
		if (other == nullptr) {
			continue;
		}
		JPH::AnyHitCollisionCollector<JPH::CollideShapeCollector> collector;
		JPH::RMat44 placed = JPH::RMat44::sRotationTranslation(vehicleRotation(vehicle.rotation), JPH::RVec3(vehicle.position.x, vehicle.position.y, vehicle.position.z));
		JPH::CollisionDispatch::sCollideShapeVsShape(room, other, JPH::Vec3::sReplicate(1.0f), JPH::Vec3::sReplicate(1.0f), roomPlace.PreTranslated(room->GetCenterOfMass()), placed.PreTranslated(other->GetCenterOfMass()), {}, {}, settings, collector);
		if (collector.HadHit()) {
			return answer(Fit::Taken);
		}
	}
	return answer(Fit::Fits);
}

cell AMX_NATIVE_CALL A3D_EulerToQuaternion(AMX* amx, const cell* params) {
	GTAQuat rotation(readVector(params, 1));
	writeFloat(amx, params[4], rotation.q.w);
	writeFloat(amx, params[5], rotation.q.x);
	writeFloat(amx, params[6], rotation.q.y);
	return writeFloat(amx, params[7], rotation.q.z);
}

cell AMX_NATIVE_CALL A3D_QuaternionToEuler(AMX* amx, const cell* params) {
	JPH::Quat rotation(-readFloat(params, 2), -readFloat(params, 3), -readFloat(params, 4), readFloat(params, 1));
	return writeVector(amx, params, 5, toEuler(rotation));
}

cell AMX_NATIVE_CALL A3D_GetSurfaceRotation(AMX* amx, const cell* params) {
	Vector3 normal = readVector(params, 1);
	JPH::Vec3 up(normal.x, normal.y, normal.z);
	if (up.IsNearZero()) {
		return false;
	}
	JPH::Quat tilt = JPH::Quat::sFromTo(JPH::Vec3::sAxisZ(), up.Normalized());
	JPH::Quat rotation = tilt * toJolt(Vector3(0.0f, 0.0f, readFloat(params, 7)));
	return writeVector(amx, params, 4, toEuler(rotation.Normalized()));
}

cell AMX_NATIVE_CALL A3D_GetReflection(AMX* amx, const cell* params) {
	Vector3 direction = readVector(params, 1);
	Vector3 normal = readVector(params, 4);
	float length = glm::length(normal);
	if (length <= 0.0f) {
		return false;
	}
	normal /= length;
	return writeVector(amx, params, 7, direction - normal * (2.0f * glm::dot(direction, normal)));
}

const AMX_NATIVE_INFO natives[] = {
	{ "A3D_EulerToQuaternion", A3D_EulerToQuaternion },
	{ "A3D_QuaternionToEuler", A3D_QuaternionToEuler },
	{ "A3D_GetSurfaceRotation", A3D_GetSurfaceRotation },
	{ "A3D_GetReflection", A3D_GetReflection },
	{ "A3D_GetOffsetPosition", A3D_GetOffsetPosition },
	{ "A3D_GetPositionOffset", A3D_GetPositionOffset },
	{ "A3D_GetOffsetRotation", A3D_GetOffsetRotation },
	{ "A3D_GetLookRotation", A3D_GetLookRotation },
	{ "A3D_GetVehicleOffsetPosition", A3D_GetVehicleOffsetPosition },
	{ "A3D_GetVehiclePositionOffset", A3D_GetVehiclePositionOffset },
	{ "A3D_GetVehiclePartPosition", A3D_GetVehiclePartPosition },
	{ "A3D_GetVehicleRestHeight", A3D_GetVehicleRestHeight },
	{ "A3D_FitVehicle", A3D_FitVehicle },
};

}

void registerGeometryNatives(AMX* amx) {
	amxapi::registerNatives(amx, natives, int(sizeof natives / sizeof natives[0]));
}

}
