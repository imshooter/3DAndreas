#include "physics.hpp"

#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <cmath>

namespace physics {

float readFloat(const cell* params, int index) {
	return amx_ctof(params[index]);
}

bool finite(float value) {
	return std::isfinite(value);
}

bool finite(Vector3 value) {
	return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

bool finite(const glm::quat& value) {
	return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z) && std::isfinite(value.w);
}

cell optional(const cell* params, int index, cell fallback) {
	return params[0] >= cell(index * sizeof(cell)) ? params[index] : fallback;
}

float optionalFloat(const cell* params, int index, float fallback) {
	return params[0] >= cell(index * sizeof(cell)) ? readFloat(params, index) : fallback;
}

Vector3 readVector(const cell* params, int index) {
	return Vector3(amx_ctof(params[index]), amx_ctof(params[index + 1]), amx_ctof(params[index + 2]));
}

cell* addressOf(AMX* amx, cell address) {
	State& s = state();
	IPawnScript* script = s.pawn->getScript(amx);
	cell* target = nullptr;
	if (script == nullptr || script->GetAddr(address, &target) != AMX_ERR_NONE) {
		return nullptr;
	}
	return target;
}

bool writeCell(AMX* amx, cell address, cell value) {
	cell* target = addressOf(amx, address);
	if (target == nullptr) {
		return false;
	}
	*target = value;
	return true;
}

bool writeFloat(AMX* amx, cell address, float value) {
	return writeCell(amx, address, amx_ftoc(value));
}

bool writeVector(AMX* amx, const cell* params, int index, Vector3 value) {
	return writeFloat(amx, params[index], value.x) && writeFloat(amx, params[index + 1], value.y) && writeFloat(amx, params[index + 2], value.z);
}

namespace {

constexpr float KeepRotation = -1000.0f;

Body* movingBody(const cell* params) {
	Body* body = findBody(params[1]);
	return body != nullptr && body->kind == Kind::Object ? body : nullptr;
}

/**
 * @brief      Create a body of a shape made for it alone; the body keeps the shape.
 */
cell createOwnShape(AMX* amx, RustShape shape, int modelid, Vector3 position, const glm::quat& rotation, float mass, int world, int interior, Kind kind) {
	int phys = createBody(amx, shape, modelid, position, rotation, mass, world, interior, kind);
	a3d_rust_forget_shape(state().engine, shape);
	return phys;
}

bool positive(float value) {
	return value > 0.0f && finite(value);
}

bool positive(Vector3 size) {
	return size.x > 0.0f && size.y > 0.0f && size.z > 0.0f && finite(size);
}

cell AMX_NATIVE_CALL A3D_CreateObject(AMX* amx, const cell* params) {
	RustShape shape = dynamicShape(params[1]);
	if (shape == NoShape) {
		return InvalidPhys;
	}
	const ModelSettings& model = modelValues(params[1], shape);
	float mass = readFloat(params, 8);
	if (mass <= 0.0f) {
		mass = model.mass.value_or(0.0f);
	}
	return createBody(amx, shape, params[1], readVector(params, 2), toQuat(readVector(params, 5)), mass, params[9], optional(params, 10, -1), Kind::Object, &model);
}

cell AMX_NATIVE_CALL A3D_CreateSphere(AMX* amx, const cell* params) {
	float radius = readFloat(params, 2);
	if (!positive(radius)) {
		return InvalidPhys;
	}
	return createOwnShape(amx, sphereOf(radius), params[1], readVector(params, 3), NoTurn, readFloat(params, 6), params[7], optional(params, 8, -1), Kind::Object);
}

cell AMX_NATIVE_CALL A3D_CreateBox(AMX* amx, const cell* params) {
	Vector3 size = readVector(params, 2);
	if (!positive(size)) {
		return InvalidPhys;
	}
	return createOwnShape(amx, boxOf(size), params[1], readVector(params, 5), toQuat(readVector(params, 8)), readFloat(params, 11), params[12], optional(params, 13, -1), Kind::Object);
}

cell AMX_NATIVE_CALL A3D_CreateStaticObject(AMX* amx, const cell* params) {
	RustShape shape = staticShape(params[1]);
	if (shape == NoShape) {
		return InvalidPhys;
	}
	return createBody(amx, shape, params[1], readVector(params, 2), toQuat(readVector(params, 5)), 0.0f, params[8], optional(params, 9, -1), Kind::Static);
}

cell AMX_NATIVE_CALL A3D_CreateStaticBox(AMX* amx, const cell* params) {
	Vector3 size = readVector(params, 1);
	if (!positive(size)) {
		return InvalidPhys;
	}
	return createOwnShape(amx, boxOf(size), -1, readVector(params, 4), toQuat(readVector(params, 7)), 0.0f, params[10], optional(params, 11, -1), Kind::Static);
}

cell AMX_NATIVE_CALL A3D_CreateStaticCylinder(AMX* amx, const cell* params) {
	float radius = readFloat(params, 1);
	float height = readFloat(params, 2);
	if (!positive(radius) || !positive(height)) {
		return InvalidPhys;
	}
	float centre[3]{ 0.0f, 0.0f, 0.0f };
	RustShape cylinder = a3d_rust_cylinder_shape(state().engine, height * 0.5f, radius, 2, centre, 0);
	return createOwnShape(amx, cylinder, -1, readVector(params, 3), toQuat(readVector(params, 6)), 0.0f, params[9], optional(params, 10, -1), Kind::Static);
}

cell AMX_NATIVE_CALL A3D_CreateZone(AMX* amx, const cell* params) {
	Vector3 size = readVector(params, 1);
	if (!positive(size)) {
		return InvalidPhys;
	}
	return createOwnShape(amx, boxOf(size), -1, readVector(params, 4), toQuat(readVector(params, 7)), 0.0f, params[10], optional(params, 11, -1), Kind::Zone);
}

cell AMX_NATIVE_CALL A3D_CreateZoneSphere(AMX* amx, const cell* params) {
	float radius = readFloat(params, 1);
	if (!positive(radius)) {
		return InvalidPhys;
	}
	return createOwnShape(amx, sphereOf(radius), -1, readVector(params, 2), NoTurn, 0.0f, params[5], optional(params, 6, -1), Kind::Zone);
}

cell AMX_NATIVE_CALL A3D_DestroyObject(AMX* amx, const cell* params) {
	return destroyBody(params[1]);
}

cell AMX_NATIVE_CALL A3D_IsValidObject(AMX* amx, const cell* params) {
	return findBody(params[1]) != nullptr;
}

cell AMX_NATIVE_CALL A3D_SetVelocity(AMX* amx, const cell* params) {
	Body* body = movingBody(params);
	Vector3 velocity = readVector(params, 2);
	if (body == nullptr || !finite(velocity)) {
		return false;
	}
	setLinearVelocity(body->id, velocity);
	return true;
}

cell AMX_NATIVE_CALL A3D_GetVelocity(AMX* amx, const cell* params) {
	Body* body = movingBody(params);
	if (body == nullptr) {
		return false;
	}
	return writeVector(amx, params, 2, linearVelocity(body->id));
}

cell AMX_NATIVE_CALL A3D_GetSpeed(AMX* amx, const cell* params) {
	Body* body = movingBody(params);
	float speed = body == nullptr ? 0.0f : glm::length(linearVelocity(body->id));
	return amx_ftoc(speed);
}

cell AMX_NATIVE_CALL A3D_GetMoveAngle(AMX* amx, const cell* params) {
	Body* body = movingBody(params);
	if (body == nullptr) {
		float none = 0.0f;
		return amx_ftoc(none);
	}
	Vector3 velocity = linearVelocity(body->id);
	float angle = glm::degrees(std::atan2(-velocity.x, velocity.y));
	if (angle < 0.0f) {
		angle += 360.0f;
	}
	return amx_ftoc(angle);
}

cell AMX_NATIVE_CALL A3D_ApplyImpulse(AMX* amx, const cell* params) {
	Body* body = movingBody(params);
	Vector3 impulse = readVector(params, 2);
	if (body == nullptr || !finite(impulse)) {
		return false;
	}
	a3d_rust_apply_impulse(state().engine, body->id, glm::value_ptr(impulse));
	return true;
}

cell AMX_NATIVE_CALL A3D_SetAcceleration(AMX* amx, const cell* params) {
	Body* body = movingBody(params);
	Vector3 acceleration = readVector(params, 2);
	if (body == nullptr || !finite(acceleration)) {
		return false;
	}
	setAcceleration(params[1], acceleration);
	a3d_rust_wake_body(state().engine, body->id);
	return true;
}

cell AMX_NATIVE_CALL A3D_SetGravity(AMX* amx, const cell* params) {
	Body* body = movingBody(params);
	float gravity = readFloat(params, 2);
	if (body == nullptr || !finite(gravity)) {
		return false;
	}
	a3d_rust_set_gravity_scale(state().engine, body->id, gravity / StandardGravity);
	return true;
}

cell AMX_NATIVE_CALL A3D_SetRollingFriction(AMX* amx, const cell* params) {
	Body* body = movingBody(params);
	float deceleration = readFloat(params, 2);
	if (body == nullptr || deceleration < 0.0f || !finite(deceleration)) {
		return false;
	}
	body->rollingFriction = deceleration;
	State& s = state();
	s.rolling.erase(std::remove(s.rolling.begin(), s.rolling.end(), params[1]), s.rolling.end());
	if (deceleration > 0.0f) {
		s.rolling.push_back(params[1]);
	}
	return true;
}

cell AMX_NATIVE_CALL A3D_SetPlanar(AMX* amx, const cell* params) {
	Body* body = movingBody(params);
	if (body == nullptr) {
		return false;
	}
	a3d_rust_set_planar(state().engine, body->id, params[2] != 0);
	return true;
}

cell AMX_NATIVE_CALL A3D_SetCollisions(AMX* amx, const cell* params) {
	Body* body = movingBody(params);
	if (body == nullptr) {
		return false;
	}
	body->collisions = uint32_t(params[2]) & CollideAll;
	regroupBody(*body);
	a3d_rust_wake_body(state().engine, body->id);
	return true;
}

cell AMX_NATIVE_CALL A3D_GetCollisions(AMX* amx, const cell* params) {
	Body* body = movingBody(params);
	return body == nullptr ? 0 : cell(body->collisions);
}

cell AMX_NATIVE_CALL A3D_SetCollisionSpeed(AMX* amx, const cell* params) {
	Body* body = movingBody(params);
	float speed = readFloat(params, 2);
	if (body == nullptr || speed < 0.0f || !finite(speed)) {
		return false;
	}
	body->collisionSpeed = speed;
	return true;
}

cell AMX_NATIVE_CALL A3D_SetWorld(AMX* amx, const cell* params) {
	Body* body = findBody(params[1]);
	if (body == nullptr) {
		return false;
	}
	body->world = params[2];
	regroupBody(*body);
	if (body->kind == Kind::Object) {
		a3d_rust_wake_body(state().engine, body->id);
	}
	return true;
}

cell AMX_NATIVE_CALL A3D_GetWorld(AMX* amx, const cell* params) {
	Body* body = findBody(params[1]);
	return body == nullptr ? -1 : cell(body->world);
}

cell AMX_NATIVE_CALL A3D_SetInterior(AMX* amx, const cell* params) {
	Body* body = findBody(params[1]);
	if (body == nullptr) {
		return false;
	}
	body->interior = params[2];
	regroupBody(*body);
	if (body->kind == Kind::Object) {
		a3d_rust_wake_body(state().engine, body->id);
	}
	return true;
}

cell AMX_NATIVE_CALL A3D_GetInterior(AMX* amx, const cell* params) {
	Body* body = findBody(params[1]);
	return body == nullptr ? -1 : cell(body->interior);
}

cell AMX_NATIVE_CALL A3D_GetPosition(AMX* amx, const cell* params) {
	Body* body = findBody(params[1]);
	if (body == nullptr) {
		return false;
	}
	return writeVector(amx, params, 2, bodyPosition(body->id));
}

cell AMX_NATIVE_CALL A3D_SetPosition(AMX* amx, const cell* params) {
	Body* body = findBody(params[1]);
	Vector3 position = readVector(params, 2);
	if (body == nullptr || !finite(position)) {
		return false;
	}
	stopTravel(params[1]);
	if (body->kind != Kind::Zone) {
		wakeAround(body->id);
	}
	setBodyPosition(body->id, position, body->kind == Kind::Object);
	if (body->kind == Kind::Static) {
		wakeAround(body->id);
	}
	syncTeleport(*body);
	return true;
}

cell AMX_NATIVE_CALL A3D_GetRotation(AMX* amx, const cell* params) {
	Body* body = findBody(params[1]);
	if (body == nullptr) {
		return false;
	}
	return writeVector(amx, params, 2, toEuler(bodyRotation(body->id)));
}

cell AMX_NATIVE_CALL A3D_SetRotation(AMX* amx, const cell* params) {
	Body* body = findBody(params[1]);
	Vector3 rotation = readVector(params, 2);
	if (body == nullptr || !finite(rotation)) {
		return false;
	}
	stopTravel(params[1]);
	if (body->kind != Kind::Zone) {
		wakeAround(body->id);
	}
	setBodyRotation(body->id, toQuat(rotation), body->kind == Kind::Object);
	if (body->kind == Kind::Static) {
		wakeAround(body->id);
	}
	syncTeleport(*body);
	return true;
}

cell AMX_NATIVE_CALL A3D_SetFriction(AMX* amx, const cell* params) {
	Body* body = findBody(params[1]);
	float friction = readFloat(params, 2);
	if (body == nullptr || !finite(friction)) {
		return false;
	}
	a3d_rust_set_friction(state().engine, body->id, friction);
	return true;
}

cell AMX_NATIVE_CALL A3D_SetBounce(AMX* amx, const cell* params) {
	Body* body = findBody(params[1]);
	float bounce = readFloat(params, 2);
	if (body == nullptr || !finite(bounce)) {
		return false;
	}
	a3d_rust_set_restitution(state().engine, body->id, bounce);
	return true;
}

cell AMX_NATIVE_CALL A3D_SetDamping(AMX* amx, const cell* params) {
	Body* body = movingBody(params);
	float linear = readFloat(params, 2);
	float angular = readFloat(params, 3);
	if (body == nullptr || !finite(linear) || !finite(angular)) {
		return false;
	}
	a3d_rust_set_damping(state().engine, body->id, linear, angular);
	return true;
}

cell AMX_NATIVE_CALL A3D_SetBuoyancy(AMX* amx, const cell* params) {
	Body* body = movingBody(params);
	float buoyancy = readFloat(params, 2);
	float drag = readFloat(params, 3);
	if (body == nullptr || buoyancy < 0.0f || drag < 0.0f || !finite(buoyancy) || !finite(drag)) {
		return false;
	}
	setBuoyancy(params[1], buoyancy, drag);
	a3d_rust_wake_body(state().engine, body->id);
	return true;
}

cell AMX_NATIVE_CALL A3D_SetSyncError(AMX* amx, const cell* params) {
	Body* body = movingBody(params);
	float error = readFloat(params, 2);
	if (body == nullptr || !positive(error)) {
		return false;
	}
	body->syncError = error;
	return true;
}

cell AMX_NATIVE_CALL A3D_IsMoving(AMX* amx, const cell* params) {
	State& s = state();
	Body* body = findBody(params[1]);
	if (body == nullptr) {
		return false;
	}
	if (body->kind != Kind::Object) {
		return std::find(s.travelling.begin(), s.travelling.end(), params[1]) != s.travelling.end();
	}
	return a3d_rust_is_awake(s.engine, body->id);
}

cell AMX_NATIVE_CALL A3D_MoveObject(AMX* amx, const cell* params) {
	Body* body = findBody(params[1]);
	Vector3 target = readVector(params, 2);
	float speed = readFloat(params, 5);
	Vector3 rotation(optionalFloat(params, 6, KeepRotation), optionalFloat(params, 7, KeepRotation), optionalFloat(params, 8, KeepRotation));
	if (body == nullptr || body->kind == Kind::Object || !finite(target) || !finite(speed) || speed <= 0.0f || !finite(rotation)) {
		return 0;
	}
	Vector3 current = toEuler(bodyRotation(body->id));
	for (int axis = 0; axis != 3; ++axis) {
		if (rotation[axis] == KeepRotation) {
			rotation[axis] = current[axis];
		}
	}
	return travel(params[1], target, speed, toQuat(rotation));
}

cell AMX_NATIVE_CALL A3D_StopObject(AMX* amx, const cell* params) {
	return findBody(params[1]) != nullptr && stopTravel(params[1]);
}

cell AMX_NATIVE_CALL A3D_GetObjectID(AMX* amx, const cell* params) {
	Body* body = findBody(params[1]);
	if (body == nullptr || body->sync != Sync::Object) {
		return InvalidObject;
	}
	return body->objectid;
}

cell AMX_NATIVE_CALL A3D_AttachDynamicObject(AMX* amx, const cell* params) {
	Body* body = movingBody(params);
	if (body == nullptr) {
		return false;
	}
	hideBody(*body);
	body->sync = Sync::Script;
	body->objectid = params[2];
	syncTeleport(*body);
	return true;
}

cell* findKeyed(Body& body, cell slot) {
	if (!body.keyed) {
		return nullptr;
	}
	for (auto& entry : *body.keyed) {
		if (entry.first == slot) {
			return &entry.second;
		}
	}
	return nullptr;
}

bool isSlot(cell slot) {
	return slot >= 0 && slot < ExtraSlots;
}

bool isKey(cell slot) {
	return (slot & ExtraKeyFlag) != 0 && slot > 0;
}

cell AMX_NATIVE_CALL A3D_SetExtra(AMX* amx, const cell* params) {
	Body* body = findBody(params[1]);
	if (body == nullptr) {
		return false;
	}
	if (isSlot(params[2])) {
		body->extra[size_t(params[2])] = params[3];
		return true;
	}
	if (!isKey(params[2])) {
		return false;
	}
	cell* value = findKeyed(*body, params[2]);
	if (value != nullptr) {
		*value = params[3];
		return true;
	}
	if (!body->keyed) {
		body->keyed.reset(new std::vector<std::pair<cell, cell>>());
	}
	body->keyed->emplace_back(params[2], params[3]);
	return true;
}

cell AMX_NATIVE_CALL A3D_GetExtra(AMX* amx, const cell* params) {
	Body* body = findBody(params[1]);
	if (body == nullptr) {
		return 0;
	}
	if (isSlot(params[2])) {
		return body->extra[size_t(params[2])];
	}
	cell* value = isKey(params[2]) ? findKeyed(*body, params[2]) : nullptr;
	return value != nullptr ? *value : 0;
}

cell AMX_NATIVE_CALL A3D_HasExtra(AMX* amx, const cell* params) {
	Body* body = findBody(params[1]);
	if (body == nullptr) {
		return false;
	}
	return isSlot(params[2]) || (isKey(params[2]) && findKeyed(*body, params[2]) != nullptr);
}

cell AMX_NATIVE_CALL A3D_RemoveExtra(AMX* amx, const cell* params) {
	Body* body = findBody(params[1]);
	if (body == nullptr) {
		return false;
	}
	if (isSlot(params[2])) {
		body->extra[size_t(params[2])] = 0;
		return true;
	}
	if (!isKey(params[2]) || !body->keyed) {
		return false;
	}
	for (auto entry = body->keyed->begin(); entry != body->keyed->end(); ++entry) {
		if (entry->first == params[2]) {
			body->keyed->erase(entry);
			return true;
		}
	}
	return false;
}

cell AMX_NATIVE_CALL A3D_GetStats(AMX* amx, const cell* params) {
	State& s = state();
	IPawnScript* script = s.pawn->getScript(amx);
	cell* active = nullptr;
	cell* updates = nullptr;
	if (script == nullptr || script->GetAddr(params[1], &active) != AMX_ERR_NONE || script->GetAddr(params[2], &updates) != AMX_ERR_NONE) {
		return false;
	}
	int players = int(std::count_if(s.playerBodies.begin(), s.playerBodies.end(), [](RustBody id) {
		return id != NoBody;
	}));
	RustBodies awake{};
	a3d_rust_awake_bodies(s.engine, &awake);
	*active = cell(awake.count) - players;
	*updates = cell(s.updates);
	return writeFloat(amx, params[3], float(s.milliseconds));
}

const AMX_NATIVE_INFO natives[] = {
	{ "A3D_CreateObject", A3D_CreateObject },
	{ "A3D_CreateSphere", A3D_CreateSphere },
	{ "A3D_CreateBox", A3D_CreateBox },
	{ "A3D_CreateStaticObject", A3D_CreateStaticObject },
	{ "A3D_CreateStaticBox", A3D_CreateStaticBox },
	{ "A3D_CreateStaticCylinder", A3D_CreateStaticCylinder },
	{ "A3D_CreateZone", A3D_CreateZone },
	{ "A3D_CreateZoneSphere", A3D_CreateZoneSphere },
	{ "A3D_DestroyObject", A3D_DestroyObject },
	{ "A3D_IsValidObject", A3D_IsValidObject },
	{ "A3D_SetVelocity", A3D_SetVelocity },
	{ "A3D_GetVelocity", A3D_GetVelocity },
	{ "A3D_GetSpeed", A3D_GetSpeed },
	{ "A3D_GetMoveAngle", A3D_GetMoveAngle },
	{ "A3D_ApplyImpulse", A3D_ApplyImpulse },
	{ "A3D_SetAcceleration", A3D_SetAcceleration },
	{ "A3D_SetGravity", A3D_SetGravity },
	{ "A3D_SetRollingFriction", A3D_SetRollingFriction },
	{ "A3D_SetPlanar", A3D_SetPlanar },
	{ "A3D_SetCollisions", A3D_SetCollisions },
	{ "A3D_GetCollisions", A3D_GetCollisions },
	{ "A3D_SetCollisionSpeed", A3D_SetCollisionSpeed },
	{ "A3D_SetWorld", A3D_SetWorld },
	{ "A3D_GetWorld", A3D_GetWorld },
	{ "A3D_SetInterior", A3D_SetInterior },
	{ "A3D_GetInterior", A3D_GetInterior },
	{ "A3D_GetPosition", A3D_GetPosition },
	{ "A3D_SetPosition", A3D_SetPosition },
	{ "A3D_GetRotation", A3D_GetRotation },
	{ "A3D_SetRotation", A3D_SetRotation },
	{ "A3D_SetFriction", A3D_SetFriction },
	{ "A3D_SetBounce", A3D_SetBounce },
	{ "A3D_SetDamping", A3D_SetDamping },
	{ "A3D_SetBuoyancy", A3D_SetBuoyancy },
	{ "A3D_SetSyncError", A3D_SetSyncError },
	{ "A3D_IsMoving", A3D_IsMoving },
	{ "A3D_MoveObject", A3D_MoveObject },
	{ "A3D_StopObject", A3D_StopObject },
	{ "A3D_GetObjectID", A3D_GetObjectID },
	{ "A3D_AttachDynamicObject", A3D_AttachDynamicObject },
	{ "A3D_SetExtra", A3D_SetExtra },
	{ "A3D_GetExtra", A3D_GetExtra },
	{ "A3D_HasExtra", A3D_HasExtra },
	{ "A3D_RemoveExtra", A3D_RemoveExtra },
	{ "A3D_GetStats", A3D_GetStats },
};

}

void registerNatives(IPawnScript& script) {
	script.Register(natives, int(sizeof natives / sizeof natives[0]));
	registerQueryNatives(script);
	registerMapNatives(script);
	registerGeometryNatives(script);
	registerProbeNatives(script);
	registerScreenNatives(script);
	registerRouteNatives(script);
	registerWalkNatives(script);
	registerDiscNatives(script);
}

}
