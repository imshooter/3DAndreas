#include "physics.hpp"

#include <glm/gtc/type_ptr.hpp>

namespace physics {

namespace {

Vector3 vectorOf(const float value[3]) {
	return Vector3(value[0], value[1], value[2]);
}

RustPose poseOf(RustBody body) {
	RustPose pose{ { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f, 1.0f } };
	a3d_rust_body_pose(state().engine, body, &pose);
	return pose;
}

RustVelocity velocityOf(RustBody body) {
	RustVelocity velocity{};
	a3d_rust_body_velocity(state().engine, body, &velocity);
	return velocity;
}

}

bool nearZero(Vector3 value) {
	return glm::dot(value, value) <= 1.0e-12f;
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

int numberOf(const RustSide& side) {
	State& s = state();
	bool map = Kind(side.kind) == Kind::Map && side.index < s.placements.size();
	return map ? s.placements[side.index].modelid : int(side.index);
}

RustShape sphereOf(float radius) {
	float centre[3]{ 0.0f, 0.0f, 0.0f };
	return a3d_rust_sphere_shape(state().engine, radius, centre, 0);
}

RustShape boxOf(Vector3 size) {
	float centre[3]{ 0.0f, 0.0f, 0.0f };
	return a3d_rust_box_shape(state().engine, glm::value_ptr(size), centre, 0);
}

RustTagFields tagOf(Kind kind, int index, uint32_t collisions, int world, int interior) {
	return { uint8_t(kind), uint32_t(index), uint8_t(collisions & CollideAll), world, interior };
}

std::array<float, 4> quaternionOf(const glm::quat& rotation) {
	return { rotation.x, rotation.y, rotation.z, rotation.w };
}

Vector3 bodyPosition(RustBody body) {
	return vectorOf(poseOf(body).position);
}

glm::quat bodyRotation(RustBody body) {
	RustPose pose = poseOf(body);
	return glm::quat(pose.rotation[3], pose.rotation[0], pose.rotation[1], pose.rotation[2]);
}

Vector3 linearVelocity(RustBody body) {
	return vectorOf(velocityOf(body).linear);
}

Vector3 angularVelocity(RustBody body) {
	return vectorOf(velocityOf(body).angular);
}

void setBodyPosition(RustBody body, Vector3 position, bool wake) {
	a3d_rust_set_body_pose(state().engine, body, glm::value_ptr(position), nullptr, wake);
}

void setBodyRotation(RustBody body, const glm::quat& rotation, bool wake) {
	a3d_rust_set_body_pose(state().engine, body, nullptr, quaternionOf(rotation).data(), wake);
}

void setBodyPose(RustBody body, Vector3 position, const glm::quat& rotation, bool wake) {
	a3d_rust_set_body_pose(state().engine, body, glm::value_ptr(position), quaternionOf(rotation).data(), wake);
}

void setLinearVelocity(RustBody body, Vector3 velocity) {
	a3d_rust_set_body_velocity(state().engine, body, glm::value_ptr(velocity), nullptr, true);
}

void setVelocities(RustBody body, Vector3 linear, Vector3 angular) {
	a3d_rust_set_body_velocity(state().engine, body, glm::value_ptr(linear), glm::value_ptr(angular), false);
}

void moveKinematic(RustBody body, Vector3 position, const glm::quat& rotation) {
	a3d_rust_move_kinematic(state().engine, body, glm::value_ptr(position), quaternionOf(rotation).data());
}

void wakeAround(RustBody body) {
	a3d_rust_wake_around_body(state().engine, body);
}

RustReach reachOf(int world, uint32_t flags, int interior, RustBody first, RustBody second) {
	return { uint8_t(flags & CollideAll), world, interior, { first, second } };
}

}
