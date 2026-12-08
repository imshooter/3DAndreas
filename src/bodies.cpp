#include "physics.hpp"

#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>

namespace physics {

namespace {

constexpr float PlayerHalfHeight = 0.55f;
constexpr float PlayerRadius = 0.35f;
constexpr int MaxStepsPerTick = 4;
constexpr float MinimumReach = 0.1f;
constexpr float MinimumTravel = 0.001f;
constexpr float PlayerMass = 80.0f;
constexpr float PlayerCatchUp = 1.0f;
constexpr float PlayerLag = 1.0f;

void queueCollision(const RustCollision& touch) {
	if (Kind(touch.body.kind) != Kind::Object) {
		return;
	}
	const Body* body = findBody(int(touch.body.index));
	if (body == nullptr || body->id != touch.body.body || touch.speed < body->collisionSpeed || Kind(touch.other.kind) == Kind::Zone) {
		return;
	}
	Collision collision;
	collision.hit = hitOf(Kind(touch.other.kind));
	collision.hitid = numberOf(touch.other);
	collision.phys = int(touch.body.index);
	collision.id = touch.body.body;
	collision.point = Vector3(touch.point[0], touch.point[1], touch.point[2]);
	collision.speed = touch.speed;
	state().collisions.push_back(collision);
}

void queueCrossing(const RustCrossing& crossing) {
	if (Kind(crossing.body.kind) != Kind::Object) {
		return;
	}
	state().crossings.push_back({ int(crossing.zone.index), crossing.zone.body, int(crossing.body.index), crossing.body.body, crossing.entered });
}

void queueEvents(const RustEvents& events) {
	State& s = state();
	for (uint32_t index = 0; index != events.collisionCount; ++index) {
		queueCollision(events.collisions[index]);
	}
	for (uint32_t index = 0; index != events.crossingCount; ++index) {
		queueCrossing(events.crossings[index]);
	}
	for (uint32_t index = 0; index != events.stopCount; ++index) {
		s.stops.push_back({ int(events.stops[index].index), events.stops[index].body });
	}
}

void createPlayerBody(int playerid, Vector3 position, int world, int interior) {
	State& s = state();
	RustBodyFields fields = bodyFields(Kind::Player, playerid, pedShape(), Motion::Dynamic, Layer::Player, position, NoTurn, world, interior);
	fields.restitution = 1.0f;
	fields.rotates = false;
	fields.mass = PlayerMass;
	fields.gravityScale = 0.0f;
	fields.linearDamping = 0.0f;
	fields.canSleep = false;
	s.playerBodies[playerid] = a3d_rust_add_body(s.engine, &fields);
	s.playerWorlds[playerid] = world;
	s.playerInteriors[playerid] = interior;
}

void updatePlayers(float elapsed) {
	State& s = state();
	if (s.players == nullptr) {
		return;
	}
	for (IPlayer* player : s.players->entries()) {
		int playerid = player->getID();
		if (playerid >= int(s.playerBodies.size())) {
			s.playerBodies.resize(playerid + 1, NoBody);
			s.playerWorlds.resize(playerid + 1, -1);
			s.playerInteriors.resize(playerid + 1, -1);
			s.playerSeen.resize(playerid + 1);
			s.playerSeenAt.resize(playerid + 1, 0.0);
		}
		RustBody& id = s.playerBodies[playerid];
		if (player->getState() != PlayerState_OnFoot) {
			removePlayer(playerid);
			continue;
		}
		Vector3 position = player->getPosition();
		int world = player->getVirtualWorld();
		int interior = int(player->getInterior());
		if (id != NoBody && (s.playerWorlds[playerid] != world || s.playerInteriors[playerid] != interior)) {
			removePlayer(playerid);
		}
		if (position != s.playerSeen[playerid]) {
			s.playerSeen[playerid] = position;
			s.playerSeenAt[playerid] = s.now;
		}
		if (id == NoBody) {
			createPlayerBody(playerid, position, world, interior);
			continue;
		}
		Vector3 target = carriedPosition(position, player->getVelocity(), s.now - s.playerSeenAt[playerid]);
		Vector3 now = bodyPosition(id);
		if (glm::length(now - target) > PlayerLag) {
			setBodyPosition(id, target, true);
			setLinearVelocity(id, Vector3(0.0f));
			continue;
		}
		Vector3 want = (target - now) / elapsed;
		float limit = glm::length(player->getVelocity()) * GameVelocity + PlayerCatchUp;
		if (glm::length(want) > limit) {
			want = glm::normalize(want) * limit;
		}
		setLinearVelocity(id, want);
	}
}

void applyAccelerations() {
	State& s = state();
	for (int index : s.accelerated) {
		const Body* body = findBody(index);
		if (body != nullptr) {
			Vector3 force = body->acceleration * body->mass;
			a3d_rust_add_force(s.engine, body->id, glm::value_ptr(force));
		}
	}
}

void applyRollingFriction(float elapsed) {
	State& s = state();
	for (int index : s.rolling) {
		const Body* body = findBody(index);
		if (body == nullptr || !a3d_rust_is_awake(s.engine, body->id)) {
			continue;
		}
		Vector3 linear = linearVelocity(body->id);
		float flat = std::sqrt(linear.x * linear.x + linear.y * linear.y);
		if (flat <= 0.0f) {
			continue;
		}
		float scale = std::max(flat - body->rollingFriction * elapsed, 0.0f) / flat;
		linear.x *= scale;
		linear.y *= scale;
		setVelocities(body->id, linear, angularVelocity(body->id) * scale);
	}
}

void applyTravel(float elapsed) {
	State& s = state();
	for (int index : s.travelling) {
		Body& body = s.bodies[index];
		body.travelled = std::min(body.travelled + body.travelSpeed * elapsed, body.travelLength);
		float part = body.travelled / body.travelLength;
		Vector3 position = body.travelFrom + (body.travelTo - body.travelFrom) * part;
		moveKinematic(body.id, position, glm::normalize(glm::slerp(body.travelTurnFrom, body.travelTurnTo, part)));
	}
}

void settleTravel(Body& body) {
	setVelocities(body.id, Vector3(0.0f), Vector3(0.0f));
	if (body.kind == Kind::Static) {
		a3d_rust_set_body_motion(state().engine, body.id, uint8_t(Motion::Static));
	}
}

void finishTravel() {
	State& s = state();
	for (auto at = s.travelling.begin(); at != s.travelling.end();) {
		Body& body = s.bodies[*at];
		if (body.travelled < body.travelLength) {
			++at;
			continue;
		}
		setBodyPose(body.id, body.travelTo, body.travelTurnTo, false);
		settleTravel(body);
		s.arrivals.push_back({ *at, body.id });
		at = s.travelling.erase(at);
	}
}

void dispatchEvents() {
	State& s = state();
	std::vector<Collision> collisions;
	std::vector<Stop> stops;
	std::vector<Stop> arrivals;
	std::vector<Crossing> crossings;
	collisions.swap(s.collisions);
	stops.swap(s.stops);
	arrivals.swap(s.arrivals);
	crossings.swap(s.crossings);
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
		if (body == nullptr || body->id != stop.id || a3d_rust_is_awake(s.engine, body->id)) {
			continue;
		}
		syncRest(*body);
		Script* script = ownerOf(*body);
		if (script == nullptr) {
			continue;
		}
		Vector3 position = bodyPosition(body->id);
		callPublic(*script, "A3D_OnStopped", { cell(stop.phys), amx_ftoc(position.x), amx_ftoc(position.y), amx_ftoc(position.z) });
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

RustBodyFields bodyFields(Kind kind, int index, RustShape shape, Motion motion, Layer layer, Vector3 position, const glm::quat& rotation, int world, int interior) {
	RustBodyFields fields{};
	std::array<float, 4> turn = quaternionOf(rotation);
	fields.tag = tagOf(kind, index, CollideAll, world, interior);
	fields.motion = uint8_t(motion);
	fields.layer = uint8_t(layer);
	std::copy(glm::value_ptr(position), glm::value_ptr(position) + 3, fields.position);
	std::copy(turn.begin(), turn.end(), fields.rotation);
	fields.shape = shape;
	fields.friction = DefaultFriction;
	fields.linearDamping = DefaultDamping;
	fields.angularDamping = DefaultDamping;
	fields.gravityScale = 1.0f;
	fields.canSleep = true;
	fields.rotates = true;
	return fields;
}

Vector3 carriedPosition(Vector3 position, Vector3 velocity, double since) {
	float lead = float(std::min(std::max(since, 0.0), SyncLead));
	return position + velocity * (GameVelocity * lead);
}

RustShape pedShape() {
	State& s = state();
	if (s.playerShape == NoShape) {
		s.playerShape = a3d_rust_capsule_shape(s.engine, PlayerHalfHeight, PlayerRadius, SurfacePed);
	}
	return s.playerShape;
}

bool callPublic(Script& script, const char* name, const std::vector<cell>& arguments) {
	int index = -1;
	if (script.api == nullptr || script.api->FindPublic(name, &index) != AMX_ERR_NONE) {
		return false;
	}
	for (auto argument = arguments.rbegin(); argument != arguments.rend(); ++argument) {
		script.api->Push(*argument);
	}
	cell result;
	script.api->Exec(&result, index);
	return true;
}

Script* ownerOf(const Body& body) {
	State& s = state();
	auto found = s.scripts.find(body.owner);
	return found == s.scripts.end() ? nullptr : &found->second;
}

Body* findBody(int index) {
	State& s = state();
	if (index < 0 || index >= int(s.bodies.size()) || !s.bodies[index].used) {
		return nullptr;
	}
	return &s.bodies[index];
}

int createBody(AMX* owner, RustShape shape, int modelid, Vector3 position, const glm::quat& rotation, float mass, int world, int interior, Kind kind, const ModelSettings* model) {
	State& s = state();
	if (shape == NoShape || !finite(position) || !finite(rotation) || !finite(mass)) {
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
	if (!dynamic) {
		model = nullptr;
	}
	Motion motion = dynamic ? Motion::Dynamic : zone ? Motion::Kinematic : Motion::Static;
	RustBodyFields fields = bodyFields(kind, index, shape, motion, dynamic ? Layer::Moving : Layer::Static, position, rotation, world, interior);
	fields.friction = model != nullptr ? model->friction.value_or(0.5f) : 0.5f;
	fields.restitution = !dynamic ? 1.0f : model != nullptr ? model->bounce.value_or(0.3f) : 0.3f;
	fields.sensor = zone;
	fields.canSleep = !zone;
	if (dynamic) {
		fields.mass = mass > 0.0f ? mass : 1.0f;
		fields.ccd = true;
		fields.linearDamping = model != nullptr ? model->linearDamping.value_or(0.1f) : 0.1f;
		fields.angularDamping = model != nullptr ? model->angularDamping.value_or(0.3f) : 0.3f;
	}
	RustBody id = a3d_rust_add_body(s.engine, &fields);
	if (id == NoBody) {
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
	body.mass = dynamic ? fields.mass : 0.0f;
	body.collisionSpeed = s.settings.collisionSpeed;
	body.from = position;
	body.to = position;
	body.rotation = toEuler(rotation);
	body.turnedFrom = body.rotation;
	body.heading = rotation;
	body.reach = std::max(a3d_rust_measure_shape(s.engine, shape).reach, MinimumReach);
	body.syncError = s.settings.syncError;
	if (model != nullptr) {
		body.rollingFriction = model->rollingFriction.value_or(0.0f);
		body.syncError = model->syncError.value_or(body.syncError);
	}
	if (body.rollingFriction > 0.0f) {
		s.rolling.push_back(index);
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
	if (body->kind != Kind::Zone) {
		wakeAround(body->id);
	}
	a3d_rust_remove_body(s.engine, body->id);
	hideBody(*body);
	*body = Body();
	s.accelerated.erase(std::remove(s.accelerated.begin(), s.accelerated.end(), index), s.accelerated.end());
	s.rolling.erase(std::remove(s.rolling.begin(), s.rolling.end(), index), s.rolling.end());
	s.floating.erase(std::remove(s.floating.begin(), s.floating.end(), index), s.floating.end());
	s.travelling.erase(std::remove(s.travelling.begin(), s.travelling.end(), index), s.travelling.end());
	s.freeBodies.push_back(index);
	return true;
}

void regroupBody(Body& body) {
	State& s = state();
	RustTagFields tag = tagOf(body.kind, int(&body - s.bodies.data()), body.collisions, body.world, body.interior);
	a3d_rust_set_body_tag(s.engine, body.id, &tag);
	wakeAround(body.id);
}

void setAcceleration(int index, Vector3 acceleration) {
	State& s = state();
	Body* body = findBody(index);
	if (body == nullptr) {
		return;
	}
	body->acceleration = acceleration;
	s.accelerated.erase(std::remove(s.accelerated.begin(), s.accelerated.end(), index), s.accelerated.end());
	if (glm::dot(acceleration, acceleration) > 1.0e-12f) {
		s.accelerated.push_back(index);
	}
}

cell travel(int index, Vector3 target, float speed, const glm::quat& rotation) {
	State& s = state();
	stopTravel(index);
	Body& body = s.bodies[index];
	Vector3 position = bodyPosition(body.id);
	float length = glm::length(target - position);
	bool pushes = body.kind != Kind::Zone;
	if (pushes) {
		wakeAround(body.id);
	}
	if (length < MinimumTravel) {
		setBodyPose(body.id, target, rotation, false);
		if (pushes) {
			wakeAround(body.id);
		}
		s.arrivals.push_back({ index, body.id });
		return 0;
	}
	body.travelFrom = position;
	body.travelTo = target;
	body.travelTurnFrom = bodyRotation(body.id);
	body.travelTurnTo = rotation;
	body.travelLength = length;
	body.travelled = 0.0f;
	body.travelSpeed = speed;
	if (body.kind == Kind::Static) {
		a3d_rust_set_body_motion(s.engine, body.id, uint8_t(Motion::Kinematic));
	}
	s.travelling.push_back(index);
	return cell(std::lround(length / speed * 1000.0f));
}

bool stopTravel(int index) {
	State& s = state();
	auto found = std::find(s.travelling.begin(), s.travelling.end(), index);
	if (found == s.travelling.end()) {
		return false;
	}
	s.travelling.erase(found);
	settleTravel(s.bodies[index]);
	return true;
}

void forgetScript(AMX* amx) {
	State& s = state();
	for (int index = 0; index != int(s.bodies.size()); ++index) {
		if (s.bodies[index].used && s.bodies[index].owner == amx) {
			destroyBody(index);
		}
	}
}

void removePlayer(int playerid) {
	State& s = state();
	if (playerid < 0 || playerid >= int(s.playerBodies.size()) || s.playerBodies[playerid] == NoBody) {
		return;
	}
	a3d_rust_remove_body(s.engine, s.playerBodies[playerid]);
	s.playerBodies[playerid] = NoBody;
	s.playerWorlds[playerid] = -1;
	s.playerInteriors[playerid] = -1;
}

void step(double elapsed) {
	State& s = state();
	if (s.restarted || !s.orphans.empty()) {
		reshowBodies();
	}
	s.now += elapsed;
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
	updatePlayers(delta);
	updateVehicles();
	updateActors();
	applyAccelerations();
	applyBuoyancy(delta);
	applyTravel(delta);
	RustEvents events{};
	a3d_rust_step(s.engine, delta, &events);
	queueEvents(events);
	finishTravel();
	applyRollingFriction(delta);
	syncBodies();
	s.milliseconds += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
	dispatchEvents();
}

}
