#include "natives.hpp"
#include "server.hpp"

#include "../core.hpp"
#include "../host.hpp"

#include <gtaquat.hpp>

#include <algorithm>
#include <unordered_map>
#include <vector>

namespace physics::samp {

namespace {

constexpr cell InvalidObject = 0xFFFF;
constexpr double ObjectCheck = 0.25;

/**
 * What `GetVehicleRotationQuat` gives for a vehicle no client synced yet, whose matrix the server
 * leaves empty.
 */
constexpr float UnsyncedPart = 0.5f;

enum PlayerState : cell {
	StateNone = 0,
	StateOnFoot = 1,
	StateDriver = 2,
	StatePassenger = 3,
	StateWasted = 7,
	StateSpectating = 9
};

/**
 * The players, vehicles and actors of the tick read last, by id in `...At`, which holds `-1` for an id
 * that is free, with the vehicle of each player beside them. What was read the time before tells the
 * ids that went.
 */
struct Server {
	Logger log = nullptr;
	unsigned tick = 1;
	double now = 0.0;
	unsigned playersRead = 0;
	unsigned vehiclesRead = 0;
	unsigned actorsRead = 0;
	std::vector<host::PlayerView> players;
	std::vector<int> playerVehicles;
	std::vector<int> playerAt;
	std::vector<host::VehicleView> vehicles;
	std::vector<int> vehicleAt;
	std::vector<host::VehicleView> vehiclesBefore;
	std::vector<int> vehicleBeforeAt;
	std::vector<host::ActorView> actors;
	std::vector<int> actorAt;
	std::unordered_map<int, int> objects;
	double objectsCheckedAt = 0.0;
	bool unloading = false;
	std::vector<std::pair<int, int>> unloadedObjects;
	std::vector<std::pair<int, int>> unloadedSquares;
};

Server& server() {
	static Server instance;
	return instance;
}

float toFloat(cell value) {
	return amx_ctof(value);
}

cell toCell(float value) {
	return amx_ftoc(value);
}

Vector3 vectorOf(const cell* values) {
	return Vector3(toFloat(values[0]), toFloat(values[1]), toFloat(values[2]));
}

host::PedState pedState(cell state) {
	switch (state) {
		case StateNone:
			return host::PedState::None;
		case StateOnFoot:
			return host::PedState::OnFoot;
		case StateDriver:
			return host::PedState::Driver;
		case StatePassenger:
			return host::PedState::Passenger;
		case StateWasted:
			return host::PedState::Wasted;
		case StateSpectating:
			return host::PedState::Spectating;
		default:
			return host::PedState::Other;
	}
}

/**
 * Call `gone` with every id `before` held that `after` does not.
 */
template <typename Gone>
void departures(const std::vector<int>& before, const std::vector<int>& after, Gone gone) {
	for (int id = 0; id != int(before.size()); ++id) {
		if (before[size_t(id)] >= 0 && (id >= int(after.size()) || after[size_t(id)] < 0)) {
			gone(id);
		}
	}
}

void readPlayers() {
	Server& s = server();
	if (s.playersRead == s.tick) {
		return;
	}
	s.playersRead = s.tick;
	std::vector<int> before = std::move(s.playerAt);
	s.players.clear();
	s.playerVehicles.clear();
	s.playerAt.clear();
	if (has(Native::GetPlayerPoolSize)) {
		int top = int(call(Native::GetPlayerPoolSize, {}));
		s.playerAt.assign(size_t(std::max(top + 1, 0)), -1);
		for (int playerid = 0; playerid <= top; ++playerid) {
			if (call(Native::IsPlayerConnected, { playerid }) == 0) {
				continue;
			}
			cell values[3];
			host::PlayerView& view = s.players.emplace_back();
			view.id = playerid;
			view.bot = call(Native::IsPlayerNPC, { playerid }) != 0;
			view.state = pedState(call(Native::GetPlayerState, { playerid }));
			call(Native::GetPlayerPos, { playerid }, values, 3);
			view.position = vectorOf(values);
			call(Native::GetPlayerVelocity, { playerid }, values, 3);
			view.velocity = vectorOf(values);
			view.world = int(call(Native::GetPlayerVirtualWorld, { playerid }));
			view.interior = int(call(Native::GetPlayerInterior, { playerid }));
			view.drunkLevel = int(call(Native::GetPlayerDrunkLevel, { playerid }));
			cell vehicleid = call(Native::GetPlayerVehicleID, { playerid });
			s.playerVehicles.push_back(vehicleid > 0 ? int(vehicleid) : -1);
			s.playerAt[size_t(playerid)] = int(s.players.size()) - 1;
		}
	}
	departures(before, s.playerAt, [](int playerid) {
		playerLeft(playerid);
	});
}

/**
 * Read every vehicle, all of one that someone sits in or that moved, and only its model, place and
 * world of one that stands empty where it was, which keeps the rotation and velocity read before.
 * `GetVehicleRotationQuat` gives the rotation the game syncs, or for a vehicle no client synced yet
 * nothing of use, where the angle it was made with stands in.
 */
void readVehicles() {
	Server& s = server();
	if (s.vehiclesRead == s.tick) {
		return;
	}
	readPlayers();
	s.vehiclesRead = s.tick;
	std::swap(s.vehiclesBefore, s.vehicles);
	std::swap(s.vehicleBeforeAt, s.vehicleAt);
	s.vehicles.clear();
	s.vehicleAt.clear();
	if (has(Native::GetVehiclePoolSize)) {
		int top = int(call(Native::GetVehiclePoolSize, {}));
		s.vehicleAt.assign(size_t(std::max(top + 1, 0)), -1);
		std::vector<int> interiors(s.vehicleAt.size(), -1);
		std::vector<int> drivers(s.vehicleAt.size(), -1);
		for (size_t i = 0; i != s.players.size(); ++i) {
			int vehicleid = s.playerVehicles[i];
			if (vehicleid < 0 || vehicleid >= int(interiors.size())) {
				continue;
			}
			interiors[size_t(vehicleid)] = s.players[i].interior;
			if (s.players[i].state == host::PedState::Driver && !s.players[i].bot) {
				drivers[size_t(vehicleid)] = s.players[i].id;
			}
		}
		for (int vehicleid = 1; vehicleid <= top; ++vehicleid) {
			cell model = call(Native::GetVehicleModel, { vehicleid });
			if (model <= 0) {
				continue;
			}
			cell values[4];
			host::VehicleView& view = s.vehicles.emplace_back();
			view.id = vehicleid;
			view.model = int(model);
			call(Native::GetVehiclePos, { vehicleid }, values, 3);
			view.position = vectorOf(values);
			view.world = int(call(Native::GetVehicleVirtualWorld, { vehicleid }));
			bool ridden = interiors[size_t(vehicleid)] >= 0;
			int earlier = vehicleid < int(s.vehicleBeforeAt.size()) ? s.vehicleBeforeAt[size_t(vehicleid)] : -1;
			const host::VehicleView* before = earlier >= 0 ? &s.vehiclesBefore[size_t(earlier)] : nullptr;
			if (before == nullptr || before->model != view.model) {
				vehicleMade(vehicleid);
			}
			view.interior = ridden ? interiors[size_t(vehicleid)] : before != nullptr ? before->interior : 0;
			view.driver = drivers[size_t(vehicleid)];
			view.driven = view.driver >= 0;
			if (!ridden && before != nullptr && before->model == view.model && before->position == view.position) {
				view.rotation = before->rotation;
				view.velocity = before->velocity;
			} else {
				call(Native::GetVehicleRotationQuat, { vehicleid }, values, 4);
				view.rotation = glm::quat(toFloat(values[0]), toFloat(values[1]), toFloat(values[2]), toFloat(values[3]));
				if (view.rotation.w == UnsyncedPart && view.rotation.x == UnsyncedPart && view.rotation.y == UnsyncedPart && view.rotation.z == UnsyncedPart) {
					call(Native::GetVehicleZAngle, { vehicleid }, values, 1);
					view.rotation = GTAQuat(0.0f, 0.0f, toFloat(values[0])).q;
				}
				call(Native::GetVehicleVelocity, { vehicleid }, values, 3);
				view.velocity = vectorOf(values);
			}
			s.vehicleAt[size_t(vehicleid)] = int(s.vehicles.size()) - 1;
		}
	}
	departures(s.vehicleBeforeAt, s.vehicleAt, [](int vehicleid) {
		vehicleGone(vehicleid);
	});
}

void readActors() {
	Server& s = server();
	if (s.actorsRead == s.tick) {
		return;
	}
	s.actorsRead = s.tick;
	std::vector<int> before = std::move(s.actorAt);
	s.actors.clear();
	s.actorAt.clear();
	if (has(Native::GetActorPoolSize)) {
		int top = int(call(Native::GetActorPoolSize, {}));
		s.actorAt.assign(size_t(std::max(top + 1, 0)), -1);
		for (int actorid = 0; actorid <= top; ++actorid) {
			if (call(Native::IsValidActor, { actorid }) == 0) {
				continue;
			}
			cell values[3];
			host::ActorView& view = s.actors.emplace_back();
			view.id = actorid;
			call(Native::GetActorPos, { actorid }, values, 3);
			view.position = vectorOf(values);
			view.world = int(call(Native::GetActorVirtualWorld, { actorid }));
			s.actorAt[size_t(actorid)] = int(s.actors.size()) - 1;
			if (actorid >= int(before.size()) || before[size_t(actorid)] < 0) {
				actorMade(actorid);
			}
		}
	}
	departures(before, s.actorAt, [](int actorid) {
		actorGone(actorid);
	});
}

/**
 * Forget the objects 3DAndreas made that a script destroyed, or that hold another model now, as an id
 * a script took again.
 */
void checkObjects(bool due) {
	Server& s = server();
	if (!due && s.now - s.objectsCheckedAt < ObjectCheck) {
		return;
	}
	s.objectsCheckedAt = s.now;
	std::vector<int> gone;
	for (const auto& [objectid, model] : s.objects) {
		if (call(Native::IsValidObject, { objectid }) == 0 || call(Native::GetObjectModel, { objectid }) != model) {
			gone.push_back(objectid);
		}
	}
	for (int objectid : gone) {
		s.objects.erase(objectid);
		objectGone(objectid);
	}
}

}

void setLogger(Logger logger) {
	server().log = logger;
}

void beginTick(double now) {
	Server& s = server();
	++s.tick;
	s.now = now;
	flushUnloaded();
	checkObjects(false);
}

void checkObjectsNow() {
	checkObjects(true);
}

void setUnloading(bool unloading) {
	server().unloading = unloading;
}

void flushUnloaded() {
	Server& s = server();
	for (const auto& [objectid, model] : s.unloadedObjects) {
		if (s.objects.count(objectid) == 0 && call(Native::IsValidObject, { objectid }) != 0 && call(Native::GetObjectModel, { objectid }) == model) {
			call(Native::DestroyObject, { objectid });
		}
	}
	for (const auto& [playerid, zone] : s.unloadedSquares) {
		call(Native::GangZoneHideForPlayer, { playerid, zone });
		call(Native::GangZoneDestroy, { zone });
	}
	s.unloadedObjects.clear();
	s.unloadedSquares.clear();
}

void forgetServer() {
	Server& s = server();
	s.players.clear();
	s.playerVehicles.clear();
	s.playerAt.clear();
	s.vehicles.clear();
	s.vehicleAt.clear();
	s.vehiclesBefore.clear();
	s.vehicleBeforeAt.clear();
	s.actors.clear();
	s.actorAt.clear();
	s.objects.clear();
}

}

namespace physics::host {

using samp::Native;
using samp::call;
using samp::server;
using samp::toCell;
using samp::toFloat;

void printLine(const char* text) {
	if (server().log != nullptr) {
		server().log("%s", text);
	}
}

void warnLine(const char* text) {
	printLine(text);
}

const std::vector<PlayerView>& players() {
	samp::readPlayers();
	return server().players;
}

bool player(int playerid, PlayerView& view) {
	samp::readPlayers();
	samp::Server& s = server();
	if (playerid < 0 || playerid >= int(s.playerAt.size()) || s.playerAt[size_t(playerid)] < 0) {
		return false;
	}
	view = s.players[size_t(s.playerAt[size_t(playerid)])];
	return true;
}

void setDrunkLevel(int playerid, int level) {
	call(Native::SetPlayerDrunkLevel, { playerid, level });
}

int playerVehicle(int playerid) {
	samp::readPlayers();
	samp::Server& s = server();
	if (playerid < 0 || playerid >= int(s.playerAt.size()) || s.playerAt[size_t(playerid)] < 0) {
		return -1;
	}
	return s.playerVehicles[size_t(s.playerAt[size_t(playerid)])];
}

float ping(int playerid) {
	return float(call(Native::GetPlayerPing, { playerid })) / 1000.0f;
}

Queue queueOf(int) {
	return {};
}

bool aim(int playerid, AimView& view) {
	PlayerView player;
	if (!host::player(playerid, player)) {
		return false;
	}
	cell values[3];
	call(Native::GetPlayerCameraPos, { playerid }, values, 3);
	view.position = samp::vectorOf(values);
	call(Native::GetPlayerCameraFrontVector, { playerid }, values, 3);
	view.front = samp::vectorOf(values);
	view.zoom = samp::callFloat(Native::GetPlayerCameraZoom, { playerid });
	view.aspect = samp::callFloat(Native::GetPlayerCameraAspectRatio, { playerid });
	return true;
}

bool keys(int playerid, KeysView& view) {
	PlayerView player;
	if (!host::player(playerid, player)) {
		return false;
	}
	cell values[3] = {};
	call(Native::GetPlayerKeys, { playerid }, values, 3);
	view.keys = int(values[0]);
	view.upDown = int(values[1]);
	view.leftRight = int(values[2]);
	call(Native::GetPlayerFacingAngle, { playerid }, values, 1);
	view.facing = toFloat(values[0]);
	return true;
}

bool hasVehicles() {
	return true;
}

bool hasActors() {
	return true;
}

bool hasObjects() {
	return samp::has(Native::CreateObject);
}

const std::vector<VehicleView>& vehicles(bool motion) {
	samp::readVehicles();
	return server().vehicles;
}

bool vehicle(int vehicleid, VehicleView& view, bool motion) {
	samp::readVehicles();
	samp::Server& s = server();
	if (vehicleid < 0 || vehicleid >= int(s.vehicleAt.size()) || s.vehicleAt[size_t(vehicleid)] < 0) {
		return false;
	}
	view = s.vehicles[size_t(s.vehicleAt[size_t(vehicleid)])];
	return true;
}

void setVehicleVelocity(int vehicleid, Vector3 velocity) {
	call(Native::SetVehicleVelocity, { vehicleid, toCell(velocity.x), toCell(velocity.y), toCell(velocity.z) });
}

void readVehicles() {
	samp::readVehicles();
}

const std::vector<ActorView>& actors() {
	samp::readActors();
	return server().actors;
}

bool actor(int actorid, ActorView& view) {
	samp::readActors();
	samp::Server& s = server();
	if (actorid < 0 || actorid >= int(s.actorAt.size()) || s.actorAt[size_t(actorid)] < 0) {
		return false;
	}
	view = s.actors[size_t(s.actorAt[size_t(actorid)])];
	return true;
}

void readActors() {
	samp::readActors();
}

int createObject(int modelid, Vector3 position, Vector3 rotation, float drawDistance, bool) {
	cell objectid = call(Native::CreateObject, { modelid, toCell(position.x), toCell(position.y), toCell(position.z), toCell(rotation.x), toCell(rotation.y), toCell(rotation.z), toCell(drawDistance) });
	if (objectid <= 0 || objectid == samp::InvalidObject) {
		return -1;
	}
	server().objects[int(objectid)] = modelid;
	return int(objectid);
}

int objectRoom() {
	return 0;
}

bool objectExists(int objectid) {
	return server().objects.count(objectid) != 0 && call(Native::IsValidObject, { objectid }) != 0;
}

bool objectMoving(int objectid) {
	return call(Native::IsObjectMoving, { objectid }) != 0;
}

void stopObject(int objectid) {
	call(Native::StopObject, { objectid });
}

void shiftObject(int objectid, Vector3 position) {
	call(Native::SetObjectPos, { objectid, toCell(position.x), toCell(position.y), toCell(position.z) });
}

void placeObject(int objectid, Vector3 position, Vector3 rotation) {
	shiftObject(objectid, position);
	turnObject(objectid, rotation);
}

void turnObject(int objectid, Vector3 rotation) {
	call(Native::SetObjectRot, { objectid, toCell(rotation.x), toCell(rotation.y), toCell(rotation.z) });
}

void silently(const std::function<void()>& change) {
	change();
}

void settleObject(int objectid, Vector3 position, Vector3 rotation) {
	stopObject(objectid);
	placeObject(objectid, position, rotation);
}

void moveObject(int objectid, Vector3 target, Vector3 rotation, float speed) {
	call(Native::MoveObject, { objectid, toCell(target.x), toCell(target.y), toCell(target.z), toCell(speed), toCell(rotation.x), toCell(rotation.y), toCell(rotation.z) });
}

void destroyObject(int objectid) {
	samp::Server& s = server();
	auto found = s.objects.find(objectid);
	if (found == s.objects.end()) {
		return;
	}
	if (s.unloading) {
		s.unloadedObjects.emplace_back(objectid, found->second);
	} else {
		call(Native::DestroyObject, { objectid });
	}
	s.objects.erase(found);
}

void attachObject(int, int, Vector3, Vector3, bool) {
}

void detachObject(int, Vector3, Vector3) {
}

void turnAttached(int, Vector3, Vector3, const std::vector<int>&) {
}

bool tellsApart() {
	return false;
}

void moveSilently(int, Vector3, Vector3, Vector3, float) {
}

void tellStop(const Audience&, int) {
}

void tellPlace(const Audience&, int, Vector3) {
}

void tellTurn(const Audience&, int, Vector3) {
}

void tellMove(const Audience&, int, const Vector3*, Vector3, Vector3, Vector3, float) {
}

bool tellAnew(int, int, Vector3, Vector3, Vector3, Vector3, float) {
	return false;
}

std::vector<int> withAttached(int, int) {
	return {};
}

std::vector<int> copyObjects(int, const std::vector<int>&, bool, Vector3) {
	return {};
}

void destroyCopies(int, const std::vector<int>&) {
}

std::vector<int> takeIds(int, int) {
	return {};
}

void freeIds(const std::vector<int>&, int) {
}

void renewCopies(int, const std::vector<int>&, Vector3, Vector3) {
}

int showSquare(int playerid, float x, float y, float size, uint32_t colour) {
	float half = size * 0.5f;
	cell zone = call(Native::GangZoneCreate, { toCell(x - half), toCell(y - half), toCell(x + half), toCell(y + half) });
	if (zone < 0 || !samp::has(Native::GangZoneCreate)) {
		return -1;
	}
	call(Native::GangZoneShowForPlayer, { playerid, zone, cell(colour) });
	return int(zone);
}

void hideSquare(int playerid, int square) {
	if (server().unloading) {
		server().unloadedSquares.emplace_back(playerid, square);
		return;
	}
	call(Native::GangZoneHideForPlayer, { playerid, square });
	call(Native::GangZoneDestroy, { square });
}

bool customModelFile(int modelid, std::string& path) {
	return false;
}

}
