#include "server.hpp"

#include "../host.hpp"

#include <Server/Components/GangZones/gangzones.hpp>

#include <cstring>

namespace physics::omp {

Server& server() {
	static Server instance;
	return instance;
}

}

namespace physics::host {

namespace {

constexpr int ShowGangZoneRPC = 108;
constexpr int HideGangZoneRPC = 120;

/**
 * What a client id of a square holds in the gang zone data of the player: no gang zone of the server
 * has it, since theirs count from 1, 0 marks a free client id and -1 an invalid one.
 */
constexpr int RouteSquareZone = -2;

PedState pedState(PlayerState state) {
	switch (state) {
		case PlayerState_None:
			return PedState::None;
		case PlayerState_OnFoot:
			return PedState::OnFoot;
		case PlayerState_Driver:
			return PedState::Driver;
		case PlayerState_Passenger:
			return PedState::Passenger;
		case PlayerState_Wasted:
			return PedState::Wasted;
		case PlayerState_Spectating:
			return PedState::Spectating;
		default:
			return PedState::Other;
	}
}

void fill(IPlayer& player, PlayerView& view) {
	view.id = player.getID();
	view.state = pedState(player.getState());
	view.bot = player.isBot();
	view.position = player.getPosition();
	view.velocity = player.getVelocity();
	view.world = player.getVirtualWorld();
	view.interior = int(player.getInterior());
}

void fill(IVehicle& vehicle, VehicleView& view, bool motion) {
	view.id = vehicle.getID();
	view.model = vehicle.getModel();
	view.position = vehicle.getPosition();
	view.world = vehicle.getVirtualWorld();
	view.interior = vehicle.getInterior();
	if (motion) {
		view.rotation = vehicle.getRotation().q;
		view.velocity = vehicle.getVelocity();
		IPlayer* driver = vehicle.getDriver();
		view.driver = driver != nullptr && !driver->isBot() ? driver->getID() : -1;
	}
}

void fill(IActor& actor, ActorView& view) {
	view.id = actor.getID();
	view.position = actor.getPosition();
	view.world = actor.getVirtualWorld();
}

IVehicle* vehicleOf(int vehicleid) {
	omp::Server& s = omp::server();
	return s.vehicles == nullptr ? nullptr : s.vehicles->get(vehicleid);
}

IObject* objectOf(int objectid) {
	omp::Server& s = omp::server();
	return s.objects == nullptr ? nullptr : s.objects->get(objectid);
}

}

void printLine(const char* text) {
	omp::Server& s = omp::server();
	if (s.core != nullptr) {
		s.core->printLn("%s", text);
	}
}

void warnLine(const char* text) {
	omp::Server& s = omp::server();
	if (s.core != nullptr) {
		s.core->logLn(LogLevel::Warning, "%s", text);
	}
}

const std::vector<PlayerView>& players() {
	static std::vector<PlayerView> views;
	omp::Server& s = omp::server();
	views.clear();
	if (s.players == nullptr) {
		return views;
	}
	for (IPlayer* player : s.players->entries()) {
		fill(*player, views.emplace_back());
	}
	return views;
}

bool player(int playerid, PlayerView& view) {
	omp::Server& s = omp::server();
	IPlayer* player = s.players == nullptr ? nullptr : s.players->get(playerid);
	if (player == nullptr) {
		return false;
	}
	fill(*player, view);
	return true;
}

bool aim(int playerid, AimView& view) {
	omp::Server& s = omp::server();
	IPlayer* player = s.players == nullptr ? nullptr : s.players->get(playerid);
	if (player == nullptr) {
		return false;
	}
	const PlayerAimData& data = player->getAimData();
	view.position = data.camPos;
	view.front = data.camFrontVector;
	view.zoom = data.camZoom;
	view.aspect = data.aspectRatio;
	return true;
}

bool keys(int playerid, KeysView& view) {
	omp::Server& s = omp::server();
	IPlayer* player = s.players == nullptr ? nullptr : s.players->get(playerid);
	if (player == nullptr) {
		return false;
	}
	const PlayerKeyData& data = player->getKeyData();
	view.keys = int(data.keys);
	view.upDown = data.upDown;
	view.leftRight = data.leftRight;
	view.facing = player->getRotation().ToEuler().z;
	return true;
}

int playerVehicle(int playerid) {
	omp::Server& s = omp::server();
	IPlayer* player = s.players == nullptr ? nullptr : s.players->get(playerid);
	IPlayerVehicleData* data = player != nullptr ? queryExtension<IPlayerVehicleData>(*player) : nullptr;
	IVehicle* vehicle = data != nullptr ? data->getVehicle() : nullptr;
	return vehicle != nullptr ? vehicle->getID() : -1;
}

float ping(int playerid) {
	omp::Server& s = omp::server();
	IPlayer* player = s.players == nullptr ? nullptr : s.players->get(playerid);
	return player != nullptr ? float(player->getPing()) / 1000.0f : 0.0f;
}

bool hasVehicles() {
	return omp::server().vehicles != nullptr;
}

bool hasActors() {
	return omp::server().actors != nullptr;
}

bool hasObjects() {
	return omp::server().objects != nullptr;
}

const std::vector<VehicleView>& vehicles(bool motion) {
	static std::vector<VehicleView> views;
	omp::Server& s = omp::server();
	views.clear();
	if (s.vehicles == nullptr) {
		return views;
	}
	for (IVehicle* vehicle : *s.vehicles) {
		fill(*vehicle, views.emplace_back(), motion);
	}
	return views;
}

bool vehicle(int vehicleid, VehicleView& view, bool motion) {
	IVehicle* vehicle = vehicleOf(vehicleid);
	if (vehicle == nullptr) {
		return false;
	}
	fill(*vehicle, view, motion);
	return true;
}

void setVehicleVelocity(int vehicleid, Vector3 velocity) {
	IVehicle* vehicle = vehicleOf(vehicleid);
	if (vehicle != nullptr) {
		vehicle->setVelocity(velocity);
	}
}

void readVehicles() {
}

const std::vector<ActorView>& actors() {
	static std::vector<ActorView> views;
	omp::Server& s = omp::server();
	views.clear();
	if (s.actors == nullptr) {
		return views;
	}
	for (IActor* actor : *s.actors) {
		fill(*actor, views.emplace_back());
	}
	return views;
}

bool actor(int actorid, ActorView& view) {
	omp::Server& s = omp::server();
	IActor* actor = s.actors == nullptr ? nullptr : s.actors->get(actorid);
	if (actor == nullptr) {
		return false;
	}
	fill(*actor, view);
	return true;
}

void readActors() {
}

int createObject(int modelid, Vector3 position, Vector3 rotation, float drawDistance) {
	omp::Server& s = omp::server();
	IObject* object = s.objects == nullptr ? nullptr : s.objects->create(modelid, position, rotation, drawDistance);
	return object == nullptr ? -1 : object->getID();
}

bool objectExists(int objectid) {
	return objectOf(objectid) != nullptr;
}

bool objectMoving(int objectid) {
	IObject* object = objectOf(objectid);
	return object != nullptr && object->isMoving();
}

void stopObject(int objectid) {
	IObject* object = objectOf(objectid);
	if (object != nullptr) {
		object->stop();
	}
}

void placeObject(int objectid, Vector3 position, Vector3 rotation) {
	IObject* object = objectOf(objectid);
	if (object != nullptr) {
		object->setPosition(position);
		object->setRotation(GTAQuat(rotation));
	}
}

void moveObject(int objectid, Vector3 target, Vector3 rotation, float speed) {
	IObject* object = objectOf(objectid);
	if (object != nullptr) {
		object->move(ObjectMoveData { target, rotation, speed });
	}
}

void destroyObject(int objectid) {
	omp::Server& s = omp::server();
	if (s.objects != nullptr) {
		s.objects->release(objectid);
	}
}

int showSquare(int playerid, float x, float y, float size, uint32_t colour) {
	omp::Server& s = omp::server();
	IPlayer* player = s.players == nullptr ? nullptr : s.players->get(playerid);
	IPlayerGangZoneData* data = player != nullptr ? queryExtension<IPlayerGangZoneData>(*player) : nullptr;
	if (data == nullptr) {
		return -1;
	}
	int clientid = data->reserveClientID();
	if (clientid == INVALID_GANG_ZONE_ID) {
		return -1;
	}
	data->setClientID(clientid, RouteSquareZone);
	uint8_t bytes[22];
	int16_t id = int16_t(clientid);
	float half = size * 0.5f;
	float corners[4] = { x - half, y - half, x + half, y + half };
	uint32_t abgr = Colour::FromRGBA(colour).ABGR();
	std::memcpy(bytes, &id, sizeof id);
	std::memcpy(bytes + 2, corners, sizeof corners);
	std::memcpy(bytes + 18, &abgr, sizeof abgr);
	player->sendRPC(ShowGangZoneRPC, Span<uint8_t>(bytes, sizeof bytes * 8), OrderingChannel_SyncRPC);
	return clientid;
}

void hideSquare(int playerid, int square) {
	omp::Server& s = omp::server();
	IPlayer* player = s.players == nullptr ? nullptr : s.players->get(playerid);
	IPlayerGangZoneData* data = player != nullptr ? queryExtension<IPlayerGangZoneData>(*player) : nullptr;
	if (data == nullptr) {
		return;
	}
	int16_t id = int16_t(square);
	uint8_t bytes[2];
	std::memcpy(bytes, &id, sizeof id);
	player->sendRPC(HideGangZoneRPC, Span<uint8_t>(bytes, sizeof bytes * 8), OrderingChannel_SyncRPC);
	data->releaseClientID(square);
}

bool customModelFile(int modelid, std::string& path) {
	omp::Server& s = omp::server();
	StringView dff;
	StringView txd;
	if (s.customModels == nullptr || s.core == nullptr || !s.customModels->getCustomModelPath(modelid, dff, txd)) {
		return false;
	}
	StringView folder = s.core->getConfig().getString("artwork.models_path");
	path = folder.empty() ? std::string(dff.data(), dff.size()) : std::string(folder.data(), folder.size()) + "/" + std::string(dff.data(), dff.size());
	return true;
}

}
