#include "server.hpp"

#include "../host.hpp"

#include <Server/Components/GangZones/gangzones.hpp>

#include <algorithm>
#include <array>
#include <bitset>
#include <cstring>
#include <initializer_list>
#include <optional>

namespace physics::omp {

Server& server() {
	static Server instance;
	return instance;
}

}

namespace physics::host {

namespace {

constexpr int SetObjectPositionRPC = 45;
constexpr int SetObjectRotationRPC = 46;
constexpr int MoveObjectRPC = 99;
constexpr int CreateObjectRPC = 44;
constexpr int ShowGangZoneRPC = 108;
constexpr int HideGangZoneRPC = 120;
constexpr int StopObjectRPC = 122;
constexpr int DrunkLevelRPC = 35;
constexpr int StatsPacket = 205;

/**
 * How many acknowledgements a second the server allows a player where nothing sets that.
 */
constexpr int UsualAcks = 3000;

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

/**
 * The level that counts frames goes back to 0 on the server as soon as the client told it. Once a script sets
 * one, that is left alone until it is over.
 */
class DrunkLevels final : SingleNetworkInEventHandler, SingleNetworkOutEventHandler {
public:
	void watch(bool watches) {
		for (INetwork* network : omp::server().core->getNetworks()) {
			if (watches) {
				network->getPerPacketInEventDispatcher().addEventHandler(this, StatsPacket, EventPriority_Lowest);
				network->getPerRPCOutEventDispatcher().addEventHandler(this, DrunkLevelRPC, EventPriority_Highest);
			} else {
				network->getPerPacketInEventDispatcher().removeEventHandler(this, StatsPacket);
				network->getPerRPCOutEventDispatcher().removeEventHandler(this, DrunkLevelRPC);
			}
		}
	}

	void forget(int playerid) {
		levels_[size_t(playerid)] = {};
	}

	void fill(const IPlayer& player, PlayerView& view) const {
		const Level& level = levels_[size_t(view.id)];
		view.counts = level.counts;
		view.drunkLevel = level.counts ? level.told : player.getDrunkLevel();
	}

	void set(IPlayer& player, int level) {
		player.setDrunkLevel(level);
		levels_[size_t(player.getID())].counts = true;
		hide(player);
	}

	bool onReceive(IPlayer& player, NetworkBitStream&) override {
		Level& level = levels_[size_t(player.getID())];
		if (level.counts) {
			level.told = player.getDrunkLevel();
			hide(player);
		}
		return true;
	}

	bool onSend(IPlayer* player, NetworkBitStream&) override {
		if (hides_) {
			return false;
		}
		if (player != nullptr) {
			levels_[size_t(player->getID())].counts = false;
		}
		return true;
	}

private:
	struct Level {
		int told = 0;
		bool counts = false;
	};

	std::array<Level, PLAYER_POOL_SIZE> levels_{};
	bool hides_ = false;

	void hide(IPlayer& player) {
		hides_ = true;
		player.setDrunkLevel(0);
		hides_ = false;
	}
};

DrunkLevels drunkLevels;

void fill(IPlayer& player, PlayerView& view) {
	view.id = player.getID();
	view.state = pedState(player.getState());
	view.bot = player.isBot();
	view.position = player.getPosition();
	view.velocity = player.getVelocity();
	view.world = player.getVirtualWorld();
	view.interior = int(player.getInterior());
	drunkLevels.fill(player, view);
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

/**
 * What a client is told of an object, `Size` bytes that start with its id.
 */
template <size_t Size>
class Message {
public:
	explicit Message(int objectid) {
		write(uint16_t(objectid));
	}

	template <typename Value>
	Message& add(Value value) {
		write(value);
		return *this;
	}

	Span<uint8_t> bits() {
		return Span<uint8_t>(bytes_.data(), used_ * 8);
	}

private:
	template <typename Value>
	void write(const Value& value) {
		std::memcpy(bytes_.data() + used_, &value, sizeof value);
		used_ += sizeof value;
	}

	std::array<uint8_t, Size> bytes_;
	size_t used_ = 0;
};

template <size_t Size>
void tell(const Audience& audience, int rpc, Message<Size> message) {
	IPlayerPool* players = omp::server().players;
	if (audience.only >= 0) {
		IPlayer* player = players->get(audience.only);
		if (player != nullptr) {
			player->sendRPC(rpc, message.bits(), OrderingChannel_SyncRPC);
		}
	} else if (audience.but.size() <= 1) {
		players->broadcastRPC(rpc, message.bits(), OrderingChannel_SyncRPC, audience.but.empty() ? nullptr : players->get(audience.but.front()));
	} else {
		for (IPlayer* player : players->entries()) {
			if (std::find(audience.but.begin(), audience.but.end(), player->getID()) == audience.but.end()) {
				player->sendRPC(rpc, message.bits(), OrderingChannel_SyncRPC);
			}
		}
	}
}

IPlayerObjectData* objectsOf(int playerid) {
	IPlayer* player = omp::server().players->get(playerid);
	return player != nullptr ? queryExtension<IPlayerObjectData>(*player) : nullptr;
}

/**
 * As long as it is there, the server keeps these messages to itself.
 */
class Silence final : SingleNetworkOutEventHandler {
public:
	Silence(std::initializer_list<int> rpcs, const std::vector<int>& but = {}) : rpcs_(rpcs) {
		for (int playerid : but) {
			but_.set(size_t(playerid));
		}
		for (INetwork* network : omp::server().core->getNetworks()) {
			for (int rpc : rpcs_) {
				network->getPerRPCOutEventDispatcher().addEventHandler(this, rpc, EventPriority_Highest);
			}
		}
	}

	~Silence() {
		for (INetwork* network : omp::server().core->getNetworks()) {
			for (int rpc : rpcs_) {
				network->getPerRPCOutEventDispatcher().removeEventHandler(this, rpc);
			}
		}
	}

	bool onSend(IPlayer* player, NetworkBitStream&) override {
		return player != nullptr && but_.test(size_t(player->getID()));
	}

private:
	std::vector<int> rpcs_;
	std::bitset<PLAYER_POOL_SIZE> but_;
};

IPlayerObject* copyOf(IPlayerObjectData& own, IBaseObject& object, Vector3 position) {
	IPlayerObject* copy = own.create(object.getModel(), position, Vector3(0.0f), object.getDrawDistance());
	if (copy == nullptr) {
		return nullptr;
	}
	if (copy->getCameraCollision() != object.getCameraCollision()) {
		copy->setCameraCollision(object.getCameraCollision());
	}
	const ObjectMaterialData* material = nullptr;
	for (uint32_t slot = 0; slot != MAX_OBJECT_MATERIAL_SLOTS; ++slot) {
		if (!object.getMaterialData(slot, material) || !material->used) {
			continue;
		}
		if (material->type == ObjectMaterialData::Type::Text) {
			copy->setMaterialText(slot, material->textOrTXD, ObjectMaterialSize(material->materialSize), material->fontOrTexture, material->fontSize, material->bold, material->fontColour, material->backgroundColour, ObjectMaterialTextAlign(material->alignment));
		} else {
			copy->setMaterial(slot, material->model, material->textOrTXD, material->fontOrTexture, material->materialColour);
		}
	}
	return copy;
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

void setDrunkLevel(int playerid, int level) {
	omp::Server& s = omp::server();
	IPlayer* player = s.players == nullptr ? nullptr : s.players->get(playerid);
	if (player != nullptr) {
		drunkLevels.set(*player, level);
	}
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

Queue queueOf(int playerid) {
	omp::Server& s = omp::server();
	IPlayer* player = s.players == nullptr ? nullptr : s.players->get(playerid);
	INetwork* network = player != nullptr ? player->getNetworkData().network : nullptr;
	if (network == nullptr) {
		return {};
	}
	NetworkStats stats = network->getStatistics(player);
	int* acks = s.core->getConfig().getInt("network.acks_limit");
	return { int(stats.messageSendBuffer), float(stats.bitsPerSecond), float(acks != nullptr ? *acks : UsualAcks) };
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

int createObject(int modelid, Vector3 position, Vector3 rotation, float drawDistance, bool told) {
	omp::Server& s = omp::server();
	if (s.objects == nullptr) {
		return -1;
	}
	std::optional<Silence> silence;
	if (!told) {
		silence.emplace(std::initializer_list<int>{ CreateObjectRPC });
	}
	IObject* object = s.objects->create(modelid, position, rotation, drawDistance);
	return object == nullptr ? -1 : object->getID();
}

int objectRoom() {
	omp::Server& s = omp::server();
	if (s.objects == nullptr) {
		return 0;
	}
	bool* older = s.core->getConfig().getBool("network.allow_037_clients");
	int room = older == nullptr || *older ? OBJECT_POOL_SIZE_037 : OBJECT_POOL_SIZE;
	size_t most = 0;
	for (IPlayer* player : s.players->entries()) {
		IPlayerObjectData* own = queryExtension<IPlayerObjectData>(*player);
		most = std::max(most, own != nullptr ? own->count() : 0);
	}
	return room - int(s.objects->count() + most);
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

void settleObject(int objectid, Vector3 position, Vector3 rotation) {
	Silence silence{ StopObjectRPC, SetObjectPositionRPC, SetObjectRotationRPC };
	stopObject(objectid);
	placeObject(objectid, position, rotation);
}

void moveObject(int objectid, Vector3 target, Vector3 rotation, float speed) {
	IObject* object = objectOf(objectid);
	if (object != nullptr) {
		object->move(ObjectMoveData { target, rotation, speed });
	}
}

void shiftObject(int objectid, Vector3 position) {
	IObject* object = objectOf(objectid);
	if (object != nullptr) {
		object->setPosition(position);
	}
}

void destroyObject(int objectid) {
	omp::Server& s = omp::server();
	if (s.objects != nullptr) {
		s.objects->release(objectid);
	}
}

void attachObject(int objectid, int carrierid, Vector3 offset, Vector3 tilt, bool turns) {
	IObject* object = objectOf(objectid);
	IObject* carrier = objectOf(carrierid);
	if (object != nullptr && carrier != nullptr) {
		object->attachToObject(*carrier, offset, tilt, turns);
	}
}

void detachObject(int objectid, Vector3 position, Vector3 rotation) {
	IObject* object = objectOf(objectid);
	if (object != nullptr) {
		{
			Silence silence{ SetObjectPositionRPC, SetObjectRotationRPC };
			object->setPosition(position);
			object->setRotation(GTAQuat(rotation));
		}
		object->resetAttachment();
	}
}

void turnAttached(int objectid, Vector3 offset, Vector3 tilt, const std::vector<int>& players) {
	IObject* object = objectOf(objectid);
	IObject* carrier = object != nullptr ? objectOf(object->getAttachmentData().ID) : nullptr;
	if (carrier != nullptr) {
		Silence silence({ CreateObjectRPC }, players);
		object->attachToObject(*carrier, offset, tilt, false);
	}
}

bool tellsApart() {
	return true;
}

void tellStop(const Audience& audience, int objectid) {
	tell(audience, StopObjectRPC, Message<2>(objectid));
}

void tellPlace(const Audience& audience, int objectid, Vector3 position) {
	tell(audience, SetObjectPositionRPC, Message<14>(objectid).add(position));
}

void tellTurn(const Audience& audience, int objectid, Vector3 rotation) {
	tell(audience, SetObjectRotationRPC, Message<14>(objectid).add(rotation));
}

void tellMove(const Audience& audience, int objectid, Vector3 from, Vector3 target, Vector3 rotation, float speed) {
	tell(audience, MoveObjectRPC, Message<42>(objectid).add(from).add(target).add(speed).add(rotation));
}

std::vector<int> withAttached(int objectid, int playerid) {
	std::vector<int> objectids = { objectid };
	auto gather = [&](auto& pool) {
		for (size_t at = 0; at != objectids.size(); ++at) {
			for (IBaseObject* object : pool) {
				const ObjectAttachmentData& tie = object->getAttachmentData();
				if (tie.type == ObjectAttachmentData::Type::Object && tie.ID == objectids[at]) {
					objectids.push_back(object->getID());
				}
			}
		}
	};
	if (playerid < 0) {
		gather(*omp::server().objects);
	} else if (IPlayerObjectData* own = objectsOf(playerid)) {
		gather(*own);
	}
	return objectids;
}

std::vector<int> copyObjects(int playerid, const std::vector<int>& objectids, bool theirs, Vector3 position) {
	std::vector<int> copies;
	IPlayerObjectData* own = objectsOf(playerid);
	if (own == nullptr) {
		return copies;
	}
	std::vector<IPlayerObject*> made(objectids.size(), nullptr);
	for (size_t at = 0; at != objectids.size(); ++at) {
		IBaseObject* object = theirs ? static_cast<IBaseObject*>(own->get(objectids[at])) : objectOf(objectids[at]);
		made[at] = object != nullptr ? copyOf(*own, *object, position) : nullptr;
		if (made[at] == nullptr && at == 0) {
			break;
		}
		if (made[at] == nullptr) {
			continue;
		}
		copies.push_back(made[at]->getID());
		const ObjectAttachmentData& tie = object->getAttachmentData();
		IPlayerObject* parent = at == 0 ? nullptr : made[size_t(std::find(objectids.begin(), objectids.end(), tie.ID) - objectids.begin())];
		if (parent != nullptr) {
			made[at]->attachToObject(*parent, tie.offset, tie.rotation, tie.syncRotation);
		}
	}
	return copies;
}

void destroyCopies(int playerid, const std::vector<int>& copies) {
	IPlayerObjectData* own = objectsOf(playerid);
	if (own == nullptr) {
		return;
	}
	for (auto objectid = copies.rbegin(); objectid != copies.rend(); ++objectid) {
		own->release(*objectid);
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

namespace physics::omp {

void watchDrunkLevels(bool watches) {
	host::drunkLevels.watch(watches);
}

void forgetDrunkLevel(int playerid) {
	host::drunkLevels.forget(playerid);
}

}
