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
constexpr int DestroyObjectRPC = 47;
constexpr int ShowGangZoneRPC = 108;
constexpr int HideGangZoneRPC = 120;
constexpr int StopObjectRPC = 122;
constexpr int DrunkLevelRPC = 35;
constexpr int StatsPacket = 205;
constexpr int RPCPacket = 20;

/**
 * What RakNet writes around a message: the most bytes an RPC gets to be a packet, the bits before every message
 * besides its length and what those of an ordered one are, and the bits it takes the header for when it sees
 * whether a message still fits. A datagram has `DatagramHeader` bytes of its own.
 */
constexpr size_t PackedBytes = 5;
constexpr int HeaderBits = 21;
constexpr int OrderBits = 21;
constexpr int MostHeaderBits = 53;
constexpr int DatagramHeader = 28;
constexpr int OlderMTU = 576;

/**
 * The most bytes of what goes before a move, as a client reads no more of it than it needs.
 */
constexpr size_t LeadBytes = 160;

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

/**
 * Counts what every player is sent to acknowledge, which are all RPCs of the server and of its scripts.
 */
class Asked final : NetworkOutEventHandler {
public:
	void watch(bool watches) {
		for (INetwork* network : omp::server().core->getNetworks()) {
			if (watches) {
				network->getOutEventDispatcher().addEventHandler(this, EventPriority_Lowest);
			} else {
				network->getOutEventDispatcher().removeEventHandler(this);
			}
		}
	}

	unsigned by(int playerid) const {
		return everyone_ + each_[size_t(playerid)];
	}

	bool onSendRPC(IPlayer* player, int, NetworkBitStream&) override {
		++of(player);
		return true;
	}

	/**
	 * Takes back one that was counted and is not sent after all.
	 */
	void forget(const IPlayer* player) {
		--of(player);
	}

private:
	std::array<unsigned, PLAYER_POOL_SIZE> each_{};
	unsigned everyone_ = 0;

	unsigned& of(const IPlayer* player) {
		return player != nullptr ? each_[size_t(player->getID())] : everyone_;
	}
};

Asked asked;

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
		view.driven = driver != nullptr;
		view.driver = view.driven && !driver->isBot() ? driver->getID() : -1;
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

	/**
	 * Makes it at least so many bytes long, with nothing in the last ones.
	 */
	void fill(size_t bytes) {
		used_ = std::max(used_, std::min(bytes, Size));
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

	std::array<uint8_t, Size> bytes_{};
	size_t used_ = 0;
};

/**
 * A message with the packet its RPC goes in. The server has every RPC sent again until it gets there, but not every
 * packet.
 */
template <size_t Size>
class Packed {
public:
	Packed(int rpc, const Message<Size>& message) : rpc_(rpc), message_(message) {
		Span<uint8_t> payload = message_.bits();
		uint32_t length = uint32_t(payload.size());
		write(RPCPacket, 8);
		write(uint32_t(rpc), 8);
		// The length goes without its high bytes that are zero.
		write(3, 2);
		if (length > 0xFF) {
			write(0, 1);
			write(length & 0xFF, 8);
			write(length >> 8, 8);
		} else {
			bool brief = length < 0x10;
			write(1, 1);
			write(brief, 1);
			write(length, brief ? 4 : 8);
		}
		for (size_t at = 0; at != payload.size() / 8; ++at) {
			write(payload.data()[at], 8);
		}
	}

	int size() const {
		return used_;
	}

	void send(IPlayer& player, const Audience& audience) {
		if (audience.fleeting) {
			player.sendPacket(Span<uint8_t>(bytes_.data(), size_t(used_)), OrderingChannel_Unordered);
		} else {
			player.sendRPC(rpc_, message_.bits(), audience.unordered ? OrderingChannel_Unordered : OrderingChannel_SyncRPC);
		}
	}

private:
	/**
	 * The lowest bits of a value, eight at the most, from the highest of them on.
	 */
	void write(uint32_t value, int count) {
		uint32_t placed = value << (16 - count - used_ % 8);
		bytes_[size_t(used_ / 8)] |= uint8_t(placed >> 8);
		bytes_[size_t(used_ / 8) + 1] |= uint8_t(placed);
		used_ += count;
	}

	int rpc_;
	Message<Size> message_;
	std::array<uint8_t, Size + PackedBytes + 1> bytes_{};
	int used_ = 0;
};

/**
 * The datagram that what a player is told goes in, filled as the RakNet of the server does it: with one message
 * after another until one may not fit any more, which begins the next.
 */
class Datagram {
public:
	/**
	 * A player who was told nothing yet in this tick has an empty one.
	 */
	void begin(unsigned tick, int mtu) {
		if (tick != tick_) {
			tick_ = tick;
			room_ = (mtu - DatagramHeader) * 8;
			used_ = 1;
		}
	}

	/**
	 * Adds a message, whose bytes begin on a whole one.
	 *
	 * @return     whether it begins another datagram
	 */
	bool add(int bits, bool ordered) {
		int order = ordered ? OrderBits : 0;
		bool begins = used_ + MostHeaderBits + order + bits > room_;
		int header = HeaderBits + order + (bits > 0xFF ? 17 : bits > 0xF ? 10 : 6);
		used_ = wholeBytes((begins ? 1 : used_) + header) + wholeBytes(bits);
		return begins;
	}

	/**
	 * How many bits a message that begins another datagram has at least.
	 */
	int left() const {
		return room_ - used_ - MostHeaderBits + 1;
	}

private:
	static int wholeBytes(int bits) {
		return (bits + 7) / 8 * 8;
	}

	unsigned tick_ = ~0u;
	int room_ = 0;
	int used_ = 1;
};

/**
 * The size of the datagrams of the server, which clients of 0.3.7 take no larger ones than `OlderMTU` of.
 */
int datagramSize() {
	IConfig& config = omp::server().core->getConfig();
	int* mtu = config.getInt("network.mtu");
	bool* older = config.getBool("network.allow_037_clients");
	int size = mtu != nullptr ? *mtu : OlderMTU;
	return older == nullptr || *older ? std::min(size, OlderMTU) : size;
}

Datagram& datagramOf(int playerid, unsigned tick) {
	static std::vector<Datagram> datagrams;
	static const int size = datagramSize();
	if (playerid >= int(datagrams.size())) {
		datagrams.resize(size_t(playerid) + 1);
	}
	Datagram& datagram = datagrams[size_t(playerid)];
	datagram.begin(tick, size);
	return datagram;
}

template <typename Tell>
void forEachOf(const Audience& audience, Tell tell) {
	IPlayerPool* players = omp::server().players;
	if (audience.only >= 0) {
		IPlayer* player = players->get(audience.only);
		if (player != nullptr) {
			tell(*player);
		}
		return;
	}
	for (IPlayer* player : players->entries()) {
		if (!player->isBot() && std::find(audience.but.begin(), audience.but.end(), player->getID()) == audience.but.end()) {
			tell(*player);
		}
	}
}

template <size_t Size>
void tell(IPlayer& player, Datagram& datagram, const Audience& audience, Packed<Size>& packed) {
	datagram.add(packed.size(), !audience.fleeting && !audience.unordered);
	packed.send(player, audience);
}

template <size_t Size>
void tell(const Audience& audience, int rpc, const Message<Size>& message) {
	Packed<Size> packed(rpc, message);
	unsigned tick = omp::server().core->getTickCount();
	forEachOf(audience, [&](IPlayer& player) { tell(player, datagramOf(player.getID(), tick), audience, packed); });
}

Message<42> moveOf(int objectid, Vector3 from, Vector3 target, Vector3 rotation, float speed) {
	return Message<42>(objectid).add(from).add(target).add(speed).add(rotation);
}

/**
 * Tells of an object by several messages, which go in one datagram for who gets them out of order. A first one that
 * they do not all fit after is made so long that it does not fit there either.
 */
void tellWhole(const Audience& audience, int rpc, const Message<LeadBytes>& first, const Message<14>* turn, const Message<42>& move) {
	bool ordered = !audience.fleeting && !audience.unordered;
	Packed<LeadBytes> leads(rpc, first);
	Packed<14> turns(SetObjectRotationRPC, turn != nullptr ? *turn : Message<14>(0));
	Packed<42> moves(MoveObjectRPC, move);
	unsigned tick = omp::server().core->getTickCount();
	forEachOf(audience, [&](IPlayer& player) {
		Datagram& datagram = datagramOf(player.getID(), tick);
		Datagram next = datagram;
		int left = next.left();
		next.add(leads.size(), ordered);
		bool parts = turn != nullptr && next.add(turns.size(), ordered);
		parts = next.add(moves.size(), ordered) || parts;
		if (parts && !ordered) {
			Message<LeadBytes> longer = first;
			longer.fill(size_t(std::max(left, 0) + 7) / 8);
			Packed<LeadBytes> alone(rpc, longer);
			tell(player, datagram, audience, alone);
		} else {
			tell(player, datagram, audience, leads);
		}
		if (turn != nullptr) {
			tell(player, datagram, audience, turns);
		}
		tell(player, datagram, audience, moves);
	});
}

IPlayerObjectData* objectsOf(int playerid) {
	IPlayer* player = omp::server().players->get(playerid);
	return player != nullptr ? queryExtension<IPlayerObjectData>(*player) : nullptr;
}

/**
 * No more than `MostTaken` ids are taken at once, each by an object of an empty model.
 */
constexpr size_t MostTaken = 64;
constexpr int TakingModel = 19300;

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
		bool hears = player != nullptr && but_.test(size_t(player->getID()));
		if (!hears) {
			asked.forget(player);
		}
		return hears;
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
	return { int(stats.messageSendBuffer), int(stats.messagesOnResendQueue), asked.by(playerid), int(stats.messageResends), float(stats.bitsPerSecond), float(acks != nullptr ? *acks : UsualAcks) };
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

std::vector<int> takeIds(int objectid, int playerid) {
	omp::Server& s = omp::server();
	std::vector<int> taken;
	IPlayerObjectData* own = playerid >= 0 ? objectsOf(playerid) : nullptr;
	if (s.objects == nullptr || (playerid >= 0 && own == nullptr)) {
		return taken;
	}
	Silence silence{ CreateObjectRPC };
	int last = -1;
	while (last < objectid && taken.size() != MostTaken) {
		IBaseObject* object = own != nullptr ? static_cast<IBaseObject*>(own->create(TakingModel, Vector3(0.0f), Vector3(0.0f), 0.0f)) : s.objects->create(TakingModel, Vector3(0.0f), Vector3(0.0f), 0.0f);
		if (object == nullptr) {
			break;
		}
		last = object->getID();
		taken.push_back(last);
	}
	if (last > objectid) {
		freeIds({ last }, playerid);
		taken.pop_back();
	}
	return taken;
}

void freeIds(const std::vector<int>& taken, int playerid) {
	omp::Server& s = omp::server();
	IPlayerObjectData* own = playerid >= 0 ? objectsOf(playerid) : nullptr;
	if (s.objects == nullptr || (playerid >= 0 && own == nullptr)) {
		return;
	}
	Silence silence{ DestroyObjectRPC };
	for (int objectid : taken) {
		if (own != nullptr) {
			own->release(objectid);
		} else {
			s.objects->release(objectid);
		}
	}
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

void turnObject(int objectid, Vector3 rotation) {
	IObject* object = objectOf(objectid);
	if (object != nullptr) {
		object->setRotation(GTAQuat(rotation));
	}
}

void silently(const std::function<void()>& change) {
	Silence silence{ StopObjectRPC, SetObjectPositionRPC, SetObjectRotationRPC };
	change();
}

void settleObject(int objectid, Vector3 position, Vector3 rotation) {
	silently([&] {
		stopObject(objectid);
		placeObject(objectid, position, rotation);
	});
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

void moveSilently(int objectid, Vector3 from, Vector3 target, Vector3 rotation, float speed) {
	Silence silence{ StopObjectRPC, SetObjectPositionRPC, MoveObjectRPC };
	stopObject(objectid);
	shiftObject(objectid, from);
	moveObject(objectid, target, rotation, speed);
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
		settleObject(objectid, position, rotation);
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

void tellMove(const Audience& audience, int objectid, const Vector3* turned, Vector3 from, Vector3 target, Vector3 rotation, float speed) {
	Message<14> turn(objectid);
	if (turned != nullptr) {
		turn.add(*turned);
	}
	tellWhole(audience, StopObjectRPC, Message<LeadBytes>(objectid), turned != nullptr ? &turn : nullptr, moveOf(objectid, from, target, rotation, speed));
}

bool tellAnew(int playerid, int objectid, Vector3 turned, Vector3 from, Vector3 target, Vector3 rotation, float speed) {
	IPlayerObjectData* own = objectsOf(playerid);
	IPlayerObject* object = own != nullptr ? own->get(objectid) : nullptr;
	if (object == nullptr || object->getAttachmentData().type != ObjectAttachmentData::Type::None) {
		return false;
	}
	const ObjectMaterialData* material = nullptr;
	for (uint32_t index = 0; index != MAX_OBJECT_MATERIAL_SLOTS; ++index) {
		if (object->getMaterialData(index, material) && material->used) {
			return false;
		}
	}
	Message<LeadBytes> anew(objectid);
	anew.add(int32_t(object->getModel())).add(from).add(turned).add(object->getDrawDistance()).add(uint8_t(!object->getCameraCollision()));
	anew.add(uint16_t(INVALID_VEHICLE_ID)).add(uint16_t(INVALID_OBJECT_ID)).add(uint8_t(0));
	tellWhole({ playerid, {}, true, true }, CreateObjectRPC, anew, nullptr, moveOf(objectid, from, target, rotation, speed));
	return true;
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

void renewCopies(int playerid, const std::vector<int>& copies, Vector3 position, Vector3 rotation) {
	IPlayerObjectData* own = objectsOf(playerid);
	IPlayerObject* first = own != nullptr ? own->get(copies.front()) : nullptr;
	if (first == nullptr) {
		return;
	}
	{
		Silence silence{ SetObjectPositionRPC, SetObjectRotationRPC };
		first->setPosition(position);
		first->setRotation(GTAQuat(rotation));
	}
	first->resetAttachment();
	for (size_t at = 1; at < copies.size(); ++at) {
		IPlayerObject* copy = own->get(copies[at]);
		IPlayerObject* parent = copy != nullptr ? own->get(copy->getAttachmentData().ID) : nullptr;
		if (parent != nullptr) {
			ObjectAttachmentData tie = copy->getAttachmentData();
			copy->attachToObject(*parent, tie.offset, tie.rotation, tie.syncRotation);
		}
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

void watchNetworks(bool watches) {
	host::drunkLevels.watch(watches);
	host::asked.watch(watches);
}

void forgetDrunkLevel(int playerid) {
	host::drunkLevels.forget(playerid);
}

}
