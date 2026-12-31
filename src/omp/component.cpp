#include "server.hpp"

#include "../core.hpp"
#include "../physics.hpp"

using namespace physics;

namespace {

const char* const OwnDatabase = "scriptfiles/3dandreas/world.db";
const char* const OwnModels = "scriptfiles/3dandreas/models.json";
const char* const OwnNavmesh = "scriptfiles/3dandreas/navmesh.db";

float readNumber(IConfig& config, const char* key, float fallback) {
	float* value = config.getFloat(key);
	if (value != nullptr) {
		return *value;
	}
	int* whole = config.getInt(key);
	return whole != nullptr ? float(*whole) : fallback;
}

void defaultNumber(IEarlyConfig& config, bool defaults, const char* key, float value) {
	if (defaults || config.getType(key) == ConfigOptionType_None) {
		config.setFloat(key, value);
	}
}

int pelletsOf(uint8_t weapon) {
	switch (weapon) {
	case PlayerWeapon_Shotgun:
	case PlayerWeapon_Sawedoff:
		return 15;
	case PlayerWeapon_Shotgspa:
		return 4;
	default:
		return 1;
	}
}

}

class PhysicsComponent final : public IComponent, public PawnEventHandler, public CoreEventHandler, public PlayerConnectEventHandler, public PlayerShotEventHandler, public PoolEventHandler<IVehicle>, public VehicleEventHandler, public PoolEventHandler<IActor>, public PoolEventHandler<IObject> {
public:
	PROVIDE_UID(0x3d5c0e8a92b7f461);

	StringView componentName() const override {
		return "3DAndreas";
	}

	SemanticVersion componentVersion() const override {
		return SemanticVersion(A3D_VERSION_MAJOR, A3D_VERSION_MINOR, A3D_VERSION_PATCH, 0);
	}

	void provideConfiguration(ILogger& logger, IEarlyConfig& config, bool defaults) override {
		if (defaults || config.getType("3dandreas.database") == ConfigOptionType_None) {
			config.setString("3dandreas.database", OwnDatabase);
		}
		if (defaults || config.getType("3dandreas.models") == ConfigOptionType_None) {
			config.setString("3dandreas.models", OwnModels);
		}
		if (defaults || config.getType("3dandreas.navmesh") == ConfigOptionType_None) {
			config.setString("3dandreas.navmesh", OwnNavmesh);
		}
		if (defaults || config.getType("3dandreas.threads") == ConfigOptionType_None) {
			config.setInt("3dandreas.threads", 2);
		}
		defaultNumber(config, defaults, "3dandreas.rate", 60.0f);
		defaultNumber(config, defaults, "3dandreas.gravity", 9.81f);
		defaultNumber(config, defaults, "3dandreas.sync_error", 0.1f);
		defaultNumber(config, defaults, "3dandreas.sync_horizon", 0.3f);
		defaultNumber(config, defaults, "3dandreas.collision_speed", 1.0f);
		defaultNumber(config, defaults, "3dandreas.bounce_speed", 0.1f);
		defaultNumber(config, defaults, "3dandreas.contact_distance", 0.02f);
		if (defaults || config.getType("3dandreas.contact_cache") == ConfigOptionType_None) {
			config.setBool("3dandreas.contact_cache", true);
		}
		defaultNumber(config, defaults, "3dandreas.draw_distance", 0.0f);
		defaultNumber(config, defaults, "3dandreas.floor", -100.0f);
		defaultNumber(config, defaults, "3dandreas.max_updates", 3000.0f);
		if (defaults || config.getType("3dandreas.carriers") == ConfigOptionType_None) {
			config.setInt("3dandreas.carriers", 400);
		}
		if (defaults || config.getType("3dandreas.count_frames") == ConfigOptionType_None) {
			config.setBool("3dandreas.count_frames", true);
		}
		if (defaults || config.getType("3dandreas.vehicles") == ConfigOptionType_None) {
			config.setBool("3dandreas.vehicles", true);
		}
		if (defaults || config.getType("3dandreas.extra_bodies") == ConfigOptionType_None) {
			config.setInt("3dandreas.extra_bodies", 20000);
		}
		if (defaults || config.getType("3dandreas.update_walk_mesh") == ConfigOptionType_None) {
			config.setBool("3dandreas.update_walk_mesh", false);
		}
	}

	void onLoad(ICore* core) override {
		omp::Server& s = omp::server();
		s.core = core;
		s.players = &core->getPlayers();
		IConfig& config = core->getConfig();
		Settings settings;
		StringView database = config.getString("3dandreas.database");
		if (!database.empty()) {
			settings.database = std::string(database.data(), database.size());
		}
		StringView models = config.getString("3dandreas.models");
		if (!models.empty()) {
			settings.models = std::string(models.data(), models.size());
		}
		StringView navmesh = config.getString("3dandreas.navmesh");
		if (!navmesh.empty()) {
			settings.navmesh = std::string(navmesh.data(), navmesh.size());
		}
		int* threads = config.getInt("3dandreas.threads");
		if (threads != nullptr) {
			settings.threads = *threads;
		}
		settings.rate = readNumber(config, "3dandreas.rate", 60.0f);
		settings.gravity = readNumber(config, "3dandreas.gravity", 9.81f);
		settings.syncError = readNumber(config, "3dandreas.sync_error", 0.1f);
		settings.syncHorizon = readNumber(config, "3dandreas.sync_horizon", 0.3f);
		settings.collisionSpeed = readNumber(config, "3dandreas.collision_speed", 1.0f);
		settings.bounceSpeed = readNumber(config, "3dandreas.bounce_speed", 0.1f);
		settings.contactDistance = readNumber(config, "3dandreas.contact_distance", 0.02f);
		bool* contactCache = config.getBool("3dandreas.contact_cache");
		settings.contactCache = contactCache == nullptr || *contactCache;
		settings.drawDistance = readNumber(config, "3dandreas.draw_distance", 0.0f);
		settings.floor = readNumber(config, "3dandreas.floor", -100.0f);
		settings.maxUpdates = readNumber(config, "3dandreas.max_updates", 3000.0f);
		int* carriers = config.getInt("3dandreas.carriers");
		if (carriers != nullptr) {
			settings.carriers = *carriers;
		}
		bool* countFrames = config.getBool("3dandreas.count_frames");
		settings.countFrames = countFrames == nullptr || *countFrames;
		bool* vehicles = config.getBool("3dandreas.vehicles");
		settings.vehicles = vehicles == nullptr || *vehicles;
		int* extraBodies = config.getInt("3dandreas.extra_bodies");
		if (extraBodies != nullptr) {
			settings.extraBodies = *extraBodies;
		}
		bool* updateWalkMesh = config.getBool("3dandreas.update_walk_mesh");
		settings.updateWalkMesh = updateWalkMesh != nullptr && *updateWalkMesh;
		physics::start(settings);
		core->getEventDispatcher().addEventHandler(this);
		s.players->getPlayerConnectDispatcher().addEventHandler(this);
		s.players->getPlayerShotDispatcher().addEventHandler(this, EventPriority_Highest);
	}

	void onInit(IComponentList* components) override {
		omp::Server& s = omp::server();
		s.pawn = components->queryComponent<IPawnComponent>();
		if (s.pawn != nullptr) {
			amxapi::setFunctions(s.pawn->getAmxFunctions().data());
			s.pawn->getEventDispatcher().addEventHandler(this);
		}
		s.objects = components->queryComponent<IObjectsComponent>();
		if (s.objects != nullptr) {
			s.objects->getPoolEventDispatcher().addEventHandler(this);
		}
		s.vehicles = components->queryComponent<IVehiclesComponent>();
		if (s.vehicles != nullptr) {
			s.vehicles->getPoolEventDispatcher().addEventHandler(this);
			s.vehicles->getEventDispatcher().addEventHandler(this);
		}
		s.actors = components->queryComponent<IActorsComponent>();
		if (s.actors != nullptr) {
			s.actors->getPoolEventDispatcher().addEventHandler(this);
		}
		s.customModels = components->queryComponent<ICustomModelsComponent>();
	}

	/**
	 * The networks are there only once every component is loaded.
	 */
	void onReady() override {
		omp::watchDrunkLevels(true);
	}

	void onAmxLoad(IPawnScript& script) override {
		scriptLoaded(script.GetAMX());
	}

	void onAmxUnload(IPawnScript& script) override {
		scriptUnloaded(script.GetAMX());
		if (freed_ && state().scripts.empty()) {
			physics::stop();
		}
	}

	void onTick(Microseconds elapsed, TimePoint now) override {
		physics::tick(double(elapsed.count()) / 1000000.0);
	}

	void onPlayerDisconnect(IPlayer& player, PeerDisconnectReason reason) override {
		playerLeft(player.getID());
		omp::forgetDrunkLevel(player.getID());
	}

	/**
	 * Heard before any script, since the client that shot threw the object even when a script refuses.
	 */
	bool onPlayerShotObject(IPlayer& player, IObject& target, const PlayerBulletData& bullet) override {
		objectShot(target.getID(), { bullet.origin, bullet.offset, pelletsOf(bullet.weapon) });
		return true;
	}

	bool onPlayerShotPlayerObject(IPlayer& player, IPlayerObject& target, const PlayerBulletData& bullet) override {
		playerObjectShot(target.getModel(), target.getPosition(), { bullet.origin, bullet.offset, pelletsOf(bullet.weapon) });
		return true;
	}

	void onPoolEntryCreated(IVehicle& vehicle) override {
		vehicleMade(vehicle.getID());
	}

	void onPoolEntryDestroyed(IVehicle& vehicle) override {
		vehicleGone(vehicle.getID());
	}

	void onVehicleDeath(IVehicle& vehicle, IPlayer&) override {
		vehicleExploded(vehicle.getPosition());
	}

	void onPoolEntryCreated(IActor& actor) override {
		actorMade(actor.getID());
	}

	void onPoolEntryDestroyed(IActor& actor) override {
		actorGone(actor.getID());
	}

	void onPoolEntryDestroyed(IObject& object) override {
		objectGone(object.getID());
	}

	void onFree(IComponent* component) override {
		omp::Server& s = omp::server();
		if (component == s.objects) {
			s.objects->getPoolEventDispatcher().removeEventHandler(this);
			s.objects = nullptr;
		}
		if (component == s.vehicles) {
			s.vehicles->getPoolEventDispatcher().removeEventHandler(this);
			s.vehicles->getEventDispatcher().removeEventHandler(this);
			s.vehicles = nullptr;
		}
		if (component == s.actors) {
			s.actors->getPoolEventDispatcher().removeEventHandler(this);
			s.actors = nullptr;
		}
		if (component == s.customModels) {
			s.customModels = nullptr;
		}
		if (component == s.pawn) {
			s.pawn = nullptr;
		}
	}

	void reset() override {
		restarted();
	}

	/**
	 * The server frees its components in no set order, and Pawn runs `OnGameModeExit` as it is freed,
	 * so the world stops only after the last script.
	 */
	void free() override {
		omp::Server& s = omp::server();
		if (s.core != nullptr) {
			s.core->getEventDispatcher().removeEventHandler(this);
			omp::watchDrunkLevels(false);
			s.players->getPlayerConnectDispatcher().removeEventHandler(this);
			s.players->getPlayerShotDispatcher().removeEventHandler(this);
		}
		if (s.objects != nullptr) {
			s.objects->getPoolEventDispatcher().removeEventHandler(this);
			s.objects = nullptr;
		}
		if (s.vehicles != nullptr) {
			s.vehicles->getPoolEventDispatcher().removeEventHandler(this);
			s.vehicles->getEventDispatcher().removeEventHandler(this);
			s.vehicles = nullptr;
		}
		if (s.actors != nullptr) {
			s.actors->getPoolEventDispatcher().removeEventHandler(this);
			s.actors = nullptr;
		}
		s.customModels = nullptr;
		if (s.pawn != nullptr && !state().scripts.empty()) {
			freed_ = true;
			return;
		}
		if (s.pawn != nullptr) {
			s.pawn->getEventDispatcher().removeEventHandler(this);
			s.pawn = nullptr;
		}
		physics::stop();
		delete this;
	}

private:
	bool freed_ = false;
};

COMPONENT_ENTRY_POINT() {
	return new PhysicsComponent();
}
