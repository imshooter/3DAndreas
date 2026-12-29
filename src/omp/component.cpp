#include "server.hpp"

#include "../core.hpp"
#include "../physics.hpp"

#include "../../interface/3DAndreas.hpp"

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

class PhysicsComponent final : public A3D::IComponent3DAndreas, public PawnEventHandler, public CoreEventHandler, public PlayerConnectEventHandler, public PlayerShotEventHandler, public PoolEventHandler<IVehicle>, public PoolEventHandler<IActor>, public PoolEventHandler<IObject> {
public:
	PROVIDE_UID(0x7a3c91e45d2b8f16);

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
			config.setBool("3dandreas.contact_cache", false);
		}
		defaultNumber(config, defaults, "3dandreas.draw_distance", 0.0f);
		defaultNumber(config, defaults, "3dandreas.floor", -100.0f);
		defaultNumber(config, defaults, "3dandreas.max_updates", 1000.0f);
		if (defaults || config.getType("3dandreas.carriers") == ConfigOptionType_None) {
			config.setInt("3dandreas.carriers", 250);
		}
		if (defaults || config.getType("3dandreas.count_frames") == ConfigOptionType_None) {
			config.setBool("3dandreas.count_frames", false);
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
		settings.contactCache = contactCache != nullptr && *contactCache;
		settings.drawDistance = readNumber(config, "3dandreas.draw_distance", 0.0f);
		settings.floor = readNumber(config, "3dandreas.floor", -100.0f);
		settings.maxUpdates = readNumber(config, "3dandreas.max_updates", 1000.0f);
		int* carriers = config.getInt("3dandreas.carriers");
		if (carriers != nullptr) {
			settings.carriers = *carriers;
		}
		bool* countFrames = config.getBool("3dandreas.count_frames");
		settings.countFrames = countFrames != nullptr && *countFrames;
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
		}
		s.actors = components->queryComponent<IActorsComponent>();
		if (s.actors != nullptr) {
			s.actors->getPoolEventDispatcher().addEventHandler(this);
		}
		s.customModels = components->queryComponent<ICustomModelsComponent>();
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

	bool isLineOfSight(Vector3 from, Vector3 to, int world, uint32_t flags) override {
		if (state().system == nullptr) {
			return true;
		}
		return !blocked(from, to, world, flags);
	}

	bool castRay(Vector3 from, Vector3 to, int world, uint32_t flags, A3D::RayHit& hit) override {
		QueryHit found;
		if (state().system == nullptr || !physics::castRay(from, to, world, flags, true, found)) {
			return false;
		}
		hit.point = toPoint(found.point);
		hit.normal = Vector3(found.normal.GetX(), found.normal.GetY(), found.normal.GetZ());
		hit.type = int(found.type);
		hit.id = found.id;
		hit.material = found.material;
		return true;
	}

	bool findGround(Vector3 point, float depth, int world, uint32_t flags, float& z) override {
		return state().system != nullptr && physics::findGround(point, depth, world, flags, -1, z);
	}

	int findWalkPath(Vector3 from, Vector3 to, Vector3* points, int size, bool partial) override {
		State& s = state();
		std::vector<RoutePoint> corners;
		float length = 0.0f;
		if (points == nullptr || size <= 0 || !s.walkMesh.ready() || !s.walkMesh.path({ from.x, from.y, from.z }, { to.x, to.y, to.z }, corners, length, partial)) {
			return 0;
		}
		int count = std::min(int(corners.size()), size);
		for (int index = 0; index != count; ++index) {
			points[index] = Vector3(corners[size_t(index)].x, corners[size_t(index)].y, corners[size_t(index)].z);
		}
		return count;
	}

	int castRayAll(Vector3 from, Vector3 to, int world, int interior, uint32_t flags, A3D::RayHit* hits, int size) override {
		if (hits == nullptr) {
			return 0;
		}
		std::vector<QueryHit> found = physics::castRayAll(from, to, world, flags, interior, true, size);
		for (size_t index = 0; index != found.size(); ++index) {
			const QueryHit& hit = found[index];
			hits[index].point = toPoint(hit.point);
			hits[index].normal = Vector3(hit.normal.GetX(), hit.normal.GetY(), hit.normal.GetZ());
			hits[index].type = int(hit.type);
			hits[index].id = hit.id;
			hits[index].material = hit.material;
		}
		return int(found.size());
	}

	uint32_t getMaterialFlags(int material) override {
		return materialFlags(material);
	}

	bool hasModelPhysics(int model) override {
		return modelMoves(model);
	}

	bool isPointInsideMap(Vector3 point, int world, int interior, float& depth) override {
		return insideMap(point, world, interior, depth);
	}

	bool tryDiscTable(int table, int disc, float speedX, float speedY, float limit, int count, A3D::DiscPlace* places, int* fallen, float* clearance, A3D::DiscTrial& trial) override {
		return physics::tryDiscs(table, disc, speedX, speedY, limit, count, places, fallen, clearance, trial);
	}

	int getDiscPockets(int table, A3D::DiscCircle* pockets, int size) override {
		return physics::discPockets(table, pockets, size);
	}

	bool getDisc(int table, int disc, A3D::DiscCircle& circle) override {
		return physics::discCircle(table, disc, circle);
	}

	bool isLineOfSightIn(Vector3 from, Vector3 to, int world, int interior, uint32_t flags, uint32_t through) override {
		return state().system == nullptr || !blocked(from, to, world, flags, interior, through);
	}

	bool castRayIn(Vector3 from, Vector3 to, int world, int interior, uint32_t flags, uint32_t through, A3D::RayHit& hit) override {
		QueryHit found;
		if (state().system == nullptr || !physics::castRay(from, to, world, flags, true, found, interior, through)) {
			return false;
		}
		hit.point = toPoint(found.point);
		hit.normal = Vector3(found.normal.GetX(), found.normal.GetY(), found.normal.GetZ());
		hit.type = int(found.type);
		hit.id = found.id;
		hit.material = found.material;
		return true;
	}

	bool findGroundIn(Vector3 point, float depth, int world, int interior, uint32_t flags, float& z) override {
		return state().system != nullptr && physics::findGround(point, depth, world, flags, interior, z);
	}

	int findRoadPath(Vector3 from, Vector3 to, A3D::Road type, float heading, int lane, A3D::RoadPoint* points, int size) override {
		return roadPath(from, to, int(type), heading, lane, points, size);
	}

	bool getVehicleTraits(int model, A3D::VehicleTraits& traits) override {
		const A3D::VehicleTraits* found = vehicleTraits(model);
		if (found == nullptr) {
			return false;
		}
		traits = *found;
		return true;
	}

	int findWalkNode(Vector3 point, float reach) override {
		return nearestWalkNode(point, reach);
	}

	int getWalkNode(int node, Vector3& position, float& width, A3D::WalkLink* links, int size) override {
		return walkNodeOf(node, position, width, links, size);
	}

	bool getBody(int id, A3D::BodyState& body) override {
		return bodyState(id, body);
	}

	int findSurfaces(Vector3 low, Vector3 high, int world, int interior, uint32_t flags, A3D::Surface* surfaces, int size) override {
		return surfacesWithin(low, high, world, flags, interior, surfaces, size);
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
			s.players->getPlayerConnectDispatcher().removeEventHandler(this);
			s.players->getPlayerShotDispatcher().removeEventHandler(this);
		}
		if (s.objects != nullptr) {
			s.objects->getPoolEventDispatcher().removeEventHandler(this);
			s.objects = nullptr;
		}
		if (s.vehicles != nullptr) {
			s.vehicles->getPoolEventDispatcher().removeEventHandler(this);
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
