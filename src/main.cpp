#include "physics.hpp"

#include "../include/3DAndreas.hpp"

#include <chrono>

using namespace physics;

namespace {

constexpr int ExtraBodies = 20000;
const char* const OwnDatabase = "scriptfiles/3dandreas/world.db";
const char* const OwnModels = "scriptfiles/3dandreas/models.json";
const char* const OwnNavmesh = "scriptfiles/3dandreas/navmesh.db";
const char* const ColAndreasDatabase = "scriptfiles/colandreas/ColAndreas.cadb";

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

double since(std::chrono::steady_clock::time_point start) {
	return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

}

class PhysicsComponent final : public A3D::IComponent3DAndreas, public PawnEventHandler, public CoreEventHandler, public PlayerConnectEventHandler, public PoolEventHandler<IVehicle>, public PoolEventHandler<IActor>, public PoolEventHandler<IObject> {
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
		if (defaults || config.getType("3dandreas.vehicles") == ConfigOptionType_None) {
			config.setBool("3dandreas.vehicles", true);
		}
	}

	void onLoad(ICore* core) override {
		State& s = state();
		s.core = core;
		s.players = &core->getPlayers();
		s.random.seed(std::random_device()());
		IConfig& config = core->getConfig();
		StringView database = config.getString("3dandreas.database");
		if (!database.empty()) {
			s.settings.database = std::string(database.data(), database.size());
		}
		StringView models = config.getString("3dandreas.models");
		if (!models.empty()) {
			s.settings.models = std::string(models.data(), models.size());
		}
		StringView navmesh = config.getString("3dandreas.navmesh");
		if (!navmesh.empty()) {
			s.settings.navmesh = std::string(navmesh.data(), navmesh.size());
		}
		int* threads = config.getInt("3dandreas.threads");
		if (threads != nullptr) {
			s.settings.threads = *threads;
		}
		s.settings.rate = std::max(readNumber(config, "3dandreas.rate", 60.0f), 10.0f);
		s.settings.syncError = readNumber(config, "3dandreas.sync_error", 0.1f);
		s.settings.syncHorizon = std::max(readNumber(config, "3dandreas.sync_horizon", 0.3f), 0.05f);
		s.settings.collisionSpeed = readNumber(config, "3dandreas.collision_speed", 1.0f);
		s.settings.bounceSpeed = std::max(readNumber(config, "3dandreas.bounce_speed", 0.1f), 0.0f);
		s.settings.contactDistance = std::max(readNumber(config, "3dandreas.contact_distance", 0.02f), 0.0005f);
		bool* contactCache = config.getBool("3dandreas.contact_cache");
		s.settings.contactCache = contactCache != nullptr && *contactCache;
		s.settings.drawDistance = readNumber(config, "3dandreas.draw_distance", 0.0f);
		s.settings.floor = readNumber(config, "3dandreas.floor", -100.0f);
		s.settings.maxUpdates = std::max(readNumber(config, "3dandreas.max_updates", 1000.0f), 10.0f);
		bool* vehicles = config.getBool("3dandreas.vehicles");
		s.settings.vehicles = vehicles == nullptr || *vehicles;

		auto start = std::chrono::steady_clock::now();
		bool loaded = loadDatabase(s.settings.database);
		if (!loaded && s.settings.database == OwnDatabase && loadDatabase(ColAndreasDatabase)) {
			s.settings.database = ColAndreasDatabase;
			loaded = true;
		}
		double read = since(start);
		s.walkMesh.load(s.settings.navmesh);
		start = std::chrono::steady_clock::now();
		int described = loadModelSettings(s.settings.models);
		double settings = since(start);
		startWorld(int(s.placements.size()) + ExtraBodies);
		listen();
		start = std::chrono::steady_clock::now();
		int built = loaded ? buildMap() : 0;
		double map = since(start);
		core->getEventDispatcher().addEventHandler(this);
		s.players->getPlayerConnectDispatcher().addEventHandler(this);
		if (!loaded) {
			core->logLn(LogLevel::Warning, "[3DAndreas] %s could not be read, so bodies collide only with each other and with static bodies.", s.settings.database.c_str());
		}
		core->printLn("3DAndreas " A3D_VERSION ": %i map objects from %u models, %u water polygons and %u surfaces of %s, read in %.0f ms and built in %.0f ms, %i threads", built, unsigned(s.models.size()), unsigned(s.waters.size()), unsigned(s.surfaces.size()), s.settings.database.c_str(), read, map, s.settings.threads);
		if (described >= 0) {
			core->printLn("3DAndreas " A3D_VERSION ": %i models described by %s, read in %.1f ms", described, s.settings.models.c_str(), settings);
		}
		if (loaded && s.colAndreas) {
			core->logLn(LogLevel::Warning, "[3DAndreas] %s is a ColAndreas database, so hits carry no surface and there is no water. Build %s with phydb.", s.settings.database.c_str(), OwnDatabase);
		}
	}

	void onInit(IComponentList* components) override {
		State& s = state();
		s.pawn = components->queryComponent<IPawnComponent>();
		if (s.pawn != nullptr) {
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
		State& s = state();
		registerNatives(script);
		s.scripts[script.GetAMX()].api = &script;
	}

	void onAmxUnload(IPawnScript& script) override {
		State& s = state();
		forgetScript(script.GetAMX());
		forgetRoutes(script.GetAMX());
		forgetDiscs(script.GetAMX());
		forgetRemovals(script.GetAMX());
		s.scripts.erase(script.GetAMX());
	}

	void onTick(Microseconds elapsed, TimePoint now) override {
		State& s = state();
		if (s.system != nullptr) {
			step(double(elapsed.count()) / 1000000.0);
		}
		updateRoutes();
		if (!s.columnsStarted && s.mapBodies > 0) {
			s.columnsStarted = true;
			indexMap();
		}
		if (!s.columnsAnnounced && s.columns.ready()) {
			s.columnsAnnounced = true;
			s.core->printLn("3DAndreas " A3D_VERSION ": ground columns in %.1f MB, ready in %.1f s", double(s.columns.byteCount()) / 1048576.0, std::chrono::duration<double>(s.columns.readyAt() - s.columns.startedAt()).count());
		}
	}

	void onPlayerDisconnect(IPlayer& player, PeerDisconnectReason reason) override {
		removePlayer(player.getID());
		removeRoutePlayer(player.getID());
	}

	void onPoolEntryDestroyed(IVehicle& vehicle) override {
		removeVehicle(vehicle.getID());
	}

	void onPoolEntryDestroyed(IActor& actor) override {
		removeActor(actor.getID());
	}

	void onPoolEntryDestroyed(IObject& object) override {
		loseObject(object.getID());
	}

	void onFree(IComponent* component) override {
		State& s = state();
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
		if (component == s.pawn && s.pawn != nullptr) {
			s.pawn->getEventDispatcher().removeEventHandler(this);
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
		if (hits == nullptr || size <= 0) {
			return 0;
		}
		std::vector<QueryHit> found(static_cast<size_t>(size));
		int count = physics::castRayAll(from, to, world, flags, interior, true, found.data(), size);
		for (int index = 0; index != count; ++index) {
			const QueryHit& hit = found[size_t(index)];
			hits[index].point = toPoint(hit.point);
			hits[index].normal = Vector3(hit.normal.GetX(), hit.normal.GetY(), hit.normal.GetZ());
			hits[index].type = int(hit.type);
			hits[index].id = hit.id;
			hits[index].material = hit.material;
		}
		return count;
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

	void reset() override {
		state().restarted = true;
	}

	void free() override {
		State& s = state();
		if (s.core != nullptr) {
			s.core->getEventDispatcher().removeEventHandler(this);
			s.players->getPlayerConnectDispatcher().removeEventHandler(this);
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
		for (int vehicleid = 0; vehicleid != int(s.vehicleBodies.size()); ++vehicleid) {
			removeVehicle(vehicleid);
		}
		for (int actorid = 0; actorid != int(s.actorBodies.size()); ++actorid) {
			removeActor(actorid);
		}
		for (int index = 0; index != int(s.bodies.size()); ++index) {
			destroyBody(index);
		}
		for (int playerid = 0; playerid != int(s.playerBodies.size()); ++playerid) {
			removePlayer(playerid);
		}
		stopRoutes();
		stopWalkNodes();
		stopDiscs();
		stopWorld();
		delete this;
	}
};

COMPONENT_ENTRY_POINT() {
	return new PhysicsComponent();
}
