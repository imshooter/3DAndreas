#include "core.hpp"
#include "physics.hpp"

#include <algorithm>
#include <chrono>

namespace physics {

namespace {

constexpr int FewestExtraBodies = 1000;
constexpr int MostExtraBodies = 1000000;

/**
 * How far the explosion of an aircraft or a boat harms objects, the farthest of all.
 */
constexpr float VehicleBlast = 25.0f;

const char* const OwnDatabase = "scriptfiles/3dandreas/world.db";
const char* const ColAndreasDatabase = "scriptfiles/colandreas/ColAndreas.cadb";

double since(std::chrono::steady_clock::time_point start) {
	return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

}

void start(const Settings& settings) {
	State& s = state();
	s.random.seed(std::random_device()());
	s.settings = settings;
	s.settings.rate = std::max(settings.rate, 10.0f);
	s.settings.gravity = std::clamp(settings.gravity, -LargestFactor, LargestFactor);
	s.settings.syncHorizon = std::max(settings.syncHorizon, 0.05f);
	s.settings.bounceSpeed = std::max(settings.bounceSpeed, 0.0f);
	s.settings.contactDistance = std::max(settings.contactDistance, 0.0005f);
	s.settings.maxUpdates = std::max(settings.maxUpdates, 10.0f);
	s.settings.carriers = std::max(settings.carriers, 0);
	s.settings.extraBodies = std::clamp(settings.extraBodies, FewestExtraBodies, MostExtraBodies);

	auto start = std::chrono::steady_clock::now();
	bool loaded = loadDatabase(s.settings.database);
	if (!loaded && s.settings.database == OwnDatabase && loadDatabase(ColAndreasDatabase)) {
		s.settings.database = ColAndreasDatabase;
		loaded = true;
	}
	double read = since(start);
	s.walkMesh.load(s.settings.navmesh, s.settings.updateWalkMesh);
	start = std::chrono::steady_clock::now();
	int described = loadModelSettings(s.settings.models);
	double settingsRead = since(start);
	startWorld(int(s.placements.size()) + s.settings.extraBodies);
	listen();
	start = std::chrono::steady_clock::now();
	int built = loaded ? buildMap() : 0;
	double map = since(start);
	if (!loaded) {
		host::warn("[3DAndreas] %s could not be read, so bodies collide only with each other and with static bodies.", s.settings.database.c_str());
	}
	if (loaded && s.settings.updateWalkMesh) {
		s.walkUpdates.start(s.settings.threads);
	}
	host::print("3DAndreas " A3D_VERSION ": %i map objects from %u models, %u water polygons and %u surfaces of %s, read in %.0f ms and built in %.0f ms, %i threads", built, unsigned(s.models.size()), unsigned(s.waters.size()), unsigned(s.surfaces.size()), s.settings.database.c_str(), read, map, s.settings.threads);
	if (described >= 0) {
		host::print("3DAndreas " A3D_VERSION ": %i models described by %s, read in %.1f ms", described, s.settings.models.c_str(), settingsRead);
	}
	if (loaded && s.colAndreas) {
		host::warn("[3DAndreas] %s is a ColAndreas database, so hits carry no surface and there is no water. Build %s with phydb.", s.settings.database.c_str(), OwnDatabase);
	}
}

void tick(double elapsed) {
	State& s = state();
	if (s.system != nullptr) {
		step(elapsed);
	}
	updateRoutes();
	s.walkUpdates.tick();
	if (!s.columnsStarted && s.mapBodies > 0) {
		s.columnsStarted = true;
		indexMap();
	}
	if (!s.columnsAnnounced && s.columns.ready()) {
		s.columnsAnnounced = true;
		host::print("3DAndreas " A3D_VERSION ": ground columns in %.1f MB, ready in %.1f s", double(s.columns.byteCount()) / 1048576.0, std::chrono::duration<double>(s.columns.readyAt() - s.columns.startedAt()).count());
	}
}

void scriptLoaded(tagAMX* amx) {
	registerNatives(amx);
	state().scripts[amx].amx = amx;
}

void scriptUnloaded(tagAMX* amx) {
	forgetScript(amx);
	forgetRoutes(amx);
	forgetDiscs(amx);
	forgetRemovals(amx);
	state().scripts.erase(amx);
}

void playerLeft(int playerid) {
	destroyJointsOf(Hit::Player, playerid);
	removePlayer(playerid);
	forgetViewer(playerid);
	removeRoutePlayer(playerid);
}

void vehicleMade(int vehicleid) {
	addVehicle(vehicleid);
}

void vehicleGone(int vehicleid) {
	destroyJointsOf(Hit::Vehicle, vehicleid);
	removeVehicle(vehicleid);
}

void actorMade(int actorid) {
	addActor(actorid);
}

void actorGone(int actorid) {
	destroyJointsOf(Hit::Actor, actorid);
	removeActor(actorid);
}

void objectGone(int objectid) {
	loseObject(objectid);
}

void objectShot(int objectid, const Bullet& bullet) {
	shootObject(objectid, bullet);
}

void playerObjectShot(int modelid, Vector3 position, const Bullet& bullet) {
	shootObject(modelid, position, bullet);
}

void vehicleExploded(Vector3 position) {
	if (finite(position)) {
		blast(position, VehicleBlast);
	}
}

void restarted() {
	State& s = state();
	s.restarted = true;
	// The server destroyed the objects of the players too.
	s.standIns.clear();
}

void stop() {
	State& s = state();
	s.walkUpdates.clear();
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
}

}
