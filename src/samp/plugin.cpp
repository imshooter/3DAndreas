#include "natives.hpp"
#include "server.hpp"

#include "../amxapi.hpp"
#include "../core.hpp"
#include "../host.hpp"

#include <chrono>
#include <cstdlib>
#include <fstream>
#include <string>

#if defined _WIN32
	#define PLUGIN_CALL __stdcall
	#define PLUGIN_EXPORT extern "C"
#else
	#define PLUGIN_CALL
	#define PLUGIN_EXPORT extern "C" __attribute__((visibility("default")))
#endif

namespace {

/**
 * What the SA-MP server hands a plugin in `Load`, and what a plugin tells it it does in `Supports`.
 */
constexpr int DataLogprintf = 0x00;
constexpr int DataAmxExports = 0x10;
constexpr unsigned SupportsVersion = 0x0200;
constexpr unsigned SupportsAmxNatives = 0x10000;
constexpr unsigned SupportsProcessTick = 0x20000;

const char* const ConfigFile = "scriptfiles/3dandreas/config.cfg";
const char* const ServerConfigFile = "server.cfg";
const char* const ServerConfigPrefix = "3dandreas.";

std::chrono::steady_clock::time_point loadedAt;
std::chrono::steady_clock::time_point tickedAt;
bool scriptGone = false;

std::string trimmed(const std::string& text) {
	size_t first = text.find_first_not_of(" \t\r\n");
	size_t last = text.find_last_not_of(" \t\r\n");
	return first == std::string::npos ? std::string() : text.substr(first, last - first + 1);
}

bool truth(const std::string& value) {
	return value == "1" || value == "true" || value == "yes" || value == "on";
}

/**
 * The settings of `scriptfiles/3dandreas/config.cfg`, one to a line under the names they have in
 * `config.json` on open.mp: `threads 2`. A line that starts with `#` is a comment, and a missing
 * file leaves every setting at its default. Lines `3dandreas.` left in `server.cfg`, where the
 * first build of 0.9.2 read them, are reported and not read.
 */
physics::Settings readSettings() {
	physics::Settings settings;
	std::ifstream file(ConfigFile);
	std::string line;
	while (std::getline(file, line)) {
		line = trimmed(line);
		size_t space = line.find_first_of(" \t");
		if (space == std::string::npos || line[0] == '#') {
			continue;
		}
		std::string key = line.substr(0, space);
		std::string value = trimmed(line.substr(space));
		float number = float(std::atof(value.c_str()));
		if (key == "database") {
			settings.database = value;
		} else if (key == "models") {
			settings.models = value;
		} else if (key == "navmesh") {
			settings.navmesh = value;
		} else if (key == "threads") {
			settings.threads = std::atoi(value.c_str());
		} else if (key == "rate") {
			settings.rate = number;
		} else if (key == "gravity") {
			settings.gravity = number;
		} else if (key == "sync_error") {
			settings.syncError = number;
		} else if (key == "sync_horizon") {
			settings.syncHorizon = number;
		} else if (key == "collision_speed") {
			settings.collisionSpeed = number;
		} else if (key == "bounce_speed") {
			settings.bounceSpeed = number;
		} else if (key == "contact_distance") {
			settings.contactDistance = number;
		} else if (key == "contact_cache") {
			settings.contactCache = truth(value);
		} else if (key == "draw_distance") {
			settings.drawDistance = number;
		} else if (key == "floor") {
			settings.floor = number;
		} else if (key == "max_updates") {
			settings.maxUpdates = number;
		} else if (key == "carriers") {
			settings.carriers = std::atoi(value.c_str());
		} else if (key == "count_frames") {
			settings.countFrames = truth(value);
		} else if (key == "vehicles") {
			settings.vehicles = truth(value);
		} else if (key == "extra_bodies") {
			settings.extraBodies = std::atoi(value.c_str());
		} else if (key == "update_walk_mesh") {
			settings.updateWalkMesh = truth(value);
		} else {
			physics::host::warn("[3DAndreas] %s: there is no setting %s.", ConfigFile, key.c_str());
		}
	}
	std::ifstream server(ServerConfigFile);
	while (std::getline(server, line)) {
		if (trimmed(line).compare(0, std::char_traits<char>::length(ServerConfigPrefix), ServerConfigPrefix) == 0) {
			physics::host::warn("[3DAndreas] %s: lines that start with %s are not read. Move them to %s without that prefix, as threads 2.", ServerConfigFile, ServerConfigPrefix, ConfigFile);
			break;
		}
	}
	return settings;
}

}

PLUGIN_EXPORT unsigned int PLUGIN_CALL Supports() {
	return SupportsVersion | SupportsAmxNatives | SupportsProcessTick;
}

PLUGIN_EXPORT bool PLUGIN_CALL Load(void** data) {
	physics::samp::setLogger(reinterpret_cast<physics::samp::Logger>(data[DataLogprintf]));
	physics::amxapi::setFunctions(reinterpret_cast<void* const*>(data[DataAmxExports]));
	loadedAt = std::chrono::steady_clock::now();
	tickedAt = loadedAt;
	physics::start(readSettings());
	return true;
}

PLUGIN_EXPORT void PLUGIN_CALL Unload() {
	physics::samp::forgetNatives();
	physics::samp::forgetServer();
	physics::stop();
}

PLUGIN_EXPORT int PLUGIN_CALL AmxLoad(AMX* amx) {
	physics::samp::addScript(amx);
	physics::samp::flushUnloaded();
	physics::scriptLoaded(amx);
	if (scriptGone) {
		scriptGone = false;
		physics::samp::checkObjectsNow();
		physics::restarted();
	}
	return AMX_ERR_NONE;
}

PLUGIN_EXPORT int PLUGIN_CALL AmxUnload(AMX* amx) {
	physics::samp::setUnloading(true);
	physics::scriptUnloaded(amx);
	physics::samp::setUnloading(false);
	physics::samp::removeScript(amx);
	scriptGone = true;
	return AMX_ERR_NONE;
}

PLUGIN_EXPORT void PLUGIN_CALL ProcessTick() {
	auto now = std::chrono::steady_clock::now();
	double elapsed = std::chrono::duration<double>(now - tickedAt).count();
	tickedAt = now;
	physics::samp::beginTick(std::chrono::duration<double>(now - loadedAt).count());
	physics::tick(elapsed);
}
