#pragma once

#include <string>

namespace physics {

/**
 * What the server configures, from `config.json` under `3dandreas` in open.mp and from
 * `scriptfiles/3dandreas/config.cfg` in SA-MP, under the same names: `threads`, `rate` and so on.
 */
struct Settings {
	std::string database = "scriptfiles/3dandreas/world.db";
	std::string models = "scriptfiles/3dandreas/models.json";
	std::string navmesh = "scriptfiles/3dandreas/navmesh.db";
	int threads = 2;
	float rate = 60.0f;
	float gravity = 9.81f;
	float syncError = 0.1f;
	float syncHorizon = 0.3f;
	float collisionSpeed = 1.0f;
	float bounceSpeed = 0.1f;
	float contactDistance = 0.02f;
	bool contactCache = false;
	float drawDistance = 0.0f;
	float floor = -100.0f;
	float maxUpdates = 1000.0f;
	int carriers = 400;
	bool countFrames = false;
	bool vehicles = true;
	int extraBodies = 20000;
	bool updateWalkMesh = false;
};

}
