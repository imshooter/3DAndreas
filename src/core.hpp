#pragma once

#include "settings.hpp"

#include <types.hpp>

struct tagAMX;

/**
 * What the server a layer runs 3DAndreas in calls on it. This header leaves out the abstract machine,
 * so a layer may include it beside its own `amx.h`.
 */
namespace physics {

/**
 * Read the database, the model settings and the navigation mesh, build the world and the map, and tell
 * the log what was read. Values out of range in `settings` are brought within it.
 */
void start(const Settings& settings);

/**
 * Advance the simulation and the routes by the time since the last tick.
 *
 * @param      elapsed  Seconds since the last tick.
 */
void tick(double elapsed);

/**
 * Give a script the natives, and forget what a script made when it unloads.
 */
void scriptLoaded(tagAMX* amx);
void scriptUnloaded(tagAMX* amx);

/**
 * A player left, a vehicle or an actor was made, or a vehicle, actor or object of the server was
 * destroyed.
 */
void playerLeft(int playerid);
void vehicleMade(int vehicleid);
void vehicleGone(int vehicleid);
void actorMade(int actorid);
void actorGone(int actorid);
void objectGone(int objectid);

/**
 * A bullet that hit an object: where it came from, where it hit, from the place of the object on its axes,
 * and how many pellets the shot had.
 */
struct Bullet {
	Vector3 origin;
	Vector3 offset;
	int pellets;
};

/**
 * A bullet of a player hit a global object, or an object of `modelid` that one player has at `position`.
 */
void objectShot(int objectid, const Bullet& bullet);
void playerObjectShot(int modelid, Vector3 position, const Bullet& bullet);

/**
 * A vehicle exploded on the screens of the players.
 */
void vehicleExploded(Vector3 position);

/**
 * The gamemode restarted, which destroyed every global object.
 */
void restarted();

/**
 * Destroy every body and stop the world.
 */
void stop();

}
