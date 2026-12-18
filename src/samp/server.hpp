#pragma once

/**
 * The SA-MP server 3DAndreas runs in as a plugin.
 */
namespace physics::samp {

using Logger = void (*)(const char* format, ...);

void setLogger(Logger logger);

/**
 * Start a new tick: the players, vehicles and actors are read again the first time the sources ask
 * for them in it, and the objects 3DAndreas made are checked for any a script destroyed.
 *
 * @param      now  Seconds since the plugin loaded.
 */
void beginTick(double now);

/**
 * Check at once the objects 3DAndreas made for any destroyed, as a gamemode restart destroys them all.
 */
void checkObjectsNow();

/**
 * While a script unloads, keep the objects and gang zones to destroy for later: the server took its
 * pools down already when it unloads the scripts to shut down.
 */
void setUnloading(bool unloading);

/**
 * Destroy the objects and gang zones kept while a script unloaded, at the next tick or before the next
 * script loads, the first to come. An object a gamemode restart destroyed, or whose id holds another
 * object now, stays.
 */
void flushUnloaded();

/**
 * Forget the players, vehicles, actors and objects read so far.
 */
void forgetServer();

}
