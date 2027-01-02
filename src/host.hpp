#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include <types.hpp>

#include <glm/gtc/quaternion.hpp>

/**
 * What 3DAndreas asks of the server it runs in, open.mp as a component or SA-MP as a plugin. Each
 * server gives its own definitions in `src/omp` and `src/samp`, and the rest of the sources know no
 * server.
 *
 * The lists of players, vehicles and actors are read again at each call of `players`, `vehicles` and
 * `actors`, or once a tick where reading them is dear, and stay valid until the next of the same call.
 */
namespace physics::host {

enum class PedState : uint8_t {
	None,
	OnFoot,
	Driver,
	Passenger,
	Wasted,
	Spectating,
	Other
};

/**
 * A player or bot. `velocity` is in the units of the game. `counts` is whether the drunk level is there only
 * to count frames, which scripts do not see.
 */
struct PlayerView {
	int id = -1;
	PedState state = PedState::None;
	bool bot = false;
	Vector3 position = Vector3(0.0f);
	Vector3 velocity = Vector3(0.0f);
	int world = 0;
	int interior = 0;
	int drunkLevel = 0;
	bool counts = false;
};

/**
 * The camera a player's client last sent: where it is, where it looks, its zoom as a field of view in
 * degrees and the aspect ratio of the screen.
 */
struct AimView {
	Vector3 position = Vector3(0.0f);
	Vector3 front = Vector3(0.0f);
	float zoom = 0.0f;
	float aspect = 0.0f;
};

/**
 * A vehicle. Its rotation, the one the game syncs, its velocity in the units of the game, the player who
 * drives it, `-1` for nobody or a bot, and whether anybody does, a bot too, hold something only when it was
 * read with its motion, which few ask for.
 */
struct VehicleView {
	int id = -1;
	int model = 0;
	Vector3 position = Vector3(0.0f);
	int world = 0;
	int interior = 0;
	glm::quat rotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
	Vector3 velocity = Vector3(0.0f);
	int driver = -1;
	bool driven = false;
};

/**
 * An actor. Actors have no interior.
 */
struct ActorView {
	int id = -1;
	Vector3 position = Vector3(0.0f);
	int world = 0;
};

/**
 * Write a line to the log of the server, as information or as a warning, with the arguments of
 * `printf`. The sources share the formatting, and each server gives `printLine` and `warnLine`.
 */
void print(const char* format, ...);
void warn(const char* format, ...);
void printLine(const char* text);
void warnLine(const char* text);

const std::vector<PlayerView>& players();
bool player(int playerid, PlayerView& view);
bool aim(int playerid, AimView& view);

/**
 * What a player presses, as `GetPlayerKeys` gives it, and the way they face, in degrees.
 */
struct KeysView {
	int keys = 0;
	int upDown = 0;
	int leftRight = 0;
	float facing = 0.0f;
};

bool keys(int playerid, KeysView& view);

/**
 * Set how drunk a player is, to count their frames. Up to 2000 their game shows nothing of it, and with open.mp
 * scripts find none of it.
 */
void setDrunkLevel(int playerid, int level);

/**
 * The vehicle a player sits in, `-1` on foot.
 */
int playerVehicle(int playerid);

/**
 * How many seconds a message takes to the client of a player and back.
 */
float ping(int playerid);

/**
 * What waits to be sent to a player: how many messages, how many bits a second their connection is given, and how
 * many messages a second the server lets them acknowledge. `asked` counts all that they were sent to acknowledge, by
 * anyone, `away` of those they have not yet, and `resends` counts those that got lost and were sent again.
 */
struct Queue {
	int waiting = 0;
	int away = 0;
	unsigned asked = 0;
	int resends = 0;
	float bits = 0.0f;
	float acks = 0.0f;
};

Queue queueOf(int playerid);

/**
 * Whether the server has vehicles, actors and objects at all.
 */
bool hasVehicles();
bool hasActors();
bool hasObjects();

const std::vector<VehicleView>& vehicles(bool motion = false);
bool vehicle(int vehicleid, VehicleView& view, bool motion = false);

/**
 * Have the driver of a vehicle go on at a velocity, in the units of the game.
 */
void setVehicleVelocity(int vehicleid, Vector3 velocity);

/**
 * Read the vehicles of the server now if this tick has not, where a server reads them once a tick,
 * so the sources hear of the vehicles made since. Nothing where they are read at each call.
 */
void readVehicles();

const std::vector<ActorView>& actors();
bool actor(int actorid, ActorView& view);

/**
 * Read the actors of the server now if this tick has not, where a server reads them once a tick, so
 * the sources hear of the actors made since. Nothing where they are read at each call.
 */
void readActors();

/**
 * A global object, which every player sees. They are not told of one that is `told` later, as it is attached
 * or detached.
 *
 * @return     - the object
 *             - `-1` none could be made
 */
int createObject(int modelid, Vector3 position, Vector3 rotation, float drawDistance, bool told = true);

/**
 * Take the free ids below the one of an object, for everyone or of those that a player has by `playerid`, with
 * objects that nobody is told of. What is made before `freeIds` gets a higher one, unless too many were free.
 */
std::vector<int> takeIds(int objectid, int playerid = -1);
void freeIds(const std::vector<int>& taken, int playerid = -1);

/**
 * How many more objects the game of the player who has most of them can show.
 */
int objectRoom();
bool objectExists(int objectid);
bool objectMoving(int objectid);
void stopObject(int objectid);
void placeObject(int objectid, Vector3 position, Vector3 rotation);
void moveObject(int objectid, Vector3 target, Vector3 rotation, float speed);

void turnObject(int objectid, Vector3 rotation);

/**
 * Does something that stops, places and turns objects, which no client hears of.
 */
void silently(const std::function<void()>& change);

/**
 * Puts an object somewhere for the server alone.
 */
void settleObject(int objectid, Vector3 position, Vector3 rotation);

/**
 * Put an object elsewhere on its way without stopping it.
 */
void shiftObject(int objectid, Vector3 position);

/**
 * Moves an object for the server alone.
 */
void moveSilently(int objectid, Vector3 from, Vector3 target, Vector3 rotation, float speed);
void destroyObject(int objectid);

/**
 * Have an object go where another does, `offset` from it by its axes and `tilt`ed, or stand by itself again at
 * a place. One that `turns` does so as the other one does, or else it is always turned as it is made. The
 * clients make it again for either, after they drew the one they had. Only where the server `tellsApart`.
 */
void attachObject(int objectid, int carrierid, Vector3 offset, Vector3 tilt, bool turns);
void detachObject(int objectid, Vector3 position, Vector3 rotation);

/**
 * Turn an object that goes along with another without its turns. Only `players` are told.
 */
void turnAttached(int objectid, Vector3 offset, Vector3 tilt, const std::vector<int>& players);

/**
 * Whether the server can tell some players of an object what the others do not hear.
 */
bool tellsApart();

/**
 * Who hears of an object: the player `only`, or everyone `but` some. The server itself does not, and takes
 * the object to be where it was. What is `unordered` does not wait for a message that got lost on its way, and
 * a lost one gets there after what was told later. What is `fleeting` is not sent again, for something newer follows.
 */
struct Audience {
	int only = -1;
	std::vector<int> but;
	bool unordered = false;
	bool fleeting = false;
};

void tellStop(const Audience& audience, int objectid);
void tellPlace(const Audience& audience, int objectid, Vector3 position);
void tellTurn(const Audience& audience, int objectid, Vector3 rotation);

/**
 * Stops an object, turns it where `turned` says if it does, and moves it from there. The game first puts what is
 * told another move without a stop where it was going, and has what is only stopped stand, so to who does not wait
 * for a message that got lost it goes in one datagram: they get all of it or nothing.
 */
void tellMove(const Audience& audience, int objectid, const Vector3* turned, Vector3 from, Vector3 target, Vector3 rotation, float speed);

/**
 * Makes an object of a player anew, as it is `turned` now, and moves it from there, all in one datagram that is not
 * sent again. What the game did to the one before is gone.
 *
 * @return     false for one with materials or attached to something, which a player is not told of so
 */
bool tellAnew(int playerid, int objectid, Vector3 turned, Vector3 from, Vector3 target, Vector3 rotation, float speed);

/**
 * An object and all that is attached to it, each one after what it is attached to. It is a global one, or one that
 * only a player has.
 */
std::vector<int> withAttached(int objectid, int playerid = -1);

/**
 * Give one player copies of an object `withAttached`, global or `theirs`, the first of which stands by itself at
 * a place.
 *
 * @return     the objects of the player in the same order, or nothing when the first could not be made
 */
std::vector<int> copyObjects(int playerid, const std::vector<int>& objectids, bool theirs, Vector3 position);
void destroyCopies(int playerid, const std::vector<int>& copies);

/**
 * Have the client of a player make copies again, the first of them at a place.
 */
void renewCopies(int playerid, const std::vector<int>& copies, Vector3 position, Vector3 rotation);

/**
 * Show one player a square of the map, as a gang zone of its own.
 *
 * @param      colour  RGBA.
 *
 * @return     - what `hideSquare` takes
 *             - `-1` the player has no gang zone free
 */
int showSquare(int playerid, float x, float y, float size, uint32_t colour);
void hideSquare(int playerid, int square);

/**
 * The model file of a custom model of the server.
 *
 * @return     - `true` the model is a custom model, and `path` is its file
 *             - `false` it is not, or the server has none
 */
bool customModelFile(int modelid, std::string& path);

}
