#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <sdk.hpp>
#include <Server/Components/Actors/actors.hpp>
#include <Server/Components/CustomModels/custommodels.hpp>
#include <Server/Components/Objects/objects.hpp>
#include <Server/Components/Pawn/pawn.hpp>
#include <Server/Components/Vehicles/vehicles.hpp>

#include <glm/gtc/quaternion.hpp>

#include "database.hpp"
#include "routeline.hpp"
#include "routing.hpp"
#include "rust.hpp"
#include "walkmesh.hpp"

namespace physics {

constexpr int InvalidPhys = -1;
constexpr RustBody NoBody = 0;
constexpr RustShape NoShape = 0;
constexpr int InvalidObject = 0xFFFF;
constexpr float StandardGravity = 9.81f;

/**
 * @brief      The interior of the map pieces the game shows in every interior, its area 13, as
 *             the arcades of downtown Los Santos.
 */
constexpr int EveryInterior = 13;

/**
 * @brief      Metres per second in one unit of the velocity the game syncs, and the longest a player
 *             or a vehicle is carried on by its velocity when no new position arrives.
 */
constexpr float GameVelocity = 50.0f;
constexpr double SyncLead = 0.1;

/**
 * @brief      Room for every surface id of the game, and the surfaces the game gives to peds and to
 *             vehicles, which the bodies of players and vehicles take.
 */
constexpr int SurfaceCount = 256;
constexpr uint8_t SurfacePed = 62;
constexpr uint8_t SurfaceCar = 63;

/**
 * @brief      What a body stands for, numbered as the core numbers it.
 */
enum class Kind : uint32_t {
	Map = 1,
	Object = 2,
	Static = 3,
	Player = 4,
	Zone = 5,
	Vehicle = 6,
	Actor = 7
};

/**
 * @brief      What a collision hit, in the order of `A3D_HIT` in 3DAndreas.inc.
 */
enum class Hit : int {
	Map = 0,
	Object = 1,
	Static = 2,
	Player = 3,
	Vehicle = 4,
	Water = 5,
	Actor = 6
};

/**
 * @brief      What a body collides with, in the order of `A3D_COLLIDE` in 3DAndreas.inc.
 * `CollideAll` holds every kind of body and not the water.
 */
constexpr uint32_t CollideMap = 1;
constexpr uint32_t CollideObjects = 2;
constexpr uint32_t CollideStatic = 4;
constexpr uint32_t CollidePlayers = 8;
constexpr uint32_t CollideVehicles = 16;
constexpr uint32_t CollideActors = 64;
constexpr uint32_t CollideAll = 95;

/**
 * @brief      Rays and lines of sight stop at the surface of the water. Bodies never collide with it.
 */
constexpr uint32_t CollideWater = 32;

/**
 * @brief      How far above the position of a ped its chest is, the point sight and the screen aim at.
 */
constexpr float ChestHeight = 0.5f;

/**
 * @brief      Numbers a script may keep on each physics object with `A3D_SetExtra`.
 */
constexpr int ExtraSlots = 8;

/**
 * @brief      The bit of a slot that makes it a key of a script's own, `A3D_EXTRA_KEY` in the include,
 *             kept in a list made with the first key a body holds.
 */
constexpr cell ExtraKeyFlag = 0x40000000;

/**
 * @brief      How the object that players see follows a body.
 */
enum class Sync {
	None,
	Object,
	Script
};

/**
 * @brief      A body created by a script: a moving object, a static object or a zone.
 *
 * `from`, `to`, `speed`, `sentAt` and `duration` describe the last move sent, and `turnedFrom` and
 * `rotation` the rotation it turns through, so what the client shows can be worked out at any time.
 * `heading` is `rotation` as a quaternion. `lastVelocity` is the velocity the last sync saw, at
 * `velocityAt`, which gives the acceleration of the body, and `braking` its horizontal part averaged
 * over the last syncs, which tells where a sliding body stops. `offset` is how far the client was from
 * the body when the last move went out, which the move takes away as it runs.
 * `reach` is how far the shape reaches from its centre, which turns an angle into a distance.
 * A static object or zone that `A3D_MoveObject` moves goes from `travelFrom` to `travelTo` and turns
 * from `travelTurnFrom` to `travelTurnTo`, `travelled` of `travelLength` metres at `travelSpeed`.
 */
struct Body {
	RustBody id = NoBody;
	bool used = false;
	Kind kind = Kind::Object;
	int modelid = -1;
	int world = -1;
	int interior = -1;
	uint32_t collisions = CollideAll;
	AMX* owner = nullptr;
	float mass = 0.0f;
	Vector3 acceleration = Vector3(0.0f);
	float rollingFriction = 0.0f;
	float collisionSpeed = 1.0f;
	Sync sync = Sync::None;
	int objectid = -1;
	Vector3 from = Vector3(0.0f);
	Vector3 to = Vector3(0.0f);
	Vector3 turnedFrom = Vector3(0.0f);
	Vector3 rotation = Vector3(0.0f);
	glm::quat heading = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
	Vector3 lastVelocity = Vector3(0.0f);
	Vector3 braking = Vector3(0.0f);
	double velocityAt = -1.0;
	float offset = 0.0f;
	float reach = 0.5f;
	float syncError = 0.1f;
	float speed = 0.0f;
	double sentAt = 0.0;
	double duration = 0.0;
	float buoyancy = 0.0f;
	float drag = 1.0f;
	std::array<cell, ExtraSlots> extra = {};
	std::unique_ptr<std::vector<std::pair<cell, cell>>> keyed;
	Vector3 travelFrom = Vector3(0.0f);
	Vector3 travelTo = Vector3(0.0f);
	glm::quat travelTurnFrom = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
	glm::quat travelTurnTo = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
	float travelLength = 0.0f;
	float travelled = 0.0f;
	float travelSpeed = 0.0f;
};

struct Collision {
	int phys;
	RustBody id;
	Hit hit;
	int hitid;
	Vector3 point;
	float speed;
};

struct Stop {
	int phys;
	RustBody id;
};

/**
 * @brief      A moving object that entered or left a zone.
 */
struct Crossing {
	int zone;
	RustBody zoneId;
	int phys;
	RustBody physId;
	bool entered;
};

/**
 * @brief      A script that removed a map object with `A3D_RemoveBuilding`, in one virtual world or
 *             in every world, `-1`. The map object comes back when no script that removed it is left.
 */
struct Removal {
	AMX* owner = nullptr;
	int world = -1;
};

/**
 * @brief      A loaded script.
 *
 * Publics are found by name at each call, because a library can rename and sort the table of
 * publics after the script loads.
 */
struct Script {
	IPawnScript* api = nullptr;
};

/**
 * @brief      The shape `models.json` gives a model when it moves, `Collision` for the convex hull of
 *             its collision.
 */
enum class ModelShape {
	Collision,
	Sphere,
	Box,
	Cylinder
};

/**
 * @brief      What `models.json` says of a model, which `A3D_CreateObject` follows. A value left out
 *             keeps the default of a moving object.
 *
 * The sizes are final: what the file leaves out was taken from the bounds of the model when it was
 * read. `axis` is `0`, `1` or `2` for the X, Y or Z axis of a cylinder, and `offset` places the centre
 * of the shape from the origin of the model.
 */
struct ModelSettings {
	ModelShape shape = ModelShape::Collision;
	float radius = 0.0f;
	float height = 0.0f;
	int axis = 2;
	Vector3 size = Vector3(0.0f);
	Vector3 offset = Vector3(0.0f);
	std::optional<float> mass;
	std::optional<float> friction;
	std::optional<float> bounce;
	std::optional<float> linearDamping;
	std::optional<float> angularDamping;
	std::optional<float> rollingFriction;
	std::optional<float> buoyancy;
	float drag = 1.0f;
	std::optional<float> syncError;
};

/**
 * @brief      A route a script found, with the distance along it at each of its points, and where
 *             along it `A3D_GetRouteProgress` last placed someone and on which segment.
 */
struct Route {
	bool used = false;
	AMX* owner = nullptr;
	RouteType type = RouteType::Fastest;
	RouteResult result;
	std::vector<float> along;
	float position = 0.0f;
	uint32_t segment = 0;
};

/**
 * @brief      A route shown on the map of a player as a line of gang zones that moves on as the player
 *             goes. `colour` is ready to send, `position` is how far along the route the player is and
 *             `segment` the segment they are on, `turn` and `step` the next turn and the distance to
 *             it in steps last told to the script, `closest` the nearest the player has been to the
 *             route, and `strayed` and `arrived` keep each event from repeating.
 *
 * Each square in `shown` holds a client id taken in the gang zone data of the player, which
 * `reserveClientID` only finds and `setClientID` takes. It is set to `RouteSquareZone`, since no gang
 * zone of the server has that id: theirs count from 1, 0 marks a free client id and -1 an invalid one.
 */
struct RouteDisplay {
	int route = -1;
	uint32_t colour = 0;
	float width = 0.0f;
	int squares = 0;
	float position = 0.0f;
	uint32_t segment = 0;
	int turn = -1;
	int step = -1;
	float closest = 0.0f;
	std::vector<LineSquare> shown;
	bool strayed = false;
	bool arrived = false;
};

struct Settings {
	std::string database = "scriptfiles/3dandreas/world.db";
	std::string models = "scriptfiles/3dandreas/models.json";
	std::string navmesh = "scriptfiles/3dandreas/navmesh.db";
	float rate = 60.0f;
	float syncError = 0.1f;
	float syncHorizon = 0.3f;
	float collisionSpeed = 1.0f;
	float contactDistance = 0.02f;
	float drawDistance = 0.0f;
	float floor = -100.0f;
	float maxUpdates = 1000.0f;
	bool vehicles = true;
};

struct State {
	Settings settings;
	ICore* core = nullptr;
	IPawnComponent* pawn = nullptr;
	IObjectsComponent* objects = nullptr;
	IVehiclesComponent* vehicles = nullptr;
	IActorsComponent* actors = nullptr;
	ICustomModelsComponent* customModels = nullptr;
	IPlayerPool* players = nullptr;
	std::mt19937 random;
	std::unordered_map<int, Model> models;
	std::unordered_set<int> customWithoutCollision;
	std::unordered_map<int, ModelSettings> modelSettings;
	std::unordered_map<int, ModelSettings> modelValues;
	std::vector<Placement> placements;
	std::vector<uint8_t> placementPlaced;
	std::vector<uint8_t> placementRemoved;
	std::unordered_map<uint32_t, std::vector<Removal>> removals;
	std::vector<Water> waters;
	std::vector<Surface> surfaces;
	bool colAndreas = false;
	std::vector<std::vector<int>> waterCells;
	float waterMinX = 0.0f;
	float waterMinY = 0.0f;
	int waterColumns = 0;
	int waterRows = 0;
	std::unordered_map<int, RustShape> staticShapes;
	std::unordered_map<int, RustShape> dynamicShapes;
	RustShape playerShape = NoShape;
	RustEngine* engine = nullptr;
	std::vector<Body> bodies;
	std::vector<int> freeBodies;
	std::vector<int> accelerated;
	std::vector<int> rolling;
	std::vector<int> floating;
	std::vector<int> travelling;
	std::vector<int> objectBodies;
	std::vector<int> orphans;
	bool restarted = false;
	std::vector<RustBody> playerBodies;
	std::vector<int> playerWorlds;
	std::vector<int> playerInteriors;
	std::vector<Vector3> playerSeen;
	std::vector<double> playerSeenAt;
	std::unordered_map<int, RustShape> vehicleShapes;
	std::vector<RustBody> vehicleBodies;
	std::vector<int> vehicleModels;
	std::vector<int> vehicleWorlds;
	std::vector<int> vehicleInteriors;
	std::vector<Vector3> vehiclePositions;
	std::vector<glm::quat> vehicleRotations;
	std::vector<double> vehicleSeenAt;
	std::vector<uint8_t> vehicleMoving;
	std::vector<RustBody> actorBodies;
	std::vector<int> actorWorlds;
	std::vector<Vector3> actorPositions;
	std::vector<uint8_t> actorMoving;
	std::unordered_map<AMX*, Script> scripts;
	RouteNetwork roadNetwork;
	RouteNetwork walkNetwork;
	WalkMesh walkMesh;
	std::vector<Route> routes;
	std::vector<int> freeRoutes;
	std::vector<RouteDisplay> routeDisplays;
	std::chrono::steady_clock::time_point routesStarted;
	double routesUpdatedAt = 0.0;
	bool routesAnnounced = true;
	std::vector<Collision> collisions;
	std::vector<Stop> stops;
	std::vector<Stop> arrivals;
	std::vector<Crossing> crossings;
	double accumulator = 0.0;
	double now = 0.0;
	uint64_t updates = 0;
	double budget = 0.0;
	double syncedAt = 0.0;
	double milliseconds = 0.0;
	int mapBodies = 0;
};

/**
 * @brief      The state of the component.
 */
State& state();

/**
 * @brief      Start the physics world of the core.
 */
void startWorld();
void stopWorld();

/**
 * @brief      Read the collision of every model, the map placements, the surfaces and the water from
 *             a database of the component, or from a ColAndreas database.
 *
 * @param      path  Path of the database.
 *
 * @return     - `true` the database was read
 *             - `false` the file is missing, truncated or of an unknown kind
 */
bool loadDatabase(const std::string& path);

/**
 * @brief      Read what `models.json` says of each model, after the database, whose bounds give the
 *             sizes the file leaves out. A wrong value is reported and skipped, and a model whose
 *             shape cannot be made is left out.
 *
 * @param      path  Path of the file.
 *
 * @return     - the number of models read
 *             - `-1` the file is missing
 */
int loadModelSettings(const std::string& path);

/**
 * @brief      What `models.json` says of a model, or `nullptr` when it says nothing.
 */
const ModelSettings* findModelSettings(int modelid);

/**
 * @brief      What `A3D_CreateObject` gives a model: the values of `models.json`, and for the ones it
 *             leaves out an estimate from the model itself. The mass is the volume of the shape it
 *             moves with times the density of what most of its collision is made of, and friction
 *             and bounce are those of that material. Worked out once for each model.
 *
 * @param      shape  The shape the model moves with, from `dynamicShape`.
 */
const ModelSettings& modelValues(int modelid, RustShape shape);

/**
 * @brief      Sort the water polygons into cells, for `waterLevel`.
 */
void indexWater();

/**
 * @brief      The height of the water at a point of the map, the highest where two polygons cover
 *             it. Past the polygons lies the sea at level `0.0`, as in the game.
 *
 * @return     - `true` water covers the point
 *             - `false` it does not, or the database has no water
 */
bool waterLevel(float x, float y, float& level);

/**
 * @brief      Whether a point lies under the surface of the water with nothing of the map between
 *             them, so the pool of an interior placed in the sky does not fill the land below it.
 *             Water has no interior metadata, so its occlusion includes every interior.
 */
bool underWater(Vector3 point, float& level, int world = -1);

/**
 * @brief      Whether the map lies between two points.
 */
bool mapBetween(Vector3 from, Vector3 to, int world = -1);

/**
 * @brief      Where a segment first crosses the surface of the water, as a fraction of its length.
 *             With a `radius`, where a sphere moved along it first touches the surface, or `0.0`
 *             when it already does at the start.
 *
 * @return     - `true` the segment crosses the water
 *             - `false` it does not, or the database has no water
 */
bool waterAlong(Vector3 from, Vector3 to, float& fraction, float radius = 0.0f);

/**
 * @brief      Push the floating bodies that are in water up by their buoyancy.
 */
void applyBuoyancy(float elapsed);

/**
 * @brief      Float a body in water, or stop it floating when `buoyancy` is `0.0`.
 */
void setBuoyancy(int index, float buoyancy, float drag);

/**
 * @brief      Add every map placement of the database to the world as a static body.
 *
 * @return     the number of map bodies added
 */
int buildMap();

/**
 * @brief      Bring back the map objects no other script removed, when a script unloads.
 */
void forgetRemovals(AMX* amx);

/**
 * @brief      The collision of a model: from the database, or for a custom model of the server the
 *             collision its model file holds, read the first time it is asked for.
 *
 * @return     - the model
 *             - `nullptr` neither has it
 */
const Model* findModel(int modelid);

/**
 * @brief      The shape a model collides with when it stands still.
 *
 * @return     - the shape
 *             - `nullptr` the model has no collision
 */
RustShape staticShape(int modelid);

/**
 * @brief      The shape a model collides with when it moves: the sphere, box or cylinder
 *             `models.json` gives it, or a convex hull of its collision.
 *
 * @return     - the shape
 *             - `nullptr` the model has no collision and no shape in `models.json`
 */
RustShape dynamicShape(int modelid);

/**
 * @brief      Turn the rotation of a SA-MP object into the quaternion of a body.
 */
glm::quat toQuat(Vector3 euler);

/**
 * @brief      Turn the quaternion of a body into the rotation of a SA-MP object.
 */
Vector3 toEuler(const glm::quat& rotation);

/**
 * @brief      How a body moves and which bodies it meets, numbered as the core numbers them: static
 *             shapes and players meet only moving bodies, and moving bodies meet everything.
 */
enum class Motion : uint8_t {
	Static,
	Kinematic,
	Dynamic
};

enum class Layer : uint8_t {
	Static,
	Moving,
	Player
};

/**
 * @brief      The friction and damping of a body given none of its own, kept from the Jolt versions.
 */
constexpr float DefaultFriction = 0.2f;
constexpr float DefaultDamping = 0.05f;

/**
 * @brief      What a body stands for in the core: its kind, its number, what it collides with, and
 *             its world and interior, negative for every one.
 */
RustTagFields tagOf(Kind kind, int index, uint32_t collisions, int world, int interior);

/**
 * @brief      The fields of a body for the core, colliding with everything, with the default friction
 *             and damping, no bounce, full gravity, a mass its shape decides, free to sleep and turn.
 */
RustBodyFields bodyFields(Kind kind, int index, RustShape shape, Motion motion, Layer layer, Vector3 position, const glm::quat& rotation, int world, int interior);

/**
 * @brief      Where a body is, how it is turned and how fast it moves and turns, read from the core;
 *             zero for a body the core does not hold.
 */
Vector3 bodyPosition(RustBody body);
glm::quat bodyRotation(RustBody body);
Vector3 linearVelocity(RustBody body);
Vector3 angularVelocity(RustBody body);

/**
 * @brief      Put a body somewhere, turn it or both, waking it when `wake` is set.
 */
void setBodyPosition(RustBody body, Vector3 position, bool wake);
void setBodyRotation(RustBody body, const glm::quat& rotation, bool wake);
void setBodyPose(RustBody body, Vector3 position, const glm::quat& rotation, bool wake);
/**
 * @brief      Set how fast a body moves, waking it, or how fast it moves and turns, leaving it as
 *             awake or asleep as it was, so what slows a body down lets it come to rest.
 */
void setLinearVelocity(RustBody body, Vector3 velocity);
void setVelocities(RustBody body, Vector3 linear, Vector3 angular);

/**
 * @brief      Where a kinematic body is to be at the end of the next step.
 */
void moveKinematic(RustBody body, Vector3 position, const glm::quat& rotation);

/**
 * @brief      A quaternion as the core takes it, x, y, z and w.
 */
std::array<float, 4> quaternionOf(const glm::quat& rotation);

inline const glm::quat NoTurn(1.0f, 0.0f, 0.0f, 0.0f);

bool nearZero(Vector3 value);

/**
 * @brief      What a hit of a kind of body is for scripts, and the number scripts know the body by:
 *             the model of a map piece, the index of anything else.
 */
Hit hitOf(Kind kind);
int numberOf(const RustSide& side);

/**
 * @brief      A sphere or a box centred on its body, of the default surface, kept in the core until
 *             `a3d_rust_forget_shape` lets it go.
 */
RustShape sphereOf(float radius);
RustShape boxOf(Vector3 size);

/**
 * @brief      Create a body and, for a moving body with a model, the object players see.
 *
 * @param      kind   `Kind::Object` for a moving body, `Kind::Static` or `Kind::Zone` for one that never moves.
 * @param      model  What `models.json` says of the model, whose friction, bounce, damping, rolling
 *                    friction, buoyancy and sync error a moving body takes, or `nullptr`.
 *
 * @return     - the index of the body
 *             - `InvalidPhys` the world is full
 */
int createBody(AMX* owner, RustShape shape, int modelid, Vector3 position, const glm::quat& rotation, float mass, int world, int interior, Kind kind, const ModelSettings* model = nullptr);

/**
 * @brief      Remove a body and the object it moves.
 */
bool destroyBody(int index);

/**
 * @brief      The body of an index, or `nullptr` when the index holds none.
 */
Body* findBody(int index);

/**
 * @brief      Refresh the context and collision mask of a body after either changed.
 */
void regroupBody(Body& body);

void wakeAround(RustBody body);

/**
 * @brief      Push a body by a constant acceleration on every step, or stop pushing it.
 */
void setAcceleration(int index, Vector3 acceleration);

/**
 * @brief      Move a static object or zone in a straight line at a speed, turning it on the way so it
 *             reaches `rotation` as it arrives, and carry what rests on it.
 *
 * @return     the milliseconds the move takes, `0` when it takes none and the body is there already
 */
cell travel(int index, Vector3 target, float speed, const glm::quat& rotation);

/**
 * @brief      End the move of a body where it is, as a static object again.
 *
 * @return     - `true` the body was moving
 *             - `false` it was not
 */
bool stopTravel(int index);

/**
 * @brief      Remove every body a script created.
 */
void forgetScript(AMX* amx);

void removePlayer(int playerid);

/**
 * @brief      Give every vehicle a kinematic box the size of its model, and move the boxes with
 *             the vehicles over the next step, so physics objects and queries meet them.
 */
void updateVehicles();

void removeVehicle(int vehicleid);

/**
 * @brief      Give every actor an upright capsule like the one of a player, and move the capsules with
 *             the actors over the next step, so physics objects and queries meet them.
 */
void updateActors();

void removeActor(int actorid);

/**
 * @brief      The upright capsule of a ped, shared by players and actors.
 */
RustShape pedShape();

/**
 * @brief      Where a player or a vehicle is now, from the last position its client sent, carried on
 *             by the velocity sent with it. Positions arrive every 30 ms or so while the simulation
 *             steps every 17, so a body moved straight to them would jump and stand still in turn and
 *             shove what it touches in pulses. The lead is held to `SyncLead` when packets stop.
 *
 * @param      position  The last position sent.
 * @param      velocity  The velocity sent with it, in the units of the game.
 * @param      since     Seconds since that position arrived.
 */
Vector3 carriedPosition(Vector3 position, Vector3 velocity, double since);

/**
 * @brief      Advance the simulation by the time since the last tick, in fixed steps.
 *
 * @param      elapsed  Seconds since the last tick.
 */
void step(double elapsed);

/**
 * @brief      Send a new move to every moving object whose client position strayed from its body.
 *
 * At most `3dandreas.max_updates` moves go out a second, the objects furthest off first, so no number
 * of objects floods a client. The move aims where the body will be after `3dandreas.sync_horizon`,
 * along the fall of a body in free fall no further than its chord stays within the sync error, where
 * a body sliding to a halt stops by the braking of the last syncs, or where its shape first meets
 * something on the way, so the object players see never goes into a wall or the ground nor past where
 * the body stops. A move that starts away from the body is given that distance to close before
 * another goes out, and a body braking short of where the client heads gets a move at once. A
 * move also goes out when the rotation the client turns to stops matching where the spin of the body
 * takes it by the end of the move, by more than the sync error over the reach of the shape, the angle
 * that moves its far end by that distance. A steady spin sends nothing more, and a bounce or a stop
 * sends a move at once. The path between is the linear turn of the game. A body standing still gets
 * its move within a tenth of a second, and a nudge of a few millimetres when it only turns, since a
 * move that covers no distance takes no time on the client.
 */
void syncBodies();

/**
 * @brief      Bring the object of a body that fell asleep to where the body rests, with one short move
 *             instead of a jump, or at once when only its rotation is off.
 */
void syncRest(Body& body);

/**
 * @brief      Put the object of a body where the body is at once, after a teleport or when a streamer
 *             object takes over.
 */
void syncTeleport(Body& body);

/**
 * @brief      Create the global object that shows a moving body with a model, where the body is.
 */
void showBody(int index);

/**
 * @brief      Destroy the global object that shows a body.
 */
void hideBody(Body& body);

/**
 * @brief      Forget a global object that something else destroyed, so its body stops moving an id
 *             that now belongs to another object.
 */
void loseObject(int objectid);

/**
 * @brief      Give a new global object to the bodies that lost theirs to a gamemode restart, which
 *             destroys every global object. One a script destroyed stays gone.
 */
void reshowBodies();

/**
 * @brief      Call a public of a script, if the script has it.
 *
 * @param      script     Script to call.
 * @param      name       Name of the public.
 * @param      arguments  Arguments in the order the public takes them.
 *
 * @return     - `true` the public was called
 *             - `false` the script has no such public
 */
bool callPublic(Script& script, const char* name, const std::vector<cell>& arguments);

/**
 * @brief      The record of the script that created a body, or `nullptr` when it is gone.
 */
Script* ownerOf(const Body& body);

/**
 * @brief      Register the natives of the component in a script.
 */
void registerNatives(IPawnScript& script);

/**
 * @brief      Register the natives that look into the world: rays, sweeps, overlaps, and players and
 *             vehicles inside a shape.
 */
void registerQueryNatives(IPawnScript& script);

/**
 * @brief      Register the natives that read the data of the database: water, models and surfaces,
 *             and the natives that remove map objects.
 */
void registerMapNatives(IPawnScript& script);

/**
 * @brief      Register the natives that turn rotations and directions: Euler angles and quaternions,
 *             the rotation that stands an object on a surface, and reflections.
 */
void registerGeometryNatives(IPawnScript& script);

/**
 * @brief      What a query hit: the point, the side of the surface facing the query, what the body
 *             stands for, its id in Pawn and the surface of the part hit.
 */
struct QueryHit {
	Vector3 point = Vector3(0.0f);
	Vector3 normal = Vector3(0.0f, 0.0f, 1.0f);
	Hit type = Hit::Map;
	int id = 0;
	int material = 0;
};

/**
 * @brief      What a query meets: bodies of the kinds in `flags`, in a world and an interior, with a
 *             negative value matching every value of that dimension, but neither of two bodies left
 *             out. Zones and removed map objects are never met.
 */
RustReach reachOf(int world, uint32_t flags, int interior = -1, RustBody first = NoBody, RustBody second = NoBody);

/**
 * @brief      The first thing a segment hits, the water too when `flags` has `CollideWater`.
 *
 * Triangles are hit from both sides, as the collision of the game is one sided. A segment that
 * starts inside a box, a sphere or a ped passes out of it unseen.
 */
bool castRay(Vector3 from, Vector3 to, int world, uint32_t flags, QueryHit& hit, int interior = -1, RustBody first = NoBody, RustBody second = NoBody);

/**
 * @brief      Whether anything of the kinds asked for lies between two points.
 */
bool blocked(Vector3 from, Vector3 to, int world, uint32_t flags, int interior = -1);

/**
 * @brief      Everything a segment hits, nearest first, the water too when `flags` has
 *             `CollideWater`.
 *
 * @return     The hits written to `hits`, at most `size`
 */
int castRayAll(Vector3 from, Vector3 to, int world, uint32_t flags, int interior, QueryHit* hits, int size);

/**
 * @brief      Whether a point lies inside the collision of the map, and how deep under its top.
 */
bool insideMap(Vector3 point, int world, int interior, float& depth);

/**
 * @brief      The flags of a surface of the game, as `A3D_MATERIAL` in the include.
 */
uint32_t materialFlags(int material);

/**
 * @brief      Whether a model of the map is one the game knocks over or opens.
 */
bool modelMoves(int modelid);

/**
 * @brief      Where a sphere moved along a segment first touches something, as the centre of the
 *             sphere then.
 */
bool sweepSphere(float radius, Vector3 from, Vector3 to, int world, uint32_t flags, QueryHit& hit, int interior = -1);

/**
 * @brief      Whether a shape placed at a position and turned touches anything of the kinds asked for.
 */
bool touching(RustShape shape, Vector3 position, const glm::quat& rotation, int world, uint32_t flags, int interior = -1);

/**
 * @brief      Write ids nearest first into a Pawn array, as many as fit.
 *
 * @return     the number of ids written
 */
cell writeNearest(AMX* amx, std::vector<std::pair<float, int>>& found, cell address, cell size);

/**
 * @brief      Whether a player is in the world: spawned, alive and not spectating.
 */
bool present(IPlayer& player);

/**
 * @brief      The capsule of a player and the box of the vehicle they are in, which a ray from their
 *             camera leaves out.
 */
void ownBodies(IPlayer& player, RustBody& own, RustBody& ride);

/**
 * @brief      The rotation of the body of a vehicle, the conjugate of the quaternion the game syncs.
 */
glm::quat vehicleRotation(const GTAQuat& rotation);

/**
 * @brief      Register the natives that probe the map around a point: whether it lies inside the
 *             map, a free spot nearby and where a throw lands.
 */
void registerProbeNatives(IPawnScript& script);

/**
 * @brief      Register the natives that read the screen of a player from the camera the client sends.
 */
void registerScreenNatives(IPawnScript& script);

/**
 * @brief      Start building the route networks of the paths of the database, on threads of their own.
 */
void loadRoutes(PathGraph roads, PathGraph walks);

/**
 * @brief      Stop building the route networks and reading the navigation mesh, and forget them.
 */
void stopRoutes();

/**
 * @brief      Destroy every route a script found, and hide them from the players they were shown to.
 */
void forgetRoutes(AMX* amx);

/**
 * @brief      Forget the route shown to a player who left.
 */
void removeRoutePlayer(int playerid);

/**
 * @brief      Tell when the route networks are ready, and follow the players who are shown a route:
 *             move its line on ahead of them, and call `A3D_OnRouteArrived`, `A3D_OnRouteLeft` and
 *             `A3D_OnRouteAdvanced`.
 */
void updateRoutes();

/**
 * @brief      Register the natives that find routes on the paths of the game and show them to players.
 */
void registerRouteNatives(IPawnScript& script);

/**
 * @brief      Register the natives that ask the navigation mesh where a pedestrian can walk.
 */
void registerWalkNatives(IPawnScript& script);

/**
 * @brief      Register the natives that work out the moves of discs on a table.
 */
void registerDiscNatives(IPawnScript& script);

/**
 * @brief      Destroy every table of discs a script made.
 */
void forgetDiscs(AMX* amx);

/**
 * @brief      Destroy every table of discs.
 */
void stopDiscs();

float readFloat(const cell* params, int index);

/**
 * @brief      Whether a number a script passed can go into the simulation: it is neither infinite
 *             nor not a number. One such value in a body hides the bodies around it from queries.
 */
bool finite(float value);
bool finite(Vector3 value);
bool finite(const glm::quat& value);

/**
 * @brief      An argument a script may leave out because an older include did not have it, or
 *             `fallback` when the call did not pass it.
 */
cell optional(const cell* params, int index, cell fallback);

/**
 * @brief      A float argument a script may leave out, or `fallback` when the call did not pass it.
 */
float optionalFloat(const cell* params, int index, float fallback);
Vector3 readVector(const cell* params, int index);

/**
 * @brief      The cell an argument passed by reference or an array points to.
 *
 * @return     - the cell
 *             - `nullptr` the address is outside the script
 */
cell* addressOf(AMX* amx, cell address);

bool writeCell(AMX* amx, cell address, cell value);
bool writeFloat(AMX* amx, cell address, float value);
bool writeVector(AMX* amx, const cell* params, int index, Vector3 value);

}
