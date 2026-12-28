#pragma once

#include <Jolt/Jolt.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Collision/GroupFilter.h>
#include <Jolt/Physics/Constraints/TwoBodyConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <types.hpp>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "amxapi.hpp"
#include "columns.hpp"
#include "database.hpp"
#include "host.hpp"
#include "settings.hpp"
#include "routeline.hpp"
#include "routing.hpp"
#include "walkmesh.hpp"
#include "walkupdates.hpp"

#include "../include/3DAndreas.hpp"

namespace JPH {
class BodyCreationSettings;
}

namespace physics {

constexpr int InvalidPhys = -1;
constexpr int InvalidJoint = -1;
constexpr int InvalidObject = 0xFFFF;
constexpr float StandardGravity = 9.81f;

/**
 * @brief      The largest radius or side a query takes, in metres, far past the ends of the map, and
 *             the largest of a body, past which its contacts run out of numbers.
 */
constexpr float LargestSize = 1.0e5f;
constexpr float LargestBody = 1.0e4f;

/**
 * @brief      As far as a body stands from the middle of the map on each axis, in metres. Much farther,
 *             the numbers of its contacts run out.
 */
constexpr float FarthestPlace = 1.0e6f;

/**
 * @brief      The most friction, bounce, buoyancy or gravity a body takes. More changes nothing but the
 *             size of the numbers, until they run out.
 */
constexpr float LargestFactor = 1.0e6f;

/**
 * @brief      Lighter or heavier than this, in kilograms, the numbers of the simulation run out.
 */
constexpr float LightestMass = 0.001f;
constexpr float HeaviestMass = 1.0e9f;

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
 * Under this speed, in metres a second, a vehicle pushes evenly: nothing holds it back, and players keep
 * their copies of what it is at.
 */
constexpr float PushSpeed = 5.0f;

/**
 * @brief      By the velocity the server has nothing goes faster than this, in metres per second, so
 *             one said to counts as still.
 */
constexpr float FastestDriven = 300.0f;

/**
 * @brief      Room for every surface id of the game, and the surfaces the game gives to peds and to
 *             vehicles, which the bodies of players and vehicles take.
 */
constexpr int SurfaceCount = 256;
constexpr uint8_t SurfacePed = 62;
constexpr uint8_t SurfaceCar = 63;

/**
 * @brief      What a Jolt body stands for, kept in the high half of its user data.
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
 * @brief      The collision group of a map object holds this bit and the index of its placement, so
 *             a removal in one virtual world can be told apart from the rest.
 */
constexpr uint32_t MapGroup = 0x80000000u;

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
 * @brief      How fast something goes and turns, in metres and in radians a second.
 */
struct Pace {
	float speed = 0.0f;
	float turn = 0.0f;
};

/**
 * `bodyContexts` uses Jolt body slots, so world and interior values need no packing or lookup.
 * It is sized before simulation starts and only changed between physics steps.
 */
struct Context {
	int world = -1;
	int interior = -1;

	bool matches(const Context& other) const {
		return (world < 0 || other.world < 0 || world == other.world)
			&& (interior < 0 || other.interior < 0 || interior == other.interior);
	}
};

/**
 * @brief      A body created by a script: a moving object, a static object or a zone.
 *
 * `from`, `to`, `speed`, `sentAt` and `duration` describe the last move sent, and `turnedFrom` and
 * `heading` the rotation it turns through, so what the client shows can be worked out at any time.
 * `rotation` is `heading` in the angles the server was given. `real` and `spin` are how the body itself
 * was turned and turning when the move went out. `lastVelocity` is the velocity the last sync saw, at
 * `velocityAt`, which gives the acceleration of the body, and `braking` its horizontal part averaged
 * over the last syncs, which tells where a sliding body stops. `offset` is how far the client was from
 * the body when the last move went out, which the move takes away as it runs.
 * `reach` is how far the shape reaches from its centre, which turns an angle into a distance.
 * A static object or zone that `A3D_MoveObject` moves goes from `travelFrom` to `travelTo` and turns
 * from `travelTurnFrom` to `travelTurnTo`, `travelled` of `travelLength` metres at `travelSpeed`.
 * `hinge` is the joint a moving object turns about, and `ropes` how many it hangs from.
 */
struct Body {
	JPH::BodyID id;
	bool used = false;
	Kind kind = Kind::Object;
	int modelid = -1;
	int world = -1;
	int interior = -1;
	uint32_t collisions = CollideAll;
	int hinge = InvalidJoint;
	int ropes = 0;
	AMX* owner = nullptr;
	float mass = 0.0f;
	JPH::Vec3 acceleration = JPH::Vec3::sZero();
	float rollingFriction = 0.0f;
	float collisionSpeed = 1.0f;
	Sync sync = Sync::None;
	int objectid = -1;
	Vector3 from = Vector3(0.0f);
	Vector3 to = Vector3(0.0f);
	Vector3 rotation = Vector3(0.0f);
	JPH::Quat turnedFrom = JPH::Quat::sIdentity();
	JPH::Quat heading = JPH::Quat::sIdentity();
	JPH::Quat real = JPH::Quat::sIdentity();
	JPH::Vec3 spin = JPH::Vec3::sZero();
	JPH::Vec3 lastVelocity = JPH::Vec3::sZero();
	JPH::Vec3 braking = JPH::Vec3::sZero();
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
	JPH::RVec3 travelFrom = JPH::RVec3::sZero();
	JPH::RVec3 travelTo = JPH::RVec3::sZero();
	JPH::Quat travelTurnFrom = JPH::Quat::sIdentity();
	JPH::Quat travelTurnTo = JPH::Quat::sIdentity();
	float travelLength = 0.0f;
	float travelled = 0.0f;
	float travelSpeed = 0.0f;
};

struct Bullet;

/**
 * @brief      What a joint is: a hinge an object turns about, or a rope that pulls it and never pushes.
 */
enum class JointKind {
	Hinge,
	Rope
};

/**
 * @brief      What an object was like before the rules of the game for doors took over, to be so again off
 *             its hinges.
 */
struct Unhung {
	float mass = 0.0f;
	float bounce = 0.0f;
	float linearDamping = 0.0f;
	float angularDamping = 0.0f;
	float gravity = 1.0f;
	uint32_t collisions = 0;
};

/**
 * @brief      What holds a physics object, `phys`, to a place of the map, or to another physics object,
 *             a player, a vehicle or an actor, `holder` and `holderid`.
 *
 * `hold` is the place on the map or from the origin of the holder, and `offset` the one from the origin
 * of the object. A joint has no `constraint` while its holder has no body in its world, `holderBody`. It
 * breaks when it has to hold more than `strength` newtons, `0.0` for never. `load` is what it holds, and
 * `strain` the most that was in this update. `eased` is what its rules pushed in place of the
 * constraint, in newton seconds.
 *
 * A hinge turns about `axis` between `lowest` and `highest` radians from `closed`, how the object was
 * turned from its holder when it was hung. It comes back from there with `bounce` of its speed, `rebound`
 * from the next step on. With a `pull`, radians a second squared for each radian, it closes by itself at
 * `closing` radians a second. A `locked` hinge is `held` at `target`, or once it closed by itself.
 *
 * A `door` follows the rules of the game for doors, which its object did not when it was `unhung`. One that
 * `swings` does so on the screens of the players by itself too, so nothing is sent of it, unless it is
 * `driven` by what only the server knows.
 *
 * A rope is `length` metres long, and one of no length is a pivot. What is `moving` is on its way to
 * `target` at `speed`, in radians or metres, and a rope gets longer at `pace` now.
 */
struct Joint {
	bool used = false;
	JointKind kind = JointKind::Hinge;
	AMX* owner = nullptr;
	int phys = InvalidPhys;
	Hit holder = Hit::Map;
	int holderid = 0;
	JPH::BodyID holderBody;
	JPH::Ref<JPH::TwoBodyConstraint> constraint;
	JPH::Vec3 hold = JPH::Vec3::sZero();
	JPH::Vec3 offset = JPH::Vec3::sZero();
	float strength = 0.0f;
	float load = 0.0f;
	float strain = 0.0f;
	JPH::Vec3 axis = JPH::Vec3::sAxisZ();
	JPH::Quat closed = JPH::Quat::sIdentity();
	float lowest = -JPH::JPH_PI;
	float highest = JPH::JPH_PI;
	float bounce = 0.0f;
	float rebound = 0.0f;
	float pull = 0.0f;
	float closing = 0.0f;
	bool locked = false;
	bool held = false;
	bool door = false;
	bool swings = false;
	bool driven = false;
	bool moving = false;
	Unhung unhung;
	JPH::Vec3 eased = JPH::Vec3::sZero();
	float length = 0.0f;
	float pace = 0.0f;
	float target = 0.0f;
	float speed = 0.0f;
};

/**
 * @brief      A vehicle that what it hits slows down in the next step, and its velocity before.
 */
struct Loose {
	int vehicleid;
	JPH::Vec3 velocity;
};

/**
 * @brief      What a hit changed the velocity of a vehicle by, and the one its driver last sent before it, in
 *             metres a second. Until they send another their vehicle is taken to go on by both from `place`,
 *             where the hit left it. `drag` is what it lost since then and was not told them.
 */
struct Knock {
	Vector3 before = Vector3(0.0f);
	Vector3 change = Vector3(0.0f);
	Vector3 drag = Vector3(0.0f);
	JPH::RVec3 place = JPH::RVec3::sZero();
	double at = -1.0;
	double until = 0.0;
};

struct Collision {
	int phys;
	JPH::BodyID id;
	Hit hit;
	int hitid;
	Vector3 point;
	float speed;
};

struct Stop {
	int phys;
	JPH::BodyID id;
};

/**
 * @brief      A joint that gave way, gone by the time its script hears of it.
 */
struct Break {
	int joint;
	int phys;
	AMX* owner;
};

/**
 * @brief      A bullet that hit the object of a body, whose model the game throws on the screens of the
 *             players without a word to the server.
 */
struct Shot {
	int phys;
	JPH::BodyID id;
	double at;
};

/**
 * @brief      A moving object that entered or left a zone.
 */
struct Crossing {
	int zone;
	JPH::BodyID zoneId;
	int phys;
	JPH::BodyID physId;
	bool entered;
};

/**
 * @brief      A script that removed a map object with `A3D_RemoveBuilding`, in one virtual world or
 *             in every world, `-1`. The map object comes back when no script that removed it is left.
 *             The navigation mesh keeps the map object unless the removal is `walkable`.
 */
struct Removal {
	AMX* owner = nullptr;
	int world = -1;
	bool walkable = true;
};

/**
 * @brief      A loaded script.
 *
 * Publics are found by name at each call, because a library can rename and sort the table of
 * publics after the script loads.
 */
struct Script {
	AMX* amx = nullptr;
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
 *             goes. `colour` is RGBA, `position` is how far along the route the player is and
 *             `segment` the segment they are on, `turn` and `step` the next turn and the distance to
 *             it in steps last told to the script, `closest` the nearest the player has been to the
 *             route, and `strayed` and `arrived` keep each event from repeating.
 *
 * Each square in `shown` holds in `clientid` what `host::showSquare` gave for it.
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

struct State {
	Settings settings;
	std::mt19937 random;
	std::unordered_map<int, Model> models;
	std::unordered_set<int> customWithoutCollision;
	std::unordered_map<int, std::vector<Corner>> hulls;
	std::unordered_set<int> customWithoutDrawing;
	std::unordered_map<int, JPH::ShapeRefC> drawnShapes;
	std::unordered_map<int, ModelSettings> modelSettings;
	std::unordered_map<int, ModelSettings> modelValues;
	std::vector<Placement> placements;
	std::vector<JPH::BodyID> placementBodies;
	std::vector<uint8_t> placementRemoved;
	std::vector<uint8_t> placementHidden;
	std::unordered_map<uint32_t, std::vector<Removal>> removals;
	/**
	 * The map objects in chains by model, the first of each model and the one after each. They are made
	 * when a script removes or restores a building and dropped at the next step, as a script removes the
	 * buildings of a map one after another.
	 */
	std::vector<uint32_t> firstPlacements;
	std::vector<uint32_t> nextPlacements;
	std::vector<Water> waters;
	std::vector<Surface> surfaces;
	bool colAndreas = false;
	Columns columns;
	bool columnsStarted = false;
	bool columnsAnnounced = false;
	bool fullAnnounced = false;
	std::vector<std::vector<int>> waterCells;
	float waterMinX = 0.0f;
	float waterMinY = 0.0f;
	int waterColumns = 0;
	int waterRows = 0;
	std::unordered_map<int, JPH::ShapeRefC> staticShapes;
	std::unordered_map<int, JPH::ShapeRefC> dynamicShapes;
	JPH::ShapeRefC playerShape;
	std::unique_ptr<JPH::TempAllocatorImplWithMallocFallback> temp;
	std::unique_ptr<JPH::JobSystemThreadPool> jobs;
	std::unique_ptr<JPH::PhysicsSystem> system;
	JPH::Ref<JPH::GroupFilter> worlds;
	std::vector<uint64_t> userDataById;
	std::vector<Context> bodyContexts;
	std::vector<Body> bodies;
	std::vector<int> freeBodies;
	std::vector<int> accelerated;
	std::vector<int> rolling;
	std::vector<int> floating;
	std::vector<int> travelling;
	/**
	 * The joints that wait for their holder, wind or turn, the ones that may break, how many hinges hold
	 * something, the bodies they join, which do not collide, the bodies that hold something, once for each
	 * joint, and the doors an object hit.
	 */
	std::vector<Joint> joints;
	std::vector<int> freeJoints;
	std::vector<int> tendedJoints;
	std::vector<int> brittleJoints;
	int hinges = 0;
	std::unordered_multiset<uint64_t> hingedPairs;
	std::unordered_multiset<uint32_t> holders;
	std::vector<int> struckDoors;
	std::vector<int> objectBodies;
	int dynamics = 0;
	uint64_t unsorted = 0;
	uint64_t detours = 0;
	bool lookAround = false;
	double lookDue = 0.0;
	std::vector<uint8_t> playerNear;
	std::vector<uint8_t> vehicleNear;
	std::vector<uint8_t> actorNear;
	std::vector<int> orphans;
	std::vector<Shot> shots;
	bool restarted = false;
	std::vector<JPH::BodyID> playerBodies;
	std::vector<int> playerWorlds;
	std::vector<int> playerInteriors;
	std::vector<Vector3> playerSeen;
	std::vector<double> playerSeenAt;
	std::vector<Vector3> playerPace;
	std::vector<double> playerPaceEnds;
	std::unordered_map<int, JPH::ShapeRefC> vehicleShapes;
	std::vector<JPH::BodyID> vehicleBodies;
	std::vector<int> vehicleModels;
	std::vector<int> vehicleWorlds;
	std::vector<int> vehicleInteriors;
	std::vector<Vector3> vehiclePositions;
	std::vector<glm::quat> vehicleRotations;
	std::vector<double> vehicleSeenAt;
	std::vector<Pace> vehiclePace;
	std::vector<uint8_t> vehicleMoving;
	std::vector<Knock> vehicleKnocks;
	std::vector<Loose> looseVehicles;
	std::vector<int> bodilessVehicles;
	/**
	 * The speed of the fastest vehicle of the last step, how far the body farthest behind its vehicle
	 * was, and when the step read the vehicles. A body runs ahead of the place the server has for its
	 * vehicle by up to `SyncLead` of its velocity, and the vehicle goes on after the step, so a body is
	 * no farther from it than that speed covers in `SyncLead` and the time since, and what it is behind.
	 */
	float vehicleSpeed = 0.0f;
	float vehicleBehind = 0.0f;
	std::chrono::steady_clock::time_point vehiclesReadAt;
	std::vector<JPH::BodyID> actorBodies;
	std::vector<int> actorWorlds;
	std::vector<Vector3> actorPositions;
	std::vector<double> actorSeenAt;
	std::vector<Pace> actorPace;
	std::vector<uint8_t> actorMoving;
	std::vector<int> bodilessActors;
	std::unordered_map<AMX*, Script> scripts;
	RouteNetwork roadNetwork;
	RouteNetwork walkNetwork;
	WalkMesh walkMesh;
	WalkUpdates walkUpdates;
	std::vector<Route> routes;
	std::vector<int> freeRoutes;
	std::vector<RouteDisplay> routeDisplays;
	std::chrono::steady_clock::time_point routesStarted;
	double routesUpdatedAt = 0.0;
	bool routesAnnounced = true;
	std::mutex eventLock;
	std::vector<Collision> collisions;
	std::vector<Stop> stops;
	std::vector<Stop> arrivals;
	std::vector<Break> breaks;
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
 * @brief      Start Jolt and create the physics system.
 *
 * @param      maxBodies  Room for map bodies, script bodies and players together.
 */
void startWorld(int maxBodies);
void stopWorld();

/**
 * @brief      Hand the contact and activation listeners to the physics system.
 */
void listen();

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
 * @brief      How fast the air of the game slows a model down, as a linear damping.
 */
float airDamping(const Dynamics& dynamics);

/**
 * @brief      What `A3D_CreateObject` gives a model: the values of `models.json`, and for the ones it
 *             leaves out those of the game or an estimate from the model itself. The mass is the one
 *             of the game where that is sensible, or else the volume of the shape it moves with times
 *             the density of what most of its collision is made of, and friction and bounce are those
 *             of that material. Worked out once for each model.
 *
 * @param      shape  The shape the model moves with, from `dynamicShape`.
 */
const ModelSettings& modelValues(int modelid, const JPH::Shape& shape);

/**
 * @brief      The surface of the game a part of a shape is made of, `0` for the default surface.
 */
uint8_t surfaceOf(const JPH::PhysicsMaterial* material);

/**
 * @brief      The Jolt material of a surface of the game.
 */
const JPH::PhysicsMaterial* surfaceMaterial(uint8_t surface);

/**
 * @brief      The shapes bodies are made of, a centimetre thick at least, as the contacts of thinner
 *             ones run out of numbers.
 */
JPH::Ref<JPH::Shape> sphereShape(float radius, uint8_t surface = 0);
JPH::Ref<JPH::Shape> boxShape(JPH::Vec3Arg half, uint8_t surface = 0);
JPH::Ref<JPH::Shape> cylinderShape(float half, float radius, uint8_t surface = 0);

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
 * @brief      Start filling the ground columns with the map, once the server runs.
 */
void indexMap();

/**
 * @brief      Whether a map object was removed in a virtual world by `A3D_RemoveBuilding`. A body of
 *             every world, `-1`, only misses the map objects removed for every world, which leave
 *             the physics system.
 */
bool mapHidden(uint32_t placement, int world);

bool mapMatches(uint32_t placement, const Context& context);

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
 * @brief      The corners of the convex hull of a model as the game draws it: from the database, or
 *             for a custom model of the server from its model file, read the first time it is asked
 *             for.
 *
 * @return     - the corners
 *             - `nullptr` neither has it
 */
const std::vector<Corner>* findHull(int modelid);

/**
 * @brief      The shape of a model as the game draws it, its convex hull, made the first time it is
 *             asked for. A model that holds no volume, such as a flat sign, is a thin box.
 *
 * @return     - the shape
 *             - `nullptr` `findHull` has no hull of the model
 */
const JPH::Shape* findDrawnShape(int modelid);

/**
 * @brief      The shape a model collides with when it stands still.
 *
 * @return     - the shape
 *             - `nullptr` the model has no collision
 */
JPH::ShapeRefC staticShape(int modelid);

/**
 * @brief      The shape a model collides with when it moves: the sphere, box or cylinder
 *             `models.json` gives it, or a convex hull of its collision.
 *
 * @return     - the shape
 *             - `nullptr` the model has no collision and no shape in `models.json`
 */
JPH::ShapeRefC dynamicShape(int modelid);

/**
 * @brief      The collision group of a body: its context slot, what it is, and what it collides with.
 *
 * @param      id          Body whose world and interior are stored in `bodyContexts`.
 * @param      kind        What the body stands for.
 * @param      collisions  What it collides with, from `CollideMap` to `CollidePlayers`.
 */
JPH::CollisionGroup bodyGroup(const JPH::BodyID& id, Kind kind, uint32_t collisions);

JPH::BodyID addBody(const JPH::BodyCreationSettings& settings, int world, int interior, JPH::EActivation activation);

/**
 * @brief      What every search goes through. Each body added since the last step makes it longer, so once
 *             searches have lost as much time as putting the bodies in order takes, that is done.
 */
const JPH::NarrowPhaseQuery& worldQuery();

/**
 * @brief      Turn the rotation of a SA-MP object into a Jolt quaternion.
 */
JPH::Quat toJolt(Vector3 euler);

/**
 * @brief      Bring an angle in degrees into [0, 360).
 */
float wrapDegrees(float angle);

/**
 * @brief      Turn a Jolt quaternion into the rotation of a SA-MP object.
 */
Vector3 toEuler(JPH::QuatArg rotation);

uint64_t userData(Kind kind, int index);
Kind kindOf(uint64_t data);
int indexOf(uint64_t data);

/**
 * @brief      Keep the user data of a body by its id, so listeners can read it after the body is gone.
 */
void rememberBody(const JPH::BodyID& id, uint64_t data);

/**
 * @brief      The user data of a body by its id, or `0` when the id is unknown.
 */
uint64_t recalledData(const JPH::BodyID& id);

JPH::ObjectLayer staticLayer();

/**
 * @brief      A filter that lets queries pass over the map.
 */
const JPH::BroadPhaseLayerFilter& withoutMap();
JPH::ObjectLayer movingLayer();
JPH::ObjectLayer playerLayer();

/**
 * Filters that let a broadphase query see only what may move, physics objects, players, vehicles and
 * actors, and of that all but the physics objects.
 */
const JPH::BroadPhaseLayerFilter& onlyMoving();
const JPH::ObjectLayerFilter& onlyPlayerLayer();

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
int createBody(AMX* owner, const JPH::Shape* shape, int modelid, Vector3 position, JPH::QuatArg rotation, float mass, int world, int interior, Kind kind, const ModelSettings* model = nullptr);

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

/**
 * @brief      Wake the physics objects a body touches, before it leaves them or once it comes to them.
 */
void wakeAround(const JPH::BodyID& id);

/**
 * @brief      Free the chains of map objects the calls since the last step made.
 */
void dropPlacementChains();

/**
 * @brief      Push a body by a constant acceleration on every step, or stop pushing it.
 */
void setAcceleration(int index, JPH::Vec3Arg acceleration);

/**
 * @brief      Move a static object or zone in a straight line at a speed, turning it on the way so it
 *             reaches `rotation` as it arrives, and carry what rests on it.
 *
 * @return     the milliseconds the move takes, `0` when it takes none and the body is there already
 */
cell travel(int index, JPH::RVec3Arg target, float speed, JPH::QuatArg rotation);

/**
 * @brief      How long something takes to cover a way at a speed, for a script.
 */
cell milliseconds(float way, float speed);

/**
 * @brief      End the move of a body where it is, as a static object again.
 *
 * @return     - `true` the body was moving
 *             - `false` it was not
 */
bool stopTravel(int index);

/**
 * @brief      Remove every body and joint a script created.
 */
void forgetScript(AMX* amx);

/**
 * @brief      The joint of an index, or `nullptr` when the index holds none.
 */
Joint* findJoint(int index);

/**
 * @brief      The hinge a body turns about, or `nullptr`.
 */
Joint* hingeUnder(const JPH::BodyID& id);

/**
 * @brief      Let go of what a joint holds.
 */
bool destroyJoint(int index);

/**
 * @brief      Destroy the joints of a physics object, or those of a player, a vehicle or an actor that is
 *             gone.
 */
void destroyJointsOf(Hit holder, int holderid);

/**
 * @brief      Whether something hangs on a body.
 */
bool holds(const JPH::BodyID& id);

/**
 * @brief      Whether a hinge joins two bodies, by their indices, which lets them through each other.
 */
bool hinged(uint32_t first, uint32_t second);

/**
 * @brief      Take the joints off a body that is about to go or changed worlds. Each goes back once its
 *             holder has a body in its world again, near enough.
 */
void loosenJoints(const JPH::BodyID& id);

/**
 * @brief      Take what hangs on a body along when it is put elsewhere at once.
 *
 * @param      before  Where the body was.
 */
void carryHeld(const JPH::BodyID& holder, JPH::RMat44Arg before);

/**
 * @brief      Hang a physics object a script put elsewhere where it is now, closed.
 */
void rehang(const Body& body);

/**
 * @brief      Turn a physics object on a hinge about it, by how it is to turn, in radians a second, or by
 *             how fast its middle is to go, in metres a second. The hinge takes the part it allows.
 *
 * @return     - `true` it turns
 *             - `false` it hangs on no hinge
 */
bool turnOnHinge(const Body& body, JPH::Vec3Arg spin);
bool moveOnHinge(const Body& body, JPH::Vec3Arg velocity);

/**
 * @brief      See to the joints that wait for their holder, wind or turn, before a step.
 */
void updateJoints();

/**
 * @brief      Let go of the joints that had to hold more than they can, after a step.
 */
void breakJoints();

/**
 * @brief      Hand the joints that turn, wind or may break to the physics system.
 */
void listenJoints();

/**
 * @brief      Whether the players see a door turn without a word from the server, as their game swings it.
 */
bool swingsByItself(const Body& body);

/**
 * @brief      Send the moves of a door the game swings from now until it rests closed, as something only
 *             the server knows turns it.
 */
void driveDoor(Body& body);

/**
 * @brief      Swing a door of the game as a bullet does on the screens of the players.
 */
void shootDoor(const Body& body, const Bullet& bullet);

/**
 * @brief      A door that came to rest closed is again the game's to swing.
 */
void settleDoor(const Body& body);

/**
 * @brief      Whether a push takes an object on a hinge past where it stops or is locked.
 *
 * @param      point  Where it is pushed.
 * @param      way    Where to.
 */
bool againstStop(const Body& body, JPH::RVec3Arg point, JPH::Vec3Arg way);

/**
 * @brief      Put the place and the rotation of a physics object back on its hinge, if it hangs on one. What
 *             bumps into it pulls it off by centimetres and tilts it for a step.
 */
void placeOnHinge(const Body& body, Vector3& position, JPH::Quat& rotation);

/**
 * @brief      Where a hinge that nothing touches takes its object.
 *
 * @param      sag      Metres the object may be off a straight line, as players see it move.
 * @param      seconds  How far ahead to look, less when the hinge stops, comes back or bends before.
 * @param      motion   How far its origin gets.
 * @param      spin     How it turns to get there, in radians a second.
 *
 * @return     - `true` it was foreseen
 *             - `false` it hangs on no hinge, or on something that moves
 */
bool foreseeHinge(const Body& body, float sag, float& seconds, JPH::Vec3& motion, JPH::Vec3& spin);

/**
 * @brief      Take what a body does now for what the players see, when no move of the server told them, so
 *             the next one goes on from there.
 */
void resumeSync(Body& body);

/**
 * @brief      How much of a way a shape goes before it meets something head on, `1.0` when nothing is
 *             there. What it only grazes or already leaves does not count.
 *
 * @param      met  Where what it meets goes, or `nullptr`.
 */
float freeWay(const JPH::Shape* shape, JPH::RMat44Arg from, JPH::Vec3Arg way, const JPH::BodyFilter& filter, const JPH::BroadPhaseLayerFilter& layers = {}, JPH::BodyID* met = nullptr);

/**
 * @brief      Whether what goes `way` meets only the edge of a face it is on its way over, as where one piece of
 *             the map ends and the next begins. The hit is from its centre of mass.
 */
bool passesOver(const JPH::Shape& shape, const JPH::CollideShapeResult& hit, JPH::Vec3Arg way);

void removePlayer(int playerid);

/**
 * @brief      Give every vehicle a body the size of its model, and move the bodies with the vehicles,
 *             so physics objects and queries meet them. Only what nothing holds back is kinematic: one
 *             with a driver has its weight for the step, so it loses the speed it gives what it hits.
 *
 * @param      elapsed  Seconds the next step lasts.
 */
void updateVehicles(float elapsed);

/**
 * @brief      After a step, tell the drivers who hit something what it left of their speed.
 */
void settleKnocks();

/**
 * @brief      Whether a physics object, the only body that meets players,
 *             vehicles and actors, is near a place, when the bodies are looked
 *             round, `lookAround`, or as it was the last time. The body of a
 *             player, vehicle or actor with none near is only placed where the
 *             server has it, for queries, and asleep, and a step with nothing
 *             awake simulates nothing.
 *
 * @param      lively  Where the answer of the last time is kept.
 */
bool livelyNear(Vector3 position, int world, int interior, uint8_t& lively);

void removeVehicle(int vehicleid);

/**
 * A vehicle the server made, which gets its body at the next step.
 */
void addVehicle(int vehicleid);

/**
 * The vehicles that may stand within `radius` of a point, for a search to check against the place
 * the server has for each: those whose body the broadphase finds near it, and those without a body,
 * made since the last step or of a model with no shape. Every vehicle when vehicles have no bodies.
 */
void vehiclesAround(Vector3 centre, float radius, std::vector<int>& vehicles);

/**
 * @brief      Give every actor an upright capsule like the one of a player, and move the capsules with
 *             the actors, so physics objects and queries meet them.
 *
 * @param      elapsed  Seconds the next step lasts.
 */
void updateActors(float elapsed);

void removeActor(int actorid);

/**
 * An actor the server made, which gets its body at the next step.
 */
void addActor(int actorid);

/**
 * The actors that may stand within `radius` of a point, for a search to check against the place the
 * server has for each: those whose place at the last step lies within it, and those made since, which
 * have no place yet, so none comes twice. Every actor before the world starts.
 */
void actorsAround(Vector3 centre, float radius, std::vector<int>& actors);

/**
 * @brief      The upright capsule of a ped, shared by players and actors.
 */
JPH::ShapeRefC pedShape();

/**
 * @brief      A velocity in the units of the game in metres per second, none for one that is not a
 *             number or that nothing in the game reaches, such as a cheat may send.
 */
inline Vector3 metresPerSecond(Vector3 velocity) {
	Vector3 metres = velocity * GameVelocity;
	return glm::dot(metres, metres) <= FastestDriven * FastestDriven ? metres : Vector3(0.0f);
}

/**
 * @brief      Where a player or a vehicle is now, from the last position its client sent, carried on
 *             by the velocity sent with it. Positions arrive every 30 ms or so while the simulation
 *             steps every 17, so a body moved straight to them would jump and stand still in turn and
 *             shove what it touches in pulses. The lead is held to `SyncLead` when packets stop.
 *
 * @param      position  The last position sent.
 * @param      velocity  The velocity sent with it, in metres per second.
 * @param      since     Seconds since that position arrived.
 */
JPH::RVec3 carriedPosition(Vector3 position, Vector3 velocity, double since);

/**
 * @brief      The speed something goes at by its last two places, `0.0` when they are so far apart that
 *             a script put it there.
 */
float paceBetween(Vector3 from, Vector3 to, double time);

/**
 * @brief      The speed something turns at by its last two rotations, with the same rule.
 */
float turnBetween(JPH::QuatArg from, JPH::QuatArg to, double time);

/**
 * @brief      The smallest angle that turns one rotation into another, in radians.
 */
float angleBetween(JPH::QuatArg first, JPH::QuatArg second);

/**
 * @brief      How something that spins turns in `seconds`.
 */
JPH::Quat turnBy(JPH::Vec3Arg spin, float seconds);

/**
 * @brief      Put the body of a vehicle or an actor somewhere at once, still and asleep.
 *
 * @param      wakes  Whether to wake the physics objects it leaves and those it comes to.
 */
void placeBody(const JPH::BodyID& id, JPH::RVec3Arg position, JPH::QuatArg rotation, bool wakes);

/**
 * @brief      Move the body of a vehicle or an actor on to where the server has it for the next step,
 *             at little more than the speed it goes at, so it pushes as the vehicle would. One farther
 *             behind than that covers in `SyncLead` is placed there at once, so neither a driver who
 *             lags nor a script that puts a vehicle elsewhere throws what lies on the way.
 *
 * @param      pace     How fast it goes and turns.
 * @param      elapsed  Seconds the next step lasts.
 * @param      still    Whether it goes no further, so its body rests once there.
 * @param      moving   Where whether its body still moves is kept.
 *
 * @return     how far behind its body was
 */
float followBody(const JPH::BodyID& id, JPH::RVec3Arg target, JPH::QuatArg rotation, Pace pace, float elapsed, bool still, uint8_t& moving);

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
 * move also goes out when the body turns, or will by the end of the last move, some angle away from
 * where its spin was taking it, more than the sync error over the reach of the shape, the angle that
 * moves its far end by that distance. The game turns an object along the shortest way to where a move
 * ends, so what spins gets moves of less than half a turn, one after the other, and a bounce or a stop
 * sends one at once. A body standing still gets its move within a tenth of a second, and a nudge of a
 * few millimetres when it only turns, since a move that covers no distance takes no time on the client.
 */
void syncBodies();

/**
 * @brief      Bring the object of a body that fell asleep to where the body rests, with one short move
 *             instead of a jump.
 */
void syncRest(Body& body);

/**
 * @brief      Put the object of a body where the body is at once, after a teleport or when a streamer
 *             object takes over.
 */
void syncTeleport(Body& body);

/**
 * @brief      Remember a bullet that hit a global object, or an object of `modelid` that one player has
 *             at `position`, when the game throws that model by itself, and swing a door it swings.
 */
void shootObject(int objectid, const Bullet& bullet);
void shootObject(int modelid, Vector3 position, const Bullet& bullet);

/**
 * @brief      Bring the objects shot a moment ago back to their bodies, unless a move that ended after
 *             the shot did it already.
 *
 * Only the end of a move takes from an object the speed the bullet gave it, so it is put a few
 * millimetres off and moved the rest.
 */
void returnShot();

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
void registerNatives(AMX* amx);

/**
 * @brief      Register the natives that look into the world: rays, sweeps, overlaps, and players and
 *             vehicles inside a shape.
 */
void registerQueryNatives(AMX* amx);

/**
 * @brief      Register the natives that read the data of the database: water, models and surfaces,
 *             and the natives that remove map objects.
 */
void registerMapNatives(AMX* amx);

/**
 * @brief      Register the natives that turn rotations and directions: Euler angles and quaternions,
 *             the rotation that stands an object on a surface, and reflections.
 */
void registerGeometryNatives(AMX* amx);

/**
 * @brief      What a query hit: the point, the side of the surface facing the query, what the body
 *             stands for, its id in Pawn and the surface of the part hit.
 */
struct QueryHit {
	JPH::RVec3 point;
	JPH::Vec3 normal = JPH::Vec3::sAxisZ();
	Hit type = Hit::Map;
	int id = 0;
	int material = 0;
};

/**
 * @brief      Filter bodies by kind, world and interior, with a negative value matching every
 *             value of that dimension. Zones, removed map objects and excluded bodies never match.
 */
class QueryFilter final : public JPH::BodyFilter {
public:
	QueryFilter(int world, uint32_t flags, int interior = -1, JPH::BodyID first = JPH::BodyID(), JPH::BodyID second = JPH::BodyID());
	bool ShouldCollideLocked(const JPH::Body& body) const override;

private:
	Context context_;
	uint32_t flags_;
	JPH::BodyID first_;
	JPH::BodyID second_;
};

JPH::RVec3 toJoltPoint(Vector3 point);
Vector3 toPoint(JPH::RVec3Arg point);

/**
 * @brief      The first thing a segment hits, the water too when `flags` has `CollideWater`.
 *
 * Triangles are hit from both sides, as the collision of the game is one sided. A segment that
 * starts inside a box, a sphere or a ped passes out of it unseen. It passes the surfaces with any
 * of the `through` flags of `A3D_MATERIAL`, as `MaterialSeeThrough` for glass and fences.
 */
bool castRay(Vector3 from, Vector3 to, int world, uint32_t flags, bool normal, QueryHit& hit, int interior = -1, uint32_t through = 0, JPH::BodyID first = JPH::BodyID(), JPH::BodyID second = JPH::BodyID());

/**
 * @brief      The height of the first thing straight under a point, within `depth`, as a downward
 *             `castRay` finds it. The map is read from the columns once they are filled.
 */
bool findGround(Vector3 from, float depth, int world, uint32_t flags, int interior, float& z);

/**
 * @brief      Whether anything of the kinds asked for lies between two points.
 */
bool blocked(Vector3 from, Vector3 to, int world, uint32_t flags, int interior = -1, uint32_t through = 0);

/**
 * @brief      The first `size` things a segment hits, nearest first, the water too when `flags` has
 *             `CollideWater`.
 */
std::vector<QueryHit> castRayAll(Vector3 from, Vector3 to, int world, uint32_t flags, int interior, bool normal, int size);

/**
 * @brief      Where a body is and how it moves, as `getBody` of the C++ interface.
 */
bool bodyState(int index, A3D::BodyState& body);

/**
 * @brief      The surfaces that reach into a box, as `findSurfaces` of the C++ interface.
 */
int surfacesWithin(Vector3 low, Vector3 high, int world, uint32_t flags, int interior, A3D::Surface* surfaces, int size);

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
 * @brief      Whether a shape placed at a transform touches anything of the kinds asked for. The
 *             transform places the origin of the shape, as the position of a body does, not its
 *             centre of mass.
 */
bool touching(const JPH::Shape* shape, JPH::RMat44Arg transform, int world, uint32_t flags, int interior = -1);

/**
 * @brief      Write ids nearest first into a Pawn array, as many as fit.
 *
 * @return     the number of ids written
 */
cell writeNearest(AMX* amx, std::vector<std::pair<float, int>>& found, cell address, cell size);

/**
 * @brief      Whether a player is in the world: spawned, alive and not spectating.
 */
bool present(const host::PlayerView& player);

/**
 * @brief      The capsule of a player and the box of the vehicle they are in, which a ray from their
 *             camera leaves out.
 */
void ownBodies(const host::PlayerView& player, JPH::BodyID& own, JPH::BodyID& ride);

/**
 * @brief      The rotation of a vehicle for Jolt, the conjugate of the quaternion the game syncs.
 */
JPH::Quat vehicleRotation(const glm::quat& rotation);

/**
 * @brief      Register the natives that probe the map around a point: whether it lies inside the
 *             map, a free spot nearby and where a throw lands.
 */
void registerProbeNatives(AMX* amx);

/**
 * @brief      Register the natives that read the screen of a player from the camera the client sends.
 */
void registerScreenNatives(AMX* amx);

/**
 * @brief      Start building the route networks of the paths of the database, on threads of their own.
 */
void loadRoutes(PathGraph roads, PathGraph walks);

/**
 * @brief      Keep the paths of pedestrians of the database, as nodes the peds of the game wander
 *             between, with a grid to find the nearest.
 */
void loadWalkNodes(const PathGraph& walks);

/**
 * @brief      Forget the paths of pedestrians.
 */
void stopWalkNodes();

/**
 * @brief      The nearest node of the paths of pedestrians, as `findWalkNode` of the C++ interface.
 */
int nearestWalkNode(Vector3 point, float reach);

/**
 * @brief      A node of the paths of pedestrians, as `getWalkNode` of the C++ interface.
 */
int walkNodeOf(int node, Vector3& position, float& width, A3D::WalkLink* links, int size);

/**
 * @brief      Register the natives that read the paths of pedestrians node by node.
 */
void registerWalkNodeNatives(AMX* amx);

/**
 * @brief      The line a vehicle drives on the lanes of the roads, as `findRoadPath` of the C++
 *             interface gives it.
 */
int roadPath(Vector3 from, Vector3 to, int type, float heading, int lane, A3D::RoadPoint* points, int size);

/**
 * @brief      How a land vehicle stands and drives, or `nullptr` for another model.
 */
const A3D::VehicleTraits* vehicleTraits(int modelid);

/**
 * @brief      The shape of a vehicle model: the convex hull of its collision in the game, or the box of
 *             its size in open.mp, which is larger and as tall from end to end, for a model with no
 *             collision. Made once a model and kept.
 */
JPH::ShapeRefC vehicleShape(int model);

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
void registerRouteNatives(AMX* amx);

/**
 * @brief      Register the natives that ask the navigation mesh where a pedestrian can walk.
 */
void registerWalkNatives(AMX* amx);

/**
 * @brief      Register the natives that work out the moves of discs on a table.
 */
void registerDiscNatives(AMX* amx);

/**
 * @brief      Register the natives of hinges and ropes.
 */
void registerJointNatives(AMX* amx);

/**
 * @brief      Destroy every table of discs a script made.
 */
void forgetDiscs(AMX* amx);

/**
 * @brief      Destroy every table of discs.
 */
void stopDiscs();

/**
 * @brief      Strike a disc on a copy of a disc table: see `tryDiscTable` of the C++ interface.
 */
bool tryDiscs(int id, int disc, float speedX, float speedY, float limit, int count, A3D::DiscPlace* places, int* fallen, float* clearance, A3D::DiscTrial& trial);

/**
 * @brief      The pockets of a disc table, at most `size`.
 */
int discPockets(int id, A3D::DiscCircle* pockets, int size);

/**
 * @brief      Where a disc of a disc table stands and its radius.
 */
bool discCircle(int id, int disc, A3D::DiscCircle& circle);

float readFloat(const cell* params, int index);

/**
 * @brief      Whether a number a script passed can go into the simulation: it is neither infinite
 *             nor not a number. One such value in a body hides the bodies around it from queries.
 */
bool finite(float value);
bool finite(Vector3 value);

/**
 * @brief      Whether a body can stand at a place.
 */
bool placeable(Vector3 place);

/**
 * @brief      Whether a number, or each of three, is a size a shape can have.
 */
bool positive(float value, float most = LargestSize);
bool positive(Vector3 value, float most = LargestSize);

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
