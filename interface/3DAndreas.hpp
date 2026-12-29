#pragma once

#include <sdk.hpp>

/**
 * @brief      The side of 3DAndreas that other open.mp components call in C++.
 *
 * A component asks for it in `onInit` with
 * `components->queryComponent<A3D::IComponent3DAndreas>()`, which gives
 * `nullptr` when 3DAndreas is not loaded. Every call reads the physics world
 * the server steps on its main thread, so it is made from that thread: in a
 * tick, an event or a native, never from a worker thread.
 * Its functions only grow at the end, so a component built against an older
 * copy of this header keeps working. Those added later name the version they
 * came in, and a component that calls them checks `componentVersion()` first,
 * since an older 3DAndreas does not have them. Its queries include every
 * interior unless they take one.
 */
namespace A3D {

/**
 * @brief      What a query may touch, with the values of `A3D_COLLIDE` in the
 *             include.
 */
enum Collide : uint32_t {
	CollideMap = 1,
	CollideObjects = 2,
	CollideStatic = 4,
	CollidePlayers = 8,
	CollideVehicles = 16,
	CollideWater = 32,
	CollideActors = 64,
	CollideAll = 95
};

/**
 * @brief      What a ray touched, the values of `A3D_HIT` in the include.
 */
enum Hit : int {
	HitMap,
	HitObject,
	HitStatic,
	HitPlayer,
	HitVehicle,
	HitWater,
	HitActor
};

/**
 * @brief      The flags of a surface of the game, the values of
 *             `A3D_MATERIAL` in the include.
 */
enum Material : uint32_t {
	MaterialSoftLanding = 1u << 0,
	MaterialSeeThrough = 1u << 1,
	MaterialShootThrough = 1u << 2,
	MaterialSand = 1u << 3,
	MaterialWater = 1u << 4,
	MaterialShallowWater = 1u << 5,
	MaterialBeach = 1u << 6,
	MaterialSteep = 1u << 7,
	MaterialGlass = 1u << 8,
	MaterialStairs = 1u << 9,
	MaterialSkateable = 1u << 10,
	MaterialPavement = 1u << 11,
	MaterialRough = 1u << 12,
	MaterialFlammable = 1u << 13,
	MaterialSparks = 1u << 14,
	MaterialNoSprint = 1u << 15,
	MaterialFootsteps = 1u << 16,
	MaterialFootDust = 1u << 17,
	MaterialCarDirt = 1u << 18,
	MaterialCarClean = 1u << 19,
	MaterialWheelGrass = 1u << 20,
	MaterialWheelGravel = 1u << 21,
	MaterialWheelMud = 1u << 22,
	MaterialWheelDust = 1u << 23,
	MaterialWheelSand = 1u << 24,
	MaterialWheelSpray = 1u << 25,
	MaterialPlants = 1u << 26,
	MaterialProps = 1u << 27,
	MaterialClimbable = 1u << 28
};

/**
 * @brief      What a ray touched: the point, the side of the surface facing
 *             the ray, what it is as `A3D_HIT` in the include, its id in Pawn,
 *             and the surface of the game.
 */
struct RayHit {
	Vector3 point;
	Vector3 normal;
	int type = 0;
	int id = 0;
	int material = 0;
};

/**
 * @brief      Where a disc of a disc table stands and whether it is on the
 *             table. Since 0.9.1.
 */
struct DiscPlace {
	float x = 0.0f;
	float y = 0.0f;
	bool live = false;
};

/**
 * @brief      A circle on a disc table: a disc or a pocket. Since 0.9.1.
 */
struct DiscCircle {
	float x = 0.0f;
	float y = 0.0f;
	float radius = 0.0f;
};

/**
 * @brief      What a strike tried on a copy of a disc table did. Since 0.9.1.
 */
struct DiscTrial {
	/** The disc the struck one touched first, or `-1`. */
	int firstTouch = -1;
	/** The first disc other than the struck one to fall, or `-1`. */
	int firstFallen = -1;
	/** Walls touched by any disc after the first touch. */
	int wallsAfterTouch = 0;
	/** Whether a disc other than the struck one touched a wall after the first touch. */
	bool otherTouchedWall = false;
	/** Seconds until every disc stopped. */
	float time = 0.0f;
	/** How close the edge of the struck disc came to the edge of a pocket. */
	float nearestPocket = 0.0f;
};

/**
 * @brief      How a route weighs the paths, the values of `A3D_ROUTE` in the
 *             include that vehicles take on land. Since 0.9.1.
 */
enum Road : int {
	RoadFastest,
	RoadShortest,
	RoadAnyWay,
	RoadTraffic
};

/**
 * @brief      A point of the line a vehicle drives, and the speed the road
 *             after it is made for, in metres a second. Since 0.9.1.
 */
struct RoadPoint {
	Vector3 position;
	float speed = 0.0f;
};

/**
 * @brief      How a land vehicle stands and drives, from the handling of the
 *             game. Since 0.9.1.
 */
struct VehicleTraits {
	/** How far its position is over level ground when it stands still. */
	float height = 0.0f;
	/** The speed its gears end at, in metres a second. */
	float topSpeed = 0.0f;
	/** `fEngineAcceleration` of handling.cfg. */
	float acceleration = 0.0f;
	/** `fBrakeDeceleration` of handling.cfg. */
	float braking = 0.0f;
	/** How far its front wheels turn, in degrees. */
	float steeringLock = 0.0f;
};

/**
 * @brief      What a link of the paths of pedestrians crosses, the values of
 *             `A3D_CROSSING` in the include. Since 0.9.1.
 */
enum Crossing : int {
	CrossingNone,
	CrossingRoad,
	CrossingLights
};

/**
 * @brief      A link of a node of the paths of pedestrians: the node it goes
 *             to and what it crosses on the way. Since 0.9.1.
 */
struct WalkLink {
	int node = -1;
	Crossing crossing = CrossingNone;
};

/**
 * @brief      Where a body is and how it moves, as of the last step of the
 *             physics. Since 0.9.4.
 */
struct BodyState {
	Vector3 position;
	GTAQuat rotation;
	/** Of its position, in metres a second. */
	Vector3 velocity;
	/** In degrees a second around each axis of the world. */
	Vector3 spin;
	/**
	 * The object of the server it moves, or `INVALID_OBJECT_ID`. Another may
	 * carry that one, whose own place is then where it last rested.
	 */
	int objectid = INVALID_OBJECT_ID;
};

/**
 * @brief      A part of the collision of something: all that is within `radius`
 *             of a triangle, and what `RayHit` tells of it. It is `0.0` for a
 *             flat one, whose corners turn counterclockwise seen from the side
 *             the game hits. The corners of a ball are all its middle, and
 *             those of a ped lie on a line. Since 0.9.4.
 */
struct Surface {
	Vector3 corners[3];
	float radius = 0.0f;
	int type = 0;
	int id = 0;
	int material = 0;
	/** The same for all the surfaces of one thing, as two of the map may share an `id`. */
	int owner = 0;
	/** Whether what lies behind it is inside of something, such as a box. */
	bool solid = false;
};

struct IComponent3DAndreas : public IComponent {
	PROVIDE_UID(0x7a3c91e45d2b8f16);

	/**
	 * @brief      Whether nothing of the kinds in `flags` lies between two
	 *             points in a virtual world, `-1` for every world.
	 */
	virtual bool isLineOfSight(Vector3 from, Vector3 to, int world, uint32_t flags) = 0;

	/**
	 * @brief      The first thing of the kinds in `flags` a segment touches.
	 *
	 * @return     `true` it touched something, written to `hit`
	 */
	virtual bool castRay(Vector3 from, Vector3 to, int world, uint32_t flags, RayHit& hit) = 0;

	/**
	 * @brief      The height of the first surface under a point, at most
	 *             `depth` below it.
	 *
	 * @return     `true` a surface was found, its height written to `z`
	 */
	virtual bool findGround(Vector3 point, float depth, int world, uint32_t flags, float& z) = 0;

	/**
	 * @brief      The shortest walk on the navigation mesh between two points
	 *             on the ground, as the corners where it turns, the first one
	 *             where it starts. It does not wait for the mesh to be read:
	 *             until then there is no walk. The mesh is the same in every
	 *             virtual world: the map, and with `update_walk_mesh` on what
	 *             scripts put there and take away.
	 *
	 * @param      partial  When the end cannot be reached, walk to the
	 *                      reachable point nearest it.
	 *
	 * @return     The corners written to `points`, at most `size`, or `0`:
	 *             no mesh, a point off it or no walk
	 */
	virtual int findWalkPath(Vector3 from, Vector3 to, Vector3* points, int size, bool partial) = 0;

	/**
	 * @brief      Everything of the kinds in `flags` a segment touches, nearest
	 *             first, in an interior, `-1` for every interior. A hit on the
	 *             map has its model as `id`. Since 0.8.3.
	 *
	 * @return     The hits written to `hits`, at most `size`
	 */
	virtual int castRayAll(Vector3 from, Vector3 to, int world, int interior, uint32_t flags, RayHit* hits, int size) = 0;

	/**
	 * @brief      The flags of a surface of the game, the values of
	 *             `A3D_MATERIAL` in the include, `0` for an unknown one.
	 *             Since 0.8.3.
	 */
	virtual uint32_t getMaterialFlags(int material) = 0;

	/**
	 * @brief      Whether a model of the map is one the game knocks over or
	 *             opens, such as fences, lamp posts and doors. Since 0.8.3.
	 */
	virtual bool hasModelPhysics(int model) = 0;

	/**
	 * @brief      Whether a point lies inside the collision of the map in an
	 *             interior, `-1` for every interior. Since 0.8.3.
	 *
	 * @param      depth  How far under the top of the collision it lies, `0.0`
	 *                    inside a solid part
	 */
	virtual bool isPointInsideMap(Vector3 point, int world, int interior, float& depth) = 0;

	/**
	 * @brief      Strike a disc on a copy of a disc table, its discs placed as
	 *             `places` says, and tell what happened, leaving the table as
	 *             it was. A player of a game of discs, such as a pool player,
	 *             tries its shots with it. Since 0.9.1.
	 *
	 * @param      count      The number of discs of the table.
	 * @param      places     Where each disc starts and whether it is on the
	 *                        table, given back as where it ends.
	 * @param      fallen     Gets the pocket each disc fell in, or `-1`.
	 * @param      clearance  Gets the closest gap between the struck disc and
	 *                        each other one before its first touch, `-1` for
	 *                        the struck one and the discs off the table.
	 *
	 * @return     `false` there is no such table, `count` is not its number of
	 *             discs or the struck disc is off the table
	 */
	virtual bool tryDiscTable(int table, int disc, float speedX, float speedY, float limit, int count, DiscPlace* places, int* fallen, float* clearance, DiscTrial& trial) = 0;

	/**
	 * @brief      The pockets of a disc table. Since 0.9.1.
	 *
	 * @return     The pockets written to `pockets`, at most `size`
	 */
	virtual int getDiscPockets(int table, DiscCircle* pockets, int size) = 0;

	/**
	 * @brief      Where a disc of a disc table stands and its radius. Since
	 *             0.9.1.
	 */
	virtual bool getDisc(int table, int disc, DiscCircle& circle) = 0;

	/**
	 * @brief      Whether nothing of the kinds in `flags` lies between two
	 *             points in a virtual world and an interior, `-1` for every
	 *             one, passing the surfaces with any of the `through` flags of
	 *             `Material`, such as `MaterialSeeThrough` for glass and
	 *             fences. Since 0.9.1.
	 */
	virtual bool isLineOfSightIn(Vector3 from, Vector3 to, int world, int interior, uint32_t flags, uint32_t through) = 0;

	/**
	 * @brief      The first thing of the kinds in `flags` a segment touches in
	 *             a virtual world and an interior, `-1` for every one, passing
	 *             the surfaces with any of the `through` flags. Since 0.9.1.
	 *
	 * @return     `true` it touched something, written to `hit`
	 */
	virtual bool castRayIn(Vector3 from, Vector3 to, int world, int interior, uint32_t flags, uint32_t through, RayHit& hit) = 0;

	/**
	 * @brief      The height of the first surface under a point in a virtual
	 *             world and an interior, `-1` for every one, at most `depth`
	 *             below it. Since 0.9.1.
	 *
	 * @return     `true` a surface was found, its height written to `z`
	 */
	virtual bool findGroundIn(Vector3 point, float depth, int world, int interior, uint32_t flags, float& z) = 0;

	/**
	 * @brief      The line a vehicle drives from a place to another, on the
	 *             right hand lanes of the roads between them. It goes from the
	 *             road nearest the first place to the one nearest the second.
	 *             Since 0.9.1.
	 *
	 * @param      heading  The way the vehicle faces at the start, or a
	 *                      negative value for either way
	 * @param      lane     The lane to keep to where there are several, `0` the
	 *                      one by the kerb
	 *
	 * @return     The points written to `points`, at most `size`, or `0`: no
	 *             roads, none near a place or no way between them
	 */
	virtual int findRoadPath(Vector3 from, Vector3 to, Road type, float heading, int lane, RoadPoint* points, int size) = 0;

	/**
	 * @brief      How a land vehicle stands and drives. Since 0.9.1.
	 *
	 * @return     `false` the model is not a land vehicle players drive
	 */
	virtual bool getVehicleTraits(int model, VehicleTraits& traits) = 0;

	/**
	 * @brief      The node of the paths pedestrians of the game walk nearest a
	 *             point, within `reach` metres, where height counts twice, so
	 *             a path on a bridge above is farther than one beside. Since
	 *             0.9.1.
	 *
	 * @return     The node, or `-1` for none
	 */
	virtual int findWalkNode(Vector3 point, float reach) = 0;

	/**
	 * @brief      A node of the paths of pedestrians: where it is, how wide the
	 *             path is there in metres, and its links, as the peds of the
	 *             game wander from node to node. Since 0.9.1.
	 *
	 * @return     How many links the node has, of which the first `size` are
	 *             written to `links`, or `-1` for no such node
	 */
	virtual int getWalkNode(int node, Vector3& position, float& width, WalkLink* links, int size) = 0;

	/**
	 * @brief      Where a body is and how it moves, such as the object or the
	 *             static object a ray touched, whose `id` it takes. Since
	 *             0.9.4.
	 *
	 * @return     `false` there is no such body
	 */
	virtual bool getBody(int id, BodyState& body) = 0;

	/**
	 * @brief      The surfaces of the kinds in `flags` that reach into the box
	 *             between two corners, in a virtual world and an interior,
	 *             `-1` for every one, for a component that moves something with
	 *             a shape of its own. Some may end just short of the box, and
	 *             water has none. Since 0.9.4.
	 *
	 * @return     How many there are, of which the first `size` are written to
	 *             `surfaces`
	 */
	virtual int findSurfaces(Vector3 low, Vector3 high, int world, int interior, uint32_t flags, Surface* surfaces, int size) = 0;
};

}
