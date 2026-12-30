#if defined _INC_3DANDREAS
    #endinput
#endif
#define _INC_3DANDREAS

/**
 * Natives and callbacks of 3DAndreas, a component of open.mp and a plugin of SA-MP 0.3.7.
 *
 * A physics object is a body simulated by the component. A moving one shows as a global object
 * that the component creates and moves, or as a streamer object attached with
 * `A3D_AttachDynamicObject`. Static objects and zones show nothing and stay where they are put,
 * unless `A3D_MoveObject` moves them like `MoveObject` does. Include this file after streamer.inc
 * for streamer objects.
 *
 * A gamemode restart destroys every global object, so the moving objects of the scripts that stay
 * loaded get new ones, and `A3D_GetObjectID` may give another id after it. Every number given to
 * the simulation must be finite: a native given an infinite value, or one that is not a number,
 * changes nothing and returns `false`, or `INVALID_PHYSIC_ID` when it creates. A body wider than ten
 * kilometres, or put more than a thousand from the middle of the map, is refused too, and one thinner
 * than a centimetre is made that thick.
 *
 * The same world answers questions about the map: what a segment hits, where the ground is, whether
 * two points see each other, what a sphere or a box overlaps, and which players, vehicles and actors
 * stand inside a sphere or a cone.
 *
 * Players on foot and actors are upright capsules and vehicles take the shape of their collision in
 * the game, the bonnet lower than the roof, or the box of their size for a model without one, moved
 * with them, so physics objects bounce off them and queries find them. `3dandreas.vehicles` set to
 * `false` in config.json, or `vehicles false` in scriptfiles/3dandreas/config.cfg on SA-MP, leaves
 * vehicles out.
 *
 * On SA-MP the plugin reads the players, vehicles and actors once a tick, and a vehicle no client
 * synced yet turns by the angle it was made with. An empty vehicle takes the interior of the last
 * player who sat in it, `0` before.
 *
 * A vehicle or an actor pushes what is in its way at the speed it goes. One that is suddenly
 * elsewhere, because its driver lags or a script put it there, throws nothing on the way: what rested
 * on it falls, and what it comes to stand over is pushed out. What a vehicle or a moving gate presses
 * against the map stays there, and never leaves the map through the ground or a wall.
 *
 * Searches of vehicles and actors start from where the last step left them, so one a script moves,
 * as with `SetActorPos`, is found at its new place from the next step, a sixtieth of a second at the
 * default `rate`.
 *
 * Bodies and queries belong to a virtual world and an interior, `-1` meaning every one. Players,
 * vehicles and the camera follow theirs, and each piece of the map keeps the interior of the game.
 * Actors, water and ColAndreas databases have no interior and match every one. This decides what
 * collides, not what players see, so an object seen in one interior only is a streamer object
 * with the same world and interior.
 *
 * The screen of a player comes from the camera their client last sent on foot: where it is, where
 * it looks, its field of view and the aspect ratio of the screen. Screen coordinates are the 640 by
 * 448 units of text draws, from the top left corner.
 *
 * The map comes from `scriptfiles/3dandreas/world.db`, which the `phydb` tool builds from the
 * files of the game: the collision of every model with the surface of each part, the map objects
 * with their interiors, the water, the surfaces and how the game moves the objects that can be
 * knocked over. A ColAndreas database still loads, without surfaces, water and that data. A custom
 * model added with `AddSimpleModel` collides with the collision its .dff file holds, as the client
 * does, read the first time a native asks for that model.
 *
 * `scriptfiles/3dandreas/models.json` describes models as `A3D_CreateObject` makes them: a sphere,
 * a box or a cylinder in place of the collision, which gives a shape to models the game leaves
 * without one, such as balls and weapons, and the mass, friction, bounce, damping and buoyancy each
 * one starts with. A model the file leaves out has the friction and the bounce of the material of
 * its collision. One the game moves by itself weighs what it does there, unless that is far from what
 * its size tells, as for a bottle, and loses speed in the air as it does there. The mass of the rest
 * comes from the volume of their shape and that material.
 *
 * What the game would move by itself once a player touches it, such as a crate or a ball, goes where
 * an object nobody sees does, which the game leaves alone, and so does what hangs or turns about a
 * point away from its origin. When a vehicle comes at it, the players around see a loose copy in its
 * place for a moment, a player object, so the driver hits it as in the game. Up to `3dandreas.carriers`
 * objects do so at once, `250` at first, and none on SA-MP.
 *
 * A surface is a line of surfinfo.dat, from `0` for `DEFAULT` to `178`. Players carry `62`, the
 * surface `PED`, vehicles `63`, the surface `CAR`, and spheres and boxes of scripts `0`.
 *
 * Rays pass through the water to the bottom, unless `A3D_COLLIDE_WATER` is in their flags. Then they
 * stop at the surface as `A3D_HIT_WATER`, with no surface of the game. `A3D_COLLIDE_ALL` holds every
 * kind of body, not the water, and bodies never collide with the water, they float with
 * `A3D_SetBuoyancy`.
 *
 * Routes follow the paths of the game in the database: the roads vehicles drive, with their one way
 * streets and the lanes for boats, and the paths pedestrians walk, joined to the roads where they
 * end. A route is found in microseconds by a contraction hierarchy built when the server starts.
 * Until it is ready, which takes about a second, routes are found the slow way and come out the
 * same. Routes for vehicles cost a few seconds at each turn, more to the left than to the right,
 * and half a minute to turn back. A route can be shown on the radar and the map of a player as a
 * line that moves on as they go.
 *
 * `scriptfiles/3dandreas/navmesh.db`, which the `navbuild` tool makes from the database, tells where
 * a pedestrian can walk anywhere on the map and in the interiors, around buildings, walls and
 * fences. With it, walks start and end where the points are rather than on the nearest path, short
 * walks take the shortest way across squares and yards, and `A3D_GetNearestWalkPoint`,
 * `A3D_GetRandomWalkPoint` and `A3D_WalkRayCast` answer. Without it, they fail and walks keep to the
 * paths. The mesh takes about 65 megabytes of memory, and the routes about 30.
 */

/**
 * # Header
 */

#define INVALID_PHYSIC_ID               (Physic:-1)
#define INVALID_JOINT_ID                (Joint:-1)
#define INVALID_ROUTE_ID                (Route:-1)
#define INVALID_DISC_TABLE_ID           (DiscTable:-1)

enum A3D_HIT {
    A3D_HIT_MAP,
    A3D_HIT_OBJECT,
    A3D_HIT_STATIC,
    A3D_HIT_PLAYER,
    A3D_HIT_VEHICLE,
    A3D_HIT_WATER,
    A3D_HIT_ACTOR
};

enum A3D_COLLIDE (<<= 1) {
    A3D_COLLIDE_MAP = 1,
    A3D_COLLIDE_OBJECTS,
    A3D_COLLIDE_STATIC,
    A3D_COLLIDE_PLAYERS,
    A3D_COLLIDE_VEHICLES,
    A3D_COLLIDE_WATER,
    A3D_COLLIDE_ACTORS
};

#define A3D_COLLIDE_ALL                 (A3D_COLLIDE_MAP | A3D_COLLIDE_OBJECTS | A3D_COLLIDE_STATIC | A3D_COLLIDE_PLAYERS | A3D_COLLIDE_VEHICLES | A3D_COLLIDE_ACTORS)

/**
 * A slot of the extra numbers that is a key of its own, such as the three
 * letters of a library, so libraries keep their numbers on the same physics
 * object without taking each other's slots, like `E_STREAMER_CUSTOM`.
 */
#define A3D_EXTRA_KEY(%0)               ((%0) | 0x40000000 & ~0x80000000)

enum A3D_MATERIAL (<<= 1) {
    A3D_MATERIAL_SOFT_LANDING = 1,
    A3D_MATERIAL_SEE_THROUGH,
    A3D_MATERIAL_SHOOT_THROUGH,
    A3D_MATERIAL_SAND,
    A3D_MATERIAL_WATER,
    A3D_MATERIAL_SHALLOW_WATER,
    A3D_MATERIAL_BEACH,
    A3D_MATERIAL_STEEP,
    A3D_MATERIAL_GLASS,
    A3D_MATERIAL_STAIRS,
    A3D_MATERIAL_SKATEABLE,
    A3D_MATERIAL_PAVEMENT,
    A3D_MATERIAL_ROUGH,
    A3D_MATERIAL_FLAMMABLE,
    A3D_MATERIAL_SPARKS,
    A3D_MATERIAL_NO_SPRINT,
    A3D_MATERIAL_FOOTSTEPS,
    A3D_MATERIAL_FOOT_DUST,
    A3D_MATERIAL_CAR_DIRT,
    A3D_MATERIAL_CAR_CLEAN,
    A3D_MATERIAL_WHEEL_GRASS,
    A3D_MATERIAL_WHEEL_GRAVEL,
    A3D_MATERIAL_WHEEL_MUD,
    A3D_MATERIAL_WHEEL_DUST,
    A3D_MATERIAL_WHEEL_SAND,
    A3D_MATERIAL_WHEEL_SPRAY,
    A3D_MATERIAL_PLANTS,
    A3D_MATERIAL_PROPS,
    A3D_MATERIAL_CLIMBABLE
};

enum A3D_PART {
    A3D_PART_FRONT_BUMPER,
    A3D_PART_REAR_BUMPER,
    A3D_PART_ROOF,
    A3D_PART_DRIVER_SEAT,
    A3D_PART_PASSENGER_SEAT,
    A3D_PART_DRIVER_DOOR,
    A3D_PART_PASSENGER_DOOR,
    A3D_PART_REAR_LEFT_DOOR,
    A3D_PART_REAR_RIGHT_DOOR,
    A3D_PART_PETROL_CAP,
    A3D_PART_FRONT_LEFT_WHEEL,
    A3D_PART_FRONT_RIGHT_WHEEL,
    A3D_PART_REAR_LEFT_WHEEL,
    A3D_PART_REAR_RIGHT_WHEEL,
    A3D_PART_MIDDLE_LEFT_WHEEL,
    A3D_PART_MIDDLE_RIGHT_WHEEL
};

enum A3D_FIT {
    A3D_FIT_OK,
    A3D_FIT_NOT_LAND,
    A3D_FIT_NO_GROUND,
    A3D_FIT_UNEVEN,
    A3D_FIT_STEEP,
    A3D_FIT_WATER,
    A3D_FIT_TAKEN
};

enum A3D_DISC_STEP {
    A3D_DISC_STEP_MOVE,
    A3D_DISC_STEP_DISC,
    A3D_DISC_STEP_WALL,
    A3D_DISC_STEP_POCKET
};

enum A3D_ROUTE {
    A3D_ROUTE_FASTEST,
    A3D_ROUTE_SHORTEST,
    A3D_ROUTE_ANY_WAY,
    A3D_ROUTE_TRAFFIC,
    A3D_ROUTE_BOAT,
    A3D_ROUTE_WALK
};

enum A3D_CROSSING {
    A3D_CROSSING_NONE,
    A3D_CROSSING_ROAD,
    A3D_CROSSING_LIGHTS
};

enum A3D_TURN {
    A3D_TURN_NONE,
    A3D_TURN_SLIGHT_LEFT,
    A3D_TURN_LEFT,
    A3D_TURN_SHARP_LEFT,
    A3D_TURN_SLIGHT_RIGHT,
    A3D_TURN_RIGHT,
    A3D_TURN_SHARP_RIGHT,
    A3D_TURN_BACK
};

/**
 * # Functions
 */

/**
 * @brief      Create a moving physics object shaped like the collision of a model, or as
 *             `models.json` describes the model.
 *
 * A model in `models.json` takes the shape, friction, bounce, damping, rolling friction, buoyancy
 * and sync error the file gives it, and its mass when `mass` is `0.0`. What the file leaves out
 * comes from the model: the friction and bounce from what most of its collision is made of, and the
 * mass from the game when it moves the model by itself, or else from the volume of its shape and that
 * material.
 *
 * @param      modelid     Model shown, and whose collision gives the shape.
 * @param      x           Position on the X axis.
 * @param      y           Position on the Y axis.
 * @param      z           Position on the Z axis.
 * @param      rx          Rotation on the X axis.
 * @param      ry          Rotation on the Y axis.
 * @param      rz          Rotation on the Z axis.
 * @param      mass        Mass in kilograms, or `0.0` for the mass in `models.json`, or else the one
 *                         the model gives.
 * @param      worldid     Virtual world it collides in, or `-1` for every world.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - the physics object
 *             - `INVALID_PHYSIC_ID` the model has no collision and no shape in `models.json`, or
 *               the world is full
 */
native Physic:A3D_CreateObject(modelid, Float:x, Float:y, Float:z, Float:rx = 0.0, Float:ry = 0.0, Float:rz = 0.0, Float:mass = 0.0, worldid = -1, interiorid = -1);

/**
 * @brief      Create a moving physics object shaped like a sphere.
 *
 * @param      modelid     Model shown, or `-1` for none.
 * @param      radius      Radius of the sphere.
 * @param      x           Position on the X axis.
 * @param      y           Position on the Y axis.
 * @param      z           Position on the Z axis.
 * @param      mass        Mass in kilograms.
 * @param      worldid     Virtual world it collides in, or `-1` for every world.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - the physics object
 *             - `INVALID_PHYSIC_ID` the radius is not positive, or the world is full
 */
native Physic:A3D_CreateSphere(modelid, Float:radius, Float:x, Float:y, Float:z, Float:mass = 1.0, worldid = -1, interiorid = -1);

/**
 * @brief      Create a moving physics object shaped like a box.
 *
 * @param      modelid     Model shown, or `-1` for none.
 * @param      sizeX       Size on the X axis.
 * @param      sizeY       Size on the Y axis.
 * @param      sizeZ       Size on the Z axis.
 * @param      x           Position on the X axis.
 * @param      y           Position on the Y axis.
 * @param      z           Position on the Z axis.
 * @param      rx          Rotation on the X axis.
 * @param      ry          Rotation on the Y axis.
 * @param      rz          Rotation on the Z axis.
 * @param      mass        Mass in kilograms.
 * @param      worldid     Virtual world it collides in, or `-1` for every world.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - the physics object
 *             - `INVALID_PHYSIC_ID` a size is not positive, or the world is full
 */
native Physic:A3D_CreateBox(modelid, Float:sizeX, Float:sizeY, Float:sizeZ, Float:x, Float:y, Float:z, Float:rx = 0.0, Float:ry = 0.0, Float:rz = 0.0, Float:mass = 1.0, worldid = -1, interiorid = -1);

/**
 * @brief      Create a physics object that never moves, shaped like the collision of a model.
 *
 * Nothing is shown. Use it under an object created by the script.
 *
 * @param      modelid     Model whose collision gives the shape.
 * @param      x           Position on the X axis.
 * @param      y           Position on the Y axis.
 * @param      z           Position on the Z axis.
 * @param      rx          Rotation on the X axis.
 * @param      ry          Rotation on the Y axis.
 * @param      rz          Rotation on the Z axis.
 * @param      worldid     Virtual world it collides in, or `-1` for every world.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - the physics object
 *             - `INVALID_PHYSIC_ID` the model has no collision, or the world is full
 */
native Physic:A3D_CreateStaticObject(modelid, Float:x, Float:y, Float:z, Float:rx = 0.0, Float:ry = 0.0, Float:rz = 0.0, worldid = -1, interiorid = -1);

/**
 * @brief      Create an invisible box that never moves, such as a wall or a floor.
 *
 * @param      sizeX       Size on the X axis.
 * @param      sizeY       Size on the Y axis.
 * @param      sizeZ       Size on the Z axis.
 * @param      x           Position on the X axis.
 * @param      y           Position on the Y axis.
 * @param      z           Position on the Z axis.
 * @param      rx          Rotation on the X axis.
 * @param      ry          Rotation on the Y axis.
 * @param      rz          Rotation on the Z axis.
 * @param      worldid     Virtual world it collides in, or `-1` for every world.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - the physics object
 *             - `INVALID_PHYSIC_ID` a size is not positive, or the world is full
 */
native Physic:A3D_CreateStaticBox(Float:sizeX, Float:sizeY, Float:sizeZ, Float:x, Float:y, Float:z, Float:rx = 0.0, Float:ry = 0.0, Float:rz = 0.0, worldid = -1, interiorid = -1);

/**
 * @brief      Create an invisible upright cylinder that never moves, such as a pillar.
 *
 * @param      radius      Radius of the cylinder.
 * @param      height      Height of the cylinder.
 * @param      x           Position of its centre on the X axis.
 * @param      y           Position of its centre on the Y axis.
 * @param      z           Position of its centre on the Z axis.
 * @param      rx          Rotation on the X axis.
 * @param      ry          Rotation on the Y axis.
 * @param      rz          Rotation on the Z axis.
 * @param      worldid     Virtual world it collides in, or `-1` for every world.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - the physics object
 *             - `INVALID_PHYSIC_ID` the radius or the height is not positive, or the world is full
 */
native Physic:A3D_CreateStaticCylinder(Float:radius, Float:height, Float:x, Float:y, Float:z, Float:rx = 0.0, Float:ry = 0.0, Float:rz = 0.0, worldid = -1, interiorid = -1);

/**
 * @brief      Create a box shaped zone that reports moving physics objects entering and leaving it.
 *
 * A zone stops nothing. `A3D_OnEntered` and `A3D_OnLeft` are called in the script that created it.
 * An object that comes to rest inside the zone stays inside it until it moves out.
 *
 * @param      sizeX       Size on the X axis.
 * @param      sizeY       Size on the Y axis.
 * @param      sizeZ       Size on the Z axis.
 * @param      x           Position on the X axis.
 * @param      y           Position on the Y axis.
 * @param      z           Position on the Z axis.
 * @param      rx          Rotation on the X axis.
 * @param      ry          Rotation on the Y axis.
 * @param      rz          Rotation on the Z axis.
 * @param      worldid     Virtual world it watches, or `-1` for every world.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - the zone
 *             - `INVALID_PHYSIC_ID` a size is not positive, or the world is full
 */
native Physic:A3D_CreateZone(Float:sizeX, Float:sizeY, Float:sizeZ, Float:x, Float:y, Float:z, Float:rx = 0.0, Float:ry = 0.0, Float:rz = 0.0, worldid = -1, interiorid = -1);

/**
 * @brief      Create a sphere shaped zone that reports moving physics objects entering and leaving it.
 *
 * @param      radius      Radius of the sphere.
 * @param      x           Position on the X axis.
 * @param      y           Position on the Y axis.
 * @param      z           Position on the Z axis.
 * @param      worldid     Virtual world it watches, or `-1` for every world.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - the zone
 *             - `INVALID_PHYSIC_ID` the radius is not positive, or the world is full
 */
native Physic:A3D_CreateZoneSphere(Float:radius, Float:x, Float:y, Float:z, worldid = -1, interiorid = -1);

/**
 * @brief      Destroy a physics object, a static object or a zone, and the global object that shows it.
 *
 * Physics objects resting on it wake up and fall.
 *
 * @param      physicid  Physics object to destroy.
 *
 * @return     - `true` it was destroyed
 *             - `false` `physicid` is not a physics object
 */
native bool:A3D_DestroyObject(Physic:physicid);

/**
 * @brief      Whether a physics object, a static object or a zone exists.
 *
 * @param      physicid  Physics object to check.
 *
 * @return     - `true` it exists
 *             - `false` it does not
 */
native bool:A3D_IsValidObject(Physic:physicid);

/**
 * @brief      Set the velocity of a moving physics object and wake it up.
 *
 * @param      physicid  Physics object to push.
 * @param      vx        Velocity on the X axis, in metres per second.
 * @param      vy        Velocity on the Y axis, in metres per second.
 * @param      vz        Velocity on the Z axis, in metres per second.
 *
 * @return     - `true` the velocity was set
 *             - `false` `physicid` is not a moving physics object
 */
native bool:A3D_SetVelocity(Physic:physicid, Float:vx, Float:vy, Float:vz);

/**
 * @brief      The velocity of a moving physics object.
 *
 * @param      physicid  Physics object to read.
 * @param      vx        Velocity on the X axis, in metres per second.
 * @param      vy        Velocity on the Y axis, in metres per second.
 * @param      vz        Velocity on the Z axis, in metres per second.
 *
 * @return     - `true` the velocity was written
 *             - `false` `physicid` is not a moving physics object
 */
native bool:A3D_GetVelocity(Physic:physicid, &Float:vx, &Float:vy, &Float:vz);

/**
 * @brief      The speed of a moving physics object.
 *
 * @param      physicid  Physics object to read.
 *
 * @return     - the speed in metres per second
 *             - `0.0` `physicid` is not a moving physics object
 */
native Float:A3D_GetSpeed(Physic:physicid);

/**
 * @brief      The direction a moving physics object travels on the ground, as a facing angle.
 *
 * @param      physicid  Physics object to read.
 *
 * @return     - the angle in degrees, `0.0` to the north and growing to the west
 *             - `0.0` `physicid` is not a moving physics object
 */
native Float:A3D_GetMoveAngle(Physic:physicid);

/**
 * @brief      Push a moving physics object through its centre of mass.
 *
 * @param      physicid  Physics object to push.
 * @param      x         Impulse on the X axis, in kilograms times metres per second.
 * @param      y         Impulse on the Y axis.
 * @param      z         Impulse on the Z axis.
 *
 * @return     - `true` the impulse was applied
 *             - `false` `physicid` is not a moving physics object
 */
native bool:A3D_ApplyImpulse(Physic:physicid, Float:x, Float:y, Float:z);

/**
 * @brief      Push a moving physics object at a point of it, which also turns it.
 *
 * A push that does not point at the centre of mass turns the object, more the further it passes from
 * there, as a shot at the corner of a box does. `OnPlayerWeaponShot` gives where a shot hits along the
 * axes of the object, which `A3D_GetOffsetPosition` makes a point of the map.
 *
 * @param      physicid  Physics object to push.
 * @param      x         Impulse on the X axis, in kilograms times metres per second.
 * @param      y         Impulse on the Y axis.
 * @param      z         Impulse on the Z axis.
 * @param      pointX    Where it is pushed, on the X axis of the map.
 * @param      pointY    Where it is pushed, on the Y axis of the map.
 * @param      pointZ    Where it is pushed, on the Z axis of the map.
 *
 * @return     - `true` the impulse was applied
 *             - `false` `physicid` is not a moving physics object, or a number is out of range
 */
native bool:A3D_ApplyImpulseAt(Physic:physicid, Float:x, Float:y, Float:z, Float:pointX, Float:pointY, Float:pointZ);

/**
 * @brief      Set how fast a moving physics object turns, and wake it up.
 *
 * The three values are around the axes of the map, whatever way the object faces: with a positive `sz`
 * it turns to the left seen from above. An object turns at most 2700 degrees a second, or as fast as
 * takes its furthest point to 50 metres per second when that is more, as in a small ball. Players see
 * it turn at up to some 1200.
 *
 * @param      physicid  Physics object to turn.
 * @param      sx        Spin around the X axis, in degrees per second.
 * @param      sy        Spin around the Y axis, in degrees per second.
 * @param      sz        Spin around the Z axis, in degrees per second.
 *
 * @return     - `true` the spin was set
 *             - `false` `physicid` is not a moving physics object
 */
native bool:A3D_SetSpin(Physic:physicid, Float:sx, Float:sy, Float:sz);

/**
 * @brief      How fast a moving physics object turns.
 *
 * @param      physicid  Physics object to read.
 * @param      sx        Spin around the X axis of the map, in degrees per second.
 * @param      sy        Spin around the Y axis of the map, in degrees per second.
 * @param      sz        Spin around the Z axis of the map, in degrees per second.
 *
 * @return     - `true` the spin was written
 *             - `false` `physicid` is not a moving physics object
 */
native bool:A3D_GetSpin(Physic:physicid, &Float:sx, &Float:sy, &Float:sz);

/**
 * @brief      The mass of a moving physics object.
 *
 * @param      physicid  Physics object to read.
 *
 * @return     - the mass in kilograms, as given to it or found for its model
 *             - `0.0` `physicid` is not a moving physics object
 */
native Float:A3D_GetMass(Physic:physicid);

/**
 * @brief      Push a moving physics object with a constant acceleration until it is set to zero.
 *
 * @param      physicid  Physics object to push.
 * @param      ax        Acceleration on the X axis, in metres per second squared.
 * @param      ay        Acceleration on the Y axis.
 * @param      az        Acceleration on the Z axis.
 *
 * @return     - `true` the acceleration was set
 *             - `false` `physicid` is not a moving physics object
 */
native bool:A3D_SetAcceleration(Physic:physicid, Float:ax, Float:ay, Float:az);

/**
 * @brief      Set how strongly a moving physics object falls, and wake it up.
 *
 * @param      physicid  Physics object to change.
 * @param      gravity   Gravity in metres per second squared. Starts at that of `3dandreas.gravity`, and
 *                       `0.0` floats.
 *
 * @return     - `true` the gravity was set
 *             - `false` `physicid` is not a moving physics object
 */
native bool:A3D_SetGravity(Physic:physicid, Float:gravity);

/**
 * @brief      Slow a moving physics object down by a constant amount, as a ball rolling on cloth.
 *
 * Only the speed along the ground is reduced. It adds to the friction and the damping.
 *
 * @param      physicid      Physics object to change.
 * @param      deceleration  Speed lost per second, in metres per second squared. Starts at `0.0`.
 *
 * @return     - `true` the friction was set
 *             - `false` `physicid` is not a moving physics object, or `deceleration` is negative
 */
native bool:A3D_SetRollingFriction(Physic:physicid, Float:deceleration);

/**
 * @brief      Keep a moving physics object at its height, so it only moves along the ground, and wake
 *             it up.
 *
 * @param      physicid  Physics object to change.
 * @param      planar    `true` to keep its height, `false` to let it move freely again.
 *
 * @return     - `true` it was changed
 *             - `false` `physicid` is not a moving physics object
 */
native bool:A3D_SetPlanar(Physic:physicid, bool:planar = true);

/**
 * @brief      Choose what a moving physics object collides with.
 *
 * Zones see it whatever is chosen.
 *
 * @param      physicid  Physics object to change.
 * @param      flags     What it collides with, `A3D_COLLIDE_ALL` by default.
 *
 * @return     - `true` it was changed
 *             - `false` `physicid` is not a moving physics object
 */
native bool:A3D_SetCollisions(Physic:physicid, A3D_COLLIDE:flags);

/**
 * @brief      What a moving physics object collides with.
 *
 * @param      physicid  Physics object to read.
 *
 * @return     - the flags
 *             - `0` `physicid` is not a moving physics object
 */
native A3D_COLLIDE:A3D_GetCollisions(Physic:physicid);

/**
 * @brief      Set the slowest impact of a moving physics object that calls `A3D_OnCollided`.
 *
 * @param      physicid  Physics object to change.
 * @param      speed     Speed in metres per second. Starts at `3dandreas.collision_speed`.
 *
 * @return     - `true` the speed was set
 *             - `false` `physicid` is not a moving physics object, or `speed` is negative
 */
native bool:A3D_SetCollisionSpeed(Physic:physicid, Float:speed);

/**
 * @brief      Move a physics object, a static object or a zone to another virtual world. A streamer
 *             object shown with it keeps its own world.
 *
 * @param      physicid  Physics object to move.
 * @param      worldid   Virtual world, or `-1` for every world.
 *
 * @return     - `true` it was moved
 *             - `false` `physicid` is not a physics object
 */
native bool:A3D_SetWorld(Physic:physicid, worldid);

/**
 * @brief      The virtual world of a physics object.
 *
 * @param      physicid  Physics object to read.
 *
 * @return     - the world, `-1` for every world
 *             - `-1` `physicid` is not a physics object
 */
native A3D_GetWorld(Physic:physicid);

/**
 * @brief      Move a physics object, a static object or a zone to another interior. A streamer
 *             object shown with it keeps its own interior.
 *
 * @param      physicid    Physics object to move.
 * @param      interiorid  Interior, or `-1` for every interior.
 *
 * @return     - `true` it was moved
 *             - `false` `physicid` is not a physics object
 */
native bool:A3D_SetInterior(Physic:physicid, interiorid);

/**
 * @brief      The interior of a physics object.
 *
 * @param      physicid  Physics object to read.
 *
 * @return     - the interior, `-1` for every interior
 *             - `-1` `physicid` is not a physics object
 */
native A3D_GetInterior(Physic:physicid);

/**
 * @brief      The position of a physics object.
 *
 * @param      physicid  Physics object to read.
 * @param      x         Position on the X axis.
 * @param      y         Position on the Y axis.
 * @param      z         Position on the Z axis.
 *
 * @return     - `true` the position was written
 *             - `false` `physicid` is not a physics object
 */
native bool:A3D_GetPosition(Physic:physicid, &Float:x, &Float:y, &Float:z);

/**
 * @brief      Move a physics object to a new place at once.
 *
 * Physics objects resting on it wake up and fall.
 *
 * @param      physicid  Physics object to move.
 * @param      x         Position on the X axis.
 * @param      y         Position on the Y axis.
 * @param      z         Position on the Z axis.
 *
 * @return     - `true` it was moved
 *             - `false` `physicid` is not a physics object
 */
native bool:A3D_SetPosition(Physic:physicid, Float:x, Float:y, Float:z);

/**
 * @brief      The rotation of a physics object, as an object rotation.
 *
 * @param      physicid  Physics object to read.
 * @param      rx        Rotation on the X axis.
 * @param      ry        Rotation on the Y axis.
 * @param      rz        Rotation on the Z axis.
 *
 * @return     - `true` the rotation was written
 *             - `false` `physicid` is not a physics object
 */
native bool:A3D_GetRotation(Physic:physicid, &Float:rx, &Float:ry, &Float:rz);

/**
 * @brief      Turn a physics object to a new rotation at once.
 *
 * Physics objects resting on it wake up and fall.
 *
 * @param      physicid  Physics object to turn.
 * @param      rx        Rotation on the X axis.
 * @param      ry        Rotation on the Y axis.
 * @param      rz        Rotation on the Z axis.
 *
 * @return     - `true` it was turned
 *             - `false` `physicid` is not a physics object
 */
native bool:A3D_SetRotation(Physic:physicid, Float:rx, Float:ry, Float:rz);

/**
 * @brief      Set how much a physics object grips what it touches, and wake up both.
 *
 * @param      physicid  Physics object to change.
 * @param      friction  Friction, `0.0` for ice and about `1.0` for rubber. Starts at `0.5`.
 *
 * @return     - `true` the friction was set
 *             - `false` `physicid` is not a physics object, or `friction` is negative
 */
native bool:A3D_SetFriction(Physic:physicid, Float:friction);

/**
 * @brief      Set how much a physics object bounces.
 *
 * Two objects that touch bounce by the product of their bounces, and the map counts as `1.0`. A
 * static object with no bounce, such as the cloth of a table, stops every bounce on it.
 *
 * @param      physicid  Physics object to change.
 * @param      bounce    Restitution, `0.0` for no bounce and `1.0` for a perfect one. Starts at `0.3`
 *                       for moving objects and `1.0` for static objects and zones.
 *
 * @return     - `true` the bounce was set
 *             - `false` `physicid` is not a physics object, or `bounce` is negative
 */
native bool:A3D_SetBounce(Physic:physicid, Float:bounce);

/**
 * @brief      Set how fast a moving physics object loses speed and spin on its own.
 *
 * @param      physicid  Physics object to change.
 * @param      linear    Loss of speed. Starts at `0.1`.
 * @param      angular   Loss of spin. Starts at `0.3`.
 *
 * @return     - `true` the damping was set
 *             - `false` `physicid` is not a moving physics object, or a value is negative
 */
native bool:A3D_SetDamping(Physic:physicid, Float:linear, Float:angular);

/**
 * @brief      Make a moving physics object float in the water of the map.
 *
 * Without it, objects sink like stones. An object floats with `1.0 / buoyancy` of its volume under
 * the surface: `2.0` floats half under, `1.0` stays at any depth, and less sinks slowly. While it
 * touches the water it loses `drag` of its speed each second, so it settles and rests.
 * `A3D_GetModelPhysics` gives the buoyancy the game uses for a model.
 *
 * @param      physicid  Physics object to change.
 * @param      buoyancy  How much it floats, or `0.0` to stop it floating.
 * @param      drag      Share of its speed the water takes each second.
 *
 * @return     - `true` the buoyancy was set
 *             - `false` `physicid` is not a moving physics object, or a value is negative
 */
native bool:A3D_SetBuoyancy(Physic:physicid, Float:buoyancy, Float:drag = 1.0);

/**
 * @brief      Set how far the object players see may stray from the body before a new move is sent.
 *
 * It bounds the rotation too: the object may turn away from the body by the angle that moves its far
 * end by that distance. Small objects that must look exact, such as pool balls, need a small value.
 * Every update sent costs a packet for each player who sees the object.
 *
 * @param      physicid  Physics object to change.
 * @param      error     Distance in metres. Starts at `3dandreas.sync_error`.
 *
 * @return     - `true` the distance was set
 *             - `false` `physicid` is not a moving physics object, or `error` is not positive
 */
native bool:A3D_SetSyncError(Physic:physicid, Float:error);

/**
 * @brief      Whether a moving physics object is awake, or a static object or zone is on the way of
 *             `A3D_MoveObject`.
 *
 * @param      physicid  Physics object to check.
 *
 * @return     - `true` it moves
 *             - `false` it rests, or `physicid` is not a physics object
 */
native bool:A3D_IsMoving(Physic:physicid);

/**
 * @brief      Move a static object or zone in a straight line at a speed, as `MoveObject` moves an
 *             object, turning it on the way so it reaches the rotation as it arrives.
 *
 * It moves as a kinematic body: what rests on it rides along and what stands in its way is pushed,
 * and nothing stops it. Pair it with `MoveObject` or `MoveDynamicObject` and the same speed to give
 * a gate or a lift its collision. `A3D_SetPosition` and `A3D_SetRotation` end the move where the
 * body is. `A3D_OnMoved` is called when it arrives.
 *
 * @param      physicid  Static object or zone to move.
 * @param      x         Position to move to on the X axis.
 * @param      y         Position to move to on the Y axis.
 * @param      z         Position to move to on the Z axis.
 * @param      speed     Speed in metres per second.
 * @param      rx        Rotation to reach on the X axis, or `-1000.0` to keep it.
 * @param      ry        Rotation to reach on the Y axis, or `-1000.0` to keep it.
 * @param      rz        Rotation to reach on the Z axis, or `-1000.0` to keep it.
 *
 * @return     - the milliseconds the move takes
 *             - `0` the body is there already and takes the rotation at once, or `physicid` is not a
 *               static object or zone, or the speed is not above zero
 */
native A3D_MoveObject(Physic:physicid, Float:x, Float:y, Float:z, Float:speed, Float:rx = -1000.0, Float:ry = -1000.0, Float:rz = -1000.0);

/**
 * @brief      End the move `A3D_MoveObject` gave a static object or zone, where it is now.
 *
 * @param      physicid  Static object or zone to stop.
 *
 * @return     - `true` it was moving
 *             - `false` it was not
 */
native bool:A3D_StopObject(Physic:physicid);

/**
 * @brief      The global object that shows a physics object.
 *
 * It takes attachments and materials. It may go where another object does, and then `GetObjectPos` finds
 * it where it last rested, so `A3D_GetPosition` tells where it is.
 *
 * @param      physicid  Physics object to read.
 *
 * @return     - the object
 *             - `INVALID_OBJECT_ID` it shows none, or `physicid` is not a physics object
 */
native A3D_GetObjectID(Physic:physicid);

/**
 * @brief      Show a moving physics object with a streamer object instead of a global object.
 *
 * The global object is destroyed, and the component moves the streamer object from then on. What the
 * game would move by itself goes where an invisible streamer object does, which is shown to whom
 * `objectid` was as it was attached or as `A3D_SetWorld` or `A3D_SetInterior` was called last.
 *
 * @param      physicid  Physics object to show.
 * @param      objectid  Streamer object that follows it.
 *
 * @return     - `true` the streamer object follows it
 *             - `false` `physicid` is not a moving physics object
 */
native bool:A3D_AttachDynamicObject(Physic:physicid, {DynamicObject, _}:objectid);

/**
 * @brief      Hang a moving physics object on an axis, as a gate on its hinges or a sign on its rod, so
 *             it only turns about it.
 *
 * What pushes it turns it, and its weight does too when the axis does not stand upright. It counts its
 * angle from how it is turned now, which is closed, and `A3D_SetPosition` and `A3D_SetRotation` hang it
 * again where they put it, closed. One that scrapes the map as it turns needs `A3D_SetCollisions`.
 *
 * The map holds it, or a physics object, a player, a vehicle or an actor, which it passes through. The
 * place and the axis are then offsets on the axes of that one, and players and actors do not turn.
 *
 * @param      physicid  Physics object to hang.
 * @param      x         A place on the axis, on the X axis.
 * @param      y         A place on the axis, on the Y axis.
 * @param      z         A place on the axis, on the Z axis.
 * @param      axisX     Direction of the axis, on the X axis.
 * @param      axisY     Direction of the axis, on the Y axis.
 * @param      axisZ     Direction of the axis, on the Z axis.
 * @param      lowest    As far as it turns one way, in degrees from `-180.0` to `0.0`.
 * @param      highest   As far as it turns the other way, in degrees from `0.0` to `180.0`.
 * @param      holder    What holds it.
 * @param      holderid  The physics object, player, vehicle or actor that holds it.
 *
 * @return     - the id of the joint
 *             - `INVALID_JOINT_ID` `physicid` is not a moving physics object or hangs on a hinge already,
 *               what is to hold it does not exist, or a number is out of range
 */
native Joint:A3D_CreateHinge(Physic:physicid, Float:x, Float:y, Float:z, Float:axisX = 0.0, Float:axisY = 0.0, Float:axisZ = 1.0, Float:lowest = -180.0, Float:highest = 180.0, A3D_HIT:holder = A3D_HIT_MAP, holderid = 0);

/**
 * @brief      Hang a moving physics object as the game hangs its doors, about its own Z axis at its
 *             origin, where the door models have their hinges.
 *
 * It weighs what the doors of the game do, opens to both sides, closes by itself and passes through the
 * map and static objects, so it never scrapes its frame. Off its hinges it is what it was before.
 *
 * The game swings the models `1491`, `1492`, `1494`, `1499`, `1502` and `1523` on the screen of each
 * player by itself, by the same rules, so those cost no traffic on the map and open to players even when
 * they are locked. A door to be locked takes a model the game keeps shut, such as `1495`.
 *
 * @param      physicid  Physics object to hang, closed.
 * @param      opening   As far as it opens to each side, in degrees.
 * @param      holder    What holds it.
 * @param      holderid  The physics object, player, vehicle or actor that holds it.
 *
 * @return     - the id of the joint
 *             - `INVALID_JOINT_ID` `physicid` is not a moving physics object or hangs on a hinge already,
 *               what is to hold it does not exist, or `opening` is negative
 */
native Joint:A3D_CreateDoor(Physic:physicid, Float:opening = 108.0, A3D_HIT:holder = A3D_HIT_MAP, holderid = 0);

/**
 * @brief      Hang a moving physics object by a rope, which pulls it and never pushes.
 *
 * Tied where it holds the object, with no length, it is a pivot the object turns about every way. The
 * rope itself is not shown. The objects `19087`, `19088` and `19089` look like one.
 *
 * The map holds it, or a physics object, a player, a vehicle or an actor, and then the place is an offset
 * on the axes of that one. Players and actors do not turn.
 *
 * @param      physicid  Physics object to hang.
 * @param      x         Where the rope is tied, on the X axis.
 * @param      y         Where the rope is tied, on the Y axis.
 * @param      z         Where the rope is tied, on the Z axis.
 * @param      length    Length of the rope in metres, `0.0` for the distance to the object now.
 * @param      offsetX   Where the rope holds the object, on its own X axis.
 * @param      offsetY   Where the rope holds the object, on its own Y axis.
 * @param      offsetZ   Where the rope holds the object, on its own Z axis.
 * @param      holder    What the rope is tied to.
 * @param      holderid  The physics object, player, vehicle or actor the rope is tied to.
 *
 * @return     - the id of the joint
 *             - `INVALID_JOINT_ID` `physicid` is not a moving physics object, what is to hold it does not
 *               exist, or a number is out of range
 */
native Joint:A3D_CreateRope(Physic:physicid, Float:x, Float:y, Float:z, Float:length = 0.0, Float:offsetX = 0.0, Float:offsetY = 0.0, Float:offsetZ = 0.0, A3D_HIT:holder = A3D_HIT_MAP, holderid = 0);

/**
 * @brief      Let go of what a hinge or a rope holds.
 *
 * @param      jointid   Joint to destroy.
 *
 * @return     - `true` it was destroyed
 *             - `false` `jointid` is not a joint
 */
native bool:A3D_DestroyJoint(Joint:jointid);

/**
 * @brief      Whether a joint exists. It goes with either end: the object it holds, or the object, player,
 *             vehicle or actor that holds it.
 *
 * @param      jointid   Joint to check.
 *
 * @return     - `true` it exists
 *             - `false` it does not
 */
native bool:A3D_IsValidJoint(Joint:jointid);

/**
 * @brief      The hinge a moving physics object hangs on, such as that of the door a player looks at.
 *
 * @param      physicid  Physics object to read.
 *
 * @return     - the id of the joint
 *             - `INVALID_JOINT_ID` it hangs on none, or `physicid` is not a physics object
 */
native Joint:A3D_GetHinge(Physic:physicid);

/**
 * @brief      Set how much a joint holds before it breaks.
 *
 * A mass of 100 kilograms at rest takes 981 newtons under a gravity of `9.81`, half as much again while it
 * is wound up, up to three times that as it swings and more when it is caught in a fall or hit.
 * `A3D_OnJointBroken` is called when the joint breaks.
 *
 * @param      jointid   Joint to change.
 * @param      force     Newtons it holds, or `0.0` for any, as it starts.
 *
 * @return     - `true` it was set
 *             - `false` `jointid` is not a joint, or `force` is negative
 */
native bool:A3D_SetJointStrength(Joint:jointid, Float:force);

/**
 * @brief      How far a hinge is turned.
 *
 * @param      jointid   Hinge to read.
 *
 * @return     - the angle in degrees, `0.0` closed and positive to the left about an axis that points up
 *             - `0.0` `jointid` is not a hinge
 */
native Float:A3D_GetHingeAngle(Joint:jointid);

/**
 * @brief      Turn a hinge to an angle and hold it there, as a motor does.
 *
 * It is as strong as it takes to turn the object. Light objects are pushed out of the way, and a player, a
 * vehicle or a wall stops it until the way is clear. `A3D_OnMoved` is called when it arrives, and
 * `A3D_LockHinge` lets go of it with `false`.
 *
 * @param      jointid   Hinge to turn.
 * @param      angle     Angle to turn to, in degrees, within the limits of the hinge.
 * @param      speed     Speed in degrees per second.
 *
 * @return     - the milliseconds it takes with nothing in the way
 *             - `0` it is there already, `jointid` is not a hinge, or `speed` is not above zero
 */
native A3D_TurnHinge(Joint:jointid, Float:angle, Float:speed);

/**
 * @brief      Lock a hinge, or let it turn again.
 *
 * One that closes by itself, such as a door, locks once it has closed. Any other stays how it is turned.
 *
 * @param      jointid   Hinge to change.
 * @param      locked    Whether it is locked.
 *
 * @return     - `true` it was set
 *             - `false` `jointid` is not a hinge
 */
native bool:A3D_LockHinge(Joint:jointid, bool:locked = true);

/**
 * @brief      Whether a hinge is locked, by `A3D_LockHinge` or where `A3D_TurnHinge` took it.
 *
 * @param      jointid   Hinge to check.
 *
 * @return     - `true` it is locked
 *             - `false` it is not, or `jointid` is not a hinge
 */
native bool:A3D_IsHingeLocked(Joint:jointid);

/**
 * @brief      Set how far a hinge turns.
 *
 * @param      jointid   Hinge to change.
 * @param      lowest    As far as it turns one way, in degrees from `-180.0` to `0.0`.
 * @param      highest   As far as it turns the other way, in degrees from `0.0` to `180.0`.
 * @param      bounce    Share of its speed it comes back with, from `0.0` to `1.0`. Starts at `0.0`, and at
 *                       `0.2` on a door.
 *
 * @return     - `true` it was set
 *             - `false` `jointid` is not a hinge, or a number is out of range
 */
native bool:A3D_SetHingeLimits(Joint:jointid, Float:lowest, Float:highest, Float:bounce = 0.2);

/**
 * @brief      Have a hinge close by itself.
 *
 * It swings past closed and back until the air takes its speed, as much as `A3D_SetDamping` says. The
 * doors of the game have `1.0` there. A locked hinge stays closed the first time it gets there.
 *
 * @param      jointid   Hinge to change.
 * @param      strength  How hard it is pulled closed, in degrees per second squared, or `0.0` for not at
 *                       all. The last 17 degrees pull less and less. A door of the game has `86.0`.
 * @param      speed     How fast the pull closes it, in degrees per second. A door of the game has `57.0`.
 *
 * @return     - `true` it was set
 *             - `false` `jointid` is not a hinge, or a number is negative
 */
native bool:A3D_SetHingePull(Joint:jointid, Float:strength, Float:speed);

/**
 * @brief      Change the length of a rope at once, or wind it in or out.
 *
 * It is as strong as it takes to lift the object, and gets to its speed and loses it by five metres per
 * second each second, so a load does not hop when it stops. `A3D_OnMoved` is called when a rope that
 * winds has the length.
 *
 * @param      jointid   Rope to change.
 * @param      length    Length to go to, in metres.
 * @param      speed     Speed in metres per second, or `0.0` for at once.
 *
 * @return     - the milliseconds it takes
 *             - `0` it has the length at once, `jointid` is not a rope, or a number is out of range
 */
native A3D_SetRopeLength(Joint:jointid, Float:length, Float:speed = 0.0);

/**
 * @brief      The length of a rope.
 *
 * @param      jointid   Rope to read.
 *
 * @return     - the length in metres
 *             - `0.0` `jointid` is not a rope
 */
native Float:A3D_GetRopeLength(Joint:jointid);

/**
 * @brief      Keep a number on a physics object, such as the item it stands for.
 *
 * @param      physicid  Physics object to change.
 * @param      slot      Slot of the number, from `0` to `7`, or an `A3D_EXTRA_KEY`.
 * @param      value     Number to keep.
 *
 * @return     - `true` the number was kept
 *             - `false` `physicid` is not a physics object, or `slot` is out of range
 */
native bool:A3D_SetExtra(Physic:physicid, slot, value);

/**
 * @brief      Read a number kept on a physics object with `A3D_SetExtra`.
 *
 * @param      physicid  Physics object to read.
 * @param      slot      Slot of the number, from `0` to `7`, or an `A3D_EXTRA_KEY`.
 *
 * @return     - the number, `0` when none was kept
 *             - `0` `physicid` is not a physics object, or `slot` is out of range
 */
native A3D_GetExtra(Physic:physicid, slot);

/**
 * @brief      Whether a physics object keeps a number in a slot: always for
 *             the slots `0` to `7`, and for a key once it was set.
 *
 * @param      physicid  Physics object to read.
 * @param      slot      Slot of the number, from `0` to `7`, or an `A3D_EXTRA_KEY`.
 */
native bool:A3D_HasExtra(Physic:physicid, slot);

/**
 * @brief      Forget a number kept on a physics object: a key goes, and a slot
 *             from `0` to `7` goes back to `0`.
 *
 * @param      physicid  Physics object to change.
 * @param      slot      Slot of the number, from `0` to `7`, or an `A3D_EXTRA_KEY`.
 *
 * @return     - `true` it was forgotten
 *             - `false` `physicid` is not a physics object, or it kept no such key
 */
native bool:A3D_RemoveExtra(Physic:physicid, slot);

/**
 * @brief      What the component has done since the server started.
 *
 * @param      active        Bodies awake now: moving physics objects, zones, and the vehicles and
 *                           actors in motion. Players are not counted.
 * @param      updates       Object updates sent to players.
 * @param      milliseconds  Time spent simulating and sending updates.
 *
 * @return     - `true` the numbers were written
 */
native bool:A3D_GetStats(&active, &updates, &Float:milliseconds);

/**
 * @brief      Find the first thing a segment between two points hits.
 *
 * The map is hit from both sides of its surfaces, since the collision of the game is one sided.
 * Zones are never hit, players only on foot, and a segment that starts inside a box, a sphere, a
 * player or a vehicle leaves it unseen.
 *
 * @param      startX      Start of the segment on the X axis.
 * @param      startY      Start on the Y axis.
 * @param      startZ      Start on the Z axis.
 * @param      endX        End of the segment on the X axis.
 * @param      endY        End on the Y axis.
 * @param      endZ        End on the Z axis.
 * @param      x           Point hit on the X axis.
 * @param      y           Point hit on the Y axis.
 * @param      z           Point hit on the Z axis.
 * @param      type        What was hit.
 * @param      hitid       Model of the map object, or the physics object, static object, player,
 *                         vehicle or actor hit.
 * @param      material    Surface of the game hit, see `A3D_GetMaterialName`.
 * @param      worldid     Virtual world to look in, or `-1` for every world.
 * @param      flags       What the segment may hit.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 * @param      through     Surfaces the segment passes, such as `A3D_MATERIAL_SHOOT_THROUGH` for a
 *                         shot.
 *
 * @return     - `true` something was hit
 *             - `false` the segment is clear
 */
native bool:A3D_RayCast(Float:startX, Float:startY, Float:startZ, Float:endX, Float:endY, Float:endZ, &Float:x, &Float:y, &Float:z, &A3D_HIT:type = A3D_HIT_MAP, &hitid = 0, &material = 0, worldid = -1, A3D_COLLIDE:flags = A3D_COLLIDE_ALL, interiorid = -1, A3D_MATERIAL:through = A3D_MATERIAL:0);

/**
 * @brief      Find the first thing a segment hits, and the direction its surface faces there.
 *
 * The normal points towards the start of the segment. A flat floor gives `0.0`, `0.0`, `1.0`.
 *
 * @param      startX      Start of the segment on the X axis.
 * @param      startY      Start on the Y axis.
 * @param      startZ      Start on the Z axis.
 * @param      endX        End of the segment on the X axis.
 * @param      endY        End on the Y axis.
 * @param      endZ        End on the Z axis.
 * @param      x           Point hit on the X axis.
 * @param      y           Point hit on the Y axis.
 * @param      z           Point hit on the Z axis.
 * @param      normalX     Normal of the surface on the X axis.
 * @param      normalY     Normal on the Y axis.
 * @param      normalZ     Normal on the Z axis.
 * @param      type        What was hit.
 * @param      hitid       Model of the map object, or the physics object, static object, player,
 *                         vehicle or actor hit.
 * @param      material    Surface of the game hit, see `A3D_GetMaterialName`.
 * @param      worldid     Virtual world to look in, or `-1` for every world.
 * @param      flags       What the segment may hit.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 * @param      through     Surfaces the segment passes, such as `A3D_MATERIAL_SHOOT_THROUGH` for a
 *                         shot.
 *
 * @return     - `true` something was hit
 *             - `false` the segment is clear
 */
native bool:A3D_RayCastNormal(Float:startX, Float:startY, Float:startZ, Float:endX, Float:endY, Float:endZ, &Float:x, &Float:y, &Float:z, &Float:normalX, &Float:normalY, &Float:normalZ, &A3D_HIT:type = A3D_HIT_MAP, &hitid = 0, &material = 0, worldid = -1, A3D_COLLIDE:flags = A3D_COLLIDE_ALL, interiorid = -1, A3D_MATERIAL:through = A3D_MATERIAL:0);

/**
 * @brief      Find everything a segment hits, nearest first.
 *
 * A model the segment goes through is hit where it enters and where it leaves.
 *
 * @param      startX      Start of the segment on the X axis.
 * @param      startY      Start on the Y axis.
 * @param      startZ      Start on the Z axis.
 * @param      endX        End of the segment on the X axis.
 * @param      endY        End on the Y axis.
 * @param      endZ        End on the Z axis.
 * @param      x           Points hit on the X axis.
 * @param      y           Points hit on the Y axis.
 * @param      z           Points hit on the Z axis.
 * @param      types       What each point hit.
 * @param      hitids      What each point hit, as the `hitid` of `A3D_RayCast`.
 * @param      materials   Surface of the game at each point.
 * @param      size        Room in each array.
 * @param      worldid     Virtual world to look in, or `-1` for every world.
 * @param      flags       What the segment may hit.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - the number of points written
 */
native A3D_RayCastAll(Float:startX, Float:startY, Float:startZ, Float:endX, Float:endY, Float:endZ, Float:x[], Float:y[], Float:z[], A3D_HIT:types[], hitids[], materials[], size = sizeof (x), worldid = -1, A3D_COLLIDE:flags = A3D_COLLIDE_ALL, interiorid = -1);

/**
 * @brief      Whether nothing stands between two points.
 *
 * Stops at the first thing found, so it is cheaper than `A3D_RayCast`.
 *
 * @param      x1          First point on the X axis.
 * @param      y1          First point on the Y axis.
 * @param      z1          First point on the Z axis.
 * @param      x2          Second point on the X axis.
 * @param      y2          Second point on the Y axis.
 * @param      z2          Second point on the Z axis.
 * @param      worldid     Virtual world to look in, or `-1` for every world.
 * @param      flags       What blocks the sight, the map and static objects by default.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 * @param      through     Surfaces the sight passes, such as `A3D_MATERIAL_SEE_THROUGH` for glass
 *                         and fences.
 *
 * @return     - `true` the points see each other
 *             - `false` something stands between them
 */
native bool:A3D_IsLineOfSight(Float:x1, Float:y1, Float:z1, Float:x2, Float:y2, Float:z2, worldid = -1, A3D_COLLIDE:flags = A3D_COLLIDE_MAP | A3D_COLLIDE_STATIC, interiorid = -1, A3D_MATERIAL:through = A3D_MATERIAL:0);

/**
 * @brief      Find the ground under a point.
 *
 * Looks down from the point, so under a bridge or inside a building it finds the floor below and
 * not the roof above.
 *
 * @param      x           Point on the X axis.
 * @param      y           Point on the Y axis.
 * @param      z           Point on the Z axis, where the search starts.
 * @param      groundZ     Height of the ground.
 * @param      worldid     Virtual world to look in, or `-1` for every world.
 * @param      flags       What counts as ground, the map and static objects by default.
 * @param      depth       How far down to look.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - `true` the ground was found
 *             - `false` nothing lies below within `depth`
 */
native bool:A3D_FindGround(Float:x, Float:y, Float:z, &Float:groundZ, worldid = -1, A3D_COLLIDE:flags = A3D_COLLIDE_MAP | A3D_COLLIDE_STATIC, Float:depth = 1000.0, interiorid = -1);

/**
 * @brief      Move a sphere along a segment and find where it first touches something.
 *
 * Like `A3D_RayCast` for something with a size: a camera that must not enter walls, or a spot
 * where a thrown object would stop.
 *
 * @param      radius      Radius of the sphere.
 * @param      startX      Start of its centre on the X axis.
 * @param      startY      Start on the Y axis.
 * @param      startZ      Start on the Z axis.
 * @param      endX        End of its centre on the X axis.
 * @param      endY        End on the Y axis.
 * @param      endZ        End on the Z axis.
 * @param      x           Centre where it stops on the X axis, or the end when nothing is touched.
 * @param      y           Centre on the Y axis.
 * @param      z           Centre on the Z axis.
 * @param      type        What it touched.
 * @param      hitid       Model of the map object, or the physics object, static object, player,
 *                         vehicle or actor touched.
 * @param      material    Surface of the game touched, see `A3D_GetMaterialName`.
 * @param      worldid     Virtual world to look in, or `-1` for every world.
 * @param      flags       What the sphere may touch.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - `true` the sphere touched something
 *             - `false` it reached the end, or the radius is not positive
 */
native bool:A3D_SweepSphere(Float:radius, Float:startX, Float:startY, Float:startZ, Float:endX, Float:endY, Float:endZ, &Float:x, &Float:y, &Float:z, &A3D_HIT:type = A3D_HIT_MAP, &hitid = 0, &material = 0, worldid = -1, A3D_COLLIDE:flags = A3D_COLLIDE_ALL, interiorid = -1);

/**
 * @brief      Move a model, as the game draws it, along a segment and find where it first touches
 *             something, such as an item lowered until it rests on a table or the ground.
 *
 * The model is the convex hull of what its model file draws, turned by the rotation, and it does
 * not touch water. One that starts inside something stops where it starts. Something it only
 * touches without being in its way, such as a wall it slides down or a floor it rises from, does
 * not stop it.
 *
 * @param      modelid     Model to move, custom models included.
 * @param      startX      Start of its position on the X axis.
 * @param      startY      Start on the Y axis.
 * @param      startZ      Start on the Z axis.
 * @param      endX        End of its position on the X axis.
 * @param      endY        End on the Y axis.
 * @param      endZ        End on the Z axis.
 * @param      rx          Rotation of the model on the X axis.
 * @param      ry          Rotation of the model on the Y axis.
 * @param      rz          Rotation of the model on the Z axis.
 * @param      x           Position where it stops on the X axis, or the end when nothing is touched.
 * @param      y           Position on the Y axis.
 * @param      z           Position on the Z axis.
 * @param      type        What it touched.
 * @param      hitid       Model of the map object, or the physics object, static object, player,
 *                         vehicle or actor touched.
 * @param      material    Surface of the game touched, see `A3D_GetMaterialName`.
 * @param      worldid     Virtual world to look in, or `-1` for every world.
 * @param      flags       What the model may touch.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - `true` the model touched something
 *             - `false` it reached the end, the database does not know how the model is drawn, or
 *               the rotation is not finite
 */
native bool:A3D_SweepModel(modelid, Float:startX, Float:startY, Float:startZ, Float:endX, Float:endY, Float:endZ, Float:rx, Float:ry, Float:rz, &Float:x, &Float:y, &Float:z, &A3D_HIT:type = A3D_HIT_MAP, &hitid = 0, &material = 0, worldid = -1, A3D_COLLIDE:flags = A3D_COLLIDE_ALL, interiorid = -1);

/**
 * @brief      Lower a model from a place until it rests on what lies under it, and give where and
 *             how it rests, to put an object down on the ground, a table or a pile.
 *
 * The model comes down as it is drawn, as with `A3D_SweepModel`, so whatever part of it meets
 * something first holds it. With `align` it first leans with the surface under the place, its
 * rotation turned as it would stand on level ground. A model that already touches something where
 * it starts rests with its lowest point on the surface under the place instead. Water is not
 * ground: the model rests on what lies under it.
 *
 * @param      modelid     Model to put down, custom models included.
 * @param      x           Where it starts on the X axis.
 * @param      y           Where it starts on the Y axis.
 * @param      z           Where it starts on the Z axis, over where it is to rest.
 * @param      rx          Rotation of the model on level ground on the X axis.
 * @param      ry          Rotation on the Y axis.
 * @param      rz          Rotation on the Z axis.
 * @param      restX       Position where it rests on the X axis.
 * @param      restY       Position on the Y axis.
 * @param      restZ       Position on the Z axis.
 * @param      restRX      Rotation it rests with on the X axis.
 * @param      restRY      Rotation on the Y axis.
 * @param      restRZ      Rotation on the Z axis.
 * @param      normalX     Normal of the surface under the place on the X axis.
 * @param      normalY     Normal on the Y axis.
 * @param      normalZ     Normal on the Z axis.
 * @param      type        What it rests on.
 * @param      hitid       Model of the map object, or the physics object, static object, player,
 *                         vehicle or actor it rests on.
 * @param      material    Surface of the game it rests on, see `A3D_GetMaterialName`.
 * @param      align       Whether it leans with the surface.
 * @param      depth       How far under `z` it may come down.
 * @param      worldid     Virtual world to look in, or `-1` for every world.
 * @param      flags       What it may rest on.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - `true` it rests
 *             - `false` nothing lies under it within `depth`, the database does not know how the
 *               model is drawn, or a value is not finite
 */
native bool:A3D_RestModel(modelid, Float:x, Float:y, Float:z, Float:rx, Float:ry, Float:rz, &Float:restX, &Float:restY, &Float:restZ, &Float:restRX = 0.0, &Float:restRY = 0.0, &Float:restRZ = 0.0, &Float:normalX = 0.0, &Float:normalY = 0.0, &Float:normalZ = 0.0, &A3D_HIT:type = A3D_HIT_MAP, &hitid = 0, &material = 0, bool:align = true, Float:depth = 10.0, worldid = -1, A3D_COLLIDE:flags = A3D_COLLIDE_ALL, interiorid = -1);

/**
 * @brief      Carry a model level from a place towards another and put it down there, to set an
 *             object down in front of a player or an NPC.
 *
 * The model goes from `x`, `y`, `z` towards `toX`, `toY` at the height `z`, as it is drawn, and
 * stops at the first wall, table or crate in its way. From there it comes down and rests as with
 * `A3D_RestModel`. One slanted sweep to the floor would stop in midair at a wall, and a ray has no
 * width, so the two moves keep the model out of what stands in front of it.
 *
 * Where it would hang from an edge or stay on a slope of more than 45 degrees, it comes back until
 * the ground is right under it, or goes up to half a metre behind where it started when there is no
 * room there either. When that does not help, it rests where it stopped.
 *
 * @param      modelid     Model to put down, custom models included.
 * @param      x           Where it starts on the X axis, such as the player's position.
 * @param      y           Where it starts on the Y axis.
 * @param      z           Height it is carried at, such as the player's hands.
 * @param      toX         Where it is carried to on the X axis.
 * @param      toY         Where it is carried to on the Y axis.
 * @param      rx          Rotation of the model on level ground on the X axis.
 * @param      ry          Rotation on the Y axis.
 * @param      rz          Rotation on the Z axis.
 * @param      restX       Position where it rests on the X axis, or where it was carried to when
 *                         it found nothing under it.
 * @param      restY       Position on the Y axis.
 * @param      restZ       Position on the Z axis.
 * @param      restRX      Rotation it rests with on the X axis.
 * @param      restRY      Rotation on the Y axis.
 * @param      restRZ      Rotation on the Z axis.
 * @param      normalX     Normal of the surface under it on the X axis.
 * @param      normalY     Normal on the Y axis.
 * @param      normalZ     Normal on the Z axis.
 * @param      type        What it rests on.
 * @param      hitid       Model of the map object, or the physics object, static object, player,
 *                         vehicle or actor it rests on.
 * @param      material    Surface of the game it rests on, see `A3D_GetMaterialName`.
 * @param      align       Whether it leans with the surface.
 * @param      depth       How far under `z` it may come down.
 * @param      worldid     Virtual world to look in, or `-1` for every world.
 * @param      flags       What stops it and what it may rest on.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - `true` it rests
 *             - `false` nothing lies under where it was carried to within `depth`, the database
 *               does not know how the model is drawn, or a value is not finite
 */
native bool:A3D_PutDownModel(modelid, Float:x, Float:y, Float:z, Float:toX, Float:toY, Float:rx, Float:ry, Float:rz, &Float:restX, &Float:restY, &Float:restZ, &Float:restRX = 0.0, &Float:restRY = 0.0, &Float:restRZ = 0.0, &Float:normalX = 0.0, &Float:normalY = 0.0, &Float:normalZ = 0.0, &A3D_HIT:type = A3D_HIT_MAP, &hitid = 0, &material = 0, bool:align = true, Float:depth = 10.0, worldid = -1, A3D_COLLIDE:flags = A3D_COLLIDE_ALL, interiorid = -1);

/**
 * @brief      Find everything a sphere overlaps.
 *
 * @param      x           Centre on the X axis.
 * @param      y           Centre on the Y axis.
 * @param      z           Centre on the Z axis.
 * @param      radius      Radius of the sphere.
 * @param      types       What each thing found is.
 * @param      hitids      What each thing found is, as the `hitid` of `A3D_RayCast`.
 * @param      size        Room in each array.
 * @param      worldid     Virtual world to look in, or `-1` for every world.
 * @param      flags       What may be found.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - the number of things written
 */
native A3D_OverlapSphere(Float:x, Float:y, Float:z, Float:radius, A3D_HIT:types[], hitids[], size = sizeof (hitids), worldid = -1, A3D_COLLIDE:flags = A3D_COLLIDE_ALL, interiorid = -1);

/**
 * @brief      Find everything a box overlaps, such as the room a vehicle or an object needs.
 *
 * @param      sizeX       Size on the X axis.
 * @param      sizeY       Size on the Y axis.
 * @param      sizeZ       Size on the Z axis.
 * @param      x           Centre on the X axis.
 * @param      y           Centre on the Y axis.
 * @param      z           Centre on the Z axis.
 * @param      rx          Rotation on the X axis.
 * @param      ry          Rotation on the Y axis.
 * @param      rz          Rotation on the Z axis.
 * @param      types       What each thing found is.
 * @param      hitids      What each thing found is, as the `hitid` of `A3D_RayCast`.
 * @param      size        Room in each array.
 * @param      worldid     Virtual world to look in, or `-1` for every world.
 * @param      flags       What may be found.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - the number of things written
 */
native A3D_OverlapBox(Float:sizeX, Float:sizeY, Float:sizeZ, Float:x, Float:y, Float:z, Float:rx, Float:ry, Float:rz, A3D_HIT:types[], hitids[], size = sizeof (hitids), worldid = -1, A3D_COLLIDE:flags = A3D_COLLIDE_ALL, interiorid = -1);

/**
 * @brief      Find everything a model would overlap at a position, such as before placing an object.
 *
 * The model counts as the shape it moves with: the shape `models.json` gives it, or the convex
 * hull of its collision, which covers the gaps of a hollow model.
 *
 * @param      modelid     Model to place.
 * @param      x           Position on the X axis.
 * @param      y           Position on the Y axis.
 * @param      z           Position on the Z axis.
 * @param      rx          Rotation on the X axis.
 * @param      ry          Rotation on the Y axis.
 * @param      rz          Rotation on the Z axis.
 * @param      types       What each thing found is.
 * @param      hitids      What each thing found is, as the `hitid` of `A3D_RayCast`.
 * @param      size        Room in each array.
 * @param      worldid     Virtual world to look in, or `-1` for every world.
 * @param      flags       What may be found.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - the number of things written
 *             - `0` the model has no collision and no shape in `models.json`
 */
native A3D_OverlapModel(modelid, Float:x, Float:y, Float:z, Float:rx, Float:ry, Float:rz, A3D_HIT:types[], hitids[], size = sizeof (hitids), worldid = -1, A3D_COLLIDE:flags = A3D_COLLIDE_ALL, interiorid = -1);

/**
 * @brief      Whether a model would touch anything at a position.
 *
 * Stops at the first thing found, so it is cheaper than `A3D_OverlapModel`. The model counts as
 * the shape it moves with, like in `A3D_OverlapModel`.
 *
 * @param      modelid     Model to place.
 * @param      x           Position on the X axis.
 * @param      y           Position on the Y axis.
 * @param      z           Position on the Z axis.
 * @param      rx          Rotation on the X axis.
 * @param      ry          Rotation on the Y axis.
 * @param      rz          Rotation on the Z axis.
 * @param      worldid     Virtual world to look in, or `-1` for every world.
 * @param      flags       What may be touched.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - `true` it would touch something
 *             - `false` the place is free, or the model has no collision and no shape in
 *               `models.json`
 */
native bool:A3D_IsModelColliding(modelid, Float:x, Float:y, Float:z, Float:rx = 0.0, Float:ry = 0.0, Float:rz = 0.0, worldid = -1, A3D_COLLIDE:flags = A3D_COLLIDE_ALL, interiorid = -1);

/**
 * @brief      Find the players within a distance of a point, nearest first.
 *
 * Players who are not spawned, are dead or spectate are left out.
 *
 * @param      x           Centre on the X axis.
 * @param      y           Centre on the Y axis.
 * @param      z           Centre on the Z axis.
 * @param      radius      Distance from the centre.
 * @param      players     The players found.
 * @param      size        Room in `players`.
 * @param      worldid     Virtual world of the players, or `-1` for any.
 * @param      interiorid  Interior of the players, or `-1` for any.
 * @param      sight       Whether the centre must see it, with the map and static objects in the
 *                         way.
 *
 * @return     - the number of players written
 */
native A3D_GetPlayersInSphere(Float:x, Float:y, Float:z, Float:radius, players[], size = sizeof (players), worldid = -1, interiorid = -1, bool:sight = false);

/**
 * @brief      Find the players inside a cone, such as the view of a guard or the spread of a
 *             shotgun, nearest first.
 *
 * A player is measured at the height of the chest. With `sight`, a player behind the map or a
 * static object is left out.
 *
 * @param      x           Apex of the cone on the X axis.
 * @param      y           Apex on the Y axis.
 * @param      z           Apex on the Z axis.
 * @param      directionX  Direction of the cone on the X axis.
 * @param      directionY  Direction on the Y axis.
 * @param      directionZ  Direction on the Z axis.
 * @param      angle       Angle between the direction and the side of the cone, in degrees.
 * @param      range       Length of the cone.
 * @param      players     The players found.
 * @param      size        Room in `players`.
 * @param      worldid     Virtual world of the players, or `-1` for any.
 * @param      interiorid  Interior of the players, or `-1` for any.
 * @param      sight       Whether the apex must see the player.
 * @param      exceptid    A player to leave out, such as the one who looks.
 *
 * @return     - the number of players written
 */
native A3D_GetPlayersInCone(Float:x, Float:y, Float:z, Float:directionX, Float:directionY, Float:directionZ, Float:angle, Float:range, players[], size = sizeof (players), worldid = -1, interiorid = -1, bool:sight = false, exceptid = INVALID_PLAYER_ID);

/**
 * @brief      Find the vehicles within a distance of a point, nearest first.
 *
 * It looks only at the vehicles whose bodies stand near the point, and at those made since the last
 * step of the simulation, a sixtieth of a second. A vehicle a script moved from afar since that step
 * is found from the next one.
 *
 * @param      x           Centre on the X axis.
 * @param      y           Centre on the Y axis.
 * @param      z           Centre on the Z axis.
 * @param      radius      Distance from the centre.
 * @param      vehicles    The vehicles found.
 * @param      size        Room in `vehicles`.
 * @param      worldid     Virtual world of the vehicles, or `-1` for any.
 * @param      interiorid  Interior of the vehicles, or `-1` for any.
 * @param      sight       Whether the centre must see it, with the map and static objects in the
 *                         way.
 *
 * @return     - the number of vehicles written
 */
native A3D_GetVehiclesInSphere(Float:x, Float:y, Float:z, Float:radius, vehicles[], size = sizeof (vehicles), worldid = -1, interiorid = -1, bool:sight = false);

/**
 * @brief      Find the actors within a distance of a point, nearest first.
 *
 * @param      x        Centre on the X axis.
 * @param      y        Centre on the Y axis.
 * @param      z        Centre on the Z axis.
 * @param      radius   Distance from the centre.
 * @param      actors   The actors found.
 * @param      size     Room in `actors`.
 * @param      worldid  Virtual world of the actors, or `-1` for any.
 * @param      sight    Whether the centre must see them, with the map and static objects in the way.
 *
 * @return     - the number of actors written
 */
native A3D_GetActorsInSphere(Float:x, Float:y, Float:z, Float:radius, actors[], size = sizeof (actors), worldid = -1, bool:sight = false);

/**
 * @brief      Find the actors inside a cone, such as the view of a guard, nearest first.
 *
 * An actor is measured at the height of the chest.
 *
 * @param      x           Apex of the cone on the X axis.
 * @param      y           Apex on the Y axis.
 * @param      z           Apex on the Z axis.
 * @param      directionX  Direction of the cone on the X axis.
 * @param      directionY  Direction on the Y axis.
 * @param      directionZ  Direction on the Z axis.
 * @param      angle       Angle between the direction and the side of the cone, in degrees.
 * @param      range       Length of the cone.
 * @param      actors      The actors found.
 * @param      size        Room in `actors`.
 * @param      worldid     Virtual world of the actors, or `-1` for any.
 * @param      sight       Whether the apex must see them, with the map and static objects in the
 *                         way.
 *
 * @return     - the number of actors written
 */
native A3D_GetActorsInCone(Float:x, Float:y, Float:z, Float:directionX, Float:directionY, Float:directionZ, Float:angle, Float:range, actors[], size = sizeof (actors), worldid = -1, bool:sight = false);

/**
 * @brief      Push the moving physics objects around a point away from it.
 *
 * The push is `force` at the centre and fades to nothing at `radius`. It also turns them, their top
 * away from the point, as an explosion of the game does. Objects behind a wall are pushed too.
 *
 * @param      x           Centre on the X axis.
 * @param      y           Centre on the Y axis.
 * @param      z           Centre on the Z axis.
 * @param      radius      Distance the explosion reaches.
 * @param      force       Impulse at the centre, in kilograms times metres per second.
 * @param      worldid     Virtual world of the explosion, or `-1` for every world.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - the number of objects pushed
 */
native A3D_CreateExplosion(Float:x, Float:y, Float:z, Float:radius, Float:force, worldid = -1, interiorid = -1);

/**
 * @brief      Find what a player looks at, from their camera.
 *
 * Reads the camera the client last sent. The player and the vehicle they are in are never hit.
 *
 * @param      playerid  Player who looks.
 * @param      x         Point looked at on the X axis.
 * @param      y         Point looked at on the Y axis.
 * @param      z         Point looked at on the Z axis.
 * @param      type      What is looked at.
 * @param      hitid     Model of the map object, or the physics object, static object, player,
 *                       vehicle or actor looked at.
 * @param      material  Surface of the game looked at, see `A3D_GetMaterialName`.
 * @param      range     How far to look.
 * @param      flags     What may be looked at.
 *
 * @return     - `true` something is looked at within `range`
 *             - `false` nothing, or the player is not connected or sent no camera yet
 */
native bool:A3D_GetPlayerTarget(playerid, &Float:x, &Float:y, &Float:z, &A3D_HIT:type = A3D_HIT_MAP, &hitid = 0, &material = 0, Float:range = 100.0, A3D_COLLIDE:flags = A3D_COLLIDE_ALL);

/**
 * @brief      Whether a point lies inside the collision of the map, such as a player who fell under
 *             the ground or into a closed model.
 *
 * The surface above the point must be seen from behind and no floor below it seen from above. So a
 * point under a bridge, a roof or the floor of an interior placed in the sky is in the open. A
 * point in a box or a sphere of the map is inside.
 *
 * @param      x           Point on the X axis.
 * @param      y           Point on the Y axis.
 * @param      z           Point on the Z axis.
 * @param      depth       How far under the surface above it the point lies, `0.0` in a box or a
 *                         sphere.
 * @param      worldid     Virtual world, for the map objects removed in it, or `-1` for every world.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - `true` the point is inside the map
 *             - `false` it is in the open
 */
native bool:A3D_IsPointInsideMap(Float:x, Float:y, Float:z, &Float:depth = 0.0, worldid = -1, interiorid = -1);

/**
 * @brief      Find a random spot on the ground around a point where something fits, such as a spawn
 *             or a dropped item.
 *
 * The spot lies on ground that faces up within 45 degrees, out of the water, with room for a sphere
 * of `clearance` resting on it, free of the map and of every kind of body.
 *
 * @param      x           Centre on the X axis.
 * @param      y           Centre on the Y axis.
 * @param      z           Centre on the Z axis.
 * @param      radius      Distance from the centre to look within.
 * @param      spotX       Spot found on the X axis.
 * @param      spotY       Spot found on the Y axis.
 * @param      spotZ       Height of the ground at the spot.
 * @param      height      How far above and below `z` the ground is looked for. Inside a building it
 *                         must stay under the ceiling.
 * @param      clearance   Radius of the room needed.
 * @param      worldid     Virtual world to look in, or `-1` for every world.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - `true` a spot was found
 *             - `false` none of 16 tries found one
 */
native bool:A3D_FindRandomPoint(Float:x, Float:y, Float:z, Float:radius, &Float:spotX, &Float:spotY, &Float:spotZ, Float:height = 5.0, Float:clearance = 0.5, worldid = -1, interiorid = -1);

/**
 * @brief      Follow something thrown, such as a grenade, and find where it first lands.
 *
 * The path is the curve of the throw under `gravity`, without air resistance. With a `radius`, a
 * sphere of that size is followed and the point is its centre when it touches. Start outside the
 * thrower, or leave `A3D_COLLIDE_PLAYERS` out of `flags`.
 *
 * @param      x           Start on the X axis.
 * @param      y           Start on the Y axis.
 * @param      z           Start on the Z axis.
 * @param      vx          Speed on the X axis, in metres per second.
 * @param      vy          Speed on the Y axis.
 * @param      vz          Speed on the Z axis.
 * @param      hitX        Point where it lands on the X axis.
 * @param      hitY        Point on the Y axis.
 * @param      hitZ        Point on the Z axis.
 * @param      time        Seconds it flies.
 * @param      type        What it lands on.
 * @param      hitid       Model of the map object, or the physics object, static object, player,
 *                         vehicle or actor.
 * @param      material    Surface of the game it lands on.
 * @param      radius      Radius of what is thrown, or `0.0` for a point.
 * @param      gravity     Gravity in metres per second squared, or `-1.0` for that of `3dandreas.gravity`.
 * @param      duration    Longest flight followed, in seconds, `600.0` at most.
 * @param      worldid     Virtual world to look in, or `-1` for every world.
 * @param      flags       What it may land on.
 * @param      interiorid  Interior it applies to, or `-1` for every interior.
 *
 * @return     - `true` it lands within `duration`
 *             - `false` it flies on, or falls below `3dandreas.floor`
 */
native bool:A3D_PredictTrajectory(Float:x, Float:y, Float:z, Float:vx, Float:vy, Float:vz, &Float:hitX, &Float:hitY, &Float:hitZ, &Float:time = 0.0, &A3D_HIT:type = A3D_HIT_MAP, &hitid = 0, &material = 0, Float:radius = 0.0, Float:gravity = -1.0, Float:duration = 10.0, worldid = -1, A3D_COLLIDE:flags = A3D_COLLIDE_ALL, interiorid = -1);

/**
 * @brief      Find where a point of the world shows on the screen of a player.
 *
 * A point beside the screen gets coordinates beyond it.
 *
 * @param      playerid  Player whose screen it is.
 * @param      x         Point on the X axis.
 * @param      y         Point on the Y axis.
 * @param      z         Point on the Z axis.
 * @param      screenX   Where it shows across the screen.
 * @param      screenY   Where it shows down the screen.
 *
 * @return     - `true` the point lies in front of the camera
 *             - `false` it lies behind it, or the player sent no camera yet
 */
native bool:A3D_WorldToScreen(playerid, Float:x, Float:y, Float:z, &Float:screenX, &Float:screenY);

/**
 * @brief      Find the direction a point of the screen of a player looks into, from the position of
 *             their camera.
 *
 * @param      playerid    Player whose screen it is.
 * @param      screenX     Point across the screen.
 * @param      screenY     Point down the screen.
 * @param      directionX  Direction on the X axis, one metre long.
 * @param      directionY  Direction on the Y axis.
 * @param      directionZ  Direction on the Z axis.
 *
 * @return     - `true` the direction was written
 *             - `false` the player sent no camera yet
 */
native bool:A3D_ScreenToWorld(playerid, Float:screenX, Float:screenY, &Float:directionX, &Float:directionY, &Float:directionZ);

/**
 * @brief      Find what a point of the screen of a player shows, such as the place they clicked on a
 *             grid of text draws.
 *
 * The player and the vehicle they are in are never hit.
 *
 * @param      playerid  Player whose screen it is.
 * @param      screenX   Point across the screen.
 * @param      screenY   Point down the screen.
 * @param      x         Point shown on the X axis.
 * @param      y         Point shown on the Y axis.
 * @param      z         Point shown on the Z axis.
 * @param      type      What it shows.
 * @param      hitid     Model of the map object, or the physics object, static object, player,
 *                       vehicle or actor.
 * @param      material  Surface of the game it shows.
 * @param      range     How far to look.
 * @param      flags     What may be shown.
 *
 * @return     - `true` something shows there within `range`
 *             - `false` nothing, or the player sent no camera yet
 */
native bool:A3D_GetScreenTarget(playerid, Float:screenX, Float:screenY, &Float:x, &Float:y, &Float:z, &A3D_HIT:type = A3D_HIT_MAP, &hitid = 0, &material = 0, Float:range = 100.0, A3D_COLLIDE:flags = A3D_COLLIDE_ALL);

/**
 * @brief      Whether a point shows on the screen of a player.
 *
 * @param      playerid  Player whose screen it is.
 * @param      x         Point on the X axis.
 * @param      y         Point on the Y axis.
 * @param      z         Point on the Z axis.
 * @param      sight     Whether the camera must see it, with the map and static objects in the way.
 *
 * @return     - `true` the point shows
 *             - `false` it does not, or the player sent no camera yet
 */
native bool:A3D_IsPointOnScreen(playerid, Float:x, Float:y, Float:z, bool:sight = false);

/**
 * @brief      Find the players on the screen of a player, nearest first, in the same virtual world
 *             and interior.
 *
 * A player is measured at the height of the chest.
 *
 * @param      playerid  Player whose screen it is.
 * @param      players   The players found.
 * @param      size      Room in `players`.
 * @param      sight     Whether the camera must see them, with the map and static objects in the
 *                       way.
 * @param      range     How far from the camera to look.
 *
 * @return     - the number of players written
 */
native A3D_GetPlayersOnScreen(playerid, players[], size = sizeof (players), bool:sight = false, Float:range = 300.0);

/**
 * @brief      Find the vehicles on the screen of a player, nearest first, in the same virtual world
 *             and interior, leaving out the one they are in.
 *
 * It finds the vehicles as `A3D_GetVehiclesInSphere` does.
 *
 * @param      playerid  Player whose screen it is.
 * @param      vehicles  The vehicles found.
 * @param      size      Room in `vehicles`.
 * @param      sight     Whether the camera must see them, with the map and static objects in the
 *                       way.
 * @param      range     How far from the camera to look.
 *
 * @return     - the number of vehicles written
 */
native A3D_GetVehiclesOnScreen(playerid, vehicles[], size = sizeof (vehicles), bool:sight = false, Float:range = 300.0);

/**
 * @brief      Find the actors on the screen of a player, nearest first, in the same virtual world.
 *
 * @param      playerid  Player whose screen it is.
 * @param      actors    The actors found.
 * @param      size      Room in `actors`.
 * @param      sight     Whether the camera must see them, with the map and static objects in the
 *                       way.
 * @param      range     How far from the camera to look.
 *
 * @return     - the number of actors written
 */
native A3D_GetActorsOnScreen(playerid, actors[], size = sizeof (actors), bool:sight = false, Float:range = 300.0);

/**
 * @brief      Remove the map objects of a model around a point, as `RemoveBuildingForPlayer` does
 *             for what players see.
 *
 * A removal may hold for one virtual world only. Physics objects resting on a removed map object
 * wake up and fall. A removal lasts while the script that made it is loaded. When that script
 * unloads, as a gamemode does on a restart, the map objects no other script removed come back.
 * The map objects a car can knock over, the models `A3D_GetModelPhysics` knows, stay standing
 * here when a player's game knocks one over; removing those models takes them out for good.
 *
 * @param      modelid     Model to remove, or `-1` for every model.
 * @param      x           Centre on the X axis.
 * @param      y           Centre on the Y axis.
 * @param      z           Centre on the Z axis.
 * @param      radius      Distance from the centre to the position of the map objects.
 * @param      worldid     Virtual world they are removed in, or `-1` for every world.
 * @param      interiorid  IPL interior of the placements, or `-1` for every interior.
 * @param      walkable    Whether the navigation mesh opens up where they stood, when the setting
 *                         `update_walk_mesh` is on. Pass `false` for what players still see, such as
 *                         fences a car can knock over, so that walks keep going round it.
 *
 * @return     - the number of map objects removed
 */
native A3D_RemoveBuilding(modelid, Float:x, Float:y, Float:z, Float:radius, worldid = -1, interiorid = -1, bool:walkable = true);

/**
 * @brief      Bring back map objects removed by `A3D_RemoveBuilding`.
 *
 * Restoring undoes the removals of every script. Restoring for every world undoes every removal
 * of a map object. A map object removed for every world comes back only when it is restored for
 * every world.
 *
 * @param      modelid     Model to bring back, or `-1` for every model.
 * @param      x           Centre on the X axis.
 * @param      y           Centre on the Y axis.
 * @param      z           Centre on the Z axis.
 * @param      radius      Distance from the centre to the position of the map objects.
 * @param      worldid     Virtual world they come back in, or `-1` for every world.
 * @param      interiorid  IPL interior of the placements, or `-1` for every interior.
 *
 * @return     - the number of map objects brought back
 */
native A3D_RestoreBuilding(modelid, Float:x, Float:y, Float:z, Float:radius, worldid = -1, interiorid = -1);

/**
 * @brief      Find the height of the water at a point of the map.
 *
 * Where two pools cover the point, the higher one counts. Past the edges of the map lies the sea at
 * `0.0`, as in the game. The level is that of calm water, without waves.
 *
 * @param      x      Point on the X axis.
 * @param      y      Point on the Y axis.
 * @param      level  Height of the surface of the water.
 *
 * @return     - `true` water covers the point
 *             - `false` no water covers it, or the database has no water
 */
native bool:A3D_GetWaterLevel(Float:x, Float:y, &Float:level);

/**
 * @brief      Whether a point lies in the water of the map.
 *
 * The point must be under the surface with nothing of the map between them, so the pool of an
 * interior placed above the city does not flood the streets below it. Water has no interior
 * metadata, so this occlusion includes the map geometry of every interior.
 *
 * @param      x        Point on the X axis.
 * @param      y        Point on the Y axis.
 * @param      z        Point on the Z axis.
 * @param      depth    How far under the surface the point lies.
 * @param      worldid  World of the map geometry above the point, or `-1` for every world.
 *
 * @return     - `true` the point is in water
 *             - `false` it is not, or the database has no water
 */
native bool:A3D_IsPointInWater(Float:x, Float:y, Float:z, &Float:depth = 0.0, worldid = -1);

/**
 * @brief      Find the box that holds a model, around its position.
 *
 * Models without collision, such as plants, still have the box the game gives them. With a
 * rotation, it is the box that holds that box turned, the space the model takes as an object
 * placed with that rotation: `minZ` is how far its box reaches under its position.
 *
 * @param      modelid  Model to read.
 * @param      minX     Lowest corner on the X axis.
 * @param      minY     Lowest corner on the Y axis.
 * @param      minZ     Lowest corner on the Z axis.
 * @param      maxX     Highest corner on the X axis.
 * @param      maxY     Highest corner on the Y axis.
 * @param      maxZ     Highest corner on the Z axis.
 * @param      rx       Rotation of the model on the X axis.
 * @param      ry       Rotation of the model on the Y axis.
 * @param      rz       Rotation of the model on the Z axis.
 *
 * @return     - `true` the box was written
 *             - `false` the database does not know the model, or the rotation is not finite
 */
native bool:A3D_GetModelBoundingBox(modelid, &Float:minX, &Float:minY, &Float:minZ, &Float:maxX, &Float:maxY, &Float:maxZ, Float:rx = 0.0, Float:ry = 0.0, Float:rz = 0.0);

/**
 * @brief      Find the box that holds a model as the game draws it, around its position.
 *
 * The box holds what the model file draws rather than the collision, which can reach well past it,
 * and weapons, which have no collision, have one too. With a rotation it holds the drawn model
 * turned, tight to it: `minZ` is how far the model reaches under its position, so an object placed
 * `-minZ` above a floor rests on it, standing or lying.
 *
 * @param      modelid  Model to read, custom models included.
 * @param      minX     Lowest corner on the X axis.
 * @param      minY     Lowest corner on the Y axis.
 * @param      minZ     Lowest corner on the Z axis.
 * @param      maxX     Highest corner on the X axis.
 * @param      maxY     Highest corner on the Y axis.
 * @param      maxZ     Highest corner on the Z axis.
 * @param      rx       Rotation of the model on the X axis.
 * @param      ry       Rotation of the model on the Y axis.
 * @param      rz       Rotation of the model on the Z axis.
 *
 * @return     - `true` the box was written
 *             - `false` the database does not know how the model is drawn, or the rotation is not
 *               finite
 */
native bool:A3D_GetModelVisualBox(modelid, &Float:minX, &Float:minY, &Float:minZ, &Float:maxX, &Float:maxY, &Float:maxZ, Float:rx = 0.0, Float:ry = 0.0, Float:rz = 0.0);

/**
 * @brief      Find how a model, as the game draws it, rests on level ground when it is laid there
 *             with a rotation, such as a gun laid on its side lying along its length.
 *
 * Of the faces of its convex hull its centre of mass stands over, the ones it could rest on, the face
 * nearest to its bottom as turned is brought straight down by the smallest rotation. A model that
 * holds no volume keeps the rotation it is given.
 *
 * @param      modelid  Model to lay down, custom models included.
 * @param      rx       Rotation it is laid with on the X axis.
 * @param      ry       Rotation on the Y axis.
 * @param      rz       Rotation on the Z axis.
 * @param      restX    Rotation it rests with on the X axis.
 * @param      restY    Rotation on the Y axis.
 * @param      restZ    Rotation on the Z axis.
 *
 * @return     - `true` the rotation was written
 *             - `false` the database does not know how the model is drawn, or the rotation is not
 *               finite
 */
native bool:A3D_GetModelRestRotation(modelid, Float:rx, Float:ry, Float:rz, &Float:restX, &Float:restY, &Float:restZ);

/**
 * @brief      Find the sphere that holds a model, around its position.
 *
 * @param      modelid  Model to read.
 * @param      x        Centre on the X axis.
 * @param      y        Centre on the Y axis.
 * @param      z        Centre on the Z axis.
 * @param      radius   Radius of the sphere.
 *
 * @return     - `true` the sphere was written
 *             - `false` the database does not know the model
 */
native bool:A3D_GetModelBoundingSphere(modelid, &Float:x, &Float:y, &Float:z, &Float:radius);

/**
 * @brief      Find how the game moves a model that can be knocked over, such as a bin or a crate,
 *             in the values the natives of this include take.
 *
 * The values come from object.dat. The buoyancy is `100.0` over the share of the object the game
 * keeps under water, and the damping matches the air resistance of the game at 50 frames a second.
 *
 * @param      modelid   Model to read.
 * @param      mass      Mass in kilograms, for `A3D_CreateObject`.
 * @param      bounce    Bounce, for `A3D_SetBounce`.
 * @param      buoyancy  Buoyancy, for `A3D_SetBuoyancy`.
 * @param      damping   Loss of speed, for the `linear` value of `A3D_SetDamping`.
 *
 * @return     - `true` the values were written
 *             - `false` the game never moves the model, or the database has no such data
 */
native bool:A3D_GetModelPhysics(modelid, &Float:mass, &Float:bounce, &Float:buoyancy, &Float:damping);

/**
 * @brief      Find the name the game gives a surface, such as `TARMAC` or `GRASS_SHORT_LUSH`.
 *
 * @param      material  Surface, as the natives that hit something give it.
 * @param      name      The name.
 * @param      size      Room in `name`.
 *
 * @return     - `true` the name was written
 *             - `false` there is no such surface, or the database has no surfaces
 */
native bool:A3D_GetMaterialName(material, name[], size = sizeof (name));

/**
 * @brief      Find what the game says of a surface, such as whether bullets pass through it or it
 *             is sand, glass or stairs.
 *
 * @param      material  Surface to read.
 *
 * @return     - the flags of the surface
 *             - `A3D_MATERIAL:0` there is no such surface, or the database has no surfaces
 */
native A3D_MATERIAL:A3D_GetMaterialFlags(material);

/**
 * @brief      Turn the rotation of an object into a quaternion, in the order of
 *             `GetVehicleRotationQuat`.
 *
 * @param      rx  Rotation on the X axis.
 * @param      ry  Rotation on the Y axis.
 * @param      rz  Rotation on the Z axis.
 * @param      w   Real part of the quaternion.
 * @param      x   Part of the X axis.
 * @param      y   Part of the Y axis.
 * @param      z   Part of the Z axis.
 *
 * @return     - `true` the quaternion was written
 */
native bool:A3D_EulerToQuaternion(Float:rx, Float:ry, Float:rz, &Float:w, &Float:x, &Float:y, &Float:z);

/**
 * @brief      Turn a quaternion, such as one from `GetVehicleRotationQuat`, into the rotation of an
 *             object.
 *
 * @param      w   Real part of the quaternion.
 * @param      x   Part of the X axis.
 * @param      y   Part of the Y axis.
 * @param      z   Part of the Z axis.
 * @param      rx  Rotation on the X axis.
 * @param      ry  Rotation on the Y axis.
 * @param      rz  Rotation on the Z axis.
 *
 * @return     - `true` the rotation was written
 */
native bool:A3D_QuaternionToEuler(Float:w, Float:x, Float:y, Float:z, &Float:rx, &Float:ry, &Float:rz);

/**
 * @brief      Find the rotation that stands an object on a surface, such as a crate on a slope.
 *
 * The object turns by `heading` around its own up axis first, as its facing angle, and its up axis
 * then follows the normal. `A3D_RayCastNormal` gives the normal of a surface.
 *
 * @param      normalX  Normal of the surface on the X axis.
 * @param      normalY  Normal on the Y axis.
 * @param      normalZ  Normal on the Z axis.
 * @param      rx       Rotation on the X axis.
 * @param      ry       Rotation on the Y axis.
 * @param      rz       Rotation on the Z axis.
 * @param      heading  Facing angle of the object, in degrees.
 *
 * @return     - `true` the rotation was written
 *             - `false` the normal has no length
 */
native bool:A3D_GetSurfaceRotation(Float:normalX, Float:normalY, Float:normalZ, &Float:rx, &Float:ry, &Float:rz, Float:heading = 0.0);

/**
 * @brief      Find the direction something takes after bouncing off a surface, such as a bullet
 *             that ricochets.
 *
 * @param      directionX  Direction before the bounce on the X axis.
 * @param      directionY  Direction on the Y axis.
 * @param      directionZ  Direction on the Z axis.
 * @param      normalX     Normal of the surface on the X axis.
 * @param      normalY     Normal on the Y axis.
 * @param      normalZ     Normal on the Z axis.
 * @param      x           Direction after the bounce on the X axis, as long as before.
 * @param      y           Direction on the Y axis.
 * @param      z           Direction on the Z axis.
 *
 * @return     - `true` the direction was written
 *             - `false` the normal has no length
 */
native bool:A3D_GetReflection(Float:directionX, Float:directionY, Float:directionZ, Float:normalX, Float:normalY, Float:normalZ, &Float:x, &Float:y, &Float:z);

/**
 * @brief      Find where a point given relative to an object lies in the world, such as a spot on a
 *             table or the end of a ramp.
 *
 * The offset follows the axes of the object, which turn with it.
 *
 * @param      x        Position of the object on the X axis.
 * @param      y        Position on the Y axis.
 * @param      z        Position on the Z axis.
 * @param      rx       Rotation of the object on the X axis.
 * @param      ry       Rotation on the Y axis.
 * @param      rz       Rotation on the Z axis.
 * @param      offsetX  Offset along the X axis of the object.
 * @param      offsetY  Offset along its Y axis.
 * @param      offsetZ  Offset along its Z axis.
 * @param      worldX   The point in the world on the X axis.
 * @param      worldY   The point on the Y axis.
 * @param      worldZ   The point on the Z axis.
 *
 * @return     - `true` the point was written
 */
native bool:A3D_GetOffsetPosition(Float:x, Float:y, Float:z, Float:rx, Float:ry, Float:rz, Float:offsetX, Float:offsetY, Float:offsetZ, &Float:worldX, &Float:worldY, &Float:worldZ);

/**
 * @brief      Find where a point of the world lies relative to an object, the reverse of
 *             `A3D_GetOffsetPosition`.
 *
 * @param      x        Position of the object on the X axis.
 * @param      y        Position on the Y axis.
 * @param      z        Position on the Z axis.
 * @param      rx       Rotation of the object on the X axis.
 * @param      ry       Rotation on the Y axis.
 * @param      rz       Rotation on the Z axis.
 * @param      worldX   Point in the world on the X axis.
 * @param      worldY   Point on the Y axis.
 * @param      worldZ   Point on the Z axis.
 * @param      offsetX  Offset along the X axis of the object.
 * @param      offsetY  Offset along its Y axis.
 * @param      offsetZ  Offset along its Z axis.
 *
 * @return     - `true` the offset was written
 */
native bool:A3D_GetPositionOffset(Float:x, Float:y, Float:z, Float:rx, Float:ry, Float:rz, Float:worldX, Float:worldY, Float:worldZ, &Float:offsetX, &Float:offsetY, &Float:offsetZ);

/**
 * @brief      Find the rotation in the world of something turned relative to an object, such as an
 *             object attached to another.
 *
 * @param      rx        Rotation of the object on the X axis.
 * @param      ry        Rotation on the Y axis.
 * @param      rz        Rotation on the Z axis.
 * @param      offsetRX  Rotation relative to the object on the X axis.
 * @param      offsetRY  Relative rotation on the Y axis.
 * @param      offsetRZ  Relative rotation on the Z axis.
 * @param      worldRX   Rotation in the world on the X axis.
 * @param      worldRY   Rotation on the Y axis.
 * @param      worldRZ   Rotation on the Z axis.
 *
 * @return     - `true` the rotation was written
 */
native bool:A3D_GetOffsetRotation(Float:rx, Float:ry, Float:rz, Float:offsetRX, Float:offsetRY, Float:offsetRZ, &Float:worldRX, &Float:worldRY, &Float:worldRZ);

/**
 * @brief      Find the rotation that turns the front of an object, its Y axis, to a point, such as a
 *             camera or a turret.
 *
 * @param      x        Position of the object on the X axis.
 * @param      y        Position on the Y axis.
 * @param      z        Position on the Z axis.
 * @param      targetX  Point to face on the X axis.
 * @param      targetY  Point on the Y axis.
 * @param      targetZ  Point on the Z axis.
 * @param      rx       Rotation on the X axis.
 * @param      ry       Rotation on the Y axis.
 * @param      rz       Rotation on the Z axis.
 *
 * @return     - `true` the rotation was written
 *             - `false` both points are the same
 */
native bool:A3D_GetLookRotation(Float:x, Float:y, Float:z, Float:targetX, Float:targetY, Float:targetZ, &Float:rx, &Float:ry, &Float:rz);

/**
 * @brief      Find where a point given relative to a vehicle lies in the world, as the vehicle
 *             stands and leans now.
 *
 * X points to the right of the vehicle, Y to its front and Z up.
 *
 * @param      vehicleid  Vehicle the offset belongs to.
 * @param      offsetX    Offset along the X axis of the vehicle.
 * @param      offsetY    Offset along its Y axis.
 * @param      offsetZ    Offset along its Z axis.
 * @param      x          The point in the world on the X axis.
 * @param      y          The point on the Y axis.
 * @param      z          The point on the Z axis.
 *
 * @return     - `true` the point was written
 *             - `false` there is no such vehicle
 */
native bool:A3D_GetVehicleOffsetPosition(vehicleid, Float:offsetX, Float:offsetY, Float:offsetZ, &Float:x, &Float:y, &Float:z);

/**
 * @brief      Find where a point of the world lies relative to a vehicle, such as whether a player
 *             stands behind it.
 *
 * @param      vehicleid  Vehicle to measure from.
 * @param      x          Point in the world on the X axis.
 * @param      y          Point on the Y axis.
 * @param      z          Point on the Z axis.
 * @param      offsetX    Offset along the X axis of the vehicle, positive to its right.
 * @param      offsetY    Offset along its Y axis, positive to its front.
 * @param      offsetZ    Offset along its Z axis, positive up.
 *
 * @return     - `true` the offset was written
 *             - `false` there is no such vehicle
 */
native bool:A3D_GetVehiclePositionOffset(vehicleid, Float:x, Float:y, Float:z, &Float:offsetX, &Float:offsetY, &Float:offsetZ);

/**
 * @brief      Find where a part of a vehicle lies in the world, such as the boot for a player to
 *             open it or the petrol cap to refuel.
 *
 * Parts come from the size of the model and the places the game gives for its seats, wheels and
 * petrol cap. Bumpers lie at the ends of the box at the height the game gives them, doors on its
 * sides at the height of the seats, and the driver sits on the left.
 *
 * @param      vehicleid  Vehicle to read.
 * @param      part       Part to find.
 * @param      x          Position of the part on the X axis.
 * @param      y          Position on the Y axis.
 * @param      z          Position on the Z axis.
 *
 * @return     - `true` the position was written
 *             - `false` there is no such vehicle, or its model lacks the part
 */
native bool:A3D_GetVehiclePartPosition(vehicleid, A3D_PART:part, &Float:x, &Float:y, &Float:z);

/**
 * @brief      How far the position of a land vehicle is over level ground when it stands still, to
 *             place one on the ground without a drop.
 *
 * @param      modelid  The model of the vehicle.
 *
 * @return     - the height in metres
 *             - `0.0` the model is not a land vehicle players drive
 */
native Float:A3D_GetVehicleRestHeight(modelid);

/**
 * @brief      Whether a land vehicle fits standing at a place and facing an angle, and the height to
 *             make it at so it neither drops nor sinks.
 *
 * The ground under each wheel is the first surface down from `reach` over `z` to `reach` under it,
 * among what `flags` holds of the map, static objects and objects. One higher than `slope` and `step`
 * let the wheel stand over `z`, with ground under it, is a beam or a roof over the place, and the
 * ground under it counts. The wheels set a plane, and each wheel may stand off it by up to `step`.
 * The body then stands over the plane as the springs of the game hold it, and the room its collision
 * takes must be clear of what `flags` holds, its own ground left out. With `sides` or `ends` the room
 * is the box round the body widened by them, so it has space to drive off. Water over the ground at
 * the place must not reach the body.
 *
 * @param      modelid     The model of the vehicle.
 * @param      x           Where it stands on the X axis.
 * @param      y           Where it stands on the Y axis.
 * @param      z           Around where its ground is.
 * @param      angle       Where it faces, as the angle of `CreateVehicle`.
 * @param      placeZ      The height to make it at, written once each wheel has ground.
 * @param      rx          How it leans on the ground about the X axis, written with `placeZ`.
 * @param      ry          How it leans on the ground about the Y axis.
 * @param      rz          Its angle with the lean.
 * @param      result      Why it does not fit, `A3D_FIT_OK` when it does.
 * @param      slope       The steepest ground it may stand on, in degrees.
 * @param      step        How far the ground under one wheel may stand off the plane of the others,
 *                         in metres.
 * @param      reach       How far over and under `z` the ground is looked for.
 * @param      sides       Room to keep clear on each side of the body, in metres.
 * @param      ends        Room to keep clear before and behind the body, in metres.
 * @param      worldid     Virtual world, or `-1` for every one.
 * @param      flags       What is ground and what takes room.
 * @param      interiorid  Interior, or `-1` for every one.
 *
 * @return     - `true` it fits
 *             - `false` it does not, or the model is not a land vehicle players drive
 */
native bool:A3D_FitVehicle(modelid, Float:x, Float:y, Float:z, Float:angle, &Float:placeZ, &Float:rx = 0.0, &Float:ry = 0.0, &Float:rz = 0.0, &A3D_FIT:result = A3D_FIT_OK, Float:slope = 20.0, Float:step = 0.3, Float:reach = 3.0, Float:sides = 0.0, Float:ends = 0.0, worldid = -1, A3D_COLLIDE:flags = A3D_COLLIDE_ALL, interiorid = -1);

/**
 * @brief      Find the best route between two points along the paths of the game.
 *
 * Each end goes to the nearest point of a path the route can use, within `reach`. Height counts
 * twice, so a road on a bridge overhead is farther than a road beside. When the nearest paths do
 * not connect, the ends go to the nearest paths of the main network instead. The route keeps its
 * points and its turns until `A3D_DestroyRoute`, or until the script unloads.
 *
 * `A3D_ROUTE_FASTEST` takes the least time and `A3D_ROUTE_SHORTEST` the least distance.
 * `A3D_ROUTE_ANY_WAY` takes the least time driving one way streets both ways, as the emergency
 * services do. `A3D_ROUTE_TRAFFIC` keeps to the roads the traffic of the game drives, which leaves
 * out dirt roads, tracks and alleys. `A3D_ROUTE_BOAT` keeps to the lanes for boats, and
 * `A3D_ROUTE_WALK` to the paths of pedestrians, or the roads where there are none. With the
 * navigation mesh, a walk shorter than 500 metres goes the shortest way on the mesh, and a longer
 * one walks on the mesh from its start to the paths and from the paths to its end.
 *
 * @param      fromX    Start on the X axis.
 * @param      fromY    Start on the Y axis.
 * @param      fromZ    Start on the Z axis.
 * @param      toX      End on the X axis.
 * @param      toY      End on the Y axis.
 * @param      toZ      End on the Z axis.
 * @param      type     How the route weighs the paths.
 * @param      heading  Direction the vehicle faces at the start, as `GetVehicleZAngle` gives it, or
 *                      `-1.0` for none. Starting against it costs a turn back.
 * @param      reach    How far from each end to look for a path, in metres.
 *
 * @return     - the route
 *             - `INVALID_ROUTE_ID` no path is within reach, or the ends are not connected
 */
native Route:A3D_FindRoute(Float:fromX, Float:fromY, Float:fromZ, Float:toX, Float:toY, Float:toZ, A3D_ROUTE:type = A3D_ROUTE_FASTEST, Float:heading = -1.0, Float:reach = 300.0);

/**
 * @brief      Find a walk on the navigation mesh alone, for someone who must never walk through a wall.
 *
 * Unlike `A3D_FindRoute`, it does not go on along the paths of the game when the mesh does not join
 * the ends. It is meant for ends within a few hundred metres and gives up after 4096 polygons of the
 * mesh, so looking for an end that cannot be reached stays cheap. Each end goes to the mesh within 3
 * metres. Its points are the turns and every place where the ground rises or falls, so straight lines
 * between them stay within 0.15 metres of the ground.
 *
 * @param      fromX    Start on the X axis.
 * @param      fromY    Start on the Y axis.
 * @param      fromZ    Start on the Z axis.
 * @param      toX      End on the X axis.
 * @param      toY      End on the Y axis.
 * @param      toZ      End on the Z axis.
 * @param      partial  When the end cannot be reached, walk to the point found nearest it.
 *
 * @return     - the route
 *             - `INVALID_ROUTE_ID` an end is off the mesh, or cannot be reached and `partial` is
 *               `false`
 */
native Route:A3D_FindWalkRoute(Float:fromX, Float:fromY, Float:fromZ, Float:toX, Float:toY, Float:toZ, bool:partial = true);

/**
 * @brief      Destroy a route, and hide it from the players it is shown to.
 *
 * @param      routeid  Route to destroy.
 *
 * @return     - `true` the route was destroyed
 *             - `false` the route does not exist
 */
native bool:A3D_DestroyRoute(Route:routeid);

/**
 * @brief      Whether a route exists.
 *
 * @param      routeid  Route to check.
 */
native bool:A3D_IsValidRoute(Route:routeid);

/**
 * @brief      Length of a route, in metres.
 *
 * @param      routeid  Route to measure.
 *
 * @return     - the length
 *             - `0.0` the route does not exist
 */
native Float:A3D_GetRouteLength(Route:routeid);

/**
 * @brief      Time a route takes, in seconds.
 *
 * Vehicles drive at 36 metres a second on highways, 22 on other roads and 14 on the roads the
 * traffic leaves alone, and lose the time the turns cost. Boats sail at 15 metres a second and
 * pedestrians run at 5.
 *
 * @param      routeid  Route to measure.
 *
 * @return     - the time
 *             - `0.0` the route does not exist
 */
native Float:A3D_GetRouteTime(Route:routeid);

/**
 * @brief      Number of points of a route, from its start to its end.
 *
 * @param      routeid  Route to read.
 *
 * @return     - the number of points
 *             - `0` the route does not exist
 */
native A3D_GetRoutePointCount(Route:routeid);

/**
 * @brief      Read a point of a route.
 *
 * @param      routeid  Route to read.
 * @param      index    Index of the point, from `0`.
 * @param      x        Point on the X axis.
 * @param      y        Point on the Y axis.
 * @param      z        Point on the Z axis.
 *
 * @return     - `true` the point was read
 *             - `false` the route or the point does not exist
 */
native bool:A3D_GetRoutePoint(Route:routeid, index, &Float:x, &Float:y, &Float:z);

/**
 * @brief      Copy points of a route into three arrays.
 *
 * @param      routeid  Route to read.
 * @param      x        Points on the X axis.
 * @param      y        Points on the Y axis.
 * @param      z        Points on the Z axis.
 * @param      start    Index of the first point to copy.
 * @param      size     Room in each array.
 *
 * @return     - the number of points copied
 */
native A3D_GetRoutePoints(Route:routeid, Float:x[], Float:y[], Float:z[], start = 0, size = sizeof (x));

/**
 * @brief      Number of turns of a route.
 *
 * @param      routeid  Route to read.
 *
 * @return     - the number of turns
 *             - `0` the route does not exist
 */
native A3D_GetRouteTurnCount(Route:routeid);

/**
 * @brief      Read a turn of a route, at a junction where more than two ways meet.
 *
 * Turns a few metres apart count as one, so crossing a divided road is a single turn. A route that
 * starts against `heading` begins with `A3D_TURN_BACK` at its first point.
 *
 * @param      routeid   Route to read.
 * @param      index     Index of the turn, from `0`.
 * @param      x         Junction on the X axis.
 * @param      y         Junction on the Y axis.
 * @param      z         Junction on the Z axis.
 * @param      distance  Distance from the start of the route to the junction, in metres.
 *
 * @return     - the turn
 *             - `A3D_TURN_NONE` the route or the turn does not exist
 */
native A3D_TURN:A3D_GetRouteTurn(Route:routeid, index, &Float:x, &Float:y, &Float:z, &Float:distance = 0.0);

/**
 * @brief      Find where a point is along a route: the distance left, the distance from the route
 *             and the next turn.
 *
 * The point goes to the nearest part of the route, and where the route passes a place twice, to the
 * part nearer where the last call put it. A distance from the route that keeps growing means the
 * player took another way, and a new route from where they are brings them back.
 *
 * @param      routeid       Route to follow.
 * @param      x             Point on the X axis.
 * @param      y             Point on the Y axis.
 * @param      z             Point on the Z axis.
 * @param      remaining     Distance left to the end of the route, in metres.
 * @param      away          Distance from the point to the route.
 * @param      next          Index of the next point of the route.
 * @param      turn          The next turn, or `A3D_TURN_NONE` when none is left.
 * @param      turnDistance  Distance to the next turn, or to the end when none is left.
 *
 * @return     - `true` the route exists
 *             - `false` it does not
 */
native bool:A3D_GetRouteProgress(Route:routeid, Float:x, Float:y, Float:z, &Float:remaining, &Float:away = 0.0, &next = 0, &A3D_TURN:turn = A3D_TURN_NONE, &Float:turnDistance = 0.0);

/**
 * @brief      Measure the best route between two points without keeping it, which is faster than
 *             finding it.
 *
 * @param      fromX    Start on the X axis.
 * @param      fromY    Start on the Y axis.
 * @param      fromZ    Start on the Z axis.
 * @param      toX      End on the X axis.
 * @param      toY      End on the Y axis.
 * @param      toZ      End on the Z axis.
 * @param      length   Length of the route, in metres.
 * @param      time     Time the route takes, in seconds.
 * @param      type     How the route weighs the paths.
 * @param      heading  Direction the vehicle faces at the start, or `-1.0` for none.
 * @param      reach    How far from each end to look for a path, in metres.
 *
 * @return     - `true` a route was found
 *             - `false` no path is within reach, or the ends are not connected
 */
native bool:A3D_MeasureRoute(Float:fromX, Float:fromY, Float:fromZ, Float:toX, Float:toY, Float:toZ, &Float:length, &Float:time, A3D_ROUTE:type = A3D_ROUTE_FASTEST, Float:heading = -1.0, Float:reach = 300.0);

/**
 * @brief      Find which of several points the best route from a point reaches first, such as the
 *             nearest hospital by road rather than in a straight line.
 *
 * Every point is weighed in one search, which takes about as long as a few routes.
 *
 * @param      x        Start on the X axis.
 * @param      y        Start on the Y axis.
 * @param      z        Start on the Z axis.
 * @param      targetX  Points on the X axis.
 * @param      targetY  Points on the Y axis.
 * @param      targetZ  Points on the Z axis.
 * @param      count    Number of points.
 * @param      type     How the routes weigh the paths.
 * @param      heading  Direction the vehicle faces at the start, or `-1.0` for none.
 * @param      reach    How far from each point to look for a path, in metres.
 *
 * @return     - the index of the point reached first
 *             - `-1` none can be reached
 */
native A3D_FindNearestByRoute(Float:x, Float:y, Float:z, const Float:targetX[], const Float:targetY[], const Float:targetZ[], count = sizeof (targetX), A3D_ROUTE:type = A3D_ROUTE_FASTEST, Float:heading = -1.0, Float:reach = 300.0);

/**
 * @brief      Find the nearest point of a path a route can use, and the direction of the path there.
 *
 * On a one way street the angle points the way the traffic goes, which places a vehicle on the road
 * facing the right way.
 *
 * @param      x        Point on the X axis.
 * @param      y        Point on the Y axis.
 * @param      z        Point on the Z axis.
 * @param      pathX    Point of the path on the X axis.
 * @param      pathY    Point of the path on the Y axis.
 * @param      pathZ    Point of the path on the Z axis.
 * @param      angle    Direction of the path, as `SetVehicleZAngle` takes it.
 * @param      type     Which paths count.
 * @param      reach    How far to look, in metres.
 *
 * @return     - `true` a path is within reach
 *             - `false` none is
 */
native bool:A3D_GetNearestPathPoint(Float:x, Float:y, Float:z, &Float:pathX, &Float:pathY, &Float:pathZ, &Float:angle = 0.0, A3D_ROUTE:type = A3D_ROUTE_FASTEST, Float:reach = 100.0);

/**
 * @brief      Find the node of the paths pedestrians of the game walk nearest a point, where the peds of
 *             the game wander from node to node. Height counts twice, so a path on a bridge above is
 *             farther than one beside.
 *
 * @param      x      Point on the X axis.
 * @param      y      Point on the Y axis.
 * @param      z      Point on the Z axis.
 * @param      reach  How far to look, in metres.
 *
 * @return     - the node
 *             - `-1` none is within reach, or the database has no paths
 */
native A3D_FindWalkNode(Float:x, Float:y, Float:z, Float:reach = 50.0);

/**
 * @brief      Get where a node of the paths of pedestrians is, and how wide the path is there. The peds
 *             of the game keep within half of it to either side of the node.
 *
 * @param      node   The node.
 * @param      x      Where it is on the X axis.
 * @param      y      Where it is on the Y axis.
 * @param      z      Where it is on the Z axis.
 * @param      width  How wide the path is, in metres.
 *
 * @return     - how many links the node has
 *             - `-1` there is no such node
 */
native A3D_GetWalkNode(node, &Float:x, &Float:y, &Float:z, &Float:width = 0.0);

/**
 * @brief      Get a link of a node of the paths of pedestrians: the node it goes to, and whether it
 *             crosses a road on the way, at traffic lights or not.
 *
 * @param      node      The node.
 * @param      index     The link, from `0` to the count `A3D_GetWalkNode` gives, less one.
 * @param      crossing  `A3D_CROSSING_NONE`, `A3D_CROSSING_ROAD` or `A3D_CROSSING_LIGHTS`.
 *
 * @return     - the node it goes to
 *             - `-1` there is no such node or link
 */
native A3D_GetWalkNodeLink(node, index, &A3D_CROSSING:crossing = A3D_CROSSING_NONE);

/**
 * @brief      Show a route on the radar and the map of a player as a line, which moves on as they go.
 *
 * The line is made of gang zones sent straight to the client of the player. They are not gang zones
 * of the server, so they take no memory or id there, only room among the 1024 gang zones the client
 * shows. The line from the player to the end is whole when it takes no more than `squares` gang
 * zones as wide as the line. Otherwise half of them draw the route ahead of the player without a
 * gap, and the rest mark the way beyond as dots, down to a dot at the end. Only the gang zones that
 * change are sent as the player goes.
 *
 * A player is shown one route at a time. A route shown in place of another of the same colour and
 * width keeps the gang zones of the way the two share, so a route found again from where the player
 * strayed sends little. Show the new route before destroying the old one, or the line is sent whole
 * again. `A3D_OnRouteArrived`, `A3D_OnRouteLeft` and `A3D_OnRouteAdvanced` tell the script that found
 * the route when the player reaches its end, strays from it or moves along it.
 *
 * @param      playerid  Player to show the route to.
 * @param      routeid   Route to show.
 * @param      colour    Colour of the line, as `0xRRGGBBAA`.
 * @param      width     Width of the line, in metres.
 * @param      squares   Most gang zones the line may use, up to `512`. With a width of 8 metres, 128
 *                       draw a whole line a kilometre long and 512 four kilometres long.
 *
 * @return     - `true` the route is shown
 *             - `false` the player or the route does not exist
 */
native bool:A3D_ShowRouteForPlayer(playerid, Route:routeid, colour = 0x9966FFFF, Float:width = 8.0, squares = 128);

/**
 * @brief      Hide the route shown to a player.
 *
 * @param      playerid  Player to hide it from.
 *
 * @return     - `true` the route was hidden
 *             - `false` no route is shown to the player
 */
native bool:A3D_HideRouteForPlayer(playerid);

/**
 * @brief      The route shown to a player.
 *
 * @param      playerid  Player to check.
 *
 * @return     - the route
 *             - `INVALID_ROUTE_ID` no route is shown to the player
 */
native Route:A3D_GetPlayerRoute(playerid);

/**
 * @brief      Whether the navigation mesh was read. A call made while the server starts waits for it.
 */
native bool:A3D_IsWalkMeshLoaded();

/**
 * @brief      How many tiles of the navigation mesh are yet to be built again.
 *
 * With `update_walk_mesh` on, the mesh follows the static bodies in virtual world `0` or in every one
 * and outside interiors, and the map objects removed there. The tiles a change touches are built
 * again about a second later, on threads of low priority, and walks take them as they were until
 * then.
 *
 * @return     - the number of changes and tiles left, `0` once the mesh is up to date
 */
native A3D_GetWalkMeshUpdates();

/**
 * @brief      Create a table of discs: circles that slide on a plane and knock
 *             each other, the walls and the pockets of the table, as pool balls
 *             seen from above, pucks or curling stones.
 *
 * A table has its own coordinates and is not part of the physics world. A run
 * moves one disc and works out at once every contact until all of them stop,
 * as steps that a script plays back with moves of objects. A moving disc goes
 * in a straight line at one speed until the next step, and every `step` seconds
 * its speed drops by `rolling + damping * speed` times `step`. The discs weigh
 * the same. The table lasts until `A3D_DestroyDiscTable`, or until the script
 * that made it unloads.
 *
 * @param      rolling  Speed lost every second whatever the speed, in m/s.
 * @param      damping  Share of the speed lost every second.
 * @param      stop     Speed below which a disc stops, in m/s.
 * @param      step     Seconds between two drops of speed.
 *
 * @return     - the table
 *             - `INVALID_DISC_TABLE_ID` a value is negative or not a number, or
 *               `step` is not above `0.0`
 */
native DiscTable:A3D_CreateDiscTable(Float:rolling = 0.05, Float:damping = 0.3, Float:stop = 0.01, Float:step = 0.1);

/**
 * @brief      Destroy a table of discs with its walls, pockets, discs and steps.
 *
 * @param      tableid  The table.
 *
 * @return     - `true` the table was destroyed
 *             - `false` the table does not exist
 */
native bool:A3D_DestroyDiscTable(DiscTable:tableid);

/**
 * @brief      Whether a table of discs exists.
 *
 * @param      tableid  The table.
 *
 * @return     - `true` the table exists
 *             - `false` the table does not exist
 */
native bool:A3D_IsValidDiscTable(DiscTable:tableid);

/**
 * @brief      Add a wall from one point to another. Discs bounce off both of
 *             its sides and off its ends.
 *
 * @param      tableid  The table.
 * @param      fromX    One end, on the X axis of the table.
 * @param      fromY    One end, on the Y axis.
 * @param      toX      The other end, on the X axis.
 * @param      toY      The other end, on the Y axis.
 * @param      bounce   Share of the speed into the wall that comes back.
 * @param      keep     Share of the speed along the wall that is kept.
 *
 * @return     - the index of the wall, counted from `0`
 *             - `-1` the table does not exist or a value is not a number
 */
native A3D_AddDiscWall(DiscTable:tableid, Float:fromX, Float:fromY, Float:toX, Float:toY, Float:bounce = 0.8, Float:keep = 0.95);

/**
 * @brief      Add a pocket. A disc whose edge comes within `radius` of its
 *             centre falls in and leaves the table.
 *
 * @param      tableid  The table.
 * @param      x        The centre, on the X axis of the table.
 * @param      y        The centre, on the Y axis.
 * @param      radius   How near the centre the edge of a disc falls in.
 *
 * @return     - the index of the pocket, counted from `0`
 *             - `-1` the table does not exist, a value is not a number or the
 *               radius is negative
 */
native A3D_AddDiscPocket(DiscTable:tableid, Float:x, Float:y, Float:radius);

/**
 * @brief      Add a disc on the table.
 *
 * @param      tableid  The table.
 * @param      x        Its centre, on the X axis of the table.
 * @param      y        Its centre, on the Y axis.
 * @param      radius   Its radius.
 * @param      bounce   Share of the speed of a knock that comes back, averaged
 *                      with the other disc's.
 *
 * @return     - the index of the disc, counted from `0`
 *             - `-1` the table does not exist, a value is not a number or the
 *               radius is not above `0.0`
 */
native A3D_AddDisc(DiscTable:tableid, Float:x, Float:y, Float:radius, Float:bounce = 0.95);

/**
 * @brief      Place a disc. A run leaves every disc where it stopped.
 *
 * @param      tableid  The table.
 * @param      disc     The disc.
 * @param      x        Its centre, on the X axis of the table.
 * @param      y        Its centre, on the Y axis.
 *
 * @return     - `true` the disc was placed
 *             - `false` the table or the disc does not exist, or a value is not
 *               a number
 */
native bool:A3D_SetDiscPosition(DiscTable:tableid, disc, Float:x, Float:y);

/**
 * @brief      Where a disc is, or where it fell in.
 *
 * @param      tableid  The table.
 * @param      disc     The disc.
 * @param      x        Its centre, on the X axis of the table.
 * @param      y        Its centre, on the Y axis.
 *
 * @return     - `true` the disc exists
 *             - `false` the table or the disc does not exist
 */
native bool:A3D_GetDiscPosition(DiscTable:tableid, disc, &Float:x, &Float:y);

/**
 * @brief      Put a disc back on the table or take it off. A run takes off
 *             the discs that fall in a pocket.
 *
 * @param      tableid  The table.
 * @param      disc     The disc.
 * @param      onTable  Whether it is on the table.
 *
 * @return     - `true` the disc exists
 *             - `false` the table or the disc does not exist
 */
native bool:A3D_SetDiscOnTable(DiscTable:tableid, disc, bool:onTable);

/**
 * @brief      Whether a disc is on the table.
 *
 * @param      tableid  The table.
 * @param      disc     The disc.
 *
 * @return     - `true` the disc is on the table
 *             - `false` it is off the table, or the table or the disc does not
 *               exist
 */
native bool:A3D_IsDiscOnTable(DiscTable:tableid, disc);

/**
 * @brief      Set a disc moving and work out every step until all discs stop,
 *             replacing the steps of the last run.
 *
 * Steps come in the order of their time. Each disc that moves has a first
 * step where it starts and one more wherever its speed changes: a drop of
 * speed, a knock, a wall or a pocket. Contacts are exact between drops of
 * speed.
 *
 * @param      tableid    The table.
 * @param      disc       The disc set moving.
 * @param      velocityX  Its speed on the X axis, in m/s.
 * @param      velocityY  Its speed on the Y axis, in m/s.
 * @param      limit      Seconds after which every disc is stopped.
 * @param      steps      Most steps kept, `65536` at most. The run stops every
 *                        disc when it nears them.
 *
 * @return     - the number of steps
 *             - `0` the table or the disc does not exist, the disc is off the
 *               table, a value is not a number, `limit` is not above `0.0` or
 *               `steps` is under four for each disc
 */
native A3D_RunDiscTable(DiscTable:tableid, disc, Float:velocityX, Float:velocityY, Float:limit = 20.0, steps = 4096);

/**
 * @brief      The number of steps of the last run.
 *
 * @param      tableid  The table.
 *
 * @return     - the number of steps
 *             - `0` there was no run, or the table does not exist
 */
native A3D_GetDiscStepCount(DiscTable:tableid);

/**
 * @brief      A step of the last run.
 *
 * @param      tableid  The table.
 * @param      step     The step, counted from `0`.
 * @param      disc     Disc of the step.
 * @param      kind     What happened.
 * @param      time     Milliseconds after the start of the run.
 * @param      x        Where the disc is, on the X axis.
 * @param      y        Where the disc is, on the Y axis.
 * @param      next     The next step of the same disc, which it reaches in a
 *                      straight line at one speed, or `-1` when it stops here.
 * @param      other    The other disc of a knock, the wall or the pocket, or `-1`.
 * @param      speed    Speed of a knock or into a wall, in m/s.
 *
 * @return     - `true` the step exists
 *             - `false` the table or the step does not exist
 */
native bool:A3D_GetDiscStep(DiscTable:tableid, step, &disc, &A3D_DISC_STEP:kind, &time, &Float:x, &Float:y, &next, &other, &Float:speed);

/**
 * @brief      Find the nearest point of the navigation mesh, where a pedestrian can stand.
 *
 * @param      x      Point on the X axis.
 * @param      y      Point on the Y axis.
 * @param      z      Point on the Z axis.
 * @param      walkX  Point of the mesh on the X axis.
 * @param      walkY  Point of the mesh on the Y axis.
 * @param      walkZ  Point of the mesh on the Z axis.
 * @param      reach  How far to look across, in metres. Twice as far is looked up and down.
 *
 * @return     - `true` the mesh is within reach
 *             - `false` it is not, or there is no navigation mesh
 */
native bool:A3D_GetNearestWalkPoint(Float:x, Float:y, Float:z, &Float:walkX, &Float:walkY, &Float:walkZ, Float:reach = 3.0);

/**
 * @brief      Find a random point of the navigation mesh within a radius, which can be walked to from
 *             the centre, such as where an actor wanders next.
 *
 * @param      x       Centre on the X axis.
 * @param      y       Centre on the Y axis.
 * @param      z       Centre on the Z axis.
 * @param      radius  Distance from the centre, in metres.
 * @param      walkX   Point found on the X axis.
 * @param      walkY   Point found on the Y axis.
 * @param      walkZ   Point found on the Z axis.
 *
 * @return     - `true` a point was found
 *             - `false` the centre is off the mesh, or there is no navigation mesh
 */
native bool:A3D_GetRandomWalkPoint(Float:x, Float:y, Float:z, Float:radius, &Float:walkX, &Float:walkY, &Float:walkZ);

/**
 * @brief      Find where a straight walk between two points is stopped by a wall, a building, a
 *             ledge or the water.
 *
 * The walk follows the ground, up and down slopes and stairs. A start off the mesh stops it where it
 * starts.
 *
 * @param      fromX  Start on the X axis.
 * @param      fromY  Start on the Y axis.
 * @param      fromZ  Start on the Z axis.
 * @param      toX    End on the X axis.
 * @param      toY    End on the Y axis.
 * @param      toZ    End on the Z axis.
 * @param      x      Where the walk stops on the X axis.
 * @param      y      Where the walk stops on the Y axis.
 * @param      z      Where the walk stops on the Z axis.
 *
 * @return     - `true` the walk is stopped
 *             - `false` the way is clear
 */
native bool:A3D_WalkRayCast(Float:fromX, Float:fromY, Float:fromZ, Float:toX, Float:toY, Float:toZ, &Float:x = 0.0, &Float:y = 0.0, &Float:z = 0.0);

/**
 * @brief      Create four walls around a rectangle on the ground.
 *
 * @param      minX        West edge.
 * @param      minY        South edge.
 * @param      maxX        East edge.
 * @param      maxY        North edge.
 * @param      minZ        Bottom of the walls.
 * @param      maxZ        Top of the walls.
 * @param      walls       The four walls created, south, north, west and east.
 * @param      worldid     Virtual world they collide in, or `-1` for every world.
 * @param      width       Thickness of each wall, outside the rectangle.
 * @param      interiorid  Interior they collide in, or `-1` for every interior.
 *
 * @return     - `true` the four walls were created
 *             - `false` the rectangle is empty, or the world is full
 */
stock bool:A3D_CreateArea(Float:minX, Float:minY, Float:maxX, Float:maxY, Float:minZ, Float:maxZ, Physic:walls[4], worldid = -1, Float:width = 0.2, interiorid = -1) {
    if (maxX <= minX || maxY <= minY || maxZ <= minZ) {
        return false;
    }

    new const
        Float:sizeX = maxX - minX + width * 2.0,
        Float:sizeY = maxY - minY,
        Float:height = maxZ - minZ,
        Float:centreX = (minX + maxX) / 2.0,
        Float:centreY = (minY + maxY) / 2.0,
        Float:centreZ = (minZ + maxZ) / 2.0
    ;

    walls[0] = A3D_CreateStaticBox(sizeX, width, height, centreX, minY - width / 2.0, centreZ, 0.0, 0.0, 0.0, worldid, interiorid);
    walls[1] = A3D_CreateStaticBox(sizeX, width, height, centreX, maxY + width / 2.0, centreZ, 0.0, 0.0, 0.0, worldid, interiorid);
    walls[2] = A3D_CreateStaticBox(width, sizeY, height, minX - width / 2.0, centreY, centreZ, 0.0, 0.0, 0.0, worldid, interiorid);
    walls[3] = A3D_CreateStaticBox(width, sizeY, height, maxX + width / 2.0, centreY, centreZ, 0.0, 0.0, 0.0, worldid, interiorid);

    for (new i; i != 4; ++i) {
        if (walls[i] == INVALID_PHYSIC_ID) {
            for (new j; j != 4; ++j) {
                A3D_DestroyObject(walls[j]);
            }

            return false;
        }
    }

    return true;
}

/**
 * # Events
 */

/**
 * @brief      A moving physics object hit something faster than its collision speed.
 *
 * @param      physicid  Physics object that hit.
 * @param      type      What it hit.
 * @param      hitid     Model of the map object, or the physics object, static object, player,
 *                       vehicle or actor it hit.
 * @param      x         Point of contact on the X axis.
 * @param      y         Point of contact on the Y axis.
 * @param      z         Point of contact on the Z axis.
 * @param      speed     Speed of the impact, in metres per second.
 */
forward A3D_OnCollided(Physic:physicid, A3D_HIT:type, hitid, Float:x, Float:y, Float:z, Float:speed);

/**
 * @brief      A moving physics object came to rest, or fell below `3dandreas.floor` and was
 *             stopped there.
 *
 * @param      physicid  Physics object that stopped.
 * @param      x         Position on the X axis.
 * @param      y         Position on the Y axis.
 * @param      z         Position on the Z axis.
 */
forward A3D_OnStopped(Physic:physicid, Float:x, Float:y, Float:z);

/**
 * @brief      A static object or zone reached the end of the move `A3D_MoveObject` gave it, or a moving
 *             object is where `A3D_TurnHinge` or `A3D_SetRopeLength` took it.
 *
 * @param      physicid  Physics object that arrived.
 */
forward A3D_OnMoved(Physic:physicid);

/**
 * @brief      A joint had to hold more than `A3D_SetJointStrength` allows and broke.
 *
 * @param      jointid   Joint that broke, which no longer exists.
 * @param      physicid  Physics object it held.
 */
forward A3D_OnJointBroken(Joint:jointid, Physic:physicid);

/**
 * @brief      A moving physics object entered a zone.
 *
 * @param      zoneid    Zone it entered.
 * @param      physicid  Physics object that entered.
 */
forward A3D_OnEntered(Physic:zoneid, Physic:physicid);

/**
 * @brief      A moving physics object left a zone.
 *
 * @param      zoneid    Zone it left.
 * @param      physicid  Physics object that left.
 */
forward A3D_OnLeft(Physic:zoneid, Physic:physicid);

/**
 * @brief      A player reached the end of the route shown to them. The route stays on the map until it
 *             is hidden or destroyed.
 *
 * @param      playerid  Player who arrived.
 * @param      routeid   Route they followed.
 */
forward A3D_OnRouteArrived(playerid, Route:routeid);

/**
 * @brief      A player strayed from the route shown to them.
 *
 * A player strays when they are 30 metres farther from the route than the nearest they have been to
 * it, so a route shown to a player who is away from it, as in a car park beside the road, waits
 * until they move off. It is not called again until they come back within 15 metres of that
 * distance.
 *
 * @param      playerid  Player who strayed.
 * @param      routeid   Route they left.
 * @param      distance  Distance from the player to the route.
 */
forward A3D_OnRouteLeft(playerid, Route:routeid, Float:distance);

/**
 * @brief      A player moved along the route shown to them: the next turn or the distance to it
 *             changed.
 *
 * It comes at most five times a second, when the next turn changes or the distance to it passes a
 * multiple of ten metres, and not while the player is away from the route. It suits a text that
 * tells the next turn without a timer.
 *
 * @param      playerid      Player shown the route.
 * @param      routeid       Route they follow.
 * @param      remaining     Distance left to the end of the route, in metres.
 * @param      turn          The next turn, or `A3D_TURN_NONE` when the end comes next.
 * @param      turnDistance  Distance to the next turn, or to the end when none is left.
 */
forward A3D_OnRouteAdvanced(playerid, Route:routeid, Float:remaining, A3D_TURN:turn, Float:turnDistance);

/**
 * # Calls
 */

#if !defined _INC_open_mp
    /**
     * Never called. The plugin of SA-MP calls these natives of the server
     * itself, which a plugin is not given: the server writes each one into the
     * native table of every script that names it, where the plugin reads it.
     */
    forward @A3D_ServerNatives();
    public @A3D_ServerNatives() {
        new
            Float:value,
            keys
        ;

        GetPlayerPoolSize();
        IsPlayerConnected(0);
        IsPlayerNPC(0);
        GetPlayerState(0);
        GetPlayerPos(0, value, value, value);
        GetPlayerVelocity(0, value, value, value);
        GetPlayerVirtualWorld(0);
        GetPlayerInterior(0);
        GetPlayerVehicleID(0);
        GetPlayerPing(0);
        GetPlayerKeys(0, keys, keys, keys);
        GetPlayerFacingAngle(0, value);
        GetPlayerCameraPos(0, value, value, value);
        GetPlayerCameraFrontVector(0, value, value, value);
        GetPlayerCameraZoom(0);
        GetPlayerCameraAspectRatio(0);
        GetVehiclePoolSize();
        GetVehicleModel(0);
        GetVehiclePos(0, value, value, value);
        GetVehicleRotationQuat(0, value, value, value, value);
        GetVehicleVelocity(0, value, value, value);
        GetVehicleVirtualWorld(0);
        GetVehicleZAngle(0, value);
        SetVehicleVelocity(0, 0.0, 0.0, 0.0);
        GetActorPoolSize();
        IsValidActor(0);
        GetActorPos(0, value, value, value);
        GetActorVirtualWorld(0);
        CreateObject(0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        IsValidObject(0);
        GetObjectModel(0);
        IsObjectMoving(0);
        StopObject(0);
        SetObjectPos(0, 0.0, 0.0, 0.0);
        SetObjectRot(0, 0.0, 0.0, 0.0);
        MoveObject(0, 0.0, 0.0, 0.0, 0.0);
        DestroyObject(0);
        GangZoneCreate(0.0, 0.0, 0.0, 0.0);
        GangZoneShowForPlayer(0, 0, 0);
        GangZoneHideForPlayer(0, 0);
        GangZoneDestroy(0);

        return 0;
    }
#endif

#if defined _streamer_included
    /**
     * Moves the dynamic object of a body for the component. The streamer starts
     * a move from the position it stored last, which trails an object that is
     * still moving, so the position is read first to bring it up to date. One
     * that only turns is put `ahead` of its way, a share of it, at once.
     */
    forward @A3D_MoveDynamicObject(STREAMER_TAG_OBJECT:objectid, Float:x, Float:y, Float:z, Float:speed, Float:rx, Float:ry, Float:rz, Float:ahead);
    public @A3D_MoveDynamicObject(STREAMER_TAG_OBJECT:objectid, Float:x, Float:y, Float:z, Float:speed, Float:rx, Float:ry, Float:rz, Float:ahead) {
        if (speed > 0.0) {
            new
                Float:atX,
                Float:atY,
                Float:atZ
            ;

            GetDynamicObjectPos(objectid, atX, atY, atZ);

            if (ahead > 0.0) {
                SetDynamicObjectPos(objectid, atX, atY, atZ);
            }

            MoveDynamicObject(objectid, x, y, z, speed, rx, ry, rz);

            if (ahead > 0.0) {
                SetDynamicObjectPos(objectid, atX + (x - atX) * ahead, atY + (y - atY) * ahead, atZ + (z - atZ) * ahead);
            }

            return 1;
        }

        if (IsDynamicObjectMoving(objectid)) {
            StopDynamicObject(objectid);
        }

        SetDynamicObjectPos(objectid, x, y, z);
        SetDynamicObjectRot(objectid, rx, ry, rz);

        return 1;
    }

    forward @A3D_GetDynamicObjectModel(STREAMER_TAG_OBJECT:objectid);
    public @A3D_GetDynamicObjectModel(STREAMER_TAG_OBJECT:objectid) {
        return Streamer_GetIntData(STREAMER_TYPE_OBJECT, objectid, E_STREAMER_MODEL_ID);
    }

    forward @A3D_GetDynamicObjectID(playerid, STREAMER_TAG_OBJECT:objectid);
    public @A3D_GetDynamicObjectID(playerid, STREAMER_TAG_OBJECT:objectid) {
        return Streamer_GetItemInternalID(playerid, STREAMER_TYPE_OBJECT, objectid);
    }

    forward @A3D_GetDynamicObjectLimit(playerid);
    public @A3D_GetDynamicObjectLimit(playerid) {
        return Streamer_GetVisibleItems(STREAMER_TYPE_OBJECT, playerid);
    }

    forward @A3D_CountDynamicObjects(playerid);
    public @A3D_CountDynamicObjects(playerid) {
        return Streamer_CountVisibleItems(playerid, STREAMER_TYPE_OBJECT);
    }

    /**
     * Makes what the dynamic object of a body will be attached to, shown to whom that is and before it.
     */
    forward @A3D_MakeDynamicCarrier(STREAMER_TAG_OBJECT:objectid, modelid, Float:x, Float:y, Float:z, Float:rx, Float:ry, Float:rz);
    public @A3D_MakeDynamicCarrier(STREAMER_TAG_OBJECT:objectid, modelid, Float:x, Float:y, Float:z, Float:rx, Float:ry, Float:rz) {
        static const
            lists[] = { E_STREAMER_WORLD_ID, E_STREAMER_INTERIOR_ID, E_STREAMER_PLAYER_ID, E_STREAMER_AREA_ID }
        ;

        static
            values[MAX_PLAYERS]
        ;

        if (!IsValidDynamicObject(objectid)) {
            return 0;
        }

        new
            Float:distance
        ;

        Streamer_GetFloatData(STREAMER_TYPE_OBJECT, objectid, E_STREAMER_STREAM_DISTANCE, distance);

        new const
            STREAMER_TAG_OBJECT:carrierid = CreateDynamicObject(modelid, x, y, z, rx, ry, rz, .streamdistance = distance, .priority = Streamer_GetIntData(STREAMER_TYPE_OBJECT, objectid, E_STREAMER_PRIORITY) + 1)
        ;

        for (new i; i != sizeof (lists); ++i) {
            new const
                length = Streamer_GetArrayDataLength(STREAMER_TYPE_OBJECT, objectid, lists[i])
            ;

            if (length > 0) {
                Streamer_GetArrayData(STREAMER_TYPE_OBJECT, objectid, lists[i], values);
                Streamer_SetArrayData(STREAMER_TYPE_OBJECT, carrierid, lists[i], values, min(length, sizeof (values)));
            }
        }

        return _:carrierid;
    }

    /**
     * Attaches the dynamic object of a body to its carrier. The streamer leaves an object where it is for who
     * does not see what it is attached to, so whoever sees it gets the carrier first, or it is destroyed. The
     * ids of players are below `players`.
     */
    forward @A3D_CarryDynamicObject(STREAMER_TAG_OBJECT:objectid, STREAMER_TAG_OBJECT:carrierid, Float:offsetX, Float:offsetY, Float:offsetZ, Float:rx, Float:ry, Float:rz, bool:turns, players);
    public @A3D_CarryDynamicObject(STREAMER_TAG_OBJECT:objectid, STREAMER_TAG_OBJECT:carrierid, Float:offsetX, Float:offsetY, Float:offsetZ, Float:rx, Float:ry, Float:rz, bool:turns, players) {
        for (new i; i < players; ++i) {
            if (!IsPlayerConnected(i) || !Streamer_IsItemVisible(i, STREAMER_TYPE_OBJECT, objectid) || Streamer_IsItemVisible(i, STREAMER_TYPE_OBJECT, carrierid)) {
                continue;
            }

            Streamer_Update(i, STREAMER_TYPE_OBJECT);

            if (Streamer_IsItemVisible(i, STREAMER_TYPE_OBJECT, objectid) && !Streamer_IsItemVisible(i, STREAMER_TYPE_OBJECT, carrierid)) {
                DestroyDynamicObject(carrierid);

                return 0;
            }
        }

        if (IsDynamicObjectMoving(objectid)) {
            StopDynamicObject(objectid);
        }

        AttachDynamicObjectToObject(objectid, _:carrierid, offsetX, offsetY, offsetZ, rx, ry, rz, _:turns);

        return 1;
    }

    forward @A3D_LetGoDynamicObject(STREAMER_TAG_OBJECT:objectid, STREAMER_TAG_OBJECT:carrierid, Float:x, Float:y, Float:z, Float:rx, Float:ry, Float:rz);
    public @A3D_LetGoDynamicObject(STREAMER_TAG_OBJECT:objectid, STREAMER_TAG_OBJECT:carrierid, Float:x, Float:y, Float:z, Float:rx, Float:ry, Float:rz) {
        if (IsValidDynamicObject(objectid)) {
            if (IsDynamicObjectMoving(objectid)) {
                StopDynamicObject(objectid);
            }

            SetDynamicObjectPos(objectid, x, y, z);
            SetDynamicObjectRot(objectid, rx, ry, rz);
            Streamer_SetIntData(STREAMER_TYPE_OBJECT, objectid, E_STREAMER_ATTACHED_OBJECT, INVALID_STREAMER_ID);
        }

        DestroyDynamicObject(carrierid);

        return 1;
    }
#endif
