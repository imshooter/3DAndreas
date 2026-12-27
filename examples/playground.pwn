#define FILTERSCRIPT

#include <open.mp>
#include <3DAndreas>

/**
 * A filterscript to try 3DAndreas in game. Every command works where the player stands.
 *
 * - `/ball` throws a beach ball where the camera looks.
 * - `/crate` drops a cardboard box in front of the player, with the physics the game gives it.
 * - `/look` names what the camera looks at and its surface.
 * - `/ground` gives the height and the surface of the ground under the player.
 * - `/inside` tells whether the player stands inside the collision of the map.
 * - `/water` gives the level of the water where the player stands.
 * - `/spot` moves the player to a free spot on the ground nearby.
 * - `/throw` marks where a grenade thrown where the camera looks would land.
 * - `/blast` pushes every physics object within ten metres away.
 * - `/door` puts up a wall with a door of the game in it, and `/door 1495` one with that model.
 * - `/gate` hangs a gate that opens to both sides and closes by itself.
 * - `/lock` locks the door or the gate the camera looks at, or unlocks it.
 * - `/barrier` puts up a barrier, and `/raise` raises or lowers it.
 * - `/crane` hangs a crate from a rope, and `/cut` lets it fall.
 * - `/clear` destroys the objects the player created.
 *
 * The playground keeps the last `PLAYGROUND_OBJECTS` objects and destroys the oldest to make room.
 */

#define PLAYGROUND_OBJECTS (64)
#define PLAYGROUND_OWNER (0)
#define PLAYGROUND_PROP (1)

#define WALL_MODEL (19383)
#define WALL_MIDDLE (1.75)
#define DOOR_MODEL (1502)
#define DOOR_HINGE (0.74)

#define GATE_MODEL (19870)
#define GATE_MIDDLE (1.85)
#define GATE_REACH (2.4)
#define GATE_MASS (40.0)

#define BARRIER_MODEL (968)
#define BARRIER_POST_MODEL (966)
#define BARRIER_HEIGHT (0.75)
#define BARRIER_REACH (3.5)

#define LOAD_MODEL (3798)
#define LOAD_HEIGHT (2.0)
#define LOAD_MASS (400.0)
#define ROPE_MODEL (19088)
#define ROPE_LENGTH (2.986)
#define CRANE_HEIGHT (6.0)

static
    Physic:gObjects[PLAYGROUND_OBJECTS] = { INVALID_PHYSIC_ID, ... },
    gNextObject,
    Joint:gBarrier = INVALID_JOINT_ID,
    Joint:gCrane = INVALID_JOINT_ID
;

static const gHitName[A3D_HIT][] = {
    "the map",
    "a physics object",
    "a static object",
    "a player",
    "a vehicle",
    "the water",
    "an actor"
};

static stock Discard(slot) {
    if (!A3D_IsValidObject(gObjects[slot])) {
        return;
    }

    DestroyObject(A3D_GetExtra(gObjects[slot], PLAYGROUND_PROP));
    A3D_DestroyObject(gObjects[slot]);
    gObjects[slot] = INVALID_PHYSIC_ID;
}

/**
 * `prop` is an object that goes with the physics object, such as the rope it hangs from.
 */
static stock Keep(playerid, Physic:physicid, prop = INVALID_OBJECT_ID) {
    Discard(gNextObject);
    A3D_SetExtra(physicid, PLAYGROUND_OWNER, playerid);
    A3D_SetExtra(physicid, PLAYGROUND_PROP, prop);
    gObjects[gNextObject] = physicid;
    gNextObject = (gNextObject + 1) % PLAYGROUND_OBJECTS;
}

/**
 * The ground `distance` metres in front of a player, `aside` metres to their right.
 */
static stock GetSpotInFront(playerid, Float:distance, Float:aside, &Float:x, &Float:y, &Float:z, &Float:angle) {
    GetPlayerPos(playerid, x, y, z);
    GetPlayerFacingAngle(playerid, angle);
    x += aside * floatcos(angle, degrees) - distance * floatsin(angle, degrees);
    y += aside * floatsin(angle, degrees) + distance * floatcos(angle, degrees);
    A3D_FindGround(x, y, z + 1.0, z);
}

static stock ThrowBall(playerid) {
    new
        Float:x,
        Float:y,
        Float:z,
        Float:frontX,
        Float:frontY,
        Float:frontZ,
        Physic:ball
    ;

    GetPlayerPos(playerid, x, y, z);
    GetPlayerCameraFrontVector(playerid, frontX, frontY, frontZ);
    ball = A3D_CreateSphere(1598, 0.3, x + frontX, y + frontY, z + 0.6, 0.5, GetPlayerVirtualWorld(playerid));

    if (ball == INVALID_PHYSIC_ID) {
        SendClientMessage(playerid, -1, "The ball could not be created.");

        return;
    }

    A3D_SetBounce(ball, 0.8);
    A3D_SetBuoyancy(ball, 4.0);
    A3D_SetVelocity(ball, frontX * 12.0, frontY * 12.0, frontZ * 12.0 + 2.0);
    Keep(playerid, ball);
}

static stock DropCrate(playerid) {
    new
        Float:x,
        Float:y,
        Float:z,
        Float:angle,
        Float:mass,
        Float:bounce,
        Float:buoyancy,
        Float:damping,
        Physic:crate
    ;

    GetPlayerPos(playerid, x, y, z);
    GetPlayerFacingAngle(playerid, angle);
    A3D_GetModelPhysics(1220, mass, bounce, buoyancy, damping);
    crate = A3D_CreateObject(1220, x - 2.0 * floatsin(angle, degrees), y + 2.0 * floatcos(angle, degrees), z + 1.5, 0.0, 0.0, angle, mass, GetPlayerVirtualWorld(playerid));

    if (crate == INVALID_PHYSIC_ID) {
        SendClientMessage(playerid, -1, "The crate could not be created.");

        return;
    }

    A3D_SetBounce(crate, bounce);
    A3D_SetBuoyancy(crate, buoyancy);
    A3D_SetDamping(crate, damping, 0.3);
    Keep(playerid, crate);
}

static stock Look(playerid) {
    new
        Float:x,
        Float:y,
        Float:z,
        A3D_HIT:type,
        hitid,
        material,
        surface[32],
        message[144]
    ;

    if (!A3D_GetPlayerTarget(playerid, x, y, z, type, hitid, material, 300.0, A3D_COLLIDE_ALL | A3D_COLLIDE_WATER)) {
        SendClientMessage(playerid, -1, "Nothing within 300 metres.");

        return;
    }

    if (type == A3D_HIT_WATER) {
        surface = "water";
    } else if (!A3D_GetMaterialName(material, surface)) {
        surface = "no surface";
    }

    format(message, sizeof (message), "You look at %s (id %i) at %.2f, %.2f, %.2f, %s.", gHitName[type], hitid, x, y, z, surface);
    SendClientMessage(playerid, -1, message);
}

static stock Ground(playerid) {
    new
        Float:x,
        Float:y,
        Float:z,
        Float:groundX,
        Float:groundY,
        Float:groundZ,
        A3D_HIT:type,
        hitid,
        material,
        surface[32],
        message[144]
    ;

    GetPlayerPos(playerid, x, y, z);

    if (!A3D_RayCast(x, y, z, x, y, z - 100.0, groundX, groundY, groundZ, type, hitid, material, GetPlayerVirtualWorld(playerid), A3D_COLLIDE_MAP | A3D_COLLIDE_STATIC)) {
        SendClientMessage(playerid, -1, "No ground within 100 metres.");

        return;
    }

    if (!A3D_GetMaterialName(material, surface)) {
        surface = "no surface";
    }

    format(message, sizeof (message), "The ground is at %.2f, %.2f metres below you, made of %s.", groundZ, z - groundZ, surface);
    SendClientMessage(playerid, -1, message);
}

static stock Inside(playerid) {
    new
        Float:x,
        Float:y,
        Float:z,
        Float:depth,
        message[144]
    ;

    GetPlayerPos(playerid, x, y, z);

    if (!A3D_IsPointInsideMap(x, y, z, depth, GetPlayerVirtualWorld(playerid))) {
        SendClientMessage(playerid, -1, "You stand in the open.");

        return;
    }

    format(message, sizeof (message), "You are inside the map, %.2f metres under its surface.", depth);
    SendClientMessage(playerid, -1, message);
}

static stock Water(playerid) {
    new
        Float:x,
        Float:y,
        Float:z,
        Float:level,
        Float:depth,
        message[144]
    ;

    GetPlayerPos(playerid, x, y, z);

    if (!A3D_GetWaterLevel(x, y, level)) {
        SendClientMessage(playerid, -1, "No water covers this place.");

        return;
    }

    if (A3D_IsPointInWater(x, y, z, depth)) {
        format(message, sizeof (message), "The water is at %.2f, you are %.2f metres under it.", level, depth);
    } else {
        format(message, sizeof (message), "The water is at %.2f, you are out of it.", level);
    }

    SendClientMessage(playerid, -1, message);
}

static stock Spot(playerid) {
    new
        Float:x,
        Float:y,
        Float:z,
        Float:spotX,
        Float:spotY,
        Float:spotZ
    ;

    GetPlayerPos(playerid, x, y, z);

    if (!A3D_FindRandomPoint(x, y, z, 15.0, spotX, spotY, spotZ, 5.0, 0.6, GetPlayerVirtualWorld(playerid))) {
        SendClientMessage(playerid, -1, "No free spot within 15 metres.");

        return;
    }

    SetPlayerPos(playerid, spotX, spotY, spotZ + 1.0);
}

static stock Throw(playerid) {
    new
        Float:x,
        Float:y,
        Float:z,
        Float:frontX,
        Float:frontY,
        Float:frontZ,
        Float:hitX,
        Float:hitY,
        Float:hitZ,
        Float:time,
        A3D_HIT:type,
        hitid,
        material,
        message[144]
    ;

    GetPlayerPos(playerid, x, y, z);
    GetPlayerCameraFrontVector(playerid, frontX, frontY, frontZ);

    if (!A3D_PredictTrajectory(x, y, z + 0.7, frontX * 15.0, frontY * 15.0, frontZ * 15.0 + 4.0, hitX, hitY, hitZ, time, type, hitid, material, 0.1, .worldid = GetPlayerVirtualWorld(playerid), .flags = A3D_COLLIDE_ALL & ~A3D_COLLIDE_PLAYERS)) {
        SendClientMessage(playerid, -1, "The grenade would not land within ten seconds.");

        return;
    }

    SetPlayerCheckpoint(playerid, hitX, hitY, hitZ, 1.0);
    format(message, sizeof (message), "The grenade would land on %s after %.2f seconds.", gHitName[type], time);
    SendClientMessage(playerid, -1, message);
}

static stock Blast(playerid) {
    new
        Float:x,
        Float:y,
        Float:z,
        message[144]
    ;

    GetPlayerPos(playerid, x, y, z);
    format(message, sizeof (message), "%i objects pushed.", A3D_CreateExplosion(x, y, z, 10.0, 40.0, GetPlayerVirtualWorld(playerid)));
    SendClientMessage(playerid, -1, message);
}

static stock BuildDoor(playerid, modelid) {
    new
        Float:x,
        Float:y,
        Float:z,
        Float:angle
    ;

    GetSpotInFront(playerid, 3.0, -DOOR_HINGE, x, y, z, angle);

    new const
        worldid = GetPlayerVirtualWorld(playerid),
        Physic:door = A3D_CreateObject(modelid, x, y, z, 0.0, 0.0, angle, .worldid = worldid)
    ;

    if (A3D_CreateDoor(door) == INVALID_JOINT_ID) {
        SendClientMessage(playerid, -1, "That model cannot be a door.");

        return;
    }

    Keep(playerid, door);
    x += DOOR_HINGE * floatcos(angle, degrees);
    y += DOOR_HINGE * floatsin(angle, degrees);
    z += WALL_MIDDLE;
    angle -= 90.0;
    Keep(
        playerid,
        A3D_CreateStaticObject(WALL_MODEL, x, y, z, 0.0, 0.0, angle, .worldid = worldid),
        CreateObject(WALL_MODEL, x, y, z, 0.0, 0.0, angle)
    );
}

static stock BuildGate(playerid) {
    new
        Float:x,
        Float:y,
        Float:z,
        Float:angle
    ;

    GetSpotInFront(playerid, 4.0, -GATE_REACH, x, y, z, angle);
    z += GATE_MIDDLE;

    new const
        Physic:gate = A3D_CreateObject(GATE_MODEL, x, y, z, 0.0, 0.0, angle, GATE_MASS, GetPlayerVirtualWorld(playerid)),
        Joint:hinge = A3D_CreateHinge(gate, x, y, z, .lowest = -90.0, .highest = 90.0)
    ;

    A3D_SetCollisions(gate, A3D_COLLIDE_ALL & ~A3D_COLLIDE_MAP);
    A3D_SetDamping(gate, 1.0, 1.0);
    A3D_SetHingePull(hinge, 40.0, 30.0);
    Keep(playerid, gate);
}

static stock BuildBarrier(playerid) {
    new
        Float:x,
        Float:y,
        Float:z,
        Float:angle
    ;

    GetSpotInFront(playerid, 4.0, -BARRIER_REACH, x, y, z, angle);

    new const
        Physic:arm = A3D_CreateObject(BARRIER_MODEL, x, y, z + BARRIER_HEIGHT, 0.0, 90.0, angle, .worldid = GetPlayerVirtualWorld(playerid))
    ;

    gBarrier = A3D_CreateHinge(
        arm,

        x,
        y,
        z + BARRIER_HEIGHT,

        floatsin(angle, degrees),
        -floatcos(angle, degrees),
        0.0,

        .lowest = 0.0,
        .highest = 90.0
    );
    A3D_LockHinge(gBarrier);
    Keep(playerid, arm, CreateObject(BARRIER_POST_MODEL, x, y, z, 0.0, 0.0, angle + 180.0));
}

static stock RaiseBarrier(playerid) {
    if (!A3D_IsValidJoint(gBarrier)) {
        SendClientMessage(playerid, -1, "There is no barrier. Put one up with /barrier.");

        return;
    }

    A3D_TurnHinge(gBarrier, A3D_GetHingeAngle(gBarrier) < 45.0 ? 90.0 : 0.0, 45.0);
}

static stock BuildCrane(playerid) {
    new const
        Float:reach = LOAD_HEIGHT + ROPE_LENGTH
    ;

    new
        Float:x,
        Float:y,
        Float:z,
        Float:angle
    ;

    GetSpotInFront(playerid, 6.0, 0.0, x, y, z, angle);
    z += CRANE_HEIGHT;

    new const
        Physic:load = A3D_CreateObject(LOAD_MODEL, x, y, z - reach, 0.0, 0.0, angle, LOAD_MASS, GetPlayerVirtualWorld(playerid)),
        rope = CreateObject(ROPE_MODEL, x, y, z, 0.0, 0.0, angle)
    ;

    AttachObjectToObject(rope, A3D_GetObjectID(load), 0.0, 0.0, reach, 0.0, 0.0, 0.0);
    gCrane = A3D_CreateRope(load, x, y, z, .offsetZ = reach);
    Keep(playerid, load, rope);
}

static stock CutLoose(playerid) {
    if (!A3D_DestroyJoint(gCrane)) {
        SendClientMessage(playerid, -1, "Nothing hangs. Hang a crate with /crane.");

        return;
    }

    gCrane = INVALID_JOINT_ID;
}

static stock Lock(playerid) {
    new
        Float:x,
        Float:y,
        Float:z,
        A3D_HIT:type,
        hitid
    ;

    if (!A3D_GetPlayerTarget(playerid, x, y, z, type, hitid) || type != A3D_HIT_OBJECT) {
        SendClientMessage(playerid, -1, "Look at a door or a gate.");

        return;
    }

    new const
        Joint:hinge = A3D_GetHinge(Physic:hitid),
        bool:locked = !A3D_IsHingeLocked(hinge)
    ;

    if (!A3D_LockHinge(hinge, locked)) {
        SendClientMessage(playerid, -1, "It hangs on no hinge.");

        return;
    }

    SendClientMessage(playerid, -1, locked ? "Locked. The six models the game swings by itself, such as 1502, open anyway." : "Unlocked.");
}

static stock Clear(playerid) {
    new
        count,
        message[144]
    ;

    for (new i; i != PLAYGROUND_OBJECTS; ++i) {
        if (!A3D_IsValidObject(gObjects[i])) {
            continue;
        }

        if (A3D_GetExtra(gObjects[i], PLAYGROUND_OWNER) != playerid) {
            continue;
        }

        Discard(i);
        ++count;
    }

    format(message, sizeof (message), "%i objects destroyed.", count);
    SendClientMessage(playerid, -1, message);
}

public OnFilterScriptInit() {
    print("3DAndreas playground: /ball /crate /look /ground /inside /water /spot /throw /blast");
    print("  /door /gate /lock /barrier /raise /crane /cut /clear");

    return 1;
}

public OnPlayerCommandText(playerid, cmdtext[]) {
    if (strcmp(cmdtext, "/ball", true) == 0) {
        ThrowBall(playerid);

        return 1;
    }

    if (strcmp(cmdtext, "/crate", true) == 0) {
        DropCrate(playerid);

        return 1;
    }

    if (strcmp(cmdtext, "/look", true) == 0) {
        Look(playerid);

        return 1;
    }

    if (strcmp(cmdtext, "/ground", true) == 0) {
        Ground(playerid);

        return 1;
    }

    if (strcmp(cmdtext, "/inside", true) == 0) {
        Inside(playerid);

        return 1;
    }

    if (strcmp(cmdtext, "/water", true) == 0) {
        Water(playerid);

        return 1;
    }

    if (strcmp(cmdtext, "/spot", true) == 0) {
        Spot(playerid);

        return 1;
    }

    if (strcmp(cmdtext, "/throw", true) == 0) {
        Throw(playerid);

        return 1;
    }

    if (strcmp(cmdtext, "/blast", true) == 0) {
        Blast(playerid);

        return 1;
    }

    if (strcmp(cmdtext, "/door", true, 5) == 0) {
        new const
            modelid = strval(cmdtext[5])
        ;

        BuildDoor(playerid, modelid == 0 ? DOOR_MODEL : modelid);

        return 1;
    }

    if (strcmp(cmdtext, "/gate", true) == 0) {
        BuildGate(playerid);

        return 1;
    }

    if (strcmp(cmdtext, "/lock", true) == 0) {
        Lock(playerid);

        return 1;
    }

    if (strcmp(cmdtext, "/barrier", true) == 0) {
        BuildBarrier(playerid);

        return 1;
    }

    if (strcmp(cmdtext, "/raise", true) == 0) {
        RaiseBarrier(playerid);

        return 1;
    }

    if (strcmp(cmdtext, "/crane", true) == 0) {
        BuildCrane(playerid);

        return 1;
    }

    if (strcmp(cmdtext, "/cut", true) == 0) {
        CutLoose(playerid);

        return 1;
    }

    if (strcmp(cmdtext, "/clear", true) == 0) {
        Clear(playerid);

        return 1;
    }

    return 0;
}

public A3D_OnCollided(Physic:physicid, A3D_HIT:type, hitid, Float:x, Float:y, Float:z, Float:speed) {
    if (type != A3D_HIT_PLAYER) {
        return 1;
    }

    if (speed < 5.0) {
        return 1;
    }

    new
        ownerid = A3D_GetExtra(physicid, PLAYGROUND_OWNER),
        message[144]
    ;

    if (ownerid == hitid) {
        return 1;
    }

    if (!IsPlayerConnected(ownerid)) {
        return 1;
    }

    format(message, sizeof (message), "Your object hit player %i at %.1f metres per second.", hitid, speed);
    SendClientMessage(ownerid, -1, message);

    return 1;
}
