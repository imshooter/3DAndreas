#include <open.mp>
#include <omp_npc>
#include <3DAndreas>

/**
 * What the game would move by itself goes where an object that players do not see does, from when it is made.
 * It is where the server says it is, what carries it goes with it, and it stays carried whatever runs into it.
 * A container is only carried while it hangs from its top. No more than `carriers` are carried at once, and
 * what falls does so by `gravity`. What carries something has a higher id than that, whatever ids are free.
 */

#define BASE_X (500.0)
#define BASE_Y (500.0)
#define BASE_Z (400.0)
#define LANE (12.0)

#define CAR_AWAY (45.0)
#define CAR_SPEED (1.5)
#define THROWN (12.0)
#define BOT_AWAY (8.0)
#define REACH (4.986)
#define ROW (60)

enum {
    LANE_REST,
    LANE_THROWN,
    LANE_SLOW,
    LANE_CRATE,
    LANE_BIN,
    LANE_LOAD,
    LANE_GONE,
    LANE_FALLING,
    LANES
};

static
    Physic:gBody[LANES],
    Physic:gCrates[512],
    gFilled,
    gBots[LANES],
    gCars[LANES],
    Joint:gRope,
    gLost,
    gLetGo,
    gStarted,
    gChecks,
    gFailures
;

main() {}

static stock Check(bool:condition, const label[]) {
    gChecks += 1;

    if (!condition) {
        gFailures += 1;
        printf("[carriers] FAIL %s", label);
    }
}

static stock Float:LaneX(lane) {
    return BASE_X + float(lane) * LANE;
}

static stock GetCarrier(Physic:physicid) {
    new
        vehicleid,
        objectid = INVALID_OBJECT_ID,
        playerid
    ;

    GetObjectAttachedData(A3D_GetObjectID(physicid), vehicleid, objectid, playerid);

    return objectid;
}

static stock bool:IsCarried(Physic:physicid) {
    return GetCarrier(physicid) != INVALID_OBJECT_ID;
}

/**
 * How far the place the server has for the object of a body is from the body, and how far that of the
 * object that carries it is once the offset is added.
 */
static stock Float:GetApart(Physic:physicid, &Float:carrier) {
    new const
        objectid = A3D_GetObjectID(physicid),
        carrierid = GetCarrier(physicid)
    ;

    new
        Float:x,
        Float:y,
        Float:z,
        Float:objectX,
        Float:objectY,
        Float:objectZ,
        Float:carrierX,
        Float:carrierY,
        Float:carrierZ,
        Float:rx,
        Float:ry,
        Float:rz
    ;

    A3D_GetPosition(physicid, x, y, z);
    GetObjectPos(objectid, objectX, objectY, objectZ);
    GetObjectPos(carrierid, carrierX, carrierY, carrierZ);
    GetObjectRot(carrierid, rx, ry, rz);

    new
        Float:offsetX,
        Float:offsetY,
        Float:offsetZ
    ;

    GetObjectAttachedOffset(objectid, offsetX, offsetY, offsetZ);
    A3D_GetOffsetPosition(carrierX, carrierY, carrierZ, rx, ry, rz, offsetX, offsetY, offsetZ, carrierX, carrierY, carrierZ);
    carrier = VectorSize(x - carrierX, y - carrierY, z - carrierZ);

    return VectorSize(x - objectX, y - objectY, z - objectZ);
}

/**
 * Notes when anything that the game moves is not carried, even for a moment.
 */
forward @Carriers_Watch();
public @Carriers_Watch() {
    for (new i = LANE_THROWN; i <= LANE_BIN; ++i) {
        if (!IsCarried(gBody[i])) {
            gLetGo += 1;
        }
    }
}

static stock CheckRest() {
    new
        Float:carrier
    ;

    new const
        Float:object = GetApart(gBody[LANE_REST], carrier)
    ;

    Check(IsCarried(gBody[LANE_REST]), "a crate at rest is carried");
    Check(GetCarrier(gBody[LANE_REST]) > A3D_GetObjectID(gBody[LANE_REST]), "by what comes after it, also with lower ids free");
    printf("[carriers] the crate rests %.4f m from its object and %.4f from what carries it", object, carrier);
    Check(object < 0.001 && carrier < 0.004, "and is where the server says both are");
    A3D_SetPosition(gBody[LANE_REST], LaneX(LANE_REST), BASE_Y + 3.0, BASE_Z + 0.33);
    Check(GetApart(gBody[LANE_REST], carrier) < 0.001 && carrier < 0.001, "put elsewhere too");

    new const
        carrierid = GetCarrier(gBody[LANE_GONE])
    ;

    Check(IsValidObject(carrierid), "what carries a crate is an object");
    A3D_DestroyObject(gBody[LANE_GONE]);
    gBody[LANE_GONE] = INVALID_PHYSIC_ID;
    Check(!IsValidObject(carrierid), "which goes with it");
}

/**
 * More crates than may be carried, a row a second, as they have no carrier while too many move.
 */
forward @Carriers_Fill();
public @Carriers_Fill() {
    for (new i; i != ROW && gFilled != GetConsoleVarAsInt("3dandreas.carriers") + 5; ++i, ++gFilled) {
        gCrates[gFilled] = A3D_CreateObject(1220, LaneX(gFilled % ROW), BASE_Y + 100.0 + float(gFilled / ROW) * 5.0, BASE_Z + 0.33);
    }
}

static stock CheckLimit() {
    new const
        limit = GetConsoleVarAsInt("3dandreas.carriers")
    ;

    new
        carried
    ;

    for (new i; i != gFilled; ++i) {
        carried += _:IsCarried(gCrates[i]);
    }

    for (new i; i != LANES; ++i) {
        carried += _:(A3D_IsValidObject(gBody[i]) && IsCarried(gBody[i]));
    }

    printf("[carriers] %i of %i are carried at once, and %i may be", carried, gFilled, limit);
    Check(gFilled == limit + 5 && carried == limit, "no more are carried at once than may be");
}

forward @Carriers_Start();
public @Carriers_Start() {
    CheckRest();
    SetTimer("@Carriers_Fill", 1000, true);
    Check(floatabs(A3D_GetMass(gBody[LANE_BIN]) - 200.0) < 0.1, "a bin weighs what the game says");
    Check(IsCarried(gBody[LANE_BIN]), "a bin that only the game would move is carried");
    Check(IsCarried(gBody[LANE_LOAD]), "a container that hangs from its top is");
    A3D_DestroyJoint(gRope);
    Check(!IsCarried(gBody[LANE_LOAD]), "until it is cut loose");

    A3D_SetVelocity(gBody[LANE_THROWN], 0.0, THROWN, 1.0);
    A3D_SetVelocity(gBody[LANE_SLOW], 0.0, 4.0, 0.5);

    for (new i = LANE_CRATE; i <= LANE_BIN; ++i) {
        NPC_Move(gBots[i], LaneX(i), BASE_Y + 30.0, BASE_Z + 0.75, NPC_MOVE_TYPE_DRIVE, CAR_SPEED);
    }

    gStarted = GetTickCount();
    gBody[LANE_FALLING] = A3D_CreateSphere(-1, 0.2, LaneX(LANE_FALLING), BASE_Y + 60.0, BASE_Z + 60.0);
    A3D_SetDamping(gBody[LANE_FALLING], 0.0, 0.0);
    SetTimer("@Carriers_Watch", 1, true);
    SetTimer("@Carriers_Fallen", 1000, false);
    SetTimer("@Carriers_End", 12000, false);
}

forward @Carriers_Fallen();
public @Carriers_Fallen() {
    new
        Float:x,
        Float:y,
        Float:z
    ;

    A3D_GetVelocity(gBody[LANE_FALLING], x, y, z);

    new const
        Float:wanted = GetConsoleVarAsFloat("3dandreas.gravity") * float(GetTickCount() - gStarted) * 0.001
    ;

    printf("[carriers] what falls for a second does so at %.2f m/s, and %.2f are wanted", -z, wanted);
    Check(floatabs(-z - wanted) < 0.5, "what falls does so by the gravity of the settings");
}

static stock Float:GetWay(lane) {
    new
        Float:x,
        Float:y,
        Float:z
    ;

    A3D_GetPosition(gBody[lane], x, y, z);

    return y - BASE_Y;
}

static stock CheckPlace(lane, const what[]) {
    new
        Float:carrier
    ;

    new const
        Float:object = GetApart(gBody[lane], carrier),
        Float:way = GetWay(lane)
    ;

    printf("[carriers] %s moves %i, went %.1f m and rests %.4f m from its object and %.4f from what carries it", what, A3D_IsMoving(gBody[lane]), way, object, carrier);
    Check(way > 1.0, "what something ran into went on");
    Check(object < 0.001 && carrier < 0.004, "and rests where the server says it does");
}

forward @Carriers_End();
public @Carriers_End() {
    CheckLimit();
    Check(gLetGo == 0, "what is carried stays so, whatever comes at it");
    Check(GetWay(LANE_THROWN) < BOT_AWAY, "a ball that flies at someone comes back from them");
    CheckPlace(LANE_CRATE, "the crate the car came at");
    CheckPlace(LANE_BIN, "the bin the car came at");
    Check(gLost == 0, "nobody left their place");
    printf("[carriers] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");
}

public OnNPCSpawn(npcid) {
    NPC_SetInvulnerable(npcid);

    for (new i; i != LANES; ++i) {
        if (gBots[i] != npcid) {
            continue;
        }

        if (gCars[i] == INVALID_VEHICLE_ID) {
            NPC_SetPos(npcid, LaneX(i), BASE_Y + BOT_AWAY, BASE_Z + 1.0);
        } else {
            NPC_PutInVehicle(npcid, gCars[i], 0);
        }
    }

    return 1;
}

public OnNPCDestroy(npcid) {
    gLost += 1;

    return 1;
}

public OnGameModeInit() {
    A3D_CreateStaticBox(float(LANES) * LANE + 20.0, 120.0, 1.0, LaneX(LANES / 2), BASE_Y, BASE_Z - 0.5);
    A3D_CreateStaticBox(float(ROW) * LANE + 20.0, 60.0, 1.0, LaneX(ROW / 2), BASE_Y + 120.0, BASE_Z - 0.5);

    for (new i; i != LANES; ++i) {
        gBody[i] = INVALID_PHYSIC_ID;
        gCars[i] = INVALID_VEHICLE_ID;
        gBots[i] = INVALID_PLAYER_ID;
    }

    new
        holes[3]
    ;

    for (new i; i != sizeof (holes); ++i) {
        holes[i] = CreateObject(1220, BASE_X, BASE_Y, 0.0, 0.0, 0.0, 0.0);
    }

    gBody[LANE_REST]   = A3D_CreateObject(1220, LaneX(LANE_REST), BASE_Y, BASE_Z + 0.6, 0.0, 0.0, 30.0);
    gBody[LANE_THROWN] = A3D_CreateSphere(1598, 0.3, LaneX(LANE_THROWN), BASE_Y, BASE_Z + 0.3, 0.5);
    gBody[LANE_SLOW]   = A3D_CreateSphere(1598, 0.3, LaneX(LANE_SLOW), BASE_Y, BASE_Z + 0.3, 0.5);
    gBody[LANE_CRATE]  = A3D_CreateObject(1220, LaneX(LANE_CRATE), BASE_Y, BASE_Z + 0.33);
    gBody[LANE_BIN]    = A3D_CreateObject(1300, LaneX(LANE_BIN), BASE_Y, BASE_Z + 0.4);
    gBody[LANE_LOAD]   = A3D_CreateObject(3798, LaneX(LANE_LOAD), BASE_Y, BASE_Z + 3.0, 0.0, 0.0, 0.0, 400.0);
    gBody[LANE_GONE]   = A3D_CreateObject(1220, LaneX(LANE_GONE), BASE_Y, BASE_Z + 0.33);

    for (new i; i != sizeof (holes); ++i) {
        DestroyObject(holes[i]);
    }

    gRope = A3D_CreateRope(gBody[LANE_LOAD], LaneX(LANE_LOAD), BASE_Y, BASE_Z + 3.0 + REACH, .offsetZ = REACH);

    for (new i = LANE_CRATE; i <= LANE_BIN; ++i) {
        gCars[i] = CreateVehicle(411, LaneX(i), BASE_Y - CAR_AWAY, BASE_Z + 0.75, 0.0, -1, -1, -1);
    }

    for (new i = LANE_THROWN; i <= LANE_BIN; ++i) {
        new
            name[MAX_PLAYER_NAME + 1]
        ;

        format(name, sizeof (name), "Bot%i", i);
        gBots[i] = NPC_Create(name);
        NPC_Spawn(gBots[i]);
    }

    SetTimer("@Carriers_Start", 3000, false);

    return 1;
}
