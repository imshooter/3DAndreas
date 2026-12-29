#include <open.mp>
#include <streamer>
#include <3DAndreas>

/**
 * What a streamer object shows goes as one of the server does. What the game would move by itself goes where an
 * object that nobody sees does, which is gone with the body and leaves the object to the script, and anything
 * else moves by itself. Both end where the body rests. It takes the streamer beside 3DAndreas.
 */

#define BASE_X (500.0)
#define BASE_Y (500.0)
#define BASE_Z (400.0)
#define LANE (6.0)

enum {
    LANE_CRATE,
    LANE_BOX,
    LANE_SPHERE,
    LANE_GONE,
    LANE_LOST,
    LANE_SWAPPED,
    LANE_MOVED,
    LANES
};

static
    Physic:gBody[LANES],
    STREAMER_TAG_OBJECT:gObject[LANES],
    STREAMER_TAG_OBJECT:gCarrier,
    gChecks,
    gFailures
;

main() {}

static stock Check(bool:condition, const label[]) {
    gChecks += 1;

    if (!condition) {
        gFailures += 1;
        printf("[streamer] FAIL %s", label);
    }
}

static stock STREAMER_TAG_OBJECT:CarrierOf(STREAMER_TAG_OBJECT:objectid) {
    return STREAMER_TAG_OBJECT:Streamer_GetIntData(STREAMER_TYPE_OBJECT, objectid, E_STREAMER_ATTACHED_OBJECT);
}

static stock Show(lane, modelid, Physic:physicid, worldid = -1) {
    gBody[lane] = physicid;
    gObject[lane] = CreateDynamicObject(modelid, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, worldid);
    Check(A3D_AttachDynamicObject(physicid, _:gObject[lane]), "a streamer object shows a body");
}

static stock Physic:Drop(lane, modelid) {
    return A3D_CreateObject(modelid, BASE_X + float(lane) * LANE, BASE_Y, BASE_Z + 2.0, 10.0, 0.0, 30.0);
}

/**
 * Whether an object and what carries it are shown in one world alone, the same.
 */
static stock bool:SharesWorld(lane, worldid) {
    new const
        STREAMER_TAG_OBJECT:carrierid = CarrierOf(gObject[lane])
    ;

    return Streamer_GetArrayDataLength(STREAMER_TYPE_OBJECT, carrierid, E_STREAMER_WORLD_ID) == 1
        && Streamer_IsInArrayData(STREAMER_TYPE_OBJECT, carrierid, E_STREAMER_WORLD_ID, worldid)
        && Streamer_IsInArrayData(STREAMER_TYPE_OBJECT, gObject[lane], E_STREAMER_WORLD_ID, worldid);
}

/**
 * How far an object is from its body.
 */
static stock Float:GetApart(lane) {
    new
        Float:x,
        Float:y,
        Float:z,
        Float:objectX,
        Float:objectY,
        Float:objectZ
    ;

    A3D_GetPosition(gBody[lane], x, y, z);
    GetDynamicObjectPos(gObject[lane], objectX, objectY, objectZ);

    return VectorSize(x - objectX, y - objectY, z - objectZ);
}

forward @Streamer_Flying();
public @Streamer_Flying() {
    new const
        STREAMER_TAG_OBJECT:carrierid = CarrierOf(gObject[LANE_CRATE]),
        STREAMER_TAG_OBJECT:ball = CarrierOf(gObject[LANE_SPHERE])
    ;

    Check(IsValidDynamicObject(carrierid) && IsDynamicObjectMoving(carrierid), "a crate goes where another object does");
    Check(IsValidDynamicObject(ball) && IsDynamicObjectMoving(ball), "a shape without a model goes by the object that shows it");
    Check(!IsValidDynamicObject(CarrierOf(gObject[LANE_BOX])) && IsDynamicObjectMoving(gObject[LANE_BOX]), "what the game leaves alone moves by itself");
    Check(SharesWorld(LANE_MOVED, 7), "what carries an object is in its world");
    A3D_SetWorld(gBody[LANE_MOVED], 8);
    Streamer_SetIntData(STREAMER_TYPE_OBJECT, gObject[LANE_MOVED], E_STREAMER_WORLD_ID, 8);
}

forward @Streamer_Rested();
public @Streamer_Rested() {
    for (new i; i != LANES; ++i) {
        printf("[streamer] %i rests %.4f m from its object", i, GetApart(i));
        Check(!A3D_IsMoving(gBody[i]) && GetApart(i) < 0.004, "an object ends where its body rests");
    }

    Check(SharesWorld(LANE_MOVED, 8), "and follows it to another");

    new
        STREAMER_TAG_OBJECT:carrierid = CarrierOf(gObject[LANE_GONE])
    ;

    A3D_DestroyObject(gBody[LANE_GONE]);
    Check(!IsValidDynamicObject(carrierid), "what carries an object goes with the body");
    Check(IsValidDynamicObject(gObject[LANE_GONE]) && !IsValidDynamicObject(CarrierOf(gObject[LANE_GONE])), "and leaves the object to the script");

    carrierid = CarrierOf(gObject[LANE_LOST]);
    DestroyDynamicObject(gObject[LANE_LOST]);
    A3D_SetPosition(gBody[LANE_LOST], BASE_X, BASE_Y + 10.0, BASE_Z + 2.0);
    A3D_DestroyObject(gBody[LANE_LOST]);
    Check(!IsValidDynamicObject(carrierid), "also when the script destroyed the object first");

    gCarrier = CarrierOf(gObject[LANE_SWAPPED]);
    gObject[LANE_SWAPPED] = CreateDynamicObject(1220, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    A3D_AttachDynamicObject(gBody[LANE_SWAPPED], _:gObject[LANE_SWAPPED]);
    SetTimer("@Streamer_Swapped", 100, false);
}

forward @Streamer_Swapped();
public @Streamer_Swapped() {
    Check(!IsValidDynamicObject(gCarrier) && IsValidDynamicObject(CarrierOf(gObject[LANE_SWAPPED])), "another object may show a body");
    Check(GetApart(LANE_SWAPPED) < 0.004, "and is where the body is");
    printf("[streamer] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");
}

public OnGameModeInit() {
    A3D_CreateStaticBox(float(LANES) * LANE + 40.0, 60.0, 1.0, BASE_X, BASE_Y, BASE_Z - 0.5);
    Show(LANE_CRATE, 1220, Drop(LANE_CRATE, 1220));
    Show(LANE_BOX, 1575, A3D_CreateBox(1575, 0.3, 0.2, 0.2, BASE_X + float(LANE_BOX) * LANE, BASE_Y, BASE_Z + 2.0));
    Show(LANE_SPHERE, 1220, A3D_CreateSphere(-1, 0.3, BASE_X + float(LANE_SPHERE) * LANE, BASE_Y, BASE_Z + 2.0));
    Show(LANE_GONE, 1220, Drop(LANE_GONE, 1220));
    Show(LANE_LOST, 1220, Drop(LANE_LOST, 1220));
    Show(LANE_SWAPPED, 1220, Drop(LANE_SWAPPED, 1220));
    Show(LANE_MOVED, 1220, Drop(LANE_MOVED, 1220), 7);
    SetTimer("@Streamer_Flying", 400, false);
    SetTimer("@Streamer_Rested", 7000, false);

    return 1;
}
