#include <open.mp>
#include <omp_npc>
#include <3DAndreas>

/**
 * A pile of crates dropped on somebody is at rest soon after, though a body only sleeps where it would stay: one
 * whose middle is past an edge falls, one on a ramp too steep for it slides, and one on a platform goes along.
 * The pile wakes for who is in it as they walk. Towers of crates stand still instead of swaying ever more, a high
 * one by itself too. While so many fall only what comes at somebody is carried, or the game would slow down.
 */

#define BASE_X (500.0)
#define BASE_Y (500.0)
#define BASE_Z (400.0)
#define PILE (300)
#define RAMP (35.0)
#define PACE (0.1)
#define TOWER (12)
#define TOWERS (25)
#define SIDE (5)
#define COLUMN (20)
#define CRATE_HEIGHT (0.678)

static
    Physic:gPile[PILE],
    Physic:gTowers[TOWERS * TOWER],
    Physic:gColumn[COLUMN],
    Physic:gEdge,
    Physic:gRamp,
    Physic:gRider,
    Physic:gPlatform,
    gBuried,
    gSeed = 7,
    gChecks,
    gFailures
;

main() {}

static stock Check(bool:condition, const label[]) {
    gChecks += 1;

    if (!condition) {
        gFailures += 1;
        printf("[piles] FAIL %s", label);
    }
}

static stock Float:Chance(Float:lowest, Float:highest) {
    gSeed = (gSeed * 1103515245 + 12345) & 0x7FFFFFFF;

    return lowest + (highest - lowest) * float(gSeed >>> 16) / 32767.0;
}

static stock CountAwake() {
    new
        awake
    ;

    for (new i; i != PILE; ++i) {
        awake += _:A3D_IsMoving(gPile[i]);
    }

    return awake;
}

static stock Float:HeightOf(Physic:physicid) {
    new
        Float:x,
        Float:y,
        Float:z
    ;

    A3D_GetPosition(physicid, x, y, z);

    return z;
}

static stock CountSwaying() {
    new
        swaying
    ;

    for (new i; i != sizeof (gTowers); ++i) {
        swaying += _:A3D_IsMoving(gTowers[i]);
    }

    return swaying;
}

static stock CountCarried() {
    new
        carried
    ;

    for (new i; i != PILE; ++i) {
        new
            vehicleid = INVALID_VEHICLE_ID,
            parentid = INVALID_OBJECT_ID,
            playerid = INVALID_PLAYER_ID
        ;

        GetObjectAttachedData(A3D_GetObjectID(gPile[i]), vehicleid, parentid, playerid);
        carried += _:(parentid != INVALID_OBJECT_ID);
    }

    return carried;
}

forward @Piles_Start();
public @Piles_Start() {
    printf("[piles] %i of %i are carried as they start to fall", CountCarried(), PILE);
    Check(CountCarried() == 0, "of a rain of hundreds none is carried");
}

forward @Piles_Fall();
public @Piles_Fall() {
    printf("[piles] %i of %i are carried on the way down", CountCarried(), PILE);
    Check(CountCarried() < PILE / 10, "later on the way down only those that come at who is below");
    printf("[piles] %i of %i are awake as they fall", CountAwake(), PILE);
    Check(CountAwake() == PILE, "what falls is awake");
}

forward @Piles_End();
public @Piles_End() {
    new
        Float:platform,
        Float:rider,
        Float:y,
        Float:z
    ;

    new const
        awake = CountAwake()
    ;

    printf("[piles] %i of %i are awake once they fell", awake, PILE);
    Check(awake == 0, "a pile comes to rest");
    printf("[piles] %i of %i in towers are awake, and the last is at %.2f", CountSwaying(), sizeof (gTowers), HeightOf(gTowers[sizeof (gTowers) - 1]) - BASE_Z);
    Check(CountSwaying() == 0, "towers come to rest");
    Check(HeightOf(gTowers[sizeof (gTowers) - 1]) > BASE_Z + 7.0, "towers stay up");
    printf("[piles] the last of a column is at %.2f", HeightOf(gColumn[COLUMN - 1]) - BASE_Z);
    Check(!A3D_IsMoving(gColumn[COLUMN - 1]) && HeightOf(gColumn[COLUMN - 1]) > BASE_Z + float(COLUMN - 1) * CRATE_HEIGHT, "a column of twenty stands");
    Check(HeightOf(gEdge) < BASE_Z - 5.0, "a crate with its middle past the edge falls");
    Check(HeightOf(gRamp) < BASE_Z - 5.0, "one on a steep ramp slides");
    A3D_GetPosition(gPlatform, platform, y, z);
    A3D_GetPosition(gRider, rider, y, z);
    printf("[piles] the platform is at %.3f and its crate at %.3f", platform - BASE_X, rider - BASE_X);
    Check(platform - BASE_X > 0.5 && floatabs(platform - rider) < 0.05, "one on a slow platform goes along");
    NPC_Move(gBuried, BASE_X + 20.0, BASE_Y, BASE_Z + 1.0, NPC_MOVE_TYPE_WALK);
    SetTimer("@Piles_Walk", 1000, false);
}

forward @Piles_Walk();
public @Piles_Walk() {
    printf("[piles] %i of %i are awake as one walks", CountAwake(), PILE);
    Check(CountAwake() > 0, "who walks through a pile wakes it");
    printf("[piles] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");
}

public OnNPCSpawn(npcid) {
    NPC_SetInvulnerable(npcid);
    NPC_SetPos(npcid, BASE_X, BASE_Y, BASE_Z + 1.0);

    return 1;
}

public OnGameModeInit() {
    A3D_CreateStaticBox(60.0, 60.0, 1.0, BASE_X, BASE_Y, BASE_Z - 0.5);

    for (new i; i != PILE; ++i) {
        gPile[i] = A3D_CreateObject(1220, BASE_X + Chance(-5.0, 5.0), BASE_Y + Chance(-5.0, 5.0), BASE_Z + Chance(6.0, 16.0), 0.0, 0.0, Chance(0.0, 360.0), 10.0);
    }

    A3D_CreateStaticBox(20.0, 20.0, 1.0, BASE_X, BASE_Y + 200.0, BASE_Z - 0.5);

    for (new i; i != sizeof (gTowers); ++i) {
        gTowers[i] = A3D_CreateObject(1220, BASE_X + float(i % SIDE), BASE_Y + 200.0 + float(i / SIDE % SIDE), BASE_Z + 1.0 + float(i / TOWERS));
    }

    A3D_CreateStaticBox(20.0, 20.0, 1.0, BASE_X, BASE_Y + 300.0, BASE_Z - 0.5);

    for (new i; i != COLUMN; ++i) {
        gColumn[i] = A3D_CreateObject(1220, BASE_X, BASE_Y + 300.0, BASE_Z + (float(i) + 0.5) * CRATE_HEIGHT);
    }

    A3D_CreateStaticBox(2.0, 2.0, 1.0, BASE_X, BASE_Y + 50.0, BASE_Z);
    gEdge = A3D_CreateBox(1220, 1.0, 1.0, 1.0, BASE_X + 1.01, BASE_Y + 50.0, BASE_Z + 1.0, .mass = 10.0);

    A3D_CreateStaticBox(6.0, 2.0, 1.0, BASE_X, BASE_Y + 60.0, BASE_Z, 0.0, RAMP, 0.0);
    gRamp = A3D_CreateBox(1220, 0.6, 0.6, 0.6, BASE_X + 0.81 * floatsin(RAMP, degrees), BASE_Y + 60.0, BASE_Z + 0.81 * floatcos(RAMP, degrees), 0.0, RAMP, 0.0, 10.0);

    gPlatform = A3D_CreateStaticBox(4.0, 4.0, 1.0, BASE_X, BASE_Y + 70.0, BASE_Z);
    gRider = A3D_CreateBox(1220, 0.6, 0.6, 0.6, BASE_X, BASE_Y + 70.0, BASE_Z + 0.8, .mass = 10.0);
    A3D_MoveObject(gPlatform, BASE_X + 10.0, BASE_Y + 70.0, BASE_Z, PACE);

    gBuried = NPC_Create("Buried");
    NPC_Spawn(gBuried);

    SetTimer("@Piles_Start", 50, false);
    SetTimer("@Piles_Fall", 700, false);
    SetTimer("@Piles_End", 15000, false);

    return 1;
}
