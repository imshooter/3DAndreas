#include <open.mp>
#include <omp_npc>
#include <3DAndreas>

/**
 * What lies in a heap makes way for a vehicle at full speed. None of it is left where the vehicle gets to, which the
 * game of its driver would have it crash into.
 */

#define BASE_X (500.0)
#define BASE_Y (500.0)
#define BASE_Z (400.0)
#define CRATE_MODEL (1220)
#define ACROSS (6)
#define ALONG (12)
#define LEVELS (3)
#define APART (0.8)
#define AWAY (70.0)
#define GOES (80.0)
#define SPEED (4.0)
#define DEEP (0.2)
#define MOST_IN (2)

static
    Physic:gCrates[ACROSS * ALONG * LEVELS],
    gDriver,
    gCar,
    Float:gWide,
    Float:gLong,
    Float:gTall,
    Float:gFastest,
    gMostIn,
    gTimes,
    gMoved
;

main() {}

public OnGameModeInit() {
    A3D_CreateStaticBox(40.0, 400.0, 1.0, BASE_X, BASE_Y, BASE_Z - 0.5);

    for (new i; i != sizeof (gCrates); ++i) {
        new const
            level = i / (ACROSS * ALONG),
            row = i / ACROSS % ALONG,
            Float:x = BASE_X + APART * (float(i % ACROSS) - 0.5 * float(ACROSS - 1)),
            Float:y = BASE_Y + APART * float(row)
        ;

        gCrates[i] = A3D_CreateObject(CRATE_MODEL, x, y, BASE_Z + 0.4 + 0.75 * float(level), 0.0, 0.0, 0.0, 5.0);
    }

    GetVehicleModelInfo(411, VEHICLE_MODEL_INFO_SIZE, gWide, gLong, gTall);
    gCar = CreateVehicle(411, BASE_X, BASE_Y - AWAY, BASE_Z + A3D_GetVehicleRestHeight(411), 0.0, -1, -1, -1);
    gDriver = NPC_Create("Driver");
    NPC_Spawn(gDriver);
    return 1;
}

public OnNPCSpawn(npcid) {
    NPC_SetInvulnerable(npcid);
    NPC_PutInVehicle(npcid, gCar, 0);
    SetTimer("@Ploughing_Go", 1500, false);
    return 1;
}

forward @Ploughing_Go();
public @Ploughing_Go() {
    new
        Float:x,
        Float:y,
        Float:z
    ;

    GetVehiclePos(gCar, x, y, z);
    NPC_Move(gDriver, BASE_X, BASE_Y + GOES, z, NPC_MOVE_TYPE_DRIVE, SPEED);
    SetTimer("@Ploughing_Look", 1, true);
    SetTimer("@Ploughing_End", 5500, false);
}

forward @Ploughing_Look();
public @Ploughing_Look() {
    new
        Float:x,
        Float:y,
        Float:z,
        Float:speed,
        in
    ;

    GetVehicleVelocity(gCar, x, speed, z);
    GetVehiclePos(gCar, x, y, z);
    gFastest = speed * 50.0 > gFastest ? speed * 50.0 : gFastest;

    for (new i, Float:aside, Float:ahead, Float:above; i != sizeof (gCrates); ++i) {
        A3D_GetPosition(gCrates[i], aside, ahead, above);
        in += floatabs(aside - x) < 0.5 * gWide - DEEP && floatabs(ahead - y) < 0.5 * gLong - DEEP && floatabs(above - z) < 0.5 * gTall - DEEP;
    }

    gMostIn = in > gMostIn ? in : gMostIn;
    gTimes += in > MOST_IN;
}

static Check(bool:ok, const what[], Float:value) {
    printf("[ploughing] %s %s: %.2f", ok ? ("ok  ") : ("FAIL"), what, value);
    return !ok;
}

forward @Ploughing_End();
public @Ploughing_End() {
    for (new i, Float:x, Float:y, Float:z; i != sizeof (gCrates); ++i) {
        A3D_GetPosition(gCrates[i], x, y, z);
        gMoved += y > BASE_Y + APART * float(ALONG) + 2.0;
    }

    new
        failures
    ;

    failures += Check(gFastest > 35.0, "the car goes at full speed, m/s", gFastest);
    failures += Check(gMoved > 20, "crates it took along", float(gMoved));
    failures += Check(gMostIn <= MOST_IN, "crates in the car at once at most", float(gMostIn));

    printf("[ploughing] in %i looks more than %i were", gTimes, MOST_IN);
    printf("[ploughing] DONE checks 3 failures %i", failures);
    SendRconCommand("exit");
}
