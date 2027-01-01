#include <open.mp>
#include <omp_npc>
#include <3DAndreas>

/**
 * A vehicle that goes on keeps the ball that it hit ahead of it until that rolls off to a side, whatever its front
 * looks like, and does not press it into the ground and go over it.
 */

#define BASE_X (500.0)
#define BASE_Y (500.0)
#define BASE_Z (400.0)
#define LANE (12.0)
#define AWAY (40.0)
#define GOES (100.0)
#define SPEED (1.5)
#define RADIUS (0.3)

new const gModels[] = { 400, 415, 431, 522 };

static
    gDrivers[sizeof (gModels)],
    gCars[sizeof (gModels)],
    Physic:gBalls[sizeof (gModels)],
    Float:gWides[sizeof (gModels)],
    Float:gLongs[sizeof (gModels)],
    Float:gLeast[sizeof (gModels)],
    Float:gLowest[sizeof (gModels)],
    Float:gFastest,
    gSpawned,
    gChecks,
    gFailures
;

main() {}

static Float:LaneX(lane) {
    return BASE_X + LANE * float(lane);
}

public OnGameModeInit() {
    A3D_CreateStaticBox(LANE * float(sizeof (gModels)) + 20.0, 400.0, 1.0, LaneX(sizeof (gModels) / 2), BASE_Y, BASE_Z - 0.5);

    for (new i, Float:tall, name[MAX_PLAYER_NAME]; i != sizeof (gModels); ++i) {
        GetVehicleModelInfo(gModels[i], VEHICLE_MODEL_INFO_SIZE, gWides[i], gLongs[i], tall);
        gLeast[i] = 1000.0;
        gLowest[i] = 1000.0;
        gBalls[i] = A3D_CreateSphere(1598, RADIUS, LaneX(i), BASE_Y, BASE_Z + RADIUS, 0.5);
        gCars[i] = CreateVehicle(gModels[i], LaneX(i), BASE_Y - AWAY, BASE_Z + A3D_GetVehicleRestHeight(gModels[i]), 0.0, -1, -1, -1);
        format(name, sizeof (name), "Driver%i", i);
        gDrivers[i] = NPC_Create(name);
        NPC_Spawn(gDrivers[i]);
    }

    return 1;
}

public OnNPCSpawn(npcid) {
    for (new i; i != sizeof (gModels); ++i) {
        if (gDrivers[i] == npcid) {
            NPC_SetInvulnerable(npcid);
            NPC_PutInVehicle(npcid, gCars[i], 0);
        }
    }

    if (++gSpawned == sizeof (gModels)) {
        SetTimer("@Herding_Go", 1500, false);
    }

    return 1;
}

forward @Herding_Go();
public @Herding_Go() {
    for (new i, Float:x, Float:y, Float:z; i != sizeof (gModels); ++i) {
        GetVehiclePos(gCars[i], x, y, z);
        NPC_Move(gDrivers[i], LaneX(i), BASE_Y + GOES, z, NPC_MOVE_TYPE_DRIVE, SPEED);
    }

    SetTimer("@Herding_Look", 1, true);
    SetTimer("@Herding_End", 6000, false);
}

forward @Herding_Look();
public @Herding_Look() {
    for (new i, Float:x, Float:y, Float:z, Float:aside, Float:ball, Float:speed; i != sizeof (gModels); ++i) {
        GetVehicleVelocity(gCars[i], x, speed, z);
        GetVehiclePos(gCars[i], x, y, z);
        A3D_GetPosition(gBalls[i], aside, ball, z);
        gFastest = speed * 50.0 > gFastest ? speed * 50.0 : gFastest;
        ball -= y + 0.5 * gLongs[i];

        if (y > BASE_Y + 1.0 && y < BASE_Y + GOES - 5.0) {
            gLeast[i] = ball < gLeast[i] && floatabs(aside - x) < 0.5 * gWides[i] ? ball : gLeast[i];
            gLowest[i] = z < gLowest[i] ? z : gLowest[i];
        }
    }
}

forward @Herding_End();
public @Herding_End() {
    printf("[herding] the cars went at %.0f m/s", gFastest);

    for (new i; i != sizeof (gModels); ++i) {
        ++gChecks;

        new const bool:ok = gLeast[i] > 0.0 && gLeast[i] < GOES && gLowest[i] > BASE_Z + RADIUS - 0.05;

        gFailures += !ok;
        printf("[herding] %s a ball stays %.2f m ahead of a %i at least, and %.2f m over the ground", ok ? ("ok  ") : ("FAIL"), gLeast[i], gModels[i], gLowest[i] - BASE_Z);
    }

    printf("[herding] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");
}
