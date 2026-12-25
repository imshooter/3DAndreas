#include <open.mp>
#include <omp_npc>
#include <3DAndreas>

/**
 * A3D_GetVehiclesInSphere, which looks in the broadphase of Jolt, against a search of every vehicle
 * in Pawn: 900 parked vehicles, 100 in world 1, 100 in interior 3 and four bots driving from 40 to
 * 250 metres a second, the last as fast as a cheat flings a car, at
 * random places and on the moving cars, through 15 seconds. A spot checked free and taken at once in
 * the same callback must be seen taken by the next check, and a vehicle teleported is found after a
 * step.
 */

#define AREA_X (1400.0)
#define AREA_Y (-2500.0)
#define GROUND (13.6)
#define DRIVERS (4)
#define ROUNDS (300)
#define QUERIES (50)

new gChecks, gFailures, gQueries, gMismatches, gFound, gDrivers[DRIVERS], gCars[DRIVERS], gRound, gTeleported;
new Float:gFastest, gFoundList[512], bool:gListed[MAX_VEHICLES];
new const Float:gSpeeds[DRIVERS] = { 4.0, 8.5, 15.0, 25.0 };

Check(bool:ok, const what[]) {
    ++gChecks;
    if (!ok) {
        ++gFailures;
    }
    printf("[vehiclesearch] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

Float:Random(Float:low, Float:high) {
    return low + (high - low) * float(random(100000)) / 100000.0;
}

main() {}

public OnGameModeInit() {
    for (new i; i != 1100; ++i) {
        new const vehicleid = CreateVehicle(400 + i % 200, AREA_X + float(i % 40) * 8.0, AREA_Y + float(i / 40 % 25) * 8.0, GROUND, float(random(360)), 0, 0, -1);
        if (i >= 1000) {
            LinkVehicleToInterior(vehicleid, 3);
        } else if (i >= 900) {
            SetVehicleVirtualWorld(vehicleid, 1);
        }
    }
    for (new i; i != DRIVERS; ++i) {
        new name[16];
        format(name, sizeof (name), "Driver_%d", i);
        gDrivers[i] = NPC_Create(name);
        NPC_Spawn(gDrivers[i]);
        gCars[i] = CreateVehicle(411, AREA_X - 60.0, AREA_Y + 40.0 * float(i), GROUND, 0.0, 0, 0, -1);
    }
    SetTimer("Start", 2000, false);
    return 1;
}

forward Start();
public Start() {
    for (new i; i != DRIVERS; ++i) {
        NPC_PutInVehicle(gDrivers[i], gCars[i], 0);
    }
    SetTimer("Drive", 500, false);
    return 1;
}

forward Drive();
public Drive() {
    for (new i; i != DRIVERS; ++i) {
        NPC_Move(gDrivers[i], AREA_X - 60.0, AREA_Y + 40.0 * float(i) + (gRound % 100 < 50 ? 900.0 : -300.0), GROUND, NPC_MOVE_TYPE_DRIVE, gSpeeds[i]);
    }
    SpawnLoop();
    SetTimer("Compare", 50, false);
    return 1;
}

/**
 * Takes free spots for ten vehicles in one callback, each spot checked with the search right before.
 */
SpawnLoop() {
    new made[10], count;
    for (new i; i != 10; ++i) {
        new found[4];
        new Float:x = AREA_X - 30.0, Float:y = AREA_Y + 500.0;
        while (A3D_GetVehiclesInSphere(x, y, GROUND, 4.0, found) != 0) {
            x += 5.0;
        }
        made[count++] = CreateVehicle(411, x, y, GROUND, 0.0, 0, 0, -1);
    }
    new overlaps;
    for (new i; i != count; ++i) {
        for (new j = i + 1; j != count; ++j) {
            new Float:ax, Float:ay, Float:az, Float:bx, Float:by, Float:bz;
            GetVehiclePos(made[i], ax, ay, az);
            GetVehiclePos(made[j], bx, by, bz);
            if (VectorSize(ax - bx, ay - by, 0.0) < 4.0) {
                ++overlaps;
            }
        }
    }
    printf("[vehiclesearch] ten vehicles placed in one callback, %d pairs under 4 m apart", overlaps);
    Check(overlaps == 0, "a spot taken in the same callback is seen taken");
}

/**
 * Whether a search of every vehicle in Pawn agrees with the native at a place.
 */
bool:Agrees(Float:x, Float:y, Float:z, Float:radius, world, interior) {
    new const count = A3D_GetVehiclesInSphere(x, y, z, radius, gFoundList, sizeof (gFoundList), world, interior);
    new bool:ok = true;
    if (count == sizeof (gFoundList)) {
        return true;
    }
    for (new i; i != count; ++i) {
        gListed[gFoundList[i]] = true;
    }
    for (new vehicleid = 1; vehicleid != MAX_VEHICLES; ++vehicleid) {
        if (!IsValidVehicle(vehicleid)) {
            continue;
        }
        if (world >= 0 && GetVehicleVirtualWorld(vehicleid) != world) {
            continue;
        }
        if (interior >= 0 && GetVehicleInterior(vehicleid) != interior) {
            continue;
        }
        new Float:vx, Float:vy, Float:vz;
        GetVehiclePos(vehicleid, vx, vy, vz);
        new const Float:distance = VectorSize(vx - x, vy - y, vz - z);
        if (floatabs(distance - radius) < 0.001) {
            continue;
        }
        new const bool:inside = distance <= radius;
        if (inside != gListed[vehicleid]) {
            ok = false;
            printf("[vehiclesearch] vehicle %d at %.1f m of a search of %.1f m in world %d interior %d: %s", vehicleid, distance, radius, world, interior, inside ? ("missed") : ("listed outside"));
        }
    }
    for (new i; i != count; ++i) {
        gListed[gFoundList[i]] = false;
    }
    gFound += count;
    return ok;
}

forward Compare();
public Compare() {
    for (new i; i != QUERIES; ++i) {
        new Float:x, Float:y, Float:z = GROUND;
        if (i % 5 == 0) {
            GetVehiclePos(gCars[random(DRIVERS)], x, y, z);
        } else {
            x = Random(AREA_X - 100.0, AREA_X + 420.0);
            y = Random(AREA_Y - 350.0, AREA_Y + 950.0);
        }
        new const world = random(3) - 1, interior = random(3) == 0 ? -1 : random(2) == 0 ? 0 : 3;
        ++gQueries;
        if (!Agrees(x, y, z, Random(2.0, 80.0), world, interior)) {
            ++gMismatches;
        }
    }
    for (new i; i != DRIVERS; ++i) {
        new Float:vx, Float:vy, Float:vz;
        GetVehicleVelocity(gCars[i], vx, vy, vz);
        if (VectorSize(vx, vy, vz) * 50.0 > gFastest) {
            gFastest = VectorSize(vx, vy, vz) * 50.0;
        }
    }
    if (++gRound % 100 == 0) {
        for (new i; i != DRIVERS; ++i) {
            NPC_Move(gDrivers[i], AREA_X - 60.0, AREA_Y + 40.0 * float(i) + (gRound % 200 < 100 ? -300.0 : 900.0), GROUND, NPC_MOVE_TYPE_DRIVE, gSpeeds[i]);
        }
    }
    if (gRound == 150) {
        new found[4];
        SetVehiclePos(1, AREA_X + 2000.0, AREA_Y, GROUND);
        gTeleported = A3D_GetVehiclesInSphere(AREA_X + 2000.0, AREA_Y, GROUND, 3.0, found);
        printf("[vehiclesearch] a vehicle teleported is found in the same callback: %d", gTeleported);
    }
    if (gRound == 152) {
        new found[4];
        Check(A3D_GetVehiclesInSphere(AREA_X + 2000.0, AREA_Y, GROUND, 3.0, found) == 1 && found[0] == 1, "a vehicle teleported is found after a step");
    }
    if (gRound == ROUNDS) {
        printf("[vehiclesearch] %d searches, %d vehicles found, %d disagree with Pawn, fastest car %.1f m/s", gQueries, gFound, gMismatches, gFastest);
        Check(gMismatches == 0, "every search agrees with a search of every vehicle");
        Check(gFastest > 200.0, "a bot drove faster than 200 m/s");
        printf("[vehiclesearch] DONE checks %d failures %d", gChecks, gFailures);
        SendRconCommand("exit");
        return 1;
    }
    // A repeating timer that is late calls twice between two steps
    SetTimer("Compare", 50, false);
    return 1;
}
