#include <a_samp>
#include <3DAndreas>

/**
 * The same measures on open.mp and on SA-MP 0.3.7, for tests/servers.sh. Queries that ask only the
 * core, at points spread over Los Santos the same on both servers, with the time of a loop reading
 * the same points taken out. The step with nothing in the world, with 1000 parked vehicles and 200
 * actors, and with 200 balls falling onto the airport, in milliseconds a second. The searches that
 * read the vehicles and actors of the server. Each measure is a line `[servers] <name> <value>`.
 */

#define POINTS (1000)
#define LOOPS (300)
#define ROUTES (4000)
#define SEARCHES (20000)
#define OFFSETS (1000000)
#define ROUNDS (3)
#define VEHICLES (1000)
#define ACTORS (200)
#define BALLS (200)
#define SECONDS (10)

new gSeed = 20261218;
new Float:gX[POINTS], Float:gY[POINTS], Float:gZ[POINTS];
new Float:gToX[POINTS], Float:gToY[POINTS], Float:gToZ[POINTS];
new gVehicles[VEHICLES], gActors[ACTORS], Physic:gBalls[BALLS];
new Float:gStartMilliseconds, gStartUpdates;

main() {}

Float:Random(Float:low, Float:high) {
    gSeed = gSeed * 1103515245 + 12345;
    return low + float((gSeed >>> 8) & 0xFFFF) / 65535.0 * (high - low);
}

/**
 * The fastest of the rounds of a loop, in microseconds a call, after the loop that only reads the
 * points.
 */
Float:PerCall(const elapsed[], const empty[], calls) {
    new best = cellmax, emptiest = cellmax;
    for (new i; i != ROUNDS; ++i) {
        best = min(best, elapsed[i]);
        emptiest = min(emptiest, empty[i]);
    }
    return float(best - emptiest) * 1000.0 / float(calls);
}

public OnGameModeInit() {
    SetTimer("Queries", 3000, false);
    return 1;
}

forward Queries();
public Queries() {
    for (new i; i != POINTS; ++i) {
        gX[i] = Random(100.0, 2800.0);
        gY[i] = Random(-2800.0, -600.0);
        A3D_FindGround(gX[i], gY[i], 300.0, gZ[i]);
        new const Float:angle = Random(0.0, 360.0), Float:distance = Random(30.0, 150.0);
        gToX[i] = gX[i] + floatcos(angle, degrees) * distance;
        gToY[i] = gY[i] + floatsin(angle, degrees) * distance;
        A3D_FindGround(gToX[i], gToY[i], 300.0, gToZ[i]);
    }

    new elapsed[ROUNDS], empty[ROUNDS], Float:x, Float:y, Float:z, Float:sink, start;
    for (new round; round != ROUNDS; ++round) {
        start = GetTickCount();
        for (new loop; loop != LOOPS; ++loop) {
            for (new i; i != POINTS; ++i) {
                sink = gX[i] + gY[i] + gZ[i] + gToX[i] + gToY[i] + gToZ[i];
            }
        }
        empty[round] = GetTickCount() - start;
    }

    for (new round; round != ROUNDS; ++round) {
        start = GetTickCount();
        for (new loop; loop != LOOPS; ++loop) {
            for (new i; i != POINTS; ++i) {
                A3D_RayCast(gX[i], gY[i], 300.0, gX[i], gY[i], -50.0, x, y, z);
            }
        }
        elapsed[round] = GetTickCount() - start;
    }
    printf("[servers] raycast_us %.3f", PerCall(elapsed, empty, LOOPS * POINTS));

    for (new round; round != ROUNDS; ++round) {
        start = GetTickCount();
        for (new loop; loop != LOOPS; ++loop) {
            for (new i; i != POINTS; ++i) {
                A3D_IsLineOfSight(gX[i], gY[i], gZ[i] + 1.6, gToX[i], gToY[i], gToZ[i] + 1.6);
            }
        }
        elapsed[round] = GetTickCount() - start;
    }
    printf("[servers] sight_us %.3f", PerCall(elapsed, empty, LOOPS * POINTS));

    for (new round; round != ROUNDS; ++round) {
        start = GetTickCount();
        for (new loop; loop != LOOPS; ++loop) {
            for (new i; i != POINTS; ++i) {
                A3D_FindGround(gX[i], gY[i], 300.0, z);
            }
        }
        elapsed[round] = GetTickCount() - start;
    }
    printf("[servers] ground_us %.3f", PerCall(elapsed, empty, LOOPS * POINTS));

    for (new round; round != ROUNDS; ++round) {
        start = GetTickCount();
        for (new loop; loop != LOOPS; ++loop) {
            for (new i; i != POINTS; ++i) {
                A3D_IsPointInsideMap(gX[i], gY[i], gZ[i] - 2.0);
            }
        }
        elapsed[round] = GetTickCount() - start;
    }
    printf("[servers] inside_us %.3f", PerCall(elapsed, empty, LOOPS * POINTS));

    new Float:length, Float:time;
    for (new round; round != ROUNDS; ++round) {
        start = GetTickCount();
        for (new i; i != ROUTES; ++i) {
            new const from = i % POINTS, to = POINTS - 1 - from;
            A3D_MeasureRoute(gX[from], gY[from], gZ[from], gX[to], gY[to], gZ[to], length, time);
        }
        elapsed[round] = GetTickCount() - start;
        start = GetTickCount();
        for (new i; i != ROUTES; ++i) {
            new const from = i % POINTS, to = POINTS - 1 - from;
            sink = gX[from] + gY[from] + gZ[from] + gX[to] + gY[to] + gZ[to];
        }
        empty[round] = GetTickCount() - start;
    }
    printf("[servers] route_us %.1f", PerCall(elapsed, empty, ROUTES));
    printf("[servers] sink %.1f", sink);

    Mark();
    SetTimer("Idle", SECONDS * 1000, false);
    return 1;
}

/**
 * Prints the milliseconds and the updates a second since the last `Mark`, and the tick rate.
 */
PrintStep(const name[]) {
    new active, updates, Float:milliseconds;
    A3D_GetStats(active, updates, milliseconds);
    printf("[servers] %s_ms %.3f", name, (milliseconds - gStartMilliseconds) / float(SECONDS));
    printf("[servers] %s_updates %.1f", name, float(updates - gStartUpdates) / float(SECONDS));
    printf("[servers] %s_ticks %d", name, GetServerTickRate());
}

Mark() {
    new active;
    A3D_GetStats(active, gStartUpdates, gStartMilliseconds);
}

forward Idle();
public Idle() {
    PrintStep("idle");
    for (new i; i != VEHICLES; ++i) {
        gVehicles[i] = CreateVehicle(400 + i % 200, 1400.0 + float(i % 40) * 8.0, -2500.0 + float(i / 40) * 8.0, 14.0, 0.0, 0, 0, -1);
    }
    for (new i; i != ACTORS; ++i) {
        gActors[i] = CreateActor(i % 300, 1400.0 + float(i % 20) * 4.0, -2300.0 + float(i / 20) * 4.0, 13.6, 0.0);
    }
    SetTimer("Parked", 3000, false);
    return 1;
}

forward Parked();
public Parked() {
    Mark();
    SetTimer("ParkedDone", SECONDS * 1000, false);
    return 1;
}

forward ParkedDone();
public ParkedDone() {
    PrintStep("parked");

    new found[64], elapsed[ROUNDS], empty[ROUNDS], Float:x, Float:y, Float:z, sink, start;
    for (new round; round != ROUNDS; ++round) {
        start = GetTickCount();
        for (new i; i != SEARCHES; ++i) {
        }
        empty[round] = GetTickCount() - start;
        start = GetTickCount();
        for (new i; i != SEARCHES; ++i) {
            A3D_GetVehiclesInSphere(1500.0, -2400.0, 14.0, 30.0, found);
        }
        elapsed[round] = GetTickCount() - start;
    }
    printf("[servers] vehicles_us %.3f", PerCall(elapsed, empty, SEARCHES));

    for (new round; round != ROUNDS; ++round) {
        start = GetTickCount();
        for (new i; i != SEARCHES; ++i) {
            A3D_GetActorsInSphere(1420.0, -2280.0, 13.6, 20.0, found);
        }
        elapsed[round] = GetTickCount() - start;
    }
    printf("[servers] actors_us %.3f", PerCall(elapsed, empty, SEARCHES));

    for (new round; round != ROUNDS; ++round) {
        start = GetTickCount();
        for (new i; i != OFFSETS; ++i) {
            sink = gVehicles[i % VEHICLES];
        }
        empty[round] = GetTickCount() - start;
        start = GetTickCount();
        for (new i; i != OFFSETS; ++i) {
            A3D_GetVehicleOffsetPosition(gVehicles[i % VEHICLES], 0.0, 2.0, 0.0, x, y, z);
        }
        elapsed[round] = GetTickCount() - start;
    }
    printf("[servers] offset_us %.3f", PerCall(elapsed, empty, OFFSETS));
    printf("[servers] sink %d", sink);

    for (new i; i != VEHICLES; ++i) {
        DestroyVehicle(gVehicles[i]);
    }
    for (new i; i != ACTORS; ++i) {
        DestroyActor(gActors[i]);
    }
    SetTimer("Balls", 2000, false);
    return 1;
}

forward Balls();
public Balls() {
    for (new i; i != BALLS; ++i) {
        gBalls[i] = A3D_CreateObject(1598, 1600.0 + float(i % 20) * 3.0, -2450.0 + float(i / 20) * 3.0, 30.0 + float(i % 7) * 4.0);
    }
    Mark();
    SetTimer("BallsDone", SECONDS * 1000, false);
    return 1;
}

forward BallsDone();
public BallsDone() {
    PrintStep("balls");
    for (new i; i != BALLS; ++i) {
        A3D_DestroyObject(gBalls[i]);
    }
    printf("[servers] DONE");
    SendRconCommand("exit");
    return 1;
}
