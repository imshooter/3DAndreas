#define OPEN_MP_NO_WRAPPER_WARNING
#include <a_samp>
#include <3DAndreas>

/**
 * What the searches of actors cost with 1000 actors: 200 four metres apart at the airport and 800 about
 * 36 metres apart across the country. Spheres of 20 m at the centre of the crowd and of 3 m inside it,
 * of 10 m and 150 m across the country, and a cone of 100 m into the crowd, 20000 calls each, the best
 * of three rounds less an empty loop. Each measure is a line `[benchactors] <name> <us> <found>`.
 */

#define CROWD (200)
#define SPREAD (800)
#define CALLS (20000)
#define ROUNDS (3)
#define POINTS (256)

new Float:gCrowd[POINTS][3], Float:gCountry[POINTS][3];

main() {}

Float:Random(Float:low, Float:high) {
    return low + (high - low) * float(random(100000)) / 100000.0;
}

public OnGameModeInit() {
    for (new i; i != CROWD; ++i) {
        CreateActor(i % 300, 1400.0 + float(i % 20) * 4.0, -2300.0 + float(i / 20) * 4.0, 13.6, 0.0);
    }
    for (new i; i != SPREAD; ++i) {
        CreateActor(i % 300, float(i % 28) * 36.0, float(i / 28) * 36.0, 20.0, 0.0);
    }
    for (new i; i != POINTS; ++i) {
        gCrowd[i][0] = Random(1400.0, 1476.0);
        gCrowd[i][1] = Random(-2300.0, -2264.0);
        gCrowd[i][2] = 13.6;
        gCountry[i][0] = Random(0.0, 1000.0);
        gCountry[i][1] = Random(0.0, 1000.0);
        gCountry[i][2] = 20.0;
    }
    SetTimer("Measure", 2000, false);
    return 1;
}

Float:PerCall(const elapsed[], const empty[]) {
    new best = elapsed[0], bare = empty[0];
    for (new round = 1; round != ROUNDS; ++round) {
        best = min(best, elapsed[round]);
        bare = min(bare, empty[round]);
    }
    return float(best - bare) * 1000.0 / float(CALLS);
}

forward Measure();
public Measure() {
    new found[256], elapsed[ROUNDS], empty[ROUNDS], start, count;

    for (new round; round != ROUNDS; ++round) {
        start = GetTickCount();
        for (new i; i != CALLS; ++i) {
            count = i & (POINTS - 1);
        }
        empty[round] = GetTickCount() - start;
    }

    for (new round; round != ROUNDS; ++round) {
        start = GetTickCount();
        for (new i; i != CALLS; ++i) {
            count = A3D_GetActorsInSphere(1420.0, -2280.0, 13.6, 20.0, found);
        }
        elapsed[round] = GetTickCount() - start;
    }
    printf("[benchactors] crowd_sphere_20 %.3f %d", PerCall(elapsed, empty), count);

    for (new round; round != ROUNDS; ++round) {
        start = GetTickCount();
        for (new i; i != CALLS; ++i) {
            new const at = i & (POINTS - 1);
            count = A3D_GetActorsInSphere(gCrowd[at][0], gCrowd[at][1], gCrowd[at][2], 3.0, found);
        }
        elapsed[round] = GetTickCount() - start;
    }
    printf("[benchactors] crowd_sphere_3 %.3f %d", PerCall(elapsed, empty), count);

    for (new round; round != ROUNDS; ++round) {
        start = GetTickCount();
        for (new i; i != CALLS; ++i) {
            new const at = i & (POINTS - 1);
            count = A3D_GetActorsInSphere(gCountry[at][0], gCountry[at][1], gCountry[at][2], 10.0, found);
        }
        elapsed[round] = GetTickCount() - start;
    }
    printf("[benchactors] country_sphere_10 %.3f %d", PerCall(elapsed, empty), count);

    for (new round; round != ROUNDS; ++round) {
        start = GetTickCount();
        for (new i; i != CALLS; ++i) {
            new const at = i & (POINTS - 1);
            count = A3D_GetActorsInSphere(gCountry[at][0], gCountry[at][1], gCountry[at][2], 150.0, found);
        }
        elapsed[round] = GetTickCount() - start;
    }
    printf("[benchactors] country_sphere_150 %.3f %d", PerCall(elapsed, empty), count);

    for (new round; round != ROUNDS; ++round) {
        start = GetTickCount();
        for (new i; i != CALLS; ++i) {
            count = A3D_GetActorsInCone(1380.0, -2282.0, 14.1, 1.0, 0.0, 0.0, 20.0, 100.0, found);
        }
        elapsed[round] = GetTickCount() - start;
    }
    printf("[benchactors] crowd_cone_100 %.3f %d", PerCall(elapsed, empty), count);

    printf("[benchactors] DONE");
    SendRconCommand("exit");
    return 1;
}
