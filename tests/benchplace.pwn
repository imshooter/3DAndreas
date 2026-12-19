#define OPEN_MP_NO_WRAPPER_WARNING
#include <a_samp>
#include <3DAndreas>

/**
 * What putting things down costs: A3D_FitVehicle for a car on the airport tarmac, downtown Los
 * Santos and among 200 parked cars, and A3D_RestModel for a crate against the calls it stands for (a
 * ray down, the rotation of the surface, the turn of the model and a sweep down) on the tarmac and
 * downtown. 20000 calls each, the best of three rounds less an empty loop, in microseconds. Each
 * measure is a line `[benchplace] <name> <us>`.
 */

#define CALLS (20000)
#define ROUNDS (3)
#define CAR (411)
#define CRATE (1220)

main() {}

public OnGameModeInit() {
    for (new i; i != 200; ++i) {
        CreateVehicle(CAR, 1400.0 + float(i % 20) * 6.0, -2300.0 + float(i / 20) * 4.0, 13.4, 0.0, -1, -1, -1);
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

new gEmpty[ROUNDS];

MeasureFit(const name[], Float:x, Float:y, Float:z) {
    new elapsed[ROUNDS], Float:placeZ, Float:rx, Float:ry, Float:rz, A3D_FIT:result;
    for (new round; round != ROUNDS; ++round) {
        new const start = GetTickCount();
        for (new i; i != CALLS; ++i) {
            A3D_FitVehicle(CAR, x, y, z, float(i % 360), placeZ, rx, ry, rz, result);
        }
        elapsed[round] = GetTickCount() - start;
    }
    printf("[benchplace] %s %.3f (result %d)", name, PerCall(elapsed, gEmpty), _:result);
}

MeasureRest(const name[], Float:x, Float:y, Float:z) {
    new elapsed[ROUNDS], Float:restX, Float:restY, Float:restZ, Float:rx, Float:ry, Float:rz;
    for (new round; round != ROUNDS; ++round) {
        new const start = GetTickCount();
        for (new i; i != CALLS; ++i) {
            A3D_RestModel(CRATE, x, y, z + 3.0, 0.0, 0.0, float(i % 360), restX, restY, restZ, rx, ry, rz);
        }
        elapsed[round] = GetTickCount() - start;
    }
    printf("[benchplace] %s_rest %.3f", name, PerCall(elapsed, gEmpty));

    new Float:hitX, Float:hitY, Float:hitZ, Float:nx, Float:ny, Float:nz, Float:sx, Float:sy, Float:sz, Float:ox, Float:oy, Float:oz;
    for (new round; round != ROUNDS; ++round) {
        new const start = GetTickCount();
        for (new i; i != CALLS; ++i) {
            A3D_RayCastNormal(x, y, z + 3.0, x, y, z - 7.0, hitX, hitY, hitZ, nx, ny, nz);
            A3D_GetSurfaceRotation(nx, ny, nz, sx, sy, sz, float(i % 360));
            A3D_GetOffsetRotation(sx, sy, sz, 0.0, 0.0, 0.0, ox, oy, oz);
            A3D_SweepModel(CRATE, x, y, z + 3.0, x, y, z - 7.0, ox, oy, oz, restX, restY, restZ);
        }
        elapsed[round] = GetTickCount() - start;
    }
    printf("[benchplace] %s_calls %.3f", name, PerCall(elapsed, gEmpty));
}

forward Measure();
public Measure() {
    new sink;
    for (new round; round != ROUNDS; ++round) {
        new const start = GetTickCount();
        for (new i; i != CALLS; ++i) {
            sink = i % 360;
        }
        gEmpty[round] = GetTickCount() - start;
    }
    #pragma unused sink

    MeasureFit("fit_tarmac", 1700.0, -2500.0, 12.6);
    MeasureFit("fit_downtown", 1480.0, -1740.0, 13.5);
    MeasureFit("fit_parked", 1460.0, -2282.0, 13.5);
    MeasureRest("tarmac", 1700.0, -2500.0, 12.6);
    MeasureRest("downtown", 1480.0, -1740.0, 13.5);
    printf("[benchplace] DONE");
    SendRconCommand("exit");
    return 1;
}
