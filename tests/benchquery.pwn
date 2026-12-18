#include <a_samp>
#include <3DAndreas>

/**
 * What the natives that read the vehicles and actors of the server cost, with 1000 vehicles and 200
 * actors: 2000 calls of each, timed with GetTickCount, three rounds.
 */

#define VEHICLES (1000)
#define ACTORS (200)
#define CALLS (2000)

main() {}

public OnGameModeInit() {
    for (new i; i != VEHICLES; ++i) {
        CreateVehicle(400 + i % 200, 1400.0 + float(i % 40) * 8.0, -2500.0 + float(i / 40) * 8.0, 14.0, 0.0, 0, 0, -1);
    }
    for (new i; i != ACTORS; ++i) {
        CreateActor(i % 300, 1400.0 + float(i % 20) * 4.0, -2300.0 + float(i / 20) * 4.0, 13.6, 0.0);
    }
    SetTimer("Measure", 3000, false);
    return 1;
}

forward Measure();
public Measure() {
    new found[64], Float:x, Float:y, Float:z;
    for (new round; round != 3; ++round) {
        new start = GetTickCount();
        for (new i; i != CALLS; ++i) {
            A3D_GetVehiclesInSphere(1500.0, -2400.0, 14.0, 30.0, found);
        }
        new const vehiclesInSphere = GetTickCount() - start;
        start = GetTickCount();
        for (new i; i != CALLS; ++i) {
            A3D_GetActorsInSphere(1420.0, -2280.0, 13.6, 20.0, found);
        }
        new const actorsInSphere = GetTickCount() - start;
        start = GetTickCount();
        for (new i; i != CALLS; ++i) {
            A3D_GetVehicleOffsetPosition(1 + i % VEHICLES, 0.0, 2.0, 0.0, x, y, z);
        }
        new const offsets = GetTickCount() - start;
        printf("[benchquery] round %d, %d calls each: vehicles in a sphere %d ms, actors in a sphere %d ms, vehicle offsets %d ms", round, CALLS, vehiclesInSphere, actorsInSphere, offsets);
    }
    printf("[benchquery] DONE");
    SendRconCommand("exit");
    return 1;
}
