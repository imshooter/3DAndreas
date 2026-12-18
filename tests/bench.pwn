#include <a_samp>
#include <3DAndreas>

/**
 * What 1000 parked vehicles and 200 actors cost 3DAndreas a second, the same script on open.mp and
 * on SA-MP: the milliseconds of `A3D_GetStats` over ten seconds.
 */

#define VEHICLES (1000)
#define ACTORS (200)

new Float:gStart;

main() {}

public OnGameModeInit() {
    for (new i; i != VEHICLES; ++i) {
        CreateVehicle(400 + i % 200, 1400.0 + float(i % 40) * 8.0, -2500.0 + float(i / 40) * 8.0, 14.0, 0.0, 0, 0, -1);
    }
    for (new i; i != ACTORS; ++i) {
        CreateActor(i % 300, 1400.0 + float(i % 20) * 4.0, -2300.0 + float(i / 20) * 4.0, 13.6, 0.0);
    }
    SetTimer("Start", 3000, false);
    return 1;
}

forward Start();
public Start() {
    new active, updates, Float:x, Float:y, Float:z, A3D_HIT:type, hitid;
    A3D_RayCast(1400.0, -2500.0, 40.0, 1400.0, -2500.0, 0.0, x, y, z, type, hitid);
    printf("[bench] down at the first vehicle: type %d id %d at %.2f", _:type, hitid, z);
    A3D_GetStats(active, updates, gStart);
    SetTimer("Finish", 10000, false);
    return 1;
}

forward Finish();
public Finish() {
    new active, updates, Float:milliseconds;
    A3D_GetStats(active, updates, milliseconds);
    printf("[bench] %d vehicles and %d actors: %.2f ms a second, server ticks %d a second", VEHICLES, ACTORS, (milliseconds - gStart) / 10.0, GetServerTickRate());
    printf("[bench] DONE");
    SendRconCommand("exit");
    return 1;
}
