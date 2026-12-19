#define OPEN_MP_NO_WRAPPER_WARNING
#include <a_samp>
#include <3DAndreas>

/**
 * A3D_FitVehicle: a car and a bike on the tarmac and on a flat slab in the air at their rest heights,
 * also under a beam over one side, which is not its ground; a ramp of 30 degrees too steep by default
 * and leaning as A3D_GetSurfaceRotation gives once allowed; a block under one wheel, models that are
 * not land vehicles, no ground, shallow sea, a box in the way, a car made in the same callback, which
 * takes the room before it has a body, and room kept clear at the sides and ends of the body. On
 * SA-MP, where the plugin reads the vehicles once a tick, that car takes it from the next tick.
 */

#define TARMAC_X (1700.0)
#define TARMAC_Y (-2500.0)
#define TARMAC (12.554)
#define SKY (400.0)
#define SLAB_TOP (SKY + 0.5)
#define FLAT_X (1800.0)
#define RAMP_X (1900.0)
#define STEP_X (2000.0)
#define CARS_X (2100.0)
#define BEAM_X (2200.0)
#define SLAB_Y (-2400.0)
#define CAR (411)
#define BIKE (522)

new gChecks, gFailures, gMade;

Check(bool:ok, const what[]) {
    ++gChecks;
    if (!ok) {
        ++gFailures;
    }
    printf("[vehiclefit] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

main() {}

public OnGameModeInit() {
    A3D_CreateStaticBox(40.0, 40.0, 1.0, FLAT_X, SLAB_Y, SKY);
    A3D_CreateStaticBox(40.0, 40.0, 1.0, RAMP_X, SLAB_Y, SKY, 30.0, 0.0, 0.0);
    A3D_CreateStaticBox(40.0, 40.0, 1.0, STEP_X, SLAB_Y, SKY);
    A3D_CreateStaticBox(40.0, 40.0, 1.0, CARS_X, SLAB_Y, SKY);
    A3D_CreateStaticBox(40.0, 40.0, 1.0, BEAM_X, SLAB_Y, SKY);

    new Float:wheelX, Float:wheelY, Float:wheelZ;
    GetVehicleModelInfo(CAR, VEHICLE_MODEL_INFO_WHEELSFRONT, wheelX, wheelY, wheelZ);
    A3D_CreateStaticBox(0.6, 0.6, 0.5, STEP_X - floatabs(wheelX), SLAB_Y + wheelY, SLAB_TOP + 0.25);

    A3D_CreateStaticBox(1.0, 1.0, 1.0, TARMAC_X + 20.0, TARMAC_Y, TARMAC + 1.0);
    A3D_CreateStaticBox(0.4, 8.0, 0.3, BEAM_X + 0.9, SLAB_Y, SLAB_TOP + 2.8);

    SetTimer("Run", 1500, false);
    return 1;
}

Float:Gap(Float:a, Float:b) {
    return floatabs(a - b);
}

bool:SameTurn(Float:ax, Float:ay, Float:az, Float:bx, Float:by, Float:bz) {
    new Float:aw, Float:ai, Float:aj, Float:ak, Float:bw, Float:bi, Float:bj, Float:bk;
    A3D_EulerToQuaternion(ax, ay, az, aw, ai, aj, ak);
    A3D_EulerToQuaternion(bx, by, bz, bw, bi, bj, bk);
    return floatabs(aw * bw + ai * bi + aj * bj + ak * bk) > 0.99996;
}

CheckLevel(const where[], modelid, Float:x, Float:y, Float:groundZ) {
    new Float:placeZ, Float:rx, Float:ry, Float:rz, A3D_FIT:result;
    new const bool:fits = A3D_FitVehicle(modelid, x, y, groundZ + 0.7, 0.0, placeZ, rx, ry, rz, result);
    new const Float:rest = A3D_GetVehicleRestHeight(modelid);
    new text[96];
    printf("[vehiclefit] model %d %s: fits %d result %d at %.3f (ground %.3f + rest %.3f), lean %.2f %.2f", modelid, where, fits, _:result, placeZ, groundZ, rest, rx, ry);
    format(text, sizeof (text), "model %d stands %s at its rest height, level", modelid, where);
    Check(fits && result == A3D_FIT_OK && Gap(placeZ, groundZ + rest) < 0.02 && floatabs(rx) < 0.5 && floatabs(ry) < 0.5, text);
}

CheckRamp(Float:angle) {
    new Float:placeZ, Float:rx, Float:ry, Float:rz, A3D_FIT:result;
    new const bool:steep = !A3D_FitVehicle(CAR, RAMP_X, SLAB_Y, SKY, angle, placeZ, rx, ry, rz, result) && result == A3D_FIT_STEEP;
    new text[96];
    format(text, sizeof (text), "a ramp of 30 degrees facing %.0f is too steep by default", angle);
    Check(steep, text);

    new const bool:fits = A3D_FitVehicle(CAR, RAMP_X, SLAB_Y, SKY, angle, placeZ, rx, ry, rz, result, .slope = 40.0);
    new Float:hitX, Float:hitY, Float:surfaceZ, Float:normalX, Float:normalY, Float:normalZ, Float:sx, Float:sy, Float:sz;
    A3D_RayCastNormal(RAMP_X, SLAB_Y, SKY + 30.0, RAMP_X, SLAB_Y, SKY - 30.0, hitX, hitY, surfaceZ, normalX, normalY, normalZ);
    A3D_GetSurfaceRotation(normalX, normalY, normalZ, sx, sy, sz, angle);
    new const Float:expected = surfaceZ + A3D_GetVehicleRestHeight(CAR) / floatcos(30.0, degrees);
    printf("[vehiclefit] ramp facing %.0f: fits %d result %d at %.3f (expected %.3f), lean %.2f %.2f %.2f, surface %.2f %.2f %.2f", angle, fits, _:result, placeZ, expected, rx, ry, rz, sx, sy, sz);
    format(text, sizeof (text), "on the ramp facing %.0f it stands over the surface, leaning with it", angle);
    Check(fits && Gap(placeZ, expected) < 0.03 && SameTurn(rx, ry, rz, sx, sy, sz), text);
}

bool:FindShallowSea(&Float:x, &Float:y, &Float:groundZ) {
    for (new Float:seaX = 300.0; seaX <= 700.0; seaX += 100.0) {
        for (new Float:seaY = -1850.0; seaY >= -2300.0; seaY -= 5.0) {
            new Float:level, Float:z, Float:aside;
            if (!A3D_GetWaterLevel(seaX, seaY, level) || !A3D_FindGround(seaX, seaY, level + 1.0, z, .flags = A3D_COLLIDE_MAP, .depth = 30.0)) {
                continue;
            }
            if (level - z < 1.0 || level - z > 6.0) {
                continue;
            }
            if (!A3D_FindGround(seaX + 3.0, seaY + 3.0, level + 1.0, aside, .flags = A3D_COLLIDE_MAP, .depth = 30.0) || Gap(aside, z) > 0.4) {
                continue;
            }
            if (!A3D_FindGround(seaX - 3.0, seaY - 3.0, level + 1.0, aside, .flags = A3D_COLLIDE_MAP, .depth = 30.0) || Gap(aside, z) > 0.4) {
                continue;
            }
            x = seaX;
            y = seaY;
            groundZ = z;
            return true;
        }
    }
    return false;
}

forward Run();
public Run() {
    new Float:groundZ;
    A3D_FindGround(TARMAC_X, TARMAC_Y, TARMAC + 2.0, groundZ);
    CheckLevel("on the tarmac", CAR, TARMAC_X, TARMAC_Y, groundZ);
    CheckLevel("on a slab", CAR, FLAT_X, SLAB_Y, SLAB_TOP);
    CheckLevel("on a slab", BIKE, FLAT_X + 10.0, SLAB_Y, SLAB_TOP);
    CheckLevel("under a beam over its right wheels", CAR, BEAM_X, SLAB_Y, SLAB_TOP);

    new Float:placeZ, Float:rx, Float:ry, Float:rz, A3D_FIT:result;
    new const models[] = { 452, 487, 537, 399, 612 };
    new notLand;
    for (new i; i != sizeof (models); ++i) {
        if (!A3D_FitVehicle(models[i], FLAT_X, SLAB_Y, SLAB_TOP, 0.0, placeZ, rx, ry, rz, result) && result == A3D_FIT_NOT_LAND) {
            ++notLand;
        }
    }
    Check(notLand == sizeof (models), "a boat, a helicopter, a train and ids out of range are no land vehicles");

    Check(!A3D_FitVehicle(CAR, FLAT_X, SLAB_Y, SKY + 400.0, 0.0, placeZ, rx, ry, rz, result) && result == A3D_FIT_NO_GROUND, "no ground within reach");

    Check(!A3D_FitVehicle(CAR, STEP_X, SLAB_Y, SLAB_TOP, 0.0, placeZ, rx, ry, rz, result) && result == A3D_FIT_UNEVEN, "a block of 50 cm under one wheel is uneven");
    A3D_FitVehicle(CAR, STEP_X, SLAB_Y, SLAB_TOP, 0.0, placeZ, rx, ry, rz, result, .step = 0.6);
    printf("[vehiclefit] the block with a step of 60 cm: result %d", _:result);
    Check(result != A3D_FIT_UNEVEN, "a step of 60 cm takes the block");

    CheckRamp(0.0);
    CheckRamp(90.0);

    Check(!A3D_FitVehicle(CAR, TARMAC_X + 20.0, TARMAC_Y, groundZ, 0.0, placeZ, rx, ry, rz, result) && result == A3D_FIT_TAKEN, "a box in the room is in the way");
    Check(A3D_FitVehicle(CAR, TARMAC_X + 20.0, TARMAC_Y, groundZ, 0.0, placeZ, rx, ry, rz, result, .flags = A3D_COLLIDE_MAP), "a box left out of the flags is not");

    new Float:seaX, Float:seaY, Float:seaZ;
    new const bool:sea = FindShallowSea(seaX, seaY, seaZ);
    printf("[vehiclefit] shallow sea at %.1f %.1f, ground %.2f", seaX, seaY, seaZ);
    Check(sea && !A3D_FitVehicle(CAR, seaX, seaY, seaZ, 0.0, placeZ, rx, ry, rz, result) && result == A3D_FIT_WATER, "shallow sea reaches the body");

    new const bool:free = A3D_FitVehicle(CAR, CARS_X, SLAB_Y, SLAB_TOP, 0.0, placeZ, rx, ry, rz, result);
    gMade = CreateVehicle(CAR, CARS_X, SLAB_Y, placeZ, 0.0, -1, -1, -1);
    new const bool:taken = !A3D_FitVehicle(CAR, CARS_X, SLAB_Y, SLAB_TOP, 0.0, placeZ, rx, ry, rz, result) && result == A3D_FIT_TAKEN;
#if defined _INC_open_mp
    Check(free && taken, "a car made in the same callback takes its room");
#else
    Check(free, "the place of the car is free before it is made");
    printf("[vehiclefit] a car made in the same callback takes its room: %d (SA-MP reads the vehicles once a tick)", taken);
#endif
    Check(A3D_FitVehicle(CAR, CARS_X + 5.0, SLAB_Y, SLAB_TOP, 0.0, placeZ, rx, ry, rz, result), "beside it there is room");
    SetTimer("AfterStep", 300, false);
    return 1;
}

forward AfterStep();
public AfterStep() {
    new Float:placeZ, Float:rx, Float:ry, Float:rz, A3D_FIT:result;
    Check(!A3D_FitVehicle(CAR, CARS_X, SLAB_Y, SLAB_TOP, 0.0, placeZ, rx, ry, rz, result) && result == A3D_FIT_TAKEN, "after a step its body takes the room");
    Check(A3D_FitVehicle(CAR, CARS_X, SLAB_Y, SLAB_TOP, 0.0, placeZ, rx, ry, rz, result, .flags = A3D_COLLIDE_MAP | A3D_COLLIDE_STATIC | A3D_COLLIDE_OBJECTS), "vehicles left out of the flags take no room");
    Check(A3D_FitVehicle(CAR, CARS_X, SLAB_Y + 6.0, SLAB_TOP, 0.0, placeZ, rx, ry, rz, result), "45 cm behind the car there is room");
    Check(!A3D_FitVehicle(CAR, CARS_X, SLAB_Y + 6.0, SLAB_TOP, 0.0, placeZ, rx, ry, rz, result, .ends = 0.5) && result == A3D_FIT_TAKEN, "not with 50 cm kept clear at the ends");
    Check(A3D_FitVehicle(CAR, CARS_X + 2.6, SLAB_Y, SLAB_TOP, 0.0, placeZ, rx, ry, rz, result), "21 cm beside the car there is room");
    Check(!A3D_FitVehicle(CAR, CARS_X + 2.6, SLAB_Y, SLAB_TOP, 0.0, placeZ, rx, ry, rz, result, .sides = 0.3) && result == A3D_FIT_TAKEN, "not with 30 cm kept clear at the sides");
    DestroyVehicle(gMade);
    printf("[vehiclefit] DONE checks %d failures %d", gChecks, gFailures);
    SendRconCommand("exit");
    return 1;
}
