#define OPEN_MP_NO_WRAPPER_WARNING
#include <a_samp>
#include <3DAndreas>

/**
 * A3D_IsModelColliding and A3D_OverlapModel place a model by its origin, as A3D_CreateObject does:
 * a model meets an object of itself, held still in the air, over a span of offsets centred on the
 * object, upright and lying on its side, also for models whose centre of mass lies far from their
 * origin, as the lamp posts.
 */

#define SPOT_Y (-2600.0)
#define SPOT_Z (60.0)
#define SCAN (20.0)
#define SCAN_STEP (0.01)
#define CENTRED (0.01)

new const gModels[] = { 1294, 1226, 1220, 3594 };

new gChecks, gFailures;

Check(bool:ok, const what[], modelid) {
    ++gChecks;
    if (!ok) {
        ++gFailures;
    }
    printf("[modelplace] %s model %d %s", ok ? ("ok  ") : ("FAIL"), modelid, what);
}

Physic:Hold(Physic:physicid) {
    A3D_SetGravity(physicid, 0.0);

    return physicid;
}

bool:Meets(modelid, bool:overlap, Float:x, Float:y, Float:z, Float:ry) {
    if (!overlap) {
        return A3D_IsModelColliding(modelid, x, y, z, 0.0, ry, 0.0, .flags = A3D_COLLIDE_OBJECTS);
    }

    new A3D_HIT:types[4], hitids[4];

    return A3D_OverlapModel(modelid, x, y, z, 0.0, ry, 0.0, types, hitids, .flags = A3D_COLLIDE_OBJECTS) != 0;
}

/**
 * The middle of the offsets along X (`alongX`) or Z where a model meets the object at the spot.
 */
Float:MiddleOf(modelid, bool:overlap, Float:x, Float:ry, bool:alongX) {
    new Float:low = SCAN, Float:high = -SCAN;

    for (new Float:offset = -SCAN; offset <= SCAN; offset += SCAN_STEP) {
        if (!Meets(modelid, overlap, alongX ? x + offset : x, SPOT_Y, alongX ? SPOT_Z : SPOT_Z + offset, ry)) {
            continue;
        }
        if (offset < low) {
            low = offset;
        }
        high = offset;
    }

    return low > high ? SCAN : (low + high) * 0.5;
}

Measure(modelid, Float:x) {
    new const Physic:upright = Hold(A3D_CreateObject(modelid, x, SPOT_Y, SPOT_Z, 0.0, 0.0, 0.0));
    new const Float:colliding = MiddleOf(modelid, false, x, 0.0, false), Float:overlapping = MiddleOf(modelid, true, x, 0.0, false);
    A3D_DestroyObject(upright);

    new const Physic:lying = Hold(A3D_CreateObject(modelid, x, SPOT_Y, SPOT_Z, 0.0, 90.0, 0.0));
    new const Float:turned = MiddleOf(modelid, false, x, 90.0, true);
    A3D_DestroyObject(lying);

    printf("[modelplace] model %d: middle %.3f colliding, %.3f overlapping, %.3f lying", modelid, colliding, overlapping, turned);
    Check(floatabs(colliding) <= CENTRED, "is colliding round where it stands", modelid);
    Check(floatabs(overlapping) <= CENTRED, "overlaps round where it stands", modelid);
    Check(floatabs(turned) <= CENTRED, "is colliding round where it lies", modelid);
}

main() {}

public OnGameModeInit() {
    SetTimer("Run", 1500, false);
    return 1;
}

forward Run();
public Run() {
    for (new i; i != sizeof (gModels); ++i) {
        Measure(gModels[i], 1500.0 + float(i) * 50.0);
    }
    printf("[modelplace] DONE checks %d failures %d", gChecks, gFailures);
    SendRconCommand("exit");
    return 1;
}
