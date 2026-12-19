#define OPEN_MP_NO_WRAPPER_WARNING
#include <a_samp>
#include <3DAndreas>

/**
 * A3D_RestModel against the calls it stands for, a ray down, the rotation of the surface, the turn
 * of the model and a sweep down, on level ground and on a ramp; a crate whose edge meets a block the
 * ray at its middle misses; a model that starts inside a box; nothing under it; and shallow sea,
 * where it rests on the bottom.
 */

#define SKY (400.0)
#define SLAB_TOP (SKY + 0.5)
#define FLAT_X (1800.0)
#define RAMP_X (1900.0)
#define EDGE_X (2000.0)
#define INSIDE_X (2100.0)
#define SLAB_Y (-2400.0)
#define CRATE (1220)

new gChecks, gFailures, Physic:gBlock;
new const gModels[] = { 1220, 2114, 1271, 3594, 1294 };

Check(bool:ok, const what[]) {
    ++gChecks;
    if (!ok) {
        ++gFailures;
    }
    printf("[restmodel] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

main() {}

public OnGameModeInit() {
    A3D_CreateStaticBox(40.0, 40.0, 1.0, FLAT_X, SLAB_Y, SKY);
    A3D_CreateStaticBox(40.0, 40.0, 1.0, RAMP_X, SLAB_Y, SKY, 20.0, 0.0, 0.0);
    A3D_CreateStaticBox(40.0, 40.0, 1.0, EDGE_X, SLAB_Y, SKY);
    gBlock = A3D_CreateStaticBox(0.4, 2.0, 0.3, EDGE_X + 0.4, SLAB_Y, SLAB_TOP + 0.15);
    A3D_CreateStaticBox(40.0, 40.0, 1.0, INSIDE_X, SLAB_Y, SKY);
    A3D_CreateStaticBox(3.0, 3.0, 3.0, INSIDE_X, SLAB_Y, SLAB_TOP + 1.5);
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

/**
 * Puts a model down at a place both ways, with the native and with the calls item.inc made, and
 * whether they agree.
 */
bool:Agrees(modelid, Float:x, Float:y, Float:angle) {
    new Float:restX, Float:restY, Float:restZ, Float:turnX, Float:turnY, Float:turnZ;
    A3D_GetModelRestRotation(modelid, 0.0, 0.0, 0.0, turnX, turnY, turnZ);

    new Float:levelX, Float:levelY, Float:levelZ;
    A3D_GetOffsetRotation(0.0, 0.0, angle, turnX, turnY, turnZ, levelX, levelY, levelZ);

    new Float:rx, Float:ry, Float:rz, Float:nx, Float:ny, Float:nz;
    new const bool:rests = A3D_RestModel(modelid, x, y, SKY + 12.0, levelX, levelY, levelZ, restX, restY, restZ, rx, ry, rz, nx, ny, nz, .depth = 24.0);

    new Float:hitX, Float:hitY, Float:hitZ, Float:normalX, Float:normalY, Float:normalZ;
    A3D_RayCastNormal(x, y, SKY + 12.0, x, y, SKY - 12.0, hitX, hitY, hitZ, normalX, normalY, normalZ);

    new Float:surfaceX, Float:surfaceY, Float:surfaceZ, Float:objectX, Float:objectY, Float:objectZ;
    A3D_GetSurfaceRotation(normalX, normalY, normalZ, surfaceX, surfaceY, surfaceZ, angle);
    A3D_GetOffsetRotation(surfaceX, surfaceY, surfaceZ, turnX, turnY, turnZ, objectX, objectY, objectZ);

    new Float:sweptX, Float:sweptY, Float:sweptZ;
    A3D_SweepModel(modelid, x, y, SKY + 12.0, x, y, SKY - 12.0, objectX, objectY, objectZ, sweptX, sweptY, sweptZ);

    new const bool:agrees = rests && Gap(restX, sweptX) < 0.001 && Gap(restY, sweptY) < 0.001 && Gap(restZ, sweptZ) < 0.001 && SameTurn(rx, ry, rz, objectX, objectY, objectZ) && Gap(nx, normalX) < 0.001 && Gap(ny, normalY) < 0.001 && Gap(nz, normalZ) < 0.001;
    if (!agrees) {
        printf("[restmodel] model %d at %.1f %.1f facing %.0f: %.3f %.3f %.3f turned %.2f %.2f %.2f, the calls %.3f %.3f %.3f turned %.2f %.2f %.2f", modelid, x, y, angle, restX, restY, restZ, rx, ry, rz, sweptX, sweptY, sweptZ, objectX, objectY, objectZ);
    }
    return agrees;
}

bool:FindShallowSea(&Float:x, &Float:y, &Float:level) {
    for (new Float:seaY = -1850.0; seaY >= -2300.0; seaY -= 5.0) {
        new Float:z;
        if (A3D_GetWaterLevel(300.0, seaY, level) && A3D_FindGround(300.0, seaY, level + 1.0, z, .flags = A3D_COLLIDE_MAP, .depth = 30.0) && level - z > 1.0) {
            x = 300.0;
            y = seaY;
            return true;
        }
    }
    return false;
}

forward Run();
public Run() {
    new agreed, tried;
    for (new i; i != sizeof (gModels); ++i) {
        for (new Float:angle = 0.0; angle < 360.0; angle += 45.0) {
            tried += 2;
            agreed += _:Agrees(gModels[i], FLAT_X + float(i) * 4.0, SLAB_Y, angle);
            agreed += _:Agrees(gModels[i], RAMP_X + float(i) * 4.0, SLAB_Y, angle);
        }
    }
    printf("[restmodel] %d of %d agree with the calls of item.inc", agreed, tried);
    Check(agreed == tried, "it rests as the ray, the surface rotation, the turn and the sweep put it");

    new Float:minX, Float:minY, Float:minZ, Float:maxX, Float:maxY, Float:maxZ;
    A3D_GetModelVisualBox(CRATE, minX, minY, minZ, maxX, maxY, maxZ);
    new Float:restX, Float:restY, Float:restZ, Float:rx, Float:ry, Float:rz, Float:nx, Float:ny, Float:nz, A3D_HIT:type, hitid;
    A3D_RestModel(CRATE, EDGE_X, SLAB_Y, SKY + 12.0, 0.0, 0.0, 0.0, restX, restY, restZ, rx, ry, rz, nx, ny, nz, type, hitid, .align = false, .depth = 24.0);
    printf("[restmodel] a crate half over a block rests at %.3f on type %d id %d, the block top %.3f, its bottom %.3f under it", restZ, _:type, hitid, SLAB_TOP + 0.3, minZ);
    Check(Gap(restZ, SLAB_TOP + 0.3 - minZ) < 0.02 && type == A3D_HIT_STATIC && hitid == _:gBlock, "a crate whose edge is over a block rests on the block");

    new Float:hitX, Float:hitY, Float:hitZ;
    A3D_RayCast(INSIDE_X, SLAB_Y, SLAB_TOP + 1.0, INSIDE_X, SLAB_Y, SKY - 12.0, hitX, hitY, hitZ);
    new const bool:inside = A3D_RestModel(CRATE, INSIDE_X, SLAB_Y, SLAB_TOP + 1.0, 0.0, 0.0, 0.0, restX, restY, restZ);
    printf("[restmodel] a crate starting inside a box rests at %.3f, the ray meets %.3f, its bottom %.3f under it", restZ, hitZ, minZ);
    Check(inside && Gap(restZ, hitZ - minZ) < 0.002, "a model that starts inside something rests with its bottom on the surface under it");

    Check(!A3D_RestModel(CRATE, FLAT_X, SLAB_Y, SKY + 300.0, 0.0, 0.0, 0.0, restX, restY, restZ, .depth = 10.0), "nothing within reach under it");

    new Float:seaX, Float:seaY, Float:level;
    new const bool:sea = FindShallowSea(seaX, seaY, level);
    new const bool:bottom = sea && A3D_RestModel(CRATE, seaX, seaY, level + 1.0, 0.0, 0.0, 0.0, restX, restY, restZ, .depth = 30.0, .flags = A3D_COLLIDE_ALL | A3D_COLLIDE_WATER);
    printf("[restmodel] in the sea at %.1f %.1f, water %.2f, rests at %.2f", seaX, seaY, level, restZ);
    Check(bottom && restZ < level - 0.5, "in water it rests on the bottom");

    printf("[restmodel] DONE checks %d failures %d", gChecks, gFailures);
    SendRconCommand("exit");
    return 1;
}
