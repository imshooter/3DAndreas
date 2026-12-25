#define OPEN_MP_NO_WRAPPER_WARNING
#include <a_samp>
#include <3DAndreas>

/**
 * A3D_PutDownModel against the calls it stands for, a sweep ahead and A3D_RestModel from where it
 * stopped, on level ground, on a ramp and towards a wall; a crate carried at a wall rests in front
 * of it; a crate carried over a low table rests on the table; nothing under it gives where it was
 * carried to. A crate that would hang from the edge of a table or stay on a steep slope comes back
 * to the floor, and one that starts inside a wall goes behind where it started.
 */

#define SKY (400.0)
#define SLAB_TOP (SKY + 0.5)
#define FLAT_X (1800.0)
#define RAMP_X (1900.0)
#define WALL_X (2000.0)
#define TABLE_X (2100.0)
#define STEEP_X (2200.0)
#define SLAB_Y (-2400.0)
#define CRATE (1220)
#define HANDS (1.2)
#define CLEARANCE (0.001)

new gChecks, gFailures, Physic:gTable;
new const gModels[] = { 1220, 2114, 1271, 3594, 1294 };

Check(bool:ok, const what[]) {
    ++gChecks;
    if (!ok) {
        ++gFailures;
    }
    printf("[putdown] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

main() {}

public OnGameModeInit() {
    A3D_CreateStaticBox(40.0, 40.0, 1.0, FLAT_X, SLAB_Y, SKY);
    A3D_CreateStaticBox(40.0, 40.0, 1.0, RAMP_X, SLAB_Y, SKY, 20.0, 0.0, 0.0);
    A3D_CreateStaticBox(40.0, 40.0, 1.0, WALL_X, SLAB_Y, SKY);
    A3D_CreateStaticBox(0.2, 40.0, 4.0, WALL_X + 1.0, SLAB_Y, SLAB_TOP + 2.0);
    A3D_CreateStaticBox(40.0, 40.0, 1.0, TABLE_X, SLAB_Y, SKY);
    gTable = A3D_CreateStaticBox(1.0, 2.0, 0.6, TABLE_X + 1.5, SLAB_Y, SLAB_TOP + 0.3);
    A3D_CreateStaticBox(1.0, 2.0, 0.6, TABLE_X + 4.5, SLAB_Y, SLAB_TOP + 0.3);
    A3D_CreateStaticBox(40.0, 40.0, 1.0, STEEP_X, SLAB_Y, SKY);
    A3D_CreateStaticBox(8.0, 40.0, 0.2, STEEP_X + 3.0, SLAB_Y, SLAB_TOP + 3.0, 0.0, -60.0, 0.0);
    SetTimer("Run", 1500, false);
    return 1;
}

Float:Gap(Float:a, Float:b) {
    return floatabs(a - b);
}

/**
 * How far a model reaches from its position, whichever way it is turned.
 */
Float:Radius(modelid) {
    new Float:minX, Float:minY, Float:minZ, Float:maxX, Float:maxY, Float:maxZ;
    A3D_GetModelVisualBox(modelid, minX, minY, minZ, maxX, maxY, maxZ);

    new const
        Float:low = VectorSize(minX, minY, minZ),
        Float:high = VectorSize(maxX, maxY, maxZ)
    ;
    return low > high ? low : high;
}

/**
 * Puts a model down ahead of a place both ways, with the native and with a sweep ahead and
 * A3D_RestModel, and whether they agree.
 */
bool:Agrees(modelid, Float:x, Float:y, Float:z, Float:angle) {
    new const
        Float:toX = x + 0.85 * floatsin(-angle, degrees),
        Float:toY = y + 0.85 * floatcos(-angle, degrees)
    ;

    new Float:turnX, Float:turnY, Float:turnZ, Float:heldX, Float:heldY, Float:heldZ;
    A3D_GetModelRestRotation(modelid, 0.0, 0.0, 0.0, turnX, turnY, turnZ);
    A3D_GetOffsetRotation(0.0, 0.0, angle, turnX, turnY, turnZ, heldX, heldY, heldZ);

    new Float:putX, Float:putY, Float:putZ, Float:prx, Float:pry, Float:prz, Float:pnx, Float:pny, Float:pnz;
    new const bool:put = A3D_PutDownModel(modelid, x, y, z, toX, toY, heldX, heldY, heldZ, putX, putY, putZ, prx, pry, prz, pnx, pny, pnz, .depth = 12.0);

    new Float:reachX, Float:reachY, Float:reachZ;
    if (A3D_SweepModel(modelid, x, y, z, toX, toY, z, heldX, heldY, heldZ, reachX, reachY, reachZ)) {
        reachX -= CLEARANCE * floatsin(-angle, degrees);
        reachY -= CLEARANCE * floatcos(-angle, degrees);
    }

    new Float:restX, Float:restY, Float:restZ, Float:rx, Float:ry, Float:rz, Float:nx, Float:ny, Float:nz;
    new const bool:rests = A3D_RestModel(modelid, reachX, reachY, z, heldX, heldY, heldZ, restX, restY, restZ, rx, ry, rz, nx, ny, nz, .depth = 12.0);

    new const bool:agrees = put == rests && Gap(putX, restX) < 0.0005 && Gap(putY, restY) < 0.0005 && Gap(putZ, restZ) < 0.0005 && Gap(prx, rx) < 0.0001 && Gap(pry, ry) < 0.0001 && Gap(prz, rz) < 0.0001 && Gap(pnx, nx) < 0.0001 && Gap(pny, ny) < 0.0001 && Gap(pnz, nz) < 0.0001;
    if (!agrees) {
        printf("[putdown] model %d at %.1f %.1f facing %.0f: %.3f %.3f %.3f, the calls %.3f %.3f %.3f", modelid, x, y, angle, putX, putY, putZ, restX, restY, restZ);
    }
    return agrees;
}

forward Run();
public Run() {
    new agreed, tried;
    for (new i; i != sizeof (gModels); ++i) {
        for (new Float:angle = 0.0; angle < 360.0; angle += 45.0) {
            tried += 3;
            agreed += _:Agrees(gModels[i], FLAT_X + float(i) * 4.0, SLAB_Y, SLAB_TOP + HANDS, angle);
            agreed += _:Agrees(gModels[i], RAMP_X + float(i) * 4.0, SLAB_Y, SLAB_TOP + 4.0 + HANDS, angle);
            agreed += _:Agrees(gModels[i], WALL_X + 0.7 - Radius(gModels[i]), SLAB_Y, SLAB_TOP + HANDS, angle);
        }
    }
    printf("[putdown] %d of %d agree with a sweep ahead and A3D_RestModel", agreed, tried);
    Check(agreed == tried, "it rests where a sweep ahead and A3D_RestModel put it");

    new Float:minX, Float:minY, Float:minZ, Float:maxX, Float:maxY, Float:maxZ;
    A3D_GetModelVisualBox(CRATE, minX, minY, minZ, maxX, maxY, maxZ);

    new Float:restX, Float:restY, Float:restZ, Float:rx, Float:ry, Float:rz, Float:nx, Float:ny, Float:nz, A3D_HIT:type, hitid;
    new const bool:wall = A3D_PutDownModel(CRATE, WALL_X, SLAB_Y, SLAB_TOP + HANDS, WALL_X + 2.0, SLAB_Y, 0.0, 0.0, 0.0, restX, restY, restZ, .align = false);
    printf("[putdown] a crate carried at a wall rests at %.3f %.3f, its front %.3f, the wall %.3f", restX, restZ, restX + maxX, WALL_X + 0.9);
    Check(wall && restX + maxX <= WALL_X + 0.9 + 0.01 && restX + maxX > WALL_X + 0.8 && Gap(restZ, SLAB_TOP - minZ) < 0.02, "a crate carried at a wall rests on the floor in front of it");

    new const bool:table = A3D_PutDownModel(CRATE, TABLE_X, SLAB_Y, SLAB_TOP + 0.6 - minZ + 0.2, TABLE_X + 1.5, SLAB_Y, 0.0, 0.0, 0.0, restX, restY, restZ, rx, ry, rz, nx, ny, nz, type, hitid, .align = false);
    printf("[putdown] a crate carried over a table rests at %.3f %.3f on type %d id %d, the table top %.3f", restX, restZ, _:type, hitid, SLAB_TOP + 0.6);
    Check(table && Gap(restX, TABLE_X + 1.5) < 0.001 && Gap(restZ, SLAB_TOP + 0.6 - minZ) < 0.02 && type == A3D_HIT_STATIC && hitid == _:gTable, "a crate carried over a low table rests on the table");

    new const bool:sky = A3D_PutDownModel(CRATE, FLAT_X, SLAB_Y, SKY + 300.0, FLAT_X + 1.0, SLAB_Y + 1.0, 0.0, 0.0, 0.0, restX, restY, restZ, .depth = 10.0);
    Check(!sky && Gap(restX, FLAT_X + 1.0) < 0.001 && Gap(restY, SLAB_Y + 1.0) < 0.001 && Gap(restZ, SKY + 300.0) < 0.001, "nothing under it gives where it was carried to");

    for (new Float:reach = 0.4; reach < 1.0; reach += 0.1) {
        A3D_PutDownModel(CRATE, TABLE_X, SLAB_Y, SLAB_TOP + 0.6 - minZ + 0.2, TABLE_X + reach, SLAB_Y, 0.0, 0.0, 0.0, restX, restY, restZ, .align = false);
        if (Gap(restZ, SLAB_TOP - minZ) > 0.02 || restX + maxX > TABLE_X + 1.0 + 0.01) {
            break;
        }
    }
    printf("[putdown] a crate carried to the edge of a table rests at %.3f %.3f, its front %.3f, the table %.3f", restX, restZ, restX + maxX, TABLE_X + 1.0);
    Check(Gap(restZ, SLAB_TOP - minZ) < 0.02 && restX + maxX <= TABLE_X + 1.0 + 0.01 && restX + maxX > TABLE_X + 0.9, "a crate that would hang from a table comes back to the floor beside it");

    A3D_PutDownModel(CRATE, TABLE_X + 2.2, SLAB_Y, SLAB_TOP + 0.6 - minZ + 0.2, TABLE_X + 3.8, SLAB_Y, 0.0, 0.0, 0.0, restX, restY, restZ, .align = false);
    printf("[putdown] a crate carried from the edge of a table to another rests at %.3f %.3f, its front %.3f, the table %.3f", restX, restZ, restX + maxX, TABLE_X + 4.0);
    Check(Gap(restZ, SLAB_TOP - minZ) < 0.02 && restX + maxX <= TABLE_X + 4.0 + 0.01 && restX + maxX > TABLE_X + 3.9, "a crate that hangs where it starts too comes back no farther than it needs");

    A3D_PutDownModel(CRATE, STEEP_X - 1.0, SLAB_Y, SLAB_TOP + 4.0, STEEP_X + 2.0, SLAB_Y, 0.0, 0.0, 0.0, restX, restY, restZ);
    printf("[putdown] a crate carried over a steep slope rests at %.3f %.3f", restX, restZ);
    Check(Gap(restZ, SLAB_TOP - minZ) < 0.05, "a crate carried over a steep slope comes back to its foot");

    A3D_PutDownModel(CRATE, WALL_X + 0.9 - maxX * 0.5, SLAB_Y, SLAB_TOP + HANDS, WALL_X + 2.0, SLAB_Y, 0.0, 0.0, 0.0, restX, restY, restZ, .align = false);
    printf("[putdown] a crate that starts in a wall rests at %.3f %.3f, its front %.3f, the wall %.3f", restX, restZ, restX + maxX, WALL_X + 0.9);
    Check(restX + maxX <= WALL_X + 0.9 + 0.01 && restX + maxX > WALL_X + 0.8 && Gap(restZ, SLAB_TOP - minZ) < 0.02, "a crate that starts in a wall rests in front of it");

    printf("[putdown] DONE checks %d failures %d", gChecks, gFailures);
    SendRconCommand("exit");
    return 1;
}
