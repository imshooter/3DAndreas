#include <open.mp>
#include <3DAndreas>

/**
 * Checks that the ground the columns give is the ground a ray straight down gives, once the columns
 * are filled: from random heights and depths across the whole map, with and without the static
 * bodies and the water, in every world and in world 1, in every interior and in interior 0, under a
 * building removed for one world only and on a static box.
 */

#define POINTS                          (20000)
#define MAP_HALF                        (2900.0)
#define TOLERANCE                       (0.01)
#define WAIT                            (3000)
#define REMOVED_WORLD                   (1)
#define REMOVAL_RADIUS                  (300.0)

static
    gChecks,
    gFailures,
    gSeed = 0x1B873593
;

main() {}

static stock Check(bool:condition, const label[]) {
    ++gChecks;

    if (!condition) {
        ++gFailures;
        printf("[ground] FAIL %s", label);
    }
}

static stock Next() {
    gSeed ^= gSeed << 13;
    gSeed ^= gSeed >>> 17;
    gSeed ^= gSeed << 5;

    return gSeed;
}

static stock Float:Unit() {
    return float((Next() >>> 8) % 65536) / 65536.0;
}

/**
 * Whether the ground and a ray straight down agree on a point: both find nothing, or both find a
 * height within `TOLERANCE`.
 */
static stock bool:Agrees(Float:x, Float:y, Float:z, Float:depth, worldid, A3D_COLLIDE:flags, interiorid, &Float:ground) {
    new
        Float:hitX,
        Float:hitY,
        Float:hitZ
    ;

    new const
        bool:found = A3D_FindGround(x, y, z, ground, worldid, flags, depth, interiorid),
        bool:hit = A3D_RayCast(x, y, z, x, y, z - depth, hitX, hitY, hitZ, .worldid = worldid, .flags = flags, .interiorid = interiorid)
    ;

    if (found != hit) {
        printf("[ground] at %.2f %.2f from %.2f down %.2f, world %i, flags %i, interior %i: ground %i, ray %i", x, y, z, depth, worldid, _:flags, interiorid, found, hit);

        return false;
    }

    if (found && floatabs(ground - hitZ) > TOLERANCE) {
        printf("[ground] at %.2f %.2f from %.2f down %.2f, world %i, flags %i, interior %i: ground %.3f, ray %.3f", x, y, z, depth, worldid, _:flags, interiorid, ground, hitZ);

        return false;
    }

    return true;
}

static stock RandomPoints() {
    new const
        A3D_COLLIDE:flags[] = {
            A3D_COLLIDE_MAP,
            A3D_COLLIDE_MAP | A3D_COLLIDE_STATIC,
            A3D_COLLIDE_MAP | A3D_COLLIDE_WATER,
            A3D_COLLIDE_MAP | A3D_COLLIDE_STATIC | A3D_COLLIDE_WATER
        },
        worlds[] = { -1, 0, REMOVED_WORLD },
        interiors[] = { -1, 0 }
    ;

    new
        Float:ground,
        disagreements
    ;

    for (new i; i != POINTS; ++i) {
        new const
            Float:x = Unit() * MAP_HALF * 2.0 - MAP_HALF,
            Float:y = Unit() * MAP_HALF * 2.0 - MAP_HALF,
            Float:z = Unit() * 450.0 - 50.0,
            Float:depth = 1.0 + Unit() * 999.0
        ;

        if (!Agrees(x, y, z, depth, worlds[i % sizeof (worlds)], flags[i % sizeof (flags)], interiors[i % sizeof (interiors)], ground)) {
            ++disagreements;
        }
    }

    printf("[ground] %i random points, %i disagreements", POINTS, disagreements);
    Check(disagreements == 0, "the ground agrees with a ray down at random points");
}

static stock RemovedBuilding() {
    new const
        Float:x = 1700.0,
        Float:y = -2500.0
    ;

    new
        Float:hitX,
        Float:hitY,
        Float:hitZ,
        A3D_HIT:type,
        modelid,
        Float:ground,
        Float:elsewhere
    ;

    Check(A3D_RayCast(x, y, 300.0, x, y, -50.0, hitX, hitY, hitZ, type, modelid, .flags = A3D_COLLIDE_MAP) && type == A3D_HIT_MAP, "the airport has a map piece to remove");
    A3D_RemoveBuilding(modelid, hitX, hitY, hitZ, REMOVAL_RADIUS, REMOVED_WORLD);
    Check(Agrees(x, y, 300.0, 350.0, REMOVED_WORLD, A3D_COLLIDE_MAP, -1, ground), "the ground agrees under a building removed for one world");
    Check(Agrees(x, y, 300.0, 350.0, 0, A3D_COLLIDE_MAP, -1, elsewhere), "the ground agrees beside it in another world");
    Check(ground != elsewhere, "the removal changes the ground of its world only");
    A3D_RestoreBuilding(modelid, hitX, hitY, hitZ, REMOVAL_RADIUS, REMOVED_WORLD);
}

static stock StaticBox() {
    new const
        Float:x = 1720.0,
        Float:y = -2480.0,
        Physic:box = A3D_CreateStaticBox(4.0, 4.0, 1.0, x, y, 40.0)
    ;

    new
        Float:ground
    ;

    Check(Agrees(x, y, 100.0, 200.0, -1, A3D_COLLIDE_MAP | A3D_COLLIDE_STATIC, -1, ground) && floatabs(ground - 40.5) < TOLERANCE, "the ground is the top of a static box");
    Check(Agrees(x, y, 100.0, 200.0, -1, A3D_COLLIDE_MAP, -1, ground) && ground < 40.0, "the ground passes the box when static bodies are left out");
    A3D_DestroyObject(box);
}

forward @Ground_Run();
public @Ground_Run() {
    RandomPoints();
    RemovedBuilding();
    StaticBox();
    printf("[ground] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");

    return 1;
}

public OnGameModeInit() {
    SetTimer("@Ground_Run", WAIT, false);

    return 1;
}
