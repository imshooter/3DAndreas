#include <open.mp>
#include <3DAndreas>

/**
 * Checks that the ground the columns give is the first surface a ray straight down meets, once the
 * columns are filled. A difference past `HOLE` is a hole and fails, and one past `TOLERANCE` is
 * counted, as two surfaces a few millimetres apart at the edge of a triangle may come in either
 * order.
 *
 * - Random points: random heights and depths across the whole map and past the edge of the
 *   columns, with and without the static bodies and the water, in every world and in world 1, in
 *   every interior and in interior 0.
 * - Under structures: searches down random columns from the sky and from the middle of each gap
 *   between two surfaces Jolt lists there, which must find the next one down, as under a bridge,
 *   an arcade or a roof.
 * - Interiors: the same searches wherever the map stands above `OUTSIDE`, where the game keeps its
 *   interiors, in every interior and in each one.
 * - Seams: lines of consecutive floats, the finest steps a position can take, across the edges of
 *   triangles, where a ground that drops at one step and comes back at the next is a crack.
 * - A building removed for one world only, and a static box.
 */

#define POINTS                          (100000)
#define COLUMNS                         (20000)
#define MAP_HALF                        (3100.0)
#define TOLERANCE                       (0.01)
#define HOLE                            (0.05)
#define GAP                             (0.5)
#define APART                           (1000000.0)
#define SKY                             (3000.0)
#define FLOOR                           (-100.0)
#define OUTSIDE                         (600.0)
#define GRID                            (10.0)
#define LAST_INTERIOR                   (18)
#define LINES                           (1000)
#define STEPS                           (4000)
#define WAIT                            (3000)
#define REMOVED_WORLD                   (1)
#define REMOVAL_RADIUS                  (300.0)
#define LIST_SIZE                       (32)
#define SHOWN                           (10)

static
    gChecks,
    gFailures,
    gSeed = 0x1B873593,
    gBeside,
    Float:gHeights[STEPS]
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
 * Whether the ground lies among the surfaces Jolt finds at the floats around a point, or finds
 * nothing where one of them does. On a wall almost upright the height under a point moves by
 * centimetres from one float to the next, and Jolt, which keeps a mesh in 21 bits, sets its corners
 * a fraction of a millimetre away from the model.
 */
static stock bool:Beside(Float:x, Float:y, Float:top, Float:bottom, bool:found, Float:ground, worldid, A3D_COLLIDE:flags, interiorid) {
    new
        Float:hitX,
        Float:hitY,
        Float:hitZ,
        Float:lowest,
        Float:highest,
        bool:hits,
        bool:missed
    ;

    for (new dx = -1; dx <= 1; ++dx) {
        for (new dy = -1; dy <= 1; ++dy) {
            new const
                Float:aroundX = Float:(_:x + dx),
                Float:aroundY = Float:(_:y + dy)
            ;

            if (!A3D_RayCast(aroundX, aroundY, top, aroundX, aroundY, bottom, hitX, hitY, hitZ, .worldid = worldid, .flags = flags, .interiorid = interiorid)) {
                missed = true;
                continue;
            }

            if (!hits || hitZ < lowest) {
                lowest = hitZ;
            }

            if (!hits || hitZ > highest) {
                highest = hitZ;
            }

            hits = true;
        }
    }

    if (!found) {
        return missed;
    }

    return hits && ground >= lowest - TOLERANCE && ground <= highest + TOLERANCE;
}

/**
 * How far the ground lies from the first surface under a point: `0.0` when neither finds anything,
 * and `APART` when only one of them does. Jolt finds the side of a sphere a few millimetres off
 * along a ray hundreds of metres long, so the surface is the one a short ray over both the ground
 * and the hit of the long ray meets. A ground that lies a float aside from it counts as the same
 * surface, and `gBeside` counts them.
 */
static stock Float:Difference(Float:x, Float:y, Float:z, Float:depth, worldid, A3D_COLLIDE:flags, interiorid, &Float:ground, &Float:surface = 0.0) {
    new
        Float:hitX,
        Float:hitY,
        Float:hitZ
    ;

    new const
        bool:found = A3D_FindGround(x, y, z, ground, worldid, flags, depth, interiorid),
        bool:hit = A3D_RayCast(x, y, z, x, y, z - depth, hitX, hitY, hitZ, .worldid = worldid, .flags = flags, .interiorid = interiorid)
    ;

    if (!found && !hit) {
        return 0.0;
    }

    new const
        Float:first = found ? ground : hitZ,
        Float:second = hit ? hitZ : ground,
        Float:high = (first > second ? first : second) + 1.0,
        Float:low = (first < second ? first : second) - 1.0,
        Float:top = high < z ? high : z,
        Float:bottom = low > z - depth ? low : z - depth,
        bool:met = A3D_RayCast(x, y, top, x, y, bottom, hitX, hitY, surface, .worldid = worldid, .flags = flags, .interiorid = interiorid),
        Float:difference = found != met ? APART : (found ? floatabs(ground - surface) : 0.0)
    ;

    if (difference > TOLERANCE && Beside(x, y, top, bottom, found, ground, worldid, flags, interiorid)) {
        ++gBeside;

        return 0.0;
    }

    return difference;
}

/**
 * Prints the ground at a point, the surface under it and the first surfaces Jolt lists there.
 */
static stock Describe(Float:x, Float:y, Float:z, Float:depth, worldid, A3D_COLLIDE:flags, interiorid) {
    new
        Float:xs[LIST_SIZE],
        Float:ys[LIST_SIZE],
        Float:zs[LIST_SIZE],
        A3D_HIT:types[LIST_SIZE],
        ids[LIST_SIZE],
        materials[LIST_SIZE],
        Float:ground,
        Float:surface
    ;

    Difference(x, y, z, depth, worldid, flags, interiorid, ground, surface);

    new const
        count = A3D_RayCastAll(x, y, z, x, y, z - depth, xs, ys, zs, types, ids, materials, .worldid = worldid, .flags = flags, .interiorid = interiorid)
    ;

    printf("[ground] hole at %.4f %.4f from %.3f down %.3f, world %i, flags %i, interior %i: ground %.3f, surface %.3f", x, y, z, depth, worldid, _:flags, interiorid, ground, surface);

    for (new i; i != count && i != 4; ++i) {
        printf("[ground]   Jolt hit %i: z %.3f, type %i, id %i", i, zs[i], _:types[i], ids[i]);
    }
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
        holes,
        apart
    ;

    for (new i; i != POINTS; ++i) {
        new const
            Float:x = Unit() * MAP_HALF * 2.0 - MAP_HALF,
            Float:y = Unit() * MAP_HALF * 2.0 - MAP_HALF,
            Float:z = Unit() * 450.0 - 50.0,
            Float:depth = 1.0 + Unit() * 999.0,
            worldid = worlds[i % sizeof (worlds)],
            A3D_COLLIDE:mask = flags[i % sizeof (flags)],
            interiorid = interiors[i % sizeof (interiors)],
            Float:difference = Difference(x, y, z, depth, worldid, mask, interiorid, ground)
        ;

        if (difference > HOLE) {
            if (holes < SHOWN) {
                Describe(x, y, z, depth, worldid, mask, interiorid);
            }

            ++holes;
        } else if (difference > TOLERANCE) {
            ++apart;
        }
    }

    printf("[ground] %i random points: %i holes, %i more than 1 cm apart", POINTS, holes, apart);
    Check(holes == 0, "the ground agrees with a ray down at random points");
}

/**
 * Searches down a column from the sky and from the middle of each gap between two surfaces Jolt
 * lists there, which must find the next surface down, and counts the searches, the holes and the
 * differences past `TOLERANCE`.
 */
static stock SearchColumn(Float:x, Float:y, interiorid, &cases, &holes, &apart) {
    new
        Float:xs[LIST_SIZE],
        Float:ys[LIST_SIZE],
        Float:zs[LIST_SIZE],
        A3D_HIT:types[LIST_SIZE],
        ids[LIST_SIZE],
        materials[LIST_SIZE],
        Float:starts[LIST_SIZE],
        searches,
        Float:ground,
        Float:surface
    ;

    new const
        count = A3D_RayCastAll(x, y, SKY, x, y, FLOOR, xs, ys, zs, types, ids, materials, .flags = A3D_COLLIDE_MAP, .interiorid = interiorid)
    ;

    starts[searches++] = SKY;

    for (new j; j < count - 1; ++j) {
        if (zs[j] - zs[j + 1] > GAP) {
            starts[searches++] = (zs[j] + zs[j + 1]) / 2.0;
        }
    }

    for (new i; i != searches; ++i) {
        new const
            Float:difference = Difference(x, y, starts[i], starts[i] - FLOOR, -1, A3D_COLLIDE_MAP, interiorid, ground, surface)
        ;

        if (difference > HOLE) {
            if (holes < SHOWN) {
                printf("[ground] hole down a column at %.2f %.2f from %.2f, interior %i: surface %.3f, ground %.3f", x, y, starts[i], interiorid, surface, ground);
            }

            ++holes;
        } else if (difference > TOLERANCE) {
            ++apart;
        }
    }

    cases += searches;
}

static stock UnderStructures() {
    new
        cases,
        holes,
        apart
    ;

    for (new i; i != COLUMNS; ++i) {
        new const
            Float:x = Unit() * MAP_HALF * 2.0 - MAP_HALF,
            Float:y = Unit() * MAP_HALF * 2.0 - MAP_HALF
        ;

        SearchColumn(x, y, i % 2 == 0 ? -1 : 0, cases, holes, apart);
    }

    printf("[ground] %i searches down %i columns: %i holes, %i more than 1 cm apart", cases, COLUMNS, holes, apart);
    Check(cases >= COLUMNS + COLUMNS / 10, "there are structures over the ground to search under");
    Check(holes == 0, "the ground under a structure is the next surface down");
}

static stock Interiors() {
    new
        Float:hitX,
        Float:hitY,
        Float:hitZ,
        places,
        cases,
        holes,
        apart
    ;

    for (new Float:x = -MAP_HALF; x < MAP_HALF; x += GRID) {
        for (new Float:y = -MAP_HALF; y < MAP_HALF; y += GRID) {
            if (!A3D_RayCast(x, y, SKY, x, y, OUTSIDE, hitX, hitY, hitZ, .flags = A3D_COLLIDE_MAP)) {
                continue;
            }

            ++places;

            for (new interiorid = -1; interiorid <= LAST_INTERIOR; ++interiorid) {
                SearchColumn(x, y, interiorid, cases, holes, apart);
            }
        }
    }

    printf("[ground] %i places of interiors, %i searches: %i holes, %i more than 1 cm apart", places, cases, holes, apart);
    Check(places > 0, "there are interiors above the map");
    Check(holes == 0, "the ground in an interior is the next surface down");
}

static stock Seams() {
    new
        Float:ground,
        cracks
    ;

    for (new line; line != LINES; ++line) {
        new const
            Float:x = Unit() * MAP_HALF * 2.0 - MAP_HALF,
            Float:y = Unit() * MAP_HALF * 2.0 - MAP_HALF,
            axis = line % 3
        ;

        new
            Float:stepX = x,
            Float:stepY = y
        ;

        for (new i; i != STEPS; ++i) {
            gHeights[i] = A3D_FindGround(stepX, stepY, SKY, ground, -1, A3D_COLLIDE_MAP, SKY - FLOOR, -1) ? ground : FLOOR;

            if (axis != 1) {
                stepX = Float:(_:stepX + 1);
            }

            if (axis != 0) {
                stepY = Float:(_:stepY + 1);
            }
        }

        for (new i = 1; i < STEPS - 1; ++i) {
            new const
                Float:before = gHeights[i - 1],
                Float:here = gHeights[i],
                Float:after = gHeights[i + 1]
            ;

            if (floatabs(before - after) > HOLE || floatabs(here - before) <= HOLE || floatabs(here - after) <= HOLE) {
                continue;
            }

            if (cracks < SHOWN) {
                printf("[ground] crack on line %i, step %i from %.4f %.4f: %.3f between %.3f and %.3f", line, i, x, y, here, before, after);
            }

            ++cracks;
        }
    }

    printf("[ground] %i points on %i lines of consecutive floats: %i cracks", LINES * STEPS, LINES, cracks);
    Check(cracks == 0, "the ground has no crack between triangles");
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
    Check(Difference(x, y, 300.0, 350.0, REMOVED_WORLD, A3D_COLLIDE_MAP, -1, ground) <= TOLERANCE, "the ground agrees under a building removed for one world");
    Check(Difference(x, y, 300.0, 350.0, 0, A3D_COLLIDE_MAP, -1, elsewhere) <= TOLERANCE, "the ground agrees beside it in another world");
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

    Check(Difference(x, y, 100.0, 200.0, -1, A3D_COLLIDE_MAP | A3D_COLLIDE_STATIC, -1, ground) <= TOLERANCE && floatabs(ground - 40.5) < TOLERANCE, "the ground is the top of a static box");
    Check(Difference(x, y, 100.0, 200.0, -1, A3D_COLLIDE_MAP, -1, ground) <= TOLERANCE && ground < 40.0, "the ground passes the box when static bodies are left out");
    A3D_DestroyObject(box);
}

forward @Ground_Run();
public @Ground_Run() {
    RandomPoints();
    UnderStructures();
    Interiors();
    Seams();
    RemovedBuilding();
    StaticBox();
    printf("[ground] %i grounds a float aside from the surface, on walls almost upright", gBeside);
    printf("[ground] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");

    return 1;
}

public OnGameModeInit() {
    SetTimer("@Ground_Run", WAIT, false);

    return 1;
}
