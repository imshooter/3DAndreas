#include <open.mp>

#if defined VERSUS_COLANDREAS
    #include <colandreas>
    #define VERSUS_TAG "[versus colandreas]"
#elseif defined VERSUS_MAPANDREAS
    #define VERSUS_TAG "[versus mapandreas]"
#elseif defined VERSUS_BARE
    #define VERSUS_TAG "[versus bare]"
#else
    #include <3DAndreas>
    #define VERSUS_TAG "[versus 3dandreas]"
#endif

/**
 * The same map queries on 3DAndreas, ColAndreas 1.5 (VERSUS_COLANDREAS) and MapAndreas 1.2.1
 * (VERSUS_MAPANDREAS), or on none of them (VERSUS_BARE), run by `tests/versus.sh`.
 *
 * The 3DAndreas run picks `POINTS` points on dry ground across the whole map and writes them with
 * their height to `versus-3dandreas.bin`, and the heights again to `versus-3dandreas-later.bin` once
 * its ground columns are filled; the other runs read the points and write the height they find at
 * each to a file of their own, so the heights can be compared. The shots leave from the first
 * `ORIGINS` points, 1.5 metres above the ground, 100 metres in any direction.
 */

#if defined VERSUS_MAPANDREAS
    #define MAP_ANDREAS_MODE_FULL       (3)

    native MapAndreas_Init(mode, const name[] = "", len = sizeof (name));
    native MapAndreas_FindZ_For2DCoord(Float:x, Float:y, &Float:z);
#endif

#define POINTS                          (20000)
#define ORIGINS                         (2000)
#define SHOTS                           (100000)
#define GROUNDS                         (1000000)
#define LISTS                           (20000)
#define CONTACTS                        (20000)
#define LIST_SIZE                       (32)
#define CRATE_MODEL                     (1220)
#define SHOT_LENGTH                     (100.0)
#define EYE_HEIGHT                      (1.5)
#define MAP_HALF                        (2900.0)
#define DRY_HEIGHT                      (1.0)
#define SKY_HEIGHT                      (700.0)
#define GROUND_DEPTH                    (1700.0)

static
    Float:gPoint[POINTS][3],
    gSeed = 0x2545F491
;

main() {}

static stock Next() {
    gSeed ^= gSeed << 13;
    gSeed ^= gSeed >>> 17;
    gSeed ^= gSeed << 5;

    return gSeed;
}

static stock Float:Spread(Float:half) {
    return float((Next() >>> 8) % 65536) / 65536.0 * half * 2.0 - half;
}

/**
 * The height of the highest surface of the map at a point, cast from the sky.
 */
static stock bool:FindGround(Float:x, Float:y, &Float:z) {
    #if defined VERSUS_COLANDREAS
        return CA_FindZ_For2DCoord(x, y, z) != 0;
    #elseif defined VERSUS_MAPANDREAS
        return MapAndreas_FindZ_For2DCoord(x, y, z) != 0;
    #elseif defined VERSUS_BARE
        #pragma unused x, y

        z = 0.0;

        return false;
    #else
        return A3D_FindGround(x, y, SKY_HEIGHT, z, .flags = A3D_COLLIDE_MAP, .depth = GROUND_DEPTH);
    #endif
}

static stock Shot(i, &Float:fromX, &Float:fromY, &Float:fromZ, &Float:toX, &Float:toY, &Float:toZ) {
    new const
        origin = i % ORIGINS,
        Float:angle = float((i * 37) % 360)
    ;

    fromX = gPoint[origin][0];
    fromY = gPoint[origin][1];
    fromZ = gPoint[origin][2] + EYE_HEIGHT;
    toX = fromX + SHOT_LENGTH * floatcos(angle, degrees);
    toY = fromY + SHOT_LENGTH * floatsin(angle, degrees);
    toZ = fromZ + float(i % 7 - 3);
}

static stock PickPoints() {
    for (new i; i != POINTS; ) {
        new const
            Float:x = Spread(MAP_HALF),
            Float:y = Spread(MAP_HALF)
        ;

        new
            Float:z
        ;

        if (!FindGround(x, y, z) || z < DRY_HEIGHT) {
            continue;
        }

        gPoint[i][0] = x;
        gPoint[i][1] = y;
        gPoint[i++][2] = z;
    }
}

static stock bool:ReadPoints() {
    new const
        File:handle = fopen("versus-3dandreas.bin", io_read)
    ;

    if (!handle) {
        return false;
    }

    for (new i; i != POINTS; ++i) {
        fblockread(handle, _:gPoint[i], 3);
    }

    fclose(handle);

    return true;
}

static stock WriteHeights(const name[]) {
    new const
        File:handle = fopen(name, io_write)
    ;

    new
        Float:row[3]
    ;

    for (new i; i != POINTS; ++i) {
        row[0] = gPoint[i][0];
        row[1] = gPoint[i][1];

        if (!FindGround(row[0], row[1], row[2])) {
            row[2] = -10000.0;
        }

        fblockwrite(handle, _:row);
    }

    fclose(handle);
}

/**
 * Leaves an empty file the runner waits for, since the output of the server reaches its file late.
 */
static stock Mark(const name[]) {
    fclose(fopen(name, io_write));
}

static stock Float:Micros(start, count, base = 0) {
    return float(GetTickCount() - start - base) * 1000.0 / float(count);
}

static stock ShotBase() {
    new
        Float:fromX,
        Float:fromY,
        Float:fromZ,
        Float:toX,
        Float:toY,
        Float:toZ
    ;

    new const
        start = GetTickCount()
    ;

    for (new i; i != SHOTS; ++i) {
        Shot(i, fromX, fromY, fromZ, toX, toY, toZ);
    }

    return GetTickCount() - start;
}

static stock TimeShots(base) {
    #if defined VERSUS_MAPANDREAS || defined VERSUS_BARE
        #pragma unused base
    #else
        new
            Float:fromX,
            Float:fromY,
            Float:fromZ,
            Float:toX,
            Float:toY,
            Float:toZ,
            Float:x,
            Float:y,
            Float:z,
            hits,
            start = GetTickCount()
        ;

        for (new i; i != SHOTS; ++i) {
            Shot(i, fromX, fromY, fromZ, toX, toY, toZ);

            #if defined VERSUS_COLANDREAS
                hits += _:(CA_RayCastLine(fromX, fromY, fromZ, toX, toY, toZ, x, y, z) != 0);
            #else
                hits += _:A3D_RayCast(fromX, fromY, fromZ, toX, toY, toZ, x, y, z, .flags = A3D_COLLIDE_MAP);
            #endif
        }

        printf(VERSUS_TAG " ray %.3f us, %i hit", Micros(start, SHOTS, base), hits);

        hits = 0;
        start = GetTickCount();

        for (new i; i != SHOTS; ++i) {
            Shot(i, fromX, fromY, fromZ, toX, toY, toZ);

            #if defined VERSUS_COLANDREAS
                hits += _:(CA_RayCastLine(fromX, fromY, fromZ, toX, toY, toZ, x, y, z) == 0);
            #else
                hits += _:A3D_IsLineOfSight(fromX, fromY, fromZ, toX, toY, toZ, .flags = A3D_COLLIDE_MAP);
            #endif
        }

        printf(VERSUS_TAG " sight %.3f us, %i clear", Micros(start, SHOTS, base), hits);
    #endif
}

static stock TimeGrounds() {
    #if !defined VERSUS_BARE
        new
            Float:z,
            found
        ;

        new const
            start = GetTickCount()
        ;

        for (new i; i != GROUNDS; ++i) {
            new const
                origin = i % POINTS
            ;

            found += _:FindGround(gPoint[origin][0], gPoint[origin][1], z);
        }

        printf(VERSUS_TAG " ground %.3f us, %i found", Micros(start, GROUNDS), found);
    #endif
}

static stock TimeLists(base) {
    #if defined VERSUS_MAPANDREAS || defined VERSUS_BARE
        #pragma unused base
    #else
        new
            Float:fromX,
            Float:fromY,
            Float:fromZ,
            Float:toX,
            Float:toY,
            Float:toZ,
            Float:xs[LIST_SIZE],
            Float:ys[LIST_SIZE],
            Float:zs[LIST_SIZE],
            hits
        ;

        #if defined VERSUS_COLANDREAS
            new
                Float:distances[LIST_SIZE],
                models[LIST_SIZE]
            ;
        #else
            new
                A3D_HIT:types[LIST_SIZE],
                ids[LIST_SIZE],
                materials[LIST_SIZE]
            ;
        #endif

        new const
            start = GetTickCount()
        ;

        for (new i; i != LISTS; ++i) {
            Shot(i, fromX, fromY, fromZ, toX, toY, toZ);

            #if defined VERSUS_COLANDREAS
                new const
                    count = CA_RayCastMultiLine(fromX, fromY, fromZ, toX, toY, toZ, xs, ys, zs, distances, models)
                ;

                hits += count > 0 ? count : 0;
            #else
                hits += A3D_RayCastAll(fromX, fromY, fromZ, toX, toY, toZ, xs, ys, zs, types, ids, materials, .flags = A3D_COLLIDE_MAP);
            #endif
        }

        printf(VERSUS_TAG " list %.3f us, %i hits", Micros(start, LISTS, base * LISTS / SHOTS), hits);
    #endif
}

static stock TimeContacts() {
    #if !defined VERSUS_MAPANDREAS && !defined VERSUS_BARE
        new
            touching
        ;

        new const
            start = GetTickCount()
        ;

        for (new i; i != CONTACTS; ++i) {
            new const
                origin = i % ORIGINS
            ;

            #if defined VERSUS_COLANDREAS
                touching += _:(CA_ContactTest(CRATE_MODEL, gPoint[origin][0], gPoint[origin][1], gPoint[origin][2] + 0.4, 0.0, 0.0, 0.0) != 0);
            #else
                touching += _:A3D_IsModelColliding(CRATE_MODEL, gPoint[origin][0], gPoint[origin][1], gPoint[origin][2] + 0.4, .flags = A3D_COLLIDE_MAP);
            #endif
        }

        printf(VERSUS_TAG " contact %.3f us, %i touching", Micros(start, CONTACTS), touching);
    #endif
}

forward @Versus_Settled();
public @Versus_Settled() {
    Mark("versus-settled.txt");
    SetTimer("@Versus_Run", 2000, false);

    return 1;
}

forward @Versus_Run();
public @Versus_Run() {
    #if defined VERSUS_COLANDREAS
        WriteHeights("versus-colandreas.bin");
    #elseif defined VERSUS_MAPANDREAS
        WriteHeights("versus-mapandreas.bin");
    #elseif !defined VERSUS_BARE
        WriteHeights("versus-3dandreas-later.bin");
    #endif

    new const
        base = ShotBase()
    ;

    TimeShots(base);
    TimeGrounds();
    TimeLists(base);
    TimeContacts();
    print(VERSUS_TAG " done");
    SendRconCommand("exit");

    return 1;
}

public OnGameModeInit() {
    #if defined VERSUS_COLANDREAS
        printf(VERSUS_TAG " CA_Init %i", CA_Init());
    #elseif defined VERSUS_MAPANDREAS
        printf(VERSUS_TAG " MapAndreas_Init %i", MapAndreas_Init(MAP_ANDREAS_MODE_FULL, "scriptfiles/SAfull.hmap"));
    #endif

    Mark("versus-ready.txt");
    printf(VERSUS_TAG " ready at tick %i", GetTickCount());

    #if defined VERSUS_COLANDREAS || defined VERSUS_MAPANDREAS
        if (!ReadPoints()) {
            print(VERSUS_TAG " no points: run 3DAndreas first");
            SendRconCommand("exit");

            return 1;
        }
    #elseif !defined VERSUS_BARE
        PickPoints();

        new const
            File:handle = fopen("versus-3dandreas.bin", io_write)
        ;

        for (new i; i != POINTS; ++i) {
            fblockwrite(handle, _:gPoint[i], 3);
        }

        fclose(handle);
    #endif

    SetTimer("@Versus_Settled", 3000, false);

    return 1;
}
