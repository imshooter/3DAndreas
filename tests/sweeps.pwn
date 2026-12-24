#include <open.mp>
#include <3DAndreas>

/**
 * Times what putting an item down costs with the drawn models: the rest and the drawn box of six
 * models from a can to a potted palm, a sweep forward from the hands, one down to the ground and
 * `A3D_PutDownModel`, which makes both, in five places, from the airport tarmac to downtown Los
 * Santos and the inside of a mansion, and 500 items put down at once. Needs a world.db of the third
 * version.
 */

#define ROUNDS                          (20000)
#define STORM                           (500)
#define HAND_HEIGHT                     (1.16)
#define DROP_DISTANCE                   (0.85)
#define DROP_DEPTH                      (3.16)
#define SWEEP_FLAGS                     (A3D_COLLIDE_MAP | A3D_COLLIDE_STATIC)

static const gModels[] = { 2601, 1582, 355, 1271, 19317, 2011 };
static const gModelNames[][] = { "can", "pizza box", "AK-47", "large crate", "guitar", "potted palm" };

static const Float:gPlaces[][3] = {
    { 1700.0, -2500.0, 50.0 },
    { -2350.0, -1693.0, 600.0 },
    { 1480.0, -1660.0, 50.0 },
    { -1650.0, -2100.0, 200.0 },
    { 1265.0, -785.0, 1100.0 }
};
static const gPlaceNames[][] = { "airport tarmac", "slope of Mount Chiliad", "downtown Los Santos", "forest", "inside a mansion" };

main() {}

static stock Float:MicrosecondsSince(start, rounds) {
    return float(GetTickCount() - start) * 1000.0 / float(rounds);
}

static stock TimeModels() {
    new
        Float:rx,
        Float:ry,
        Float:rz,
        Float:minX,
        Float:minY,
        Float:minZ,
        Float:maxX,
        Float:maxY,
        Float:maxZ
    ;

    for (new m; m != sizeof (gModels); ++m) {
        new
            start = GetTickCount()
        ;

        for (new i; i != ROUNDS; ++i) {
            A3D_GetModelRestRotation(gModels[m], 90.0, 0.0, float(i % 360), rx, ry, rz);
        }

        new const
            Float:rest = MicrosecondsSince(start, ROUNDS)
        ;

        start = GetTickCount();

        for (new i; i != ROUNDS; ++i) {
            A3D_GetModelVisualBox(gModels[m], minX, minY, minZ, maxX, maxY, maxZ, 90.0, 0.0, float(i % 360));
        }

        printf("[sweeps] %s: rest %.2f us, drawn box %.2f us", gModelNames[m], rest, MicrosecondsSince(start, ROUNDS));
    }
}

static stock TimePlaces() {
    new
        Float:rx,
        Float:ry,
        Float:rz,
        Float:x,
        Float:y,
        Float:z,
        Float:ground
    ;

    for (new p; p != sizeof (gPlaces); ++p) {
        A3D_FindGround(gPlaces[p][0], gPlaces[p][1], gPlaces[p][2], ground, .flags = A3D_COLLIDE_MAP);

        new const
            Float:placeX = gPlaces[p][0],
            Float:placeY = gPlaces[p][1],
            Float:handZ = ground + HAND_HEIGHT
        ;

        for (new m; m != sizeof (gModels); ++m) {
            A3D_GetModelRestRotation(gModels[m], 0.0, 0.0, 0.0, rx, ry, rz);

            new
                start = GetTickCount()
            ;

            for (new i; i != ROUNDS; ++i) {
                new const
                    Float:angle = float(i % 8) * 45.0
                ;

                A3D_SweepModel(
                    gModels[m], placeX, placeY, handZ,
                    placeX + DROP_DISTANCE * floatsin(-angle, degrees), placeY + DROP_DISTANCE * floatcos(-angle, degrees), handZ,
                    rx, ry, rz,
                    x, y, z,
                    .flags = SWEEP_FLAGS
                );
            }

            new const
                Float:ahead = MicrosecondsSince(start, ROUNDS)
            ;

            start = GetTickCount();

            for (new i; i != ROUNDS; ++i) {
                new const
                    Float:downX = placeX + float(i % 8) * 0.1
                ;

                A3D_SweepModel(
                    gModels[m], downX, placeY, handZ,
                    downX, placeY, handZ - DROP_DEPTH,
                    rx, ry, rz,
                    x, y, z,
                    .flags = SWEEP_FLAGS
                );
            }

            new const
                Float:down = MicrosecondsSince(start, ROUNDS)
            ;

            start = GetTickCount();

            for (new i; i != ROUNDS; ++i) {
                new const
                    Float:angle = float(i % 8) * 45.0
                ;

                A3D_PutDownModel(
                    gModels[m], placeX, placeY, handZ,
                    placeX + DROP_DISTANCE * floatsin(-angle, degrees), placeY + DROP_DISTANCE * floatcos(-angle, degrees),
                    0.0, 0.0, angle,
                    x, y, z,
                    .flags = SWEEP_FLAGS
                );
            }

            printf("[sweeps] %s, %s: forward %.2f us, down %.2f us, put down %.2f us", gPlaceNames[p], gModelNames[m], ahead, down, MicrosecondsSince(start, ROUNDS));
        }
    }
}

static stock TimeStorm() {
    new
        Float:x,
        Float:y,
        Float:z,
        Float:ground
    ;

    A3D_FindGround(gPlaces[0][0], gPlaces[0][1], gPlaces[0][2], ground, .flags = A3D_COLLIDE_MAP);

    new const
        Float:handZ = ground + HAND_HEIGHT,
        start = GetTickCount()
    ;

    for (new i; i != STORM; ++i) {
        new const
            Float:angle = float(i % 360)
        ;

        A3D_PutDownModel(
            gModels[i % sizeof (gModels)], gPlaces[0][0], gPlaces[0][1], handZ,
            gPlaces[0][0] + DROP_DISTANCE * floatsin(-angle, degrees), gPlaces[0][1] + DROP_DISTANCE * floatcos(-angle, degrees),
            90.0, 0.0, angle,
            x, y, z,
            .flags = SWEEP_FLAGS
        );
    }

    printf("[sweeps] %i items put down at once: %i ms", STORM, GetTickCount() - start);
}

forward @Sweeps_Run();
public @Sweeps_Run() {
    TimeModels();
    TimePlaces();
    TimeStorm();
    SendRconCommand("exit");

    return 1;
}

public OnGameModeInit() {
    SetTimer("@Sweeps_Run", 2000, false);

    return 1;
}
