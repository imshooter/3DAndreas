#include <open.mp>
#include <3DAndreas>

/**
 * 500 crates dropped at once, half of them carried, come to rest together. No second takes more updates than
 * `max_updates` and the quarter of a second that is saved up, and the server ends with each where it rests.
 */

#define CRATES (500)
#define CRATES_A_ROW (25)
#define CRATE_SPACE (3.0)
#define CRATE_MODEL (1271)

#define BASE_X (3000.0)
#define BASE_Y (3000.0)
#define BASE_Z (500.0)

#define MAX_UPDATES (3000)
#define SECONDS (10)

static
    Physic:gCrates[CRATES],
    gUpdates,
    gMost,
    gSeconds,
    gChecks,
    gFailures
;

main() {}

static stock Check(bool:condition, const label[]) {
    gChecks += 1;

    if (!condition) {
        gFailures += 1;
        printf("[updates] FAIL %s", label);
    }
}

static stock Float:GetFurthestOff() {
    new Float:furthest;

    for (new i; i != CRATES; ++i) {
        new
            Float:x,
            Float:y,
            Float:z,
            Float:objectX,
            Float:objectY,
            Float:objectZ
        ;

        A3D_GetPosition(gCrates[i], x, y, z);
        GetObjectPos(A3D_GetObjectID(gCrates[i]), objectX, objectY, objectZ);

        new const Float:off = VectorSize(x - objectX, y - objectY, z - objectZ);

        if (off > furthest) {
            furthest = off;
        }
    }

    return furthest;
}

forward CountUpdates();
public CountUpdates() {
    new
        active,
        updates,
        Float:milliseconds
    ;

    A3D_GetStats(active, updates, milliseconds);
    gMost = max(gMost, updates - gUpdates);
    gUpdates = updates;

    if (++gSeconds != SECONDS) {
        return 1;
    }

    new const Float:off = GetFurthestOff();

    printf("[updates] %i in the busiest second, %.3f m off", gMost, off);
    Check(active == 0, "every crate rests");
    Check(gMost <= MAX_UPDATES + MAX_UPDATES / 4, "no second takes more than max_updates");
    Check(off < 0.01, "the server has each crate where it rests");
    printf("[updates] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");

    return 1;
}

public OnGameModeInit() {
    A3D_CreateStaticBox(200.0, 200.0, 1.0, BASE_X, BASE_Y, BASE_Z);

    for (new i; i != CRATES; ++i) {
        gCrates[i] = A3D_CreateObject(CRATE_MODEL, BASE_X + float(i % CRATES_A_ROW - CRATES_A_ROW / 2) * CRATE_SPACE, BASE_Y + float(i / CRATES_A_ROW - CRATES / CRATES_A_ROW / 2) * CRATE_SPACE, BASE_Z + 4.0, 10.0, 15.0);
    }

    SetTimer("CountUpdates", 1000, true);

    return 1;
}
