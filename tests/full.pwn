#include <open.mp>
#include <3DAndreas>

/**
 * Static boxes in rows over the sea until the world is full, whatever extra_bodies is up to a hundred
 * thousand: the box after the last is refused, those before it still stop a ray, and one that is
 * destroyed makes room for another.
 */

#define MOST_BOXES (100001)
#define FEWEST_BOXES (900)
#define ROW (400)
#define SPACING (4.0)
#define FIRST_X (-800.0)
#define FIRST_Y (-4000.0)
#define HEIGHT (500.0)

static
    Physic:gBoxes[MOST_BOXES],
    gCount,
    gChecks,
    gFailures
;

static Check(bool:ok, const what[]) {
    ++gChecks;
    if (!ok) ++gFailures;
    printf("[full] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

static Physic:CreateBox(index) {
    return A3D_CreateStaticBox(1.0, 1.0, 1.0, FIRST_X + float(index % ROW) * SPACING, FIRST_Y + float(index / ROW) * SPACING, HEIGHT);
}

static bool:IsBoxHit(index) {
    new
        Float:x = FIRST_X + float(index % ROW) * SPACING,
        Float:y = FIRST_Y + float(index / ROW) * SPACING,
        Float:hitX,
        Float:hitY,
        Float:hitZ
    ;

    return A3D_RayCast(x, y, HEIGHT + 2.0, x, y, HEIGHT - 2.0, hitX, hitY, hitZ);
}

main() {}

public OnGameModeInit() {
    while (gCount != MOST_BOXES && (gBoxes[gCount] = CreateBox(gCount)) != INVALID_PHYSIC_ID) {
        ++gCount;
    }

    printf("[full] %i boxes", gCount);
    Check(gCount >= FEWEST_BOXES, "there is room for the boxes of a script");
    Check(gCount != MOST_BOXES, "the box after the last is refused");
    Check(CreateBox(gCount) == INVALID_PHYSIC_ID, "so is the one after it");
    Check(IsBoxHit(0) && IsBoxHit(gCount - 1), "the first and the last box stop a ray");
    Check(!IsBoxHit(gCount), "nothing stands where one was refused");
    Check(A3D_DestroyObject(gBoxes[0]) && !IsBoxHit(0), "the first box is destroyed");
    Check((gBoxes[0] = CreateBox(0)) != INVALID_PHYSIC_ID && IsBoxHit(0), "another one takes its place");
    Check(CreateBox(gCount) == INVALID_PHYSIC_ID, "and the world is full again");
    printf("[full] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");

    return 1;
}
