#include <open.mp>
#include <3DAndreas>

/**
 * Static boxes in rows over the sea until the world is full, whatever extra_bodies is up to a hundred
 * thousand: they are made at once with a crate about to wake, the box after the last is refused, those
 * before it still stop a ray, and one that is destroyed makes room for another. A car and an actor made
 * after that get no body, and searches still find them.
 */

#define MOST_BOXES (100001)
#define FEWEST_BOXES (900)
#define ROW (400)
#define SPACING (4.0)
#define FIRST_X (-800.0)
#define FIRST_Y (-4000.0)
#define HEIGHT (500.0)
#define LONGEST_FILL (250)
#define CAR_X (1700.0)
#define CAR_Y (-2450.0)
#define CAR_Z (14.0)
#define ACTOR_X (CAR_X + 20.0)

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

forward Search();
public Search() {
    new
        found[2]
    ;

    Check(A3D_GetVehiclesInSphere(CAR_X, CAR_Y, CAR_Z, 5.0, found) == 1, "a search finds the car");
    Check(A3D_GetActorsInSphere(ACTOR_X, CAR_Y, CAR_Z, 5.0, found) == 1, "a search finds the actor");
    printf("[full] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");
}

public OnGameModeInit() {
    A3D_CreateObject(1220, FIRST_X, FIRST_Y, HEIGHT + 50.0);

    new const start = GetTickCount();

    while (gCount != MOST_BOXES && (gBoxes[gCount] = CreateBox(gCount)) != INVALID_PHYSIC_ID) {
        ++gCount;
    }

    new const took = GetTickCount() - start;

    printf("[full] %i boxes in %i ms", gCount, took);
    Check(took <= LONGEST_FILL, "they are made at once");
    Check(gCount >= FEWEST_BOXES, "there is room for the boxes of a script");
    Check(gCount != MOST_BOXES, "the box after the last is refused");
    Check(CreateBox(gCount) == INVALID_PHYSIC_ID, "so is the one after it");
    Check(IsBoxHit(0) && IsBoxHit(gCount - 1), "the first and the last box stop a ray");
    Check(!IsBoxHit(gCount), "nothing stands where one was refused");
    Check(A3D_DestroyObject(gBoxes[0]) && !IsBoxHit(0), "the first box is destroyed");
    Check((gBoxes[0] = CreateBox(0)) != INVALID_PHYSIC_ID && IsBoxHit(0), "another one takes its place");
    Check(CreateBox(gCount) == INVALID_PHYSIC_ID, "and the world is full again");
    CreateVehicle(411, CAR_X, CAR_Y, CAR_Z, 0.0, 0, 0, -1);
    CreateActor(0, ACTOR_X, CAR_Y, CAR_Z, 0.0);
    SetTimer("Search", 500, false);

    return 1;
}
