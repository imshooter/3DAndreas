#include <open.mp>
#include <3DAndreas>

/**
 * Checks that the navigation mesh follows what a script does, with update_walk_mesh on: static bodies
 * on the runway of the airport that are created, moved and destroyed, and a palm in Idlewood that is
 * removed and comes back. Each step waits until the mesh is up to date.
 */

#define FROM_X (1690.0)
#define TO_X (1710.0)
#define WALL_X (1700.0)
#define MIDDLE_Y (-2450.0)
#define WALL_LENGTH (30.0)
#define PALM_X (2101.0)
#define PALM_FROM_Y (-1750.0)
#define PALM_TO_Y (-1775.0)
#define PALM_Z (13.5)
#define PALM_RADIUS (20.0)
#define POLL (100)
#define LONGEST_WAIT (300)

static
    gChecks,
    gFailures,
    gStep,
    gWaited,
    gModel,
    Float:gGround,
    Float:gPalmY,
    Physic:gWall,
    Physic:gBox[4]
;

main() {}

forward NextStep();
forward OnExit();

static Check(bool:ok, const what[]) {
    ++gChecks;
    if (!ok) ++gFailures;
    printf("[walkupdates] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

static bool:IsWayClear() {
    return !A3D_WalkRayCast(FROM_X, MIDDLE_Y, gGround, TO_X, MIDDLE_Y, gGround);
}

/**
 * How long the walk across the runway is, or 0.0 without one, and how far from the end it stops.
 */
static Float:GetWalk(&Float:left, bool:partial = true) {
    new const Route:routeid = A3D_FindWalkRoute(FROM_X, MIDDLE_Y, gGround, TO_X, MIDDLE_Y, gGround, partial);
    if (routeid == INVALID_ROUTE_ID) return 0.0;

    new
        Float:x,
        Float:y,
        Float:z,
        Float:length = A3D_GetRouteLength(routeid)
    ;

    A3D_GetRoutePoint(routeid, A3D_GetRoutePointCount(routeid) - 1, x, y, z);
    left = VectorSize(TO_X - x, MIDDLE_Y - y, 0.0);
    A3D_DestroyRoute(routeid);

    return length;
}

/**
 * How high above the runway the walk across it leads at most.
 */
static Float:GetWalkTop() {
    new const Route:routeid = A3D_FindWalkRoute(FROM_X, MIDDLE_Y, gGround, TO_X, MIDDLE_Y, gGround);

    new
        Float:x,
        Float:y,
        Float:z,
        Float:top = -1.0
    ;

    for (new index, count = A3D_GetRoutePointCount(routeid); index != count; ++index) {
        A3D_GetRoutePoint(routeid, index, x, y, z);
        if (z - gGround > top) top = z - gGround;
    }

    A3D_DestroyRoute(routeid);

    return top;
}

/**
 * Where on the Y axis a walk to the south ends, at the palm or past it.
 */
static Float:GetPalm() {
    new
        Float:x,
        Float:y,
        Float:z
    ;

    return A3D_WalkRayCast(PALM_X, PALM_FROM_Y, PALM_Z, PALM_X, PALM_TO_Y, PALM_Z, x, y, z) ? y : PALM_TO_Y;
}

static Physic:CreateWall(Float:x, Float:y, Float:sizeX, Float:sizeY, worldid = -1) {
    return A3D_CreateStaticBox(sizeX, sizeY, 4.0, x, y, gGround + 2.0, .worldid = worldid);
}

/**
 * A ceiling over where the wall stands, this high above the runway.
 */
static Physic:CreateCeiling(Float:height) {
    return A3D_CreateStaticBox(4.0, WALL_LENGTH, 1.0, WALL_X, MIDDLE_Y, gGround + height + 0.5);
}

/**
 * A ramp up from where the wall stands.
 */
static Physic:CreateRamp(Float:angle) {
    return A3D_CreateStaticBox(5.0, WALL_LENGTH, 5.0, WALL_X + 2.45 * floatcos(angle, degrees) + 2.5 * floatsin(angle, degrees), MIDDLE_Y, gGround + 2.45 * floatsin(angle, degrees) - 2.5 * floatcos(angle, degrees), .ry = -angle);
}

static bool:IsRampClear() {
    return !A3D_WalkRayCast(FROM_X, MIDDLE_Y, gGround, WALL_X + 1.5, MIDDLE_Y, gGround);
}

static RunStep() {
    new
        Float:x,
        Float:y,
        Float:z,
        Float:left
    ;

    switch (gStep) {
        case 0: {
            Check(IsWayClear(), "nothing stands on the runway");
            Check(floatabs(GetWalk(left) - 20.0) < 0.5 && left < 0.1, "the walk across it is straight");
            gWall = CreateWall(WALL_X, MIDDLE_Y, 0.5, WALL_LENGTH);
            Check(A3D_GetWalkMeshUpdates() > 0, "a wall gives the mesh something to do");
        }
        case 1: {
            Check(!IsWayClear(), "the wall stops a straight walk");
            Check(GetWalk(left) > WALL_LENGTH && left < 0.1, "a walk goes round it");
            A3D_SetWorld(gWall, 1);
        }
        case 2: {
            Check(IsWayClear(), "a wall in another world does not");
            A3D_SetWorld(gWall, 0);
        }
        case 3: {
            Check(!IsWayClear(), "it does in world 0");
            A3D_MoveObject(gWall, WALL_X, MIDDLE_Y + 100.0, gGround + 2.0, 200.0);
        }
        case 4: {
            Check(IsWayClear(), "it does not once it has moved away");
            A3D_MoveObject(gWall, WALL_X, MIDDLE_Y, gGround + 2.0, 200.0);
        }
        case 5: {
            Check(!IsWayClear(), "it does again when it is back");
            A3D_DestroyObject(gWall);
            gBox[0] = CreateWall(TO_X - 3.0, MIDDLE_Y, 0.5, 6.5);
            gBox[1] = CreateWall(TO_X + 3.0, MIDDLE_Y, 0.5, 6.5);
            gBox[2] = CreateWall(TO_X, MIDDLE_Y - 3.0, 6.5, 0.5);
            gBox[3] = CreateWall(TO_X, MIDDLE_Y + 3.0, 6.5, 0.5);
        }
        case 6: {
            Check(GetWalk(left, false) == 0.0, "no walk leads into a closed box");
            Check(GetWalk(left) > 10.0 && left > 3.0 && left < 5.0, "a partial one ends at its wall");
            for (new index; index != sizeof (gBox); ++index) A3D_DestroyObject(gBox[index]);
            gWall = A3D_CreateStaticBox(6.0, 6.0, 0.5, WALL_X, MIDDLE_Y, gGround + 0.25);
        }
        case 7: {
            Check(IsWayClear(), "a step of half a metre stops nobody");
            Check(floatabs(GetWalkTop() - 0.5) < 0.05, "a walk goes over the top of it");
            A3D_DestroyObject(gWall);
            gWall = A3D_CreateStaticBox(6.0, WALL_LENGTH, 0.65, WALL_X, MIDDLE_Y, gGround + 0.325);
        }
        case 8: {
            Check(!IsWayClear(), "one of 0.65 m stops a walk");
            A3D_DestroyObject(gWall);
            gWall = CreateRamp(60.0);
        }
        case 9: {
            Check(IsRampClear(), "a ramp of 60 degrees stops nobody");
            A3D_DestroyObject(gWall);
            gWall = CreateRamp(65.0);
        }
        case 10: {
            Check(!IsRampClear(), "one of 65 degrees stops a walk");
            A3D_DestroyObject(gWall);
            gWall = A3D_CreateStaticCylinder(4.0, 3.0, WALL_X, MIDDLE_Y, gGround + 1.5);
        }
        case 11: {
            Check(!IsWayClear(), "a cylinder stops a walk");
            Check(A3D_GetNearestWalkPoint(WALL_X, MIDDLE_Y, gGround + 3.0, x, y, z) && floatabs(z - gGround - 3.0) < 0.2, "people walk on the top of it");
            A3D_DestroyObject(gWall);
            gWall = A3D_CreateStaticBox(10.0, 10.0, 10.0, WALL_X, MIDDLE_Y, -3000.0);
        }
        case 12: {
            Check(IsWayClear(), "a box 3 km under the runway leaves it where it is");
            A3D_DestroyObject(gWall);
            gWall = CreateCeiling(2.0);
        }
        case 13: {
            Check(IsWayClear(), "a ceiling of 2 m stops nobody");
            A3D_DestroyObject(gWall);
            gWall = CreateCeiling(1.7);
        }
        case 14: {
            Check(!IsWayClear(), "one of 1.7 m stops a walk");
            A3D_DestroyObject(gWall);
        }
        case 15: {
            Check(floatabs(GetWalkTop()) < 0.05, "the runway is as it was");
            gPalmY = GetPalm();
            Check(gPalmY > PALM_TO_Y, "a palm in Idlewood stops a walk");
            Check(A3D_RayCast(PALM_X, gPalmY + 1.0, PALM_Z, PALM_X, gPalmY - 2.0, PALM_Z, x, y, z, .hitid = gModel, .flags = A3D_COLLIDE_MAP), "a ray finds its model");
            Check(A3D_RemoveBuilding(gModel, PALM_X, gPalmY, PALM_Z, PALM_RADIUS, .walkable = false) > 0, "it is removed, but players still see it");
        }
        case 16: {
            Check(floatabs(GetPalm() - gPalmY) < 0.5, "it still stops a walk");
            A3D_RemoveBuilding(gModel, PALM_X, gPalmY, PALM_Z, PALM_RADIUS);
        }
        case 17: {
            Check(GetPalm() < gPalmY - 2.0, "a walk goes on where it stood when it is walkable");
            A3D_RestoreBuilding(gModel, PALM_X, gPalmY, PALM_Z, PALM_RADIUS);
        }
        case 18: {
            Check(floatabs(GetPalm() - gPalmY) < 0.5, "the palm that is back stops a walk again");
            printf("[walkupdates] DONE checks %i failures %i", gChecks, gFailures);
            SetTimer("OnExit", 300, false);
            return;
        }
    }

    ++gStep;
    gWaited = 0;
    SetTimer("NextStep", 1500, false);
}

public OnGameModeInit() {
    if (!GetConsoleVarAsBool("3dandreas.update_walk_mesh")) {
        print("[walkupdates] SKIP update_walk_mesh is off");
        SetTimer("OnExit", 300, false);
        return 1;
    }

    Check(A3D_IsWalkMeshLoaded(), "the mesh is loaded");
    Check(A3D_FindGround(WALL_X, MIDDLE_Y, 50.0, gGround), "the runway is there");
    SetTimer("NextStep", 1000, false);

    return 1;
}

public NextStep() {
    if (A3D_GetWalkMeshUpdates() != 0 && ++gWaited != LONGEST_WAIT) {
        SetTimer("NextStep", POLL, false);
        return;
    }

    if (gWaited == LONGEST_WAIT) Check(false, "the mesh is up to date in time");
    RunStep();
}

public OnExit() {
    SendRconCommand("exit");
}
