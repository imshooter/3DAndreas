#include <open.mp>
#include <3DAndreas>

/**
 * Checks the navigation mesh of 3DAndreas: the nearest walk point, random walk points, straight walks
 * across a house, along a street and over a slope whose polygons once held them for ever, walks found
 * on the mesh alone and walks that join the mesh to the paths, and the cost of each native over many
 * calls.
 */

#define RUNS 1000
#define SLOPE_X (-2476.0)
#define SLOPE_Y (160.0)
#define SLOPE_Z (64.956253)
#define SLOPE_REACH (20)
#define SLOPE_WALKS (20000)

static
    gChecks,
    gFailures
;

main() {}

forward OnLoaded();
forward OnExit();

static Check(bool:ok, const what[]) {
    ++gChecks;
    if (!ok) ++gFailures;
    printf("[walks] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

static CheckWalk(const label[], Route:routeid) {
    Check(routeid != INVALID_ROUTE_ID, label);
    if (routeid == INVALID_ROUTE_ID) return;

    new
        Float:x,
        Float:y,
        Float:z,
        Float:endX,
        Float:endY,
        Float:endZ
    ;

    A3D_GetRoutePoint(routeid, 0, x, y, z);
    A3D_GetRoutePoint(routeid, A3D_GetRoutePointCount(routeid) - 1, endX, endY, endZ);
    printf("[walks]   %.0f m, %.0f s, %i points from %.1f %.1f %.1f to %.1f %.1f %.1f", A3D_GetRouteLength(routeid), A3D_GetRouteTime(routeid), A3D_GetRoutePointCount(routeid), x, y, z, endX, endY, endZ);
}

static Float:Beside(Float:value) {
    return value + float(random(SLOPE_REACH * 2000) - SLOPE_REACH * 1000) / 1000.0;
}

static CheckSlope() {
    new
        Float:hitX,
        Float:hitY,
        Float:hitZ,
        astray
    ;

    A3D_WalkRayCast(-2482.599854, 159.999756, 64.956253, -2521.024902, 167.614227, 64.956253);

    for (new walk; walk != SLOPE_WALKS; ++walk) {
        new const
            Float:x = Beside(SLOPE_X),
            Float:y = Beside(SLOPE_Y),
            Float:toX = Beside(SLOPE_X),
            Float:toY = Beside(SLOPE_Y)
        ;

        if (!A3D_WalkRayCast(x, y, SLOPE_Z, toX, toY, SLOPE_Z, hitX, hitY, hitZ)) continue;
        if (VectorSize(hitX - SLOPE_X, hitY - SLOPE_Y, 0.0) > float(SLOPE_REACH) * 2.0) astray += 1;
    }

    Check(astray == 0, "straight walks over a slope end, none far from it");
}

public OnGameModeInit() {
    SetTimer("OnLoaded", 5000, false);

    return 1;
}

public OnLoaded() {
    Check(A3D_IsWalkMeshLoaded(), "the mesh is loaded");

    new
        Float:x,
        Float:y,
        Float:z
    ;

    Check(A3D_GetNearestWalkPoint(2495.0, -1687.0, 13.5, x, y, z), "a walk point is near Grove Street");
    printf("[walks]   at %.2f %.2f %.2f", x, y, z);
    Check(!A3D_GetNearestWalkPoint(2495.0, -1687.0, 300.0, x, y, z), "none is near high in the sky");

    for (new index; index != 5; ++index) {
        Check(A3D_GetRandomWalkPoint(2495.0, -1687.0, 13.5, 60.0, x, y, z), "a random walk point is found");
        printf("[walks]   at %.1f %.1f %.1f, %.1f m away", x, y, z, VectorSize(x - 2495.0, y + 1687.0, 0.0));
    }

    Check(A3D_WalkRayCast(2440.0, -1680.0, 13.5, 2440.0, -1620.0, 13.5, x, y, z), "the houses north of Grove Street stop a straight walk");
    printf("[walks]   at %.1f %.1f %.1f", x, y, z);
    Check(!A3D_WalkRayCast(2380.0, -1660.0, 13.4, 2460.0, -1660.0, 13.4), "nothing stops one along the street");
    CheckSlope();

    new Route:routeid = A3D_FindRoute(2470.0, -1700.0, 13.5, 2380.0, -1660.0, 13.4, A3D_ROUTE_WALK);

    CheckWalk("a short walk in Grove Street", routeid);
    A3D_DestroyRoute(routeid);

    routeid = A3D_FindRoute(1132.0, -1418.0, 13.5, 2495.0, -1687.0, 13.5, A3D_ROUTE_WALK);
    CheckWalk("a long walk from the Market to Grove Street", routeid);
    A3D_DestroyRoute(routeid);

    routeid = A3D_FindRoute(1185.0, -1335.0, 13.6, 2034.0, -1405.0, 17.2, A3D_ROUTE_WALK);
    CheckWalk("a walk from All Saints to County General", routeid);
    A3D_DestroyRoute(routeid);

    new
        tick = GetTickCount()
    ;

    for (new run; run != RUNS; ++run) {
        A3D_GetNearestWalkPoint(2400.0 + float(run % 100), -1700.0, 13.5, x, y, z);
    }

    printf("[walks] bench: nearest walk point %.1f us", float((GetTickCount() - tick) * 1000) / float(RUNS));
    tick = GetTickCount();

    for (new run; run != RUNS; ++run) {
        A3D_GetRandomWalkPoint(2495.0, -1687.0, 13.5, 60.0, x, y, z);
    }

    printf("[walks] bench: random walk point %.1f us", float((GetTickCount() - tick) * 1000) / float(RUNS));
    tick = GetTickCount();

    for (new run; run != RUNS; ++run) {
        A3D_WalkRayCast(2380.0, -1660.0, 13.4, 2460.0, -1660.0, 13.4);
    }

    printf("[walks] bench: walk ray cast of 80 m %.1f us", float((GetTickCount() - tick) * 1000) / float(RUNS));
    tick = GetTickCount();

    for (new run; run != RUNS / 10; ++run) {
        routeid = A3D_FindRoute(2470.0, -1700.0, 13.5, 2380.0, -1660.0, 13.4, A3D_ROUTE_WALK);
        A3D_DestroyRoute(routeid);
    }

    printf("[walks] bench: short walk on the mesh %.1f us", float((GetTickCount() - tick) * 1000) / float(RUNS / 10));
    tick = GetTickCount();

    for (new run; run != RUNS / 10; ++run) {
        routeid = A3D_FindRoute(1132.0, -1418.0, 13.5, 2495.0, -1687.0, 13.5, A3D_ROUTE_WALK);
        A3D_DestroyRoute(routeid);
    }

    printf("[walks] bench: long walk on the paths and the mesh %.1f us", float((GetTickCount() - tick) * 1000) / float(RUNS / 10));
    printf("[walks] DONE checks %i failures %i", gChecks, gFailures);
    SetTimer("OnExit", 300, false);
}

public OnExit() {
    SendRconCommand("exit");
}
