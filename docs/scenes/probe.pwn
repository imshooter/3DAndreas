#include <open.mp>
#include <3DAndreas>

/**
 * The calls the scenes of the wiki show, with what they gave, printed for scenes.json. Run as a test
 * with the navigation mesh: copy it into tests and `NAVMESH=1 SERVER=<server> tests/run.sh probe`.
 */

main() {}

public OnGameModeInit() {
    SetTimer("Probe", 3000, false);
    return 1;
}

Hit(const call[], Float:x, Float:y, Float:z, A3D_HIT:type, hitid, material) {
    new name[32];
    A3D_GetMaterialName(material, name);
    printf("[probe] %s: %.2f, %.2f, %.2f, type %i, hitid %i, material %i %s", call, x, y, z, _:type, hitid, material, name);
}

forward Probe();
public Probe() {
    new Float:x, Float:y, Float:z, Float:nx, Float:ny, Float:nz, A3D_HIT:type, hitid, material;

    A3D_RayCast(2495.0, -1675.0, 13.54, 2484.0, -1694.05, 13.54, x, y, z, type, hitid, material);
    Hit("A3D_RayCast", x, y, z, type, hitid, material);

    A3D_RayCastNormal(2495.0, -1675.0, 13.54, 2495.0, -1715.0, 13.54, x, y, z, nx, ny, nz, type, hitid, material);
    Hit("A3D_RayCastNormal", x, y, z, type, hitid, material);
    printf("[probe] A3D_RayCastNormal normal: %.3f, %.3f, %.3f", nx, ny, nz);

    new Float:hx[8], Float:hy[8], Float:hz[8], A3D_HIT:types[8], hitids[8], materials[8];
    new const count = A3D_RayCastAll(2495.0, -1675.0, 13.54, 2450.0, -1675.0, 13.54, hx, hy, hz, types, hitids, materials);
    printf("[probe] A3D_RayCastAll returns %i", count);
    for (new i; i != count; ++i) {
        Hit("A3D_RayCastAll", hx[i], hy[i], hz[i], types[i], hitids[i], materials[i]);
    }

    A3D_SweepSphere(0.5, 2505.0, -1668.0, 13.34, 2505.0, -1700.0, 13.34, x, y, z, type, hitid, material);
    Hit("A3D_SweepSphere", x, y, z, type, hitid, material);

    printf("[probe] A3D_IsLineOfSight to 2479.41, -1684.00, 13.50: %i", A3D_IsLineOfSight(2495.0, -1675.0, 13.54, 2479.41, -1684.0, 13.50));
    printf("[probe] A3D_IsLineOfSight to 2486.00, -1690.58, 13.51: %i", A3D_IsLineOfSight(2495.0, -1675.0, 13.54, 2486.0, -1690.58, 13.51));

    new Float:ground;
    A3D_FindGround(1260.0, -1852.0, 20.0, ground);
    printf("[probe] A3D_FindGround from 20.00: %.3f", ground);
    A3D_FindGround(1260.0, -1852.0, 7.0, ground);
    printf("[probe] A3D_FindGround from 7.00: %.3f", ground);

    new const Route:route = A3D_FindRoute(2495.0, -1660.0, 13.34, 2458.0, -1700.0, 13.34, A3D_ROUTE_WALK);
    printf("[probe] A3D_FindRoute: %.1f m", A3D_GetRouteLength(route));
    for (new i, points = A3D_GetRoutePointCount(route); i != points; ++i) {
        A3D_GetRoutePoint(route, i, x, y, z);
        printf("[probe] A3D_FindRoute point: %.2f, %.2f, %.2f", x, y, z);
    }

    new Float:time;
    A3D_PredictTrajectory(2496.0, -1674.0, 14.2, 0.0, -8.0, 9.0, x, y, z, time, type, hitid, material);
    Hit("A3D_PredictTrajectory", x, y, z, type, hitid, material);
    printf("[probe] A3D_PredictTrajectory time: %.2f", time);

    A3D_RayCastNormal(2495.0, -1675.0, 13.54, 2484.0, -1694.05, 13.54, x, y, z, nx, ny, nz, type, hitid, material);
    printf("[probe] A3D_GetReflection normal: %.4f, %.4f, %.4f", nx, ny, nz);
    A3D_GetReflection(-0.5, -0.8659, 0.0, nx, ny, nz, x, y, z);
    printf("[probe] A3D_GetReflection: %.4f, %.4f, %.4f", x, y, z);

    new Float:depth;
    printf("[probe] A3D_IsPointInsideMap under the road: %i", A3D_IsPointInsideMap(2500.0, -1670.0, 9.351, depth));
    printf("[probe] A3D_IsPointInsideMap depth: %.2f", depth);
    printf("[probe] A3D_IsPointInsideMap above it: %i", A3D_IsPointInsideMap(2500.0, -1664.0, 13.351, depth));

    printf("[probe] A3D_WalkRayCast: %i", A3D_WalkRayCast(2490.0, -1676.0, 12.5, 2483.0, -1700.0, 12.5, x, y, z));
    printf("[probe] A3D_WalkRayCast stop: %.2f, %.2f, %.2f", x, y, z);

    printf("[probe] A3D_GetNearestWalkPoint: %i", A3D_GetNearestWalkPoint(2511.7, -1657.5, 13.2, x, y, z));
    printf("[probe] A3D_GetNearestWalkPoint floor: %.2f, %.2f, %.2f", x, y, z);

    A3D_SweepModel(1271, 2511.7, -1657.5, 20.0, 2511.7, -1657.5, 10.0, 0.0, 0.0, 30.0, x, y, z, type, hitid, material);
    Hit("A3D_SweepModel", x, y, z, type, hitid, material);

    new Float:rx, Float:ry, Float:rz;
    A3D_RestModel(1271, 2438.0, -1703.5, 18.0, 0.0, 0.0, 0.0, x, y, z, rx, ry, rz, nx, ny, nz, type, hitid, material);
    Hit("A3D_RestModel", x, y, z, type, hitid, material);
    printf("[probe] A3D_RestModel rotation: %.2f, %.2f, %.2f", rx, ry, rz);

    A3D_PutDownModel(1271, 2506.0, -1659.0, 13.8, 2511.7, -1657.5, 0.0, 0.0, 15.0, x, y, z, rx, ry, rz, nx, ny, nz, type, hitid, material);
    Hit("A3D_PutDownModel", x, y, z, type, hitid, material);
    printf("[probe] A3D_PutDownModel rotation: %.2f, %.2f, %.2f", rx, ry, rz);

    new A3D_FIT:fit;
    A3D_FitVehicle(560, 2424.0, -1703.5, 15.3, 0.0, z, rx, ry, rz, fit);
    printf("[probe] A3D_FitVehicle: placeZ %.2f, rotation %.2f, %.2f, %.2f, result %i", z, rx, ry, rz, _:fit);

    SendRconCommand("exit");
}
