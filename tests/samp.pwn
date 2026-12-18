#include <a_samp>
#include <3DAndreas>

/**
 * The plugin of SA-MP on a server of its own: the map, a vehicle, an actor, a bot of samp-npc, a ball
 * that falls with the object the plugin shows for it, a route, and a vehicle destroyed.
 */

#define SPOT_X (1700.0)
#define SPOT_Y (-2550.0)

new gChecks, gFailures, gVehicle, gActor, Physic:gBall, gBot = INVALID_PLAYER_ID, bool:gStopped, Float:gGround;

Check(bool:ok, const what[]) {
    ++gChecks;
    if (!ok) {
        ++gFailures;
    }
    printf("[samp] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

main() {}

public OnGameModeInit() {
    new Float:x, Float:y, Float:z, A3D_HIT:type, hitid;
    new const bool:hit = A3D_RayCast(SPOT_X, SPOT_Y, 50.0, SPOT_X, SPOT_Y, 0.0, x, y, z, type, hitid);
    gGround = z;
    printf("[samp] ground at %.2f, type %d", z, _:type);
    Check(hit && type == A3D_HIT_MAP && 11.0 < z < 14.0, "a ray down at the airport hits the map");

    AddPlayerClass(0, SPOT_X + 30.0, SPOT_Y, gGround + 1.0, 0.0, 0, 0, 0, 0, 0, 0);
    gVehicle = CreateVehicle(411, SPOT_X + 10.0, SPOT_Y, gGround + 1.0, 90.0, 0, 0, -1);
    gActor = CreateActor(0, SPOT_X + 20.0, SPOT_Y, gGround + 1.0, 0.0);
    gBall = A3D_CreateSphere(2114, 0.12, SPOT_X, SPOT_Y + 5.0, gGround + 8.0, 0.6);
    Check(gBall != INVALID_PHYSIC_ID, "a ball is made");
    ConnectNPC("A3DBot", "a3didle");
    SetTimer("Look", 6000, false);
    return 1;
}

public OnPlayerConnect(playerid) {
    if (IsPlayerNPC(playerid)) {
        gBot = playerid;
    }
    return 1;
}

public OnPlayerRequestClass(playerid, classid) {
    SetSpawnInfo(playerid, 0, 0, SPOT_X + 30.0, SPOT_Y, gGround + 1.0, 0.0, 0, 0, 0, 0, 0, 0);
    SpawnPlayer(playerid);
    return 1;
}

public OnPlayerSpawn(playerid) {
    SetPlayerPos(playerid, SPOT_X + 30.0, SPOT_Y, gGround + 1.0);
    return 1;
}

public A3D_OnStopped(Physic:physicid, Float:x, Float:y, Float:z) {
    if (physicid == gBall) {
        gStopped = true;
        printf("[samp] the ball stopped at %.2f %.2f %.2f", x, y, z);
    }
    return 1;
}

forward Look();
public Look() {
    new Float:x, Float:y, Float:z, A3D_HIT:type, hitid;

    A3D_RayCast(SPOT_X + 10.0, SPOT_Y, 30.0, SPOT_X + 10.0, SPOT_Y, 0.0, x, y, z, type, hitid);
    printf("[samp] down at the car: type %d id %d at %.2f", _:type, hitid, z);
    Check(type == A3D_HIT_VEHICLE && hitid == gVehicle, "a ray down at the car hits the car");

    new Float:qw, Float:qx, Float:qy, Float:qz, Float:angle;
    GetVehicleRotationQuat(gVehicle, qw, qx, qy, qz);
    GetVehicleZAngle(gVehicle, angle);
    printf("[samp] the car turned %.1f: quaternion w %.3f x %.3f y %.3f z %.3f", angle, qw, qx, qy, qz);
    A3D_GetVehicleOffsetPosition(gVehicle, 0.0, 2.0, 0.0, x, y, z);
    printf("[samp] two metres ahead of the car, facing west: %.2f %.2f %.2f", x, y, z);
    Check(floatabs(x - (SPOT_X + 8.0)) < 0.3 && floatabs(y - SPOT_Y) < 0.3, "the front of the car is to its west");

    new actors[4];
    new const actorCount = A3D_GetActorsInSphere(SPOT_X + 20.0, SPOT_Y, gGround + 1.0, 3.0, actors);
    Check(actorCount == 1 && actors[0] == gActor, "the actor stands in a sphere round it");

    new const objectid = A3D_GetObjectID(gBall);
    new Float:objectX, Float:objectY, Float:objectZ;
    GetObjectPos(objectid, objectX, objectY, objectZ);
    printf("[samp] ball object %d at %.2f %.2f %.2f", objectid, objectX, objectY, objectZ);
    Check(IsValidObject(objectid) && GetObjectModel(objectid) == 2114, "the ball shows as an object of its model");
    Check(objectZ < gGround + 1.0, "the object of the ball fell to the ground");
    Check(gStopped, "the ball told the script it stopped");

    new players[4];
    new const playerCount = A3D_GetPlayersInSphere(SPOT_X + 30.0, SPOT_Y, gGround + 1.0, 3.0, players);
    printf("[samp] bot %d, %d players near its spot, state %d", gBot, playerCount, GetPlayerState(gBot));
    Check(gBot != INVALID_PLAYER_ID && playerCount == 1 && players[0] == gBot, "the bot stands in a sphere round it");
    A3D_RayCast(SPOT_X + 30.0, SPOT_Y, 30.0, SPOT_X + 30.0, SPOT_Y, 0.0, x, y, z, type, hitid);
    Check(type == A3D_HIT_PLAYER && hitid == gBot, "a ray down at the bot hits the bot");

    new const Route:routeid = A3D_FindRoute(1500.0, -1700.0, 13.5, 1800.0, -1900.0, 13.5);
    new const Float:length = A3D_GetRouteLength(routeid);
    printf("[samp] route %d, %.0f m", _:routeid, length);
    Check(routeid != INVALID_ROUTE_ID && length > 300.0, "a route is found across Los Santos");

    DestroyVehicle(gVehicle);
    SetTimer("Gone", 1000, false);
    return 1;
}

forward Gone();
public Gone() {
    new Float:x, Float:y, Float:z, A3D_HIT:type, hitid;
    A3D_RayCast(SPOT_X + 10.0, SPOT_Y, 30.0, SPOT_X + 10.0, SPOT_Y, 0.0, x, y, z, type, hitid);
    Check(type == A3D_HIT_MAP, "a destroyed car leaves the world");
    printf("[samp] %d checks, %d failed", gChecks, gFailures);
    printf("[samp] DONE");
    SendRconCommand("exit");
    return 1;
}
