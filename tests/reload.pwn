#include <a_samp>
#include <3DAndreas>

/**
 * Restarts on the plugin of SA-MP: a filterscript that made a ball unloads, and the gamemode, which
 * made a ball too, restarts. The object of the filterscript's ball goes with it, and an object the
 * gamemode makes after the restart, likely with the id the old ball had, stays.
 */

#define SPOT_X (1700.0)
#define SPOT_Y (-2550.0)

new gChecks, gFailures, gObject, Physic:gBall;

Check(bool:ok, const what[]) {
    ++gChecks;
    if (!ok) {
        ++gFailures;
    }
    printf("[reload] %s %s", ok ? ("ok  ") : ("FAIL"), what);
    SetSVarInt("reload_checks", GetSVarInt("reload_checks") + 1);
    if (!ok) {
        SetSVarInt("reload_failures", GetSVarInt("reload_failures") + 1);
    }
}

main() {}

public OnGameModeInit() {
    if (GetSVarInt("reload_runs") == 0) {
        SetSVarInt("reload_runs", 1);
        gBall = A3D_CreateSphere(2114, 0.12, SPOT_X, SPOT_Y, 20.0, 0.6);
        SendRconCommand("loadfs a3dfs");
        SetTimer("FilterLoaded", 2000, false);
        return 1;
    }
    gObject = CreateObject(2114, SPOT_X + 3.0, SPOT_Y, 13.0, 0.0, 0.0, 0.0);
    printf("[reload] after the restart the gamemode made object %d", gObject);
    gBall = A3D_CreateSphere(2114, 0.12, SPOT_X, SPOT_Y, 20.0, 0.6);
    SetTimer("Restarted", 2000, false);
    return 1;
}

forward FilterLoaded();
public FilterLoaded() {
    new const objectid = GetSVarInt("a3dfs_object");
    printf("[reload] the filterscript ball shows as object %d, the gamemode ball as %d", objectid, A3D_GetObjectID(gBall));
    Check(IsValidObject(objectid) && GetObjectModel(objectid) == 2114, "the filterscript ball shows as an object");
    SendRconCommand("unloadfs a3dfs");
    SetTimer("FilterGone", 1000, false);
    return 1;
}

forward FilterGone();
public FilterGone() {
    new const objectid = GetSVarInt("a3dfs_object");
    Check(!IsValidObject(objectid), "the object of the ball of an unloaded filterscript is destroyed");
    Check(IsValidObject(A3D_GetObjectID(gBall)) != 0, "the gamemode ball keeps its object");
    SendRconCommand("gmx");
    return 1;
}

forward Restarted();
public Restarted() {
    Check(IsValidObject(gObject) && GetObjectModel(gObject) == 2114, "an object the gamemode made after the restart stays");
    new const objectid = A3D_GetObjectID(gBall);
    printf("[reload] the new ball shows as object %d", objectid);
    Check(IsValidObject(objectid) && objectid != gObject, "the new ball shows as an object of its own");
    printf("[reload] %d checks, %d failed", GetSVarInt("reload_checks"), GetSVarInt("reload_failures"));
    printf("[reload] DONE");
    SendRconCommand("exit");
    return 1;
}
