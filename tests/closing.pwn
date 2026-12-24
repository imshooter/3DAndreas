#include <open.mp>
#include <3DAndreas>

/**
 * What a script does as the server closes, with 3DAndreas freed before or after the scripts: the
 * ground it removed a building from, the ball it made and the natives that search the map still
 * answer in OnGameModeExit, and the server ends with no crash, which run.sh tells by its exit code.
 */

#define GROUND_X (1700.0)
#define GROUND_Y (-2500.0)
#define TARMAC 5002

static
    Physic:gBall,
    gChecks,
    gFailures
;

static stock Check(bool:ok, const what[]) {
    gChecks += 1;

    if (!ok) {
        gFailures += 1;
    }

    printf("[closing] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

static stock bool:IsTarmacThere() {
    new
        Float:x,
        Float:y,
        Float:z
    ;

    return A3D_RayCast(GROUND_X + 10.0, GROUND_Y, 60.0, GROUND_X + 10.0, GROUND_Y, -50.0, x, y, z, .flags = A3D_COLLIDE_MAP);
}

main() {}

public OnGameModeInit() {
    gBall = A3D_CreateSphere(2114, 0.12, GROUND_X, GROUND_Y, 20.0);
    Check(IsTarmacThere(), "the tarmac is there");
    A3D_RemoveBuilding(TARMAC, GROUND_X, GROUND_Y, 13.0, 200.0);
    Check(!IsTarmacThere(), "the tarmac is removed");
    SetTimer("Close", 1000, false);

    return 1;
}

forward Close();
public Close() {
    SendRconCommand("exit");
}

public OnGameModeExit() {
    new
        Float:x,
        Float:y,
        Float:z
    ;

    Check(A3D_GetPosition(gBall, x, y, z) && z < 20.0, "the ball fell and is still there");
    Check(!IsTarmacThere(), "the tarmac is still removed");
    Check(A3D_DestroyObject(gBall), "the ball is destroyed");
    Check(A3D_CreateSphere(2114, 0.12, GROUND_X, GROUND_Y, 20.0) != INVALID_PHYSIC_ID, "another ball is made");
    A3D_RestoreBuilding(TARMAC, GROUND_X, GROUND_Y, 13.0, 200.0);
    Check(IsTarmacThere(), "the tarmac comes back");
    A3D_RemoveBuilding(TARMAC, GROUND_X, GROUND_Y, 13.0, 200.0);
    printf("[closing] DONE checks %i failures %i", gChecks, gFailures);

    return 1;
}
