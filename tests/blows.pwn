#include <open.mp>
#include <omp_npc>
#include <3DAndreas>

/**
 * How deep a fast box gets into the player it hits. Each comes from a little farther than the one before, so one of
 * them hits at every moment of a step of the simulation.
 */

#define GROUND_X (1700.0)
#define GROUND_Y (-2450.0)
#define PLAYERS (4)
#define ROUNDS (4)
#define SIZE (0.7)
#define SPEED (9.0)
#define FARTHER (0.0094)
#define DEEPEST (0.05)

static
    gHit[PLAYERS],
    Physic:gBox[PLAYERS],
    Float:gGround,
    Float:gDeepest,
    gStopped,
    gRound,
    gSpawned,
    gFailures
;

main() {}

static Check(bool:ok, const what[]) {
    if (!ok) ++gFailures;
    printf("[blows] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

public OnGameModeInit() {
    A3D_FindGround(GROUND_X, GROUND_Y, 30.0, gGround);
    for (new i, name[MAX_PLAYER_NAME]; i != PLAYERS; ++i) {
        format(name, sizeof (name), "Hit%i", i);
        gHit[i] = NPC_Create(name);
        NPC_Spawn(gHit[i]);
    }
    return 1;
}

public OnNPCSpawn(npcid) {
    for (new i; i != PLAYERS; ++i) {
        if (gHit[i] == npcid) {
            NPC_SetPos(npcid, GROUND_X, GROUND_Y + 4.0 * i, gGround + 1.0);
        }
    }
    if (++gSpawned == PLAYERS) {
        SetTimer("@Blows_Throw", 1500, false);
        SetTimer("@Blows_Look", 1, true);
    }
    return 1;
}

forward @Blows_Throw();
public @Blows_Throw() {
    for (new i; i != PLAYERS; ++i) {
        gBox[i] = A3D_CreateBox(-1, SIZE, SIZE, SIZE, GROUND_X + 3.0 + FARTHER * (gRound * PLAYERS + i), GROUND_Y + 4.0 * i, gGround + 1.2, 0.0, 0.0, 0.0, 5.0, 0);
        A3D_SetVelocity(gBox[i], -SPEED, 0.0, 0.0);
    }
    SetTimer("@Blows_Count", 800, false);
}

forward @Blows_Look();
public @Blows_Look() {
    for (new i, Float:x, Float:y, Float:z, Float:deep; i != PLAYERS; ++i) {
        if (!A3D_GetPosition(gBox[i], x, y, z)) {
            continue;
        }
        deep = SIZE - floatabs(x - GROUND_X);
        if (deep > gDeepest) gDeepest = deep;
    }
}

forward @Blows_Count();
public @Blows_Count() {
    for (new i, Float:x, Float:y, Float:z; i != PLAYERS; ++i) {
        A3D_GetPosition(gBox[i], x, y, z);
        gStopped += x > GROUND_X;
        A3D_DestroyObject(gBox[i]);
    }
    if (++gRound != ROUNDS) {
        @Blows_Throw();
        return;
    }
    new line[128];
    format(line, sizeof (line), "%i of %i boxes were stopped by who they hit", gStopped, ROUNDS * PLAYERS);
    Check(gStopped == ROUNDS * PLAYERS, line);
    format(line, sizeof (line), "at %.0f m/s they got %.3f m into them at most", SPEED, gDeepest);
    Check(gDeepest <= DEEPEST, line);
    printf("[blows] DONE checks 2 failures %i", gFailures);
    SendRconCommand("exit");
}
