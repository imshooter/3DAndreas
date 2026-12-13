#include <open.mp>
#include <omp_npc>
#include <3DAndreas>

/**
 * Bodies of players asleep away from physics objects and awake near them: rays meet a bot that walks
 * far from every one wherever it is, and one that walks into a box pushes it and is met by rays most
 * of the way, the box holding it back at times. A ball rests far away, so the world always has a
 * physics object.
 */

#define GROUND_X (1700.0)
#define GROUND_Y (-2450.0)

static
    gWalker,
    gPusher,
    Physic:gBox,
    Physic:gBall,
    Float:gGround,
    gChecks,
    gFailures,
    gSpawned,
    gSamples,
    gMet[2]
;

main() {}

static Check(bool:ok, const what[]) {
    ++gChecks;
    if (!ok) ++gFailures;
    printf("[lively] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

static bool:Meets(npcid) {
    new Float:x, Float:y, Float:z, Float:hx, Float:hy, Float:hz, A3D_HIT:type, hitid;
    NPC_GetPos(npcid, x, y, z);
    return A3D_RayCast(x, y - 3.0, z, x, y + 3.0, z, hx, hy, hz, type, hitid, _, 0, A3D_COLLIDE_PLAYERS) && type == A3D_HIT_PLAYER && hitid == npcid;
}

public OnGameModeInit() {
    A3D_FindGround(GROUND_X, GROUND_Y, 30.0, gGround);
    gBall = A3D_CreateSphere(-1, 0.3, GROUND_X - 300.0, GROUND_Y, gGround + 0.3, 1.0, 0);
    gBox = A3D_CreateBox(-1, 0.8, 0.8, 0.8, GROUND_X + 10.0, GROUND_Y + 20.0, gGround + 0.4, 0.0, 0.0, 0.0, 4.0, 0);
    gWalker = NPC_Create("Walker");
    gPusher = NPC_Create("Pusher");
    NPC_Spawn(gWalker);
    NPC_Spawn(gPusher);
    return 1;
}

public OnNPCSpawn(npcid) {
    NPC_SetPos(npcid, GROUND_X, GROUND_Y + (npcid == gPusher ? 20.0 : 0.0), gGround + 1.0);
    if (++gSpawned == 2) {
        SetTimer("@Lively_Walk", 1500, false);
    }
    return 1;
}

forward @Lively_Walk();
public @Lively_Walk() {
    NPC_Move(gWalker, GROUND_X + 20.0, GROUND_Y, gGround + 1.0, NPC_MOVE_TYPE_JOG);
    NPC_Move(gPusher, GROUND_X + 20.0, GROUND_Y + 20.0, gGround + 1.0, NPC_MOVE_TYPE_JOG);
    SetTimer("@Lively_Sample", 200, true);
    SetTimer("@Lively_Check", 7000, false);
}

forward @Lively_Sample();
public @Lively_Sample() {
    if (!NPC_IsMoving(gWalker)) {
        return;
    }
    ++gSamples;
    gMet[0] += Meets(gWalker);
    gMet[1] += Meets(gPusher);
}

forward @Lively_Check();
public @Lively_Check() {
    new line[128], Float:x, Float:y, Float:z;
    format(line, sizeof (line), "rays meet the walker in %i of %i samples on its way, the pusher in %i", gMet[0], gSamples, gMet[1]);
    Check(gSamples > 5 && gMet[0] == gSamples && gMet[1] * 10 >= gSamples * 6, line);
    Check(Meets(gWalker), "a ray meets the walker where it stopped");
    A3D_GetPosition(gBox, x, y, z);
    format(line, sizeof (line), "the pusher moved the box it walked into to %.2f %.2f", x - GROUND_X, y - GROUND_Y);
    Check(VectorSize(x - (GROUND_X + 10.0), y - (GROUND_Y + 20.0), 0.0) > 0.3, line);
    A3D_GetPosition(gBall, x, y, z);
    Check(floatabs(x - (GROUND_X - 300.0)) < 0.5, "the ball far away rests");
    printf("[lively] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");
}
