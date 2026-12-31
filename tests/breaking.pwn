#include <open.mp>
#include <omp_npc>
#include <3DAndreas>

/**
 * The game hides some models once they break on the screen of a player, and the server hears nothing of it. That
 * counts what bullets take from them and what a blast reaches, and makes each of those anew where it lies. What
 * does not break gets nothing, nor does what no blast reaches.
 */

// within 1000 metres of the middle of the map, as the server refuses the bullets of a bot from farther
#define SKY_X (0.0)
#define SKY_Y (0.0)
#define SKY_Z (400.0)
#define BLAST_X (SKY_X + 30.0)
#define TAKES (3)

enum E_LYING {
    LYING_CRATE,
    LYING_GUN_BOX,
    LYING_IN_BLAST,
    LYING_OUT_OF_BLAST
};

static
    Physic:gLying[E_LYING],
    gBot,
    gBefore,
    gChecks,
    gFailures
;

main() {}

static stock Check(bool:ok, const what[]) {
    gChecks += 1;

    if (!ok) {
        gFailures += 1;
    }

    printf("[breaking] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

static stock Updates() {
    new
        active,
        updates,
        Float:milliseconds
    ;

    A3D_GetStats(active, updates, milliseconds);

    return updates;
}

static stock Shoot(E_LYING:what, times) {
    new
        Float:x,
        Float:y,
        Float:z
    ;

    A3D_GetPosition(gLying[what], x, y, z);

    for (new i; i != times; ++i) {
        NPC_Shoot(gBot, WEAPON_M4, A3D_GetObjectID(gLying[what]), _:BULLET_HIT_TYPE_OBJECT, x, y, z, 0.0, 0.0, 0.0, true, NPC_ENTITY_CHECK_NONE);
    }
}

static stock Sent() {
    new const
        sent = Updates() - gBefore
    ;

    printf("[breaking]      %i updates", sent);

    return sent;
}

static stock Then(const callback[]) {
    gBefore = Updates();
    SetTimer(callback, 600, false);
}

forward @Breaking_Begin();
public @Breaking_Begin() {
    Then("@Breaking_Takes");
    Shoot(LYING_CRATE, TAKES);
}

forward @Breaking_Takes();
public @Breaking_Takes() {
    Check(Sent() == 0, "a crate takes some bullets");
    Then("@Breaking_Breaks");
    Shoot(LYING_CRATE, 1);
}

forward @Breaking_Breaks();
public @Breaking_Breaks() {
    new
        Float:x,
        Float:y,
        Float:z,
        Float:atX,
        Float:atY,
        Float:atZ
    ;

    Check(Sent() == 1, "one more breaks it, so it is made anew");
    A3D_GetPosition(gLying[LYING_CRATE], x, y, z);
    GetObjectPos(A3D_GetObjectID(gLying[LYING_CRATE]), atX, atY, atZ);
    Check(VectorSize(x - atX, y - atY, z - atZ) < 0.005, "where it lies");
    Then("@Breaking_Whole");
    Shoot(LYING_CRATE, TAKES);
}

forward @Breaking_Whole();
public @Breaking_Whole() {
    Check(Sent() == 0, "it takes as many as the first time then");
    Then("@Breaking_Stays");
    Shoot(LYING_GUN_BOX, 5 * TAKES);
}

forward @Breaking_Stays();
public @Breaking_Stays() {
    Check(Sent() == 0, "what does not break gets nothing");
    Then("@Breaking_Blast");
    A3D_CreateExplosion(BLAST_X, SKY_Y, SKY_Z + 3.0, 1.0, 1.0);
}

forward @Breaking_Blast();
public @Breaking_Blast() {
    Check(Sent() == 1, "a blast has what it reaches made anew, and not the rest");
    printf("[breaking] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");
}

public OnNPCSpawn(npcid) {
    NPC_SetPos(npcid, SKY_X, SKY_Y - 8.0, SKY_Z + 1.0);
    NPC_SetWeapon(npcid, WEAPON_M4);
    SetTimer("@Breaking_Begin", 2500, false);

    return 1;
}

public OnGameModeInit() {
    A3D_CreateStaticBox(100.0, 20.0, 1.0, SKY_X + 20.0, SKY_Y, SKY_Z - 0.5);
    gLying[LYING_CRATE]        = A3D_CreateObject(1220, SKY_X - 2.0, SKY_Y, SKY_Z + 0.4);
    gLying[LYING_GUN_BOX]      = A3D_CreateObject(1271, SKY_X + 2.0, SKY_Y, SKY_Z + 0.4);
    gLying[LYING_IN_BLAST]     = A3D_CreateObject(1220, BLAST_X + 4.0, SKY_Y, SKY_Z + 0.4);
    gLying[LYING_OUT_OF_BLAST] = A3D_CreateObject(1220, BLAST_X + 14.0, SKY_Y, SKY_Z + 0.4);
    gBot = NPC_Create("Shooter");
    NPC_Spawn(gBot);

    return 1;
}
