#include <open.mp>
#include <omp_npc>
#include <3DAndreas>

/**
 * What is thrown at somebody who stands still stops at them, light or heavy, and does not end up in them.
 */

#define BASE_X (370.0)
#define BASE_Y (2470.0)
#define BASE_Z (16.48)
#define LANE (10.0)
#define AWAY (4.0)
#define SPEED (14.0)
#define PLAYER_RADIUS (0.35)
#define DEEPEST (0.3)
#define TOUCHING (0.03)
#define LOOK_EVERY (5)

enum E_THROW {
    E_THROW_MODEL,
    Float:E_THROW_ASIDE,
    Physic:E_THROW_OBJECT,
    Float:E_THROW_DEEPEST
};

static
    gThrows[][E_THROW] = {
        { 1220, 0.0 },
        { 1220, 0.3 },
        { 1300, 0.0 },
        { 1300, -0.3 },
        { 1225, 0.0 },
        { 1598, 0.1 }
    },
    gChecks,
    gFailures
;

main() {}

static stock Check(bool:condition, const label[]) {
    gChecks += 1;

    if (!condition) {
        gFailures += 1;
        printf("[standing] FAIL %s", label);
    }
}

/**
 * How deep what was thrown is in the player of a lane, on the way from their middle to its own.
 */
static stock Float:DepthOf(lane) {
    new
        Float:x,
        Float:y,
        Float:z
    ;

    A3D_GetPosition(gThrows[lane][E_THROW_OBJECT], x, y, z);

    new const
        Float:middleY = BASE_Y + float(lane) * LANE
    ;

    if (!A3D_RayCast(BASE_X, middleY, z, x, y, z, x, y, z, .flags = A3D_COLLIDE_OBJECTS)) {
        return PLAYER_RADIUS;
    }

    return PLAYER_RADIUS - VectorSize(x - BASE_X, y - middleY, 0.0);
}

forward @Standing_Look();
public @Standing_Look() {
    for (new i; i != sizeof (gThrows); ++i) {
        new const
            Float:depth = DepthOf(i)
        ;

        if (depth > gThrows[i][E_THROW_DEEPEST]) {
            gThrows[i][E_THROW_DEEPEST] = depth;
        }
    }

    return 1;
}

forward @Standing_Throw();
public @Standing_Throw() {
    for (new i; i != sizeof (gThrows); ++i) {
        gThrows[i][E_THROW_OBJECT] = A3D_CreateObject(gThrows[i][E_THROW_MODEL], BASE_X + AWAY, BASE_Y + float(i) * LANE + gThrows[i][E_THROW_ASIDE], BASE_Z);
        A3D_SetVelocity(gThrows[i][E_THROW_OBJECT], -SPEED, 0.0, 1.0);
    }

    SetTimer("@Standing_Look", LOOK_EVERY, true);
    SetTimer("@Standing_End", 3000, false);
}

forward @Standing_End();
public @Standing_End() {
    for (new i; i != sizeof (gThrows); ++i) {
        printf("[standing] model %i was %.2f m in them at most, and %.2f at the end", gThrows[i][E_THROW_MODEL], gThrows[i][E_THROW_DEEPEST], DepthOf(i));
        Check(gThrows[i][E_THROW_DEEPEST] > -TOUCHING, "what is thrown gets there");
        Check(gThrows[i][E_THROW_DEEPEST] < DEEPEST, "what is thrown at somebody stops at them");
        Check(DepthOf(i) < TOUCHING, "what stopped at somebody is not in them");
    }

    printf("[standing] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");
}

forward @Standing_Come();
public @Standing_Come() {
    new
        name[MAX_PLAYER_NAME + 1],
        npcid
    ;

    for (new i; i != sizeof (gThrows); ++i) {
        gThrows[i][E_THROW_DEEPEST] = -AWAY;
        format(name, sizeof (name), "Stander_%i", i);
        npcid = NPC_Create(name);
        NPC_Spawn(npcid);
        NPC_SetInvulnerable(npcid);
        NPC_SetPos(npcid, BASE_X, BASE_Y + float(i) * LANE, BASE_Z);
    }

    SetTimer("@Standing_Throw", 1500, false);
}

public OnGameModeInit() {
    SetTimer("@Standing_Come", 500, false);

    return 1;
}
