#include <open.mp>
#include <omp_npc>
#include <3DAndreas>

/**
 * What a script turns stops where it touches somebody, however near the hinge they stand, stays there without
 * going into them, and gets to its angle once they left. A barrier comes down on them and a gate comes from the side.
 */

#define BASE_X (500.0)
#define BASE_Y (500.0)
#define BASE_Z (400.0)
#define LANE (15.0)
#define ARMS (2)
#define NEAREST (0.7)
#define APART (0.75)
#define HINGE_HEIGHT (0.75)
#define SPEED (45.0)
#define PLAYER_RADIUS (0.35)
#define PLAYER_TOP (1.8)

enum E_ARM {
    Physic:E_ARM_OBJECT,
    Joint:E_ARM_HINGE,
    Float:E_ARM_STOPPED,
    E_ARM_BOT
};

static
    gBarriers[ARMS][E_ARM],
    gGates[ARMS][E_ARM],
    gChecks,
    gFailures
;

main() {}

static stock Check(bool:condition, const label[]) {
    gChecks += 1;

    if (!condition) {
        gFailures += 1;
        printf("[barriers] FAIL %s", label);
    }
}

static stock Float:Away(lane) {
    return NEAREST + float(lane) * APART;
}

static stock Stand(arm[E_ARM], Float:x, Float:y, lane) {
    new
        name[MAX_PLAYER_NAME + 1]
    ;

    format(name, sizeof (name), "Stander_%i_%i", floatround(y - BASE_Y) / 200, lane);
    arm[E_ARM_BOT] = NPC_Create(name);
    NPC_Spawn(arm[E_ARM_BOT]);
    NPC_SetPos(arm[E_ARM_BOT], x, y, BASE_Z + 1.0);
}

static stock Hang(arm[E_ARM], Float:x, Float:y, Float:axisX, Float:axisY, Float:axisZ) {
    arm[E_ARM_OBJECT] = A3D_CreateObject(968, x, y, BASE_Z + HINGE_HEIGHT, 0.0, 90.0, 0.0);
    arm[E_ARM_HINGE] = A3D_CreateHinge(arm[E_ARM_OBJECT], x, y, BASE_Z + HINGE_HEIGHT, axisX, axisY, axisZ, .lowest = 0.0, .highest = 90.0);
    A3D_LockHinge(arm[E_ARM_HINGE]);
    A3D_TurnHinge(arm[E_ARM_HINGE], 90.0, 180.0);
}

forward @Barriers_Close();
public @Barriers_Close() {
    for (new i; i != ARMS; ++i) {
        Stand(gBarriers[i], BASE_X + Away(i), BASE_Y + float(i) * LANE, i);
        Stand(gGates[i], BASE_X + Away(i), BASE_Y + 200.0 + float(i) * LANE, i);
    }

    SetTimer("@Barriers_Turn", 500, false);
}

forward @Barriers_Turn();
public @Barriers_Turn() {
    for (new i; i != ARMS; ++i) {
        A3D_TurnHinge(gBarriers[i][E_ARM_HINGE], 0.0, SPEED);
        A3D_TurnHinge(gGates[i][E_ARM_HINGE], 0.0, SPEED);
    }

    SetTimer("@Barriers_Stopped", 2600, false);
}

forward @Barriers_Stopped();
public @Barriers_Stopped() {
    for (new i; i != ARMS; ++i) {
        new const
            Float:above = atan2(PLAYER_TOP - HINGE_HEIGHT, Away(i) + PLAYER_RADIUS),
            Float:beside = atan2(PLAYER_RADIUS, Away(i))
        ;

        gBarriers[i][E_ARM_STOPPED] = A3D_GetHingeAngle(gBarriers[i][E_ARM_HINGE]);
        gGates[i][E_ARM_STOPPED] = A3D_GetHingeAngle(gGates[i][E_ARM_HINGE]);
        printf("[barriers] %.2f m from the hinge the barrier stops at %.1f degrees and the gate at %.1f", Away(i), gBarriers[i][E_ARM_STOPPED], gGates[i][E_ARM_STOPPED]);
        Check(above < gBarriers[i][E_ARM_STOPPED] < 85.0, "a barrier stops over who is under it");
        Check(beside < gGates[i][E_ARM_STOPPED] < 85.0, "a gate stops beside who is in its way");
    }

    SetTimer("@Barriers_Leave", 1500, false);
}

forward @Barriers_Leave();
public @Barriers_Leave() {
    for (new i; i != ARMS; ++i) {
        Check(floatabs(A3D_GetHingeAngle(gBarriers[i][E_ARM_HINGE]) - gBarriers[i][E_ARM_STOPPED]) < 0.1, "a barrier that was stopped stays there");
        Check(floatabs(A3D_GetHingeAngle(gGates[i][E_ARM_HINGE]) - gGates[i][E_ARM_STOPPED]) < 0.1, "a gate that was stopped stays there");
        NPC_SetPos(gBarriers[i][E_ARM_BOT], BASE_X, BASE_Y - 50.0, BASE_Z);
        NPC_SetPos(gGates[i][E_ARM_BOT], BASE_X, BASE_Y - 50.0, BASE_Z);
    }

    SetTimer("@Barriers_Closed", 3000, false);
}

forward @Barriers_Closed();
public @Barriers_Closed() {
    for (new i; i != ARMS; ++i) {
        Check(floatabs(A3D_GetHingeAngle(gBarriers[i][E_ARM_HINGE])) < 0.1, "a barrier closes once they left");
        Check(floatabs(A3D_GetHingeAngle(gGates[i][E_ARM_HINGE])) < 0.1, "a gate closes once they left");
    }

    printf("[barriers] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");
}

public OnGameModeInit() {
    for (new i; i != ARMS; ++i) {
        Hang(gBarriers[i], BASE_X, BASE_Y + float(i) * LANE, 0.0, -1.0, 0.0);
        Hang(gGates[i], BASE_X, BASE_Y + 200.0 + float(i) * LANE, 0.0, 0.0, 1.0);
    }

    SetTimer("@Barriers_Close", 1000, false);

    return 1;
}
