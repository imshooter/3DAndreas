#include <open.mp>
#include <omp_npc>
#include <3DAndreas>

/**
 * How what the game would throw by itself is held. A few crates turn with what carries them. Among many together
 * those that somebody may touch are carried without that, turned as each of them is, and the rest go loose, as
 * the game slows down for hundreds that turn as they are carried. They change over as somebody comes, and one beside
 * them stays carried as it tumbles. That goes for a pile of more than there are carriers too, which who is in it
 * would wake otherwise. One that flies at a crowd stops turning along before it hits any, as the game
 * would wake those, and so does one that comes at somebody, whom it would hurt.
 */

#define BASE_X (500.0)
#define BASE_Y (500.0)
#define BASE_Z (400.0)
#define SIDE (10)
#define CROWD (SIDE * SIDE)
#define SPACE (1.1)
#define FEW (4)
#define TURN (30.0)
#define BESIDE (SIDE / 2 * SIDE + SIDE / 2)
#define PILE (450)
#define GAP (0.9)
#define REACH (1.3)

static
    Physic:gCrowd[CROWD],
    Physic:gFew[FEW],
    Physic:gPile[PILE],
    Physic:gFlying,
    Physic:gComing,
    Physic:gLeaving,
    gVisitor,
    gBuried,
    gChecks,
    gFailures
;

main() {}

static stock Check(bool:condition, const label[]) {
    gChecks += 1;

    if (!condition) {
        gFailures += 1;
        printf("[holds] FAIL %s", label);
    }
}

static stock bool:IsCarried(Physic:physicid) {
    new
        parentid = INVALID_OBJECT_ID
    ;

    GetObjectAttachedData(A3D_GetObjectID(physicid), .parentObject = parentid);

    return parentid != INVALID_OBJECT_ID;
}

/**
 * How far from its turn a crate is shown that is carried without turning along.
 */
static stock Float:TurnedOff(Physic:physicid) {
    new
        Float:unused,
        Float:shown,
        Float:turn
    ;

    GetObjectAttachedOffset(A3D_GetObjectID(physicid), .rotationZ = shown);
    A3D_GetRotation(physicid, unused, unused, turn);
    shown = floatabs(shown - turn);

    return shown > 180.0 ? 360.0 - shown : shown;
}

/**
 * Crates of the crowd that are carried with their turns, that are carried without, and how far the last are off.
 */
static stock Count(&turning, &light, &Float:off) {
    turning = light = 0;
    off = 0.0;

    for (new i; i != CROWD; ++i) {
        if (!IsCarried(gCrowd[i])) {
            continue;
        }

        if (GetObjectSyncRotation(A3D_GetObjectID(gCrowd[i]))) {
            turning += 1;
        } else {
            new const Float:apart = TurnedOff(gCrowd[i]);

            light += 1;
            off = apart > off ? apart : off;
        }
    }
}

/**
 * How many of the pile are carried, how many are at the one in it, and how many of those are not carried.
 */
static stock CountPile(&carried, &close, &missed) {
    new
        Float:x,
        Float:y,
        Float:z
    ;

    carried = close = missed = 0;

    for (new i; i != PILE; ++i) {
        new const
            bool:held = IsCarried(gPile[i])
        ;

        A3D_GetPosition(gPile[i], x, y, z);
        carried += _:held;

        if (VectorSize(x - BASE_X, y - BASE_Y - 200.0, z - BASE_Z - 1.0) < REACH) {
            close += 1;
            missed += _:!held;
        }
    }
}

static stock CheckPile(const when[]) {
    new
        carried,
        close,
        missed
    ;

    CountPile(carried, close, missed);
    printf("[holds] %s %i of a pile of %i are carried, and %i of the %i at who is in it are not", when, carried, PILE, missed, close);
    Check(close > 0 && missed == 0, "who is in a pile of more than there are carriers has those at hand carried");
    Check(carried < PILE / 2, "and the rest of it is loose");
}

forward @Holds_Fall();
public @Holds_Fall() {
    new
        turning,
        light,
        few,
        Float:off
    ;

    Count(turning, light, off);

    for (new i; i != FEW; ++i) {
        few += _:(IsCarried(gFew[i]) && GetObjectSyncRotation(A3D_GetObjectID(gFew[i])));
    }

    printf("[holds] as they fall %i turn as they are carried, %i do not, and %i of the few turn", turning, light, few);
    Check(few == FEW, "a few turn with what carries them");
    Check(turning == 0 && light == 0, "a crowd that falls far from everybody is loose");
    CheckPile("as it falls");
}

forward @Holds_Rest();
public @Holds_Rest() {
    CheckPile("at rest");
    NPC_SetPos(gVisitor, BASE_X, BASE_Y, BASE_Z + 1.0);
    SetTimer("@Holds_Visit", 700, false);
}

forward @Holds_Visit();
public @Holds_Visit() {
    new
        turning,
        light,
        Float:off
    ;

    Count(turning, light, off);
    printf("[holds] by somebody %i turn as they are carried, %i do not, %.2f degrees off at the most", turning, light, off);
    Check(light > 0 && light < CROWD / 2, "those beside somebody are carried, and not the rest");
    Check(turning == 0, "none of a crowd turns with what carries it");
    Check(off < 1.0, "they are shown turned as they are");
    A3D_SetVelocity(gCrowd[BESIDE], 0.0, 0.0, 5.0);
    A3D_SetSpin(gCrowd[BESIDE], 0.0, 0.0, 200.0);
    SetTimer("@Holds_Thrown", 150, false);
}

forward @Holds_Thrown();
public @Holds_Thrown() {
    printf("[holds] one that tumbles beside somebody is shown %.2f degrees off", TurnedOff(gCrowd[BESIDE]));
    Check(IsCarried(gCrowd[BESIDE]) && TurnedOff(gCrowd[BESIDE]) < 10.0, "one that tumbles beside somebody stays carried, turned as it is");
    NPC_SetPos(gVisitor, BASE_X + 200.0, BASE_Y, BASE_Z + 1.0);
    gFlying = A3D_CreateObject(1220, BASE_X - 20.0, BASE_Y, BASE_Z + 2.5, 0.0, 0.0, TURN, 200.0);
    A3D_SetVelocity(gFlying, 12.0, 0.0, 4.0);
    SetTimer("@Holds_Fly", 300, false);
    SetTimer("@Holds_Come", 1050, false);
}

forward @Holds_Fly();
public @Holds_Fly() {
    Check(IsCarried(gFlying) && GetObjectSyncRotation(A3D_GetObjectID(gFlying)), "one that flies by itself turns with what carries it");
}

forward @Holds_Come();
public @Holds_Come() {
    Check(!IsCarried(gFlying) || !GetObjectSyncRotation(A3D_GetObjectID(gFlying)), "one that flies at a crowd does not turn along any more");
    gComing = A3D_CreateObject(1220, BASE_X + 197.0, BASE_Y, BASE_Z + 0.8, 0.0, 0.0, TURN, 10.0);
    A3D_SetVelocity(gComing, 4.0, 0.0, 2.0);
    gLeaving = A3D_CreateObject(1220, BASE_X + 201.5, BASE_Y, BASE_Z + 0.8, 0.0, 0.0, TURN, 10.0);
    A3D_SetVelocity(gLeaving, 4.0, 0.0, 2.0);
    SetTimer("@Holds_Slide", 300, false);
}

forward @Holds_Slide();
public @Holds_Slide() {
    Check(IsCarried(gComing) && !GetObjectSyncRotation(A3D_GetObjectID(gComing)), "one that comes at somebody does not turn along");
    Check(IsCarried(gLeaving) && GetObjectSyncRotation(A3D_GetObjectID(gLeaving)), "one that leaves them does");
    printf("[holds] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");
}

public OnNPCSpawn(npcid) {
    NPC_SetInvulnerable(npcid);

    if (npcid == gBuried) {
        NPC_SetPos(npcid, BASE_X, BASE_Y + 200.0, BASE_Z + 1.0);
    } else {
        NPC_SetPos(npcid, BASE_X + 200.0, BASE_Y, BASE_Z + 1.0);
    }

    return 1;
}

public OnGameModeInit() {
    A3D_CreateStaticBox(60.0, 60.0, 1.0, BASE_X, BASE_Y, BASE_Z - 0.5);
    A3D_CreateStaticBox(20.0, 20.0, 1.0, BASE_X, BASE_Y + 100.0, BASE_Z - 0.5);
    A3D_CreateStaticBox(20.0, 20.0, 1.0, BASE_X + 200.0, BASE_Y, BASE_Z - 0.5);

    for (new i; i != CROWD; ++i) {
        gCrowd[i] = A3D_CreateObject(1220, BASE_X + (float(i % SIDE) - 4.5) * SPACE, BASE_Y + (float(i / SIDE) - 4.5) * SPACE, BASE_Z + 4.0, 0.0, 0.0, TURN, 10.0);
    }

    for (new i; i != FEW; ++i) {
        gFew[i] = A3D_CreateObject(1220, BASE_X + 3.0 * float(i), BASE_Y + 100.0, BASE_Z + 4.0, 0.0, 0.0, TURN, 10.0);
    }

    A3D_CreateStaticBox(60.0, 60.0, 1.0, BASE_X, BASE_Y + 200.0, BASE_Z - 0.5);

    for (new i; i != PILE; ++i) {
        gPile[i] = A3D_CreateObject(1220, BASE_X + (float(i % SIDE) - 4.5) * GAP, BASE_Y + 200.0 + (float(i / SIDE % SIDE) - 4.5) * GAP, BASE_Z + 1.5 + float(i / CROWD), 0.0, 0.0, TURN, 10.0);
    }

    gVisitor = NPC_Create("Visitor");
    NPC_Spawn(gVisitor);

    gBuried = NPC_Create("Buried");
    NPC_Spawn(gBuried);

    SetTimer("@Holds_Fall", 400, false);
    SetTimer("@Holds_Rest", 4000, false);

    return 1;
}
