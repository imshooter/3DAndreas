#include <open.mp>
#include <3DAndreas>

/**
 * A bot shoots what lies on a platform. The game throws some models by itself on the screens of the
 * players, unless something carries them. With `carriers` at 0 the object of one that nothing pushed goes
 * back to its body, once for all the bullets of a moment, and what the script pushed or the game leaves
 * alone gets nothing. A bullet swings a door on the screens and in the server alike, as far as it was seen
 * to in the game.
 */

// within 1000 metres of the middle of the map: a bot's bullet at a player object goes out with the place
// it hit for an offset, and the server refuses a larger one
#define SKY_X (0.0)
#define SKY_Y (0.0)
#define SKY_Z (400.0)
#define STREAMED (77)
#define DOOR_X (SKY_X - 1.07)
#define DOOR_Y (SKY_Y + 5.0)

enum E_LYING {
    LYING_TROLLEY,
    LYING_BOX,
    LYING_CONE,
    LYING_STREAMED,
    LYING_DOOR
};

static
    Physic:gLying[E_LYING],
    Joint:gDoor,
    Float:gWidest,
    gBot,
    gPlayerObject = INVALID_OBJECT_ID,
    gBefore,
    gArrivals,
    gPlaced,
    gMoved,
    gReturns,
    Float:gAt[6],
    Float:gSpeed,
    bool:gPushed,
    gChecks,
    gFailures
;

main() {}

static stock Check(bool:ok, const what[]) {
    gChecks += 1;

    if (!ok) {
        gFailures += 1;
    }

    printf("[shots] %s %s", ok ? ("ok  ") : ("FAIL"), what);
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

static stock Shoot(E_LYING:what, WEAPON:weaponid = WEAPON_M4) {
    new
        Float:x,
        Float:y,
        Float:z
    ;

    A3D_GetPosition(gLying[what], x, y, z);

    if (what == LYING_STREAMED) {
        NPC_Shoot(gBot, weaponid, gPlayerObject, _:BULLET_HIT_TYPE_PLAYER_OBJECT, x, y, z, 0.0, 0.0, 0.0, true, NPC_ENTITY_CHECK_NONE);
    } else if (what == LYING_DOOR) {
        NPC_Shoot(gBot, weaponid, A3D_GetObjectID(gLying[what]), _:BULLET_HIT_TYPE_OBJECT, SKY_X, DOOR_Y, SKY_Z + 1.0, 0.0, 0.0, 0.0, true, NPC_ENTITY_CHECK_NONE);
    } else {
        NPC_Shoot(gBot, weaponid, A3D_GetObjectID(gLying[what]), _:BULLET_HIT_TYPE_OBJECT, x, y, z, 0.0, 0.0, 0.0, true, NPC_ENTITY_CHECK_NONE);
    }
}

/**
 * As the include does it for the streamer.
 */
forward @A3D_MoveDynamicObject(objectid, Float:x, Float:y, Float:z, Float:speed, Float:rx, Float:ry, Float:rz);
public @A3D_MoveDynamicObject(objectid, Float:x, Float:y, Float:z, Float:speed, Float:rx, Float:ry, Float:rz) {
    gAt[0] = x;
    gAt[1] = y;
    gAt[2] = z;
    gAt[3] = rx;
    gAt[4] = ry;
    gAt[5] = rz;
    gSpeed = speed;

    if (speed > 0.0) {
        gMoved += 1;
    } else {
        gPlaced += 1;
    }

    return 1;
}

public OnObjectMoved(objectid) {
    gArrivals += 1;

    return 1;
}

public OnPlayerWeaponShot(playerid, WEAPON:weaponid, BULLET_HIT_TYPE:hittype, hitid, Float:fX, Float:fY, Float:fZ) {
    if (gPushed) {
        A3D_ApplyImpulse(gLying[LYING_STREAMED], 0.0, 30.0, 0.0);
    }

    return hittype == BULLET_HIT_TYPE_PLAYER_OBJECT;
}

forward @Shots_Begin();
public @Shots_Begin() {
    gPlayerObject = CreatePlayerObject(gBot, 1220, gAt[0], gAt[1], gAt[2], gAt[3], gAt[4], gAt[5]);
    gBefore = Updates();
    gArrivals = 0;
    Shoot(LYING_TROLLEY);
    SetTimer("@Shots_Soon", 100, false);
    SetTimer("@Shots_Trolley", 600, false);
}

forward @Shots_Soon();
public @Shots_Soon() {
    Check(Updates() == gBefore, "nothing goes out while the bullet is still on its way to the others");
}

forward @Shots_Trolley();
public @Shots_Trolley() {
    new
        Float:x,
        Float:y,
        Float:z,
        Float:atX,
        Float:atY,
        Float:atZ
    ;

    Check(Updates() == gBefore + 3 * gReturns && gArrivals == gReturns, "a trolley at rest goes back after a shot, even one the script refused, unless it is carried");
    A3D_GetPosition(gLying[LYING_TROLLEY], x, y, z);
    GetObjectPos(A3D_GetObjectID(gLying[LYING_TROLLEY]), atX, atY, atZ);
    Check(VectorSize(x - atX, y - atY, z - atZ) < 0.001, "to where its body rests");
    A3D_GetRotation(gLying[LYING_TROLLEY], x, y, z);
    GetObjectRot(A3D_GetObjectID(gLying[LYING_TROLLEY]), atX, atY, atZ);
    Check(floatabs(floatsin(x - atX, degrees)) + floatabs(floatsin(y - atY, degrees)) + floatabs(floatsin(z - atZ, degrees)) < 0.01, "and turned as it");

    gBefore = Updates();

    for (new i = 0; i != 3; ++i) {
        Shoot(LYING_BOX);
    }

    SetTimer("@Shots_Box", 600, false);
}

forward @Shots_Box();
public @Shots_Box() {
    Check(Updates() == gBefore + 3 * gReturns, "a box shot three times goes back once");
    gBefore = Updates();
    Shoot(LYING_CONE);
    SetTimer("@Shots_Cone", 600, false);
}

forward @Shots_Cone();
public @Shots_Cone() {
    Check(Updates() == gBefore, "a cone stays put in the game, so nothing goes out");
    gPlaced = gMoved = 0;
    Shoot(LYING_STREAMED);
    SetTimer("@Shots_Streamed", 600, false);
}

forward @Shots_Streamed();
public @Shots_Streamed() {
    new
        Float:x,
        Float:y,
        Float:z
    ;

    A3D_GetPosition(gLying[LYING_STREAMED], x, y, z);
    Check(gPlaced == 1 && gMoved == 1, "an object of the streamer goes back too");
    Check(VectorSize(x - gAt[0], y - gAt[1], z - gAt[2]) < 0.001 && gSpeed < 0.05, "in a move that ends where its body rests");

    gPlaced = gMoved = 0;
    gPushed = true;
    Shoot(LYING_STREAMED);
    SetTimer("@Shots_Pushed", 1500, false);
}

forward @Shots_Pushed();
public @Shots_Pushed() {
    Check(gMoved != 0 && gPlaced == 0, "one the script pushed only gets the moves of its body");
    A3D_DestroyObject(gLying[LYING_STREAMED]);
    gPushed = false;
    SetTimer("@Shots_Watch", 5, true);
    gBefore = Updates();
    Shoot(LYING_DOOR);
    SetTimer("@Shots_Door", 4000, false);
}

forward @Shots_Watch();
public @Shots_Watch() {
    new const
        Float:angle = A3D_GetHingeAngle(gDoor)
    ;

    if (angle > gWidest) {
        gWidest = angle;
    }
}

forward @Shots_Door();
public @Shots_Door() {
    printf("[shots] the rifle opened the door to %.1f degrees", gWidest);
    Check(floatabs(gWidest - 49.0) < 2.0, "a bullet opens a door as far as in the game");
    Check(floatabs(A3D_GetHingeAngle(gDoor)) < 0.6, "and the door closes again");
    Shoot(LYING_DOOR, WEAPON_SHOTGUN);
    SetTimer("@Shots_Shotgun", 1000, false);
}

forward @Shots_Shotgun();
public @Shots_Shotgun() {
    printf("[shots] the shotgun opened it to %.1f degrees", gWidest);
    Check(gWidest > 100.0, "a shotgun opens it as far as it goes");
    Check(Updates() == gBefore, "and nothing goes out, as each game swings it by itself");
    A3D_SetRotation(gLying[LYING_DOOR], 0.0, 0.0, 0.0);
    A3D_SetSpin(gLying[LYING_DOOR], 0.0, 0.0, 40.0);
    gWidest = 0.0;
    SetTimer("@Shots_Turned", 100, false);
}

forward @Shots_Turned();
public @Shots_Turned() {
    Shoot(LYING_DOOR);
    SetTimer("@Shots_End", 1000, false);
}

forward @Shots_End();
public @Shots_End() {
    printf("[shots] a door the script turned opened to %.1f degrees", gWidest);
    Check(gWidest > 50.0 && Updates() > gBefore, "a bullet opens a door that is sent too");
    printf("[shots] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");
}

public OnNPCSpawn(npcid) {
    NPC_SetPos(npcid, SKY_X, SKY_Y - 8.0, SKY_Z + 1.0);
    NPC_SetWeapon(npcid, WEAPON_M4);
    SetTimer("@Shots_Begin", 2500, false);

    return 1;
}

public OnGameModeInit() {
    gReturns = GetConsoleVarAsInt("3dandreas.carriers") == 0 ? 1 : 0;
    A3D_CreateStaticBox(40.0, 20.0, 1.0, SKY_X, SKY_Y, SKY_Z - 0.5);
    gLying[LYING_TROLLEY]  = A3D_CreateObject(1349, SKY_X - 6.0, SKY_Y, SKY_Z + 0.7, 0.0, 0.0, 30.0);
    gLying[LYING_BOX]      = A3D_CreateObject(1220, SKY_X - 2.0, SKY_Y, SKY_Z + 0.5);
    gLying[LYING_CONE]     = A3D_CreateObject(1238, SKY_X + 2.0, SKY_Y, SKY_Z + 0.5);
    gLying[LYING_STREAMED] = A3D_CreateBox(1220, 0.6, 0.6, 0.6, SKY_X + 6.0, SKY_Y, SKY_Z + 0.5);
    A3D_AttachDynamicObject(gLying[LYING_STREAMED], STREAMED);
    gLying[LYING_DOOR]     = A3D_CreateObject(1491, DOOR_X, DOOR_Y, SKY_Z);
    gDoor = A3D_CreateDoor(gLying[LYING_DOOR]);
    gBot = NPC_Create("Shooter");
    NPC_Spawn(gBot);

    return 1;
}
