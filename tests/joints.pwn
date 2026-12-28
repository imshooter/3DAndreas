#include <open.mp>
#include <omp_npc>
#include <3DAndreas>

/**
 * Checks the joints: a door follows the rule of the game and a bar and a load swing as on paper, hinges
 * stop, come back, close, turn, lock and come round, ropes keep their length, wind and break, and what
 * hangs on objects, vehicles and players goes where they go. A hinge that turns freely, once a second, is
 * the clock, so a server that lags changes nothing, and a ball that flies straight says whether it is right.
 */

#define BASE_X (4000.0)
#define BASE_Y (4000.0)
#define BASE_Z (500.0)
#define APART (30.0)
#define RADIAN (57.2957795)
#define PI (3.14159265)
#define GRAVITY (9.81)
#define DOOR_MASS (30.0)
#define DOOR_STOP (108.0 / RADIAN)

enum {
    PLACE_CLOCK,
    PLACE_DOOR,
    PLACE_WALK,
    PLACE_PUSHED,
    PLACE_GATE,
    PLACE_BLOCKED,
    PLACE_PRESSED,
    PLACE_STRUCK,
    PLACE_BRIDGE,
    PLACE_BAR,
    PLACE_LOAD,
    PLACE_WINCH,
    PLACE_WEAK,
    PLACE_CAUGHT,
    PLACE_CHAIN,
    PLACE_LOWER,
    PLACE_LAMP,
    PLACE_VEHICLE,
    PLACE_PLAYER,
    PLACE_WORLD,
    PLACE_TABLE,
    PLACE_PAIR,
    PLACE_REFUSED,
    PLACE_TUGGED,
    PLACE_LIFTED,
    PLACES
};

enum E_PLACE {
    Physic:E_PLACE_OBJECT,
    Joint:E_PLACE_JOINT,
    bool:E_PLACE_MOVED
};

enum E_SWING {
    Float:E_SWING_LAST,
    E_SWING_COUNT,
    Float:E_SWING_FROM,
    Float:E_SWING_UNTIL
};

static
    gPlace[PLACES][E_PLACE],
    gBar[E_SWING],
    gLoad[E_SWING],
    Physic:gPlatform,
    Physic:gTable,
    Physic:gPartner,
    Physic:gFlyer,
    gVehicle,
    gWalker,
    gPusher,
    gHolder,
    Joint:gBroken[2] = {INVALID_JOINT_ID, ...},
    Physic:gDropped[2] = {INVALID_PHYSIC_ID, ...},
    gBreaks,
    Float:gClock,
    Float:gRound,
    gRounds,
    Float:gDue = 1000.0,
    gStep,
    Float:gGameAngle,
    Float:gGameTurn,
    Float:gGameFrom,
    Float:gGameWay,
    Float:gGameTime,
    Float:gWorst,
    Float:gDeepest[2],
    Float:gWidest,
    Float:gLongest,
    Float:gGap,
    bool:gSent,
    Float:gApart,
    Float:gPulled,
    gChecks,
    gFailures
;

main() {}

static stock Check(bool:condition, const label[]) {
    ++gChecks;

    if (!condition) {
        ++gFailures;
        printf("[joints] FAIL %s", label);
    }
}

static stock bool:Near(Float:value, Float:wanted, Float:slack) {
    return floatabs(value - wanted) <= slack;
}

static stock Float:Most(Float:value, Float:other) {
    return value > other ? value : other;
}

static stock Float:PlaceX(place) {
    return BASE_X + float(place) * APART;
}

static stock Float:Angle(place) {
    return A3D_GetHingeAngle(gPlace[place][E_PLACE_JOINT]);
}

static stock Float:Height(place) {
    new
        Float:x,
        Float:y,
        Float:z
    ;

    A3D_GetPosition(gPlace[place][E_PLACE_OBJECT], x, y, z);

    return z;
}

static stock Float:Away(place, Float:x, Float:y, Float:z) {
    new
        Float:atX,
        Float:atY,
        Float:atZ
    ;

    A3D_GetPosition(gPlace[place][E_PLACE_OBJECT], atX, atY, atZ);

    return VectorSize(atX - x, atY - y, atZ - z);
}

static stock Float:Between(place, other) {
    new
        Float:x,
        Float:y,
        Float:z
    ;

    A3D_GetPosition(gPlace[other][E_PLACE_OBJECT], x, y, z);

    return Away(place, x, y, z);
}

/**
 * A part of the last frame of the game for a door, which comes back from its stop with a fifth of its speed.
 */
static stock Float:GameAngle(Float:part) {
    new const
        Float:angle = gGameFrom + gGameWay * part,
        Float:past = floatabs(angle) - DOOR_STOP
    ;

    return past <= 0.0 ? angle : angle > 0.0 ? DOOR_STOP - 0.2 * past : 0.2 * past - DOOR_STOP;
}

/**
 * One frame of 1/50 s of the game for a door.
 */
static stock GameFrame() {
    new const
        Float:pull = gGameAngle > 0.3 ? -0.3 : gGameAngle < -0.3 ? 0.3 : -gGameAngle
    ;

    gGameTurn *= 0.98;

    if ((pull > 0.0 && gGameTurn < 0.02) || (pull < 0.0 && gGameTurn > -0.02)) {
        gGameTurn += 0.002 * pull;
    }

    if (floatabs(pull) < 0.01 && floatabs(gGameTurn) < 0.01) {
        gGameTurn = 0.0;
    }

    gGameFrom = gGameAngle;
    gGameWay = gGameTurn;
    gGameAngle = GameAngle(1.0);

    if (floatabs(gGameFrom + gGameWay) > DOOR_STOP) {
        gGameTurn *= -0.2;
    }
}

static stock Follow(swing[E_SWING], Float:value, Float:since) {
    if (swing[E_SWING_LAST] < 0.0 && value >= 0.0) {
        swing[E_SWING_UNTIL] = gClock - since * value / (value - swing[E_SWING_LAST]);

        if (swing[E_SWING_COUNT]++ == 0) {
            swing[E_SWING_FROM] = swing[E_SWING_UNTIL];
        }
    }

    swing[E_SWING_LAST] = value;
}

static stock Float:Period(const swing[E_SWING]) {
    return swing[E_SWING_COUNT] < 2 ? 0.0 : (swing[E_SWING_UNTIL] - swing[E_SWING_FROM]) / float(swing[E_SWING_COUNT] - 1);
}

/**
 * How far an end of what a joint holds is from the end of what holds it, both on their own X axis.
 */
static stock Float:Gap(Physic:holder, Float:holderX, place, Float:x) {
    new
        Float:atX,
        Float:atY,
        Float:atZ,
        Float:rx,
        Float:ry,
        Float:rz,
        Float:endX,
        Float:endY,
        Float:endZ
    ;

    A3D_GetPosition(holder, atX, atY, atZ);
    A3D_GetRotation(holder, rx, ry, rz);
    A3D_GetOffsetPosition(atX, atY, atZ, rx, ry, rz, holderX, 0.0, 0.0, endX, endY, endZ);
    A3D_GetPosition(gPlace[place][E_PLACE_OBJECT], atX, atY, atZ);
    A3D_GetRotation(gPlace[place][E_PLACE_OBJECT], rx, ry, rz);
    A3D_GetOffsetPosition(atX, atY, atZ, rx, ry, rz, x, 0.0, 0.0, atX, atY, atZ);

    return VectorSize(atX - endX, atY - endY, atZ - endZ);
}

static stock Loosen(Physic:physicid) {
    A3D_SetGravity(physicid, 0.0);
    A3D_SetDamping(physicid, 0.0, 0.0);
}

static stock CreateBall(place, Float:x, Float:z, Float:mass) {
    gPlace[place][E_PLACE_OBJECT] = A3D_CreateSphere(-1, 0.2, PlaceX(place) + x, BASE_Y, BASE_Z + z, mass);
    A3D_SetDamping(gPlace[place][E_PLACE_OBJECT], 0.0, 0.0);
}

static stock CreateGate(place, Float:mass) {
    gPlace[place][E_PLACE_OBJECT] = A3D_CreateBox(-1, 2.0, 0.1, 2.0, PlaceX(place) + 1.0, BASE_Y, BASE_Z, 0.0, 0.0, 0.0, mass);
}

static stock HangGate(place, Float:lowest = -180.0, Float:highest = 180.0) {
    gPlace[place][E_PLACE_JOINT] = A3D_CreateHinge(gPlace[place][E_PLACE_OBJECT], PlaceX(place), BASE_Y, BASE_Z, .lowest = lowest, .highest = highest);
}

static stock HangBall(place, Float:length = 0.0) {
    gPlace[place][E_PLACE_JOINT] = A3D_CreateRope(gPlace[place][E_PLACE_OBJECT], PlaceX(place), BASE_Y, BASE_Z, length);
}

/**
 * A rope that holds `force` newtons lifts 50 kilograms, half as heavy again until they have the speed.
 */
static stock Tug(place, Float:force) {
    CreateBall(place, 0.0, -3.0, 50.0);
    HangBall(place, 3.0);
    A3D_SetJointStrength(gPlace[place][E_PLACE_JOINT], force);
    A3D_SetRopeLength(gPlace[place][E_PLACE_JOINT], 1.0, 2.0);
}

public A3D_OnMoved(Physic:physicid) {
    for (new i; i != PLACES; ++i) {
        if (gPlace[i][E_PLACE_OBJECT] == physicid) {
            gPlace[i][E_PLACE_MOVED] = true;
        }
    }

    return 1;
}

public A3D_OnJointBroken(Joint:jointid, Physic:physicid) {
    Check(!A3D_IsValidJoint(jointid), "a joint that broke is gone when its script hears of it");

    if (gBreaks < sizeof (gBroken)) {
        gBroken[gBreaks] = jointid;
        gDropped[gBreaks] = physicid;
    }

    ++gBreaks;

    return 1;
}

static stock CheckRefusals() {
    CreateGate(PLACE_REFUSED, 20.0);

    new const
        Float:x = PlaceX(PLACE_REFUSED),
        Float:nan = Float:0x7FC00000,
        Physic:boxid = gPlace[PLACE_REFUSED][E_PLACE_OBJECT],
        Physic:wallid = A3D_CreateStaticBox(1.0, 1.0, 1.0, x, BASE_Y + 10.0, BASE_Z),
        Physic:zoneid = A3D_CreateZone(1.0, 1.0, 1.0, x, BASE_Y + 14.0, BASE_Z)
    ;

    Check(A3D_CreateHinge(wallid, x, BASE_Y, BASE_Z) == INVALID_JOINT_ID, "a static object is not hung");
    Check(A3D_CreateDoor(INVALID_PHYSIC_ID) == INVALID_JOINT_ID, "the invalid id is no door");
    Check(A3D_CreateHinge(boxid, x, BASE_Y, BASE_Z, 0.0, 0.0, 0.0) == INVALID_JOINT_ID, "an axis needs a direction");
    Check(A3D_CreateHinge(boxid, nan, BASE_Y, BASE_Z) == INVALID_JOINT_ID, "a place that is not a number is refused");
    Check(A3D_CreateHinge(boxid, x, BASE_Y, BASE_Z, .lowest = 10.0) == INVALID_JOINT_ID, "closed is within the limits");
    Check(A3D_CreateHinge(boxid, x, BASE_Y, BASE_Z, .holder = A3D_HIT_OBJECT, .holderid = _:boxid) == INVALID_JOINT_ID, "nothing holds itself");
    Check(A3D_CreateHinge(boxid, x, BASE_Y, BASE_Z, .holder = A3D_HIT_OBJECT, .holderid = _:zoneid) == INVALID_JOINT_ID, "a zone holds nothing");
    Check(A3D_CreateRope(boxid, x, BASE_Y, BASE_Z, .holder = A3D_HIT_VEHICLE, .holderid = 1999) == INVALID_JOINT_ID, "a vehicle that does not exist holds nothing");
    Check(A3D_CreateRope(boxid, x, BASE_Y, BASE_Z, .holder = A3D_HIT_WATER) == INVALID_JOINT_ID, "the water holds nothing");
    Check(A3D_CreateRope(boxid, x, BASE_Y, BASE_Z, nan) == INVALID_JOINT_ID, "a length that is not a number is refused");
    Check(A3D_CreateDoor(boxid, -1.0) == INVALID_JOINT_ID, "a door does not open less than nothing");
    Check(A3D_GetMass(boxid) == 20.0, "what was refused weighs what it did");

    new const
        Joint:hingeid = A3D_CreateHinge(boxid, x, BASE_Y, BASE_Z)
    ;

    Check(A3D_IsValidJoint(hingeid) && A3D_GetHinge(boxid) == hingeid, "the box hangs");
    Check(A3D_GetHinge(wallid) == INVALID_JOINT_ID && A3D_GetHinge(INVALID_PHYSIC_ID) == INVALID_JOINT_ID, "a wall and nothing hang on no hinge");
    Check(A3D_CreateHinge(boxid, x, BASE_Y, BASE_Z) == INVALID_JOINT_ID, "an object hangs on one hinge");
    Check(A3D_CreateDoor(boxid) == INVALID_JOINT_ID, "what hangs is no door");
    Check(A3D_SetRopeLength(hingeid, 2.0) == 0 && A3D_GetRopeLength(hingeid) == 0.0, "a hinge has no length");
    Check(!A3D_SetHingeLimits(hingeid, 5.0, 90.0) && !A3D_SetHingeLimits(hingeid, -90.0, 90.0, 1.5), "limits out of range are refused");
    Check(!A3D_SetHingePull(hingeid, -1.0, 10.0) && !A3D_SetJointStrength(hingeid, -1.0), "a negative pull or strength is refused");
    Check(A3D_TurnHinge(hingeid, 90.0, 0.0) == 0 && !A3D_IsHingeLocked(hingeid), "a hinge does not turn without a speed");

    new const
        Joint:ropeid = A3D_CreateRope(boxid, x + 1.0, BASE_Y, BASE_Z + 3.0)
    ;

    Check(Near(A3D_GetRopeLength(ropeid), 3.0, 0.001), "a rope without a length is as long as the way");
    Check(!A3D_LockHinge(ropeid) && A3D_TurnHinge(ropeid, 90.0, 10.0) == 0 && A3D_GetHingeAngle(ropeid) == 0.0, "a rope does not turn");
    Check(A3D_DestroyJoint(ropeid) && !A3D_IsValidJoint(ropeid) && !A3D_DestroyJoint(ropeid), "a rope is destroyed once");
    Check(A3D_DestroyJoint(hingeid) && A3D_GetHinge(boxid) == INVALID_JOINT_ID, "off its hinge the box hangs on none");

    new const
        Joint:doorid = A3D_CreateDoor(boxid)
    ;

    A3D_DestroyObject(boxid);
    Check(!A3D_IsValidJoint(doorid), "a door goes with its object");
    A3D_DestroyObject(wallid);
    A3D_DestroyObject(zoneid);
    gPlace[PLACE_REFUSED][E_PLACE_OBJECT] = INVALID_PHYSIC_ID;
}

static stock HangDoors() {
    new const
        Float:x = PlaceX(PLACE_DOOR)
    ;

    gPlace[PLACE_DOOR][E_PLACE_OBJECT] = A3D_CreateObject(1491, x, BASE_Y, BASE_Z, .mass = DOOR_MASS);
    gPlace[PLACE_DOOR][E_PLACE_JOINT] = A3D_CreateDoor(gPlace[PLACE_DOOR][E_PLACE_OBJECT]);
    A3D_CreateStaticBox(0.4, 0.4, 3.0, x + 1.5, BASE_Y, BASE_Z + 1.0);
    A3D_SetSpin(gPlace[PLACE_DOOR][E_PLACE_OBJECT], 0.0, 0.0, 8.0 * RADIAN);
    gGameTurn = 8.0 / 50.0;

    gPlace[PLACE_WALK][E_PLACE_OBJECT] = A3D_CreateObject(1491, PlaceX(PLACE_WALK), BASE_Y, BASE_Z);
    gPlace[PLACE_WALK][E_PLACE_JOINT] = A3D_CreateDoor(gPlace[PLACE_WALK][E_PLACE_OBJECT]);

    gPlace[PLACE_PUSHED][E_PLACE_OBJECT] = A3D_CreateObject(1495, PlaceX(PLACE_PUSHED), BASE_Y, BASE_Z, .mass = 40.0);
    HangGate(PLACE_PUSHED, -110.0, 110.0);
}

/**
 * The arm of a barrier, raised over a crate.
 */
static stock HangArm(place, modelid, Float:middle, Float:speed) {
    new const
        Float:x = PlaceX(place)
    ;

    A3D_CreateStaticBox(8.0, 2.0, 0.4, x + 3.0, BASE_Y, BASE_Z - 0.95);
    A3D_CreateObject(modelid, x + 2.0, BASE_Y, BASE_Z - 0.75 + middle, 0.0, 0.0, 0.0);
    gPlace[place][E_PLACE_OBJECT] = A3D_CreateObject(968, x, BASE_Y, BASE_Z, 0.0, 0.0, 0.0);
    gPlace[place][E_PLACE_JOINT] = A3D_CreateHinge(gPlace[place][E_PLACE_OBJECT], x, BASE_Y, BASE_Z, 0.0, 1.0, 0.0, .lowest = 0.0, .highest = 90.0);
    A3D_TurnHinge(gPlace[place][E_PLACE_JOINT], 90.0, speed);
}

static stock HangGates() {
    CreateGate(PLACE_CLOCK, 10.0);
    HangGate(PLACE_CLOCK);
    A3D_SetDamping(gPlace[PLACE_CLOCK][E_PLACE_OBJECT], 0.0, 0.0);
    A3D_SetSpin(gPlace[PLACE_CLOCK][E_PLACE_OBJECT], 0.0, 0.0, 360.0);

    CreateGate(PLACE_GATE, 50.0);
    HangGate(PLACE_GATE, -90.0, 90.0);
    Check(A3D_TurnHinge(gPlace[PLACE_GATE][E_PLACE_JOINT], 90.0, 45.0) == 2016, "a gate turns 90 degrees at 45 a second in 2 seconds and a frame");
    Check(A3D_IsHingeLocked(gPlace[PLACE_GATE][E_PLACE_JOINT]), "what a script turns is held");

    CreateGate(PLACE_BLOCKED, 50.0);
    HangGate(PLACE_BLOCKED);
    A3D_CreateStaticBox(0.4, 0.4, 3.0, PlaceX(PLACE_BLOCKED) + 1.2, BASE_Y + 1.2, BASE_Z);
    A3D_TurnHinge(gPlace[PLACE_BLOCKED][E_PLACE_JOINT], 90.0, 45.0);

    HangArm(PLACE_PRESSED, 1220, 0.47, 45.0);
    HangArm(PLACE_STRUCK, 1224, 0.79, 150.0);

    new
        Float:x = PlaceX(PLACE_BRIDGE)
    ;

    gPlace[PLACE_BRIDGE][E_PLACE_OBJECT] = A3D_CreateBox(-1, 4.0, 2.0, 0.2, x + 2.0, BASE_Y, BASE_Z, 0.0, 0.0, 0.0, 500.0);
    gPlace[PLACE_BRIDGE][E_PLACE_JOINT] = A3D_CreateHinge(gPlace[PLACE_BRIDGE][E_PLACE_OBJECT], x, BASE_Y, BASE_Z, 0.0, -1.0, 0.0);
    A3D_TurnHinge(gPlace[PLACE_BRIDGE][E_PLACE_JOINT], 60.0, 20.0);

    x = PlaceX(PLACE_BAR);
    gPlace[PLACE_BAR][E_PLACE_OBJECT] = A3D_CreateBox(-1, 1.0, 0.2, 0.2, x + 0.5 * floatsin(10.0, degrees), BASE_Y, BASE_Z - 0.5 * floatcos(10.0, degrees), 0.0, 80.0, 0.0, 10.0);
    gPlace[PLACE_BAR][E_PLACE_JOINT] = A3D_CreateHinge(gPlace[PLACE_BAR][E_PLACE_OBJECT], x, BASE_Y, BASE_Z, 0.0, 1.0, 0.0);
    A3D_SetDamping(gPlace[PLACE_BAR][E_PLACE_OBJECT], 0.0, 0.0);

    x = PlaceX(PLACE_TABLE);
    gTable = A3D_CreateStaticBox(4.0, 0.4, 0.4, x, BASE_Y, BASE_Z);
    gPlace[PLACE_TABLE][E_PLACE_OBJECT] = A3D_CreateBox(-1, 2.0, 0.1, 2.0, x + 3.0, BASE_Y, BASE_Z, 0.0, 0.0, 0.0, 20.0);
    gPlace[PLACE_TABLE][E_PLACE_JOINT] = A3D_CreateHinge(gPlace[PLACE_TABLE][E_PLACE_OBJECT], 2.0, 0.0, 0.0, .holder = A3D_HIT_STATIC, .holderid = _:gTable);
    A3D_MoveObject(gTable, x, BASE_Y, BASE_Z + 4.0, 2.0, 0.0, 0.0, 170.0);
}

/**
 * Near the origin, where the places of what flies for long are exact.
 */
static stock LetFly() {
    gFlyer = A3D_CreateSphere(-1, 0.2, 0.0, 0.0, 900.0, 10.0);
    Loosen(gFlyer);
    A3D_SetVelocity(gFlyer, 0.0, 10.0, 0.0);

    gPartner = A3D_CreateBox(-1, 2.0, 0.2, 2.0, 100.0, 0.0, 900.0, 0.0, 0.0, 0.0, 20.0);
    gPlace[PLACE_PAIR][E_PLACE_OBJECT] = A3D_CreateBox(-1, 2.0, 0.2, 2.0, 102.0, 0.0, 900.0, 0.0, 0.0, 0.0, 10.0);
    gPlace[PLACE_PAIR][E_PLACE_JOINT] = A3D_CreateHinge(gPlace[PLACE_PAIR][E_PLACE_OBJECT], 1.0, 0.0, 0.0, .holder = A3D_HIT_OBJECT, .holderid = _:gPartner);
    Loosen(gPartner);
    Loosen(gPlace[PLACE_PAIR][E_PLACE_OBJECT]);
    A3D_SetSpin(gPlace[PLACE_PAIR][E_PLACE_OBJECT], 0.0, 0.0, 360.0);
}

static stock HangRopes() {
    CreateBall(PLACE_LOAD, 5.0 * floatsin(8.0, degrees), -5.0 * floatcos(8.0, degrees), 50.0);
    HangBall(PLACE_LOAD, 5.0);

    CreateBall(PLACE_WINCH, 0.0, -4.0, 100.0);
    HangBall(PLACE_WINCH);
    Check(A3D_SetRopeLength(gPlace[PLACE_WINCH][E_PLACE_JOINT], 1.0, 0.5) == 6100, "a rope winds 3 metres at half a metre a second in 6 seconds and a moment");

    CreateBall(PLACE_WEAK, 0.0, -2.0, 50.0);
    HangBall(PLACE_WEAK);
    A3D_SetJointStrength(gPlace[PLACE_WEAK][E_PLACE_JOINT], 600.0);

    CreateBall(PLACE_CAUGHT, 0.0, -1.0, 50.0);
    HangBall(PLACE_CAUGHT, 3.0);
    A3D_SetJointStrength(gPlace[PLACE_CAUGHT][E_PLACE_JOINT], 1500.0);
}

static stock HangOnOthers() {
    CreateBall(PLACE_CHAIN, 0.0, -1.0, 20.0);
    HangBall(PLACE_CHAIN);
    gPlace[PLACE_LOWER][E_PLACE_OBJECT] = A3D_CreateSphere(-1, 0.2, PlaceX(PLACE_CHAIN) + 0.5, BASE_Y, BASE_Z - 2.0, 10.0);
    gPlace[PLACE_LOWER][E_PLACE_JOINT] = A3D_CreateRope(gPlace[PLACE_LOWER][E_PLACE_OBJECT], 0.0, 0.0, 0.0, 1.5, .holder = A3D_HIT_OBJECT, .holderid = _:gPlace[PLACE_CHAIN][E_PLACE_OBJECT]);

    new const
        Float:x = PlaceX(PLACE_LAMP)
    ;

    gPlatform = A3D_CreateStaticBox(2.0, 2.0, 0.2, x, BASE_Y, BASE_Z);
    gPlace[PLACE_LAMP][E_PLACE_OBJECT] = A3D_CreateBox(-1, 0.3, 0.3, 0.6, x, BASE_Y, BASE_Z - 0.5, 0.0, 0.0, 0.0, 5.0);
    gPlace[PLACE_LAMP][E_PLACE_JOINT] = A3D_CreateRope(gPlace[PLACE_LAMP][E_PLACE_OBJECT], 0.0, 0.0, -0.1, .offsetZ = 0.4, .holder = A3D_HIT_STATIC, .holderid = _:gPlatform);
    Check(A3D_GetRopeLength(gPlace[PLACE_LAMP][E_PLACE_JOINT]) <= 0.01, "a rope tied where it holds is a pivot");
    A3D_MoveObject(gPlatform, x, BASE_Y + 8.0, BASE_Z, 2.0);

    gVehicle = CreateVehicle(417, PlaceX(PLACE_VEHICLE), BASE_Y, BASE_Z, 0.0, 0, 0, -1);
    CreateBall(PLACE_VEHICLE, 0.0, -4.0, 100.0);
    gPlace[PLACE_VEHICLE][E_PLACE_JOINT] = A3D_CreateRope(gPlace[PLACE_VEHICLE][E_PLACE_OBJECT], 0.0, 0.0, -1.0, 3.0, .holder = A3D_HIT_VEHICLE, .holderid = gVehicle);
    Check(gPlace[PLACE_VEHICLE][E_PLACE_JOINT] != INVALID_JOINT_ID, "a vehicle made just now holds a load");

    new const
        Physic:beamid = A3D_CreateStaticBox(1.0, 1.0, 0.2, PlaceX(PLACE_WORLD), BASE_Y, BASE_Z, .worldid = 3)
    ;

    A3D_CreateStaticBox(4.0, 4.0, 0.2, PlaceX(PLACE_WORLD), BASE_Y, BASE_Z - 3.0);
    CreateBall(PLACE_WORLD, 0.0, -2.2, 10.0);
    A3D_SetWorld(gPlace[PLACE_WORLD][E_PLACE_OBJECT], 3);
    gPlace[PLACE_WORLD][E_PLACE_JOINT] = A3D_CreateRope(gPlace[PLACE_WORLD][E_PLACE_OBJECT], 0.0, 0.0, 0.0, .holder = A3D_HIT_STATIC, .holderid = _:beamid);
}

public OnGameModeInit() {
    CheckRefusals();
    HangDoors();
    HangGates();
    LetFly();
    HangRopes();
    HangOnOthers();

    gWalker = NPC_Create("Walker");
    gPusher = NPC_Create("Pusher");
    gHolder = NPC_Create("Holder");
    NPC_Spawn(gWalker);
    NPC_Spawn(gPusher);
    NPC_Spawn(gHolder);
    SetTimer("@Joints_Watch", 5, true);

    return 1;
}

public OnNPCSpawn(npcid) {
    if (npcid == gWalker) {
        NPC_SetPos(npcid, PlaceX(PLACE_WALK) + 0.75, BASE_Y - 4.0, BASE_Z + 1.0);
    } else if (npcid == gPusher) {
        NPC_SetPos(npcid, PlaceX(PLACE_PUSHED) + 0.75, BASE_Y - 4.0, BASE_Z + 1.0);
    } else {
        NPC_SetPos(npcid, PlaceX(PLACE_PLAYER), BASE_Y, BASE_Z);
    }

    return 1;
}

static stock Float:Step() {
    new
        Float:x,
        Float:y,
        Float:z
    ;

    switch (gStep++) {
        case 0: {
            new const
                Float:seconds = gClock / 1000.0,
                Float:length = A3D_GetRopeLength(gPlace[PLACE_WINCH][E_PLACE_JOINT])
            ;

            printf("[joints] after %.3f s: gate %.2f, bridge %.2f, winch %.3f", seconds, Angle(PLACE_GATE), Angle(PLACE_BRIDGE), length);
            Check(Near(Angle(PLACE_GATE), 45.0 * seconds, 1.0), "a gate turns as fast as it was told");
            Check(Near(Angle(PLACE_BRIDGE), 20.0 * seconds, 1.0), "a bridge of 500 kilograms goes up as fast as it was told");
            Check(Near(length, 4.0 - 0.5 * (seconds - 0.05), 0.01), "a rope winds as fast as it was told");
            Check(Near(Height(PLACE_WINCH), BASE_Z - length, 0.005), "a load goes up with its rope");
            A3D_GetVelocity(gPlace[PLACE_WINCH][E_PLACE_OBJECT], x, y, z);
            Check(Near(z, 0.5, 0.01), "a load goes up evenly");
            Check(A3D_IsValidJoint(gPlace[PLACE_WEAK][E_PLACE_JOINT]), "a rope of 600 newtons holds 50 kilograms at rest");

            CreateBall(PLACE_PLAYER, 0.0, -2.0, 5.0);
            gPlace[PLACE_PLAYER][E_PLACE_JOINT] = A3D_CreateRope(gPlace[PLACE_PLAYER][E_PLACE_OBJECT], 0.0, 0.0, 0.0, 2.0, .holder = A3D_HIT_PLAYER, .holderid = gHolder);
            Check(gPlace[PLACE_PLAYER][E_PLACE_JOINT] != INVALID_JOINT_ID, "a player holds a load");
            NPC_Move(gWalker, PlaceX(PLACE_WALK) + 0.75, BASE_Y + 4.0, BASE_Z + 1.0, NPC_MOVE_TYPE_WALK);
            NPC_Move(gPusher, PlaceX(PLACE_PUSHED) + 0.75, BASE_Y + 4.0, BASE_Z + 1.0, NPC_MOVE_TYPE_JOG);

            return 1000.0;
        }
        case 1: {
            Check(gBreaks == 1 && gBroken[0] == gPlace[PLACE_CAUGHT][E_PLACE_JOINT] && gDropped[0] == gPlace[PLACE_CAUGHT][E_PLACE_OBJECT], "a rope of 1500 newtons breaks when it catches 50 kilograms after 2 metres");
            A3D_SetJointStrength(gPlace[PLACE_WEAK][E_PLACE_JOINT], 400.0);
            NPC_Move(gHolder, PlaceX(PLACE_PLAYER), BASE_Y + 12.0, BASE_Z, NPC_MOVE_TYPE_JOG);

            return 1500.0;
        }
        case 2: {
            Check(gBreaks == 2 && gBroken[1] == gPlace[PLACE_WEAK][E_PLACE_JOINT] && gDropped[1] == gPlace[PLACE_WEAK][E_PLACE_OBJECT], "a rope of 400 newtons does not hold them");
            Check(Height(PLACE_WEAK) < BASE_Z - 4.0, "what it held falls");
            Check(gPlace[PLACE_GATE][E_PLACE_MOVED] && Near(Angle(PLACE_GATE), 90.0, 0.1), "the gate arrives");
            Check(gPlace[PLACE_BRIDGE][E_PLACE_MOVED] && Near(Angle(PLACE_BRIDGE), 60.0, 0.5), "the bridge arrives and stays up");
            printf("[joints] the blocked gate stands at %.2f", Angle(PLACE_BLOCKED));
            Check(!gPlace[PLACE_BLOCKED][E_PLACE_MOVED] && Near(Angle(PLACE_BLOCKED), 34.0, 3.0), "a post in the way stops a gate");

            for (new i; i != sizeof (gDeepest); ++i) {
                new const
                    objectid = A3D_GetObjectID(gPlace[PLACE_PRESSED + i][E_PLACE_OBJECT]),
                    Float:angle = Angle(PLACE_PRESSED + i)
                ;

                GetObjectRot(objectid, x, y, z);
                printf("[joints] the arm rests at %.2f on a crate, went to %.2f and is shown at %.2f", angle, gDeepest[i], y);
                Check(angle < 88.0 && gDeepest[i] - angle < 1.0, "an arm stays on the crate it comes down on");
                Check(Near(y, angle, 0.5), "it is shown there");
                Check(!IsObjectMoving(objectid) || i + PLACE_PRESSED == PLACE_STRUCK, "it is at rest there");
            }

            A3D_ApplyImpulse(gPlace[PLACE_GATE][E_PLACE_OBJECT], 200.0, 0.0, 0.0);
            Tug(PLACE_TUGGED, 680.0);
            Tug(PLACE_LIFTED, 800.0);

            return 300.0;
        }
        case 3: {
            Check(Near(Angle(PLACE_GATE), 90.0, 0.1), "a push does not turn what is held");
            Check(A3D_LockHinge(gPlace[PLACE_GATE][E_PLACE_JOINT], false) && !A3D_IsHingeLocked(gPlace[PLACE_GATE][E_PLACE_JOINT]), "the gate is let go");
            Check(A3D_SetHingePull(gPlace[PLACE_GATE][E_PLACE_JOINT], 86.0, 57.0), "the gate is to close by itself");
            A3D_SetDamping(gPlace[PLACE_GATE][E_PLACE_OBJECT], 1.0, 1.0);

            return 5000.0;
        }
        case 4: {
            Check(!A3D_IsValidJoint(gPlace[PLACE_TUGGED][E_PLACE_JOINT]), "a rope of 680 newtons breaks as it lifts 50 kilograms");
            Check(A3D_IsValidJoint(gPlace[PLACE_LIFTED][E_PLACE_JOINT]) && Near(Height(PLACE_LIFTED), BASE_Z - 1.0, 0.02), "one of 800 newtons lifts them");
            printf("[joints] the walker opened its door to %.1f degrees", gWidest);
            Check(gWidest > 60.0, "a player who walks through a door opens it");
            Check(!gSent, "what the game swings by itself is not sent");
            printf("[joints] the gate that was pushed stands at %.1f degrees, sent at most %.2f mm off its hinge", Angle(PLACE_PUSHED), 1000.0 * gPulled);
            Check(floatabs(Angle(PLACE_PUSHED)) > 60.0 && gPulled < 0.001, "a gate a player pushes is sent on its hinge");
            A3D_SetSpin(gPlace[PLACE_WALK][E_PLACE_OBJECT], 0.0, 0.0, 40.0);
            printf("[joints] the gate closed to %.3f", Angle(PLACE_GATE));
            Check(Near(Angle(PLACE_GATE), 0.0, 0.1), "the gate closed by itself");
            A3D_LockHinge(gPlace[PLACE_GATE][E_PLACE_JOINT]);
            A3D_ApplyImpulse(gPlace[PLACE_GATE][E_PLACE_OBJECT], 0.0, 200.0, 0.0);

            Check(gPlace[PLACE_WINCH][E_PLACE_MOVED] && Near(Height(PLACE_WINCH), BASE_Z - 1.0, 0.02), "the winch arrives");
            Check(A3D_SetRopeLength(gPlace[PLACE_WINCH][E_PLACE_JOINT], 2.0) == 0 && A3D_GetRopeLength(gPlace[PLACE_WINCH][E_PLACE_JOINT]) == 2.0, "a rope takes a length at once");

            return 1000.0;
        }
        case 5: {
            Check(Near(Angle(PLACE_GATE), 0.0, 0.6), "a locked gate stays closed");
            Check(Near(Height(PLACE_WORLD), BASE_Z - 2.2, 0.02), "a rope holds what is in its world");
            A3D_LockHinge(gPlace[PLACE_GATE][E_PLACE_JOINT], false);
            A3D_SetHingePull(gPlace[PLACE_GATE][E_PLACE_JOINT], 0.0, 0.0);
            A3D_SetDamping(gPlace[PLACE_GATE][E_PLACE_OBJECT], 0.0, 0.0);
            A3D_SetVelocity(gPlace[PLACE_GATE][E_PLACE_OBJECT], 3.0, 2.0, 0.0);
            A3D_GetSpin(gPlace[PLACE_GATE][E_PLACE_OBJECT], x, y, z);
            Check(Near(z, 2.0 * RADIAN, 2.0), "a hinge takes the part of a speed that turns it");

            printf("[joints] a chain of %.3f and %.3f metres", BASE_Z - Height(PLACE_CHAIN), Between(PLACE_LOWER, PLACE_CHAIN));
            Check(Near(Between(PLACE_LOWER, PLACE_CHAIN), 1.5, 0.02), "an object holds another by a rope");
            Check(Near(Away(PLACE_LAMP, PlaceX(PLACE_LAMP), BASE_Y + 8.0, BASE_Z - 0.1), 0.4, 0.01), "a lamp goes where its platform goes");

            Check(Away(PLACE_VEHICLE, PlaceX(PLACE_VEHICLE), BASE_Y, BASE_Z - 1.0) < 3.02, "a vehicle holds its load");
            SetVehiclePos(gVehicle, PlaceX(PLACE_VEHICLE), BASE_Y + 50.0, BASE_Z);
            A3D_SetWorld(gPlace[PLACE_WORLD][E_PLACE_OBJECT], 7);

            return 1000.0;
        }
        case 6: {
            printf("[joints] the gate stops at %.2f", Angle(PLACE_GATE));
            Check(Near(Angle(PLACE_GATE), 90.0, 0.2), "a gate stops at its limit");
            Check(Near(Height(PLACE_WINCH), BASE_Z - 2.0, 0.05), "a load falls to the new length");
            Check(Away(PLACE_VEHICLE, PlaceX(PLACE_VEHICLE), BASE_Y + 50.0, BASE_Z - 1.0) < 3.02, "a load goes where its vehicle is put");

            GetPlayerPos(gHolder, x, y, z);
            printf("[joints] the load is %.3f from the player who holds it", Away(PLACE_PLAYER, x, y, z));
            Check(y > BASE_Y + 10.0 && Away(PLACE_PLAYER, x, y, z) < 2.05, "a load goes where its player goes");

            Check(A3D_IsValidJoint(gPlace[PLACE_WORLD][E_PLACE_JOINT]) && Near(Height(PLACE_WORLD), BASE_Z - 2.7, 0.02), "a rope lets go of what leaves its world");
            A3D_SetWorld(gPlace[PLACE_WORLD][E_PLACE_OBJECT], 3);

            A3D_SetRotation(gPlace[PLACE_GATE][E_PLACE_OBJECT], 0.0, 0.0, 0.0);
            A3D_SetPosition(gPlace[PLACE_GATE][E_PLACE_OBJECT], PlaceX(PLACE_GATE) + 1.0, BASE_Y + 5.0, BASE_Z);
            Check(Near(Angle(PLACE_GATE), 0.0, 0.01), "a gate put elsewhere hangs there closed");
            A3D_TurnHinge(gPlace[PLACE_GATE][E_PLACE_JOINT], -90.0, 180.0);

            A3D_SetPosition(gPlace[PLACE_CHAIN][E_PLACE_OBJECT], PlaceX(PLACE_CHAIN), BASE_Y + 0.5, Height(PLACE_CHAIN));
            Check(Near(Between(PLACE_LOWER, PLACE_CHAIN), 1.5, 0.02), "what hangs on an object goes along when it is put elsewhere");

            return 1000.0;
        }
        case 7: {
            printf("[joints] the door was at most %.2f degrees from the rule of the game", gWorst);
            Check(gWorst < 1.5, "a door follows the rule of the game");
            Check(A3D_GetMass(gPlace[PLACE_DOOR][E_PLACE_OBJECT]) < 10.0, "a door weighs what the doors of the game do");
            Check(A3D_DestroyJoint(gPlace[PLACE_DOOR][E_PLACE_JOINT]) && A3D_GetMass(gPlace[PLACE_DOOR][E_PLACE_OBJECT]) == DOOR_MASS, "off its hinges it weighs what it did");
            Check(Away(PLACE_GATE, PlaceX(PLACE_GATE), BASE_Y + 4.0, BASE_Z) < 0.02, "a gate turns about where it was put");
            Check(Near(Height(PLACE_WORLD), BASE_Z - 2.2, 0.02), "a rope takes back what comes back to its world");
            Check(gSent && Near(Angle(PLACE_WALK), 0.0, 0.6) && !IsObjectMoving(A3D_GetObjectID(gPlace[PLACE_WALK][E_PLACE_OBJECT])), "a door the script turned is sent until it is closed");
            A3D_SetSpin(gPlace[PLACE_WALK][E_PLACE_OBJECT], 0.0, 0.0, 240.0);

            DestroyVehicle(gVehicle);
            NPC_Destroy(gHolder);
            A3D_DestroyObject(gPlace[PLACE_CHAIN][E_PLACE_OBJECT]);

            return 6000.0;
        }
    }

    new const
        Float:bar = 2000.0 * PI * floatsqroot((1.0 / 12.0 + 0.04 / 12.0 + 0.25) / (GRAVITY * 0.5)),
        Float:load = 2000.0 * PI * floatsqroot(5.0 / GRAVITY)
    ;

    Check(Height(PLACE_DOOR) < BASE_Z - 5.0, "off its hinges a door falls");
    printf("[joints] a door the script turned twice was shown at most %.1f degrees away", gApart);
    Check(gApart < 10.0, "a door the script turns again is shown as it turns");
    Check(!A3D_IsValidJoint(gPlace[PLACE_VEHICLE][E_PLACE_JOINT]), "a rope goes with its vehicle");
    Check(!A3D_IsValidJoint(gPlace[PLACE_PLAYER][E_PLACE_JOINT]), "a rope goes with its player");
    Check(!A3D_IsValidJoint(gPlace[PLACE_CHAIN][E_PLACE_JOINT]) && !A3D_IsValidJoint(gPlace[PLACE_LOWER][E_PLACE_JOINT]), "both ropes of an object go with it");
    printf("[joints] the bar swings in %.1f ms, %.1f on paper, the load in %.1f, %.1f on paper, at most %.4f metres away", Period(gBar), bar, Period(gLoad), load, gLongest);
    Check(Near(Period(gBar), bar, bar * 0.01), "a bar on a hinge swings as on paper");
    Check(Near(Period(gLoad), load, load * 0.01), "a load on a rope swings as on paper");
    Check(gLongest < 5.02, "a rope keeps its length");
    Check(gRounds > 10, "a hinge without limits comes round");

    new
        Float:partnerY,
        Float:spin,
        Float:partnerSpin
    ;

    A3D_GetPosition(gFlyer, x, y, z);
    printf("[joints] the clock is %.1f ms off after %.1f, the gate that is carried %.2f mm", gClock - 100.0 * y, gClock, 1000.0 * gGap);
    Check(Near(gClock, 100.0 * y, gClock * 0.001), "a hinge that turns freely keeps its speed");
    Check(gGap < 0.002, "a gate stays on a platform that rises and turns");

    A3D_GetPosition(gPartner, x, partnerY, z);
    A3D_GetPosition(gPlace[PLACE_PAIR][E_PLACE_OBJECT], x, y, z);
    A3D_GetSpin(gPartner, x, z, partnerSpin);
    A3D_GetSpin(gPlace[PLACE_PAIR][E_PLACE_OBJECT], x, z, spin);
    Check(Near((20.0 * partnerY + 10.0 * y) / 30.0, 20.0 * PI / 30.0 * gClock / 1000.0, 0.2), "two loose boxes on a hinge fly on as one");
    Check(floatabs(spin - partnerSpin) <= 360.0, "they turn no faster by themselves");
    printf("[joints] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");

    return 1000000.0;
}

forward @Joints_Watch();
public @Joints_Watch() {
    new const
        Float:round = Angle(PLACE_CLOCK),
        Float:before = gClock
    ;

    if (round == gRound) {
        return;
    }

    if (gRound > 90.0 && round < -90.0) {
        ++gRounds;
    }

    gRound = round;
    gClock = (float(gRounds) * 360.0 + round) / 0.36;

    while (gGameTime < gClock) {
        gGameTime += 20.0;
        GameFrame();
    }

    for (new i; i != sizeof (gDeepest); ++i) {
        gDeepest[i] = Most(gDeepest[i], Angle(PLACE_PRESSED + i));
    }

    if (gStep < 8) {
        gWorst = Most(gWorst, floatabs(Angle(PLACE_DOOR) - GameAngle(1.0 - (gGameTime - gClock) / 20.0) * RADIAN));
        gWidest = Most(gWidest, floatabs(Angle(PLACE_WALK)));
        gSent |= IsObjectMoving(A3D_GetObjectID(gPlace[PLACE_WALK][E_PLACE_OBJECT]));
    }

    new
        Float:x,
        Float:y,
        Float:z
    ;

    if (gStep > 4) {
        GetObjectRot(A3D_GetObjectID(gPlace[PLACE_WALK][E_PLACE_OBJECT]), x, y, z);
        gApart = Most(gApart, 2.0 * RADIAN * floatabs(floatsin(0.5 * (z - Angle(PLACE_WALK)), degrees)));
    }

    new const
        objectid = A3D_GetObjectID(gPlace[PLACE_PUSHED][E_PLACE_OBJECT])
    ;

    if (IsObjectMoving(objectid)) {
        GetObjectMovingTargetPos(objectid, x, y, z);
        gPulled = Most(gPulled, VectorSize(x - PlaceX(PLACE_PUSHED), y - BASE_Y, 0.0));
    }

    A3D_GetPosition(gPlace[PLACE_LOAD][E_PLACE_OBJECT], x, y, z);
    Follow(gLoad, x - PlaceX(PLACE_LOAD), gClock - before);
    Follow(gBar, Angle(PLACE_BAR) - 10.0, gClock - before);
    gGap = Most(gGap, Gap(gTable, 2.0, PLACE_TABLE, -1.0));
    gLongest = Most(gLongest, Away(PLACE_LOAD, PlaceX(PLACE_LOAD), BASE_Y, BASE_Z));

    if (gClock >= gDue) {
        gDue = gClock + Step();
    }
}
