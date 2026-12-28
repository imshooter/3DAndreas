#include <open.mp>
#include <3DAndreas>

/**
 * How things turn: A3D_SetSpin and A3D_GetSpin by the axes of the map, the spin and the speed
 * A3D_ApplyImpulseAt gives by the inertia of a box and A3D_CreateExplosion by the rule of the game,
 * A3D_GetMass, how fast a small ball rolls, a plank that tumbles, and that no move sent to the players
 * turns an object the wrong way round.
 */

#define SKY_X (5000.0)
#define SKY_Y (5000.0)
#define SKY_Z (400.0)
#define INFINITE (Float:0x7F800000)
#define NOT_A_NUMBER (Float:0x7FC00000)
#define HUGE (Float:0x7E967699)
#define RADIAN (57.2957795)

enum E_WATCHED {
    Physic:E_WATCHED_BODY,
    Float:E_WATCHED_SPIN,
    Float:E_WATCHED_TARGET,
    Float:E_WATCHED_TURNED,
    E_WATCHED_MOVES,
    E_WATCHED_WRONG
};

static
    gWatched[5][E_WATCHED],
    Physic:gTurning[3],
    Physic:gBall,
    Physic:gPlank,
    Physic:gRoller,
    bool:gTooManyLaps,
    bool:gFlipped,
    gStarted,
    gChecks,
    gFailures
;

static stock Check(bool:ok, const what[]) {
    gChecks += 1;

    if (!ok) {
        gFailures += 1;
    }

    printf("[spin] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

static stock bool:Near(Float:value, Float:wanted, Float:most) {
    return floatabs(value - wanted) <= most;
}

static stock bool:SpinsAt(Physic:physicid, Float:x, Float:y, Float:z, Float:most) {
    new
        Float:sx,
        Float:sy,
        Float:sz
    ;

    A3D_GetSpin(physicid, sx, sy, sz);

    if (Near(sx, x, most) && Near(sy, y, most) && Near(sz, z, most)) {
        return true;
    }

    printf("[spin]      turns at %.2f %.2f %.2f, not %.2f %.2f %.2f", sx, sy, sz, x, y, z);

    return false;
}

static stock bool:MovesAt(Physic:physicid, Float:x, Float:y, Float:z) {
    new
        Float:vx,
        Float:vy,
        Float:vz
    ;

    A3D_GetVelocity(physicid, vx, vy, vz);

    return Near(vx, x, 0.001) && Near(vy, y, 0.001) && Near(vz, z, 0.001);
}

static stock Physic:Hang(Float:sizeX, Float:sizeY, Float:sizeZ, Float:along, Float:mass, modelid = -1) {
    new const
        Physic:physicid = A3D_CreateBox(modelid, sizeX, sizeY, sizeZ, SKY_X + along, SKY_Y, SKY_Z, 0.0, 0.0, 0.0, mass)
    ;

    A3D_SetGravity(physicid, 0.0);
    A3D_SetDamping(physicid, 0.0, 0.0);

    return physicid;
}

static stock CheckImpulses() {
    new
        Physic:box = Hang(1.0, 0.6, 0.4, 0.0, 12.0),
        Physic:turned = Hang(1.0, 0.6, 0.4, 5.0, 12.0),
        Physic:pushed = Hang(1.0, 0.6, 0.4, 10.0, 12.0),
        Float:pointX,
        Float:pointY,
        Float:pointZ,
        Float:pushX,
        Float:pushY,
        Float:pushZ,
        Float:spinX,
        Float:spinY,
        Float:spinZ
    ;

    // m/12 (b2 + c2) of a box: 0.52, 1.16 and 1.36 kg m2, turned by the arm across the impulse
    Check(A3D_ApplyImpulseAt(box, 0.0, 24.0, 0.0, SKY_X + 0.5, SKY_Y - 0.3, SKY_Z + 0.2), "a corner is pushed");
    Check(MovesAt(box, 0.0, 2.0, 0.0), "a push at a corner moves the box as one at its centre");
    Check(SpinsAt(box, -4.8 / 0.52 * RADIAN, 0.0, 12.0 / 1.36 * RADIAN, 0.5), "and turns it by its inertia");

    A3D_SetRotation(turned, 30.0, 40.0, 50.0);
    A3D_GetOffsetPosition(SKY_X + 5.0, SKY_Y, SKY_Z, 30.0, 40.0, 50.0, 0.5, -0.3, 0.2, pointX, pointY, pointZ);
    A3D_GetOffsetPosition(0.0, 0.0, 0.0, 30.0, 40.0, 50.0, 0.0, 24.0, 0.0, pushX, pushY, pushZ);
    A3D_GetOffsetPosition(0.0, 0.0, 0.0, 30.0, 40.0, 50.0, -4.8 / 0.52 * RADIAN, 0.0, 12.0 / 1.36 * RADIAN, spinX, spinY, spinZ);
    A3D_ApplyImpulseAt(turned, pushX, pushY, pushZ, pointX, pointY, pointZ);
    Check(SpinsAt(turned, spinX, spinY, spinZ, 0.5), "the same push on the box turned another way turns it the same way by its own axes");

    A3D_ApplyImpulseAt(pushed, 6.0, 0.0, 12.0, SKY_X + 10.0, SKY_Y, SKY_Z);
    Check(MovesAt(pushed, 0.5, 0.0, 1.0) && SpinsAt(pushed, 0.0, 0.0, 0.0, 0.01), "a push at the centre does not turn it");
    A3D_SetVelocity(pushed, 0.0, 0.0, 0.0);
    A3D_ApplyImpulseAt(pushed, 0.0, 12.0, 0.0, SKY_X + 10.5, SKY_Y, SKY_Z);
    A3D_ApplyImpulseAt(pushed, 0.0, -12.0, 0.0, SKY_X + 9.5, SKY_Y, SKY_Z);
    Check(MovesAt(pushed, 0.0, 0.0, 0.0) && SpinsAt(pushed, 0.0, 0.0, 12.0 / 1.36 * RADIAN, 0.5), "two opposite pushes at its ends turn it on the spot");

    Check(!A3D_ApplyImpulseAt(pushed, NOT_A_NUMBER, 0.0, 0.0, SKY_X, SKY_Y, SKY_Z), "an impulse that is no number is refused");
    Check(!A3D_ApplyImpulseAt(pushed, 0.0, INFINITE, 0.0, SKY_X, SKY_Y, SKY_Z), "an endless impulse is refused");
    Check(!A3D_ApplyImpulseAt(pushed, 0.0, 1.0, 0.0, SKY_X, NOT_A_NUMBER, SKY_Z), "a point that is no place is refused");
    Check(!A3D_ApplyImpulseAt(pushed, 0.0, HUGE, 0.0, 900000.0, SKY_Y, SKY_Z), "a push that would turn it past every number is refused");
    Check(SpinsAt(pushed, 0.0, 0.0, 12.0 / 1.36 * RADIAN, 0.5), "what is refused changes nothing");

    A3D_DestroyObject(box);
    A3D_DestroyObject(turned);
    A3D_DestroyObject(pushed);
}

static stock CheckExplosions() {
    new const
        Physic:box = Hang(0.6, 0.6, 0.6, 0.0, 10.0),
        Physic:container = Hang(2.4, 12.0, 2.6, 20.0, 1000.0)
    ;

    // half of the force 2 of 4 metres away, on 10 kg, and half of the reach of 0.52 metres of the box
    Check(A3D_CreateExplosion(SKY_X - 2.0, SKY_Y, SKY_Z, 4.0, 100.0) == 1, "an explosion throws the box in its reach");
    Check(MovesAt(box, 5.0, 0.0, 0.0), "away from it, at what its mass takes");
    Check(SpinsAt(box, 0.0, 5.0 * 0.2598 * RADIAN, 0.0, 0.1), "with its top first, as in the game");

    A3D_SetVelocity(box, 0.0, 0.0, 0.0);
    A3D_SetSpin(box, 0.0, 0.0, 0.0);
    A3D_CreateExplosion(SKY_X, SKY_Y, SKY_Z - 2.0, 4.0, 100.0);
    Check(MovesAt(box, 0.0, 0.0, 5.0) && SpinsAt(box, 0.0, 0.0, 0.0, 0.01), "one right below it throws it up without a turn");

    // a reach of 6.25 metres, and the inertia of its length, 12.56 metres squared a kilogram
    A3D_CreateExplosion(SKY_X + 20.0, SKY_Y - 8.0, SKY_Z, 16.0, 4000.0);
    Check(MovesAt(container, 0.0, 2.0, 0.0) && SpinsAt(container, -2.0 * 3.127 / 12.56 * RADIAN, 0.0, 0.0, 0.1), "a container turns only as fast as its length lets it");

    A3D_DestroyObject(box);
    A3D_DestroyObject(container);
}

static stock CheckSpins() {
    new
        Physic:box = Hang(0.6, 0.6, 0.6, 0.0, 10.0),
        Physic:plank = Hang(3.0, 0.2, 0.06, 5.0, 6.0),
        Physic:marble = A3D_CreateSphere(-1, 0.04, SKY_X + 10.0, SKY_Y, SKY_Z, 0.17),
        Physic:wall = A3D_CreateStaticBox(1.0, 1.0, 1.0, SKY_X, SKY_Y + 20.0, SKY_Z),
        Physic:zone = A3D_CreateZoneSphere(1.0, SKY_X, SKY_Y + 40.0, SKY_Z),
        Float:sx,
        Float:sy,
        Float:sz
    ;

    Check(A3D_SetSpin(box, 100.0, -200.0, 300.0) && SpinsAt(box, 100.0, -200.0, 300.0, 0.01), "a spin reads as it was set");
    A3D_SetRotation(box, 30.0, 40.0, 50.0);
    Check(SpinsAt(box, 100.0, -200.0, 300.0, 0.01), "by the axes of the map, however the object faces");

    A3D_SetSpin(box, 0.0, 0.0, 100000.0);
    Check(SpinsAt(box, 0.0, 0.0, 50.0 / 0.5196 * RADIAN, 10.0), "the far corner of a box goes no faster than 50 m/s");
    A3D_SetSpin(plank, 0.0, 0.0, 100000.0);
    Check(SpinsAt(plank, 0.0, 0.0, 2700.0, 1.0), "a long plank still turns at up to 2700 degrees a second");
    A3D_SetSpin(marble, 0.0, 30000.0, 0.0);
    Check(SpinsAt(marble, 0.0, 30000.0, 0.0, 5.0), "a marble turns as fast as it rolls at 20 m/s");

    Check(!A3D_SetSpin(wall, 1.0, 1.0, 1.0) && !A3D_GetSpin(wall, sx, sy, sz), "a static object has no spin");
    Check(!A3D_SetSpin(zone, 1.0, 1.0, 1.0) && !A3D_ApplyImpulseAt(zone, 1.0, 1.0, 1.0, SKY_X, SKY_Y, SKY_Z), "nor has a zone");
    Check(!A3D_SetSpin(INVALID_PHYSIC_ID, 1.0, 1.0, 1.0) && !A3D_GetSpin(INVALID_PHYSIC_ID, sx, sy, sz), "nor what is not there");
    Check(!A3D_SetSpin(box, 0.0, NOT_A_NUMBER, 0.0) && !A3D_SetSpin(box, INFINITE, 0.0, 0.0), "a spin that is no number is refused");

    new const
        Physic:light = A3D_CreateBox(-1, 0.5, 0.5, 0.5, SKY_X + 15.0, SKY_Y, SKY_Z, 0.0, 0.0, 0.0, 0.0),
        Physic:barrel = A3D_CreateObject(1225, SKY_X + 20.0, SKY_Y, SKY_Z)
    ;

    Check(Near(A3D_GetMass(box), 10.0, 0.001) && Near(A3D_GetMass(marble), 0.17, 0.0001), "a mass reads as it was given");
    Check(Near(A3D_GetMass(light), 1.0, 0.001), "a box made with no mass weighs 1 kg");
    Check(A3D_GetMass(barrel) > 1.0, "a model made with no mass weighs what the model does");
    Check(A3D_GetMass(wall) == 0.0 && A3D_GetMass(zone) == 0.0 && A3D_GetMass(INVALID_PHYSIC_ID) == 0.0, "what does not move has no mass");

    A3D_DestroyObject(box);
    A3D_DestroyObject(plank);
    A3D_DestroyObject(marble);
    A3D_DestroyObject(wall);
    A3D_DestroyObject(zone);
    A3D_DestroyObject(light);
    A3D_DestroyObject(barrel);
}

/**
 * The object that the moves of a body are of, which is the one that carries what players see.
 */
static stock GetMover(Physic:physicid) {
    new const
        objectid = A3D_GetObjectID(physicid)
    ;

    new
        vehicleid,
        carrierid = INVALID_OBJECT_ID,
        playerid
    ;

    GetObjectAttachedData(objectid, vehicleid, carrierid, playerid);

    return (carrierid == INVALID_OBJECT_ID) ? objectid : carrierid;
}

static stock Watch(slot, Float:along, Float:spin, Float:speed) {
    gWatched[slot][E_WATCHED_BODY]   = Hang(0.6, 0.6, 0.6, along, 10.0, 1271);
    gWatched[slot][E_WATCHED_SPIN]   = spin;
    gWatched[slot][E_WATCHED_TARGET] = 0.0;
    A3D_SetVelocity(gWatched[slot][E_WATCHED_BODY], 0.0, speed, 0.0);
    A3D_SetSpin(gWatched[slot][E_WATCHED_BODY], 0.0, 0.0, spin);
}

/**
 * The game turns an object along the shortest way, so a move that asks for more than half a turn, or
 * for one that way round, shows it turning backwards.
 */
forward @Spin_Watch();
public @Spin_Watch() {
    new
        Float:x,
        Float:y,
        Float:z
    ;

    for (new i = 0; i != sizeof (gWatched); ++i) {
        new const
            objectid = GetMover(gWatched[i][E_WATCHED_BODY])
        ;

        if (!IsObjectMoving(objectid)) {
            continue;
        }

        GetObjectMovingTargetRot(objectid, x, y, z);

        new
            Float:turn = z - gWatched[i][E_WATCHED_TARGET]
        ;

        turn -= 360.0 * floatround(turn / 360.0);

        if (turn == 0.0) {
            continue;
        }

        gWatched[i][E_WATCHED_TARGET] = z;
        gWatched[i][E_WATCHED_TURNED] += turn;
        gWatched[i][E_WATCHED_MOVES] += 1;

        if ((turn > 0.0) != (gWatched[i][E_WATCHED_SPIN] > 0.0)) {
            printf("[spin]      at %.0f degrees a second a move after %i ms turns it %.1f", gWatched[i][E_WATCHED_SPIN], GetTickCount() - gStarted, turn);
            gWatched[i][E_WATCHED_WRONG] += 1;
        }
    }

    new const
        roller = GetMover(gRoller)
    ;

    if (IsObjectMoving(roller)) {
        GetObjectMovingTargetRot(roller, x, y, z);

        if (floatabs(x) > 720.0 || floatabs(y) > 720.0 || floatabs(z) > 720.0) {
            gTooManyLaps = true;
        }
    }

    new
        Float:rx,
        Float:ry,
        Float:rz
    ;

    A3D_GetRotation(gPlank, rx, ry, rz);
    A3D_GetOffsetPosition(0.0, 0.0, 0.0, rx, ry, rz, 0.0, 1.0, 0.0, x, y, z);

    if (y < -0.7) {
        gFlipped = true;
    }
}

forward @Spin_Second();
public @Spin_Second() {
    new
        Float:seconds = float(GetTickCount() - gStarted) * 0.001,
        Float:x[3],
        Float:y[3],
        Float:z[3]
    ;

    for (new i = 0; i != 3; ++i) {
        A3D_GetRotation(gTurning[i], x[i], y[i], z[i]);
    }

    Check(Near(x[0], 40.0 * seconds, 3.0) && Near(y[1], 40.0 * seconds, 3.0) && Near(z[2], 40.0 * seconds, 3.0), "40 degrees a second around an axis is what its angle grows by");
}

forward @Spin_Done();
public @Spin_Done() {
    new
        Float:seconds = float(GetTickCount() - gStarted) * 0.001,
        Float:vx,
        Float:vy,
        Float:vz,
        Float:sx,
        Float:sy,
        Float:sz
    ;

    A3D_GetVelocity(gBall, vx, vy, vz);
    A3D_GetSpin(gBall, sx, sy, sz);
    printf("[spin]      the ball rolls at %.2f m/s and turns at %.2f m/s", vx, sy / RADIAN * 0.04);
    Check(Near(vx, 5.0, 0.15) && Near(sy / RADIAN * 0.04, vx, 0.15), "a small ball sent sliding at 7 m/s rolls at 5");
    Check(gFlipped, "a plank thrown around its middle axis tumbles over");

    for (new i = 0; i != sizeof (gWatched); ++i) {
        printf("[spin]      at %.0f degrees a second: %i moves turned it %.0f degrees in %.1f s, %i the wrong way", gWatched[i][E_WATCHED_SPIN], gWatched[i][E_WATCHED_MOVES], gWatched[i][E_WATCHED_TURNED], seconds, gWatched[i][E_WATCHED_WRONG]);
        Check(gWatched[i][E_WATCHED_WRONG] == 0 && gWatched[i][E_WATCHED_MOVES] > 5, "every move turns an object the way it spins");
        Check(gWatched[i][E_WATCHED_MOVES] < floatround(seconds * 13.0), "with no more than some 12 moves a second");
    }

    // a move ends up to 0.3 s ahead, and the first may only come with the second step
    Check(Near(gWatched[0][E_WATCHED_TURNED], 30.0 * seconds, 15.0), "a slow spin on the spot is shown whole");
    Check(Near(gWatched[1][E_WATCHED_TURNED], 900.0 * seconds, 300.0), "a spin of two and a half turns a second is shown whole");
    Check(!gTooManyLaps, "the laps of what rolls on and on never add up to an angle the server takes for none");
    printf("[spin] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");
}

main() {}

public OnGameModeInit() {
    CheckImpulses();
    CheckExplosions();
    CheckSpins();

    for (new i = 0; i != 3; ++i) {
        gTurning[i] = Hang(0.6, 0.6, 0.6, float(i) * 3.0, 10.0);
        A3D_SetSpin(gTurning[i], i == 0 ? 40.0 : 0.0, i == 1 ? 40.0 : 0.0, i == 2 ? 40.0 : 0.0);
    }

    new const
        Physic:cloth = A3D_CreateStaticBox(60.0, 2.0, 1.0, SKY_X + 28.0, SKY_Y - 20.0, SKY_Z - 0.5)
    ;

    A3D_SetFriction(cloth, 1.0);
    A3D_SetBounce(cloth, 0.0);
    gBall = A3D_CreateSphere(-1, 0.04, SKY_X, SKY_Y - 20.0, SKY_Z + 0.04, 0.17);
    A3D_SetDamping(gBall, 0.0, 0.0);
    A3D_SetVelocity(gBall, 7.0, 0.0, 0.0);

    gPlank = Hang(0.6, 0.3, 0.05, 20.0, 2.0);
    A3D_SetSpin(gPlank, 12.0, 600.0, 0.0);
    gRoller = Hang(0.6, 0.6, 0.6, 25.0, 10.0, 1271);
    A3D_SetSpin(gRoller, -720.0, 5.0, 5.0);

    Watch(0, 30.0, 30.0, 0.0);
    Watch(1, 35.0, 900.0, 0.0);
    Watch(2, 40.0, -900.0, 2.0);
    Watch(3, 45.0, 2700.0, 0.0);
    Watch(4, 50.0, -5000.0, 2.0);

    gStarted = GetTickCount();
    SetTimer("@Spin_Watch", 5, true);
    SetTimer("@Spin_Second", 1000, false);
    SetTimer("@Spin_Done", 5000, false);

    return 1;
}
