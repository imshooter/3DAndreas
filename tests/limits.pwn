#include <open.mp>
#include <omp_npc>
#include <3DAndreas>

/**
 * Numbers at the ends of what a script may give: each is refused or held to a bound, no call takes
 * long, and the boxes around stay where rays find them. A car, an actor and a bot sent to no place at
 * all hide nothing from rays, and a car said to go faster than anything is met where it stands.
 */

#define ROW_X (1700.0)
#define ROW_Y (-2450.0)
#define BOXES (12)
#define BESIDE (6.0)
#define CAR_X (ROW_X + 3.0)
#define ACTOR_X (ROW_X + 7.0)
#define BOT_X (ROW_X + 11.0)
#define CRATE (1220)
#define LONGEST_CALL (250)
#define FARTHEST (1000000.0)

/**
 * The Pawn compiler of Linux reads an exponent wrong, 1.0e5 as 10000.0, so no number here has one.
 */
new const
    Float:gNone = Float:0x7FC00000,
    Float:gEndless = Float:0x7F800000,
    Float:gHuge = Float:0x7F61B1E6,
    Float:gAlmostNoMass = Float:0x000AE398,
    Float:gAlmostNoSize = Float:0x1E3CE508
;

new const Float:gBorders[] = { -3072.0, -3071.9999, 3071.9995, 3071.9997, 3071.99975, 3071.9999, 3072.0 };

/**
 * Places the map covers, dry under the level of the sea.
 */
new const Float:gCellars[][3] = {
    { -2687.0, -1007.0, -9.72 },
    { -1377.0, -1687.0, -14.85 },
    { -887.0, -287.0, -28.53 }
};

static
    gChecks,
    gFailures,
    gStep,
    Float:gGround,
    Physic:gBoxes[BOXES],
    Physic:gFar[2],
    Physic:gLight,
    Physic:gSheet,
    Physic:gWall,
    gCar,
    gActor,
    gBot
;

main() {}

static Check(bool:ok, const what[]) {
    ++gChecks;
    if (!ok) ++gFailures;
    printf("[limits] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

static Quick(start, const what[]) {
    new const took = GetTickCount() - start;
    if (took > LONGEST_CALL) printf("[limits] it took %i ms", took);
    Check(took <= LONGEST_CALL, what);
}

static bool:Finite(Float:value) {
    return (_:value & 0x7F800000) != 0x7F800000;
}

static bool:Met(Float:x, Float:y, A3D_COLLIDE:flags) {
    new Float:hitX, Float:hitY, Float:hitZ;
    return A3D_RayCast(x, y, gGround + 6.0, x, y, gGround - 1.0, hitX, hitY, hitZ, .flags = flags);
}

static bool:BoxesMet() {
    new A3D_HIT:types[BOXES + 4], hitids[BOXES + 4];
    for (new i; i != BOXES; ++i) {
        if (!Met(ROW_X + float(i), ROW_Y, A3D_COLLIDE_OBJECTS)) return false;
    }
    return Met(ROW_X, ROW_Y + 20.0, A3D_COLLIDE_MAP)
        && A3D_OverlapSphere(ROW_X + 5.5, ROW_Y, gGround, 8.0, types, hitids, .flags = A3D_COLLIDE_OBJECTS) == BOXES;
}

static Place(Float:x, Float:y, Float:z) {
    SetVehiclePos(gCar, x, y, z);
    SetActorPos(gActor, x, y, z);
    NPC_SetPos(gBot, x, y, z);
}

static PlaceBeside() {
    SetVehiclePos(gCar, CAR_X, ROW_Y + BESIDE, gGround + 0.75);
    SetActorPos(gActor, ACTOR_X, ROW_Y + BESIDE, gGround + 1.0);
    NPC_SetPos(gBot, BOT_X, ROW_Y + BESIDE, gGround + 1.0);
}

static Refusals() {
    new A3D_HIT:types[8], hitids[8];
    new const Float:x = ROW_X, Float:y = ROW_Y, Float:z = gGround;

    Check(!A3D_SetFriction(gBoxes[0], -1.0), "a friction under zero is refused");
    Check(!A3D_SetBounce(gBoxes[0], -1.0), "a bounce under zero is refused");
    Check(!A3D_SetDamping(gBoxes[0], -1.0, 0.0) && !A3D_SetDamping(gBoxes[0], 0.0, -1.0), "a damping under zero is refused");
    Check(!A3D_OverlapSphere(x, y, z, gEndless, types, hitids) && !A3D_OverlapSphere(x, y, z, gNone, types, hitids), "a sphere without a size overlaps nothing");
    Check(!A3D_OverlapBox(1.0, 1.0, 1.0, x, y, z, gEndless, 0.0, 0.0, types, hitids), "a box turned by no number overlaps nothing");
    Check(!A3D_OverlapModel(CRATE, x, y, z, 0.0, gNone, 0.0, types, hitids) && !A3D_IsModelColliding(CRATE, x, y, z, gNone), "nor does a model");
    Check(A3D_CreateSphere(-1, 100000.0, x, y, z) == INVALID_PHYSIC_ID && A3D_CreateStaticBox(1.0, 100000.0, 1.0, x, y, z) == INVALID_PHYSIC_ID, "a body wider than ten kilometres is refused");
    Check(A3D_CreateSphere(-1, 1.0, FARTHEST * 2.0, y, z) == INVALID_PHYSIC_ID && !A3D_SetPosition(gBoxes[0], x, -FARTHEST * 2.0, z) && !A3D_MoveObject(gWall, x, y, FARTHEST * 2.0, 1.0), "a place past a thousand kilometres is refused");
    Check(!A3D_CreateExplosion(x, y, z, 5.0, gHuge), "an explosion of more force than a light body can take pushes nothing");
    Check(A3D_MoveObject(gWall, ROW_X + 1000.0, ROW_Y - 20.0, gGround, 0.0001) == cellmax, "a move of months takes the most a cell holds");
    A3D_StopObject(gWall);
}

static LongCalls() {
    new Float:x, Float:y, Float:z, A3D_HIT:types[8], hitids[8];

    new start = GetTickCount();
    A3D_PredictTrajectory(ROW_X, ROW_Y, 900.0, 1.0, 0.0, 0.0, x, y, z, .gravity = 0.0, .duration = gEndless);
    Quick(start, "an endless flight is followed for ten minutes at most");

    start = GetTickCount();
    new const bool:walks = A3D_GetNearestWalkPoint(ROW_X, ROW_Y, gGround, x, y, z, gEndless);
    Quick(start, "the nearest walk point in an endless reach");
    Check(walks && VectorSize(x - ROW_X, y - ROW_Y, z - gGround) < 50.0, "it is one nearby");
    Check(!A3D_GetNearestWalkPoint(gNone, ROW_Y, gGround, x, y, z), "none is near no place");

    start = GetTickCount();
    new const Float:reach = 100000.0;
    Check(A3D_OverlapSphere(ROW_X, ROW_Y, gGround, reach, types, hitids) == sizeof (hitids), "a sphere over the whole map fills the array");
    Quick(start, "and stops there");

    start = GetTickCount();
    Check(A3D_FindGround(ROW_X, ROW_Y, gGround + 20.0, z, .depth = gEndless) && floatabs(z - gGround) < 0.05, "the ground is found in an endless depth");
    Check(A3D_FindWalkNode(ROW_X, ROW_Y, gGround, gEndless) == A3D_FindWalkNode(ROW_X, ROW_Y, gGround, 5000.0), "the nearest walk node is the same in an endless reach");
    Quick(start, "both at once");

    new const DiscTable:table = A3D_CreateDiscTable();
    A3D_AddDisc(table, 0.0, 0.0, 0.03, 0.9);
    start = GetTickCount();
    Check(A3D_RunDiscTable(table, 0, 1.0, 0.0, .steps = cellmax) > 0, "a run may ask for every step there is");
    Quick(start, "and keeps what it needs");
    A3D_DestroyDiscTable(table);
}

static Borders() {
    new Float:z;
    for (new i; i != sizeof (gBorders); ++i) {
        A3D_FindGround(gBorders[i], ROW_Y, 100.0, z);
        A3D_FindGround(ROW_X, gBorders[i], 100.0, z);
        A3D_FindGround(gBorders[i], gBorders[i], 100.0, z);
    }
    Check(true, "the ground is looked for at the borders of the map");
}

static Cellars() {
    new wet;
    for (new i; i != sizeof (gCellars); ++i) {
        new Float:z, A3D_FIT:result;
        A3D_FitVehicle(411, gCellars[i][0], gCellars[i][1], gCellars[i][2] + 0.5, 0.0, z, .result = result);
        if (result == A3D_FIT_WATER) ++wet;
    }
    Check(!wet, "a dry place of the map under the level of the sea is no water");
}

public OnGameModeInit() {
    A3D_FindGround(ROW_X, ROW_Y, 30.0, gGround);
    for (new i; i != BOXES; ++i) {
        gBoxes[i] = A3D_CreateBox(-1, 0.6, 0.6, 0.6, ROW_X + float(i), ROW_Y, gGround + 0.3, 0.0, 0.0, 0.0, 1.0, 0);
    }
    for (new i; i != sizeof (gFar); ++i) {
        gFar[i] = A3D_CreateSphere(-1, 2.0, FARTHEST, -FARTHEST, FARTHEST - float(i), 1.0, 0);
    }
    gLight = A3D_CreateSphere(-1, 0.3, ROW_X, ROW_Y + 40.0, gGround + 2.0, gAlmostNoMass, 0);
    gSheet = A3D_CreateBox(-1, 3.0, 2.0, gAlmostNoSize, ROW_X + 10.0, ROW_Y - 40.0, gGround + 3.0, 20.0, 30.0, 0.0, 1.0, 0);
    A3D_CreateStaticCylinder(1.0, 1.0, ROW_X + 10.0, ROW_Y - 40.0, gGround + 0.5);
    gWall = A3D_CreateStaticBox(1.0, 1.0, 1.0, ROW_X, ROW_Y - 20.0, gGround);
    gCar = CreateVehicle(411, CAR_X, ROW_Y + BESIDE, gGround + 0.75, 0.0, -1, -1, 600);
    gActor = CreateActor(0, ACTOR_X, ROW_Y + BESIDE, gGround + 1.0, 0.0);
    gBot = NPC_Create("Bot");
    NPC_Spawn(gBot);
    SetTimer("@Limits_Step", 500, true);
    return 1;
}

forward @Limits_Step();
public @Limits_Step() {
    switch (++gStep) {
        case 2: {
            PlaceBeside();
        }
        case 4: {
            Refusals();
            LongCalls();
            Check(BoxesMet(), "rays and an overlap find every box after that");
            Check(Met(CAR_X, ROW_Y + BESIDE, A3D_COLLIDE_VEHICLES) && Met(ACTOR_X, ROW_Y + BESIDE, A3D_COLLIDE_ACTORS) && Met(BOT_X, ROW_Y + BESIDE, A3D_COLLIDE_PLAYERS), "rays meet the car, the actor and the bot");
            Place(gEndless, gEndless, gEndless);
        }
        case 5: {
            Check(BoxesMet(), "rays and an overlap find every box with the three at an endless place");
            Place(gNone, gNone, gNone);
        }
        case 6: {
            Check(BoxesMet(), "and at no place");
            Place(gHuge, gHuge, gHuge);
        }
        case 7: {
            Check(BoxesMet(), "and at the last place a number holds");
            PlaceBeside();
        }
        case 9: {
            Check(Met(CAR_X, ROW_Y + BESIDE, A3D_COLLIDE_VEHICLES) && Met(ACTOR_X, ROW_Y + BESIDE, A3D_COLLIDE_ACTORS) && Met(BOT_X, ROW_Y + BESIDE, A3D_COLLIDE_PLAYERS), "rays meet the three again once they are back");
            SetVehiclePos(gCar, CAR_X + 0.5, ROW_Y + BESIDE, gGround + 0.75);
            SetVehicleVelocity(gCar, 10000000000.0, 0.0, 0.0);
        }
        case 10: {
            Check(Met(CAR_X + 0.5, ROW_Y + BESIDE, A3D_COLLIDE_VEHICLES), "a car said to go at an absurd speed is met where it stands");
            SetVehicleVelocity(gCar, 0.0, 0.0, 0.0);

            new active, updates, Float:milliseconds;
            A3D_GetStats(active, updates, milliseconds);
            Check(active >= 0, "no fewer than zero bodies are awake");

            A3D_SetGravity(gBoxes[1], -2.0);
            A3D_SetPlanar(gBoxes[3]);
            A3D_SetFriction(gBoxes[5], 0.0);
            Check(A3D_IsMoving(gBoxes[1]) && A3D_IsMoving(gBoxes[3]) && A3D_IsMoving(gBoxes[5]), "gravity, planar and friction wake a resting box");
            Check(!A3D_IsMoving(gBoxes[8]), "and leave another asleep");
        }
        case 14: {
            new Float:x, Float:y, Float:z;
            A3D_GetPosition(gBoxes[1], x, y, z);
            Check(z > gGround + 1.0, "a resting box given a gravity upwards rises");
            A3D_GetPosition(gLight, x, y, z);
            Check(Finite(x) && Finite(y) && Finite(z) && VectorSize(x - ROW_X, y - ROW_Y - 40.0, z - gGround - 0.3) < 2.0, "a ball of almost no mass rests on the ground");
            A3D_GetPosition(gSheet, x, y, z);
            Check(Finite(x) && Finite(y) && Finite(z) && VectorSize(x - ROW_X - 10.0, y - ROW_Y + 40.0, z - gGround - 1.0) < 4.0, "a sheet of no thickness rests on a cylinder or beside it");
            A3D_GetPosition(gFar[0], x, y, z);
            new Float:otherX, Float:otherY, Float:otherZ;
            A3D_GetPosition(gFar[1], otherX, otherY, otherZ);
            Check(Finite(x + y + z) && Finite(otherX + otherY + otherZ) && z < FARTHEST - 100.0, "two balls in one place a thousand kilometres away fall like any other");
            Borders();
            Cellars();
            printf("[limits] DONE checks %i failures %i", gChecks, gFailures);
            SendRconCommand("exit");
        }
    }
}
