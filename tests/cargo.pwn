#include <open.mp>
#include <3DAndreas>

/**
 * What a script does to vehicles and actors beside physics objects: boxes asleep on a car and plates
 * asleep on three actors fall when those go, no car put, turned or driven throws what it touches,
 * and nothing a car or a slab presses on the ground or on a wall goes through it. A car that a
 * script drives by a box and one that respawns far away are met by rays there.
 */

#define ROW_X (1700.0)
#define ROW_Y (-2450.0)
#define APART (14.0)
#define LANES_Y (-2576.0)
#define LANE (6.0)
#define ROOF (0.5)
#define LEGS (3)

enum E_LOAD {
    LOAD_CAR_DESTROYED,
    LOAD_CAR_RESPAWNED,
    LOAD_CAR_MOVED,
    LOAD_CAR_SENT_FAR,
    LOAD_CAR_WORLD,
    LOAD_ACTOR_DESTROYED,
    LOAD_ACTOR_MOVED,
    LOAD_LEFT_ALONE
};

enum E_TOUCH {
    TOUCH_PUT_OVER,
    TOUCH_MADE_OVER,
    TOUCH_PUT_BESIDE,
    TOUCH_WALL_MADE,
    TOUCH_TURNED,
    TOUCH_DRIVEN,
    TOUCH_ON_WALL,
    TOUCH_UNDER_SLAB
};

new const gLoadNames[E_LOAD][] = {
    "on a car destroyed",
    "on a car respawned",
    "on a car moved 3 m",
    "on a car moved 100 m",
    "on a car sent to another world",
    "on actors destroyed",
    "on actors moved 5 m",
    "on a car left alone"
};

new const gTouchNames[E_TOUCH][] = {
    "a car put over a box leaves it there",
    "a car made over a box leaves it there",
    "a car put on the side of a box pushes it out",
    "a wall made over a box pushes it out",
    "a car turned at once does not throw the box at its side",
    "a car a script drives at 15 m/s pushes a box on",
    "a car does not push a box through a wall",
    "a slab that comes down on a box does not press it into the ground"
};

new const Float:gTouchSizes[E_TOUCH] = { 0.4, 0.4, 1.0, 0.4, 0.4, 0.4, 0.6, 1.0 };

static
    gChecks,
    gFailures,
    gStep,
    Float:gGround,
    gLoadCars[E_LOAD],
    gLoadActors[E_LOAD][LEGS],
    Physic:gLoads[E_LOAD],
    Float:gLoadSpeed[E_LOAD],
    gTouchCars[E_TOUCH],
    Physic:gTouched[E_TOUCH],
    Float:gTouchSpeed[E_TOUCH],
    Physic:gSlab,
    gRunner,
    Float:gAhead,
    Float:gDriven
;

main() {}

static Check(bool:ok, const what[]) {
    ++gChecks;
    if (!ok) ++gFailures;
    printf("[cargo] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

static Float:LoadX(E_LOAD:load) {
    return ROW_X + float(_:load) * APART;
}

static Float:LegX(E_LOAD:load, leg) {
    return LoadX(load) + 0.8 * floatsin(120.0 * leg, degrees);
}

static Float:LegY(leg) {
    return ROW_Y + 0.8 * floatcos(120.0 * leg, degrees);
}

static Float:LaneY(E_TOUCH:touch) {
    return LANES_Y - float(_:touch) * LANE;
}

static Raise(&Float:most, Float:value) {
    if (value > most) most = value;
}

static bool:CarMet(vehicleid) {
    new Float:x, Float:y, Float:z, A3D_HIT:type, hitid;
    GetVehiclePos(vehicleid, x, y, z);
    return A3D_RayCast(x, y, z + 20.0, x, y, z - 1.0, x, y, z, type, hitid, _, _, A3D_COLLIDE_VEHICLES) && hitid == vehicleid;
}

static Car(E_TOUCH:touch, Float:x) {
    gTouchCars[touch] = CreateVehicle(411, x, LaneY(touch), gGround + 0.75, 90.0, -1, -1, 600);
}

static PutCar(E_TOUCH:touch, Float:x, Float:aside = 0.0) {
    SetVehiclePos(gTouchCars[touch], x, LaneY(touch) + aside, gGround + 0.75);
}

public OnGameModeInit() {
    A3D_FindGround(ROW_X, ROW_Y, 30.0, gGround);
    for (new E_LOAD:load; load != E_LOAD; ++load) {
        new const Float:x = LoadX(load);
        if (load == LOAD_ACTOR_DESTROYED || load == LOAD_ACTOR_MOVED) {
            for (new i; i != LEGS; ++i) {
                gLoadActors[load][i] = CreateActor(0, LegX(load, i), LegY(i), gGround + 1.0, 0.0);
            }
            gLoads[load] = A3D_CreateBox(-1, 2.4, 2.4, 0.2, x, ROW_Y, gGround + 2.1, 0.0, 0.0, 0.0, 1.0, 0);
            continue;
        }
        gLoadCars[load] = CreateVehicle(411, load == LOAD_CAR_RESPAWNED ? x + 200.0 : x, ROW_Y, gGround + 0.75, 0.0, -1, -1, 600);
        SetVehiclePos(gLoadCars[load], x, ROW_Y, gGround + 0.75);
        gLoads[load] = A3D_CreateBox(-1, 0.4, 0.4, 0.4, x, ROW_Y, gGround + 3.0, 0.0, 0.0, 0.0, 1.0, 0);
    }

    for (new E_TOUCH:touch; touch != E_TOUCH; ++touch) {
        new const Float:size = gTouchSizes[touch];
        gTouched[touch] = A3D_CreateBox(-1, size, size, size, ROW_X, LaneY(touch), gGround + size * 0.5, 0.0, 0.0, 0.0, 1.0, 0);
    }
    Car(TOUCH_PUT_OVER, ROW_X + 12.0);
    Car(TOUCH_PUT_BESIDE, ROW_X + 12.0);
    Car(TOUCH_DRIVEN, ROW_X + 12.0);
    Car(TOUCH_ON_WALL, ROW_X + 12.0);
    Car(TOUCH_TURNED, ROW_X - 1.4);
    A3D_CreateStaticBox(0.5, 6.0, 3.0, ROW_X - 0.55, LaneY(TOUCH_ON_WALL), gGround + 1.5, .worldid = 0);
    gSlab = A3D_CreateStaticBox(3.0, 3.0, 0.5, ROW_X, LaneY(TOUCH_UNDER_SLAB), gGround + 3.0, .worldid = 0);

    gRunner = CreateVehicle(411, ROW_X, ROW_Y - 200.0, gGround + 0.75, 0.0, -1, -1, 600);
    SetVehiclePos(gRunner, ROW_X - 20.0, LANES_Y + 10.0, gGround + 0.75);
    SetTimer("@Cargo_Step", 1000, true);
    SetTimer("@Cargo_Watch", 1, true);
    return 1;
}

forward @Cargo_Watch();
public @Cargo_Watch() {
    for (new E_LOAD:load; gStep >= 5 && load != E_LOAD; ++load) {
        Raise(gLoadSpeed[load], A3D_GetSpeed(gLoads[load]));
    }
    for (new E_TOUCH:touch; gStep >= 5 && touch != E_TOUCH; ++touch) {
        Raise(gTouchSpeed[touch], A3D_GetSpeed(gTouched[touch]));
    }
    if (gStep < 5) {
        gAhead += 0.02;
        SetVehiclePos(gRunner, ROW_X - 20.0 + gAhead, LANES_Y + 10.0, gGround + 0.75);
    }
}

forward @Cargo_Drive();
public @Cargo_Drive() {
    if (gDriven < 12.0) {
        gDriven += 0.75;
        PutCar(TOUCH_DRIVEN, ROW_X + 12.0 - gDriven);
        PutCar(TOUCH_ON_WALL, ROW_X + 12.0 - gDriven * 0.8);
    }
}

static Go() {
    for (new E_LOAD:load; load != E_LOAD; ++load) {
        if (A3D_IsMoving(gLoads[load])) {
            printf("[cargo] the box %s never slept", gLoadNames[load]);
            Check(false, "every box sleeps before");
        }
    }
    DestroyVehicle(gLoadCars[LOAD_CAR_DESTROYED]);
    SetVehicleToRespawn(gLoadCars[LOAD_CAR_RESPAWNED]);
    SetVehiclePos(gLoadCars[LOAD_CAR_MOVED], LoadX(LOAD_CAR_MOVED) + 3.0, ROW_Y, gGround + 0.75);
    SetVehiclePos(gLoadCars[LOAD_CAR_SENT_FAR], LoadX(LOAD_CAR_SENT_FAR), ROW_Y - 100.0, gGround + 0.75);
    SetVehicleVirtualWorld(gLoadCars[LOAD_CAR_WORLD], 5);
    for (new i; i != LEGS; ++i) {
        DestroyActor(gLoadActors[LOAD_ACTOR_DESTROYED][i]);
        SetActorPos(gLoadActors[LOAD_ACTOR_MOVED][i], LegX(LOAD_ACTOR_MOVED, i) + 5.0, LegY(i), gGround + 1.0);
    }

    PutCar(TOUCH_PUT_OVER, ROW_X);
    Car(TOUCH_MADE_OVER, ROW_X);
    PutCar(TOUCH_PUT_BESIDE, ROW_X, 1.2);
    A3D_CreateStaticBox(1.0, 1.0, 1.0, ROW_X + 0.4, LaneY(TOUCH_WALL_MADE), gGround + 0.5, .worldid = 0);
    SetVehicleZAngle(gTouchCars[TOUCH_TURNED], 60.0);
    A3D_MoveObject(gSlab, ROW_X, LaneY(TOUCH_UNDER_SLAB), gGround + 0.45, 1.5);
    SetVehicleToRespawn(gRunner);
    SetTimer("@Cargo_Drive", 50, true);
}

static bool:TouchedWell(E_TOUCH:touch, Float:x, Float:y, Float:z) {
    new const Float:speed = gTouchSpeed[touch], bool:standing = floatabs(z - gTouchSizes[touch] * 0.5) < 0.05;
    switch (touch) {
        case TOUCH_PUT_BESIDE: return standing && -y > 0.2 && speed < 5.0;
        case TOUCH_WALL_MADE: return standing && -x > 0.2 && speed < 5.0;
        case TOUCH_TURNED: return standing && speed < 5.0;
        case TOUCH_DRIVEN: return z > 0.1 && -x > 5.0 && speed > 15.0 && speed < 25.0;
        case TOUCH_ON_WALL: return x > -0.2 && z > 0.2;
        case TOUCH_UNDER_SLAB: return z > 0.45 && VectorSize(x, y, 0.0) < 0.5 && speed < 5.0;
        default: {}
    }
    return standing && VectorSize(x, y, 0.0) < 0.5 && speed < 5.0;
}

static Judge() {
    new line[144], Float:x, Float:y, Float:z;
    for (new E_LOAD:load; load != E_LOAD; ++load) {
        A3D_GetPosition(gLoads[load], x, y, z);
        new const bool:fell = z < gGround + ROOF;
        format(line, sizeof (line), "the box %s lies %.2f above the ground, %.1f m/s at most", gLoadNames[load], z - gGround, gLoadSpeed[load]);
        Check(fell == (load != LOAD_LEFT_ALONE) && gLoadSpeed[load] < 8.0, line);
    }
    for (new E_TOUCH:touch; touch != E_TOUCH; ++touch) {
        A3D_GetPosition(gTouched[touch], x, y, z);
        format(line, sizeof (line), "%s: at %.2f %.2f %.2f, %.1f m/s at most", gTouchNames[touch], x - ROW_X, y - LaneY(touch), z - gGround, gTouchSpeed[touch]);
        Check(TouchedWell(touch, x - ROW_X, y - LaneY(touch), z - gGround), line);
    }
    Check(CarMet(gRunner), "a ray meets a car that went by a box, where it respawned");
    printf("[cargo] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");
}

forward @Cargo_Step();
public @Cargo_Step() {
    switch (++gStep) {
        case 5: {
            Check(CarMet(gRunner), "a ray meets a car a script drives by a box");
            Go();
        }
        case 9: {
            Judge();
        }
        default: {}
    }
}
