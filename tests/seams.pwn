#include <open.mp>
#include <3DAndreas>

/**
 * What slides or rolls goes on over the seams of the ground, where a piece of the map ends or two faces meet,
 * and over a step of two centimetres. A kerb stops it, and so does a wall, however fast it comes at it.
 */

#define SEAM_Y (2528.729)
#define SEAM_NEAR (1.2)
#define KICK (0.6)
#define HARDEST_BRAKE (9.81)

#define STEPS_X (500.0)
#define STEPS_Y (500.0)
#define STEPS_Z (400.0)

#define THROUGH (0.05)

enum E_SLIDE {
    E_SLIDE_MODEL,
    Float:E_SLIDE_SPEED
};

enum E_WALL {
    Float:E_WALL_X,
    Float:E_WALL_Y,
    Float:E_WALL_Z,
    Float:E_WALL_TO_X,
    Float:E_WALL_TO_Y
};

static const
    SLIDES[][E_SLIDE] = {
        {1598, 5.0},
        {1598, 8.0},
        {1598, 12.0},
        {1220, 12.0},
        {1224, 5.0},
        {1300, 12.0},
        {1225, 12.0}
    },
    WALLS[][E_WALL] = {
        {2089.717, 1519.496, 10.654, -7.93, 22.0},
        {-1999.312, 156.549, 27.658, 19.65, 33.67},
        {2507.287, -1658.254, 13.977, 3.91, 38.79}
    }
;

static
    Physic:gSlides[sizeof (SLIDES)],
    Float:gLast[sizeof (SLIDES)][3],
    bool:gPassed[sizeof (SLIDES)],
    bool:gKicked[sizeof (SLIDES)],
    Physic:gOnStep,
    Physic:gOnKerb,
    Physic:gThrown[sizeof (WALLS)],
    Float:gHits[sizeof (WALLS)][4],
    bool:gThrough[sizeof (WALLS)],
    gReadAt,
    gChecks,
    gFailures
;

main() {}

static stock Check(bool:condition, const label[]) {
    gChecks += 1;

    if (!condition) {
        gFailures += 1;
        printf("[seams] FAIL %s", label);
    }
}

/**
 * A crate on its way to where the floor gets higher.
 */
static stock Physic:SlideUp(Float:x, Float:height) {
    A3D_CreateStaticBox(4.0, 10.0, 1.0, x, STEPS_Y, STEPS_Z);
    A3D_CreateStaticBox(4.0, 10.0, 1.0, x, STEPS_Y + 10.0, STEPS_Z + height);

    new const
        Physic:physicid = A3D_CreateBox(1220, 0.6, 0.6, 0.6, x, STEPS_Y + 2.0, STEPS_Z + 0.81, .mass = 8.0)
    ;

    A3D_SetFriction(physicid, 0.1);
    A3D_SetVelocity(physicid, 0.0, 7.0, 0.0);

    return physicid;
}

forward @Seams_Read();
public @Seams_Read() {
    new const
        now = GetTickCount(),
        Float:brakes = (gReadAt == 0) ? 0.0 : HARDEST_BRAKE * float(now - gReadAt) / 1000.0
    ;

    new
        Float:x,
        Float:y,
        Float:z,
        Float:vx,
        Float:vy,
        Float:vz
    ;

    gReadAt = now;

    for (new i; i != sizeof (SLIDES); ++i) {
        A3D_GetPosition(gSlides[i], x, y, z);
        A3D_GetVelocity(gSlides[i], vx, vy, vz);

        if (floatabs(y - SEAM_Y) < SEAM_NEAR && (gLast[i][1] - vy > KICK + brakes || vz > KICK)) {
            gKicked[i] = true;
        }

        gPassed[i] = gPassed[i] || y > SEAM_Y + 0.3;
        gLast[i][1] = vy;
    }

    for (new i; i != sizeof (WALLS); ++i) {
        A3D_GetPosition(gThrown[i], x, y, z);

        if ((x - gHits[i][0]) * gHits[i][2] + (y - gHits[i][1]) * gHits[i][3] < -THROUGH) {
            gThrough[i] = true;
        }
    }

    return 1;
}

forward @Seams_End();
public @Seams_End() {
    new
        label[64],
        Float:x,
        Float:y,
        Float:z
    ;

    for (new i; i != sizeof (SLIDES); ++i) {
        format(label, sizeof (label), "%i at %.0f m/s gets over the seam", SLIDES[i][E_SLIDE_MODEL], SLIDES[i][E_SLIDE_SPEED]);
        Check(gPassed[i], label);
        format(label, sizeof (label), "%i at %.0f m/s is not kicked by it", SLIDES[i][E_SLIDE_MODEL], SLIDES[i][E_SLIDE_SPEED]);
        Check(!gKicked[i], label);
    }

    A3D_GetPosition(gOnStep, x, y, z);
    Check(y > STEPS_Y + 6.0, "a crate goes up a step of two centimetres");
    A3D_GetPosition(gOnKerb, x, y, z);
    Check(y < STEPS_Y + 5.0, "a kerb stops a crate");

    for (new i; i != sizeof (WALLS); ++i) {
        format(label, sizeof (label), "wall %i stops a fast ball", i);
        Check(!gThrough[i], label);
    }

    printf("[seams] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");

    return 1;
}

public OnGameModeInit() {
    for (new i; i != sizeof (SLIDES); ++i) {
        new const
            Float:speed = SLIDES[i][E_SLIDE_SPEED],
            Float:x = 345.0 + 2.0 * float(i),
            Float:y = SEAM_Y - 0.9 - speed * speed * 0.015
        ;

        new
            Float:ground,
            Float:low,
            Float:skip
        ;

        A3D_FindGround(x, y, 30.0, ground);
        A3D_GetModelBoundingBox(SLIDES[i][E_SLIDE_MODEL], skip, skip, low, skip, skip, skip);
        gSlides[i] = A3D_CreateObject(SLIDES[i][E_SLIDE_MODEL], x, y, ground - low + 0.005);
        A3D_SetVelocity(gSlides[i], 0.0, speed, 0.0);
    }

    gOnStep = SlideUp(STEPS_X, 0.02);
    gOnKerb = SlideUp(STEPS_X + 10.0, 0.15);

    for (new i; i != sizeof (WALLS); ++i) {
        new const
            Float:x = WALLS[i][E_WALL_X],
            Float:y = WALLS[i][E_WALL_Y],
            Float:z = WALLS[i][E_WALL_Z],
            Float:toX = WALLS[i][E_WALL_TO_X],
            Float:toY = WALLS[i][E_WALL_TO_Y]
        ;

        new
            Float:skip
        ;

        Check(A3D_RayCastNormal(x, y, z, x + toX, y + toY, z, gHits[i][0], gHits[i][1], skip, gHits[i][2], gHits[i][3], skip), "the wall is there");
        gThrown[i] = A3D_CreateObject(1598, x, y, z);
        A3D_SetVelocity(gThrown[i], toX, toY, 0.64);
    }

    SetTimer("@Seams_Read", 5, true);
    SetTimer("@Seams_End", 4000, false);

    return 1;
}
