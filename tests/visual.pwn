#include <open.mp>
#include <3DAndreas>

/**
 * Checks the boxes of models as the game draws them: a weapon, which has no collision, has one
 * without the flash of its shots, a pizza box whose collision reaches 43 cm under its position is
 * drawn from there up, a quarter turn on the X axis lays the depth of a bottle along the height, and
 * a bottle turned on two axes stays inside its box turned the same way, short of its corners. An
 * AK-47 laid on its side comes to rest along its length, and a pizza box keeps its rotation. A model
 * swept down rests its lowest drawn point on the ground or on the edge of a table it overlaps,
 * swept sideways stops before the table and then slides down its side, stops at once inside the
 * table and rises freely from its top. Needs a world.db of the third version.
 */

#define DEAGLE                          (348)
#define PIZZA_BOX                       (1582)
#define BOTTLE                          (19820)
#define AK47                            (355)
#define TOLERANCE                       (0.001)
#define GROUND_X                        (1700.0)
#define GROUND_Y                        (-2500.0)
#define TABLE_HALF                      (0.5)
#define TABLE_HEIGHT                    (0.8)

static
    gChecks,
    gFailures
;

main() {}

static stock Check(bool:condition, const label[]) {
    ++gChecks;

    if (!condition) {
        ++gFailures;
        printf("[visual] FAIL %s", label);
    }
}

static stock Weapon() {
    new
        Float:minX,
        Float:minY,
        Float:minZ,
        Float:maxX,
        Float:maxY,
        Float:maxZ
    ;

    Check(!A3D_GetModelBoundingBox(DEAGLE, minX, minY, minZ, maxX, maxY, maxZ), "a weapon has no collision box");
    Check(A3D_GetModelVisualBox(DEAGLE, minX, minY, minZ, maxX, maxY, maxZ), "a weapon has a drawn box");
    printf("[visual] desert eagle %.3f %.3f %.3f / %.3f %.3f %.3f", minX, minY, minZ, maxX, maxY, maxZ);
    Check(maxX - minX > 0.05 && maxY - minY > 0.05 && maxZ - minZ > 0.01, "the desert eagle is drawn with a size");
    Check(maxX - minX < 0.5, "a gun is drawn without the flash of its shots");
}

static stock PizzaBox() {
    new
        Float:minX,
        Float:minY,
        Float:minZ,
        Float:maxX,
        Float:maxY,
        Float:maxZ,
        Float:collisionZ
    ;

    A3D_GetModelBoundingBox(PIZZA_BOX, minX, minY, collisionZ, maxX, maxY, maxZ);
    Check(A3D_GetModelVisualBox(PIZZA_BOX, minX, minY, minZ, maxX, maxY, maxZ), "the pizza box has a drawn box");
    printf("[visual] pizza box collision from %.3f, drawn from %.3f to %.3f", collisionZ, minZ, maxZ);
    Check(collisionZ < -0.3 && minZ > -TOLERANCE && maxZ > 0.01, "the pizza box is drawn from its position up, where its collision reaches below");
}

static stock QuarterTurn() {
    new
        Float:minX,
        Float:minY,
        Float:minZ,
        Float:maxX,
        Float:maxY,
        Float:maxZ,
        Float:lowX,
        Float:lowY,
        Float:lowZ,
        Float:highX,
        Float:highY,
        Float:highZ
    ;

    A3D_GetModelVisualBox(BOTTLE, minX, minY, minZ, maxX, maxY, maxZ);
    A3D_GetModelVisualBox(BOTTLE, lowX, lowY, lowZ, highX, highY, highZ, 90.0, 0.0, 0.0);
    printf("[visual] bottle depth %.4f to %.4f, laid down height %.4f to %.4f", minY, maxY, lowZ, highZ);
    Check(floatabs(lowZ - minY) < TOLERANCE && floatabs(highZ - maxY) < TOLERANCE, "a quarter turn on X lays the depth along the height");
}

static stock TwoAxes() {
    new const
        Float:rx = 45.0,
        Float:ry = 30.0,
        Float:rz = 0.0
    ;

    new
        Float:minX,
        Float:minY,
        Float:minZ,
        Float:maxX,
        Float:maxY,
        Float:maxZ,
        Float:lowZ,
        Float:x,
        Float:y,
        Float:z,
        Float:cornerZ = 1000.0
    ;

    A3D_GetModelVisualBox(BOTTLE, minX, minY, minZ, maxX, maxY, maxZ);

    for (new corner; corner != 8; ++corner) {
        A3D_GetOffsetPosition(0.0, 0.0, 0.0, rx, ry, rz, (corner & 1) ? maxX : minX, (corner & 2) ? maxY : minY, (corner & 4) ? maxZ : minZ, x, y, z);

        if (z < cornerZ) {
            cornerZ = z;
        }
    }

    A3D_GetModelVisualBox(BOTTLE, minX, minY, lowZ, maxX, maxY, maxZ, rx, ry, rz);
    printf("[visual] bottle turned reaches %.4f, its box turned %.4f", lowZ, cornerZ);
    Check(lowZ >= cornerZ - TOLERANCE, "a turned model stays inside its box turned the same way");
    Check(lowZ > cornerZ + 0.005, "a round bottle turned stops short of the corners of its box");
}

static stock Sweeps() {
    new
        Float:ground,
        Float:x,
        Float:y,
        Float:z,
        Float:minX,
        Float:minY,
        Float:minZ,
        Float:maxX,
        Float:maxY,
        Float:maxZ
    ;

    A3D_FindGround(GROUND_X, GROUND_Y, 50.0, ground, .flags = A3D_COLLIDE_MAP);

    Check(A3D_SweepModel(PIZZA_BOX, GROUND_X, GROUND_Y, ground + 5.0, GROUND_X, GROUND_Y, ground - 5.0, 0.0, 0.0, 30.0, x, y, z, .flags = A3D_COLLIDE_MAP), "a pizza box lowered onto the tarmac touches it");
    A3D_GetModelVisualBox(PIZZA_BOX, minX, minY, minZ, maxX, maxY, maxZ, 0.0, 0.0, 30.0);
    printf("[visual] pizza box lowered stops at %.4f, lowest point %.4f, ground %.4f", z, z + minZ, ground);
    Check(floatabs(z + minZ - ground) < 0.002, "the pizza box rests its lowest drawn point on the tarmac");

    A3D_SweepModel(DEAGLE, GROUND_X, GROUND_Y, ground + 5.0, GROUND_X, GROUND_Y, ground - 5.0, 90.0, 0.0, 30.0, x, y, z, .flags = A3D_COLLIDE_MAP);
    A3D_GetModelVisualBox(DEAGLE, minX, minY, minZ, maxX, maxY, maxZ, 90.0, 0.0, 30.0);
    printf("[visual] desert eagle laid down stops at %.4f, lowest point %.4f", z, z + minZ);
    Check(floatabs(z + minZ - ground) < 0.002, "a desert eagle laid down rests on the tarmac");

    new const
        Float:tableX = GROUND_X + 3.0,
        Float:tableTop = ground + TABLE_HEIGHT,
        Physic:table = A3D_CreateStaticBox(TABLE_HALF * 2.0, TABLE_HALF * 2.0, TABLE_HEIGHT, tableX, GROUND_Y, ground + TABLE_HEIGHT / 2.0)
    ;

    A3D_GetModelVisualBox(PIZZA_BOX, minX, minY, minZ, maxX, maxY, maxZ);

    new const
        Float:overEdgeX = tableX + TABLE_HALF - minX - 0.05,
        Float:pastEdgeX = tableX + TABLE_HALF - minX + 0.05
    ;

    A3D_SweepModel(PIZZA_BOX, overEdgeX, GROUND_Y, ground + 3.0, overEdgeX, GROUND_Y, ground - 3.0, 0.0, 0.0, 0.0, x, y, z, .flags = A3D_COLLIDE_MAP | A3D_COLLIDE_STATIC);
    printf("[visual] pizza box over the edge of the table stops at %.4f, top %.4f", z + minZ, tableTop);
    Check(floatabs(z + minZ - tableTop) < 0.002, "a pizza box that overlaps the edge of a table rests on the table");

    A3D_SweepModel(PIZZA_BOX, pastEdgeX, GROUND_Y, ground + 3.0, pastEdgeX, GROUND_Y, ground - 3.0, 0.0, 0.0, 0.0, x, y, z, .flags = A3D_COLLIDE_MAP | A3D_COLLIDE_STATIC);
    Check(floatabs(z + minZ - ground) < 0.002, "a pizza box past the edge of a table rests on the ground");

    Check(A3D_SweepModel(PIZZA_BOX, tableX - 3.0, GROUND_Y, ground + 0.4, tableX, GROUND_Y, ground + 0.4, 0.0, 0.0, 0.0, x, y, z, .flags = A3D_COLLIDE_MAP | A3D_COLLIDE_STATIC), "a pizza box swept sideways meets the table");
    printf("[visual] pizza box swept sideways stops with its side at %.4f, table side %.4f", x + maxX, tableX - TABLE_HALF);
    Check(floatabs(x + maxX - (tableX - TABLE_HALF)) < 0.002, "it stops with its side against the table");

    new const
        Float:besideX = x
    ;

    A3D_SweepModel(PIZZA_BOX, besideX, GROUND_Y, ground + 0.4, besideX, GROUND_Y, ground - 1.0, 0.0, 0.0, 0.0, x, y, z, .flags = A3D_COLLIDE_MAP | A3D_COLLIDE_STATIC);
    printf("[visual] pizza box against the side of the table lowered to %.4f", z + minZ);
    Check(floatabs(z + minZ - ground) < 0.002, "a model against the side of a table slides down it to the ground");

    Check(A3D_SweepModel(PIZZA_BOX, tableX, GROUND_Y, ground + 0.4, tableX, GROUND_Y, ground - 1.0, 0.0, 0.0, 0.0, x, y, z, .flags = A3D_COLLIDE_STATIC) && z == ground + 0.4, "a model that starts inside the table stops where it starts");
    Check(!A3D_SweepModel(PIZZA_BOX, tableX, GROUND_Y, tableTop, tableX, GROUND_Y, tableTop + 2.0, 0.0, 0.0, 0.0, x, y, z, .flags = A3D_COLLIDE_STATIC), "a model that starts on the table rises from it");

    A3D_DestroyObject(table);
}

static stock Float:TurnBetween(Float:ax, Float:ay, Float:az, Float:bx, Float:by, Float:bz) {
    new
        Float:aw,
        Float:ai,
        Float:aj,
        Float:ak,
        Float:bw,
        Float:bi,
        Float:bj,
        Float:bk
    ;

    A3D_EulerToQuaternion(ax, ay, az, aw, ai, aj, ak);
    A3D_EulerToQuaternion(bx, by, bz, bw, bi, bj, bk);

    new const
        Float:dot = floatabs(aw * bw + ai * bi + aj * bj + ak * bk)
    ;

    return 2.0 * acos(dot > 1.0 ? 1.0 : dot, degrees);
}

static stock Rest() {
    new
        Float:rx,
        Float:ry,
        Float:rz,
        Float:minX,
        Float:minY,
        Float:minZ,
        Float:maxX,
        Float:maxY,
        Float:maxZ,
        Float:laidHeight
    ;

    Check(A3D_GetModelRestRotation(PIZZA_BOX, 0.0, 0.0, 30.0, rx, ry, rz) && TurnBetween(rx, ry, rz, 0.0, 0.0, 30.0) < 0.01, "a pizza box rests as it is laid");

    A3D_GetModelVisualBox(AK47, minX, minY, minZ, maxX, maxY, laidHeight, 90.0, 0.0, 0.0);
    laidHeight -= minZ;
    Check(A3D_GetModelRestRotation(AK47, 90.0, 0.0, 0.0, rx, ry, rz), "an AK-47 laid on its side has a rest");
    A3D_GetModelVisualBox(AK47, minX, minY, minZ, maxX, maxY, maxZ, rx, ry, rz);
    printf("[visual] AK-47 laid on its side turns %.2f degrees to rest, %.3f m high laid, %.3f m at rest", TurnBetween(rx, ry, rz, 90.0, 0.0, 0.0), laidHeight, maxZ - minZ);
    Check(TurnBetween(rx, ry, rz, 90.0, 0.0, 0.0) > 3.0 && TurnBetween(rx, ry, rz, 90.0, 0.0, 0.0) < 15.0, "it turns a few degrees to rest");
    Check(maxZ - minZ < laidHeight - 0.05, "at rest it lies along its length, lower than laid");
    Check(!A3D_GetModelRestRotation(25000, 0.0, 0.0, 0.0, rx, ry, rz), "a model that does not exist has no rest");
}

static stock Invalid() {
    new
        Float:minX,
        Float:minY,
        Float:minZ,
        Float:maxX,
        Float:maxY,
        Float:maxZ
    ;

    Check(!A3D_GetModelVisualBox(25000, minX, minY, minZ, maxX, maxY, maxZ), "a model that does not exist draws nothing");
    Check(!A3D_GetModelVisualBox(BOTTLE, minX, minY, minZ, maxX, maxY, maxZ, Float:0x7FC00000), "a rotation that is not a number");
    Check(!A3D_SweepModel(25000, 0.0, 0.0, 10.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, minX, minY, minZ), "a model that does not exist sweeps nothing");
}

public OnGameModeInit() {
    Weapon();
    PizzaBox();
    QuarterTurn();
    TwoAxes();
    Sweeps();
    Rest();
    Invalid();

    printf("[visual] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");

    return 1;
}
