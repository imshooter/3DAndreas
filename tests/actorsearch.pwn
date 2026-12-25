#define OPEN_MP_NO_WRAPPER_WARNING
#include <a_samp>
#include <3DAndreas>

/**
 * A3D_GetActorsInSphere and A3D_GetActorsInCone, which look in the broadphase of Jolt, against a
 * search of every actor in Pawn: 600 actors, 100 of them in world 1, searched at random places
 * through ten seconds while each round moves ten of them, five a little and five far, moves two to
 * another world, destroys one and makes one. Every search agrees after a step. On open.mp an actor
 * made is found in the same callback, one destroyed is not, and one moved to another world is found
 * there at once. On SA-MP, where the plugin reads the actors once a tick, the next round checks those.
 */

#define AREA_X (1400.0)
#define AREA_Y (-2500.0)
#define GROUND (13.6)
#define ACTORS (600)
#define ROUNDS (200)
#define QUERIES (40)

new gChecks, gFailures, gQueries, gMismatches, gFound, gRound;
new gMade, gMadeFound, gGone, gGoneFound, gMoved, gMovedFound, gTeleported = INVALID_ACTOR_ID;
new gFoundList[MAX_ACTORS], bool:gListed[MAX_ACTORS];

Check(bool:ok, const what[]) {
    ++gChecks;
    if (!ok) {
        ++gFailures;
    }
    printf("[actorsearch] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

Float:Random(Float:low, Float:high) {
    return low + (high - low) * float(random(100000)) / 100000.0;
}

RandomActor() {
    new actorid;
    do {
        actorid = random(MAX_ACTORS);
    } while (!IsValidActor(actorid) || actorid == gTeleported);
    return actorid;
}

bool:Lists(actorid, count) {
    for (new i; i != count; ++i) {
        if (gFoundList[i] == actorid) {
            return true;
        }
    }
    return false;
}

/**
 * Marks the actors a search found in `gListed`, and whether none came twice.
 */
bool:Unique(count) {
    new bool:ok = true;
    for (new i; i != count; ++i) {
        if (gListed[gFoundList[i]]) {
            ok = false;
            printf("[actorsearch] actor %d listed twice", gFoundList[i]);
        }
        gListed[gFoundList[i]] = true;
    }
    return ok;
}

main() {}

public OnGameModeInit() {
    for (new i; i != ACTORS; ++i) {
        new const actorid = CreateActor(i % 300, AREA_X + float(i % 30) * 6.0, AREA_Y + float(i / 30) * 6.0, GROUND, 0.0);
        if (i % 6 == 0) {
            SetActorVirtualWorld(actorid, 1);
        }
    }
    SetTimer("Compare", 1000, false);
    return 1;
}

/**
 * Whether a search of every actor in Pawn agrees with the native in a sphere.
 */
bool:SphereAgrees(Float:x, Float:y, Float:z, Float:radius, world) {
    new const count = A3D_GetActorsInSphere(x, y, z, radius, gFoundList, sizeof (gFoundList), world);
    new bool:ok = Unique(count);
    for (new actorid; actorid != MAX_ACTORS; ++actorid) {
        if (!IsValidActor(actorid) || (world >= 0 && GetActorVirtualWorld(actorid) != world)) {
            continue;
        }
        new Float:ax, Float:ay, Float:az;
        GetActorPos(actorid, ax, ay, az);
        new const Float:distance = VectorSize(ax - x, ay - y, az - z);
        if (floatabs(distance - radius) < 0.001) {
            continue;
        }
        if ((distance <= radius) != gListed[actorid]) {
            ok = false;
            printf("[actorsearch] actor %d at %.2f m of a sphere of %.2f m in world %d: %s", actorid, distance, radius, world, gListed[actorid] ? ("listed outside") : ("missed"));
        }
    }
    for (new i; i != count; ++i) {
        gListed[gFoundList[i]] = false;
    }
    gFound += count;
    return ok;
}

/**
 * Whether a search of every actor in Pawn agrees with the native in a cone, which looks at the chest
 * of each actor, half a metre above its place.
 */
bool:ConeAgrees(Float:x, Float:y, Float:z, Float:heading, Float:angle, Float:range, world) {
    new const Float:dx = floatcos(heading, degrees), Float:dy = floatsin(heading, degrees), Float:cosine = floatcos(angle, degrees);
    new const count = A3D_GetActorsInCone(x, y, z, dx, dy, 0.0, angle, range, gFoundList, sizeof (gFoundList), world);
    new bool:ok = Unique(count);
    for (new actorid; actorid != MAX_ACTORS; ++actorid) {
        if (!IsValidActor(actorid) || (world >= 0 && GetActorVirtualWorld(actorid) != world)) {
            continue;
        }
        new Float:ax, Float:ay, Float:az;
        GetActorPos(actorid, ax, ay, az);
        new const Float:ox = ax - x, Float:oy = ay - y, Float:oz = az + 0.5 - z;
        new const Float:distance = VectorSize(ox, oy, oz);
        new const Float:along = distance > 0.0 ? (ox * dx + oy * dy) / distance : 1.0;
        if (floatabs(distance - range) < 0.001 || floatabs(along - cosine) < 0.0001) {
            continue;
        }
        if ((distance <= range && along >= cosine) != gListed[actorid]) {
            ok = false;
            printf("[actorsearch] actor %d at %.2f m of a cone of %.2f m in world %d: %s", actorid, distance, range, world, gListed[actorid] ? ("listed outside") : ("missed"));
        }
    }
    for (new i; i != count; ++i) {
        gListed[gFoundList[i]] = false;
    }
    gFound += count;
    return ok;
}

/**
 * Moves ten actors, moves two to another world, destroys one and makes one, and on open.mp checks at
 * once that the searches see the last three.
 */
Churn() {
    for (new i; i != 2; ++i) {
        new const actorid = RandomActor(), world = 1 - GetActorVirtualWorld(actorid);
        new Float:x, Float:y, Float:z;
        GetActorPos(actorid, x, y, z);
        SetActorVirtualWorld(actorid, world);
        new const count = A3D_GetActorsInSphere(x, y, z, 0.5, gFoundList, sizeof (gFoundList), world);
        ++gMoved;
        if (Lists(actorid, count)) {
            ++gMovedFound;
        }
    }
    for (new i; i != 10; ++i) {
        new const actorid = RandomActor();
        new Float:x, Float:y, Float:z;
        GetActorPos(actorid, x, y, z);
        if (i < 5) {
            SetActorPos(actorid, x + Random(-1.0, 1.0), y + Random(-1.0, 1.0), z);
        } else {
            SetActorPos(actorid, Random(AREA_X, AREA_X + 174.0), Random(AREA_Y, AREA_Y + 114.0), z);
        }
    }

    new const gone = RandomActor();
    new Float:x, Float:y, Float:z;
    GetActorPos(gone, x, y, z);
    DestroyActor(gone);
    new count = A3D_GetActorsInSphere(x, y, z, 0.5, gFoundList, sizeof (gFoundList));
    ++gGone;
    if (Lists(gone, count)) {
        ++gGoneFound;
    }

    x = Random(AREA_X, AREA_X + 174.0);
    y = Random(AREA_Y, AREA_Y + 114.0);
    new const made = CreateActor(random(300), x, y, GROUND, 0.0);
    count = A3D_GetActorsInSphere(x, y, GROUND, 0.5, gFoundList, sizeof (gFoundList));
    ++gMade;
    if (Lists(made, count)) {
        ++gMadeFound;
    }
}

forward Compare();
public Compare() {
    for (new i; i != QUERIES; ++i) {
        new const Float:x = Random(AREA_X - 20.0, AREA_X + 200.0), Float:y = Random(AREA_Y - 20.0, AREA_Y + 140.0), Float:z = GROUND + Random(-2.0, 2.0);
        new const world = random(3) - 1;
        gQueries += 2;
        if (!SphereAgrees(x, y, z, Random(1.0, 60.0), world)) {
            ++gMismatches;
        }
        if (!ConeAgrees(x, y, z, Random(0.0, 360.0), Random(5.0, 90.0), Random(5.0, 80.0), world)) {
            ++gMismatches;
        }
    }
    if (gRound == 100) {
        gTeleported = RandomActor();
        SetActorPos(gTeleported, AREA_X + 2000.0, AREA_Y, GROUND);
        new const count = A3D_GetActorsInSphere(AREA_X + 2000.0, AREA_Y, GROUND, 3.0, gFoundList, sizeof (gFoundList));
        printf("[actorsearch] an actor teleported is found in the same callback: %d", Lists(gTeleported, count));
    }
    if (gRound == 102) {
        new const count = A3D_GetActorsInSphere(AREA_X + 2000.0, AREA_Y, GROUND, 3.0, gFoundList, sizeof (gFoundList));
        Check(count == 1 && gFoundList[0] == gTeleported, "an actor teleported is found after a step");
    }
    if (++gRound == ROUNDS) {
        printf("[actorsearch] %d searches, %d actors found, %d disagree with Pawn", gQueries, gFound, gMismatches);
        Check(gMismatches == 0, "every search agrees with a search of every actor");
        Check(gFound > gQueries * 10, "the searches find actors");
        printf("[actorsearch] in the same callback: %d of %d made found, %d of %d destroyed found, %d of %d moved to another world found there", gMadeFound, gMade, gGoneFound, gGone, gMovedFound, gMoved);
#if defined _INC_open_mp
        Check(gMadeFound == gMade, "an actor made is found in the same callback");
        Check(gGoneFound == 0, "an actor destroyed is not found in the same callback");
        Check(gMovedFound == gMoved, "an actor moved to another world is found there in the same callback");
#endif
        printf("[actorsearch] DONE checks %d failures %d", gChecks, gFailures);
        SendRconCommand("exit");
        return 1;
    }
    Churn();
    // A repeating timer that is late calls twice between two steps
    SetTimer("Compare", 50, false);
    return 1;
}
