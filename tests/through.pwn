#include <open.mp>
#include <3DAndreas>

/**
 * Sight and rays that pass surfaces by their flags. Rays cast round the docks and the airport find
 * surfaces the game marks see through, fences and glass. A segment from before such a surface to
 * just past it is blocked without `through` and clear with `A3D_MATERIAL_SEE_THROUGH`, and a ray
 * along it passes too. Where a segment meets no such surface, the answer is the same with and
 * without `through`. The panes the game breaks as glass have the surface GLASS, so the sight passes
 * them and a shot does not, and an interior keeps its walls to itself.
 */

#define DIRECTIONS (8)
#define HITS (8)
#define WANTED (30)

new gChecks, gFailures;

Check(bool:ok, const what[]) {
    ++gChecks;
    if (!ok) {
        ++gFailures;
    }
    printf("[through] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

public OnGameModeInit() {
    SetTimer("Run", 3000, false);
    return 1;
}

forward Run();
public Run() {
    new Float:xs[HITS], Float:ys[HITS], Float:zs[HITS], A3D_HIT:types[HITS], ids[HITS], materials[HITS];
    new found, blockedBefore, clearWith, rayPassed, plain, same, line[128];
    new const A3D_COLLIDE:flags = A3D_COLLIDE_MAP | A3D_COLLIDE_STATIC;
    static const Float:areas[][4] = {
        { 2600.0, -2500.0, 2850.0, -2300.0 },
        { 1300.0, -2650.0, 2100.0, -2350.0 },
        { -1700.0, -300.0, -1100.0, 400.0 }
    };

    for (new area; area != sizeof (areas); ++area) {
        for (new Float:x = areas[area][0]; x <= areas[area][2] && found < WANTED; x += 6.0) {
            for (new Float:y = areas[area][1]; y <= areas[area][3] && found < WANTED; y += 6.0) {
                new Float:ground;
                if (!A3D_FindGround(x, y, 200.0, ground, -1, flags, 400.0, 0)) {
                    continue;
                }
                new const Float:z = ground + 1.2;
                for (new d; d != DIRECTIONS; ++d) {
                    new const Float:angle = d * 360.0 / DIRECTIONS, Float:ex = x + 20.0 * floatcos(angle, degrees), Float:ey = y + 20.0 * floatsin(angle, degrees);
                    new const count = A3D_RayCastAll(x, y, z, ex, ey, z, xs, ys, zs, types, ids, materials, HITS, -1, flags, 0);
                    new bool:see;
                    for (new h; h != count; ++h) {
                        if (A3D_GetMaterialFlags(materials[h]) & A3D_MATERIAL_SEE_THROUGH) {
                            see = true;
                        }
                    }
                    if (!see) {
                        if (plain < 400) {
                            ++plain;
                            if (A3D_IsLineOfSight(x, y, z, ex, ey, z, -1, flags, 0) == A3D_IsLineOfSight(x, y, z, ex, ey, z, -1, flags, 0, A3D_MATERIAL_SEE_THROUGH)) {
                                ++same;
                            }
                        }
                        continue;
                    }
                    if (found >= WANTED || count == 0 || !(A3D_GetMaterialFlags(materials[0]) & A3D_MATERIAL_SEE_THROUGH)) {
                        continue;
                    }
                    new const Float:hx = xs[0], Float:hy = ys[0];
                    new const Float:past = 0.3, Float:bx = hx + past * floatcos(angle, degrees), Float:by = hy + past * floatsin(angle, degrees);
                    new bool:next = count > 1 && VectorSize(xs[1] - hx, ys[1] - hy, 0.0) < past + 0.05 && !(A3D_GetMaterialFlags(materials[1]) & A3D_MATERIAL_SEE_THROUGH);
                    if (next || VectorSize(hx - x, hy - y, 0.0) < 0.5) {
                        continue;
                    }
                    ++found;
                    if (!A3D_IsLineOfSight(x, y, z, bx, by, z, -1, flags, 0)) {
                        ++blockedBefore;
                    }
                    if (A3D_IsLineOfSight(x, y, z, bx, by, z, -1, flags, 0, A3D_MATERIAL_SEE_THROUGH)) {
                        ++clearWith;
                    }
                    new Float:rx, Float:ry, Float:rz;
                    if (!A3D_RayCast(x, y, z, bx, by, z, rx, ry, rz, _, _, _, -1, flags, 0, A3D_MATERIAL_SEE_THROUGH)) {
                        ++rayPassed;
                    }
                }
            }
        }
    }

    format(line, sizeof (line), "%i see through surfaces found round the docks, the airport and the city", found);
    Check(found >= 10, line);
    format(line, sizeof (line), "%i of them block a segment without through", blockedBefore);
    Check(blockedBefore == found, line);
    format(line, sizeof (line), "%i let it through with A3D_MATERIAL_SEE_THROUGH", clearWith);
    Check(clearWith == found, line);
    format(line, sizeof (line), "%i let a ray through", rayPassed);
    Check(rayPassed == found, line);
    format(line, sizeof (line), "%i of %i segments with no such surface answer the same", same, plain);
    Check(same == plain && plain > 100, line);

    new agree, tried, opened;

    while (tried != 20000) {
        new const Float:x = 1200.0 + random(16000) / 10.0, Float:y = -2300.0 + random(14000) / 10.0, Float:angle = random(3600) / 10.0, Float:length = 10.0 + random(500) / 10.0;
        new Float:z;
        if (!A3D_FindGround(x, y, 60.0, z, -1, flags, 80.0, 0)) {
            continue;
        }
        z += 1.6;
        new const Float:ex = x + length * floatcos(angle, degrees), Float:ey = y + length * floatsin(angle, degrees);
        new const count = A3D_RayCastAll(x, y, z, ex, ey, z, xs, ys, zs, types, ids, materials, HITS, -1, flags, 0);
        if (count == HITS) {
            continue;
        }
        new bool:solid;
        for (new h; h != count; ++h) {
            if (!(A3D_GetMaterialFlags(materials[h]) & A3D_MATERIAL_SEE_THROUGH)) {
                solid = true;
            }
        }
        new Float:rx, Float:ry, Float:rz;
        new const bool:seen = A3D_IsLineOfSight(x, y, z, ex, ey, z, -1, flags, 0, A3D_MATERIAL_SEE_THROUGH);
        new const bool:hit = A3D_RayCast(x, y, z, ex, ey, z, rx, ry, rz, _, _, _, -1, flags, 0, A3D_MATERIAL_SEE_THROUGH);
        ++tried;
        if (seen == !solid && hit == solid) {
            ++agree;
        }
        if (count > 0 && seen) {
            ++opened;
        }
    }
    format(line, sizeof (line), "%i of %i city segments agree with every surface along them, %i open only past see through ones", agree, tried, opened);
    Check(agree >= tried - 20 && opened > 50, line);

    static const panes[] = { 1649, 1651, 3034, 3850, 3851, 3857, 3858, 3859, 19325, 19466 };
    new glazed, name[32];

    for (new i; i != sizeof (panes); ++i) {
        new Float:minX, Float:minY, Float:minZ, Float:maxX, Float:maxY, Float:maxZ;
        A3D_GetModelBoundingBox(panes[i], minX, minY, minZ, maxX, maxY, maxZ);
        new const Physic:pane = A3D_CreateStaticObject(panes[i], 0.0, 0.0, 5000.0);
        new const bool:flat = maxX - minX < maxY - minY, Float:midX = (minX + maxX) / 2.0 + 0.13, Float:midY = (minY + maxY) / 2.0 + 0.13, Float:height = 5000.0 + (minZ + maxZ) / 2.0 + 0.1;
        new const Float:dx = flat ? 5.0 : 0.0, Float:dy = flat ? 0.0 : 5.0;
        new Float:hx, Float:hy, Float:hz, material;
        new const bool:hit = A3D_RayCast(midX - dx, midY - dy, height, midX + dx, midY + dy, height, hx, hy, hz, _, _, material, -1, A3D_COLLIDE_STATIC);
        new const bool:seen = A3D_IsLineOfSight(midX - dx, midY - dy, height, midX + dx, midY + dy, height, -1, A3D_COLLIDE_STATIC, -1, A3D_MATERIAL_SEE_THROUGH);
        new const bool:shot = A3D_IsLineOfSight(midX - dx, midY - dy, height, midX + dx, midY + dy, height, -1, A3D_COLLIDE_STATIC, -1, A3D_MATERIAL_SHOOT_THROUGH);
        if (hit && seen && !shot) {
            ++glazed;
        } else {
            A3D_GetMaterialName(material, name);
            printf("[through] pane %i: hit %i %s, seen through %i, shot through %i", panes[i], hit, name, seen, shot);
        }
        A3D_DestroyObject(pane);
    }
    format(line, sizeof (line), "%i of %i panes let the sight through and stop a shot", glazed, sizeof (panes));
    Check(glazed == sizeof (panes), line);

    new const Physic:wall = A3D_CreateStaticBox(4.0, 0.2, 4.0, 0.0, 0.0, 5000.0, .interiorid = 5);
    Check(!A3D_IsLineOfSight(0.0, -5.0, 5000.0, 0.0, 5.0, 5000.0, -1, A3D_COLLIDE_STATIC, 5, A3D_MATERIAL_SEE_THROUGH), "a wall blocks the sight in its interior");
    Check(A3D_IsLineOfSight(0.0, -5.0, 5000.0, 0.0, 5.0, 5000.0, -1, A3D_COLLIDE_STATIC, 0, A3D_MATERIAL_SEE_THROUGH), "and not in another one");
    A3D_DestroyObject(wall);

    printf("[through] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");
}
