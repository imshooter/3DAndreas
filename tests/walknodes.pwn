#include <open.mp>
#include <3DAndreas>

/**
 * The nodes of the paths of pedestrians: one is found near the pavements of Pershing Square, its
 * links go both ways and to nodes near it, some links cross roads, and a walk from node to node
 * keeps on the paths. Prints how wide they are.
 */

new gChecks, gFailures;

Check(bool:ok, const what[]) {
    ++gChecks;
    if (!ok) {
        ++gFailures;
    }
    printf("[walknodes] %s %s", ok ? ("ok  ") : ("FAIL"), what);
}

main() {}

public OnGameModeInit() {
    SetTimer("Run", 3000, false);
    return 1;
}

forward Run();
public Run() {
    new line[160], Float:x, Float:y, Float:z, Float:width;
    new const node = A3D_FindWalkNode(1480.0, -1660.0, 13.5);
    new const links = A3D_GetWalkNode(node, x, y, z, width);

    format(line, sizeof (line), "a node near Pershing Square, %i at %.1f %.1f %.1f, %i links, %.2f m wide", node, x, y, z, links, width);
    Check(node >= 0 && links > 0 && VectorSize(x - 1480.0, y + 1660.0, 0.0) < 50.0, line);
    Check(A3D_FindWalkNode(0.0, 0.0, 3000.0, 10.0) == -1 && A3D_GetWalkNode(-1, x, y, z) == -1 && A3D_GetWalkNodeLink(node, links) == -1, "nothing is found out of reach, and bad nodes and links give -1");

    new count, both, near, crossings, lights, widths[8], Float:longest, nodes;
    for (new n; n != 200000; ++n) {
        new const c = A3D_GetWalkNode(n, x, y, z, width);
        if (c < 0) {
            break;
        }
        ++nodes;
        new const slot = min(floatround(width, floatround_floor), 7);
        ++widths[slot];
        for (new i; i != c; ++i) {
            new A3D_CROSSING:crossing, Float:ox, Float:oy, Float:oz;
            new const other = A3D_GetWalkNodeLink(n, i, crossing);
            ++count;
            A3D_GetWalkNode(other, ox, oy, oz);
            new const Float:length = VectorSize(ox - x, oy - y, 0.0);
            if (length < 60.0) ++near;
            if (length > longest) longest = length;
            if (crossing != A3D_CROSSING_NONE) ++crossings;
            if (crossing == A3D_CROSSING_LIGHTS) ++lights;
            new const back = A3D_GetWalkNode(other, ox, oy, oz);
            for (new j; j != back; ++j) {
                if (A3D_GetWalkNodeLink(other, j) == n) {
                    ++both;
                    break;
                }
            }
        }
    }
    printf("[walknodes] %i nodes, %i links, %i crossing roads, %i at lights, longest %.1f m", nodes, count, crossings, lights, longest);
    printf("[walknodes] widths in metres: 0 %i, 1 %i, 2 %i, 3 %i, 4 %i, 5 %i, 6 %i, 7+ %i", widths[0], widths[1], widths[2], widths[3], widths[4], widths[5], widths[6], widths[7]);
    format(line, sizeof (line), "%i of %i links go both ways", both, count);
    Check(both * 100 >= count * 99, line);
    format(line, sizeof (line), "%i of %i links are shorter than 60 m", near, count);
    Check(near * 100 >= count * 99, line);
    Check(crossings > 0 && lights > 0, "some links cross roads, some at lights");

    new Float:t = float(GetTickCount());
    new found;
    for (new i; i != 10000; ++i) {
        if (A3D_FindWalkNode(-2500.0 + float(random(5000)), -2500.0 + float(random(5000)), 20.0) >= 0) ++found;
    }
    printf("[walknodes] 10000 nearest nodes in %.0f ms, %i found within 50 m", float(GetTickCount()) - t, found);
    printf("[walknodes] DONE checks %i failures %i", gChecks, gFailures);
    SendRconCommand("exit");
}
