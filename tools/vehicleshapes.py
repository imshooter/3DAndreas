"""
Writes src/vehicleshapes.hpp, the shape of each vehicle as the game collides with it:

    python tools/vehicleshapes.py <gta folder> src/vehicleshapes.hpp

Each vehicle model of data/vehicles.ide keeps its collision inside its DFF in models/gta3.img. The
points written are the farthest of its spheres, boxes and faces along 42 directions round it, in
centimetres from the origin of the model, which is where open.mp places the vehicle; the component
builds their convex hull. A model without collision gets none, and keeps the box of its size.
"""

import math
import re
import struct
import sys

COLLISION = 0x0253F2FA
CONTAINERS = {0x03, 0x0E, 0x10, 0x14, 0x1A}


def models(path):
    table = {}
    inside = False
    for line in open(path, encoding="latin-1"):
        line = line.split("#")[0].strip()
        if line in ("cars", "end"):
            inside = line == "cars"
            continue
        parts = re.split(r"[,\s]+", line)
        if inside and len(parts) > 2:
            table[int(parts[0])] = parts[1].lower()
    return table


def archive(path):
    file = open(path, "rb")
    magic, count = struct.unpack("<4sI", file.read(8))
    if magic != b"VER2":
        raise SystemExit("not an IMG version 2 archive: " + path)
    entries = {}
    for _ in range(count):
        offset, streaming, stored, name = struct.unpack("<IHH24s", file.read(32))
        entries[name.split(b"\0")[0].decode("latin-1").lower()] = (offset * 2048, (stored or streaming) * 2048)
    return file, entries


def collision(data, start=0, end=None):
    end = len(data) if end is None else end
    while start + 12 <= end:
        kind, size, _ = struct.unpack_from("<III", data, start)
        body = start + 12
        if kind == COLLISION:
            return data[body:body + size]
        if kind in CONTAINERS:
            found = collision(data, body, min(body + size, end))
            if found is not None:
                return found
        start = body + size
    return None


def primitives(col):
    magic = col[:4]
    if magic not in (b"COL2", b"COL3"):
        return None
    base = 4
    spheres, boxes, faces = struct.unpack_from("<HHH", col, 72)
    offsets = struct.unpack_from("<6I", col, 84)
    round_ = [struct.unpack_from("<4f", col, base + offsets[0] + i * 20) for i in range(spheres)]
    square = [struct.unpack_from("<6f", col, base + offsets[1] + i * 28) for i in range(boxes)]
    corners = [struct.unpack_from("<3H", col, base + offsets[4] + i * 8) for i in range(faces)]
    count = max((max(face) for face in corners), default=-1) + 1
    points = [tuple(v / 128.0 for v in struct.unpack_from("<3h", col, base + offsets[3] + i * 6)) for i in range(count)]
    return round_, square, points


def directions():
    t = (1 + math.sqrt(5)) / 2
    points = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t), (0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    faces = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    for _ in range(1):
        middle = {}
        split = []
        for a, b, c in faces:
            ab, bc, ca = [middle.setdefault(tuple(sorted(pair)), len(points) + len(middle)) for pair in ((a, b), (b, c), (c, a))]
            split += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        for (a, b), index in sorted(middle.items(), key=lambda item: item[1]):
            points.append(tuple((points[a][i] + points[b][i]) / 2 for i in range(3)))
        faces = split
    return [tuple(v / math.sqrt(sum(x * x for x in p)) for v in p) for p in points]


def support(shapes, way):
    round_, square, points = shapes
    best = None
    for x, y, z, r in round_:
        candidate = (x + way[0] * r, y + way[1] * r, z + way[2] * r)
        best = max(best, candidate, key=lambda p: -1e9 if p is None else sum(p[i] * way[i] for i in range(3)))
    for x1, y1, z1, x2, y2, z2 in square:
        candidate = (x2 if way[0] > 0 else x1, y2 if way[1] > 0 else y1, z2 if way[2] > 0 else z1)
        best = max(best, candidate, key=lambda p: -1e9 if p is None else sum(p[i] * way[i] for i in range(3)))
    for point in points:
        best = max(best, point, key=lambda p: -1e9 if p is None else sum(p[i] * way[i] for i in range(3)))
    return best


def main(game, out):
    file, entries = archive(game + "/models/gta3.img")
    cars = models(game + "/data/vehicles.ide")
    ways = directions()
    starts = [0]
    rows = []
    for model in range(400, 612):
        name = cars.get(model)
        entry = entries.get(name + ".dff") if name else None
        shapes = None
        if entry is not None:
            file.seek(entry[0])
            col = collision(file.read(entry[1]))
            shapes = primitives(col) if col is not None else None
        hull = []
        if shapes is not None and (shapes[0] or shapes[1] or shapes[2]):
            for way in ways:
                point = tuple(int(round(v * 100)) for v in support(shapes, way))
                if point not in hull:
                    hull.append(point)
        rows += ["\t{ %d, %d, %d }," % point for point in hull]
        starts.append(starts[-1] + len(hull))
    with open(out, "w", newline="\n") as file:
        file.write("""#pragma once

#include <array>
#include <cstdint>

namespace physics {

/**
 * Where the points of each vehicle model from 400 on start in `VehicleShapePoints`, the next start
 * ending them, written by tools/vehicleshapes.py. A model with no points keeps the box of its size.
 */
constexpr std::array<uint16_t, 213> VehicleShapeStarts = { {
	%s
} };

/**
 * The points of the collision of the vehicle models, in centimetres from their origin, whose convex
 * hull is the shape of the vehicle.
 */
constexpr std::array<std::array<int16_t, 3>, %d> VehicleShapePoints = { {
%s
} };

}
""" % (", ".join(str(start) for start in starts), starts[-1], "\n".join(rows)))
    print("%d models with a shape, %d points" % (sum(1 for i in range(212) if starts[i + 1] > starts[i]), starts[-1]))


if __name__ == "__main__":
    main(*sys.argv[1:])
