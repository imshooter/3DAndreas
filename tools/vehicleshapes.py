"""
Writes src/vehicleshapes.hpp, the shape of each vehicle as the game collides with it:

    python tools/vehicleshapes.py <gta folder> <open.mp SDK folder> src/vehicleshapes.hpp

Each vehicle model of data/vehicles.ide keeps its collision inside its DFF in models/gta3.img, and the
game raises the low spheres of those that handling.cfg asks to be clear of the ground. The
points written are as few of its spheres, boxes and faces as have a convex hull that is nowhere more
than `SLACK` metres off theirs, in centimetres from the origin of the model, which is where open.mp
places the vehicle. A model without collision gets none, and keeps the box of its size.
"""

import math
import struct
import sys

from vehicledata import handling, models, wheels

COLLISION = 0x0253F2FA
CONTAINERS = {0x03, 0x0E, 0x10, 0x14, 0x1A}
SLACK = 0.025
WAYS = 1000
FORCE_GROUND_CLEARANCE = 0x40000000
CLEARANCE, CLEARANCES = 0.25, {571: 0.12}
RAISED = {"car", "quad", "bike", "bmx", "heli", "plane"}
SMALLEST = 0.4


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


def raised(spheres, model, car, spec, wheel):
    """As the game leaves the spheres when it sets the suspension up: none of a car that asks for clearance
    goes lower than that over the ground, a big one shrinking before it goes up."""
    if not spec["flags"] & FORCE_GROUND_CLEARANCE or car["type"] not in RAISED:
        return spheres
    stands = (1 - 1 / (4 * spec["force"])) * (spec["upper"] - spec["lower"]) + car["front"] / 2 - wheel - spec["upper"]
    lowest = CLEARANCES.get(model, CLEARANCE) - stands
    moved = []
    for x, y, z, r in spheres:
        if z - r < lowest:
            r = max(z - lowest, SMALLEST) if r > SMALLEST else r
            z = lowest + r
        moved.append((x, y, z, r))
    return moved


def directions():
    """The six axes, and then so many ways all round."""
    ways = [(1.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (0.0, 0.0, -1.0)]
    for i in range(WAYS):
        z = 1 - (2 * i + 1) / WAYS
        across, turn = math.sqrt(1 - z * z), math.pi * (1 + math.sqrt(5)) * i
        ways.append((across * math.cos(turn), across * math.sin(turn), z))
    return ways


def along(way, point):
    return way[0] * point[0] + way[1] * point[1] + way[2] * point[2]


def support(shapes, way):
    round_, square, points = shapes
    ends = [(x + way[0] * r, y + way[1] * r, z + way[2] * r) for x, y, z, r in round_]
    ends += [tuple(box[i + 3] if way[i] > 0 else box[i] for i in range(3)) for box in square]
    return max(ends + points, key=lambda point: along(way, point))


def hull(shapes, ways):
    """Each point is the one that is missed the most by those before it, `SLACK` farther out so that the rest is
    missed by as much as this one is too far."""
    ends = [support(shapes, way) for way in ways]
    far = [along(way, end) for way, end in zip(ways, ends)]
    kept, reached = [], [-math.inf] * len(ways)
    while True:
        worst = max(range(len(ways)), key=lambda i: far[i] - reached[i])
        if far[worst] - reached[worst] <= SLACK:
            return kept
        point = tuple(round((ends[worst][i] + ways[worst][i] * SLACK) * 100) for i in range(3))
        if point in kept:
            return kept
        kept.append(point)
        for i, way in enumerate(ways):
            reached[i] = max(reached[i], along(way, point) / 100)


def main(game, sdk, out):
    file, entries = archive(game + "/models/gta3.img")
    cars = models(game + "/data/vehicles.ide")
    specs = handling(game + "/data/handling.cfg")
    places = wheels(sdk + "/include/Server/Components/Vehicles/Impl/vehicle_models.hpp")
    ways = directions()
    starts = [0]
    rows = []
    for model in range(400, 612):
        car = cars.get(model)
        entry = entries.get(car["name"] + ".dff") if car else None
        shapes = None
        if entry is not None:
            file.seek(entry[0])
            col = collision(file.read(entry[1]))
            shapes = primitives(col) if col is not None else None
        if shapes is not None and car["handling"] in specs:
            shapes = (raised(shapes[0], model, car, specs[car["handling"]], places[model][0]), *shapes[1:])
        points = hull(shapes, ways) if shapes is not None and any(shapes) else []
        rows += ["\t{ %d, %d, %d }," % point for point in points]
        starts.append(starts[-1] + len(points))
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
