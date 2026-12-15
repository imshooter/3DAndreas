"""Reads the collision of the map from world.db and writes the faces near a place as an OBJ file, or
prints the corners of the drawn hull of a model as JSON.

Usage: python -I worlddb.py <world.db> <x> <y> <radius> <out.obj> [interior] [names]
       python -I worlddb.py <world.db> --model <model> <out.obj>
       python -I worlddb.py <world.db> --hull <model>

`names` groups the faces by the name of their surface, such as `TARMAC`, rather than by its group, and
`--model` writes the collision of one model round its own origin.

The OBJ keeps the surface group of each face as its material (`usemtl grass`, `usemtl concrete`), so a
renderer can tell the ground from the walls. Boxes and spheres of the models are written as meshes too.
"""
import json
import math
import struct
import sys


class Reader:
    def __init__(self, data):
        self.data = data
        self.at = 0

    def take(self, fmt):
        values = struct.unpack_from("<" + fmt, self.data, self.at)
        self.at += struct.calcsize("<" + fmt)
        return values

    def text(self):
        size, = self.take("B")
        value = self.data[self.at:self.at + size].decode("latin-1")
        self.at += size
        return value


def read(path):
    with open(path, "rb") as handle:
        r = Reader(handle.read())
    magic = r.data[:4]
    r.at = 4
    if magic != b"PHDB":
        raise SystemExit("not a world.db")
    version, surfaces, models, placements, waters = r.take("5I")
    groups = []
    names = []
    marks = []
    for _ in range(surfaces):
        names.append(r.text())
        groups.append(r.text())
        marks.append(r.take("2fI")[2])
    shapes = {}
    for _ in range(models):
        model, flags, _ = r.take("HBB")
        r.take("10f")
        if flags & 1:
            r.take("7f4B")
        spheres, boxes, vertices, faces = r.take("HHII")
        shape = {"spheres": [r.take("4fB") for _ in range(spheres)], "boxes": [r.take("6fB") for _ in range(boxes)]}
        raw = r.take("%dh" % (vertices * 3))
        shape["vertices"] = [(raw[i] / 128.0, raw[i + 1] / 128.0, raw[i + 2] / 128.0) for i in range(0, len(raw), 3)]
        shape["faces"] = [r.take("3HB") for _ in range(faces)]
        shapes[model] = shape
    objects = [r.take("HBB3f4f") for _ in range(placements)]
    drawn = {}
    for _ in range(waters):
        r.take("B12f")
    if version >= 2:
        for _ in range(2):
            nodes, links = r.take("2I")
            r.at += nodes * 14 + (nodes + 1) * 4 + links * 10
    if version >= 3:
        count, = r.take("I")
        for _ in range(count):
            model, corners = r.take("HH")
            raw = r.take("%df" % (corners * 3))
            drawn[model] = [raw[i:i + 3] for i in range(0, len(raw), 3)]
    read.names = names
    read.flags = marks
    return groups, shapes, objects, drawn


def rotate(q, v):
    x, y, z, w = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty), vy + w * ty + (z * tx - x * tz), vz + w * tz + (x * ty - y * tx))


def box_faces(lo, hi):
    corners = [(lo[0] if i & 1 == 0 else hi[0], lo[1] if i & 2 == 0 else hi[1], lo[2] if i & 4 == 0 else hi[2]) for i in range(8)]
    quads = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
    return corners, [t for a, b, c, d in quads for t in ((a, b, c), (a, c, d))]


def sphere_faces(centre, radius, rings=8, sides=12):
    points = [(centre[0], centre[1], centre[2] + radius)]
    for i in range(1, rings):
        theta = math.pi * i / rings
        for j in range(sides):
            phi = 2.0 * math.pi * j / sides
            points.append((centre[0] + radius * math.sin(theta) * math.cos(phi), centre[1] + radius * math.sin(theta) * math.sin(phi), centre[2] + radius * math.cos(theta)))
    points.append((centre[0], centre[1], centre[2] - radius))
    faces = []
    last = len(points) - 1
    for j in range(sides):
        faces.append((0, 1 + j, 1 + (j + 1) % sides))
        faces.append((last, 1 + (rings - 2) * sides + (j + 1) % sides, 1 + (rings - 2) * sides + j))
    for i in range(rings - 2):
        for j in range(sides):
            a = 1 + i * sides + j
            b = 1 + i * sides + (j + 1) % sides
            faces.append((a, a + sides, b + sides))
            faces.append((a, b + sides, b))
    return points, faces


def parts_of(shape):
    """The faces, boxes and spheres of a model as triangles with their surfaces."""
    parts = [(shape["vertices"], [(a, b, c) for a, b, c, _ in shape["faces"]], [s for _, _, _, s in shape["faces"]])]
    for bx0, by0, bz0, bx1, by1, bz1, surface in shape["boxes"]:
        corners, faces = box_faces((bx0, by0, bz0), (bx1, by1, bz1))
        parts.append((corners, faces, [surface] * len(faces)))
    for sx, sy, sz, sr, surface in shape["spheres"]:
        points, faces = sphere_faces((sx, sy, sz), sr)
        parts.append((points, faces, [surface] * len(faces)))
    return parts


def main():
    if sys.argv[2] == "--hull":
        print(json.dumps(read(sys.argv[1])[3][int(sys.argv[3])]))
        return
    if sys.argv[2] == "--model":
        groups, shapes, _, _ = read(sys.argv[1])
        by_group = {}
        for vertices, faces, surfaces in parts_of(shapes[int(sys.argv[3])]):
            for (a, b, c), surface in zip(faces, surfaces):
                by_group.setdefault(groups[surface] or "default", []).append((vertices[a], vertices[b], vertices[c]))
        write(sys.argv[4], by_group, "# collision of model %s from world.db" % sys.argv[3])
        return
    path, x, y, radius, out = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]), sys.argv[5]
    interior = int(sys.argv[6]) if len(sys.argv) > 6 else 0
    by_name = len(sys.argv) > 7 and sys.argv[7] == "names"
    groups, shapes, objects, _ = read(path)
    labels = read.names if by_name else groups
    by_group = {}
    for model, inside, _, px, py, pz, qx, qy, qz, qw in objects:
        if inside != interior or math.hypot(px - x, py - y) > radius + 120.0:
            continue
        shape = shapes.get(model)
        if shape is None:
            continue
        place = lambda v: tuple(a + b for a, b in zip(rotate((qx, qy, qz, -qw), v), (px, py, pz)))
        for vertices, faces, surfaces in parts_of(shape):
            world = [place(v) for v in vertices]
            for (a, b, c), surface in zip(faces, surfaces):
                tri = (world[a], world[b], world[c])
                if all(math.hypot(p[0] - x, p[1] - y) > radius for p in tri):
                    continue
                group = labels[surface] if surface < len(labels) else "default"
                by_group.setdefault(group or "default", []).append(tri)
    write(out, by_group, "# collision of the map within %.0f m of %.1f, %.1f from world.db" % (radius, x, y))


def write(out, by_group, title):
    with open(out, "w", newline="\n") as handle:
        handle.write(title + "\n")
        index = 1
        total = 0
        for group in sorted(by_group):
            handle.write("o %s\nusemtl %s\n" % (group, group))
            for tri in by_group[group]:
                for p in tri:
                    handle.write("v %.3f %.3f %.3f\n" % p)
                handle.write("f %d %d %d\n" % (index, index + 1, index + 2))
                index += 3
                total += 1
    print("%d faces in %d surface groups: %s" % (total, len(by_group), ", ".join("%s %d" % (g, len(t)) for g, t in sorted(by_group.items()))))


if __name__ == "__main__":
    main()
