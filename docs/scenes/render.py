"""Draws a scene of the wiki with Blender, as STYLE.md sets out.

Usage: blender -b -P render.py -- <scenes.json> <scene name> <map.obj> <out.png> [preview]

Blender renders the map and the marks, then the marks alone (<out>.marks.png), which label.py lays
over the picture at `THROUGH` opacity so the marks the map hides show through it as ghosts. label.py
puts the labels on afterwards, from what this script
writes next to the picture (<out>.labels.json): where each label points on screen and the points of
the marks on screen, which the labels keep clear of. `preview` renders with few samples, to check the
frame in seconds.
"""
import json
import math
import os
import re
import sys

import bmesh
import bpy
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Quaternion, Vector

WIDTH, HEIGHT = 1600, 900
LENS = 35.0
SENSOR = 36.0
BACKGROUND = "#0d1117"
SURFACES = {"ROAD": "#2a3350", "HARD": "#3a4a72", "LOOSE": "#2f4a4a"}
SURFACE_DEFAULT = "#3a4a72"
EDGE = "#5a6a95"
QUERY = "#a878ff"
ANSWER = "#ffffff"
DIRECTION = "#f47230"
REFUSED = "#ff5c7a"
SKY = "#2a3b66"
SKY_STRENGTH = 0.9
SUN_ELEVATION = 40.0
SUN_AZIMUTH = 135.0
SUN_ENERGY = 4.5
GLOW = 1.0
SAMPLES = 96
PREVIEW_SAMPLES = 8

# Sizes of the marks in pixels of the 1600 wide picture, the same in every scene, and of the edges of
# the faces where the marks are.
EDGE_PX = 1.2
TUBE_PX = 2.5
POINT_PX = 6.0
RING_PX = 13.0
RING_LINE_PX = 2.8
ARROW_PX = 130.0

# How much of the frame the marks may take: the rest is room for the labels.
SIDE_ROOM = 0.2
EDGE_ROOM = 0.16


def colour(hexcode, alpha=1.0):
    value = [int(hexcode[i:i + 2], 16) / 255.0 for i in (1, 3, 5)]
    return tuple(c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4 for c in value) + (alpha,)


def surface(name, hexcode):
    material = bpy.data.materials.new(name)
    material.use_nodes = True
    bsdf = material.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = colour(hexcode)
    bsdf.inputs["Roughness"].default_value = 0.92
    bsdf.inputs["Specular IOR Level"].default_value = 0.15
    return material


def glow(name, hexcode, alpha=1.0):
    material = bpy.data.materials.new(name)
    material.use_nodes = True
    nodes = material.node_tree.nodes
    links = material.node_tree.links
    nodes.clear()
    out = nodes.new("ShaderNodeOutputMaterial")
    emission = nodes.new("ShaderNodeEmission")
    emission.inputs["Color"].default_value = colour(hexcode)
    emission.inputs["Strength"].default_value = GLOW
    if alpha >= 1.0:
        links.new(emission.outputs[0], out.inputs[0])
        return material
    clear = nodes.new("ShaderNodeBsdfTransparent")
    mix = nodes.new("ShaderNodeMixShader")
    mix.inputs[0].default_value = alpha
    links.new(clear.outputs[0], mix.inputs[1])
    links.new(emission.outputs[0], mix.inputs[2])
    links.new(mix.outputs[0], out.inputs[0])
    return material


def solid(name, hexcode):
    """A surface of the colour of a mark that still shows light and shade, for a model a call moves."""
    material = surface(name, hexcode)
    bsdf = material.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Emission Color"].default_value = colour(hexcode)
    bsdf.inputs["Emission Strength"].default_value = 0.35
    return material


def drawn():
    """The drawn hulls of world.db, which A3D_DB names, read once."""
    if not hasattr(drawn, "hulls"):
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import worlddb
        drawn.hulls = worlddb.read(os.environ["A3D_DB"])[3]
    return drawn.hulls


def vehicle(model):
    """The hull of the collision of a vehicle, which the component keeps in src/vehicleshapes.hpp."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src", "vehicleshapes.hpp")
    with open(path, encoding="utf-8") as handle:
        starts, points = re.findall(r"= \{ \{(.*?)\} \};", handle.read(), re.S)
    starts = [int(number) for number in re.findall(r"-?\d+", starts)]
    numbers = [int(number) / 100.0 for number in re.findall(r"-?\d+", points)]
    first, last = starts[model - 400:model - 398]
    return [numbers[i * 3:i * 3 + 3] for i in range(first, last)]


def section(obj, cut):
    """Cuts away the map in front of a vertical plane, on the side its normal points to, so the
    camera there sees what lies under a deck or inside a model as a section."""
    mesh = bmesh.new()
    mesh.from_mesh(obj.data)
    geometry = mesh.verts[:] + mesh.edges[:] + mesh.faces[:]
    bmesh.ops.bisect_plane(mesh, geom=geometry, plane_co=Vector(cut["at"]), plane_no=Vector(cut["normal"]), clear_outer=True)
    mesh.to_mesh(obj.data)
    mesh.free()


def ground(spec):
    """A floor of hard ground in a grid of metres, for a model shown on its own."""
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=spec["size"], y_subdivisions=spec["size"], size=spec["size"], location=(spec.get("x", 0.0), spec.get("y", 0.0), spec["z"]))
    plane = bpy.context.active_object
    plane.name = "HARD"
    return plane


def link(obj):
    bpy.context.scene.collection.objects.link(obj)
    return obj


class Marks:
    """Builds the marks at a size in pixels, from how far each is from the camera."""

    def __init__(self, camera):
        self.camera = camera
        self.edges = []
        self.materials = {
            "query": glow("query", QUERY),
            "faint": glow("faint", QUERY, 0.35),
            "answer": glow("answer", ANSWER),
            "inside": glow("inside", BACKGROUND),
            "direction": glow("direction", DIRECTION),
            "refused": glow("refused", REFUSED),
            "solid": solid("solid", QUERY),
        }

    def pixel(self, at):
        return (Vector(at) - self.camera.location).length * SENSOR / LENS / WIDTH

    def tube(self, points, material, px=TUBE_PX):
        middle = sum((Vector(p) for p in points), Vector()) / len(points)
        curve = bpy.data.curves.new("tube", "CURVE")
        curve.dimensions = "3D"
        curve.bevel_depth = px * self.pixel(middle)
        curve.bevel_resolution = 4
        spline = curve.splines.new("POLY")
        spline.points.add(len(points) - 1)
        for point, at in zip(spline.points, points):
            point.co = (at[0], at[1], at[2], 1.0)
        obj = link(bpy.data.objects.new("tube", curve))
        obj.data.materials.append(self.materials[material])

    def facing(self, obj, at):
        obj.location = at
        obj.rotation_mode = "QUATERNION"
        obj.rotation_quaternion = (self.camera.location - Vector(at)).to_track_quat("Z", "Y")

    def ring(self, at, lift=0.0):
        """A ring a little toward the camera from its point, so the surface it lies on hides none of it,
        and `lift` metres more, out of a sphere round the point."""
        size = self.pixel(at)
        at = Vector(at) + (self.camera.location - Vector(at)).normalized() * (RING_PX * size * 1.2 + lift)
        bpy.ops.mesh.primitive_torus_add(major_radius=RING_PX * size, minor_radius=RING_LINE_PX * size / 2.0, major_segments=48, minor_segments=8)
        torus = bpy.context.active_object
        torus.data.materials.append(self.materials["answer"])
        self.facing(torus, at)
        bpy.ops.mesh.primitive_circle_add(vertices=48, radius=RING_PX * size, fill_type="NGON")
        disc = bpy.context.active_object
        disc.data.materials.append(self.materials["inside"])
        self.facing(disc, at)
        disc.location = Vector(at) + (self.camera.location - Vector(at)).normalized() * 0.01
        torus.visible_shadow = disc.visible_shadow = False

    def point(self, at, material):
        bpy.ops.mesh.primitive_uv_sphere_add(radius=POINT_PX * self.pixel(at), location=at, segments=24, ring_count=12)
        bpy.context.active_object.data.materials.append(self.materials[material])

    def sphere(self, at, radius, material):
        bpy.ops.mesh.primitive_uv_sphere_add(radius=radius, location=at, segments=48, ring_count=24)
        bpy.context.active_object.data.materials.append(self.materials[material])
        bpy.ops.object.shade_smooth()

    def length(self, mark):
        """How long an arrow is: `length` metres, or `ARROW_PX` pixels."""
        return mark["length"] if "length" in mark else ARROW_PX * self.pixel(mark["at"])

    def arrow(self, mark):
        at = Vector(mark["at"])
        way = Vector(mark["dir"]).normalized()
        length = self.length(mark)
        head = min(length * 0.28, ARROW_PX * 0.28 * self.pixel(at))
        shaft = length - head
        self.tube([at, tuple(at + way * shaft)], "direction", TUBE_PX * 1.2)
        bpy.ops.mesh.primitive_cone_add(vertices=24, radius1=head * 0.36, radius2=0.0, depth=head)
        cone = bpy.context.active_object
        cone.data.materials.append(self.materials["direction"])
        cone.location = at + way * (shaft + head / 2.0)
        cone.rotation_mode = "QUATERNION"
        cone.rotation_quaternion = way.to_track_quat("Z", "Y")

    def halo(self, at, radius):
        """A white line round a sphere, for the answer a sweep of it gives."""
        size = self.pixel(at)
        bpy.ops.mesh.primitive_torus_add(major_radius=radius + RING_LINE_PX * size * 2.0, minor_radius=RING_LINE_PX * size / 2.0, major_segments=64, minor_segments=8)
        torus = bpy.context.active_object
        torus.data.materials.append(self.materials["answer"])
        self.facing(torus, at)

    def tip(self, mark):
        """Where an arrow ends, as long as it is drawn."""
        return Vector(mark["at"]) + Vector(mark["dir"]).normalized() * self.length(mark)

    def box(self, low, high):
        """The twelve edges of a box a call gives, in the colour of an answer."""
        corner = lambda i: (high[0] if i & 1 else low[0], high[1] if i & 2 else low[1], high[2] if i & 4 else low[2])
        for a, b in ((0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4), (1, 5), (2, 6), (3, 7)):
            self.tube([corner(a), corner(b)], "answer")

    def model(self, mark, material):
        """A model as the game draws it, the convex hull of its corners in world.db, or a vehicle as it
        collides, turned by `rx`, `ry` and `rz`."""
        corners = vehicle(mark["model"]) if 400 <= mark["model"] <= 611 else drawn()[mark["model"]]
        mesh = bpy.data.meshes.new("model")
        hull = bmesh.new()
        for corner in corners:
            hull.verts.new(corner)
        bmesh.ops.convex_hull(hull, input=hull.verts)
        hull.to_mesh(mesh)
        hull.free()
        obj = link(bpy.data.objects.new("model", mesh))
        obj.location = mark["at"]
        obj.rotation_euler = tuple(math.radians(mark.get(axis, 0.0)) for axis in ("rx", "ry", "rz"))
        obj.data.materials.append(self.materials[material])
        bpy.context.view_layer.update()
        if "rest_on" in mark:
            lowest = min((obj.matrix_world @ vertex.co).z for vertex in mesh.vertices)
            obj.location.z += mark["rest_on"] - lowest
            bpy.context.view_layer.update()
        self.edges += [[obj.matrix_world @ mesh.vertices[end].co for end in edge.vertices] for edge in mesh.edges]

    def cross(self, at, px=11.0):
        size = self.pixel(at)
        for angle in (45.0, -45.0):
            bpy.ops.mesh.primitive_cube_add(size=1.0)
            bar = bpy.context.active_object
            bar.scale = (2.0 * px * size, TUBE_PX * 2.0 * size, TUBE_PX * 2.0 * size)
            bar.data.materials.append(self.materials["refused"])
            self.facing(bar, at)
            bar.rotation_quaternion = bar.rotation_quaternion @ Quaternion((0.0, 0.0, 1.0), math.radians(angle))

    def add(self, mark):
        kind = mark["kind"]
        faint = "faint" if mark.get("faint") else "query"
        if kind == "tube":
            self.tube(mark["points"], faint)
        elif kind == "point":
            self.point(mark["at"], faint)
        elif kind == "ring":
            self.ring(mark["at"], mark.get("lift", 0.0))
        elif kind == "arrow":
            self.arrow(mark)
        elif kind == "model":
            self.model(mark, faint if mark.get("faint") else "solid")
        elif kind == "sphere":
            self.sphere(mark["at"], mark["radius"], faint)
        elif kind == "cross":
            self.cross(mark["at"])
        elif kind == "halo":
            self.halo(mark["at"], mark["radius"])
        elif kind == "box":
            self.box(mark["min"], mark["max"])


def corners(mark):
    """The points of a mark: those of a tube, the corners of a box, or where it is."""
    if mark["kind"] == "box":
        low, high = mark["min"], mark["max"]
        return [(high[0] if i & 1 else low[0], high[1] if i & 2 else low[1], high[2] if i & 4 else low[2]) for i in range(8)]
    return mark.get("points", [])


def marked(scene_data):
    points = []
    for mark in scene_data["marks"]:
        points += [Vector(p) for p in corners(mark)]
        if "at" in mark:
            points.append(Vector(mark["at"]))
    return points


def fits(scene, camera, points):
    for point in points:
        at = world_to_camera_view(scene, camera, point)
        if at.z <= 0.0 or not (SIDE_ROOM <= at.x <= 1.0 - SIDE_ROOM and EDGE_ROOM <= at.y <= 1.0 - EDGE_ROOM):
            return False
    return True


def frame(scene, camera, scene_data):
    """Looks at the marks from the side and height the scene asks, as near as leaves them all on
    screen with room round them for the labels, and no nearer than `least` metres."""
    view = scene_data["camera"]
    points = marked(scene_data)
    target = Vector(view["look"]) if "look" in view else sum(points, Vector()) / len(points)
    azimuth, elevation = math.radians(view["azimuth"]), math.radians(view["elevation"])
    way = Vector((math.cos(azimuth) * math.cos(elevation), math.sin(azimuth) * math.cos(elevation), math.sin(elevation)))
    camera.rotation_quaternion = (-way).to_track_quat("-Z", "Y")
    near, far = 1.0, 500.0
    for _ in range(40):
        distance = (near + far) / 2.0
        camera.location = target + way * distance
        bpy.context.view_layer.update()
        if fits(scene, camera, points):
            far = distance
        else:
            near = distance
    camera.location = target + way * max(far, view.get("least", 0.0))
    bpy.context.view_layer.update()


def on_screen(scene, camera, point):
    at = world_to_camera_view(scene, camera, Vector(point))
    return [at.x * WIDTH, (1.0 - at.y) * HEIGHT]


def traced(scene, camera, scene_data, marks):
    """Points along every mark on screen, every 8 pixels or so, which no label may cover."""
    points = []
    lines = [corners(mark) or ([mark["at"], marks.tip(mark)] if mark["kind"] == "arrow" else [mark["at"]]) for mark in scene_data["marks"]]
    for line in lines + marks.edges:
        for a, b in zip(line, line[1:] or line):
            sa, sb = on_screen(scene, camera, a), on_screen(scene, camera, b)
            steps = max(1, int(math.hypot(sb[0] - sa[0], sb[1] - sa[1]) / 8.0))
            points += [[sa[0] + (sb[0] - sa[0]) * i / steps, sa[1] + (sb[1] - sa[1]) * i / steps] for i in range(steps + 1)]
    return points


def main():
    args = sys.argv[sys.argv.index("--") + 1:]
    scenes, name, obj_path, out = args[:4]
    preview = len(args) > 4
    with open(scenes, encoding="utf-8") as handle:
        scene_data = json.load(handle)[name]

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.samples = PREVIEW_SAMPLES if preview else SAMPLES
    scene.cycles.use_denoising = True
    scene.render.threads_mode = "FIXED"
    scene.render.threads = 4
    scene.render.resolution_x = WIDTH
    scene.render.resolution_y = HEIGHT
    scene.render.image_settings.file_format = "PNG"
    scene.view_settings.view_transform = "Standard"
    scene.view_settings.look = "None"

    world = bpy.data.worlds.new("world")
    scene.world = world
    world.use_nodes = True
    nodes = world.node_tree.nodes
    sky = nodes["Background"]
    sky.inputs["Color"].default_value = colour(SKY)
    sky.inputs["Strength"].default_value = SKY_STRENGTH
    flat = nodes.new("ShaderNodeBackground")
    flat.inputs["Color"].default_value = colour(BACKGROUND)
    path = nodes.new("ShaderNodeLightPath")
    mix = nodes.new("ShaderNodeMixShader")
    world.node_tree.links.new(path.outputs["Is Camera Ray"], mix.inputs[0])
    world.node_tree.links.new(sky.outputs[0], mix.inputs[1])
    world.node_tree.links.new(flat.outputs[0], mix.inputs[2])
    world.node_tree.links.new(mix.outputs[0], nodes["World Output"].inputs[0])

    sun = bpy.data.lights.new("sun", "SUN")
    sun.energy = SUN_ENERGY
    sun.angle = math.radians(6.0)
    sun_obj = link(bpy.data.objects.new("sun", sun))
    sun_obj.rotation_euler = (math.radians(90.0 - SUN_ELEVATION), 0.0, math.radians(SUN_AZIMUTH))

    floor = [ground(scene_data["ground"])] if "ground" in scene_data else []
    bpy.ops.wm.obj_import(filepath=obj_path, forward_axis="Y", up_axis="Z")
    edge = glow("edge", EDGE)
    wires = []
    for obj in [o for o in bpy.context.selected_objects if o.type == "MESH" and o not in floor] + floor:
        if "cut" in scene_data:
            section(obj, scene_data["cut"])
        group = obj.name.split(".")[0]
        obj.data.materials.clear()
        obj.data.materials.append(surface(group, scene_data.get("palette", {}).get(group, SURFACES.get(group, SURFACE_DEFAULT))))
        obj.hide_render = scene_data.get("wire", False) and obj not in floor
        lines = link(obj.copy())
        lines.data = obj.data.copy()
        lines.hide_render = False
        lines.data.materials.clear()
        lines.data.materials.append(edge)
        wire = lines.modifiers.new("edges", "WIREFRAME")
        wire.use_replace = True
        wires.append(wire)
        lines.visible_shadow = False

    camera_data = bpy.data.cameras.new("camera")
    camera_data.lens = LENS
    camera_data.sensor_width = SENSOR
    camera = link(bpy.data.objects.new("camera", camera_data))
    camera.rotation_mode = "QUATERNION"
    scene.camera = camera
    frame(scene, camera, scene_data)

    points = marked(scene_data)
    middle = sum(points, Vector()) / len(points)
    for wire in wires:
        wire.thickness = EDGE_PX * (camera.location - middle).length * SENSOR / LENS / WIDTH

    world_objects = list(scene.objects)
    marks = Marks(camera)
    for mark in scene_data["marks"]:
        marks.add(mark)

    labels = []
    for label in scene_data.get("labels", []):
        at = marks.tip(scene_data["marks"][label["tip"]]) if "tip" in label else label["at"]
        labels.append(dict(label, at=on_screen(scene, camera, at)))
    with open(out + ".labels.json", "w", encoding="utf-8") as handle:
        json.dump({"labels": labels, "marks": traced(scene, camera, scene_data, marks)}, handle)

    scene.render.filepath = out
    bpy.ops.render.render(write_still=True)

    for obj in world_objects:
        obj.hide_render = obj.type == "MESH"
    for name in ("faint",):
        nodes = bpy.data.materials[name].node_tree.nodes
        nodes["Mix Shader"].inputs[0].default_value = 1.0
    scene.render.film_transparent = True
    scene.cycles.samples = PREVIEW_SAMPLES
    scene.render.image_settings.color_mode = "RGBA"
    scene.render.filepath = out + ".marks.png"
    bpy.ops.render.render(write_still=True)


main()
