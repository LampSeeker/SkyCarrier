"""Breaks Carrier.fbx into the seven pieces it comes apart in, with torn edges and bare ribs, and makes one loose hull plate.

blender -b --factory-startup --python-exit-code 1 -P Art/build_wreck.py [-- PREVIEW.png]

Every piece keeps the ship's origin, so that together they stand exactly where the whole ship stood.
"""
import math
import os
import random
import sys

import bmesh
import bpy
from mathutils import Vector

HERE = os.path.dirname(os.path.abspath(__file__))
CUTS = (-405, -258, -115, 115, 258, 405)  # m from the middle, between the engines
random.seed(7)


def tear(x, cut):
    """How far the edge strays from the cut at this X: big teeth with small ones on them."""
    return sum(a * math.sin(x * f + cut * k) for a, f, k in ((4.2, .23, 1), (2.6, .61, 2), (1.5, 1.7, 3)))


def cut(mesh, at, side):
    """Drops what lies beyond the torn edge and closes the hole. The mesh is sheared by the edge's shape, cut straight, and sheared back."""
    reach = 14
    for i in range(-60, 60):  # vertices for the teeth to bend at
        near = [f for f in mesh.faces if any(abs(v.co.y - at) < reach * 2 for v in f.verts)]
        geometry = near + list({e for f in near for e in f.edges}) + list({v for f in near for v in f.verts})
        if geometry:
            bmesh.ops.bisect_plane(mesh, geom=geometry, plane_co=(i * 2.5, 0, 0), plane_no=(1, 0, 0))
    shift = {}
    for v in mesh.verts:
        fade = max(0, 1 - abs(v.co.y - at) / (reach * 3))
        shift[v] = tear(v.co.x, at) * fade
        v.co.y += shift[v]
    out = bmesh.ops.bisect_plane(mesh, geom=mesh.verts[:] + mesh.edges[:] + mesh.faces[:], plane_co=(0, at, 0), plane_no=(0, side, 0), clear_outer=True)
    rim = [e for e in out["geom_cut"] if isinstance(e, bmesh.types.BMEdge)]
    points = [v for v in out["geom_cut"] if isinstance(v, bmesh.types.BMVert)]
    faces = bmesh.ops.triangle_fill(mesh, edges=rim, use_beauty=True)["geom"] if rim else []
    for f in faces:
        if isinstance(f, bmesh.types.BMFace):
            f.material_index = dark
            f.smooth = False
    for v in mesh.verts:
        v.co.y -= shift[v] if v in shift else tear(v.co.x, at)
    return points


def box(mesh, a, b, thick):
    """A beam from a to b."""
    along = (b - a).normalized()
    p = along.cross(Vector((0, 0, 1))).normalized() * thick / 2
    q = along.cross(p).normalized() * thick / 2
    ring = [[mesh.verts.new(c + s * p + t * q) for s, t in ((-1, -1), (1, -1), (1, 1), (-1, 1))] for c in (a, b)]
    for i in range(4):
        mesh.faces.new((ring[0][i], ring[0][(i + 1) % 4], ring[1][(i + 1) % 4], ring[1][i])).material_index = dark
    for end in ring:
        mesh.faces.new(end).material_index = dark


def ribs(mesh, points, at, side):
    """Spars that held the pieces together, broken off at all lengths, with a few cross members."""
    xs = [v.co.x for v in points]
    low, high = min(xs), max(xs)
    tips = []
    for i in range(11):
        x = low + (high - low) * (i + .7) / 12.4
        zs = [v.co.z for v in points if abs(v.co.x - x) < 4]
        if len(zs) < 2 or max(zs) - min(zs) < 1:
            continue
        for t in (.22, .78):
            z = min(zs) + (max(zs) - min(zs)) * t
            y = at - tear(x, at)
            end = Vector((x + random.uniform(-1, 1), y + side * random.uniform(2, 11), z + random.uniform(-1.2, 1.2)))
            box(mesh, Vector((x, y - side * 5, z)), end, .75)
            tips.append(end)
    for a, b in zip(tips[::2], tips[1::2]):
        if random.random() < .6:
            box(mesh, a - Vector((0, side * 1.6, 0)), b - Vector((0, side * 1.6, 0)), .5)


def export(obj):
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.export_scene.fbx(filepath=os.path.join(HERE, obj.name + ".fbx"), use_selection=True, object_types={"MESH"},
                             axis_forward="-Z", axis_up="Y", apply_unit_scale=True, apply_scale_options="FBX_SCALE_NONE",
                             mesh_smooth_type="FACE", bake_anim=False, add_leaf_bones=False)
    print("EXPORTED", obj.name, [round(v, 1) for v in obj.dimensions], len(obj.data.polygons), "faces")


bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.fbx(filepath=os.path.join(HERE, "Carrier.fbx"))
ship = next(o for o in bpy.context.scene.objects if o.type == "MESH")
bpy.context.view_layer.objects.active = ship
ship.select_set(True)
bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
assert abs(ship.dimensions.y - 1100) < 5, ship.dimensions
dark = next(i for i, m in enumerate(ship.data.materials) if m.name.startswith("Dark"))
pieces = []
for i, (left, right) in enumerate(zip((None, *CUTS), (*CUTS, None))):
    mesh = bmesh.new()
    mesh.from_mesh(ship.data)
    for at, side in ((left, -1), (right, 1)):
        if at is not None:
            ribs(mesh, cut(mesh, at, side), at, side)
    data = ship.data.copy()
    mesh.to_mesh(data)
    mesh.free()
    piece = bpy.data.objects.new(f"Wreck{i}", data)
    bpy.context.scene.collection.objects.link(piece)
    pieces.append(piece)
faces = sum(len(p.data.polygons) for p in pieces)
assert faces > len(ship.data.polygons), faces
bpy.data.objects.remove(ship)

# A bent plate of the skin, torn all round.
mesh = bmesh.new()
grid = [[mesh.verts.new((x * 1.1 + random.uniform(-.4, .4), y * 1.0 + random.uniform(-.4, .4), .25 * math.sin(x * .9) + .1 * y * y / 4 + random.uniform(-.1, .1))) for y in range(-3, 4)] for x in range(-4, 5)]
for i in range(8):
    for j in range(6):
        if (i in (0, 7) or j in (0, 5)) and random.random() < .4:
            continue
        mesh.faces.new((grid[i][j], grid[i + 1][j], grid[i + 1][j + 1], grid[i][j + 1]))
data = bpy.data.meshes.new("Plate")
bmesh.ops.solidify(mesh, geom=mesh.faces[:], thickness=.18)
mesh.to_mesh(data)
data.uv_layers.new()
data.materials.append(pieces[0].data.materials[dark])
plate = bpy.data.objects.new("Plate", data)
bpy.context.scene.collection.objects.link(plate)
for o in (*pieces, plate):
    export(o)

if "--" in sys.argv:
    plate.hide_render = True
    for i, p in enumerate(pieces):
        p.location.y = (i - 3) * 45
    scene = bpy.context.scene
    cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
    scene.collection.objects.link(cam)
    scene.camera = cam
    cam.data.clip_end, cam.data.lens = 10000, 35
    cam.location = (260, 420, 190)
    cam.rotation_euler = (Vector((-30, 200, 0)) - cam.location).to_track_quat("-Z", "Y").to_euler()
    scene.render.engine = "BLENDER_WORKBENCH"
    scene.display.shading.color_type, scene.display.shading.show_cavity, scene.display.shading.show_shadows = "MATERIAL", True, True
    scene.render.resolution_x, scene.render.resolution_y = 1600, 900
    scene.render.filepath = sys.argv[sys.argv.index("--") + 1]
    bpy.ops.render.render(write_still=True)
