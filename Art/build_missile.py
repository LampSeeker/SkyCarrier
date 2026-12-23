"""Turns reference/missile/aim_120b_amraam.fbx into Missile.fbx (nose along +X, metres, centred) and 1K texture maps.

blender -b --factory-startup -P build_missile.py [-- preview.png]
"""
import os
import sys

import bpy
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.fbx(filepath=os.path.join(HERE, "../../../reference/missile/aim_120b_amraam.fbx"))
obj = next(o for o in bpy.data.objects if o.type == "MESH")
obj.data.transform(obj.matrix_world)
obj.parent = None
obj.matrix_world = Matrix()
obj.name = "Missile"

# The nose is the pointed end: the thinner of the two last 3 % of the length.
ys = [v.co.y for v in obj.data.vertices]
low, high = min(ys), max(ys)
tip = .03 * (high - low)
def girth(near):
    return max(Vector((v.co.x, v.co.z)).length for v in obj.data.vertices if near(v.co.y))
sign = 1 if girth(lambda y: y > high - tip) < girth(lambda y: y < low + tip) else -1
obj.data.transform(Matrix(((0, sign, 0, 0), (-sign, 0, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1))) @ Matrix.Translation((0, -(low + high) / 2, 0)))
obj.data.update()

for image, out in (("MissileColor.png", "d"), ("MissileMetallic", "m"), ("MissileRoughness", "r")):
    i = bpy.data.images[image]
    i.scale(1024, 1024)
    i.file_format = "PNG"
    i.save(filepath=os.path.join(HERE, f"Missile_{out}.png"))

obj.select_set(True)
bpy.context.view_layer.objects.active = obj
bpy.ops.export_scene.fbx(filepath=os.path.join(HERE, "Missile.fbx"), use_selection=True, object_types={"MESH"},
                         axis_forward="-Z", axis_up="Y", apply_unit_scale=True, apply_scale_options="FBX_SCALE_NONE",
                         mesh_smooth_type="FACE", bake_anim=False, add_leaf_bones=False)
print("EXPORTED Missile", [round(v, 2) for v in obj.dimensions], "nose sign", sign)
assert abs(obj.dimensions.x - 3.65) < .05, obj.dimensions[:]

if "--" in sys.argv:
    scene = bpy.context.scene
    cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
    scene.collection.objects.link(cam)
    scene.camera = cam
    cam.location = (2.2, -3.2, 1.6)
    cam.rotation_euler = (-cam.location).to_track_quat("-Z", "Y").to_euler()
    scene.render.engine = "BLENDER_WORKBENCH"
    scene.display.shading.color_type = "TEXTURE"
    scene.render.resolution_x, scene.render.resolution_y = 1200, 700
    scene.render.filepath = sys.argv[sys.argv.index("--") + 1]
    bpy.ops.render.render(write_still=True)
