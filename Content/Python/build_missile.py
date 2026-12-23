"""Imports Art/Missile.fbx and its maps with a material of their own. Leaves every other asset alone."""
import unreal

mel = unreal.MaterialEditingLibrary
tools = unreal.AssetToolsHelpers.get_asset_tools()
assets = unreal.EditorAssetLibrary
P = unreal.MaterialProperty
S = unreal.MaterialSamplerType
art = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir()) + "Art/"


def load(file, name, options=None):
    task = unreal.AssetImportTask()
    task.set_editor_properties({"filename": art + file, "destination_path": "/Game/Models", "destination_name": name,
                                "automated": True, "replace_existing": True, "save": False, "options": options})
    tools.import_asset_tasks([task])
    asset = unreal.load_asset(f"/Game/Models/{name}")
    if not asset:
        raise RuntimeError(f"cannot import {file}")
    return asset


if assets.does_asset_exist("/Game/Materials/M_Missile"):
    assets.delete_asset("/Game/Materials/M_Missile")
mat = tools.create_asset("M_Missile", "/Game/Materials", unreal.Material, unreal.MaterialFactoryNew())
for key, output, pin in (("d", P.MP_BASE_COLOR, "RGB"), ("m", P.MP_METALLIC, "R"), ("r", P.MP_ROUGHNESS, "R")):
    texture = load(f"Missile_{key}.png", f"T_Missile_{key}")
    texture.set_editor_property("srgb", key == "d")
    texture.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_DEFAULT if key == "d" else unreal.TextureCompressionSettings.TC_MASKS)
    assets.save_loaded_asset(texture)
    sample = mel.create_material_expression(mat, unreal.MaterialExpressionTextureSample)
    sample.set_editor_property("texture", texture)
    sample.set_editor_property("sampler_type", S.SAMPLERTYPE_COLOR if key == "d" else S.SAMPLERTYPE_MASKS)
    if not mel.connect_material_property(sample, pin, output):
        raise RuntimeError(f"cannot connect {key}")
mel.set_material_usage(mat, unreal.MaterialUsage.MATUSAGE_NANITE)  # else a packaged game draws the default material
mel.recompile_material(mat)
assets.save_loaded_asset(mat)

options = unreal.FbxImportUI()
options.set_editor_properties({"import_mesh": True, "import_materials": False, "import_textures": False, "import_as_skeletal": False,
                               "mesh_type_to_import": unreal.FBXImportType.FBXIT_STATIC_MESH})
options.static_mesh_import_data.set_editor_properties({"combine_meshes": True, "auto_generate_collision": False})
mesh = load("Missile.fbx", "Missile", options)
mesh.set_material(0, mat)
nanite = mesh.get_editor_property("nanite_settings")
nanite.set_editor_property("enabled", True)
mesh.set_editor_property("nanite_settings", nanite)
box = mesh.get_bounding_box()
if abs(box.max.x - box.min.x - 365) > 8:
    raise RuntimeError(f"missile imported {box.max.x - box.min.x} cm long, expected 365")
assets.save_loaded_asset(mesh)
unreal.log("MISSILE_ASSETS_OK")
