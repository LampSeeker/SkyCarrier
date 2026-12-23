"""Imports the pieces that Art/build_wreck.py makes into /Game/Models. Leaves every other asset alone."""
import unreal

assets = unreal.EditorAssetLibrary
art = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir()) + "Art/"
for name in [f"Wreck{i}" for i in range(7)] + ["Plate"]:
    options = unreal.FbxImportUI()
    options.set_editor_properties({"import_mesh": True, "import_materials": False, "import_textures": False, "import_as_skeletal": False,
                                   "mesh_type_to_import": unreal.FBXImportType.FBXIT_STATIC_MESH})
    options.static_mesh_import_data.set_editor_properties({"combine_meshes": True, "auto_generate_collision": False})
    task = unreal.AssetImportTask()
    # Unreal's Y is Blender's -Y: piece 0 has to be the left tip here.
    file = f"Wreck{6 - int(name[5:])}" if name != "Plate" else name
    task.set_editor_properties({"filename": f"{art}{file}.fbx", "destination_path": "/Game/Models", "destination_name": name,
                                "automated": True, "replace_existing": True, "save": False, "options": options})
    unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks([task])
    mesh = unreal.load_asset(f"/Game/Models/{name}")
    if not mesh:
        raise RuntimeError(f"cannot import {file}")
    for i, slot in enumerate(mesh.static_materials):
        paint = unreal.load_asset(f"/Game/Materials/MI_{str(slot.material_slot_name).split('.')[0].split('_')[0]}")
        if not paint:
            raise RuntimeError(f"{name}: no material for the slot {slot.material_slot_name}")
        mesh.set_material(i, paint)
    nanite = mesh.get_editor_property("nanite_settings")
    nanite.set_editor_property("enabled", True)
    mesh.set_editor_property("nanite_settings", nanite)
    box = mesh.get_bounding_box()
    middle = (box.min.y + box.max.y) / 2
    unreal.log(f"MODEL {name} y {box.min.y:.0f} to {box.max.y:.0f}, slots {[str(s.material_slot_name) for s in mesh.static_materials]}")
    if name != "Plate" and abs(middle - (-47500, -33500, -18650, 0, 18650, 33500, 47500)[int(name[5:])]) > 1500:
        raise RuntimeError(f"{name} is not where it belongs: {middle}")
    assets.save_loaded_asset(mesh)
unreal.log("WRECK_ASSETS_OK")
