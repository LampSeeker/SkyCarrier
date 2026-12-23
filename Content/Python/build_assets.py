"""Imports Art/*.fbx, creates the materials and the Sky map. Overwrites /Game/Models, /Game/Materials and /Game/Maps/Sky."""
import unreal

mel = unreal.MaterialEditingLibrary
tools = unreal.AssetToolsHelpers.get_asset_tools()
assets = unreal.EditorAssetLibrary
P = unreal.MaterialProperty


def material(name, **props):
    path = f"/Game/Materials/{name}"
    if assets.does_asset_exist(path):
        assets.delete_asset(path)
    mat = tools.create_asset(name, "/Game/Materials", unreal.Material, unreal.MaterialFactoryNew())
    for key, value in props.items():
        mat.set_editor_property(key, value)
    return mat


def node(mat, cls, **props):
    n = mel.create_material_expression(mat, cls)
    for key, value in props.items():
        n.set_editor_property(key, value)
    return n


def custom_input(name):
    item = unreal.CustomInput()
    item.set_editor_property("input_name", name)
    return item


def custom(mat, code, size, **inputs):
    n = node(mat, unreal.MaterialExpressionCustom, code=code,
             output_type=getattr(unreal.CustomMaterialOutputType, f"CMOT_FLOAT{size}"),
             inputs=[custom_input(k) for k in inputs])
    for key, (source, pin) in inputs.items():
        if not mel.connect_material_expressions(source, pin, n, key):
            raise RuntimeError(f"cannot connect {key}")
    return n


def finish(mat, **outputs):
    for key, (source, pin) in outputs.items():
        if not mel.connect_material_property(source, pin, getattr(P, f"MP_{key}")):
            raise RuntimeError(f"cannot connect {key} of {mat.get_name()}")
    mel.recompile_material(mat)
    assets.save_loaded_asset(mat)


def scalar(mat, value, name=None):
    if name:
        return node(mat, unreal.MaterialExpressionScalarParameter, parameter_name=name, default_value=value)
    return node(mat, unreal.MaterialExpressionConstant, r=value)


# Hull: painted metal with panel joints and streaks along the airflow. UVs are 20 m per unit.
m = material("M_Hull")
uv = node(m, unreal.MaterialExpressionTextureCoordinate)
paint = node(m, unreal.MaterialExpressionVectorParameter, parameter_name="Color", default_value=unreal.LinearColor(0.5, 0.5, 0.5, 1))
detail = custom(m, """
struct N {
    float hash(float2 p) { p = frac(p * float2(0.1031, 0.1030)); p += dot(p, p.yx + 33.33); return frac((p.x + p.y) * p.x); }
    float noise(float2 p) { float2 i = floor(p), f = frac(p); f *= f * (3 - 2 * f);
        return lerp(lerp(hash(i), hash(i + float2(1, 0)), f.x), lerp(hash(i + float2(0, 1)), hash(i + 1), f.x), f.y); }
    float seam(float2 p, float w) { float2 e = min(frac(p), 1 - frac(p)), d = fwidth(p);
        return (1 - saturate(min(e.x / (w + d.x), e.y / (w + d.y)))) * saturate(1 - max(d.x, d.y) * 2); }
} n;
float2 p = UV + 500;
float2 panel = float2(p.x, p.y + 0.5 * floor(p.x));
float tone = n.hash(floor(panel)) * 0.07 + n.hash(floor(panel * float2(2, 3)) + 7) * 0.05;
float streak = n.noise(p * float2(0.5, 9)) * n.noise(p * float2(0.25, 2.3) + 40) * 0.22;
float joints = n.seam(panel, 0.006) * 0.3 + n.seam(panel * float2(2, 3), 0.008) * 0.12;
return 1 + Panels * (0.04 + tone - streak - joints);
""", 1, UV=(uv, ""), Panels=(scalar(m, 1, "Panels"), ""))
color = custom(m, "return Paint * Detail;", 3, Paint=(paint, ""), Detail=(detail, ""))
glow = custom(m, "return Paint * Glow;", 3, Paint=(paint, ""), Glow=(scalar(m, 0, "Glow"), ""))
rough = custom(m, "return 0.5 - 0.35 * (Detail - 1);", 1, Detail=(detail, ""))
finish(m, BASE_COLOR=(color, ""), EMISSIVE_COLOR=(glow, ""), METALLIC=(scalar(m, 0.15), ""), ROUGHNESS=(rough, ""))

for name, rgb, panels, light in (
        ("Hull", (0.56, 0.555, 0.54), 1, 0), ("Beige", (0.44, 0.41, 0.375), 1, 0), ("Edge", (0.2, 0.2, 0.2), 1, 0), ("Grey", (0.2, 0.2, 0.21), 0, 0),
        ("Dark", (0.02, 0.02, 0.023), 0, 0), ("Yellow", (0.75, 0.42, 0.01), 0, 0), ("Light", (1, 0.35, 0.08), 0, 60)):
    path = f"/Game/Materials/MI_{name}"
    if assets.does_asset_exist(path):
        assets.delete_asset(path)
    inst = tools.create_asset(f"MI_{name}", "/Game/Materials", unreal.MaterialInstanceConstant, unreal.MaterialInstanceConstantFactoryNew())
    mel.set_material_instance_parent(inst, m)
    mel.set_material_instance_vector_parameter_value(inst, "Color", unreal.LinearColor(*rgb, 1))
    mel.set_material_instance_scalar_parameter_value(inst, "Panels", panels)
    mel.set_material_instance_scalar_parameter_value(inst, "Glow", light)
    mel.update_material_instance(inst)
    assets.save_loaded_asset(inst)

# X-47B with its own texture maps, tinted dark red for the enemy.
skins = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir()) + "../../reference/x-47b/northrop-grumman-x-47b/textures/"
textures = {}
for key in ("d", "n", "s"):
    task = unreal.AssetImportTask()
    task.set_editor_properties({"filename": f"{skins}x47b_{key}.png", "destination_path": "/Game/Models", "destination_name": f"T_Drone_{key}",
                                "automated": True, "replace_existing": True, "save": False})
    tools.import_asset_tasks([task])
    texture = textures[key] = unreal.load_asset(f"/Game/Models/T_Drone_{key}")
    if not texture:
        raise RuntimeError(f"cannot import x47b_{key}.png")
    texture.set_editor_property("srgb", key == "d")
    if key == "n":
        texture.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_NORMALMAP)
    assets.save_loaded_asset(texture)
m = material("M_Drone")
S = unreal.MaterialSamplerType
base = node(m, unreal.MaterialExpressionTextureSample, texture=textures["d"], sampler_type=S.SAMPLERTYPE_COLOR)
bump = node(m, unreal.MaterialExpressionTextureSample, texture=textures["n"], sampler_type=S.SAMPLERTYPE_NORMAL)
gloss = node(m, unreal.MaterialExpressionTextureSample, texture=textures["s"], sampler_type=S.SAMPLERTYPE_LINEAR_COLOR)
tint = node(m, unreal.MaterialExpressionVectorParameter, parameter_name="Color", default_value=unreal.LinearColor(1, 1, 1, 1))
color = custom(m, "return Base * Tint;", 3, Base=(base, "RGB"), Tint=(tint, ""))
rough = custom(m, "return 0.65 - 0.3 * Gloss.r;", 1, Gloss=(gloss, "RGB"))
finish(m, BASE_COLOR=(color, ""), NORMAL=(bump, "RGB"), ROUGHNESS=(rough, ""), METALLIC=(scalar(m, 0.1), ""))
for name, rgb in (("Drone", (0.4, 0.4, 0.4)), ("Hostile", (0.3, 0.045, 0.03))):
    path = f"/Game/Materials/MI_{name}"
    if assets.does_asset_exist(path):
        assets.delete_asset(path)
    inst = tools.create_asset(f"MI_{name}", "/Game/Materials", unreal.MaterialInstanceConstant, unreal.MaterialInstanceConstantFactoryNew())
    mel.set_material_instance_parent(inst, m)
    mel.set_material_instance_vector_parameter_value(inst, "Color", unreal.LinearColor(*rgb, 1))
    mel.update_material_instance(inst)
    assets.save_loaded_asset(inst)

# Trails, beams and explosions.
m = material("M_Glow", blend_mode=unreal.BlendMode.BLEND_ADDITIVE, shading_model=unreal.MaterialShadingModel.MSM_UNLIT, two_sided=True)
tint = node(m, unreal.MaterialExpressionVectorParameter, parameter_name="Color", default_value=unreal.LinearColor(1, 3, 6, 1))
mel.set_material_usage(m, unreal.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)  # gun rounds
finish(m, EMISSIVE_COLOR=(tint, ""), OPACITY=(scalar(m, 1, "Opacity"), ""))

# Shield: hexagons brightening towards the rim.
m = material("M_Shield", blend_mode=unreal.BlendMode.BLEND_ADDITIVE, shading_model=unreal.MaterialShadingModel.MSM_UNLIT, two_sided=True)
rim = node(m, unreal.MaterialExpressionFresnel, exponent=3.0, base_reflect_fraction=0.02)
uv = node(m, unreal.MaterialExpressionTextureCoordinate)
time = node(m, unreal.MaterialExpressionTime)
hexes = custom(m, """
float2 p = UV * float2(110, 48);
float2 s = float2(1, 1.7320508);
float4 c = floor(float4(p, p - float2(0.5, 1)) / s.xyxy) + 0.5;
float4 h = float4(p - c.xy * s, p - (c.zw + 0.5) * s);
float2 q = abs(dot(h.xy, h.xy) < dot(h.zw, h.zw) ? h.xy : h.zw);
float edge = smoothstep(0.42, 0.5, max(dot(q, s * 0.5), q.x));
float pulse = 0.7 + 0.3 * sin(UV.y * 60 - T * 3);
return float3(0.08, 0.5, 1.0) * (Rim * 2.2 + edge * (0.10 + 0.5 * Rim) * pulse + Hit * (0.12 + edge * 0.6));
""", 3, UV=(uv, ""), T=(time, ""), Rim=(rim, ""), Hit=(scalar(m, 0, "Hit"), ""))
finish(m, EMISSIVE_COLOR=(hexes, ""), OPACITY=(scalar(m, 1), ""))

# Ocean: summed waves that flatten out with distance.
m = material("M_Ocean", tangent_space_normal=False)
wp = node(m, unreal.MaterialExpressionWorldPosition)
depth = node(m, unreal.MaterialExpressionPixelDepth)
time = node(m, unreal.MaterialExpressionTime)
normal = custom(m, """
float2 p = float2(WP.x, WP.y) / 100;
float2 slope = 0;
float2 dir = float2(0.8, 0.6);
float k = 0.012, amp = 0.05;
for (int i = 0; i < 9; i++)
{
    float a = dot(p, dir) * k + T * sqrt(9.8 * k) + sin(dot(p, dir.yx) * k * 0.37);
    slope += dir * cos(a) * amp * saturate(1.2 - Depth / 100 * k * 0.02);
    dir = float2(dir.x * -0.737 - dir.y * 0.676, dir.x * 0.676 + dir.y * -0.737);
    k *= 1.62; amp *= 0.9;
}
return normalize(float3(-slope, 1));
""", 3, WP=(wp, ""), Depth=(depth, ""), T=(time, ""))
blue = node(m, unreal.MaterialExpressionConstant3Vector, constant=unreal.LinearColor(0.003, 0.028, 0.075, 1))
finish(m, BASE_COLOR=(blue, ""), NORMAL=(normal, ""), ROUGHNESS=(scalar(m, 0.22), ""), SPECULAR=(scalar(m, 0.4), ""))

# Models. Slot names match the MI_ instances above.
art = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir()) + "Art/"
for name, size in (("Carrier", (17700, 110040)), ("Propeller", (29, 200)), ("Drone", (860, 735)), ("DroneWingL", (344, 404)), ("DroneWingR", (344, 404)), ("DroneFolded", (860, 760)), ("Shield", (200, 200))):
    options = unreal.FbxImportUI()
    options.set_editor_properties({"import_mesh": True, "import_materials": False, "import_textures": False, "import_as_skeletal": False,
                                   "mesh_type_to_import": unreal.FBXImportType.FBXIT_STATIC_MESH})
    options.static_mesh_import_data.set_editor_properties({"combine_meshes": True, "auto_generate_collision": False})
    task = unreal.AssetImportTask()
    task.set_editor_properties({"filename": f"{art}{name}.fbx", "destination_path": "/Game/Models", "destination_name": name,
                                "automated": True, "replace_existing": True, "save": False, "options": options})
    tools.import_asset_tasks([task])
    mesh = unreal.load_asset(f"/Game/Models/{name}")
    if not mesh:
        raise RuntimeError(f"cannot import {name}")
    for i, slot in enumerate(mesh.static_materials):
        path = "/Game/Materials/M_Shield" if name == "Shield" else f"/Game/Materials/MI_{slot.material_slot_name}"
        mesh.set_material(i, unreal.load_asset(path))
    if name != "Shield":  # Nanite does not draw translucent materials
        nanite = mesh.get_editor_property("nanite_settings")
        nanite.set_editor_property("enabled", True)
        mesh.set_editor_property("nanite_settings", nanite)
    box = mesh.get_bounding_box()
    got = (box.max.x - box.min.x, box.max.y - box.min.y)
    unreal.log(f"MODEL {name} {got} {[str(q.material_slot_name) for q in mesh.static_materials]}")
    if any(abs(g - w) > w * 0.02 for g, w in zip(got, size)):
        raise RuntimeError(f"{name} imported at {got} cm, expected {size}")
    assets.save_loaded_asset(mesh)

# Map: a cloud deck between the sea and the carrier.
levels = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
actors = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
if assets.does_asset_exist("/Game/Maps/Sky"):
    levels.load_level("/Game/Maps/Sky")
    for actor in actors.get_all_level_actors():
        actors.destroy_actor(actor)
elif not levels.new_level("/Game/Maps/Sky"):
    raise RuntimeError("cannot create the map")


def spawn(cls, z=0, rot=None):
    return actors.spawn_actor_from_class(cls, unreal.Vector(0, 0, z), rot or unreal.Rotator(0, 0, 0))


sun = spawn(unreal.DirectionalLight, rot=unreal.Rotator(roll=0, pitch=-38, yaw=-140)).get_component_by_class(unreal.DirectionalLightComponent)
sun.set_mobility(unreal.ComponentMobility.MOVABLE)
sun.set_editor_properties({"intensity": 9.0, "atmosphere_sun_light": True, "cast_cloud_shadows": True})
spawn(unreal.SkyAtmosphere)
sky = spawn(unreal.SkyLight).get_component_by_class(unreal.SkyLightComponent)
sky.set_mobility(unreal.ComponentMobility.MOVABLE)
sky.set_editor_property("real_time_capture", True)
cloud = spawn(unreal.VolumetricCloud).get_component_by_class(unreal.VolumetricCloudComponent)
cloud.set_editor_properties({"layer_bottom_altitude": 1.2, "layer_height": 2.6, "tracing_max_distance": 90.0})
fog = spawn(unreal.ExponentialHeightFog).get_component_by_class(unreal.ExponentialHeightFogComponent)
fog.set_editor_properties({"fog_density": 0.002, "fog_height_falloff": 0.02})

volume = spawn(unreal.PostProcessVolume)
volume.set_editor_property("unbound", True)
s = volume.get_editor_property("settings")
for key, value in {"auto_exposure_min_brightness": 0.6, "auto_exposure_max_brightness": 3.0, "bloom_intensity": 0.7}.items():
    s.set_editor_property("override_" + key, True)
    s.set_editor_property(key, value)
volume.set_editor_property("settings", s)

# The carrier moves and sizes this disc. shortcut: no real waves, use the Water plugin if ships or shorelines are added.
sea = spawn(unreal.StaticMeshActor)
sea.set_actor_label("Sea")
sea.set_editor_property("tags", ["Sea"])
sea.set_actor_scale3d(unreal.Vector(250000, 250000, 0.01))
mesh = sea.static_mesh_component
mesh.set_static_mesh(unreal.load_asset("/Engine/BasicShapes/Cylinder"))
mesh.set_material(0, unreal.load_asset("/Game/Materials/M_Ocean"))
mesh.set_cast_shadow(False)
mesh.set_mobility(unreal.ComponentMobility.MOVABLE)

spawn(unreal.PlayerStart, z=520000)
if not levels.save_current_level():
    raise RuntimeError("cannot save the map")
unreal.log("SKY_ASSETS_OK")
