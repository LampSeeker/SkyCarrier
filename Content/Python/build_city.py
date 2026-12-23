"""Creates /Game/Materials/M_City, the look of the OpenStreetMap buildings, which come as plain white blocks. Leaves every other asset alone."""
import unreal

mel = unreal.MaterialEditingLibrary
assets = unreal.EditorAssetLibrary
PATH = "/Game/Materials/M_City"
if assets.does_asset_exist(PATH):
    assets.delete_asset(PATH)
mat = unreal.AssetToolsHelpers.get_asset_tools().create_asset("M_City", "/Game/Materials", unreal.Material, unreal.MaterialFactoryNew())
code = unreal.CustomMaterialOutputType
wp = mel.create_material_expression(mat, unreal.MaterialExpressionWorldPosition)
normal = mel.create_material_expression(mat, unreal.MaterialExpressionVertexNormalWS)
look = mel.create_material_expression(mat, unreal.MaterialExpressionCustom)
inputs = []
for name in ("WP", "N"):
    i = unreal.CustomInput()
    i.set_editor_property("input_name", name)
    inputs.append(i)
look.set_editor_properties({"output_type": code.CMOT_FLOAT4, "inputs": inputs, "code": """
struct T {
    float hash(float2 p) { p = frac(p * float2(0.1031, 0.1030)); p += dot(p, p.yx + 33.33); return frac((p.x + p.y) * p.x); }
    float noise(float2 p) { float2 i = floor(p), f = frac(p); f *= f * (3 - 2 * f);
        return lerp(lerp(hash(i), hash(i + float2(1, 0)), f.x), lerp(hash(i + float2(0, 1)), hash(i + 1), f.x), f.y); }
} t;
float3 m = WP / 100, n = normalize(N);
float wall = smoothstep(0.7, 0.3, abs(n.z));
float district = t.noise(m.xy / 90 + 500), block = t.noise(m.xy / 35 + 900);
float3 plaster = lerp(float3(0.36, 0.34, 0.31), float3(0.52, 0.50, 0.47), district) * (0.75 + 0.35 * block);
float3 roof = lerp(float3(0.17, 0.18, 0.18), float3(0.30, 0.29, 0.27), block);
float2 p = float2(dot(m.xy, normalize(float2(-n.y, n.x) + 1e-4)) / 3.6, m.z / 3.1); // a window every 3.6 m, a floor every 3.1 m
float2 d = fwidth(p), e = abs(frac(p) - 0.5);
float2 pane = 1 - smoothstep(float2(0.30, 0.24) - d, float2(0.30, 0.24) + d, e);
float glass = lerp(pane.x * pane.y, 0.29, saturate(max(d.x, d.y) * 1.6 - 0.3)); // far away only its share of the wall is left
float3 dark = float3(0.045, 0.06, 0.08) * (0.7 + 0.8 * t.hash(floor(p)) * saturate(1 - max(d.x, d.y) * 2));
return float4(lerp(roof, lerp(plaster, dark, glass), wall), lerp(0.85, 0.3, glass * wall));
"""})
rgb = mel.create_material_expression(mat, unreal.MaterialExpressionComponentMask)
rgb.set_editor_properties({"r": True, "g": True, "b": True, "a": False})
rough = mel.create_material_expression(mat, unreal.MaterialExpressionComponentMask)
rough.set_editor_properties({"r": False, "g": False, "b": False, "a": True})
P = unreal.MaterialProperty
if not all((mel.connect_material_expressions(wp, "", look, "WP"), mel.connect_material_expressions(normal, "", look, "N"),
            mel.connect_material_expressions(look, "", rgb, ""), mel.connect_material_expressions(look, "", rough, ""),
            mel.connect_material_property(rgb, "", P.MP_BASE_COLOR), mel.connect_material_property(rough, "", P.MP_ROUGHNESS))):
    raise RuntimeError("cannot connect M_City")
mel.recompile_material(mat)
assets.save_loaded_asset(mat)
unreal.log("CITY_ASSETS_OK")
