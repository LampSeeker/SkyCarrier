"""Creates /Game/Effects: the smoke flipbook, the effect materials and the Niagara systems. Leaves every other asset alone.

The systems are written through the engine's own Niagara toolset, so the editor has to be started with
-EnablePlugins=NiagaraToolsets,ToolsetRegistry (Tests/build_effects.cmd does it). The game itself does not need those plugins.
"""
import json

import unreal

mel = unreal.MaterialEditingLibrary
tools = unreal.AssetToolsHelpers.get_asset_tools()
assets = unreal.EditorAssetLibrary
P = unreal.MaterialProperty
U = unreal.MaterialUsage
HOME = "/Game/Effects"
art = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir()) + "Art/"
if assets.does_directory_exist(HOME):
    assets.delete_directory(HOME)

# ---------------------------------------------------------------- textures
smoke = {}
for key in "PN":
    task = unreal.AssetImportTask()
    task.set_editor_properties({"filename": f"{art}Smoke_{key}.png", "destination_path": HOME, "destination_name": f"T_Smoke_{key}",
                                "automated": True, "replace_existing": True, "save": False})
    tools.import_asset_tasks([task])
    t = smoke[key] = unreal.load_asset(f"{HOME}/T_Smoke_{key}")
    if not t:
        raise RuntimeError(f"cannot import Smoke_{key}.png")
    t.set_editor_properties({"srgb": False, "compression_settings": unreal.TextureCompressionSettings.TC_BC7, "lod_group": unreal.TextureGroup.TEXTUREGROUP_EFFECTS,
                             "address_x": unreal.TextureAddress.TA_CLAMP, "address_y": unreal.TextureAddress.TA_CLAMP})
    assets.save_loaded_asset(t)


# ---------------------------------------------------------------- materials
def material(name, blend, usage, two_sided=False):
    mat = tools.create_asset(name, HOME, unreal.Material, unreal.MaterialFactoryNew())
    mat.set_editor_properties({"blend_mode": blend, "shading_model": unreal.MaterialShadingModel.MSM_UNLIT, "two_sided": two_sided})
    for u in usage:
        mel.set_material_usage(mat, u)
    return mat


def node(mat, cls, **props):
    n = mel.create_material_expression(mat, getattr(unreal, "MaterialExpression" + cls))
    for key, value in props.items():
        n.set_editor_property(key, value)
    return n


def link(a, pin, b, key):
    if not mel.connect_material_expressions(a, pin, b, key):
        raise RuntimeError(f"cannot connect {key}")


def custom(mat, code, size, **inputs):
    def item(k):
        i = unreal.CustomInput()
        i.set_editor_property("input_name", k)
        return i
    n = node(mat, "Custom", code=code, output_type=getattr(unreal.CustomMaterialOutputType, f"CMOT_FLOAT{size}"), inputs=[item(k) for k in inputs])
    for key, (source, pin) in inputs.items():
        link(source, pin, n, key)
    return n


def finish(mat, **outputs):
    for key, (source, pin) in outputs.items():
        if not mel.connect_material_property(source, pin, getattr(P, f"MP_{key}")):
            raise RuntimeError(f"cannot connect {key} of {mat.get_name()}")
    mel.recompile_material(mat)
    assets.save_loaded_asset(mat)


BLEND, ADD = unreal.BlendMode.BLEND_TRANSLUCENT, unreal.BlendMode.BLEND_ADDITIVE

# Smoke and fire. Dynamic parameter: x flipbook frame, y brightness of the fire, z erosion.
m = material("M_Smoke", BLEND, [U.MATUSAGE_NIAGARA_SPRITES])
uv = node(m, "TextureCoordinate")
paint = node(m, "ParticleColor")
drive = node(m, "DynamicParameter")
sun = node(m, "SkyAtmosphereLightDirection")
turned = node(m, "Transform", transform_source_type=unreal.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_WORLD, transform_type=unreal.MaterialVectorCoordTransform.TRANSFORM_TANGENT)
link(sun, "", turned, "")
tex = {k: node(m, "TextureObject", texture=smoke[k], sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR) for k in "PN"}
look = custom(m, """
float f = clamp(Drive.x, 0, 62.99), i = floor(f);
float2 a = (float2(fmod(i, 8), floor(i / 8)) + UV) / 8, b = (float2(fmod(i + 1, 8), floor((i + 1) / 8)) + UV) / 8;
float4 p = lerp(Texture2DSample(P, PSampler, a), Texture2DSample(P, PSampler, b), f - i);
float4 n = lerp(Texture2DSample(N, NSampler, a), Texture2DSample(N, NSampler, b), f - i);
float3 w = Sun * Sun, s = step(0, Sun); // squared parts of a unit vector sum to 1
float lit = dot(w, lerp(float3(n.r, p.g, n.b), float3(p.r, n.g, p.b), s)); // v runs down the picture
float open = (p.r + p.g + p.b + n.r + n.g + n.b) / 6;
float3 smoke = Paint * (float3(3.1, 2.85, 2.5) * lit + float3(0.42, 0.55, 0.75) * open);
float h = n.a;
float3 fire = lerp(lerp(float3(0.55, 0.035, 0.004), float3(1, 0.26, 0.03), saturate(h * 2.4)), float3(1, 0.72, 0.34), saturate(h * 2.2 - 0.9)) * h * h;
return float4(smoke + fire * Drive.y, saturate((p.a - Drive.z) / max(1 - Drive.z, 0.02)) * Fade);
""", 4, UV=(uv, ""), Drive=(drive, "RGBA"), Sun=(turned, ""), Paint=(paint, ""), Fade=(paint, "A"),
              P=(tex["P"], ""), N=(tex["N"], ""))
rgb = node(m, "ComponentMask", r=True, g=True, b=True, a=False)
alpha = node(m, "ComponentMask", r=False, g=False, b=False, a=True)
link(look, "", rgb, "")
link(look, "", alpha, "")
soft = node(m, "DepthFade", fade_distance_default=900.0)  # no hard cut where a puff meets the hull
link(alpha, "", soft, "Opacity")
finish(m, EMISSIVE_COLOR=(rgb, ""), OPACITY=(soft, ""))

# Flashes and sparks: hot in the middle, coloured at the rim.
m = material("M_Flash", ADD, [U.MATUSAGE_NIAGARA_SPRITES])
uv = node(m, "TextureCoordinate")
paint = node(m, "ParticleColor")
look = custom(m, """
float r = saturate(1 - length(UV * 2 - 1));
return Paint * (r * r * r * 0.6 + pow(r, 9) * 2) * Fade;
""", 3, UV=(uv, ""), Paint=(paint, ""), Fade=(paint, "A"))
soft = node(m, "DepthFade", fade_distance_default=1500.0)  # nor where a flash does
faded = node(m, "Multiply")
link(look, "", faded, "A")
link(soft, "", faded, "B")
finish(m, EMISSIVE_COLOR=(faded, ""))

# Smoke and vapour trails: ribbons shaded like a round string of cloud.
m = material("M_Trail", BLEND, [U.MATUSAGE_NIAGARA_RIBBONS], two_sided=True)
uv = node(m, "TextureCoordinate")
paint = node(m, "ParticleColor")
wp = node(m, "WorldPosition")
look = custom(m, """
struct N {
    float hash(float3 p) { p = frac(p * 0.1031); p += dot(p, p.zyx + 31.32); return frac((p.x + p.y) * p.z); }
    float noise(float3 p) { float3 i = floor(p), f = frac(p); f *= f * (3 - 2 * f);
        return lerp(lerp(lerp(hash(i), hash(i + float3(1, 0, 0)), f.x), lerp(hash(i + float3(0, 1, 0)), hash(i + float3(1, 1, 0)), f.x), f.y),
                    lerp(lerp(hash(i + float3(0, 0, 1)), hash(i + float3(1, 0, 1)), f.x), lerp(hash(i + float3(0, 1, 1)), hash(i + 1), f.x), f.y), f.z); }
} n;
float y = UV.y * 2 - 1, body = saturate(1 - y * y);
float3 p = fmod(WP, 1048576) / 700;
float puff = n.noise(p) * 0.65 + n.noise(p * 2.7) * 0.35;
return float4(Paint * lerp(float3(0.75, 0.85, 1.0), float3(2.3, 2.15, 2.0), body * (0.55 + 0.45 * puff)), Fade * body * saturate(body + puff * 1.5 - 0.75));
""", 4, UV=(uv, ""), WP=(wp, ""), Paint=(paint, ""), Fade=(paint, "A"))
rgb = node(m, "ComponentMask", r=True, g=True, b=True, a=False)
alpha = node(m, "ComponentMask", r=False, g=False, b=False, a=True)
link(look, "", rgb, "")
link(look, "", alpha, "")
finish(m, EMISSIVE_COLOR=(rgb, ""), OPACITY=(alpha, ""))

# Engine flames (a cone, tip backwards) and gun rounds (a cylinder, head at +Z): bright core, no hard outline.
for name, along in (("M_Flame", "pow(saturate(0.5 - Z), 1.6) * (1 + 3 * pow(saturate(0.5 - Z), 12))"), ("M_Tracer", "pow(saturate(0.5 + Z), 3)")):
    m = material(name, ADD, [U.MATUSAGE_INSTANCED_STATIC_MESHES])
    tint = node(m, "VectorParameter", parameter_name="Color", default_value=unreal.LinearColor(1, 3, 6, 1))
    power = node(m, "ScalarParameter", parameter_name="Power", default_value=1.0)
    here = node(m, "LocalPosition")
    face = node(m, "Fresnel", exponent=1.0, base_reflect_fraction=0.0)
    look = custom(m, f"float Z = Here.z / 100; float core = 1 - Rim; return Tint * Power * core * core * {along};", 3, Here=(here, ""), Rim=(face, ""), Tint=(tint, ""), Power=(power, ""))
    finish(m, EMISSIVE_COLOR=(look, ""))

# ---------------------------------------------------------------- Niagara
KIT = "NiagaraToolsets.NiagaraToolset_System"
STACK = "/Niagara/DefaultAssets/Templates/"
TYPES = {"float": "/Script/Niagara.NiagaraFloat", "int": "/Script/Niagara.NiagaraInt32", "position": "/Script/Niagara.NiagaraPosition", "color": "/Script/CoreUObject.LinearColor",
         "vec2": "/Script/CoreUObject.Vector2f", "vec3": "/Script/CoreUObject.Vector3f", "vec4": "/Script/CoreUObject.Vector4f"}


def ref(path):
    return {"refPath": path}


def call(tool, **args):
    done = unreal.ToolsetRegistry.execute_tool(KIT, tool, json.dumps(args))
    if done.error:
        raise RuntimeError(f"{tool}: {done.error} {json.dumps(args)[:600]}")
    value = json.loads(done.value) if done.value else {}
    return value.get("returnValue", value)


def hlsl(code):
    return {"struct": ref("/Script/NiagaraEditor.NiagaraExt_StackInputData_HlslExpression"), "value": {"hlslExpression": " ".join(code.split())}}


class System:
    def __init__(self, name, effect_type, reach, **user):
        """`reach`: half size in cm of the box in which it is drawn. `user`: parameter = (type, default)."""
        self.ref = call("CreateNiagaraSystem", AssetName=name, AssetPath=HOME, TemplateSystem=ref(STACK + "Systems/RadialBurst.RadialBurst"))
        self.path = f"{HOME}/{name}"
        for e in call("GetSystemSummary", System=self.ref)["emitters"]:
            call("RemoveEmitter", EmitterToRemove={"system": self.ref, "emitterName": e["emitterName"]})
        if user:
            call("AddUserVariables", System=self.ref, VariablesToAdd=[
                {"name": "User." + k, "type": {"classStructOrEnum": ref(TYPES[t])}, "defaultValue": {"struct": ref(TYPES[t]), "value": v}, "description": ""} for k, (t, v) in user.items()])
        box = {k: {"x": s, "y": s, "z": s} for k, s in (("min", -reach), ("max", reach))}
        call("SetSystemData", System=self.ref, SystemData={"propertyValues": json.dumps(
            {"EffectType": ref(effect_type), "bFixedBounds": True, "FixedBounds": {**box, "isValid": True}, "bRequireCurrentFrameData": False})})

    def emitter(self, name, renderer, look, loop, spawn, birth, life):
        """`loop`: seconds, or 0 for ever. `spawn`: count of a burst, or a rate as a float. `birth`, `life`: lists of {(type, attribute): expression}."""
        at = {"system": self.ref, "emitterName": name}
        call("AddEmitter", System=self.ref, TemplateEmitter=ref(STACK + "Emitters/Minimal.Minimal"), EmitterName=name)
        put = lambda script, module, key, value: call("SetStackInputData", StackInputRef={**at, "scriptName": script, "moduleName": module, "inputNameStack": [key]}, InputData=value)
        switch = lambda enum, n: {"struct": ref("/Script/NiagaraEditor.NiagaraExt_StackInputData_Enum"), "value": {"enum": ref(f"/Niagara/Enums/{enum}.{enum}"), "enumName": f"{enum}::NewEnumerator{n}"}}
        real = lambda v: {"struct": ref(TYPES["float"]), "value": {"value": v}}
        put("EmitterUpdateScript", "EmitterState", "Life Cycle Mode", switch("ENiagaraEmitterLifeCycleMode", 1))  # its own, not the system's
        put("EmitterUpdateScript", "EmitterState", "Loop Behavior", switch("ENiagara_EmitterStateOptions", 1 if loop else 0))
        put("EmitterUpdateScript", "EmitterState", "Loop Duration", real(loop or 1))
        script = {**at, "scriptName": "EmitterUpdateScript"}
        if isinstance(spawn, int):
            call("AddModule", ModuleLocationRef=script, ModuleAsset=ref("/Niagara/Modules/Emitter/SpawnBurst_Instantaneous.SpawnBurst_Instantaneous"))
            put("EmitterUpdateScript", "SpawnBurst_Instantaneous", "Spawn Count", {"struct": ref(TYPES["int"]), "value": {"value": spawn}})
        else:
            call("AddModule", ModuleLocationRef=script, ModuleAsset=ref("/Niagara/Modules/Emitter/SpawnRate.SpawnRate"))
            put("EmitterUpdateScript", "SpawnRate", "SpawnRate", real(spawn))
        for which, groups in (("ParticleSpawnScript", birth), ("ParticleUpdateScript", life)):
            for group in groups:
                made = call("AddSetParametersModule", ModuleLocationRef={**at, "scriptName": which}, Parameters=[
                    {"variable": {"name": k, "type": {"classStructOrEnum": ref(TYPES[t])}}} for t, k in group])
                names = [i["name"] for i in made["inputs"]]
                for _, k in group:
                    key = next(n for n in names if n == k or n.endswith(k.split(".", 1)[1]))
                    put(which, made["moduleName"], key, hlsl(group[(_, k)]))
        if renderer == "Ribbon":
            call("RemoveRenderer", RendererToRemove={**at, "rendererIndex": 0})
            call("AddRenderer", NewRendererLocation=at, RendererClass=ref("/Script/Niagara.NiagaraRibbonRendererProperties"))
        call("SetRendererData", Renderer={**at, "rendererIndex": 0}, RendererData={"propertyValues": json.dumps({"bCastShadows": False, **look})})
        return self


systems = []


def effect_type(name, instances, distance):
    """One-shots and trails are capped so that a big fight cannot flood the screen or the game thread."""
    kind = tools.create_asset(name, HOME, unreal.NiagaraEffectType, unreal.NiagaraEffectTypeFactoryNew())
    s = unreal.NiagaraSystemScalabilitySettings()
    s.set_editor_properties({"cull_by_distance": True, "max_distance": distance, "cull_per_system_max_instance_count": True, "max_system_instances": instances})
    rows = unreal.NiagaraSystemScalabilitySettingsArray()
    rows.set_editor_property("settings", [s])
    kind.set_editor_property("system_scalability_settings", rows)
    assets.save_loaded_asset(kind)
    return f"{HOME}/{name}.{name}"


BURST = effect_type("ET_Burst", 48, 3.0e6)
TRAIL = effect_type("ET_Trail", 160, 3.0e6)
paint = lambda name: {"Material": ref(f"{HOME}/{name}.{name}")}
attr = lambda t, k: (t, "Particles." + k)
LIFE, SIZE, SPIN, COLOR, PLACE, SPEED, DRIVE = (attr("float", "Lifetime"), attr("vec2", "SpriteSize"), attr("float", "SpriteRotation"), attr("color", "Color"),
                                                attr("position", "Position"), attr("vec3", "Velocity"), attr("vec4", "DynamicMaterialParameter"))
START, KICK, LUCK = attr("position", "Start"), attr("vec3", "Kick"), attr("float", "Luck")
# Coasts to a stop against the air: where something thrown at Kick is after its age.
COAST = "Particles.Start + Particles.Kick * (1 - exp(-Particles.Age * {0})) / {0}"
AROUND = "normalize(float3(rand(2.0) - 1.0, rand(2.0) - 1.0, rand(2.0) - 1.0) + 0.001)"


def fireball(system, name, count, seconds, size, spread, dark):
    """Puffs of the simulated explosion: they burn, roll and thin out. Opacity goes, size never shrinks."""
    return system.emitter(name, "Sprite", {**paint("M_Smoke"), "SortMode": "ViewDepth"}, 1, count, [
        {LUCK: "rand(1.0)", SPIN: "rand(360.0)", KICK: f"User.Drift + {AROUND} * rand({spread}.0) * User.Scale"},
        {LIFE: f"{seconds} * (0.75 + 0.5 * Particles.Luck)", START: f"Particles.Position + {AROUND} * rand({size * 0.14:.0f}.0) * User.Scale", COLOR: "float4(0, 0, 0, 0)", SIZE: "float2(1, 1)", DRIVE: "float4(0, 0, 0, 0)"},
    ], [
        {PLACE: COAST.format("1.3") + " + float3(0, 0, 90) * Particles.Age",
         SIZE: f"float2(1, 1) * {size}.0 * User.Scale * (0.75 + 0.4 * Particles.Luck) * (1 + 0.35 * Particles.NormalizedAge)",
         COLOR: f"float4({dark}, min(Particles.Age * 30, 1) * pow(1 - Particles.NormalizedAge, 1.2))",
         DRIVE: "float4(63 * pow(Particles.NormalizedAge, 0.55), 26 * pow(1 - Particles.NormalizedAge, 3), 0.25 * Particles.NormalizedAge, 0)"},
    ])


def flash(system, size, seconds, light):
    return system.emitter("Flash", "Sprite", paint("M_Flash"), 1, 1, [
        {LIFE: f"{seconds}", SIZE: f"float2(1, 1) * {size}.0 * User.Scale", COLOR: f"float4({light}, 1)", SPEED: "User.Drift"},
    ], [
        {PLACE: "Particles.Position + Particles.Velocity * Engine.DeltaTime", COLOR: f"float4({light}, pow(1 - Particles.NormalizedAge, 2))", SIZE: f"float2(1, 1) * {size}.0 * User.Scale * (0.7 + 0.5 * Particles.NormalizedAge)"},
    ])


def sparks(system, count, seconds, speed, width):
    """Glowing splinters, drawn as streaks along their way so that they do not strobe."""
    return system.emitter("Sparks", "Sprite", {**paint("M_Flash"), "Alignment": "VelocityAligned"}, 1, count, [
        {LUCK: "rand(1.0)", KICK: f"User.Drift + {AROUND} * {speed}.0 * (0.25 + rand(0.75)) * User.Scale"},
        {LIFE: f"{seconds} * (0.4 + 0.6 * Particles.Luck)", START: "Particles.Position", SPEED: "Particles.Kick", COLOR: "float4(0, 0, 0, 0)", SIZE: "float2(1, 1)"},
    ], [
        {PLACE: COAST.format("1.6") + " - float3(0, 0, 490) * Particles.Age * Particles.Age", SPEED: "Particles.Kick * exp(-Particles.Age * 1.6) - float3(0, 0, 981) * Particles.Age"},
        {SIZE: f"float2({width}.0, {width}.0 + length(Particles.Velocity) * 0.09) * sqrt(User.Scale)", COLOR: "float4(30, 11 - 7 * Particles.NormalizedAge, 2.4 - 2 * Particles.NormalizedAge, pow(1 - Particles.NormalizedAge, 1.5))"},
    ])


ONE, STILL = ("float", {"value": 1.0}), ("vec3", {"x": 0, "y": 0, "z": 0})
blast = System("NS_Blast", BURST, 60000, Scale=ONE, Drift=STILL)  # a drone or a missile goes up. Scale 1 is about 90 m across
flash(blast, 26000, 0.16, "24, 15, 7")
fireball(blast, "Fireball", 5, 3.0, 12000, 2600, "0.10, 0.095, 0.09")
sparks(blast, 26, 1.5, 26000, 110)
systems.append(blast)

hit = System("NS_Hit", BURST, 30000, Scale=ONE, Drift=STILL)  # a gun round on a hull
flash(hit, 3200, 0.09, "22, 13, 6")
fireball(hit, "Puff", 1, 0.9, 2600, 300, "0.16, 0.15, 0.14")
sparks(hit, 5, 0.6, 9000, 45)
systems.append(hit)

burn = System("NS_Burn", TRAIL, 120000, Scale=ONE, Drift=STILL)  # a wrecked engine: fire at the root, smoke left behind in the air
burn.emitter("Smoke", "Sprite", {**paint("M_Smoke"), "SortMode": "ViewDepth"}, 0, 14.0, [
    {LUCK: "rand(1.0)", SPIN: "rand(360.0)", KICK: f"User.Drift * 0.55 + {AROUND} * rand(900.0) * User.Scale"},
    {LIFE: "3.2 + 1.8 * Particles.Luck", START: "Particles.Position", COLOR: "float4(0, 0, 0, 0)", SIZE: "float2(1, 1)", DRIVE: "float4(0, 0, 0, 0)"},
], [
    {PLACE: COAST.format("0.9") + " + float3(0, 0, 260) * Particles.Age",
     SIZE: "float2(1, 1) * User.Scale * (2600 + 1200 * Particles.Luck + 8500 * pow(Particles.NormalizedAge, 0.7))",
     COLOR: "float4(0.055, 0.052, 0.05, 0.85 * min(Particles.Age * 12, 1) * pow(1 - Particles.NormalizedAge, 1.4))",
     DRIVE: "float4(4 + 56 * pow(Particles.NormalizedAge, 0.7), 34 * pow(1 - Particles.NormalizedAge, 14), 0.1 + 0.2 * Particles.NormalizedAge, 0)"},
])
systems.append(burn)

# Behind missiles and drones. Its length is the speed times Life.
trail = System("NS_Trail", TRAIL, 300000, Width=("float", {"value": 300.0}), Life=ONE, Color=("color", {"r": 1, "g": 1, "b": 1, "a": 0.5}))
trail.emitter("Ribbon", "Ribbon", paint("M_Trail"), 0, 24.0, [
    {LIFE: "User.Life", KICK: f"{AROUND} * User.Width * 0.6", COLOR: "float4(0, 0, 0, 0)", attr("float", "RibbonWidth"): "1"},
], [
    {PLACE: "Particles.Position + Particles.Kick * Engine.DeltaTime",
     attr("float", "RibbonWidth"): "User.Width * (0.4 + 2.2 * pow(Particles.NormalizedAge, 0.6))",
     COLOR: "float4(User.Color.rgb, User.Color.a * min(Particles.NormalizedAge * 25, 1) * pow(1 - Particles.NormalizedAge, 1.6))"},
])
systems.append(trail)

# Changing an input does not ask for a compile, so the last emitter of a system would keep its bare template. Loading asks when it is told to,
# and saving waits until it is through: save, load again, save.
def save(system):
    if not assets.save_loaded_asset(unreal.load_asset(system.path), False):
        raise RuntimeError(f"cannot save {system.path}")


for system in systems:
    save(system)
unreal.SystemLibrary.execute_console_command(None, "fx.ForceCompileOnLoad 1")
unreal.EditorLoadingAndSavingUtils.reload_packages([unreal.load_asset(system.path).get_outermost() for system in systems])
for system in systems:
    save(system)
    state = unreal.ToolsetRegistry.execute_tool(KIT, "GetSystemCompileState", json.dumps({"System": system.ref}))
    if not state.is_complete or not state.value:
        raise RuntimeError(f"{system.path} is not compiled")
    for script in json.loads(state.value)["returnValue"].get("scripts", []):
        for event in script.get("compileEvents", []):
            if event.get("severity") == "Error":
                raise RuntimeError(f"{system.path} {script.get('emitterName')}: {event.get('message')}")
unreal.log("EFFECTS_ASSETS_OK")
