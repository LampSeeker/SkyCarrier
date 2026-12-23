"""Models the carrier, its propeller from the three-view and trailer in reference/arsenal bird,
and cuts the X-47B in reference/x-47b into a body and two folding wings.

blender -b --factory-startup --python-exit-code 1 -P Art/build_models.py [-- PREVIEW_DIR]

Metres, X forward, Z up. The sheet is 2520 px wide as measured here, 0.5 m per px, nose centreline at px 1373.5.
"""
import math
import os
import random
import sys

import bpy
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
DRONE_SOURCE = os.path.join(HERE, "../../../reference/x-47b/northrop-grumman-x-47b/source/sketchfab.fbx")
COLORS = {"Hull": (.80, .79, .77), "Edge": (.30, .30, .30), "Beige": (.66, .60, .55), "Grey": (.30, .30, .31), "Dark": (.035, .035, .04), "Yellow": (.9, .55, .02), "Light": (1, .5, .15)}


def fore(px):
    """Top view pixel row to X."""
    return (600 - px) * .5


# Half span, leading edge X, trailing edge X, thickness in m, Z.
WING = [
    (0, fore(445), fore(677), 23, 0),
    (9, fore(447), fore(677), 23, 0),
    (17, fore(459), fore(677), 22, 0),
    (24, fore(467), fore(677), 21.5, 0),
    (47.25, fore(481), fore(679), 21, 0),
    (120, fore(507.5), fore(698), 19.2, 4.5),
    (184.5, fore(531), fore(716), 17.3, 10.5),
    (260, fore(558.5), fore(727), 14.2, 19),
    (332, fore(585), fore(738), 11.3, 29),
    (410, fore(614), fore(745), 8.2, 41),
    (478, fore(639), fore(751), 6, 54),
    (484, fore(645), fore(752), 5.6, 57.5),
    (549.5, fore(745), fore(763), 1.4, 107),
]
# Half span, spindle nose X, forward rotor X, tail X, spindle radius, hub Z, rotor radius.
# Hub heights follow the trailer, where the engines stand on pylons; the sheet draws them lower.
ENGINES = [
    (47.25, fore(565), fore(716), fore(753), 8.6, 23, 38),
    (184.5, fore(622), fore(741), fore(773), 7.2, 25, 33.5),
    (332, fore(653), fore(757), fore(784), 5.9, 40, 28.5),
    (480.5, fore(688), fore(772), fore(799), 5.6, 65, 29),
]


def lerp(a, b, t):
    return a + (b - a) * t


def section(y):
    y = abs(y)
    for a, b in zip(WING, WING[1:]):
        if y <= b[0] or b is WING[-1]:
            t = min(1, (y - a[0]) / (b[0] - a[0]))
            return [lerp(p, q, t) for p, q in zip(a, b)]


def foil(t):
    """Half thickness over full thickness, NACA four-digit with a closed trailing edge."""
    t = min(1, max(0, t))
    return 5 * (.2969 * math.sqrt(t) + t * (-.1260 + t * (-.3516 + t * (.2843 - t * .1036))))


def skin(x, y, side=1, lift=0.):
    """Point on the wing's upper (side 1) or lower (side -1) skin."""
    _, lead, trail, thick, z = section(y)
    return Vector((x, y, z + side * (foil((lead - x) / (lead - trail)) * thick + lift)))


class Model:
    def __init__(self, name):
        self.name, self.verts, self.faces, self.mats = name, [], [], []

    def add(self, verts, faces, mat, mirror=False):
        for sign in (1, -1) if mirror else (1,):
            base = len(self.verts)
            self.verts += [(v[0], v[1] * sign, v[2]) for v in verts]
            self.faces += [[base + i for i in (f if sign > 0 else f[::-1])] for f in faces]
            self.mats += [mat] * len(faces)

    def grid(self, nu, nv, point, mat, mirror=False):
        """mat is a name, or a function of the face centre."""
        verts = [Vector(point(i / nu, j / nv)) for i in range(nu + 1) for j in range(nv + 1)]
        by_mat = {}
        for i in range(nu):
            for j in range(nv):
                a = i * (nv + 1) + j
                f = [a, a + 1, a + nv + 2, a + nv + 1]
                key = mat if isinstance(mat, str) else mat(sum((verts[k] for k in f), Vector()) / 4)
                by_mat.setdefault(key, []).append(f)
        for key, faces in by_mat.items():
            self.add(verts, faces, key, mirror)

    def revolve(self, origin, profile, mat, mirror=False, n=32, flat=1.):
        """Profile is (x, radius) along X."""
        o, last = Vector(origin), len(profile) - 1

        def point(u, v):
            k = min(int(v * last + 1e-6), last - 1)
            t = v * last - k
            x, r = (lerp(profile[k][q], profile[k + 1][q], t) for q in (0, 1))
            a = u * math.tau
            return o + Vector((x, r * math.cos(a), r * math.sin(a) * flat))
        self.grid(n, last, point, mat, mirror)

    def prism(self, bottom, top, mat, mirror=False):
        n = len(bottom)
        self.add(list(bottom) + list(top), [list(range(n))[::-1], list(range(n, 2 * n))] + [[i, (i + 1) % n, n + (i + 1) % n, n + i] for i in range(n)], mat, mirror)

    def build(self):
        import bmesh
        mesh = bpy.data.meshes.new(self.name)
        mesh.from_pydata(self.verts, [], self.faces)
        names = sorted(set(self.mats))
        for n in names:
            mat = bpy.data.materials.get(n) or bpy.data.materials.new(n)
            mat.diffuse_color = (*COLORS[n], 1)
            mesh.materials.append(mat)
        for poly, n in zip(mesh.polygons, self.mats):
            poly.material_index = names.index(n)
        bm = bmesh.new()
        bm.from_mesh(mesh)
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=.0005)
        bmesh.ops.dissolve_degenerate(bm, dist=.0005, edges=bm.edges)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        for f in bm.faces:
            f.smooth = True
        for e in bm.edges:
            e.smooth = len(e.link_faces) == 2 and e.calc_face_angle(3) < math.radians(32)
        uv = bm.loops.layers.uv.new("UVMap")
        for f in bm.faces:
            for loop in f.loops:
                loop[uv].uv = (loop.vert.co.x / 20, loop.vert.co.y / 20)
        bm.to_mesh(mesh)
        bm.free()
        obj = bpy.data.objects.new(self.name, mesh)
        bpy.context.collection.objects.link(obj)
        return obj


def carrier():
    m = Model("Carrier")
    rng = random.Random(7)

    # Wing, one skin tip to tip, stations clustered where the plan bends.
    ys = sorted({round(lerp(a[0], b[0], k / n), 3) for a, b in zip(WING, WING[1:]) for n in [max(2, int((b[0] - a[0]) / 9))] for k in range(n + 1)})
    ys = [-y for y in ys[:0:-1]] + ys

    def wing(u, v):
        y = ys[round(v * (len(ys) - 1))]
        _, lead, trail, thick, z = section(y)
        t = (1 + math.cos(u * math.tau)) / 2
        half = foil(t) * thick * (1 if u <= .5 else -1)
        a, b = section(max(0, abs(y) - 1)), section(min(549.5, abs(y) + 1))
        up = Vector((0, -math.copysign(b[4] - a[4], y) if y else 0, b[0] - a[0])).normalized()
        return Vector((lerp(lead, trail, t), y, z)) + up * half

    def wing_mat(c):
        _, lead, trail, _, z = section(c.y)
        return "Edge" if abs(c.y) < 480 and (lead - c.x) / (lead - trail) < .045 else "Hull"
    m.grid(56, len(ys) - 1, wing, wing_mat)

    # Seam ribs ahead of each engine.
    for y, nose, *_ in ENGINES:
        lead = section(y)[1]
        for side in (1, -1):
            back = nose if side > 0 else section(y)[2] + 3
            xs = [lerp(lead - .4, back, (k / 30) ** 1.6) for k in range(31)]
            for k in range(30):
                quad = [(xs[k], y - .5), (xs[k + 1], y - .5), (xs[k + 1], y + .5), (xs[k], y + .5)]
                m.prism([skin(*q, side, -.6) for q in quad], [skin(*q, side, .2) for q in quad], "Grey", True)

    # Engine spindles rising off the skin onto pylons. The rotors are a separate mesh.
    for y, nose, rotor, tail, r, z, _ in ENGINES:
        root, back = skin(nose, y).z - 1, rotor + 2

        def axis(x):
            return lerp(root, z, math.sin(min(1, (nose - x) / (nose - back) * 1.15) * math.pi / 2))

        def spindle(u, v):
            a, swell = u * math.tau, r * min(1, math.sin(min(v * 1.5, 1) * math.pi / 2) ** .85)
            x = lerp(nose, back, v)
            return x, y + swell * math.cos(a), axis(x) + swell * math.sin(a)
        m.grid(32, 32, spindle, "Hull", True)
        m.revolve((0, y, z), [(back + .01, r), (back, 0)], "Dark", True)

        def pylon(u, v):
            # Lens section, flared where it meets the wing, trailing edge raked forward towards the foot.
            c = (1 + math.cos(u * math.tau)) / 2
            x = lerp(nose - 6, lerp(back + 14, back + 1, v), c)
            wide = r * .62 * math.sin(math.pi * c ** .8) ** .7 * (1 + .7 * (1 - v) ** 3)
            low = skin(max(x, section(y)[2] + .5), y).z - 1
            return x, y + (wide if u <= .5 else -wide), lerp(low, max(low, axis(x)), v)
        m.grid(40, 12, pylon, "Hull", True)
        cone = rotor - 9 - tail
        m.revolve((0, y, z), [(rotor - 9, 0)] + [(rotor - 9 - cone * t, r * .84 * math.sqrt(max(0, 1 - t ** 1.7))) for t in [k / 12 for k in range(13)]], "Hull", True)

    # Split trailing-edge flaps, each segment set at its own angle.
    for (y0, y1, count, chord) in ((54, 172, 6, 20), (197, 323, 7, 20), (341, 471, 7, 20)):
        for k in range(count):
            a, b = lerp(y0, y1, k / count) + .8, lerp(y0, y1, (k + 1) / count) - .8
            for side in (1, -1):
                rise = rng.choice((0, .8, 1.6, 2.4)) if side > 0 else 0
                quad = []
                for y, aft in ((a, 0), (b, 0), (b, 1), (a, 1)):
                    trail = section(y)[2]
                    quad.append(skin(trail + chord, y, side, .35) if not aft else skin(trail - 1.5, y, side, .35 + rise))
                m.prism([q - Vector((0, 0, side * .8)) for q in quad], quad, "Hull", True)

    # Dorsal ring, six segments, flush with the skin.
    for k in range(6):
        for s in range(10):
            a0, a1 = ((k + .04 + .92 * q / 10) * math.tau / 6 for q in (s, s + 1))
            quad = [(fore(534) + r * math.cos(a), r * math.sin(a)) for r, a in ((19.8, a0), (22.8, a0), (22.8, a1), (19.8, a1))]
            m.prism([skin(*q, 1, -.8) for q in quad], [skin(*q, 1, .35) for q in quad], "Dark")

    # Microwave dome inside the ring.
    m.grid(48, 10, lambda u, v: skin(fore(534) + 19 * v * math.cos(u * math.tau), 19 * v * math.sin(u * math.tau), 1, 2.6 * math.sqrt(max(0, 1 - v * v)) - .2), "Hull")

    # Point-defence turrets.
    for px, row in ((1204, 536), (1245, 614), (1320, 634), (1072, 634), (874, 649), (577, 676)):
        base = skin(fore(row), (1373.5 - px) * .5, 1, -.5)
        m.revolve(base, [(3.2 * math.cos(a), 3.2 * math.sin(a)) for a in [math.pi * k / 10 for k in range(11)]], "Hull", True, 16)
        m.revolve(base + Vector((2, 0, 2)), [(0, 0), (0, .5), (5, .4), (5, 0)], "Dark", True, 8)

    # Belly module: rounded box, raked at the front.
    def belly(u, v):
        x = lerp(fore(497), fore(677), v)
        drop = lerp(-16, -35, min(1, (v / .16)) ** .6) if v < .16 else -35 + 5 * max(0, v - .85) / .15
        a = u * math.pi
        c, s = math.cos(a), math.sin(a)
        return x, 31 * math.copysign(abs(c) ** .35, c), drop * abs(s) ** .35
    m.grid(40, 40, belly, "Hull")
    for x, flip in ((fore(677), 1), (fore(497), 0)):
        ring = [belly(k / 40, flip) for k in range(41)]
        m.add(ring, [list(range(41))], "Hull")
    # Laser cradle with twin barrels, and the chin sensor.
    m.prism([(fore(r), y, -36.5) for r, y in ((597, 13), (597, -13), (674, -20), (674, 20))][::-1],
            [(fore(r), y, -30) for r, y in ((597, 15), (597, -15), (674, -24), (674, 24))][::-1], "Beige")
    m.revolve((0, 13, -34), [(fore(537), 0), (fore(538), 3.5), (fore(541), 5.4), (fore(546), 6), (fore(640), 6), (fore(640), 0)], "Beige", True)
    m.revolve((0, 13, -34), [(fore(563), 6.0), (fore(563), 6.25), (fore(565), 6.25), (fore(565), 6.0)], "Dark", True)
    m.revolve((fore(507), 0, -29), [(4.5 * math.cos(a), 4.5 * math.sin(a)) for a in [math.pi * k / 6 for k in range(7)]], "Dark", False, 6)

    # Ventral pods with fins.
    pod = [(lerp(fore(528), fore(696), t), 12.3 * min(1, math.sin(min(1, t * 2.4) * math.pi / 2)) * (1 - .45 * max(0, t - .6) / .4)) for t in [k / 28 for k in range(29)]]
    m.revolve((0, 41, -14), pod + [(fore(696), 0)], "Hull", True)
    for row in (563, 612):
        r = max(q[1] for q in pod if abs(q[0] - fore(row)) < 3.1)
        m.revolve((0, 41, -14), [(fore(row), r - .5), (fore(row), r + .3), (fore(row + 3), r + .3), (fore(row + 3), r - .5)], "Grey", True)
    for ang in (-2.2, -.95):
        d = Vector((0, math.cos(ang), math.sin(ang)))
        side = Vector((0, -d.z, d.y)) * .7
        fin = [Vector((x, 41, -14)) + d * r for x, r in ((fore(650), 8), (fore(676), 19), (fore(692), 19), (fore(690), 6))]
        m.prism([p - side for p in fin], [p + side for p in fin], "Hull", True)

    # Drone bays. Corners are printed for the game, which hangs the drones itself.
    bays = (((1221, 1187), (1069, 1207), (1060, 1254), (1215, 1233)), ((963, 1213), (808, 1233), (801, 1280), (957, 1259)))
    for bay in bays:
        plan = [(fore(row - 614), (1373.5 - px) * .5) for px, row in bay]
        corners = [skin(*p, -1, .5) for p in plan]
        print("BAY", [[round(c * 100) for c in p] for p in corners])

        def at(s, t, lift):
            x, y = (lerp(lerp(plan[0][q], plan[1][q], s), lerp(plan[3][q], plan[2][q], s), t) for q in (0, 1))
            return skin(x, y, -1, lift)
        for k in range(20):
            strip = [(k / 20, 0), ((k + 1) / 20, 0), ((k + 1) / 20, 1), (k / 20, 1)]
            m.prism([at(*q, -.8) for q in strip], [at(*q, .3) for q in strip], "Grey", True)
        for k in range(20):
            s, t = (k % 10 + .5) / 10, (k // 10 + .5) / 2
            cell = [(s + ds, t + dt) for ds, dt in ((-.043, -.12), (-.018, -.22), (.018, -.22), (.043, -.12), (.043, .2), (-.043, .2))]
            m.prism([at(*q, 0) for q in cell], [at(*q, .5) for q in cell], "Dark", True)

    # Navigation light at each wingtip.
    m.revolve((fore(754), 549, 107), [(1.6 * math.cos(a), 1.2 * math.sin(a)) for a in [math.pi * k / 6 for k in range(7)]], "Light", True, 10)
    return m.build()


def propeller():
    """Unit radius, spinning about X, four scimitar blades."""
    m = Model("Propeller")
    m.revolve((0, 0, 0), [(.075, 0), (.075, .2), (-.075, .2), (-.075, 0)], "Dark", False, 32)
    for blade in range(4):
        turn = Matrix.Rotation(blade * math.tau / 4, 4, "X")

        def point(u, v):
            r = lerp(.17, 1, v)
            chord = .145 * math.sin(math.pi * min(1, .28 + .72 * v) ** 1.4) ** .5 + .05 * (1 - v) if v < 1 else .02
            twist = lerp(1.15, .5, v)
            a = u * math.tau
            c, t = math.cos(a) * chord, math.sin(a) * lerp(.028, .008, v)
            sweep = .20 * v * v - .06 * math.sin(math.pi * v)
            return turn @ Vector((c * math.sin(twist) + t * math.cos(twist), sweep + c * math.cos(twist) - t * math.sin(twist), r))
        m.grid(16, 24, point, lambda c: "Yellow" if c.yz.length > .93 else "Dark")
    return m.build()


def drone():
    """Body, left wing, right wing and a folded copy for the bays, from the spread aircraft in the supplied FBX.

    In that file the nose points to -Y and the wings hinge at 4.9 m. Its second aircraft shows them folded up by 140 degrees.
    """
    import bmesh
    hinge, hinge_z, level, scale, fold = 4.9, 2.19, 2.05, .75, math.radians(140)
    bpy.ops.import_scene.fbx(filepath=DRONE_SOURCE)
    source = bpy.data.objects["Cube.002"]
    skin_mat = bpy.data.materials.new("Drone")

    def cut(name, keep, pivot):
        bm = bmesh.new()
        bm.from_mesh(source.data)
        uv = bm.loops.layers.uv.active
        # Landing gear, its doors and bays: every separate piece that hangs below the skin and is not the hull.
        seen, gear = set(), []
        for start in bm.verts:
            if start in seen:
                continue
            stack, piece = [start], []
            seen.add(start)
            while stack:
                v = stack.pop()
                piece.append(v)
                for e in v.link_edges:
                    w = e.other_vert(v)
                    if w not in seen:
                        seen.add(w)
                        stack.append(w)
            if min(v.co.z for v in piece) < 1.89 and max(v.co.x for v in piece) - min(v.co.x for v in piece) < 3 or len(piece) == 1:
                gear += piece
        bmesh.ops.delete(bm, geom=gear, context="VERTS")
        side = {"Body": lambda x: abs(x) < hinge, "L": lambda x: x > hinge, "R": lambda x: x < -hinge}[keep]
        bmesh.ops.delete(bm, geom=[f for f in bm.faces if not side(f.calc_center_median().x)], context="FACES")
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=.001)

        def opening(v):
            x, y = abs(v.co.x), v.co.y
            return abs(x - hinge) < .01 or v.co.z < 2.03 and (x < .4 and -4.4 < y < -1.5 or 1.85 < x < 2.9 and 0 < y < 1.85)
        rim = [e for e in bm.edges if e.is_boundary and all(opening(v) for v in e.verts)]
        filled = bmesh.ops.holes_fill(bm, edges=rim, sides=0)["faces"]
        for f in filled:
            f.material_index = 0
            for loop in f.loops:
                near = [q for q in loop.vert.link_loops if q.face not in filled]
                if near:
                    loop[uv].uv = near[0][uv].uv
        print("DRONE", name, len(bm.faces), "faces,", len(filled), "holes closed,", len(gear), "gear vertices dropped")
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        for v in bm.verts:
            p = (v.co - Vector(pivot)) * scale
            v.co = (-p.y, p.x, p.z)
        mesh = bpy.data.meshes.new(name)
        bm.to_mesh(mesh)
        bm.free()
        mesh.materials.append(skin_mat)
        mesh.shade_smooth()
        mesh.set_sharp_from_angle(angle=math.radians(35))
        obj = bpy.data.objects.new(name, mesh)
        bpy.context.collection.objects.link(obj)
        return obj
    body = cut("Drone", "Body", (0, 0, level))
    left = cut("DroneWingL", "L", (hinge, 0, hinge_z))
    right = cut("DroneWingR", "R", (-hinge, 0, hinge_z))

    # One mesh with the wings folded, so the 80 parked drones stay cheap to draw.
    copies = [bpy.data.objects.new("DroneFolded", body.data.copy())]
    for wing, sign in ((left, 1), (right, -1)):
        c = bpy.data.objects.new("w", wing.data.copy())
        c.data.transform(Matrix.Translation((0, sign * hinge * scale, (hinge_z - level) * scale)) @ Matrix.Rotation(sign * fold, 4, "X"))
        copies.append(c)
    for c in copies:
        bpy.context.collection.objects.link(c)
    with bpy.context.temp_override(active_object=copies[0], selected_editable_objects=copies):
        bpy.ops.object.join()
    for o in [o for o in bpy.data.objects if o.name.startswith("Cube")]:
        bpy.data.objects.remove(o)
    return [body, left, right, copies[0]]


def shield():
    """Smooth unit sphere, the game stretches it over the ship."""
    bpy.ops.mesh.primitive_uv_sphere_add(segments=128, ring_count=64, radius=1)
    bpy.ops.object.shade_smooth()
    obj = bpy.context.object
    obj.name = "Shield"
    return obj


def export(obj):
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.export_scene.fbx(filepath=os.path.join(HERE, obj.name + ".fbx"), use_selection=True, object_types={"MESH"},
                             axis_forward="-Z", axis_up="Y", apply_unit_scale=True, apply_scale_options="FBX_SCALE_NONE",
                             mesh_smooth_type="FACE", bake_anim=False, add_leaf_bones=False)
    size = [round(v, 2) for v in obj.dimensions]
    print("EXPORTED", obj.name, size, len(obj.data.polygons), "faces")
    return size


def preview(folder, ship, prop):
    scene = bpy.context.scene
    for y, _, rotor, _, _, z, radius in ENGINES:
        for sign in (1, -1):
            for back, k in ((3, 1), (7, .8)):
                p = bpy.data.objects.new("p", prop.data)
                p.location, p.scale = (rotor - back, y * sign, z), (radius * k, radius * k * (1 if k == 1 else -1), radius * k)
                scene.collection.objects.link(p)
    prop.hide_render = True
    cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
    scene.collection.objects.link(cam)
    scene.camera = cam
    cam.data.clip_end = 10000
    scene.render.engine = "BLENDER_WORKBENCH"
    shading = scene.display.shading
    shading.color_type, shading.show_cavity, shading.show_shadows, shading.show_object_outline = "MATERIAL", True, True, True
    scene.render.film_transparent = False
    views = {"top": ((-15, 0, 2000), (0, 0, 0), 1150), "bottom": ((-15, 0, -2000), (0, 0, 0), 1150), "front": ((2000, 0, 35), None, 1150),
             "hero": ((330, 230, 190), None, 0), "belly": ((230, 190, -210), None, 0)}
    for name, (eye, _, ortho) in views.items():
        look = Vector((-15, 0, 35 if name == "front" else 0)) if name != "hero" else Vector((0, 60, 10))
        d = look - Vector(eye)
        cam.location = eye
        cam.rotation_euler = d.to_track_quat("-Z", "Y").to_euler() if ortho == 0 or name == "front" else (0 if name == "top" else math.pi, 0, -math.pi / 2)
        cam.data.type, cam.data.ortho_scale, cam.data.lens = ("ORTHO" if ortho else "PERSP"), ortho or 1, 28
        scene.render.resolution_x, scene.render.resolution_y = 1600, 900 if not ortho else 560
        scene.render.filepath = os.path.join(folder, name + ".png")
        bpy.ops.render.render(write_still=True)


bpy.ops.wm.read_factory_settings(use_empty=True)
objects = [carrier(), propeller(), shield(), *drone()]
size = [export(o) for o in objects]
assert abs(size[0][1] - 1100) < 5 and abs(size[1][2] - 2) < .1 and abs(size[3][1] - 7.35) < .1, size
if "--" in sys.argv:
    for o in objects[2:]:
        o.hide_render = True
    preview(sys.argv[sys.argv.index("--") + 1], *objects[:2])
