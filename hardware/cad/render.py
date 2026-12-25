"""Studio pictures and films with Blender Cycles.

    .venv/bin/python -m qarm.demo --clips /tmp/clips.json
    blender -b -P hardware/cad/render.py -- hero    media/hero.png
    blender -b -P hardware/cad/render.py -- explode media/exploded.png
    blender -b -P hardware/cad/render.py -- duo     media/duo.png     /tmp/clips.json
    blender -b -P hardware/cad/render.py -- film    /tmp/frames/tidy_ /tmp/clips.json "Tidy the desk"
"""

import gzip
import json
import math
import struct
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Quaternion, Vector

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from qarm import geometry as g  # noqa: E402

A = sys.argv[sys.argv.index("--") + 1 :]
MODE, OUT = A[0], str(Path(A[1]).absolute())
S = 10.0  # scene units per metre: Blender's lights and clipping behave better at this scale
PARENT = dict(turret="base", upper="turret", fore="upper", yoke="fore", wrist="yoke", tool="wrist", jaw_a="tool", jaw_b="tool")
CHAIN = (("turret", "Z"), ("upper", "Y"), ("fore", "Y"), ("yoke", "Z"), ("wrist", "Y"), ("tool", "Z"))
HOME = [math.radians(x) for x in g.HOME]

bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene


def material(name, rgb, rough, metal=0.0, coat=0.0, bump=0.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    n = m.node_tree
    b = n.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*rgb, 1)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    b.inputs["Coat Weight"].default_value = coat
    if bump:  # fine 0.2 mm layer lines
        tc, w, bm = n.nodes.new("ShaderNodeTexCoord"), n.nodes.new("ShaderNodeTexWave"), n.nodes.new("ShaderNodeBump")
        w.bands_direction = "Z"
        w.inputs["Scale"].default_value = 160
        bm.inputs["Strength"].default_value = bump
        bm.inputs["Distance"].default_value = 0.0006
        n.links.new(tc.outputs["Object"], w.inputs["Vector"])
        n.links.new(w.outputs["Color"], bm.inputs["Height"])
        n.links.new(bm.outputs["Normal"], b.inputs["Normal"])
    return m


MAT = dict(body=material("body", (0.010, 0.135, 0.100), 0.5, bump=0.25), dark=material("dark", (0.012, 0.012, 0.014), 0.5, bump=0.2), gear=material("gear", (0.028, 0.028, 0.032), 0.5),
           rubber=material("rubber", (0.006, 0.006, 0.006), 0.85), accent=material("accent", (0.80, 0.20, 0.03), 0.4), metal=material("metal", (0.72, 0.72, 0.74), 0.22, 1),
           servo=material("servo", (0.018, 0.018, 0.022), 0.32, coat=0.3), screw=material("screw", (0.22, 0.22, 0.24), 0.3, 1))


def load_pack():
    raw = gzip.decompress((ROOT / "qarm/assets/arm.pack").read_bytes())
    n = struct.unpack("<I", raw[:4])[0]
    head = json.loads(raw[4 : 4 + n])
    for it in head["items"]:
        at = 4 + n + it["at"]
        q = np.frombuffer(raw, np.uint16, it["nv"] * 3, at).reshape(-1, 3).astype(float)
        lo, hi = np.array(it["lo"]), np.array(it["hi"])
        v = (q / 65535 * (hi - lo) + lo - np.array(head["origin"][it["link"]])) / 1000 * S
        f = np.frombuffer(raw, np.uint32 if it["wide"] else np.uint16, it["nf"] * 3, at + it["nv"] * 6).reshape(-1, 3)
        me = bpy.data.meshes.new(it["key"])
        me.from_pydata(v.tolist(), [], f.tolist())
        me.materials.append(MAT[it["colour"]])
        me.shade_auto_smooth(angle=math.radians(35)) if hasattr(me, "shade_auto_smooth") else None
        it["mesh"] = me
    return head


GEO = load_pack()


class Arm:
    def __init__(self, pos=(0, 0, 0), yaw=0.0):
        self.link, self.rest, self.part = {}, {}, {}
        self.link["base"] = self.empty(None, pos)
        self.link["base"].rotation_euler.z = math.radians(yaw)
        O = GEO["origin"]
        for l, p in [*PARENT.items(), *GEO["pin_parent"].items()]:
            self.rest[l] = [(a - b) / 1000 for a, b in zip(O[l], O[p])]
            self.link[l] = self.empty(self.link[p], self.rest[l])
        for it in GEO["items"]:
            o = bpy.data.objects.new(it["key"], it["mesh"])
            sc.collection.objects.link(o)
            o.parent = self.link[it["link"]]
            self.part[it["key"]] = o
        smooth(self.part.values())

    @staticmethod
    def empty(parent, pos):
        e = bpy.data.objects.new("link", None)
        sc.collection.objects.link(e)
        e.parent, e.location = parent, Vector(pos) * S
        return e

    def set(self, q, grip, frame=None):
        for (l, ax), a in zip(CHAIN, q):
            self.link[l].rotation_euler["XYZ".index(ax)] = a
        for l, s in (("jaw_a", 1), ("jaw_b", -1)):
            self.link[l].location.y = (self.rest[l][1] + s * grip / 2) * S
        if frame is not None:
            for (l, ax), a in zip(CHAIN, q):
                self.link[l].keyframe_insert("rotation_euler", frame=frame)
            for l in ("jaw_a", "jaw_b"):
                self.link[l].keyframe_insert("location", frame=frame)


_done = set()


def smooth(objs):
    """Smooth shading with creases, once per shared mesh."""
    for o in objs:
        if o.data.name in _done:
            continue
        _done.add(o.data.name)
        bpy.context.view_layer.objects.active = o
        bpy.ops.object.select_all(action="DESELECT")
        o.select_set(True)
        try:
            bpy.ops.object.shade_smooth_by_angle(angle=math.radians(35))
        except (AttributeError, RuntimeError):
            bpy.ops.object.shade_auto_smooth(angle=math.radians(35))


def prop(p):
    root = Arm.empty(None, (0, 0, 0))
    root.rotation_mode = "QUATERNION"
    rgb = tuple(float(x) ** 2.2 for x in (p["rgba"].split() if isinstance(p["rgba"], str) else p["rgba"])[:3])
    m = material(p["name"], rgb, 0.45)
    s = [x * S for x in p["size"]]

    def add(kind, dim, at=(0, 0, 0), mat=m, rot=(0, 0, 0)):
        if kind == "box":
            bpy.ops.mesh.primitive_cube_add(size=2)
        elif kind == "cyl":
            bpy.ops.mesh.primitive_cylinder_add(radius=1, depth=2, vertices=64)
        else:
            bpy.ops.mesh.primitive_uv_sphere_add(radius=1, segments=48, ring_count=24)
        o = bpy.context.object
        o.scale = dim
        bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
        if kind != "ball":
            b = o.modifiers.new("b", "BEVEL")
            b.width, b.segments, b.limit_method = 0.008, 3, "ANGLE"
        else:
            bpy.ops.object.shade_smooth()
        o.location, o.rotation_euler, o.parent = at, rot, root
        o.data.materials.append(mat)

    k = p["kind"]
    if k in ("box", "pcb"):
        add("box", s)
        if k == "pcb":
            add("box", (0.06, 0.06, 0.015), (0, 0, s[2] + 0.015), MAT["dark"])
            add("box", (0.04, 0.035, 0.016), (s[0] - 0.04, 0, s[2] + 0.016), MAT["metal"])
            for i in range(8):
                add("box", (0.008, 0.005, 0.005), (-s[0] + 0.05, -s[1] + 0.04 + i * 0.038, s[2] + 0.005), MAT["metal"])
    elif k == "cylinder":
        add("cyl", (s[0], s[0], s[1]))
    elif k == "sphere":
        add("ball", (s[0],) * 3)
    elif k == "tray":
        x, y, z = s
        add("box", (x, y, 0.02), (0, 0, -z + 0.02))
        for e in (1, -1):
            add("box", (0.015, y, z), (e * x, 0, 0))
            add("box", (x, 0.015, z), (0, e * y, 0))
    elif k == "pot":
        r, h = s[:2]
        add("cyl", (r, r, h))
        add("cyl", (r * 0.9, r * 0.9, 0.01), (0, 0, h), material("soil", (0.025, 0.013, 0.007), 1))
        green = material("leaf", (0.05, 0.28, 0.04), 0.4)
        add("cyl", (0.014, 0.014, 0.25), (0, 0, h + 0.22), green)
        for i in range(9):
            a = i * 2.4
            add("ball", (0.17, 0.085, 0.012), (0.13 * math.cos(a), 0.13 * math.sin(a), h + 0.16 + 0.045 * i), green, (0, -0.45, a))
    return root


def studio(cam_from, look, lens=50, res=(1920, 1080), samples=192, floor=(0.20, 0.215, 0.23)):
    bpy.ops.mesh.primitive_plane_add(size=400)
    bpy.context.object.data.materials.append(material("floor", floor, 0.55))

    def area(loc, energy, size, rgb=(1, 1, 1), at=(1.2, 0, 2)):
        d = bpy.data.lights.new("a", "AREA")
        d.energy, d.size, d.color = energy, size, rgb
        o = bpy.data.objects.new("a", d)
        o.location = loc
        o.rotation_euler = (Vector(at) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
        sc.collection.objects.link(o)

    area((7, -6, 10), 1500, 5, (1, 0.95, 0.88))
    area((-8, -5, 6), 420, 6, (0.72, 0.85, 1))
    area((-4, 9, 9), 1300, 4)
    area((9, 6, 4), 260, 4, (0.6, 1, 0.92))
    w = bpy.data.worlds.new("w")
    sc.world = w
    w.use_nodes = True
    w.node_tree.nodes["Background"].inputs[0].default_value = (0.55, 0.66, 0.78, 1)
    w.node_tree.nodes["Background"].inputs[1].default_value = 0.22
    c = bpy.data.cameras.new("c")
    c.lens = lens
    o = bpy.data.objects.new("c", c)
    sc.collection.objects.link(o)
    sc.camera = o
    o.location = Vector(cam_from) * S
    o.rotation_euler = ((Vector(look) - Vector(cam_from)) * S).to_track_quat("-Z", "Y").to_euler()
    c.dof.use_dof = True
    c.dof.focus_distance = (Vector(look) - Vector(cam_from)).length * S
    c.dof.aperture_fstop = 0.9
    sc.render.engine = "CYCLES"
    p = bpy.context.preferences.addons["cycles"].preferences
    p.compute_device_type = "OPTIX"
    p.get_devices()
    for d in p.devices:
        d.use = d.type != "CPU"
    sc.cycles.device = "GPU"
    sc.cycles.samples, sc.cycles.use_denoising = samples, True
    sc.cycles.max_bounces = 6
    sc.render.resolution_x, sc.render.resolution_y = res
    sc.render.use_persistent_data = True
    sc.view_settings.view_transform = "AgX"
    sc.view_settings.look = "AgX - Medium High Contrast"
    return o


def still():
    sc.render.filepath = OUT
    bpy.ops.render.render(write_still=True)


def clip(name):
    c = next(c for c in json.loads(Path(A[2]).read_text()) if c["title"] == name)
    arms = {a["name"]: Arm(a["pos"], a["yaw"]) for a in c["arms"]}
    props = {p["name"]: prop(p) for p in c["props"]}

    def put(i, key=None):
        for n, a in arms.items():
            v = c["tracks"][n][i]
            a.set([x / 1e4 for x in v[:6]], v[6] / 1e5, key)
        for n, o in props.items():
            t = c["tracks"]["prop:" + n]
            v = [x / 1e4 for x in t[i if len(t) > 1 else 0]]
            o.location, o.rotation_quaternion = Vector(v[:3]) * S, Quaternion(v[3:])
            if key is not None and (len(t) > 1 or i == 0):
                o.keyframe_insert("location", frame=key)
                o.keyframe_insert("rotation_quaternion", frame=key)

    return c, put


if MODE == "hero":
    a = Arm()
    a.set([math.radians(x) for x in (-14, 18, 58, 14, 84, 24)], 0.045)
    studio((0.86, -0.98, 0.62), (0.135, -0.02, 0.195), 62, (2400, 1600), 384)
    sc.camera.data.dof.aperture_fstop = 5.0
    still()
elif MODE == "explode":
    a = Arm()
    a.set([0] * 6, 0.02)
    steps = json.loads((ROOT / "qarm/assets/steps.json").read_text())
    away, order = {}, {}
    for s in steps:
        for p in s["parts"]:
            for k in p["keys"]:
                away[k], order[k] = p["path"][0], len(order)
    lift = dict(base=0, turret=90, upper=210, fore=400, yoke=560, wrist=640, tool=760, jaw_a=830, jaw_b=830)
    for it in GEO["items"]:
        o, link = a.part[it["key"]], GEO["pin_parent"].get(it["link"], it["link"])
        d = Vector([-x for x in it["dir"]]) if it.get("dir") else Vector(away.get(it["key"], (0, 0, 0)))
        amt = 0.075 if it.get("dir") else 0.0 if "_body" in it["key"] or it["key"] == "turret/turret" else 0.040 + order.get(it["key"], 0) % 5 * 0.012
        if d.length:
            d = d.normalized()
            if not it.get("dir"):
                d.z *= 0.6
            o.location = o.location + d * amt * S
        o.location.z += lift[link] * 0.00045 * S
    studio((2.35, -1.75, 0.84), (0, 0, 0.535), 79, (1500, 2300), 256)
    bpy.data.objects.remove(bpy.data.objects["Plane"])
    sc.camera.data.dof.use_dof = False
    bg = sc.world.node_tree.nodes["Background"]
    bg.inputs[0].default_value, bg.inputs[1].default_value = (0.80, 0.84, 0.88, 1), 0.85
    still()
elif MODE == "duo":
    c, put = clip("Two arms, one beam")
    put(int(5.0 * c["fps"]))
    studio((1.32, -0.70, 0.78), (0.13, 0.01, 0.12), 46, (2400, 1500), 320)
    sc.camera.data.dof.aperture_fstop = 4.0
    still()
elif MODE == "film":
    c, put = clip(A[3])
    for i in range(c["n"]):
        put(i, i)
    for act in bpy.data.actions:
        fcs = act.fcurves if hasattr(act, "fcurves") else [f for l in act.layers for s in l.strips for b in s.channelbags for f in b.fcurves]
        for f in fcs:
            for k in f.keyframe_points:
                k.interpolation = "LINEAR"
    duo = len(c["arms"]) > 1
    cam = studio((1.35, -0.66, 0.60) if duo else (1.02, -0.70, 0.50), (0.13, 0, 0.12) if duo else (0.15, 0.0, 0.13), 46 if duo else 48, (1280, 720), 40)
    cam.data.dof.aperture_fstop = 2.0
    sc.frame_start, sc.frame_end = 0, c["n"] - 1
    sc.render.fps = c["fps"]
    sc.render.image_settings.file_format = "JPEG"
    sc.render.image_settings.quality = 93
    sc.render.filepath = OUT
    # slow drift around the scene
    t = Vector((0.13, 0, 0.12)) * S
    r0 = cam.location - t
    for f, deg in ((0, -9), (c["n"] - 1, 9)):
        cam.location = t + Matrix.Rotation(math.radians(deg), 3, "Z") @ r0
        cam.rotation_euler = (t - cam.location).to_track_quat("-Z", "Y").to_euler()
        cam.keyframe_insert("location", frame=f)
        cam.keyframe_insert("rotation_euler", frame=f)
    if len(A) > 4:  # single test frame
        sc.frame_set(int(A[4]))
        still()
    else:
        bpy.ops.render.render(animation=True)
