# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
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
    elif k == "button":
        add("box", (s[0], s[1], s[2] - 0.03), (0, 0, -0.03))
        add("cyl", (0.11, 0.11, 0.03), (0, 0, s[2] - 0.03), MAT["accent"])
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
    else:
        kitchen(k, s, add, m, root)
    return root


def lathe(profile, mat, root, n=128):
    """Closed profile of (radius, z) turned around the Z axis."""
    k, v, f = len(profile), [], []
    for i in range(n):
        a = 2 * math.pi * i / n
        v += [(r * math.cos(a), r * math.sin(a), z) for r, z in profile]
        f += [(i * k + j, (i + 1) % n * k + j, (i + 1) % n * k + j + 1, i * k + j + 1) for j in range(k - 1)]
    me = bpy.data.meshes.new("lathe")
    me.from_pydata(v, [], f)
    me.materials.append(mat)
    o = bpy.data.objects.new("lathe", me)
    sc.collection.objects.link(o)
    o.parent = root
    bpy.context.view_layer.objects.active = o
    bpy.ops.object.select_all(action="DESELECT")
    o.select_set(True)
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.mesh.remove_doubles(threshold=1e-5)
    bpy.ops.mesh.normals_make_consistent(inside=False)
    bpy.ops.object.mode_set(mode="OBJECT")
    bpy.ops.object.shade_smooth_by_angle(angle=math.radians(40))
    return o


def kitchen(k, s, add, m, root):
    """Bread station, the shapes of qarm/mjcf.py in scene units."""
    grip, W = MAT["accent"], 0.03

    def cup(r, h, mat, t=W, round_=0.0):
        arc = [(r - round_ * (1 - math.sin(a)), -h + t + round_ * (1 - math.cos(a))) for a in np.linspace(0, math.pi / 2, 9)] if round_ else [(r, -h + t)]
        out = [(r + t - (round_ + t) * (1 - math.sin(a)), -h + (round_ + t) * (1 - math.cos(a))) for a in np.linspace(0, math.pi / 2, 9)] if round_ else [(r + t, -h)]
        return lathe([(0, -h), *out, (r + t, h - t / 3), (r + t / 2, h), (r, h - t / 3), *arc[::-1], (0, -h + t)], mat, root)

    def block(x, z, d):
        add("box", (0.11, 0.09, 0.24), (x, 0, z), grip)
        for sy in (1, -1) if d else ():
            for sz in (1, -1):
                t, c, q = d * math.radians(12), -0.04 * d, sz * 0.108
                add("box", (0.15, 0.065, 0.035), (x + c * math.cos(t) + q * math.sin(t), sy * 0.155, z - c * math.sin(t) + q * math.cos(t)), grip, (0, t, 0))

    if k == "jar":
        glass = material("glass", (0.95, 0.985, 0.98), 0.0)
        b = glass.node_tree.nodes["Principled BSDF"]
        b.inputs["Transmission Weight"].default_value, b.inputs["IOR"].default_value = 1.0, 1.18  # thin glass, no heavy lens effect
        cup(s[0], s[1], MAT["metal"] if s[0] < 0.3 else glass, round_=0.06)
        block(s[0] + W + 0.27, 0, -1 if s[0] > 0.3 else 0)
        for z in (-0.13, 0.13) if s[0] > 0.3 else (0,):
            lathe([(s[0] + W + 0.002, z - 0.05), (s[0] + W + 0.03, z - 0.05), (s[0] + W + 0.03, z + 0.05), (s[0] + W + 0.002, z + 0.05)], grip, root)
            add("box", (0.10, 0.08, 0.05), (s[0] + W + 0.10, 0, z), grip)
    elif k == "bowl":
        cup(s[0], s[1], material("steel", (0.75, 0.76, 0.78), 0.16, 1), round_=0.02)
    elif k == "spoon":
        h = s[2]
        wood = material("wood", (0.50, 0.29, 0.13), 0.5)
        block(0, h - 0.24, 1)
        add("box", (0.14, 0.17, 0.02), (-0.02, 0, h - 0.46), grip)
        add("cyl", (0.04, 0.04, h - 0.33), (0, 0, -0.15), wood)
        add("ball", (0.16, 0.16, 0.18), (0, 0, -h + 0.18), wood)
    elif k == "lid":
        add("cyl", (s[0], s[0], s[1]))
        add("box", (0.09, 0.09, 0.24), (0, 0, s[1] + 0.23), grip)
    elif k == "rack":
        x, y, z = s
        add("box", (x, y, 0.05), (0, 0, -z + 0.05))
        add("box", (0.06, 0.2, z), (x - 0.06, 0, 0))
        for e in (1, -1):
            add("box", (x - 0.1, 0.03, 0.04), (-0.02, e * 0.14, z - 0.04))
    elif k == "scale":
        x, y, z = s
        add("box", (x * 0.8, y * 0.8, z - 0.08), (0, 0, -0.08), MAT["dark"])
        add("box", (x, y, 0.06), (0, 0, z - 0.06))
        for a in (45, 135, 225, 315):
            add("cyl", (0.03, 0.03, 0.07), (1.075 * math.cos(math.radians(a)), 1.075 * math.sin(math.radians(a)), z + 0.05))


class Grains:
    """Flour, water and dough of a clip as smooth surfaces: grains -> volume -> mesh, colour from the nearest grain."""

    def __init__(self, b):
        import base64

        raw = gzip.decompress(base64.b64decode(b["pack"]))
        n, f = len(b["r"]), b["frames"]
        self.x = np.cumsum(np.frombuffer(raw, "<i2", f * n * 3).reshape(f, n, 3), axis=0, dtype=np.int16).astype(np.float32) / 4000 * S
        self.w = np.cumsum(np.frombuffer(raw, "u1", f * n, f * n * 6).reshape(f, n), axis=0, dtype=np.uint8).astype(np.float32) / 255
        self.r, self.kind, self.every = np.array(b["r"], np.float32) * S, np.array(b["kind"]), b["every"]
        dough = material("dough", (0.8, 0.7, 0.5), 0.6)
        t = dough.node_tree
        a = t.nodes.new("ShaderNodeAttribute")
        a.attribute_name = "tint"
        t.links.new(a.outputs["Color"], t.nodes["Principled BSDF"].inputs["Base Color"])
        t.nodes["Principled BSDF"].inputs["Subsurface Weight"].default_value = 0.15
        t.nodes["Principled BSDF"].inputs["Subsurface Scale"].default_value = 0.05
        water = material("water", (0.72, 0.90, 0.98), 0.02)
        water.node_tree.nodes["Principled BSDF"].inputs["Transmission Weight"].default_value = 0.85
        water.node_tree.nodes["Principled BSDF"].inputs["IOR"].default_value = 1.2
        self.body = {"dough": self.surface("dough", dough, 0.024, 1.36, 7), "water": self.surface("water", water, 0.030, 1.75, 40)}

    def surface(self, name, mat, voxel, grow, calm):
        me = bpy.data.meshes.new(name)
        o = bpy.data.objects.new(name, me)
        sc.collection.objects.link(o)
        me.materials.append(mat)
        t = bpy.data.node_groups.new(name, "GeometryNodeTree")
        t.interface.new_socket("Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
        t.interface.new_socket("Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")
        N = lambda k, **kw: self._node(t, k, **kw)  # noqa: E731
        i, out = N("NodeGroupInput"), N("NodeGroupOutput")
        rad, tint = N("GeometryNodeInputNamedAttribute", data_type="FLOAT"), N("GeometryNodeInputNamedAttribute", data_type="FLOAT_COLOR")
        rad.inputs["Name"].default_value, tint.inputs["Name"].default_value = "rad", "tint"
        pts, vol, mesh = N("GeometryNodeMeshToPoints"), N("GeometryNodePointsToVolume"), N("GeometryNodeVolumeToMesh")
        for q in (vol, mesh):
            for sock in q.inputs:
                if sock.name == "Resolution Mode":
                    sock.default_value = "Size"
            if hasattr(q, "resolution_mode"):
                q.resolution_mode = "VOXEL_SIZE"
        vol.inputs["Voxel Size"].default_value = mesh.inputs["Voxel Size"].default_value = voxel
        mesh.inputs["Threshold"].default_value = 0.12
        near, pick, keep, sm, mt = N("GeometryNodeSampleNearest"), N("GeometryNodeSampleIndex", data_type="FLOAT_COLOR"), N("GeometryNodeStoreNamedAttribute", data_type="FLOAT_COLOR"), N("GeometryNodeSetShadeSmooth"), N("GeometryNodeSetMaterial")
        keep.inputs["Name"].default_value, mt.inputs["Material"].default_value = "tint", mat
        blur = N("GeometryNodeBlurAttribute", data_type="FLOAT_COLOR")
        blur.inputs["Iterations"].default_value = 3
        L = t.links.new
        g_ = lambda q: next(x for x in q.outputs if x.type == "GEOMETRY" and x.enabled)  # noqa: E731
        value = lambda q: next(x for x in q.outputs if x.enabled and x.name in ("Attribute", "Value"))  # noqa: E731
        slot = lambda q, nm: next(x for x in q.inputs if x.enabled and x.name == nm)  # noqa: E731
        L(i.outputs[0], pts.inputs["Mesh"])
        L(value(rad), pts.inputs["Radius"])
        L(g_(pts), vol.inputs["Points"])
        L(value(rad), vol.inputs["Radius"])
        L(vol.outputs["Volume"], mesh.inputs["Volume"])
        pos, ease, move = N("GeometryNodeInputPosition"), N("GeometryNodeBlurAttribute", data_type="FLOAT_VECTOR"), N("GeometryNodeSetPosition")
        ease.inputs["Iterations"].default_value = calm
        L(pos.outputs[0], next(x for x in ease.inputs if x.enabled and x.name == "Value"))
        L(mesh.outputs["Mesh"], move.inputs["Geometry"])
        L(next(x for x in ease.outputs if x.enabled), move.inputs["Position"])
        L(move.outputs[0], keep.inputs["Geometry"])
        L(g_(pts), near.inputs["Geometry"])
        L(g_(pts), pick.inputs["Geometry"])
        L(value(tint), slot(pick, "Value"))
        L(near.outputs["Index"], pick.inputs["Index"])
        L(value(pick), slot(blur, "Value"))
        L(value(blur), slot(keep, "Value"))
        L(g_(keep), sm.inputs[0])
        L(g_(sm), mt.inputs["Geometry"])
        L(g_(mt), out.inputs[0])
        o.modifiers.new("surface", "NODES").node_group = t
        o["grow"] = grow
        return o

    @staticmethod
    def _node(t, k, **kw):
        n = t.nodes.new(k)
        for a, v in kw.items():
            setattr(n, a, v)
        return n

    def set(self, i):
        u = min(i / self.every, len(self.x) - 1)
        a, b = int(u), min(int(u) + 1, len(self.x) - 1)
        x, w = self.x[a] + (self.x[b] - self.x[a]) * (u - a), self.w[a]
        k = np.clip(w / 0.35, 0, 1)[:, None]
        rgb = np.array([[0.86, 0.80, 0.66]]) * (1 - k) + np.array([[0.66, 0.46, 0.24]]) * k
        rgb[(self.kind == 2) & (w < 0.05)] = 0.9
        wet = w > 0.75
        for nm, sel in (("dough", ~wet), ("water", wet)):
            o = self.body[nm]
            me = o.data
            me.clear_geometry()
            n = int(sel.sum())
            o.hide_render = n == 0
            if not n:
                continue
            me.vertices.add(n)
            me.vertices.foreach_set("co", x[sel].astype(np.float32).ravel())
            me.attributes.new("rad", "FLOAT", "POINT").data.foreach_set("value", (self.r[sel] * o["grow"]).astype(np.float32))
            me.attributes.new("tint", "FLOAT_COLOR", "POINT").data.foreach_set("color", np.c_[rgb[sel], np.ones(n)].astype(np.float32).ravel())
            me.update()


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

    grains = Grains(c["beads"]) if c.get("beads") else None

    def put(i, key=None):
        if grains and key is None:
            grains.set(i)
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
elif MODE == "middle":  # the pose for the first calibration
    a = Arm()
    a.set([math.radians(x) for x in (0, 17.5, 65, 0, 10, 0)], 0.045)
    studio((0.62, -1.20, 0.42), (0.17, 0, 0.19), 60, (1600, 1100), 160)
    sc.camera.data.dof.use_dof = False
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
    for i in range(0 if c.get("beads") else c["n"]):
        put(i, i)
    for act in bpy.data.actions:
        fcs = act.fcurves if hasattr(act, "fcurves") else [f for l in act.layers for s in l.strips for b in s.channelbags for f in b.fcurves]
        for f in fcs:
            for k in f.keyframe_points:
                k.interpolation = "LINEAR"
    duo = len(c["arms"]) > 1
    if c.get("crumbs"):
        m = material("crumb", (0.36, 0.17, 0.05), 0.9)
        for x, y, r, gone in c["crumbs"]:
            bpy.ops.mesh.primitive_ico_sphere_add(radius=r * S * 1.12, subdivisions=1, location=(x * S, y * S, r * S * 0.7), rotation=(x * 900, y * 700, 0))
            o = bpy.context.object
            o.data.materials.append(m)
            for f, h in ((0, False), (gone, True)) if gone < c["n"] else ():
                o.hide_render = h
                o.keyframe_insert("hide_render", frame=f)
    cam = studio((1.35, -0.66, 0.60) if duo else (1.02, -0.70, 0.50), (0.13, 0, 0.12) if duo else (0.15, 0.0, 0.13), 46 if duo else 48, (1280, 720), 40)
    cam.data.dof.aperture_fstop = 2.0
    sc.frame_start, sc.frame_end = 0, c["n"] - 1
    sc.render.fps = c["fps"]
    sc.render.image_settings.file_format = "JPEG"
    sc.render.image_settings.quality = 93
    sc.render.filepath = OUT
    # slow drift around the scene
    t = Vector((0.19, -0.02, 0.135) if c.get("beads") else (0.13, 0, 0.12)) * S
    if c.get("beads"):
        cam.location = t + Vector((0.80, -0.62, 0.50)) * S
    r0 = (cam.location - t) * (1.22 if c.get("crumbs") else 1)
    for f, deg in ((0, -9), (c["n"] - 1, 9)):
        cam.location = t + Matrix.Rotation(math.radians(deg), 3, "Z") @ r0
        cam.rotation_euler = (t - cam.location).to_track_quat("-Z", "Y").to_euler()
        cam.keyframe_insert("location", frame=f)
        cam.keyframe_insert("rotation_euler", frame=f)
    if c.get("beads"):  # the grains change shape, so every frame is set and rendered on its own
        sc.cycles.max_bounces, sc.cycles.transmission_bounces = 12, 12
        cam.data.dof.aperture_fstop = 4.0
        cam.data.lens = 36.5
        base = OUT
        for f in [int(A[4])] if len(A) > 4 else range(0, c["n"], 2):  # twice as fast
            sc.frame_set(f)
            put(f)
            sc.render.filepath = OUT if len(A) > 4 else f"{base}{f // 2:04d}.jpg"
            bpy.ops.render.render(write_still=True)
    elif len(A) > 4:  # single test frame
        sc.frame_set(int(A[4]))
        still()
    else:
        bpy.ops.render.render(animation=True)
