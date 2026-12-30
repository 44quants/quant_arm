# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Eyes: table scanning with the wrist camera, and the camera-based self-calibration.

Scanning: the local vision model names what it sees (boxes in the picture), a
colour mask finds the exact pixels, and a 3-D box or cylinder is fitted to the
outlines from several viewpoints.  That yields metric position, size, height
and yaw from one cheap camera, because the arm knows where it held the camera.
"""

from __future__ import annotations

import base64
import json
import copy
import math
import re
from dataclasses import dataclass, field

import cv2
import httpx
import numpy as np
from scipy.optimize import least_squares, minimize

from . import geometry as g
from . import kin
from .mjcf import manifest
from .plan import Obj

TILT = math.radians(42.0)  # camera module tilt in camera_mount


@dataclass
class CamModel:
    """Pinhole camera on the tool plate. R, p: camera (OpenCV axes) in the TCP frame."""

    w: int = 960
    h: int = 720
    f: float = 720 / 2 / math.tan(math.radians(35.0))
    cx: float = 480.0
    cy: float = 360.0
    dist: list = field(default_factory=lambda: [0.0] * 5)
    R: np.ndarray = field(default_factory=lambda: np.column_stack(
        [(0, -1, 0), (math.cos(TILT), 0, -math.sin(TILT)), (math.sin(TILT), 0, math.cos(TILT))]))
    p: np.ndarray = field(default_factory=lambda: np.array(
        [-0.058 + 0.019 * math.sin(TILT), 0, 0.050 + 0.019 * math.cos(TILT) - g.TCP_FROM_FLANGE / 1000]))

    @property
    def K(self):
        return np.array([[self.f, 0, self.cx], [0, self.f, self.cy], [0, 0, 1.0]])

    def world(self, tcp_p, tcp_R):
        """Camera pose in the world for a TCP pose."""
        return tcp_p + tcp_R @ self.p, tcp_R @ self.R

    def project(self, X, cam):
        """World points -> pixels (undistorted). Points behind the camera give nan."""
        c = (np.atleast_2d(X) - cam[0]) @ cam[1]
        z = np.where(c[:, 2] > 0.02, c[:, 2], np.nan)
        return np.column_stack([self.f * c[:, 0] / z + self.cx, self.f * c[:, 1] / z + self.cy])

    def ground(self, uv, cam, z=0.0):
        """Pixels -> points on the plane at height z."""
        uv = np.atleast_2d(np.asarray(uv, float))
        d = np.column_stack([(uv[:, 0] - self.cx) / self.f, (uv[:, 1] - self.cy) / self.f, np.ones(len(uv))]) @ cam[1].T
        return cam[0] + d * ((z - cam[0][2]) / d[:, 2])[:, None]

    def undistort(self, img):
        return cv2.undistort(img, self.K, np.array(self.dist)) if any(self.dist) else img

    def dump(self) -> dict:
        return dict(w=self.w, h=self.h, f=self.f, cx=self.cx, cy=self.cy, dist=list(map(float, self.dist)), R=self.R.tolist(), p=self.p.tolist())

    @classmethod
    def load(cls, d: dict) -> "CamModel":
        d = {k: v for k, v in d.items() if k in cls.__dataclass_fields__}  # "focus" and "flip" belong to UsbCamera
        return cls(**{**d, "R": np.array(d["R"]), "p": np.array(d["p"])}) if "R" in d else cls()


# ---- cameras -----------------------------------------------------------------------
class UsbCamera:
    """V4L2 camera; always returns the newest frame."""

    def __init__(self, device=0, size=(960, 720), focus: int | None = None, flip=False):
        import threading

        self.flip = flip  # the board sits in its holder the other way round; calibrate-camera finds out

        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
        if focus is not None:  # autofocus changes the focal length, so calibration needs it fixed
            self.cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
            self.cap.set(cv2.CAP_PROP_FOCUS, focus)
        if not self.cap.isOpened():
            raise RuntimeError(f"camera {device} does not open")
        self.frame, self.ok, self.n = None, True, 0
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self.ok:
            r, f = self.cap.read()
            if r:
                f = cv2.cvtColor(f, cv2.COLOR_BGR2RGB)
                self.frame, self.n = f[::-1, ::-1].copy() if self.flip else f, self.n + 1

    def shoot(self):
        import time

        n, end = self.n, time.time() + 2
        while self.n < n + 2 and time.time() < end:  # skip a frame taken during the motion
            time.sleep(0.01)
        if self.frame is None:
            raise RuntimeError("no picture from the camera")
        return self.frame.copy()

    def close(self):
        self.ok = False


class SimCamera:
    def __init__(self, world, arm: str, size=(960, 720)):
        self.w, self.arm, self.size = world, arm, size

    def shoot(self):
        return self.w.render(f"{self.arm}_wrist_cam", *self.size)


def jpeg(img, q=90) -> bytes:
    return cv2.imencode(".jpg", cv2.cvtColor(img, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, q])[1].tobytes()


# ---- naming with the vision model -----------------------------------------------------
ASK = ('Locate every separate object lying on the table, also small and flat ones. Ignore the black robot gripper, shadows and the table itself. '
       'Name each by its colour and what it is, for example "blue mug" or "green circuit board". Answer only with JSON: '
       '[{"name": "red cube", "kind": one of box, cylinder, sphere, pot, tray, pcb, "fragile": false, "bbox_2d": [x1, y1, x2, y2]}]')


def ground_objects(img, model, url) -> list[dict]:
    body = dict(model=model, stream=False, think=False, keep_alive="30m", options=dict(num_ctx=16384, temperature=0),
                messages=[dict(role="user", content=ASK, images=[base64.b64encode(jpeg(img)).decode()])])
    r = httpx.post(f"{url}/api/chat", json=body, timeout=300)
    r.raise_for_status()
    m = re.search(r"\[.*\]", r.json()["message"]["content"], re.S)
    out = []
    try:
        rows = json.loads(m.group(0)) if m else []
    except json.JSONDecodeError:
        rows = []
    h, w = img.shape[:2]
    for d in rows:
        b = d.get("bbox_2d")
        if isinstance(b, list) and len(b) == 4 and b[2] > b[0] and b[3] > b[1]:
            d["box"] = np.array(b, float) * [w, h, w, h] / 1000
            out.append(d)
    return out


# ---- masks ----------------------------------------------------------------------------
def table_mask(img, hide=None) -> np.ndarray:
    """Pixels that are neither table nor shadow. The table (or mat) must be plain."""
    lab = cv2.cvtColor(img, cv2.COLOR_RGB2LAB).astype(np.float32)
    s = (lab if hide is None else np.where(hide[..., None] > 0, np.nan, lab))[::8, ::8].reshape(-1, 3)
    s = s[np.isfinite(s[:, 0])]
    k = int(np.argmax(np.bincount((s[:, 0] / 8).astype(int), minlength=33)))  # most common brightness
    t = np.median(s[np.abs(s[:, 0] - (k * 8 + 4)) < 14], axis=0)
    dc = np.hypot(lab[..., 1] - t[1], lab[..., 2] - t[2])
    ratio = lab[..., 0] / max(t[0], 1)
    fg = (dc > 16) | (ratio < 0.66) | (ratio > 1.25)
    m = fg.astype(np.uint8) * 255
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))


_verts: dict = {}


def self_mask(cam: CamModel, opening=0.0) -> np.ndarray:
    """Where the camera sees the robot's own gripper, from the CAD model."""
    import trimesh

    from .mjcf import ASSETS

    m = np.zeros((cam.h, cam.w), np.uint8)
    for link, dy in (("tool", 0.0), ("jaw_a", opening / 2), ("jaw_b", -opening / 2)):
        for f in manifest()["links"][link]["meshes"]:
            if "metal" in f and link == "tool":
                continue
            if f not in _verts:
                t = trimesh.load(ASSETS / "meshes" / f)
                _verts[f] = np.asarray(t.triangles) / 1000
            tri = _verts[f] + [0, dy, -g.TCP_FROM_FLANGE / 1000]
            c = (tri.reshape(-1, 3) - cam.p) @ cam.R
            ok = (c[:, 2].reshape(-1, 3) > 0.012).all(1)
            uv = np.column_stack([cam.f * c[:, 0] / c[:, 2] + cam.cx, cam.f * c[:, 1] / c[:, 2] + cam.cy]).reshape(-1, 3, 2)[ok]
            uv = uv[(np.abs(uv) < 8000).all((1, 2))]
            for t in uv.astype(np.int32):
                cv2.fillConvexPoly(m, t, 255)
    return cv2.dilate(m, np.ones((9, 9), np.uint8))


# ---- shape fitting -----------------------------------------------------------------------
def shape_points(kind, v):
    """Outline points of the solid: box v = x y sx sy h yaw; round v = x y d h."""
    if kind in ("cylinder", "pot", "sphere"):
        x, y, d, h = v
        a = np.linspace(0, 2 * np.pi, 20, endpoint=False)
        if kind == "sphere":
            t = np.linspace(-1.4, 1.4, 7)
            return np.concatenate([np.column_stack([x + d / 2 * np.cos(e) * np.cos(a), y + d / 2 * np.cos(e) * np.sin(a), np.full(20, d / 2 * (1 + np.sin(e)))]) for e in t])
        c = np.column_stack([x + d / 2 * np.cos(a), y + d / 2 * np.sin(a)])
        return np.concatenate([np.column_stack([c, np.zeros(20)]), np.column_stack([c, np.full(20, h)])])
    x, y, sx, sy, h, yaw = v
    c, s = math.cos(yaw), math.sin(yaw)
    p = np.array([(i * sx / 2, j * sy / 2) for i in (-1, 1) for j in (-1, 1)]) @ np.array([[c, s], [-s, c]]) + [x, y]
    return np.concatenate([np.column_stack([p, np.zeros(4)]), np.column_stack([p, np.full(4, h)])])


def _iou(cam, view, kind, v):
    """Overlap of the predicted outline with the mask, ignoring hidden pixels."""
    uv = cam.project(shape_points(kind, v), view["cam"])
    if np.isnan(uv).any():
        return 0.0
    x0, y0, x1, y1 = view["roi"]
    k = view["k"]
    q = ((uv - [x0, y0]) * k).astype(np.float32)
    if (np.abs(q) > 6000).any():
        return 0.0
    m = np.zeros(view["m"].shape, np.uint8)
    cv2.fillConvexPoly(m, (cv2.convexHull(q)[:, 0] * 16).astype(np.int32), 255, cv2.LINE_AA, 4)
    a, b, w = m / 255.0, view["m"], view["see"]
    inter = float((np.minimum(a, b) * w).sum())
    area = float((np.maximum(a, b) * w).sum())
    return inter / max(area, 1.0)


def fit(cam, views, kind) -> tuple[np.ndarray, float]:
    rnd = kind in ("cylinder", "pot", "sphere")
    v0 = views[0]
    ys, xs = np.nonzero(v0["m"] > 0.5)
    pix = np.column_stack([xs, ys]) / v0["k"] + v0["roi"][:2]
    cs = cv2.convexHull(pix.astype(np.float32))[:, 0]
    best = (None, -1.0)

    def loss(v):
        size = v[2:4] if rnd else v[2:5]
        if min(size) < 0.002 or max(size) > 0.5:
            return 2.0
        return 1.0 - float(np.mean([_iou(cam, w, kind, v) for w in views]))

    starts = []
    for h in (0.01, 0.03, 0.06, 0.1):
        gp = cam.ground(cs, v0["cam"], h * 0.7)[:, :2].astype(np.float32)
        (x, y), (sx, sy), ang = cv2.minAreaRect(gp)
        sh = 1 - 0.4 * min(h / 0.1, 1)
        if kind == "sphere":
            starts.append([x, y, min(sx, sy), min(sx, sy)])
        elif rnd:
            starts.append([x, y, min(sx, sy), h])
        else:
            starts.append([x, y, max(sx * sh, 0.006), max(sy * sh, 0.006), h, math.radians(ang)])
            if h < 0.05:
                starts.append([x, y, max(min(sx, sy) * 0.8, 0.006), max(min(sx, sy) * 0.8, 0.006), h, math.radians(ang) + 0.5])
    starts.sort(key=loss)
    for s in starts[:3]:
        s = np.array(s)
        step = np.array([0.01, 0.01, 0.01, 0.015]) if rnd else np.array([0.01, 0.01, 0.01, 0.01, 0.015, 0.3])
        r = None
        for scale in (1.0, 0.3):
            simplex = np.vstack([s, s + np.diag(step * scale)])
            r = minimize(loss, s, method="Nelder-Mead", options=dict(initial_simplex=simplex, maxfev=350, xatol=1e-4, fatol=1e-4))
            s = r.x
        if 1 - r.fun > best[1]:
            best = (r.x, 1 - r.fun)
    return best


class Scanner:
    """Looks at the table from several poses and returns metric objects."""

    # joint poses (deg) with the lens about 40 cm above the table, looking down
    POSES = [(0, -8, 47, 0, 98, 0), (38, -8, 47, 0, 98, 0), (-38, -8, 47, 0, 98, 0)]

    def __init__(self, robot, camera, cams: dict, model, url):
        self.r, self.camera, self.cams, self.model, self.url = robot, camera, cams, model, url
        self.last = None  # annotated picture of the first view

    def shots(self, arm: str):
        a, cam = self.r.arms[arm], self.cams[arm]
        self.r._grip(a, 0.0, 5, wait=False)
        for pose in self.POSES:
            try:
                self.r._goto(a, np.radians(pose))
            except Exception:  # noqa: BLE001 - one blocked viewpoint is no reason to give up
                continue
            self.r.runner.wait(0.15)
            img = cam.undistort(self.camera[arm].shoot())
            p, R = self.r.plan.tcp(arm, a.state.q)
            hide = self_mask(cam, a.state.grip)
            m = table_mask(img, hide)
            m[hide > 0] = 0
            yield dict(img=img, cam=cam.world(p, R), mask=m, hide=hide)

    def scan(self, arm: str) -> list[Obj]:
        cam = self.cams[arm]
        views = list(self.shots(arm))
        if not views:
            raise RuntimeError("no free viewpoint to look from")
        found: list[dict] = []
        for vi, v in enumerate(views):
            names = ground_objects(v["img"], self.model, self.url)
            for d in names + self._blobs(cam, v, names):
                c = self._crop(cam, v, d["box"], d.get("kind"))
                if c is None:
                    continue
                gc = cam.ground([(d["box"][0] + d["box"][2]) / 2, (d["box"][1] + d["box"][3]) / 2], v["cam"], 0.02)[0]
                if not (abs(gc[0]) < 0.6 and abs(gc[1]) < 0.8):
                    continue
                found.append(dict(d, view=vi, crop=c, at=gc[:2]))
        objs = self._merge(cam, views, found)
        self.last = self._draw(cam, views[0], objs)
        return objs

    def _blobs(self, cam, v, names):
        """Things the model overlooked."""
        n, _, st, _ = cv2.connectedComponentsWithStats(v["mask"])
        out = []
        for x, y, w, h, area in st[1:]:
            if area < 250 or x <= 1 or y <= 1 or x + w >= cam.w - 1 or y + h >= cam.h - 1 or area > 0.2 * cam.w * cam.h:
                continue
            b = np.array([x, y, x + w, y + h], float)
            near = cv2.dilate(v["hide"], np.ones((7, 7), np.uint8))[int(y) : int(y + h), int(x) : int(x + w)]
            if near.any() or any(_overlap(b, d["box"]) > 0.15 for d in names):
                continue
            out.append(dict(name="unknown object", kind="box", box=b, blob=True))
        return out

    def _crop(self, cam, v, box, kind):
        x0, y0, x1, y1 = box
        if x0 < 3 or y0 < 3 or x1 > cam.w - 3 or y1 > cam.h - 3:
            return None  # cut off by the picture edge
        m = 10 + 0.12 * max(x1 - x0, y1 - y0)
        roi = np.array([max(x0 - m, 0), max(y0 - m, 0), min(x1 + m, cam.w), min(y1 + m, cam.h)]).astype(int)
        sub = v["mask"][roi[1] : roi[3], roi[0] : roi[2]].copy()
        hide = v["hide"][roi[1] : roi[3], roi[0] : roi[2]]
        if kind == "pot":  # leaves are not part of the pot
            hsv = cv2.cvtColor(v["img"][roi[1] : roi[3], roi[0] : roi[2]], cv2.COLOR_RGB2HSV)
            leaf = (hsv[..., 0] > 33) & (hsv[..., 0] < 95) & (hsv[..., 1] > 70) & (hsv[..., 2] > 40)
            leaf = cv2.dilate(leaf.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
        else:
            leaf = np.zeros_like(sub, bool)
        sub[leaf] = 0
        # keep only what touches the box core
        n, lab, st, cen = cv2.connectedComponentsWithStats(sub)
        keep = np.zeros_like(sub)
        inner = np.zeros_like(sub)
        cv2.rectangle(inner, (int(x0 - roi[0]), int(y0 - roi[1])), (int(x1 - roi[0]), int(y1 - roi[1])), 255, -1)
        for i in range(1, n):
            px = lab == i
            if (px & (inner > 0)).sum() > 0.6 * px.sum() and px.sum() > 40:
                keep[px] = 255
        if keep.sum() < 255 * 120:
            return None
        k = min(1.0, 90 / max(sub.shape))
        size = (max(int(sub.shape[1] * k), 8), max(int(sub.shape[0] * k), 8))
        see = (((hide == 0) & ~leaf).astype(np.float32))
        m2 = cv2.resize(keep.astype(np.float32) / 255, size, interpolation=cv2.INTER_AREA)
        return dict(cam=v["cam"], roi=roi, k=np.array([size[0] / sub.shape[1], size[1] / sub.shape[0]]), m=m2, see=cv2.resize(see, size, interpolation=cv2.INTER_AREA),
                    hidden=float((hide[inner > 0] > 0).mean()))

    def _merge(self, cam, views, found):
        """One entry per physical object, fitted to all views that show it."""
        groups: list[dict] = []
        for d in sorted(found, key=lambda d: (d["crop"]["hidden"] > 0.05, d.get("blob", False), d["view"])):
            kind = d.get("kind") if d.get("kind") in ("box", "cylinder", "sphere", "pot", "tray", "pcb") else "box"
            for gr in groups:
                if any(x["view"] == d["view"] for x in gr["seen"]):
                    if gr["seen"][0]["view"] == d["view"]:
                        continue
                uv = cam.project(shape_points(gr["kind"], gr["v"]), views[d["view"]]["cam"])
                if np.isnan(uv).any():
                    continue
                if _overlap(np.array([*uv.min(0), *uv.max(0)]), d["box"]) > 0.3:
                    if d["crop"]["hidden"] < 0.25:
                        gr["seen"].append(d)
                        v, q = fit(cam, [x["crop"] for x in gr["seen"]], gr["kind"])
                        if q > 0.6:
                            gr["v"], gr["q"] = v, q
                    break
            else:
                v, q = fit(cam, [d["crop"]], kind)
                if v is not None and q > 0.55:
                    groups.append(dict(name=d["name"], kind=kind, v=v, q=q, seen=[d], fragile=bool(d.get("fragile"))))
        out: list[Obj] = []
        for gr in groups:
            o = self._obj(gr)
            if o.size[2] < 0.0015 or max(o.size) > 0.45:
                continue
            same = [x for x in out if np.hypot(*(x.pos - o.pos)[:2]) < 0.4 * min(*x.size[:2], *o.size[:2])]
            if same:
                continue
            base, k = o.name, 2
            while any(x.name == o.name for x in out):
                o.name = f"{base}_{k}"
                k += 1
            out.append(o)
        return out

    @staticmethod
    def _obj(gr) -> Obj:
        v, kind = gr["v"], gr["kind"]
        info = {"fragile": True} if gr["fragile"] or kind in ("pcb",) else {}
        if kind in ("cylinder", "pot", "sphere"):
            x, y, d, h = v
            h = d if kind == "sphere" else h
            size, yaw = np.array([d, d, h]), 0.0
        else:
            x, y, sx, sy, h, yaw = v
            size, yaw = np.array([sx, sy, h]), float(kin.wrap(yaw))
        name = re.sub(r"[^a-z0-9]+", "_", gr["name"].lower()).strip("_") or "object"
        return Obj(name, np.array([x, y, h / 2]), size, yaw, kind, gr["name"], info=info)

    def _draw(self, cam, view, objs):
        im = view["img"].copy()
        for o in objs:
            v = [*o.pos[:2], o.size[0], o.size[2]] if o.round else [*o.pos[:2], *o.size, o.yaw]
            uv = cam.project(shape_points(o.kind, v), view["cam"])
            if np.isnan(uv).any():
                continue
            cv2.polylines(im, [cv2.convexHull(uv.astype(np.float32)).astype(np.int32)], True, (255, 110, 20), 2, cv2.LINE_AA)
            x, y = uv.min(0)
            cv2.putText(im, f"{o.name} h={o.size[2] * 100:.1f}cm", (int(x), max(int(y) - 6, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 40, 0), 1, cv2.LINE_AA)
        return im


def _overlap(a, b):
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    i = w * h
    return i / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i)


class WorldModel:
    """Memory of the table between scans; the robot's own actions update it."""

    def __init__(self, scanner: Scanner):
        self.s, self.objs = scanner, {}
        self.scanned = False
        self.tools: dict[str, Obj] = {}  # taught places, not searched with the camera

    def set_tools(self, props):
        from .robot import tool_obj

        self.tools = {p.name: tool_obj(p) for p in props}
        self.objs.update(copy.deepcopy(self.tools))

    def __call__(self) -> list[Obj]:
        r = self.s.r
        for arm, h in r.held.items():
            o = self.objs.get(h["name"])
            if o is None:
                continue
            p, R = r.plan.tcp(arm, r.arms[arm].state.q)
            W = R @ h["R"]
            o.pos = p + R @ h["p"]
            up = int(np.argmax(np.abs(W[2])))
            s = np.asarray(h["size"], float)
            if up == 2 or h["kind"] in ("pot", "sphere"):
                o.size, o.yaw = s.copy(), math.atan2(W[1, 0], W[0, 0])
            else:
                i, j = [n for n in range(3) if n != up]
                o.size, o.yaw = np.array([s[i], s[j], s[up]]), math.atan2(W[1, i], W[0, i])
        return list(self.objs.values())

    def let_go(self, name: str, dropped=False):
        """The gripper opens now: remember where the object is, resting on what is under it."""
        self()
        o = self.objs.get(name)
        if o is None:
            return
        o.held_by = None
        if dropped:  # it fell or was taken; nobody knows where it is until the next scan
            del self.objs[name]
            self.scanned = False
            return
        under = [b.bottom + 0.004 if b.kind == "tray" else b.top for b in self.objs.values() if b is not o and not b.held_by
                 and abs(o.pos[0] - b.pos[0]) < b.size[0] / 2 and abs(o.pos[1] - b.pos[1]) < b.size[1] / 2 and b.top < o.pos[2] + 0.01]
        o.pos = np.array([o.pos[0], o.pos[1], max(under, default=0.0) + o.size[2] / 2])

    def refresh(self, arm: str | None = None):
        """Scan again with every free arm; what is held stays known."""
        r = self.s.r
        free = [a for a in ([arm] if arm else r.arms) if a not in r.held]
        held = {h["name"]: self.objs[h["name"]] for h in r.held.values() if h["name"] in self.objs}
        if not free:
            return
        new: dict[str, Obj] = {}
        for a in free:
            for o in self.s.scan(a):
                if any(np.hypot(*(x.pos - o.pos)[:2]) < 0.5 * min(x.size[0], o.size[0]) for x in new.values()):
                    continue
                n, k = o.name, 2
                while o.name in new or o.name in held:
                    o.name, k = f"{n}_{k}", k + 1
                new[o.name] = o
        # a scan also sees the taught tools; keep the exact places and drop what overlaps them
        fixed = {k: self.objs.get(k) or copy.deepcopy(v) for k, v in self.tools.items() if k not in held}
        new = {k: o for k, o in new.items() if all(np.hypot(*(o.pos - t.pos)[:2]) > max(t.size[:2]) / 2 + 0.03 for t in fixed.values())}
        self.objs = {**new, **fixed, **held}
        self.scanned = True


# ---- self-calibration ---------------------------------------------------------------------
BOARD = dict(nx=7, ny=5, square=0.036, marker=0.027)


def board():
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    return cv2.aruco.CharucoBoard((BOARD["nx"], BOARD["ny"]), BOARD["square"], BOARD["marker"], d)


def board_image(px_per_mm=12, margin_mm=0):
    s = BOARD["square"] * 1000 * px_per_mm
    return board().generateImage((int(BOARD["nx"] * s), int(BOARD["ny"] * s)), marginSize=int(margin_mm * px_per_mm))


def find_board(img):
    """(corner ids, pixels) of the calibration board, or None."""
    c, ids, _, _ = cv2.aruco.CharucoDetector(board()).detectBoard(cv2.cvtColor(img, cv2.COLOR_RGB2GRAY))
    if ids is None or len(ids) < 8:
        return None
    return ids.ravel(), c.reshape(-1, 2)


def calibrate(frames, cam: CamModel, intrinsics=True):
    """frames: [(q measured, ids, pixels)]. Solves joint zero errors J2..J6, camera mount and lens.

    The board may lie anywhere. J1's zero is a free choice (it only rotates the
    table frame), so it stays as set. Returns (dq [rad] to subtract, CamModel, rms px).
    """
    pts = board().getChessboardCorners().astype(float)
    if intrinsics:
        obj = [pts[i].astype(np.float32) for _, i, _ in frames]
        img = [u.astype(np.float32).reshape(-1, 1, 2) for _, _, u in frames]
        flags = cv2.CALIB_FIX_ASPECT_RATIO | cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3
        _, K, D, _, _ = cv2.calibrateCamera(obj, img, (cam.w, cam.h), cam.K.copy(), None, flags=flags)
        cam = CamModel(cam.w, cam.h, float(K[0, 0]), float(K[0, 2]), float(K[1, 2]), D.ravel()[:5].tolist(), cam.R, cam.p)
    und = [cv2.undistortPoints(u.reshape(-1, 1, 2), cam.K, np.array(cam.dist), P=cam.K).reshape(-1, 2) for _, _, u in frames]
    # start value for the board pose from the first frame
    ok, rv, tv = cv2.solvePnP(pts[frames[0][1]], und[0], cam.K, None)
    p, R = cam.world(*kin.fk(frames[0][0]))
    Rb, _ = cv2.Rodrigues(rv)
    b0, _ = cv2.Rodrigues(R @ Rb)
    x0 = np.concatenate([np.zeros(5), np.zeros(3), np.zeros(3), b0.ravel(), p + R @ tv.ravel()])

    def res(x, prior=True):
        dq = np.concatenate([[0], x[:5]])
        Rc = cam.R @ cv2.Rodrigues(x[5:8])[0]
        pc = cam.p + x[8:11]
        B, tb = cv2.Rodrigues(x[11:14])[0], x[14:17]
        out = []
        for (q, ids, _), u in zip(frames, und):
            tp, tR = kin.fk(q - dq)
            c = (pts[ids] @ B.T + tb - tp - tR @ pc) @ (tR @ Rc)
            out.append((cam.f * c[:, :2] / c[:, 2:] + [cam.cx, cam.cy] - u).ravel())
        r = np.concatenate(out)
        # weak priors: assembly errors are a few degrees and millimetres
        return np.concatenate([r, x[:5] / 0.10, x[5:8] / 0.10, x[8:11] / 0.004]) if prior else r

    s = least_squares(res, x0, loss="soft_l1", f_scale=1.0)
    x = s.x
    new = CamModel(cam.w, cam.h, cam.f, cam.cx, cam.cy, cam.dist, cam.R @ cv2.Rodrigues(x[5:8])[0], cam.p + x[8:11])
    e = res(x, False).reshape(-1, 2)
    return np.concatenate([[0], x[:5]]), new, float(np.sqrt((e**2).sum(1).mean()))


def calibrate_any_way_up(frames, cam: CamModel):
    """Like calibrate(), but notices a camera that sits upside down. Returns (dq, CamModel, rms, turned).

    The fit alone would hide it: it turns the camera model, the geometry is right, and the language model
    gets every picture upside down. So the pictures are turned instead and the calibration is done again.
    """
    a = calibrate(frames, cam)
    if a[1].R[:, 0] @ cam.R[:, 0] > 0 and a[2] < 3.0:
        return *a, False
    b = calibrate([(q, ids, np.array([cam.w - 1, cam.h - 1]) - uv) for q, ids, uv in frames], cam)
    return (*b, True) if b[1].R[:, 0] @ cam.R[:, 0] > 0 and b[2] < max(a[2], 3.0) else (*a, False)


def calib_poses(n=24, seed=4, centre=(0.27, 0.0)):
    """Joint poses that look at a board lying near `centre` from many directions."""
    rng, cam, out = np.random.default_rng(seed), CamModel(), []
    while len(out) < n:
        tilt, az, roll = rng.uniform(0, 0.6), rng.uniform(-np.pi, np.pi), rng.uniform(-0.8, 0.8)
        z = -np.array([math.sin(tilt) * math.cos(az), math.sin(tilt) * math.sin(az), math.cos(tilt)])
        x = np.array([0, -1.0, 0])
        x = x - z * (x @ z)
        x /= np.linalg.norm(x)
        Rc = np.column_stack([x, np.cross(z, x), z]) @ kin.rz(roll)
        c = np.array([*centre, 0]) - z * rng.uniform(0.24, 0.34) + np.append(rng.uniform(-0.03, 0.03, 2), 0)
        R = Rc @ cam.R.T
        s = kin.ik_all(c - R @ cam.p, R, margin=0.05)
        if s:
            out.append(min(s, key=lambda q: float(np.abs(q - kin.HOME).sum())))
    return out
