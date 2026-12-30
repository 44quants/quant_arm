# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Web server: browser app, WebSocket state, JSON API for other agents."""

from __future__ import annotations

import asyncio
import base64
import hmac
import json
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, RedirectResponse, Response
from fastapi.staticfiles import StaticFiles

from . import scenes
from .agent import Agent
from .bake import desktop
from .config import CONF, DATA, Config, load_buttons, load_kitchen, token
from .house import Reminders
from .robot import Robot, fail

HERE = Path(__file__).parent
WEB = {"index.html", "app.js", "style.css"}
HINTS = {
    "workshop": ["Put the cubes in the tray, but not the green one", "Podlej bazylię, jeśli ma sucho", "Put the tomato in the tray, gently", "Stack all three cubes"],
    "cubes": ["Sort: red and yellow into the bin, the rest into the tray", "Build a tower of three", "Swap the red and the blue cube"],
    "plants": ["Water the plant that needs it most", "Move the mint to x=36 y=10"],
    "bakery": ["Start a loaf of bread with 400 g of flour", "Pour 100 g of water into the bowl", "How is the bread doing?"],
    "home": ["I spilled crumbs where the remote and the pill box lie. Put them into the tray and wipe there", "Press the coffee machine button and remind me in 1 minute to take the coffee"],
    "duo": ["Carry the beam 7 cm forward together", "Pass the marker to the other arm and put it in the right tray", "Red cube left tray, blue cube right tray"],
}


class Session:
    """One robot with its agent. Skills and model turns run one at a time on one worker thread."""

    def __init__(self, make, cfg: Config, scene: str, source: str):
        self.make, self.cfg, self.scene, self.source = make, cfg, scene, source
        self.pool = ThreadPoolExecutor(1, "qarm-work")  # one thread: OpenGL contexts and turns stay ordered
        self.doing = ""
        self.clients: set[asyncio.Queue] = set()
        self.loop: asyncio.AbstractEventLoop | None = None
        self.robot: Robot | None = None
        self.agent: Agent | None = None

    def start(self):
        self.robot, cams = self.make(self.scene)
        self.cams = cams
        self.robot.eyes = cams
        self.robot.set_zones(self.cfg.zones)
        if self.robot.kitchen and self.robot.baker is None:
            from .bake import Baker

            self.robot.baker = Baker(self.robot)
        self.robot.on_event = lambda m: setattr(self, "doing", m)
        self.agent = Agent(self.robot, model=self.cfg.model, url=self.cfg.ollama_url, camera=self.snap, on_event=self.emit)

    def snap(self, arm: str) -> bytes:
        from .vision import jpeg

        return jpeg(self.cams[arm].shoot())

    def close(self):
        if self.robot:
            self.robot.stop()
            self.robot.runner.close()
            for a in self.robot.arms.values():
                if hasattr(a.b, "bus"):
                    a.hold()  # servos keep holding; cutting torque would drop the arm

    def emit(self, m: dict):
        s = json.dumps(m)
        if self.loop:
            for q in list(self.clients):
                self.loop.call_soon_threadsafe(self._put, q, s)

    @staticmethod
    def _put(q, s):
        if q.full():
            q.get_nowait()
        q.put_nowait(s)

    @property
    def busy(self):
        return self.robot.busy.locked() or bool(self.doing)

    # work, on the worker thread
    def ask(self, text: str) -> dict:
        self.doing = "thinking"
        try:
            r = self.agent.run(text)
        except Exception as e:  # noqa: BLE001 - report, keep serving
            r = dict(text=f"The model is not available: {e}", steps=[], error=True)
        finally:
            self.doing = ""
        self.emit(dict(type="done", text=r["text"]))
        return r

    def skill(self, name: str, args: dict) -> dict:
        self.doing = name
        try:
            r, _ = self.agent.call(name, args)
        finally:
            self.doing = ""
        self.emit(dict(type="note", ok=r["ok"], msg=f"{name}: {r['msg']}"))
        return r

    def switch(self, scene: str):
        self.close()
        self.scene = scene
        self.start()
        self.emit(self.hello())

    # views
    def hello(self) -> dict:
        r = self.robot
        w = getattr(r, "world", None)
        props = [dict(name=p.name, label=p.label, kind=p.kind, size=list(map(float, p.size)), rgba=p.rgba) for p in w.props] if w else self._seen()
        return dict(type="hello", arms=[dict(name=m.name, pos=list(m.pos), yaw=m.yaw) for m in r.mounts.values()], props=props,
                    scenes=list(scenes.SCENES) if w else [], hints=HINTS.get(self.scene, []), model=self.cfg.model,
                    beads=dict(r=w.grains.r.round(5).tolist(), kind=w.grains.kind.tolist()) if getattr(w, "grains", None) else None)

    def _beads(self, w) -> dict:
        b = lambda a: base64.b64encode(a.tobytes()).decode()  # noqa: E731
        return dict(x=b((w.grains.x * 4000).astype("<i2")), w=b((w.grains.wet * 255).astype("u1")))

    def _seen(self):
        return [dict(name=o.name, label=o.label, kind=o.kind, size=([o.size[0] / 2, o.size[2] / 2] if o.round else (o.size / 2).tolist()), rgba="0.6 0.65 0.7 1") for o in self.robot.objects().values()]

    def state(self) -> dict:
        r = self.robot
        arms = {}
        from . import geometry as g

        rated = np.array([j.rated_nm for j in g.JOINTS])
        for n, a in r.arms.items():
            s = a.state
            p, _ = r.plan_tcp(n, s.q)
            arms[n] = dict(q=s.q.round(4).tolist(), grip=round(s.grip, 4), mode=a.mode, fault=a.fault, load=np.abs(s.tau / rated).round(2).tolist(), temp=float(s.temp.max()),
                           volt=s.volt, tcp=p.round(4).tolist(), held=r.held.get(n, {}).get("name"))
        w = getattr(r, "world", None)
        if w:
            props = {}
            with w.lock:
                for p in w.props:
                    b = w.data.body(p.name)
                    props[p.name] = [*b.xpos.round(4).tolist(), *b.xquat.round(4).tolist()]
        else:
            props = {o.name: [*o.pos.round(4).tolist(), float(np.cos(o.yaw / 2)), 0, 0, float(np.sin(o.yaw / 2))] for o in r.objects().values()}
        j = r.runner.jitter
        self._n = getattr(self, "_n", 0) + 1
        beads = dict(beads=self._beads(w)) if getattr(w, "grains", None) and self._n % 3 == 0 else {}
        return dict(type="state", **beads, arms=arms, props=props, busy=self.busy, doing=self.doing, source=self.source, jitter=max(j, default=0) * 1000)


def build(session: Session, cfg: Config) -> FastAPI:
    from contextlib import asynccontextmanager

    async def remind():
        """Waiting times of the bread: a note in the app and on the desktop, never a movement."""
        while True:
            await asyncio.sleep(5)
            r = session.robot
            b = r and r.baker
            msgs = [b.tick()] if b and not session.busy else []
            for m in r.reminders.due() if r else ():
                msgs.append(f"Reminder: {m}")
                await asyncio.to_thread(desktop, msgs[-1])
            for m in filter(None, msgs):
                session.emit(dict(type="note", ok=True, msg=m))

    @asynccontextmanager
    async def life(app):
        session.loop = asyncio.get_running_loop()
        await session.loop.run_in_executor(session.pool, session.start)
        timer = asyncio.create_task(remind())
        yield
        timer.cancel()
        session.close()

    app = FastAPI(title="QuantArm", lifespan=life, docs_url=None, redoc_url=None, openapi_url=None)
    hosts = {"127.0.0.1", "localhost", "[::1]", cfg.host, *cfg.allowed_hosts}

    def good_host(h: str) -> bool:
        return (h.rsplit(":", 1)[0] if not h.endswith("]") else h) in hosts

    def authed(req) -> bool:
        t = req.headers.get("authorization", "").removeprefix("Bearer ") or req.cookies.get("qarm", "")
        return hmac.compare_digest(t.encode(), token().encode())

    @app.middleware("http")
    async def guard(req: Request, nxt):
        if not good_host(req.headers.get("host", "")):
            return JSONResponse(dict(error="unknown host name; add it to allowed_hosts"), 421)
        q = req.query_params.get("token")
        if q and req.url.path == "/" and hmac.compare_digest(q.encode(), token().encode()):
            r = RedirectResponse("/", 303)
            r.set_cookie("qarm", q, httponly=True, samesite="strict", max_age=90 * 86400)
            return r
        if not authed(req):
            return JSONResponse(dict(error="not signed in: open the link printed by `qarm token`"), 401)
        r = await nxt(req)
        r.headers["Cache-Control"] = "no-cache"
        r.headers["X-Frame-Options"] = "DENY"
        return r

    def work(fn, *a):
        return asyncio.get_running_loop().run_in_executor(session.pool, fn, *a)

    @app.get("/")
    def index():
        return FileResponse(HERE / "web/index.html")

    @app.get("/api/scene")
    async def scene():
        return session.robot.look()

    @app.get("/api/tools")
    async def tools():
        return session.agent.tools

    @app.post("/api/skill")
    async def skill(req: Request):
        d = await req.json()
        if session.busy:
            return fail("busy with another task")
        return await work(session.skill, str(d.get("name")), dict(d.get("args") or {}))

    @app.post("/api/ask")
    async def ask(req: Request):
        d = await req.json()
        if session.busy:
            return fail("busy with another task")
        return await work(session.ask, str(d.get("text", ""))[:4000])

    @app.post("/api/stop")
    async def stop():
        session.agent.cancel.set()
        return session.robot.stop()

    @app.get("/api/camera/{arm}.jpg")
    async def camera(arm: str):
        if arm not in session.cams:
            raise HTTPException(404)
        if session.busy:
            raise HTTPException(503, "busy")
        return Response(await work(session.snap, arm), media_type="image/jpeg")

    @app.websocket("/ws")
    async def ws(sock: WebSocket):
        origin = sock.headers.get("origin", "")
        if not good_host(sock.headers.get("host", "")) or (origin and origin.split("://")[-1] != sock.headers.get("host")) or not authed(sock):
            await sock.accept()
            await sock.close(4401)
            return
        await sock.accept()
        q: asyncio.Queue = asyncio.Queue(500)
        session.clients.add(q)
        await sock.send_json(session.hello())

        async def push():
            nxt = 0.0
            while True:
                try:
                    await sock.send_text(await asyncio.wait_for(q.get(), max(nxt - time.monotonic(), 0.001)))
                except asyncio.TimeoutError:
                    nxt = time.monotonic() + 1 / 30
                    await sock.send_text(json.dumps(session.state()))

        task = asyncio.create_task(push())
        try:
            while True:
                handle(await sock.receive_json())
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            task.cancel()
            session.clients.discard(q)

    def handle(m: dict):
        r, c = session.robot, m.get("cmd")
        if c == "stop":
            session.agent.cancel.set()
            r.stop()
        elif c == "ask" and not session.busy:
            session.pool.submit(session.ask, str(m.get("text", ""))[:4000])
        elif c == "skill" and not session.busy:
            session.pool.submit(session.skill, str(m.get("name")), dict(m.get("args") or {}))
        elif c == "look" and not session.busy:
            session.pool.submit(session.skill, "look", {})
        elif c == "scene" and m.get("name") in scenes.SCENES and hasattr(r, "world"):
            session.agent.cancel.set()
            r.stop()
            session.pool.submit(session.switch, m["name"])
        elif c == "speed":
            for a in r.arms.values():
                a.scale = float(np.clip(m.get("v", 1), 0.05, 1.0))  # Arm keeps it below its top speed
        elif c == "reset":
            for a in r.arms.values():
                try:
                    a.reset()
                except Exception as e:  # noqa: BLE001
                    a.stop(str(e))
        elif c in ("stream", "grip") and not session.busy and m.get("arm") in r.arms:
            a = r.arms[m["arm"]]
            if c == "grip":
                a.gripper(float(m["open"]), 15)
                return
            why = r.jog(m["arm"], np.array(m["q"], float))
            if why:
                session.emit(dict(type="note", ok=False, msg=why))

    app.mount("/vendor", StaticFiles(directory=HERE / "web/vendor"))
    app.mount("/assets", StaticFiles(directory=HERE / "assets"))

    @app.get("/{name}")
    def static(name: str):
        if name not in WEB:
            raise HTTPException(404)
        return FileResponse(HERE / "web" / name)

    return app


def make_sim(emulate=False, eyes="sim", cfg: Config | None = None):
    """Factory of simulated robots for Session."""

    def make(scene):
        from .robot import sim_robot
        from .vision import CamModel, Scanner, SimCamera, WorldModel

        mounts, props = scenes.SCENES[scene]()
        r = sim_robot(mounts, props, emulate=emulate, fills=scenes.FILLS.get(scene, ()))
        if scene == "bakery":
            from .bake import Baker

            r.baker = Baker(r, path=Path(tempfile.mkdtemp(prefix="qarm-")) / "bread.json")  # a simulated loaf must not touch the real one
        cams = {m.name: SimCamera(r.world, m.name) for m in mounts}
        if eyes == "camera":
            r.perceive = r.memory = WorldModel(Scanner(r, cams, {m.name: CamModel() for m in mounts}, cfg.model, cfg.ollama_url))
        r.runner.start()
        return r, cams

    return make


def make_real(names: list[str], cfg: Config):
    """Factory of the physical robot."""

    def make(_scene):
        from .arm import Arm, Runner
        from .bus import Bus
        from .hardware import ArmConfig, HardwareArm
        from .mjcf import Mount
        from .vision import CamModel, Scanner, UsbCamera, WorldModel

        arms, mounts, cams, models = [], [], {}, {}
        for n in names:
            c = ArmConfig.load(n)
            h = HardwareArm(Bus.open(c.port), c)
            h.torque(True)
            arms.append(Arm(h))
            arms[-1].top_speed = float(np.clip(cfg.max_speed, 0.05, 1.0))
            mounts.append(Mount(n, tuple(c.pos), c.yaw))
            models[n] = CamModel.load(c.camera)
            cams[n] = UsbCamera(cfg.cameras.get(n, 0), (models[n].w, models[n].h), c.camera.get("focus"), c.camera.get("flip", False))
        r = Robot(arms, mounts, Runner(arms), lambda: [])
        r.perceive = r.memory = WorldModel(Scanner(r, cams, models, cfg.model, cfg.ollama_url))
        if cfg.pump_port:
            from .pump import SerialPump

            r.pump = p = SerialPump(cfg.pump_port)
            if cfg.plants:
                r.soil = lambda: (lambda m: {k: m[ch] for k, ch in cfg.plants.items()})(p.moisture())
        if cfg.scale_port:
            from .pump import SerialScale

            r.scale = SerialScale(cfg.scale_port)
        r.reminders, r.buttons, r.buttons_file = Reminders(DATA / "reminders.json"), load_buttons(), CONF / "buttons.json"
        if cfg.bakery:
            r.kitchen = load_kitchen()
            r.memory.set_tools(r.kitchen)
        r.runner.start()
        return r, cams

    return make
