# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Local LLM brain: a tool-calling loop over Ollama.

The model never sees joint angles.  It picks skills and objects; geometry,
collision checks and force limits stay in qarm.robot, where they are exact.
"""

from __future__ import annotations

import base64
import io
import json
import threading
import time
from typing import Callable

import httpx

from .robot import Robot

OLLAMA = "http://127.0.0.1:11434"
DEFAULT_MODEL = "qwen3.8-256k:27b"

SYSTEM = """You are QuantArm, a friendly desk robot. You act only through the tools.

World: a table seen from above. x points forward, y points left, z up, all in centimetres. A gripper holds one thing at a time.
{arms}

Rules
- Use exact object names from the scene. Never invent objects or positions.
- One step at a time: pick, then place. Read each result; if ok is false, use its msg to try something different, at most twice, then explain.
- Do exactly what was asked and nothing more. If the request has a condition, compare the numbers first; when nothing qualifies, move nothing and say so.
- Before a pick, check that the gripper is empty. Clear things off an object before you pick it.
- To move something onto or into an object use place(on=...). For left / right / near, compute x and y from the scene (left = larger y) and leave 3 cm of free space.
- If the request is impossible, unsafe (hurting someone, throwing things) or about something not in the scene, do not move. Say why.
- If the request is only a question, answer it without moving; use inspect when you need to see details.
- When everything is done, reply in one or two short sentences, in the user's language."""


def _tool(name, desc, props=None, req=()):
    return {"type": "function", "function": {"name": name, "description": desc, "parameters": {
        "type": "object", "properties": props or {}, "required": list(req)}}}


def tools(arms: list[str], vision: bool, pump: bool, eyes: bool = False, kitchen: bool = False, house: bool = True) -> list[dict]:
    two = len(arms) > 1
    A = {"arm": {"type": "string", "enum": arms, "description": "which arm; leave out to let the robot choose"}} if two else {}
    S, N = {"type": "string"}, {"type": "number"}
    t = [
        _tool("look", "List all objects with position, size and what they are on or in."),
        _tool("pick", "Grasp an object and lift it.", {"name": S, **A}, ["name"]),
        _tool("place", "Put the held object down: either on/in another object, or at table coordinates.",
              {"on": {**S, "description": "name of the object to put it on or in"}, "x": N, "y": N, **A}),
        _tool("move", "Move the empty or loaded gripper to a point in the air.", {"x": N, "y": N, "z": N, **A}, ["x", "y", "z"]),
        _tool("open_gripper", "Let go of whatever is held, right here.", A),
        _tool("give", "Offer the held object to the person and release it when they pull.", A),
        _tool("weigh", "Weigh the held object, in grams.", A),
        _tool("gesture", "Express something with a movement.", {"kind": {"type": "string", "enum": ["wave", "nod", "no"]}, **A}, ["kind"]),
        _tool("guide", "Let the person move the arm by hand (on), or hold still again (off).", {"on": {"type": "boolean"}, **A}, ["on"]),
        _tool("teach", "Record a movement that the person shows by hand.", {"name": S, "seconds": N, **A}, ["name"]),
        _tool("replay", "Repeat a movement learned with teach.", {"name": S}, ["name"]),
        _tool("remind", "Tell the person something later, for example when the tea is ready.", {"minutes": N, "text": S}, ["minutes", "text"]),
        _tool("home", "Return to the resting pose.", A),
    ]
    if house:
        t += [
            _tool("wipe", "Wipe a rectangle of the table with the held sponge or cloth. The area must be free: move things away first.", {"x1": N, "y1": N, "x2": N, "y2": N, **A}, ["x1", "y1", "x2", "y2"]),
            _tool("press", "Push a button or switch with the fingertip. The gripper must be empty.", {"name": S, **A}, ["name"]),
            _tool("learn_button", "The person has put the closed fingertip on a button: remember it under this name.", {"name": S, **A}, ["name"]),
        ]
    if pump:
        t.append(_tool("water", "Water a potted plant.", {"name": S, "ml": {**N, "description": "5 to 200, usually 30 to 60"}}, ["name", "ml"]))
    if kitchen:
        t += [
            _tool("bread", "Make bread overnight. start = weigh, pour, stir and cover (about 9 minutes, needs nothing else from you); next = go on after a waiting time or after help; status = how far it is; cancel. "
                  "The person does the shaping and everything at the oven.", {"action": {"type": "string", "enum": ["start", "next", "status", "cancel"]},
                                                                            "flour_g": {**N, "description": "250 to 450"}, "room_c": {**N, "description": "room temperature, default 21"}}, ["action"]),
            _tool("pour", "Pour from the held jar or cup into the bowl on the scale, until `grams` more are in it. Leave grams out to empty it.", {"grams": N, **A}),
            _tool("stir", "Stir the bowl with the held spoon.", {"turns": {**N, "description": "10 to 40"}, **A}, ["turns"]),
            _tool("put_back", "Return the held kitchen tool to its own place. Use this instead of place for jars, spoon and cover.", A),
            _tool("learn_item", "The person has put the open fingers around the grip of a kitchen tool: remember that place.", {"name": S, **A}, ["name"]),
        ]
    if vision:
        t.append(_tool("inspect", "Look closely at an object with the wrist camera; you receive the picture.", {"name": S}, ["name"]))
    if eyes:
        t.append(_tool("who", "Look around for people and recognise those you were introduced to."))
    if two:
        t.append(_tool("handover", "Pass the held object from one arm to the other in the air.", {"to": {"type": "string", "enum": arms}}, ["to"]))
        t.append(_tool("carry_together", "Both arms lift one long object and set it down centred at x, y.", {"name": S, "x": N, "y": N}, ["name", "x", "y"]))
    return t


class Agent:
    def __init__(self, robot: Robot, model=DEFAULT_MODEL, url=OLLAMA, think: str | bool = False, camera: Callable[[str], bytes] | None = None,
                 on_event: Callable[[dict], None] | None = None, num_ctx=16384, max_steps=30, temperature=0.2):
        self.robot, self.model, self.url, self.think = robot, model, url, think
        self.camera, self.emit = camera, on_event or (lambda e: None)
        self.num_ctx, self.max_steps, self.temperature = num_ctx, max_steps, temperature
        self.cancel = threading.Event()
        self.http = httpx.Client(timeout=httpx.Timeout(300, connect=5))
        self.vision = camera is not None and "vision" in self._caps()
        self.reset()

    def _caps(self):
        try:
            return self.http.post(f"{self.url}/api/show", json={"model": self.model}).json().get("capabilities", [])
        except httpx.HTTPError:
            return []

    def reset(self):
        m = self.robot.mounts
        arms = ("One arm, base at x=0, y=0. " if len(m) == 1 else f"{len(m)} arms: " + "; ".join(
            f"{n} has its base at x={v.pos[0] * 100:.0f}, y={v.pos[1] * 100:.0f}" for n, v in m.items()) + ". ") + "Each arm reaches about 13 to 42 cm from its base."
        self.messages = [{"role": "system", "content": SYSTEM.format(arms=arms)}]
        self.tools = tools(list(m), self.vision, self.robot.pump is not None, bool(self.robot.eyes), bool(self.robot.kitchen))

    def scene(self) -> str:
        s = self.robot.look()
        rows = []
        for o in s["objects"]:
            t = f"- {o['name']}: x={o['x']:.0f} y={o['y']:.0f} top={o['top']:.0f}"
            t += "".join(f" {k}={v}" for k, v in o.items() if k not in ("name", "x", "y", "top", "what", "size_cm"))
            if o["what"].replace(" ", "_") != o["name"]:
                t += f" ({o['what']})"
            rows.append(t)
        if self.robot.buttons:
            rows.append("Buttons I was shown: " + ", ".join(self.robot.buttons))
        held = [f"{a} holds {v['holding'] or 'nothing'}" for a, v in s["arms"].items()]
        return "Scene now:\n" + "\n".join(rows or ["- the table is empty"]) + "\n" + "; ".join(held)

    def _chat(self):
        """One model turn, streamed. Returns the assistant message and timing."""
        body = dict(model=self.model, messages=self.messages, tools=self.tools, stream=True, think=self.think, keep_alive="30m",
                    options=dict(num_ctx=self.num_ctx, temperature=self.temperature))
        text, calls, thought, stats = "", [], "", {}
        t0 = time.time()
        first = None
        with self.http.stream("POST", f"{self.url}/api/chat", json=body) as r:
            if r.status_code != 200:
                r.read()
                raise RuntimeError(f"ollama: {r.text[:200]}")
            for ln in r.iter_lines():
                if self.cancel.is_set():
                    break
                if not ln:
                    continue
                d = json.loads(ln)
                m = d.get("message", {})
                if first is None and (m.get("content") or m.get("tool_calls") or m.get("thinking")):
                    first = time.time() - t0
                thought += m.get("thinking") or ""
                if m.get("content"):
                    text += m["content"]
                    self.emit(dict(type="token", text=m["content"]))
                calls += m.get("tool_calls") or []
                if d.get("done"):
                    stats = dict(total_s=round(time.time() - t0, 2), first_s=round(first or 0, 2), prompt=d.get("prompt_eval_count"), out=d.get("eval_count"))
        msg = {"role": "assistant", "content": text}
        if thought:
            msg["thinking"] = thought
        if calls:
            msg["tool_calls"] = calls
        return msg, stats

    def run(self, request: str) -> dict:
        """Carry out one user request. Returns the final text, the steps and timing."""
        self.cancel.clear()
        if self.robot.memory and not self.robot.memory.scanned:
            self.robot.do("look", scan=True)
        self._trim()
        self.messages.append({"role": "user", "content": f"{request}\n\n[{self.scene()}]"})
        steps, llm_s, nudged, checked = [], 0.0, False, False
        for _ in range(self.max_steps):
            msg, st = self._chat()
            llm_s += st.get("total_s", 0)
            self.messages.append(msg)
            if self.cancel.is_set():
                return dict(text="Stopped.", steps=steps, llm_s=llm_s, stopped=True)
            if not msg.get("tool_calls"):
                if not msg["content"].strip() and not nudged:
                    nudged = True
                    self.messages.append({"role": "user", "content": "Finish the request or say in one sentence what happened."})
                    continue
                if not checked and sum(s["ok"] is not False and s["name"] in ("pick", "place", "handover", "carry_together") for s in steps) >= 3:
                    checked = True  # look at the result before claiming success
                    self.emit(dict(type="check"))
                    self.messages.append({"role": "user", "content": f"[{self.scene()}]\nCompare this with the request: \"{request}\". If something is not as asked, correct it now. If all is right, or cannot be done, give your short final answer."})
                    continue
                self.emit(dict(type="final", text=msg["content"]))
                return dict(text=msg["content"].strip(), steps=steps, llm_s=round(llm_s, 2))
            for c in msg["tool_calls"]:
                name, args = c["function"]["name"], c["function"].get("arguments") or {}
                if isinstance(args, str):
                    args = json.loads(args or "{}")
                args = {k: v for k, v in args.items() if v not in (None, "", "null")}
                self.emit(dict(type="call", name=name, args=args))
                res, img = self.call(name, args)
                steps.append(dict(name=name, args=args, ok=res.get("ok"), msg=res.get("msg"), llm_s=st.get("total_s")))
                self.emit(dict(type="result", name=name, **{k: v for k, v in res.items() if k in ("ok", "msg")}))
                self.messages.append({"role": "tool", "tool_name": name, "content": json.dumps(res, ensure_ascii=False)})
                if img:
                    self.messages.append({"role": "user", "content": f"[wrist camera picture of {args.get('name')}]", "images": [img]})
                if self.cancel.is_set():
                    return dict(text="Stopped.", steps=steps, llm_s=llm_s, stopped=True)
        return dict(text="I ran out of steps.", steps=steps, llm_s=round(llm_s, 2))

    def _trim(self, keep=60):
        """Long sessions: forget old turns, always starting at a user message."""
        if len(self.messages) > keep:
            i = next((k for k in range(len(self.messages) - keep // 2, len(self.messages)) if self.messages[k]["role"] == "user" and "images" not in self.messages[k]), None)
            if i:
                self.messages = self.messages[:1] + self.messages[i:]

    def call(self, name: str, args: dict) -> tuple[dict, str | None]:
        allowed = {t["function"]["name"]: t["function"]["parameters"] for t in self.tools}
        if name not in allowed:
            return dict(ok=False, msg=f"unknown tool {name}; use {', '.join(allowed)}"), None
        extra = set(args) - set(allowed[name]["properties"])
        args = {k: v for k, v in args.items() if k not in extra}
        missing = [k for k in allowed[name]["required"] if k not in args]
        if missing:
            return dict(ok=False, msg=f"missing argument {', '.join(missing)}"), None
        for k in ("x", "y", "z", "ml", "grams", "turns", "flour_g", "room_c", "seconds"):
            if k in args:
                try:
                    args[k] = float(args[k])
                except (TypeError, ValueError):
                    return dict(ok=False, msg=f"{k} must be a number"), None
        if name == "inspect":
            r = self.robot.do("inspect_pose", **args)
            if not r["ok"] or not self.camera:
                return r, None
            self.robot.runner.wait(0.2)
            return dict(ok=True, msg="picture attached"), base64.b64encode(self.camera(r["arm"])).decode()
        if name == "look":
            args["scan"] = True
        r = self.robot.do({"open_gripper": "open"}.get(name, name), **args)
        if name != "look" and not r["ok"]:
            r = {**r, "scene": self.scene()}
        return r, None


def sim_camera(world, size=(640, 480)) -> Callable[[str], bytes]:
    """JPEG from the simulated wrist camera."""
    from PIL import Image

    def snap(arm: str) -> bytes:
        b = io.BytesIO()
        Image.fromarray(world.render(f"{arm}_wrist_cam", *size)).save(b, "JPEG", quality=88)
        return b.getvalue()

    return snap


def unload(model: str, url=OLLAMA):
    httpx.post(f"{url}/api/generate", json={"model": model, "keep_alive": 0}, timeout=30)
