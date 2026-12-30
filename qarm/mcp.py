# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""MCP server on stdio: gives opencode, qflow or any MCP client the arm's skills.

    qarm mcp        (needs a running `qarm serve`)
"""

from __future__ import annotations

import json
import sys

import httpx

from . import __version__
from .config import Config, token


def main():
    cfg = Config.load()
    http = httpx.Client(base_url=f"http://127.0.0.1:{cfg.port}", headers={"Authorization": f"Bearer {token()}"}, timeout=600)

    def tools():
        t = [dict(name=x["function"]["name"], description=x["function"]["description"], inputSchema=x["function"]["parameters"])
             for x in http.get("/api/tools").raise_for_status().json() if x["function"]["name"] != "inspect"]
        t.append(dict(name="ask_arm", description="Give the arm's own local model a task in plain language; it plans and moves by itself.",
                      inputSchema=dict(type="object", properties=dict(text=dict(type="string")), required=["text"])))
        t.append(dict(name="stop", description="Stop all motion at once.", inputSchema=dict(type="object", properties={})))
        return t

    def call(name, args):
        if name == "ask_arm":
            return http.post("/api/ask", json=dict(text=args["text"])).json()
        if name == "stop":
            return http.post("/api/stop").json()
        return http.post("/api/skill", json=dict(name=name, args=args)).json()

    for line in sys.stdin:
        if not line.strip():
            continue
        m = json.loads(line)
        if "id" not in m:
            continue
        out = dict(jsonrpc="2.0", id=m["id"])
        try:
            k, p = m.get("method"), m.get("params") or {}
            if k == "initialize":
                out["result"] = dict(protocolVersion=p.get("protocolVersion", "2025-06-18"), capabilities=dict(tools={}), serverInfo=dict(name="quantarm", version=__version__),
                                     instructions="A real robot arm. Positions are cm on the table: x forward, y left. Call look first.")
            elif k == "ping":
                out["result"] = {}
            elif k == "tools/list":
                out["result"] = dict(tools=tools())
            elif k == "tools/call":
                r = call(p["name"], p.get("arguments") or {})
                out["result"] = dict(content=[dict(type="text", text=json.dumps(r, ensure_ascii=False))], isError=r.get("ok") is False)
            else:
                out["error"] = dict(code=-32601, message=f"unknown method {k}")
        except httpx.ConnectError:
            out["error"] = dict(code=-32000, message="the arm server is not running; start it with: qarm serve")
        except Exception as e:  # noqa: BLE001 - a bad call must not end the session
            out["error"] = dict(code=-32000, message=f"{type(e).__name__}: {e}")
        print(json.dumps(out, ensure_ascii=False), flush=True)
