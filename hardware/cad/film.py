# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
"""Step pictures and the assembly film, recorded from docs/demo.html in a headless Chromium.

    uv run python -m qarm.demo                         first: the page it records
    uv run python hardware/cad/film.py stills          docs/img/steps/*.jpg, about a minute
    uv run python hardware/cad/film.py film            media/assembly.mp4, about 3 minutes (real time)

Needs chromium and ffmpeg.
"""

import asyncio
import base64
import io
import json
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

import websockets
from PIL import Image

ROOT = Path(__file__).resolve().parent.parent.parent


async def record(what: str, tmp: Path, port: int):
    browser = subprocess.Popen(["chromium", "--headless=new", "--use-angle=gl", "--enable-gpu", "--ignore-gpu-blocklist", f"--remote-debugging-port={port}", f"--user-data-dir={tmp}/chrome",
                                "--no-first-run", "--window-size=1280,720", "about:blank"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        for _ in range(50):
            try:
                tabs = json.load(urllib.request.urlopen(f"http://127.0.0.1:{port}/json"))
                break
            except OSError:
                time.sleep(0.2)
        async with websockets.connect(next(t for t in tabs if t["type"] == "page")["webSocketDebuggerUrl"], max_size=2**28) as ws:
            sent, frames = 0, []

            async def cmd(method, **params):
                nonlocal sent
                sent += 1
                me = sent
                await ws.send(json.dumps(dict(id=me, method=method, params=params)))
                while True:
                    r = json.loads(await ws.recv())
                    if r.get("method") == "Page.screencastFrame":
                        q = r["params"]
                        f = tmp / f"{len(frames):05d}.jpg"
                        f.write_bytes(base64.b64decode(q["data"]))
                        frames.append((q["metadata"]["timestamp"], f))
                        sent += 1
                        await ws.send(json.dumps(dict(id=sent, method="Page.screencastFrameAck", params=dict(sessionId=q["sessionId"]))))
                    if r.get("id") == me:
                        return r.get("result", r)

            async def js(code):
                r = await cmd("Runtime.evaluate", expression=code, returnByValue=True)
                if "exceptionDetails" in r:
                    raise RuntimeError(f"{code}: {r['exceptionDetails']}")
                return r["result"].get("value")

            async def where():
                return [int(v) for v in (await js("document.querySelector('#stepno').textContent")).split("/")]

            await cmd("Page.enable")
            await cmd("Emulation.setDeviceMetricsOverride", width=1500, height=720, deviceScaleFactor=1, mobile=False)
            await cmd("Page.navigate", url=(ROOT / "docs/demo.html").as_uri())
            await asyncio.sleep(4)
            await js("qarm.show('build')")
            n = (await where())[1]
            if what == "stills":
                out = ROOT / "docs/img/steps"
                out.mkdir(parents=True, exist_ok=True)
                for i in range(n):
                    shots = []
                    for apart in ("true", "false"):  # left: how it goes in, right: done
                        await js(f"qarm.setApart({apart}); qarm.showStep({i}); qarm.snap(); qarm.setT(60)")
                        await asyncio.sleep(0.4)
                        r = await cmd("Page.captureScreenshot", format="png", clip=dict(x=190, y=40, width=760, height=640, scale=1))
                        shots.append(Image.open(io.BytesIO(base64.b64decode(r["data"]))).convert("RGB"))
                    both = Image.new("RGB", (760 * 2 + 12, 640), "white")
                    both.paste(shots[0], (0, 0))
                    both.paste(shots[1], (772, 0))
                    both.save(out / f"{i + 1:02d}.jpg", quality=84)
                for old in out.glob("*.jpg"):
                    if int(old.stem) > n:
                        old.unlink()
                print(n, "pictures")
                return
            await js("qarm.showStep(0);document.querySelector('#playall').click()")
            await cmd("Page.startScreencast", format="jpeg", quality=92, everyNthFrame=1)
            end, limit = None, time.time() + 420
            while time.time() < min(limit, end or limit):
                if end is None and (await where())[0] == n:
                    end = time.time() + 7
                await asyncio.sleep(0.01)
                await js("1")
            await cmd("Page.stopScreencast")
            (tmp / "list.txt").write_text("".join(f"file '{f}'\nduration {max(b - a, 0.001):.4f}\n" for (a, f), (b, _) in zip(frames, frames[1:])))
            print(len(frames), "frames,", round(frames[-1][0] - frames[0][0]), "s")
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", str(tmp / "list.txt"), "-vf", "fps=25,format=yuv420p", "-c:v", "libx264", "-crf", "23",
                        "-preset", "slow", "-movflags", "+faststart", str(ROOT / "media/assembly.mp4")], check=True)
    finally:
        browser.terminate()
        browser.wait()


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else ""
    if what not in ("stills", "film"):
        raise SystemExit(__doc__)
    with tempfile.TemporaryDirectory(prefix="qarm-film-", ignore_cleanup_errors=True) as d:
        asyncio.run(record(what, Path(d), 9341 if what == "film" else 9342))
