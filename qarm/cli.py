# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""qarm - command line of the QuantArm project."""

from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Optional

import typer
from rich.console import Console
from rich.table import Table

from .config import CONF, Config, token as get_token

app = typer.Typer(add_completion=False, no_args_is_help=True, help="QuantArm: a 3D-printed robot arm run by small local models.")
con = Console()


@app.command()
def serve(
    real: bool = typer.Option(False, "--real", help="drive the physical arm (default: physics simulation)"),
    arm: list[str] = typer.Option(["a1"], help="physical arm name, repeat for more arms"),
    scene: str = typer.Option("workshop", help="simulated table: workshop, cubes, plants, home, bakery, duo"),
    emulate: bool = typer.Option(False, help="simulate, but through the real servo driver and wire protocol"),
    eyes: str = typer.Option("sim", help="simulation only: 'sim' = perfect knowledge, 'camera' = scan with the wrist camera and the vision model"),
    model: Optional[str] = typer.Option(None, help="Ollama model"),
    host: Optional[str] = typer.Option(None), port: Optional[int] = typer.Option(None),
):
    """Start the robot and the browser app."""
    import uvicorn

    from .server import Session, build, make_real, make_sim

    cfg = Config.load()
    cfg.model, cfg.host, cfg.port = model or cfg.model, host or cfg.host, port or cfg.port
    make = make_real(arm, cfg) if real else make_sim(emulate, eyes, cfg)
    s = Session(make, cfg, scene, "ready" if real else "simulation" + (", emulated servos" if emulate else ""))
    con.print(f"[bold]QuantArm[/]  {'physical arm ' + ', '.join(arm) if real else 'simulation'}  model {cfg.model}")
    con.print(f"open  http://{cfg.host}:{cfg.port}/?token={get_token()}", soft_wrap=True)
    uvicorn.run(build(s, cfg), host=cfg.host, port=cfg.port, log_level="warning")


@app.command()
def ask(text: str, scene: str = "workshop", model: Optional[str] = None, eyes: str = "sim"):
    """One request in a private simulation, printed step by step."""
    from .agent import Agent
    from .server import make_sim
    from .vision import jpeg

    cfg = Config.load()
    cfg.model = model or cfg.model
    r, cams = make_sim(False, eyes, cfg)(scene)

    def show(e):
        if e["type"] == "call":
            con.print(f"  [cyan]{e['name']}[/] {json.dumps(e['args'], ensure_ascii=False)}")
        elif e["type"] == "result":
            con.print(f"    [{'green' if e['ok'] else 'red'}]{e['msg']}[/]")

    a = Agent(r, cfg.model, cfg.ollama_url, camera=lambda n: jpeg(cams[n].shoot()), on_event=show)
    x = a.run(text)
    con.print(x["text"])
    con.print(f"[dim]{len(x['steps'])} steps, model {x['llm_s']:.1f} s[/]")
    r.runner.close()


@app.command()
def token(rotate: bool = typer.Option(False, "--rotate", help="make a new token; old links stop working")):
    """Print the login link."""
    con.print(f"http://127.0.0.1:{Config.load().port}/?token={get_token(rotate)}", soft_wrap=True)


@app.command()
def bench(model: list[str] = typer.Option([], help="repeat to compare models"), runs: int = 1, only: Optional[str] = None,
          think: str = typer.Option("off", help="off, low, medium, high"), out: Path = Path("docs/data/llm_bench.json"),
          seed: int = typer.Option(100, help="any other number moves and turns the objects a little and gives other camera noise")):
    """Natural-language task benchmark, judged on the physics state."""
    from .bench import main

    main(model or [Config.load().model], runs, out, only, False if think == "off" else think, seed)


@app.command()
def mcp():
    """MCP server on stdio for opencode, qflow and other agents."""
    from .mcp import main

    main()


@app.command()
def unit():
    """Print a systemd user service that starts the arm at login."""
    import shutil
    import sys

    exe = shutil.which("qarm") or f"{Path(sys.executable).parent}/qarm"
    print(f"[Unit]\nDescription=QuantArm\nAfter=network.target\n\n[Service]\nExecStart={exe} serve --real\nRestart=on-failure\nRestartSec=3\nNice=-5\n\n[Install]\nWantedBy=default.target")


# ---- commissioning --------------------------------------------------------------------
def servo_list(text: str) -> list[int]:
    """"1-4,7" -> [1, 2, 3, 4, 7]"""
    out = []
    for part in text.split(","):
        a, _, b = part.strip().partition("-")
        try:
            out += range(int(a), int(b or a) + 1)
        except ValueError:
            raise typer.BadParameter(f"'{text}': write 1-4 or 1,2,5") from None
    return out


def _bus(port):
    from .bus import Bus

    return Bus.open(port)


@app.command("setup-servo")
def setup_servo(new_id: int = typer.Argument(..., min=1, max=10), port: str = "/dev/ttyACM0"):
    """Number and configure ONE new servo (only this servo connected), then centre its shaft."""
    from . import geometry as g
    from .bus import R
    from .hardware import setup_servo as prepare

    b = _bus(port)
    ids = b.scan(range(1, 31))
    if len(ids) != 1:
        con.print(f"[red]expected exactly one servo, found {ids or 'none'}[/]. Connect one servo, check 12 V power.")
        raise typer.Exit(1)
    if ids[0] != new_id:
        b.set_id(ids[0], new_id)
    prepare(b, new_id)
    b.write(new_id, R.GOAL_SPEED, 1000)
    b.write(new_id, R.GOAL_POS, 2048)
    b.write(new_id, R.TORQUE_ON, 1)
    time.sleep(2.5)
    pos = b.read(new_id, R.POS)
    b.write(new_id, R.TORQUE_ON, 0)
    where = "gripper" if new_id == g.GRIP_SERVO else next(j.name for j in g.JOINTS if new_id in j.servos)
    good = abs(pos - 2048) < 20
    con.print(f"[{'green' if good else 'red'}]servo {new_id} ({where}) {'ready' if good else 'did not reach its centre'}, position {pos}[/]. Write the number on the case.")


@app.command()
def doctor(port: str = "/dev/ttyACM0", servos: str = typer.Option("1-10", help="only these, for an arm that is still being built: 1-4 or 1,2,5")):
    """Check every servo: presence, voltage, temperature, faults, settings."""
    from .bus import BusError, R, faults
    from .hardware import SERVOS, SETUP, chain_hint

    want = [i for i in SERVOS if i in servo_list(servos)]
    b = _bus(port)
    t = Table("servo", "answers", "volt", "temp", "position", "faults", "settings")
    bad, silent = 0, []
    for i in want:
        if not b.ping(i):
            t.add_row(str(i), "[red]no[/]")
            bad += 1
            silent.append(i)
            continue
        try:
            wrong = [str(r[0]) for r, v in SETUP.items() if b.read(i, r) != v]
            f = faults(b.read(i, R.STATUS))
            bad += bool(wrong or f)
            t.add_row(str(i), "yes", f"{b.read(i, R.VOLT) / 10:.1f}", str(b.read(i, R.TEMP)), str(b.read(i, R.POS)), ", ".join(f) or "none", "ok" if not wrong else "[red]registers " + ", ".join(wrong) + "[/]")
        except BusError as e:
            bad += 1
            t.add_row(str(i), f"[red]{e}[/]")
    con.print(t)
    for line in chain_hint(silent, want):
        con.print(line)
    raise typer.Exit(1 if bad else 0)


@app.command()
def calibrate(arm: str = "a1", port: str = "/dev/ttyACM0", x: float = 0.0, y: float = 0.0, yaw: float = 0.0):
    """First calibration: centre the encoders and learn every motor direction by hand."""
    from . import geometry as g
    from .bus import R
    from .hardware import MID, SERVOS, ArmConfig, learn_joint, limits_eeprom, set_mid
    from .hardware import setup_servo as prepare

    b = _bus(port)
    missing = [i for i in SERVOS if not b.ping(i)]
    if missing:
        con.print(f"[red]servos {missing} do not answer[/]; run qarm doctor")
        raise typer.Exit(1)
    cfg = ArmConfig(name=arm, port=port, pos=(x, y, 0.0), yaw=yaw)
    for i in SERVOS:
        prepare(b, i)
    con.print("Motors are off. [bold]Support the arm with one hand during the whole calibration.[/]")
    con.print("Bring every joint to its middle pose (picture in docs/06-calibration.md):")
    for j, m in zip(g.JOINTS, MID):
        con.print(f"  {j.name}: {m:.1f} deg")
    typer.confirm("In position, gripper half open?", abort=True)
    for i in SERVOS:
        set_mid(b, i)
    hint = ["turn the base to the LEFT (seen from behind)", "lean the upper arm FORWARD", "bend the elbow FORWARD", "roll the wrist counter-clockwise (seen from the gripper)", "tilt the hand FORWARD", "twist the tool plate counter-clockwise (seen from the gripper)"]
    for k, j in enumerate(g.JOINTS):
        while True:
            q0 = {s: b.read(s, R.POS) for s in j.servos}
            typer.prompt(f"{j.name}: {hint[k]} by about 20 degrees, then press Enter", default="", show_default=False)
            bad = learn_joint(cfg, k, q0, {s: b.read(s, R.POS) for s in j.servos})
            if not bad:
                con.print("  [green]ok[/]")
                break
            con.print("  [red]" + "; ".join(bad) + "[/]")
    s = g.GRIP_SERVO
    a = b.read(s, R.POS)
    typer.prompt("Close the gripper completely by hand, then press Enter", default="", show_default=False)
    c = b.read(s, R.POS)
    cfg.sign[s], cfg.zero[s] = (1 if a > c else -1), c
    limits_eeprom(b, cfg)
    cfg.calibrated = True
    cfg.save()
    con.print(f"[green]saved {ArmConfig.path(arm)}[/]\nNext: qarm calibrate-camera --arm {arm}")


@app.command("calibrate-camera")
def calibrate_camera(arm: str = "a1", emulate: bool = typer.Option(False, help="rehearse in the simulator")):
    """Precise calibration: the arm looks at the printed board from 24 poses and corrects itself."""
    from . import calibrate as C

    C.run(arm, emulate, con)


@app.command()
def accept(arm: str = "a1", emulate: bool = typer.Option(False, help="rehearse in the simulator"), minutes: float = typer.Option(10.0, help="length of the endurance part")):
    """Acceptance test of a finished arm: measures precision, contact, load and STOP, and writes a report."""
    from .accept import main

    raise typer.Exit(0 if main(arm, emulate, 1.0 if emulate and minutes == 10 else minutes, con) else 1)


@app.command()
def board(out: Path = Path("calibration_board.png")):
    """Write the calibration board as a PNG for printing at 300 dpi (A4, 100 % scale)."""
    from PIL import Image

    from .vision import board_image

    Image.fromarray(board_image(300 / 25.4 / 1, 0)).save(out, dpi=(300, 300))
    con.print(f"{out}: print at 100 %, squares must measure 36.0 mm")


@app.command()
def faces(action: str = typer.Argument(..., help="list, enroll, forget"), name: str = "", pictures: list[Path] = typer.Option([], "--picture"), device: int = 0):
    """Teach the arm who is who (stays on this computer)."""
    import cv2

    from .faces import Faces

    f = Faces()
    if action == "list":
        con.print(", ".join(f"{k} ({len(v)})" for k, v in f.people.items()) or "nobody enrolled")
    elif action == "forget":
        con.print("forgotten" if f.forget(name) else f"no '{name}'")
    elif action == "enroll" and name:
        if pictures:
            ims = [cv2.cvtColor(cv2.imread(str(p)), cv2.COLOR_BGR2RGB) for p in pictures]
        else:
            from .vision import UsbCamera

            c = UsbCamera(device)
            con.print("Look at the camera and slowly turn your head left and right")
            ims = [(time.sleep(0.4), c.shoot())[1] for _ in range(12)]
            c.close()
        n = f.enroll(name, ims)
        con.print(f"{name}: {n} of {len(ims)} pictures used" if n else "[red]no usable picture: exactly one face must be visible[/]")
    else:
        raise typer.BadParameter("use: list | enroll --name NAME | forget --name NAME")


@app.command()
def scale(action: str = typer.Argument("show", help="show, tare, calibrate"), port: Optional[str] = typer.Option(None, help="default: scale_port from the settings")):
    """Read, zero or calibrate the bread scale. Stop `qarm serve` first: only one program can use the port."""
    import serial

    port = port or Config.load().scale_port
    if not port:
        raise typer.BadParameter("no scale: give --port or set scale_port in the settings")

    def say(cmd: str) -> str:
        s.reset_input_buffer()
        s.write(f"{cmd}\n".encode())
        end = time.time() + 5
        while time.time() < end:
            x = s.readline().decode(errors="replace").strip()
            if x.startswith(("OK", "ERR")):
                return x
        return "ERR no answer"

    def do(cmd: str):
        x = say(cmd)
        con.print(f"[green]{x}[/]" if x.startswith("OK") else f"[red]{x}[/]")
        if not x.startswith("OK"):
            raise typer.Exit(1)

    with serial.Serial(port, 115200, timeout=1.0) as s:
        time.sleep(1.5)  # opening the port may restart the board
        do("V")
        if action == "tare":
            typer.prompt("Empty the scale, then press Enter", default="", show_default=False)
            do("T")
        elif action == "calibrate":
            typer.prompt("Empty the scale, then press Enter", default="", show_default=False)
            do("T")
            do(f"K {typer.prompt('Put on something of 500 to 2000 g and type its exact weight in grams', type=float)}")
        elif action != "show":
            raise typer.BadParameter("use: show, tare, calibrate")
        s.reset_input_buffer()
        for _ in range(40 if action == "show" else 5):
            x = s.readline().decode(errors="replace").strip()
            if x:
                con.print(f"{x} g")


if __name__ == "__main__":
    app()
