# 9. Two arms, a moving base, and which computer

## Two arms

![Two arms](../media/duo.png)

Everything is ready for a second arm: planner, skills, simulator, web app and the model's tools.

1. Build the second arm in the same way, with its own power box, adapter and camera.
2. Join both bases with two rails (`4-two-arms_petg-cf.3mf`, four M3×12 per rail). They then stand exactly 500 mm apart.
3. Calibrate each arm with its own name and place:

```bash
uv run qarm calibrate --arm left  --port /dev/ttyACM0 --y 0.25
uv run qarm calibrate --arm right --port /dev/ttyACM1 --y=-0.25
uv run qarm serve --real --arm left --arm right
```

USB numbers can swap after a restart, so use the paths under `/dev/serial/by-id/`.

Each arm avoids the other one while it plans. They can pass things in the air (20 of 20 in simulation) and carry one long object together (20 of 20). One arm moves while the other waits, except when they carry together.

**More than two:** the software takes a list of arms and nothing in it is limited to two. Only pairs were tested.

**Do you need two for bread?** No. One arm does all of it. A second one could hold the bowl or hand over tools, but it adds risk and little value here.

## A moving base

The arm weighs 2.5 kg and tips over if it reaches out from something light. For a cart:

- The cart should weigh at least 10 kg or stand 50 cm wide, with the arm bolted to the middle.
- Lock the wheels before the arm moves. The software treats the base as fixed.
- 12 V LiFePO₄ battery, 20 Ah: about 7 hours at the average draw of 2.5 A, without the computer. LiFePO₄ reaches 14.6 V while charging, and that is too much for the servos (12.6 V). Put a 12 V regulator for 10 A in between.
- After every move the arm must look at the table again. "Look around" does that.

A cart that drives itself is a project of its own and not part of this one.

## Which computer?

The control loop needs little: one core and 1 GB. The language model decides.

| Setup | Good for | Notes |
|---|---|---|
| **Your Omarchy laptop or desktop with a big graphics card** | the best start | everything on one machine, 27B model, about 1 s per step |
| **Raspberry Pi 5 (8 GB) at the arm, model on the desktop** | everyday use | the arm stays on, the Pi does control, camera and web app. Set `ollama_url = "http://desktop:11434"` |
| Mini PC (N100 or similar) with Omarchy at the arm, model on the desktop | everyday use **with** Omarchy | about the price of a Pi with case and supply, and an ordinary x86 machine |
| Raspberry Pi alone with a small model | trying things out | expect many seconds per step. Not measured |

**Omarchy on a Raspberry Pi?** Officially Omarchy is for x86. On 25 December 2026, I found only unofficial ARM ports with experimental status. For an arm that must simply work, take Raspberry Pi OS (64 bit) on the Pi. It needs no desktop, because the interface is in the browser. If you want Omarchy at the arm as well, the mini PC is the calm choice.

QuantArm itself is ordinary Python. MuJoCo, OpenCV and Numba offer packages for 64-bit ARM. It has not been run on a Pi yet.

### Settings for a Pi

```toml
host = "0.0.0.0"                      # reachable from your home network, never from the internet
allowed_hosts = ["quantarm.local"]
ollama_url = "http://192.168.1.20:11434"
```

On the desktop, Ollama must listen on the network: `OLLAMA_HOST=0.0.0.0`. It has no password, so allow only the Pi in the firewall.
