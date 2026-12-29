# 12. Power box and wiring

You can build all of this **without soldering**. If you want to try it, there is one good place to start: [the START button](#your-first-solder-joint).

The box does three things. The fuse protects the wires. START switches the arm on. **STOP switches it off, and it stays off until you press START again.** Everything here is 12 V and safe to touch. Mains voltage stays inside the closed power supply.

![Wiring](wiring.svg)

> **If you have an older copy of this drawing, throw it away.** Until 28 December 2026 it showed one relay that fed itself. With that circuit STOP did nothing once the arm was on. The new one needs two relays. A test in [`tests/test_wiring.py`](../tests/test_wiring.py) now checks the circuit, including the old mistake.

## With or without solder

| Place | Without solder | With solder |
|---|---|---|
| Joining wires | lever connectors | the same, they are better here |
| STOP, relays, fuse, adapter board | screw terminals and ready-made wires | not needed |
| Longer servo leads | ready-made pack, 3 × 30 cm and 3 × 90 cm (Waveshare 34322, see the [shopping list](03-shopping-list.md)) | cut the 5 spare short leads and add wire. Up to 30 joints, and those in moving parts can break. **Not for a first build**, see [make, reuse or buy](03-shopping-list.md#make-reuse-or-buy) |
| START | a **22 mm push button, NO contact, screw terminals** (about 15 PLN) and the printed lid `power_lid_22` | the small button PBW-12B: two joints |

## What you need

- printed: `power_box`, and `power_lid` or `power_lid_22`, all in plain PETG. Carbon fibre conducts electricity
- 2 car relays 12 V with sockets, fuse holder with a 10 A fuse, STOP button, START button
- 8 lever connectors for 5 wires, 4 × M3×10, 4 inserts M3×5, zip ties, tape or heat-shrink
- wire 1.5 mm²: red 80 and 60 cm, black 80 and 60 cm. Wire 0.5 mm²: red 2 × 25 and 15 cm, white 2 × 25 cm, black 15 cm

**A lever connector** joins every wire that you put into it. Take 11 mm of insulation off the wire and twist the strands. Lift the lever, push the wire in to the end, close the lever. Then pull: it must hold, and no bare copper may look out.

## Build the box

Nothing is connected to the power supply yet.

1. **Name the relay wires.** Every relay has small numbers beside its pins: 30, 85, 86, 87 and 87a. Push it into its socket and follow each pin to its wire. Put a strip of tape on each wire with **L** or **P** and the number, for example "P 87". Do not trust the colours, they differ between makers.
2. Wire **87a** is not used, but on relay P it carries 12 V whenever the arm is off. Cut off the bare end and close it with heat-shrink or tape, on both relays.
3. Lay both relays into the seats on the right. Two zip ties joined to a long one go through the tunnel and around each relay.
4. **STOP:** take the button apart, put it through the big hole in the lid from above, screw the ring on from below. Fix a red 0.5 mm² wire in each of the two screw terminals of its **NC** contact, usually marked 1 and 2.
5. **START:** the small one goes into the front wall, the 22 mm one into the second hole of `power_lid_22` (its NO contact, usually marked 3 and 4; then close the small hole in the front with tape). Connect a white wire to each contact.
6. Push the 1.5 mm² wires for the supply in through the hole marked **IN** and those for the arm through **ARM**. Tie each pair to its bridge with a zip tie, so that nobody can pull them out.
7. Number the lever connectors 1 to 6 with tape and connect them one after the other. Tick off each wire in this table:

<!-- connections -->
| Connector | Name | Wires that go in |
|---:|---|---|
| **1** | plus from the supply | supply plus, red 1.5 mm²; one wire of the fuse holder |
| **2** | plus behind the fuse | the other wire of the fuse holder; relay P, pin 30; STOP, first screw, red 0.5 mm² |
| **3** | plus behind STOP | STOP, second screw, red 0.5 mm²; START, first pin, white 0.5 mm²; relay L, pin 30 |
| **4** | both relay coils | START, second pin, white 0.5 mm²; relay L, pin 87; relay L, pin 86; relay P, pin 86 |
| **5** | minus | supply minus, black 1.5 mm²; relay L, pin 85; relay P, pin 85; connector 8, black 1.5 mm² |
| **6** | plus to the arm | relay P, pin 87; connector 7, red 1.5 mm² |
| **7** | plus in the base | connector 6, red 1.5 mm²; adapter board DC+, red 0.5 mm²; lead A red; lead B red |
| **8** | minus in the base | connector 5, black 1.5 mm²; adapter board DC−, black 0.5 mm²; lead A black; lead B black |
<!-- /connections -->

8. Compare once more with the drawing. Put the fuse in. Lay the connectors on top of the relays and tie them together loosely.

Connectors 7 and 8 sit in the base of the arm. For the test below leave the two ends of the ARM cable free, **apart from each other**.

## Test the box, without the arm

Set the laboratory supply to **12.0 V and 0.5 A** with the output off. With this limit a mistake makes no smoke. Connect red to connector 1 and black to connector 5, then switch the output on.

| Do | You should see and hear |
|---|---|
| nothing yet | 0.00 A |
| press START | two clicks, about 0.3 A |
| let go of START | still 0.3 A |
| press STOP | a click, 0.00 A |
| turn STOP so that it comes out again | **still 0.00 A.** The arm must never start by itself |
| hold STOP in and press START | 0.00 A |
| press START, then switch the supply off and on | 0.00 A |

With a multimeter, set to 20 V DC, also measure the two ends of the ARM cable: 12 V after START with red as plus, 0 V after STOP.

**Do not go on until every line is right.** If something is different:

| You see | Look at |
|---|---|
| 0.5 A and the voltage drops at once | a short circuit: a bare end touches something, or a wire is in the wrong connector |
| nothing on START | fuse, STOP still pressed, the wires of connectors 2, 3 and 4 |
| clicks, but goes off when you let go | relay L: 30 to connector 3, 87 to connector 4 |
| about 0.15 A | only one relay pulls: 86 to connector 4, 85 to connector 5 on both |
| STOP does not switch off | a wire of relay L is in connector 2 instead of 3 |

Then close the lid with four M3×10.

## In the base: connectors 7 and 8

You do this in [step 5 of the assembly](05-assembly.md#step-5-electronics). The point: the current of the motors goes straight from connectors 7 and 8 into the leads. The small adapter board only carries the signal.

**The power stays off until number 7.** Lead A already hangs on servo 1, so a mistake here would cost two servos.

1. Plug lead A into one servo socket of the board and lead B into the other. The letters beside the sockets say what each wire is: **V is plus, G is minus, D is the signal.** Mark the V wire with red tape and the G wire with black tape, on both sides of the place where you will cut.
2. Cut **V and G** of each lead about 4 cm from the board. **Leave D whole.**
3. Close the four short ends on the side of the board with heat-shrink or tape, each one by itself.
4. The long ends go into the connectors: both V into **7**, both G into **8**.
5. Two short 0.5 mm² wires supply the board: from 7 to **DC+**, from 8 to **DC−** on its green terminal.
6. Follow each wire once more with your finger, from the letter on the board to the connector: **V to 7, G to 8.** Lead A came with a servo and has colours: red is V, black is G. **A servo that gets plus and minus the wrong way round can be dead at once.**
7. Take the V and G wires of lead A out of the connectors again. Put in the ARM cable from the power box: red into 7, black into 8. Press START and measure with the multimeter: 12 V between 7 and 8, plus on 7. At the free end of lead B: 12 V between the middle contact and the G contact, plus in the middle.
8. Everything right? Power off, lead A back in: V to 7, G to 8.

Without a multimeter, compare every wire with the drawing twice, with a break in between. This is the one place where the 30 PLN for a multimeter protect 1150 PLN of servos.

## Your laboratory supply

A supply with 0 to 30 V and 5 A such as the KD3005P works, with four rules:

1. **12.0 V. Never above 12.6 V.** Set it before you connect the arm, and lock the keys if you can.
2. Current limit: 0.5 A for the box, 1 A for numbering servos and for the checks during assembly, **5 A** for work.
3. For work, **OCP must be off** (hold the OCP key). With OCP on, the supply cuts out at the first short peak, and the arm drops.
4. Tell the arm that the supply is small. In `~/.config/quantarm/config.toml`:

```toml
max_speed = 0.6
```

Simulated current for the same 20 pick-and-place jobs:

<!-- supply -->
| `max_speed` | Average | Peak | One pick and place |
|---:|---:|---:|---:|
| 1.0 | 2.5 A | 5.5 A | 9 s |
| 0.8 | 2.3 A | 4.4 A | 10 s |
| 0.6 | 2.2 A | 3.5 A | 13 s |
| 0.5 | 2.1 A | 3.1 A | 15 s |
| 0.4 | 2.1 A | 2.9 A | 19 s |
| 0.2 | 2.0 A | 2.4 A | 36 s |
<!-- /supply -->

At full speed the peaks are above 5 A. The voltage then sags, and below 10.2 V the arm stops by itself and says "supply voltage dropped". That does no harm, but it is annoying. A 12 V 10 A desktop supply (about 100 PLN) allows full speed. You can buy it later.

Do not leave crocodile clips on for work. They slip off. Clamp the bare wires under the screw posts of the supply, or use banana plugs with a screw.

## Your first solder joint

The two pins of the small START button are ideal: the current is small, you can reach everything, and if a joint breaks, the arm only fails to start.

1. Practise on two scraps of wire first. Air the room, wear glasses, keep the iron in its stand. Wash your hands afterwards.
2. Set 350 °C, use a tip like a small chisel. Clean it on the wet sponge and melt a little solder on it, so that it shines.
3. Take 5 mm of insulation off the wire and twist the strands. **Push a 2 cm piece of heat-shrink over the wire now**, away from the end.
4. Heat the wire with the iron and touch the *wire*, not the iron, with the solder. When it soaks in, stop.
5. Hold the button in a clothes peg. Touch the pin for one second and give it a thin coat of solder. Not longer than three seconds, the plastic around it is soft.
6. Lay the wire on the pin and heat both until the solder flows together. Take the iron away and hold still for three seconds.
7. A good joint shines and hugs the wire. A dull ball is a bad one: heat it again with a little fresh solder. Pull gently.
8. When it is cold, push the heat-shrink over the joint and warm it with a hair dryer or the side of the iron.

Next: [assembly](05-assembly.md).
