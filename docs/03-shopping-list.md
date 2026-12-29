# 3. What to buy

The table is also there [as CSV](shopping-list.csv).

Prices were read from botland.com.pl on **26 December 2026**, in PLN with VAT. Stock changes, so check it before you order.
Everything marked *elsewhere* is something Botland does not sell or had out of stock. Those prices are estimates.

**One complete arm: about 2600 PLN.** Botland 2176 PLN, other shops about 428 PLN. The limit was 3000 PLN.

**You do not need to solder anything**, if you take the ready-made servo leads and the START button with screw terminals. More about that in [power box and wiring](12-wiring.md).

## Before you order: servos and cables together

**The servos come with 15 cm cables only. The arm also needs three of about 30 cm and two of 90 cm**, and the first assembly step already uses one. The right pack costs 3 USD, but ordered alone from Waveshare its delivery costs about 40 USD. So put these into **one order**, wherever you buy the servos:

- [ ] 10 × servo ST3215, 12 V
- [ ] 1 × Bus Servo Adapter (A)
- [ ] 1 × servo cable pack **Waveshare 34322** (5264-3PIN, MIX: 3 × 30 cm and 3 × 90 cm)

Botland sells the servos and the adapter, but not the cables. If you buy there, or forgot the cables, get them here (seen on 28 December 2026):

| Shop | With delivery to Poland | Waiting time |
|---|---:|---|
| [Waveshare store on AliExpress](https://pl.aliexpress.com/item/1005012341152910.html), option **MIX-6PCS** | about 65 PLN, check import duty at the checkout | 2 to 3 weeks |
| [Kamami](https://kamami.pl/przewody-do-serw/1205088-5264-3pin-servo-cable-6pcs-options-for-300mm-900mm-lengths-compatible-with-st-sc-cf-series-5902186343504.html) | about 27 PLN | about 6 weeks, not in stock |
| [waveshare.com](https://www.waveshare.com/sr-cable-5264-3pin.htm?sku=34322) | 3 USD **plus about 40 USD** | only together with the servos |

**These look right and do not fit:** extension cables for RC servos (JR, Futaba, Dupont), JST-XH cables, Grove cables. The plug has to be called **5264, 3 pins**, with the same plug on both ends. Allegro and Botland had none.

**When they arrive, check the wire order before you plug one in.** A lead with swapped wires can destroy a servo. How to do it: [assembly, part E](05-assembly.md#e-lay-out-the-servo-leads).

**Look at the delivery price before you pay.** One AliExpress seller asked 36 PLN for ten cables and 516 PLN for delivery.

## Make, reuse or buy?

Before you order a missing part, ask in this order: can I print it, do I already own something that does the job, and only then, where is it cheapest **with delivery**?

| | What | Why |
|---|---|---|
| **Make** | brackets, clamps, boxes, gears, cable clips, tool holders, jigs, spare parts | the printer is good at it. Gears, power box and desk clamps of this arm are printed already |
| **Reuse** | a laboratory supply instead of the 12 V brick, filament, hex keys, wire, the spare short servo cables | saves money and waiting |
| **Buy** | STOP button, fuses, relays, power supply, bearings, electrical contacts | a bad homemade one can cause a fire, an injury or a broken servo |

### Can I make the servo cables myself?

Yes, but the printer does not help much: it can make the plastic plug, not the metal contacts that carry the motor current.

| Way | What you need | Worth it? |
|---|---|---|
| Extend spare cables | the servos should come with 10 short cables, and the arm uses 5. Cut the other 5 and solder in longer wire, same colour to same colour | costs almost nothing, but takes up to 30 small solder joints. Some sit in moving parts, where they can break. Not for a first build |
| Crimp new ones | plugs, contacts, thin flexible wire, a crimping tool | good cables. The tool probably costs more than a ready-made pack, so it pays off with a second arm |
| Print the plugs | the contacts and the tool all the same | no. Real plugs cost about 1 PLN and hold better |

Keep the 5 spare short cables for practice and repairs. **Test every homemade cable like a bought one** ([assembly, part E](05-assembly.md#e-lay-out-the-servo-leads)) before it touches a servo.

## Botland, one arm

| Part | Qty | Each | Sum | Stock on 26 Dec | Link |
|---|---:|---:|---:|---|---|
| Servo Waveshare ST3215, 12 V, 30 kg·cm. **Do not forget the [cable pack](#before-you-order-servos-and-cables-together)** | 10 | 115.00 | 1150.00 | **to order** | [21963](https://botland.com.pl/serwa-praca-ciagla-360/21963-30kg-serial-bus-servo-serwomechanizm-z-enkoderem-magnetycznym-360-stopni-waveshare-22414.html) |
| Bus Servo Adapter (A), USB to servo bus | 1 | 19.90 | 19.90 | **to order** | [24907](https://botland.com.pl/sterowniki-serw/24907-bus-servo-adapter-a-sterownik-do-serwomechanizmow-magistrali-szeregowej-serii-stsc-uart-waveshare-25514-5904422385736.html) |
| USB camera OV5693, autofocus | 1 | 159.00 | 159.00 | in stock | [23401](https://botland.com.pl/kamery-do-raspberry-pi/23401-kamera-usb-ov5693-5mpx-auto-focus-kompatybilna-z-raspberry-pi-i-jetson-nano-waveshare-24710.html) |
| Bambu PETG-CF Malachite Green, 1 kg | 2 | 165.90 | 331.80 | in stock | [24326](https://botland.com.pl/filamenty-petg/24326-filament-bambu-lab-petg-cf-175mm-1kg-w-zestawie-z-wielorazowa-szpula-malachite-green-6975337032519.html) |
| Bambu PAHT-CF black, 0.5 kg (gears) | 1 | 249.00 | 249.00 | in stock | [25564](https://botland.com.pl/filamenty-nylon/25564-filament-bambu-lab-paht-cf-175mm-05kg-w-zestawie-z-wielorazowa-szpula-black-6975337031833.html) |
| Rosa3D Flex 96A, 0.5 kg (finger pads, feet; 15 g is enough) | 1 | 89.90 | 89.90 | in stock | [21376](https://botland.com.pl/filamenty-elastyczne/21376-filament-rosa3d-flex-96a-175mm-05kg-black-5907753131119.html) |
| Bambu PETG Basic refill, 1 kg (power box, trays) | 1 | 73.90 | 73.90 | in stock | [29132](https://botland.com.pl/filamenty-petg/29132-filament-bambu-lab-petg-basic-refill-175mm-1kg-black-6937285509888.html) |
| Brass inserts M2 to M3, 500 pcs (you need 46 × M3×5 and 19 × M3×6) | 1 | 59.00 | 59.00 | in stock | [22040](https://botland.com.pl/postprocessing-i-laczenie-filamentow/22040-mosiezny-gwint-insert-do-druku-3d-rozne-rozmiary-zestaw-500-sztuk-justpi-5904422383558.html) |
| Momentary button PBW-12B, 12 mm thread (START) | 1 | 12.90 | 12.90 | in stock | [9794](https://botland.com.pl/przelaczniki-przyciskowe-i-elektryczne/9794-przelacznik-on-off-monostabilny-pbw-12b-2a-250v-5904422314248.html) |
| Fuse holders 5×20 with wires, 10 pcs | 1 | 10.60 | 10.60 | in stock | [5473](https://botland.com.pl/bezpieczniki/5473-gniazdo-bezpiecznika-5x20mm-z-przewodami-10szt-5903351245982.html) |
| Heat-shrink set | 1 | 9.95 | 9.95 | in stock | [5375](https://botland.com.pl/rurki-termokurczliwe/5375-zestaw-rurek-termokurczliwych-100szt-rozne-kolory-5901969414615.html) |
| DC plug 5.5/2.1 with terminals | 1 | 1.90 | 1.90 | in stock | [1590](https://botland.com.pl/szybkozlacza/1590-wtyk-dc-5521mm-z-szybkozlaczem-5904422308810.html) |
| Hex keys 1.5 to 10 mm | 1 | 8.50 | 8.50 | in stock | [22286](https://botland.com.pl/klucze/22286-zestaw-kluczy-imbusowych-15-10mm-vorel-56393-10szt-5906083563935.html) |
| | | | **2176.35** | | |

If you already own flexible filament, plain PETG or hex keys, the sum drops by up to 170 PLN.

## Other shops, one arm

| Part | Qty | About | Notes |
|---|---:|---:|---|
| Bearing 6806-2RS (30×42×7) | 6 | 26 | seen for 3.50 to 4.32 each at poltech24.pl and zaopatrzenie24.pl |
| Bearing 6810-2RS (50×65×7) | 2 | 40 | |
| Desktop power supply **12 V, 10 A**, enclosed brick, CE marked | 1 | 100 | see "Power" below |
| Emergency stop button 22 mm, latching, **NC** contact, screw terminals | 1 | 20 | Botland's 30 mm one (9800) was sold out |
| Automotive relay 12 V 30 A, 4 or 5 pins, body 28 × 28 mm, **with a wired socket** | 2 | 30 | two are needed, or STOP does not work: see [wiring](12-wiring.md) |
| Hex socket screws, see the table below | | 45 | |
| M4 inserts, 8 mm long, 5.5 mm outside | 6 (+4 for the scale) | 5 | |
| M6×60 screw, threaded to the head, for the desk clamps | 2 | 3 | and 4 nuts M6 |
| Wire 1.5 mm² (3 m) and 0.5 mm² (2 m) | | 12 | |
| **Servo leads** 5264-3PIN, pack with 3 × 30 cm and 3 × 90 cm (Waveshare 34322) | 1 | 27 | **needed, order them with the servos**: see [the box above](#before-you-order-servos-and-cables-together) |
| Push button 22 mm, **NO** contact, screw terminals (START without soldering) | 1 | 15 | instead of PBW-12B |
| Fast fuses 10 A, 5×20 | 5 | 3 | |
| Lever connectors, 5 wires (WAGO 221-415 or similar) | 8 | 24 | six in the power box, two in the base |
| Blue threadlocker, PTFE or silicone grease | | 25 | |
| USB-A to USB-C cable, 2 m, **with data** | 1 | 14 | computer to servo adapter. The adapter comes without one, and charge-only cables do not work |
| Multimeter, the simplest one | 1 | 30 | not strictly needed, but it finds a swapped wire before a servo does |
| CA glue (superglue), flexible if you can get it | 1 | 5 | soft pads into the fingers |
| Zip ties 2.5 × 100 mm | 10 | 4 | sold in hundreds; adapter board, cable strain relief |
| | | **≈ 428** | |

### Screws

Botland's 1000-piece set (49 PLN) has no M3×8 and no M3×12, so buy by the piece:

| Screw | Needed | Buy | Where it goes |
|---|---:|---:|---|
| M2×6 | 44 | 0 | servo cases, adapter board, camera. They come with the servos: **sort the bags first**, then buy what is missing |
| M3×6 | 48 | 60 | servo horns, nose of the forearm |
| M3×8 | 30 | 40 | covers |
| M3×10 | 20 | 30 | hub, shells, power box lid |
| M3×12 | 24 | 30 | gears, axles, fingers |
| M3×20 | 8 | 10 | right-hand axles |
| M4×12 | 6 | 10 | turret |

Take hexagon socket screws with a cylinder head (DIN 912).

For the extras: 6 × M3×10 (pen holder). For two arms: 8 × M3×12 and 4 × M6×20 for the rails. For the bread station: 2 × M4×20 with nuts (jar clamps), 4 × M4×16 (scale stops), 1 × M4×12 (cover knob), 2 × M3×10 (spoon grip), 4 countersunk M6×12 (load cell; check the thread of yours first).

## The servos are the thing to solve first

ST3215 was a "to order" item on the day I looked. Choices, best first:

1. **Order ten ST3215 and wait.** 1150 PLN. Everything here is designed for it.
2. **Start now with the [SO-ARM101 Pro servo kit](https://botland.com.pl/ramiona-robotow/29177-so-arm101-pro-servo-motor-kit-zestaw-serwomechanizmow-do-budowy-ramienia-robota-lerobot-seeedstudio-114993667-5902186322554.html)** (1459 PLN, in stock). Six of its twelve servos are the right 12 V, 1:345 type, and it contains driver boards. Four more ST3215 are still needed: 1919 PLN together, so the arm comes to about 3250 PLN. Over budget, but you can build and test the wrist and gripper while you wait. The other six servos have lower gearing. Do not use them in the arm.
3. ST3235 (249 PLN each, in stock) is much more expensive. Check the case size against the drawing before you buy it.

Do **not** buy the 7.4 V version (ST3215-HS or "C001/C044"): it is weaker, and 12 V destroys it.

## Power

The arm draws 2.5 A on average and up to 6 A for moments (simulated). An enclosed 12 V 10 A desktop brick has room to spare, and you never touch mains voltage.

**Do you own a laboratory supply with 12 V and 5 A?** Then use it and save the brick. It is even better for the first tests, because it limits the current when something is wired wrong. The arm has to move a little slower: one line in the settings, see [your laboratory supply](12-wiring.md#your-laboratory-supply).

Botland only had open or LED supplies: [GPV-100-12, 8.3 A, 69.90 PLN](https://botland.com.pl/zasilacze-montazowe/8685-zasilacz-do-tasm-i-paskow-led-wodoodporny-gpv-100-12-12v-83a-100w-5901885208251.html). It works too, but has bare mains wires. **An electrician should fit the plug.**

## Options

| Option | Parts | PLN |
|---|---|---:|
| **Bread station** | load cell [NA1 8 kg](https://botland.com.pl/czujniki-nacisku/12671-belka-tensometryczna-na1-8kg-80n-5904422319861.html) 57.90, [HX711](https://botland.com.pl/czujniki-nacisku/12479-hx711-wzmacniacz-do-belki-tensometrycznej-5904422319366.html) 7.90, [XIAO ESP32-S3](https://botland.com.pl/xiao/22878-seeed-xiao-esp32-s3-wifibluetooth-seeedstudio-113991114.html) 37.90 | 103.70 |
| | from a kitchen shop: steel bowl Ø 20 cm, light plastic jar Ø about 105 mm, plastic jug Ø about 87 mm, small steel cup, wooden spoon 25 cm | ≈ 80 |
| **Plants** | [peristaltic pump](https://botland.com.pl/gravity-aktuatory/11460-dfrobot-gravity-pompa-przewodowa-perystaltyczna-6959420913251.html) 119, [soil sensor](https://botland.com.pl/czujniki-wilgotnosci/21207-cytron-maker-soil-moisture-pojemnosciowy-czujnik-wilgotnosci-gleby-5904422383442.html) 22.90 per pot, XIAO ESP32-S3 37.90 | 179.80 |
| **Voice** | [ReSpeaker Lite](https://botland.com.pl/raspberry-pi-karty-dzwiekowe-i-hifiberry/25652-respeaker-lite-usb-2-mic-array-modul-z-2-mikrofonami-ai-raspberry-piarduinoesp-seeedstudio-107990273-5904422385903.html), hardware only, the software has no speech input yet | 119.00 |
| **Own computer** | [Raspberry Pi 5, 8 GB](https://botland.com.pl/moduly-i-zestawy-raspberry-pi-5/23905-raspberry-pi-5-8gb-5056561803326.html), see [two arms and computers](09-two-arms-and-computers.md) | 884.90 |
| **Second arm** | everything again, without filament that is left over, tools, inserts and grease | ≈ 1950 |

The NA1 beam I found on Botland replaces the smaller NA27, which they no longer sell. Measure its hole spacing first: the slots in the printed plates fit holes 64 to 84 mm apart.
