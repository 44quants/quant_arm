# 7. Safety

This arm is small, but at 10 Nm it can pinch a finger, knock over a cup of coffee and throw what it holds. It is a hobby machine. It has no safety certificate, and its software is not a substitute for care.

## What the arm does by itself

| Situation | Reaction |
|---|---|
| Touches something unexpected | stops within about 0.03 s of feeling it and holds still |
| A joint is blocked | stops after 0.25 s |
| A servo reaches 68 °C, or the supply drops below 10.2 V | stops and says so |
| Something is too heavy | feels it in the first millimetres of the lift and sets it down again |
| The power comes back after a cut | stays off until someone presses START |
| A keep-out zone | plans around it, and stops if it is pushed into it |
| The model asks for nonsense | skills check reach, collisions, force and object names; the model never controls joints |
| The scale stops answering while pouring | stops pouring |
| A waiting time is over | tells you. **It never starts to move on its own** |

## What it cannot do

- **It does not see you.** The camera looks at the table between movements and does not watch for hands or faces while it moves. Contact is the only thing that stops it.
- **STOP cuts the power, so the arm sinks.** Nothing brakes the joints. Whatever it holds falls or drops with it. If the arm squeezes something or someone, do not count on STOP to open the gripper: hit STOP, then push the arm away by hand. The unpowered gears resist a little, but they turn.
- **If the computer crashes, the servos keep holding the last position.** They do not fall and do not go on moving. Use STOP.
- Two arms carrying something together push on each other, so contact detection is four times less sensitive during that skill.
- Contact detection was tuned in simulation. Test it yourself with a cardboard box at low speed before you trust it.

## Rules

1. STOP is within reach of whoever is near the arm, not behind it.
2. Bolt down the base or use both clamps.
3. Keep your head outside the reach (55 cm). Tie back hair, take off scarves.
4. Children and pets only with the power off.
5. Nothing sharp, hot, burning, or full of boiling water. No knives, no soldering iron in the gripper.
6. **Nothing near a hot oven or stove.** The printed parts soften at about 65 to 70 °C.
7. Use the 20 % speed setting for everything new. Raise it once it has worked three times.
8. Pull the plug before you open the arm.
9. Do not leave it moving unattended. Waiting for dough to rise is fine: nothing moves meanwhile.

## Food

Layer lines in prints hold dough and cannot be cleaned properly. In this design **no printed part touches food**. Bowl, spoon, jars and cup are bought. The printed parts only hold them from the outside. Wash your hands after touching grease or carbon fibre filament.

## Electricity

All wiring in the arm is 12 V and safe to touch, but a short circuit at 10 A melts wires and can start a fire. Therefore: fuse next to the supply, 1.5 mm² wire up to the connectors in the base, no bare ends, power box from fibre-free PETG. Mains voltage stays inside a closed, bought power supply.

**STOP must be tested before the first servo is connected**, with the table in [power box and wiring](12-wiring.md#test-the-box-without-the-arm), and once a month after that. The drawing in older copies of this project had a fault: STOP did not switch off.

## Network and privacy

The server listens on this computer only and needs a token. Whoever has the link can move the arm, so do not share it. Pictures, faces and conversations stay on your computer, and the model runs locally. Teach the arm only faces of people who agreed.
