# Panel Board (in the works)

A second board for the [Motion Shield](MOTION-SHIELD.md)'s control box. It lies on the box's floor, the panel's
controls wire to it, and it adds **lights, sound and vibration** driven by SimHub: LED strips at each wheel corner and a
shift bar, a small speaker for alerts, and two vibration motors.

**It is a prototype (board v2.4, control box v2.3).** No board has been built yet. The pictures are renders made from
the design files, and the animation below is the board's real firmware engine running a scripted session on a PC,
not a film of hardware.

![The Panel Board v2.4: the ESP32-S3 board plugged in on the right, the LED and vibration ports along the back, the panel's screw terminals along the front](img/panel-board_v2.4.jpg)

## What it does

![What the lights, sound and vibration do: the firmware engine on a PC](img/panel-board-effects_v2.0.gif)

| When | Strips | Sound | Vibration |
|---|---|---|---|
| Rig ready, no game | slow breathing in the ambient colour | | |
| Leaving park / parking | green sweep up / amber sweep down | rising / falling tone | |
| E-STOP pressed | every strip pulses red | alarm | off |
| Wheelspin | that corner: orange to red flames | | seat rumble |
| Wheel locking | that corner: ice-white strobe | | pedal buzz |
| ABS / TC working | front corners amber / rear corners purple pulses | | pedal pulses (ABS) |
| RPM | shift bar fills green, yellow, red; flashes at the limiter | optional shift beep | light seat buzz at the limiter |
| Gear change | | | seat kick |
| Pit limiter | purple blocks march on the shift bar | | |
| Flags | yellow, blue, white, green, orange, chequered on the shift bar | optional chirp | |
| Crash | white flash, then red dying away | optional crash noise | seat hit |

A LIGHTS button on the panel steps through full, calm, dim and off.

## On the board

| | |
|---|---|
| Brain | An ESP32-S3-DevKitC-1 type board that you buy ready-made and slide into two headers. It talks to SimHub over USB as a custom serial device. |
| LED ports | 5 x 12 V addressable strip ports (WS2815 or 12 V WS2811): one per wheel corner and an RPM / shift bar by default. Each has its own resettable fuse and a light on the board in that strip's colour (red if its fuse tripped). |
| Sound | A 2.5 W amplifier for a small speaker behind the box's front grille. |
| Vibration | Two 12 V outputs for vibration motors: brake pedal and seat. |
| Panel | The panel's controls go to screw terminals and pass straight through to the Motion Shield on two network cables. The board only listens to them through 100 kΩ resistors, so it can never press a button, close the E-STOP loop or hold the key on. |
| Power | One 12 V adapter into the board's DC jack powers everything in the box, with reverse-polarity and surge protection. |
| Labels | Every screw terminal has its pins printed beside it: 12V DIN GND on the LED ports, + and - on the speaker and vibration motors, MAX MID MIN on the intensity knob. |
| The board | 2 layers, 164 x 76 mm, black with the gold chequered flag, assembled by JLCPCB (the headers, DC jack and screw terminals too). |

![The labels at the terminals](img/panel-board-top_v2.4.jpg)

![The gold artwork](img/panel-board-gold_v2.4.jpg)

## In the control box

The board sits on the floor of the control box (v2.3). The LED strips and vibration motors plug in through the back
wall, the adapter into the DC jack through a hole in front of it, the ESP32 board's USB-C through the right wall, and
the two network cables to the Motion Shield on the left.

![The Panel Board in the control box](img/panel-board-in-box_v2.4.jpg)
