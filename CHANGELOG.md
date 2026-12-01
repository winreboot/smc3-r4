# Changelog

`smc3_scope` (the page) and `SMC3_R4` (the firmware) are versioned separately. The page works with older
firmware too; the notes say which firmware a feature needs.

## Page 2.9.11

A page release; firmware stays 2.2.2.

- **The header shows what has an update**: a yellow mark on **fw** or **page** (or both), with the version that is
  out when you hover. A click on the firmware mark opens Settings, Updates; a click on the page mark opens the
  Update page question at once.
- **The firmware version is right from the first second**: after connecting, the page shows the exact version the
  board last reported (2.2.2, not 2.2) until this connection's own arrives, judges updates only on an exact version,
  and keeps asking for it on a slow link.

<img src="docs/img/update-marks_v2.9.11.png" width="740" alt="The header: yellow marks on fw and page when GitHub has a newer version">

## Page 2.9.10, firmware 2.2.2

- **Back on WiFi by itself after a reset** (firmware 2.2.2): after the board's RESET button, an upload or the page's
  Restart, the board restarts its WiFi chip before joining (with the USB connector on the main chip), so the chip
  starts clean, as at power-up. The address scrolls 10 to 15 s after the reset and the page reconnects by itself.
  A power-up is as before; with the connector on the WiFi chip nothing changes.
- Page 2.9.10 has firmware 2.2.2 built in (the Electronics wizard, All firmware); the page itself is as 2.9.9.

## Page 2.9.9, firmware 2.2.1

Quiet hold. Page 2.9.9 works with older firmware too; quiet hold needs 2.2.1.

- **Quiet hold** (firmware 2.2.1): DC motors holding a seat that doesn't move - no game running, or a pause - tend to
  ring and scrape, a sound like a spoon over dishes. It is the hold loop: the position reading wobbles by a count,
  the error crosses the edge of the dead zone and 4000 times a second the drive steps between braked and PWMmin (or,
  with dead zone 0, between pushing one way and the other). Once a motor's target has stood still (within 2 counts)
  for 0.2 s, the board now holds it more calmly:
  - a **two-edge dead zone**: braked once within the dead zone (at least 1 count) of the target, and braked until it
    is 1-3 counts further out, judged on the position averaged over 4 ms;
  - **PWMmin fades in** over the first 2-6 counts outside that zone;
  - the **drive is smoothed** (low-pass 640 / 210 / 90 Hz).

  The moment the target moves more than 2 counts (SimHub, the page, Park, soft start) all of it is gone within one
  control tick, so motion is exactly as before. **On by default, Medium.** At rest the seat may sit up to (dead zone
  or 1) + level counts off its target and gives a few counts more to a steady push; Off is the hold of 2.2.0.
- **Settings, Quiet hold** (page 2.9.9): Off / Soft / Medium / Strong, shown as the board has it; a press takes effect
  at once and the board keeps it. Help, Quiet hold, explains it. The servo build has none (the drives hold there).
- On the rig it was made for (wheelchair motors, IBT-2 bridges, Hall sensors), Medium and Strong were all but silent;
  in recordings the loudest tone fell by about 25 dB at Medium.
- `[n on level]`, `[rdn]`, EEPROM 212-214; `GET` / `POST /board/quiet`. The simulator: `--fw221`.
- Firmware 2.2.1 is 2.2.0 plus quiet hold; the Electronics wizard and All firmware make every sketch from it.

## Page 2.9.8, firmware 2.2.0

The release of page betas 2.9.8b1-b3 and firmware betas 2.2.0b1-b4. Page 2.9.8 works with older firmware too: with
2.1.1 the page parks the seat as before; park on the board, the park button and the fan need 2.2.0.

- **Park on the board** (firmware 2.2.0): the board parks the seat itself - the same glide as Park, every motor
  arriving together, then the motors switch off - so it works with the page closed.
  - **Park on its own** (off unless you choose 10 s to 30 min): when SimHub sends no motion for that long (no
    positions, or the same position) the seat parks; as soon as SimHub moves again it rises evenly to SimHub's
    position. With it on, the board also starts parked at power-up and rises when the game moves.
  - **Park button** on D8 (a momentary button to GND): press to park, press again to rise; on the way a press
    switches the motors off where the seat is. A press counts after 0.15 s, and a button held at switch-on only after
    it is let go. **Button light** on D12 (an LED through 470 Ω to GND): on = parked, blinking = on the way.
  - The **Park position** card has an **On the board** section (the settings and what the board is doing), the page
    sends the board its park positions, speed and motors in use, and the events list what the board did. Help has the
    wiring as a drawing and the parts.
  - `[kb n]`, `[kbP]`, `[kbU]`, `[kbS]`, `[rdk]` ("SM3K"), EEPROM 230-243.
- **Enable Motors brings the seat up evenly from its end stops.** Whenever a lift that is off rests at or within 24
  counts of its end stop (or past it), Enable Motors raises the seat evenly with the end stops out of the way (park
  mode) - also when this page didn't park it, or restarted since. The page keeps "parked" in its settings
  (`park_parked`), and right after it starts, Enable Motors waits up to 3 s for the board's version and end stops. The
  events say which lift and why.
- **Level the park position with the bubble** (with the motion sensor and a Seat setup): while you set the park
  position, a bubble in the Park position card (and in Seat now) shows roll and pitch. Click or drag it to where it
  should be, or use the arrow keys (0.2° a press): the lifts move the seat there a step at a time, each step worked
  out from Seat setup's degrees per count and checked with the sensor.
  - **Level side to side** goes on until roll is under 0.1°, one lift up and the other down so the height stays.
  - **Level front to back** says how far it raises the lifts and asks first when that is a lot: with two front lifts
    their height sets the pitch, so a seat parked lower than level tips front to back.
  - A lift already on its bottom stays there (pressed on gently) and the other one does it; the message says which.
    Moving a lift with its arrows, or **Stop**, ends the levelling.
- **Coming back from the end stops** (firmware 2.2.0): a motor switched on less than 24 counts inside an end stop gets
  the creep-back allowance too, and the allowance ends only once the motor has stayed 16 counts inside for 0.25 s (a
  reading within 8 counts of the end stop starts the wait again) - a noisy pot no longer trips the end stop on the
  way back. The other rules stay: never more than 24 counts further out than where it started, inside the SMC3
  cutoff, each judged when it lasts 25 ms, and gone after 40 s.
- **The motor driver type is a setting** (firmware 2.2.0, `[kD n]`, EEPROM 110-111): Settings, Motor drivers - IBT-2 /
  BTS7960 or PWM + direction, with the motors off, no recompiling.
- **The servo build** `SMC3_R4_Servo` 2.2.0 (`SERVO_STEPDIR 1`): ball-screw actuators with AC servo drives by pulse +
  direction, set up in Settings, Servo actuators. It hasn't run on servo actuators yet.
- **Fan control for the Motion Shield** (firmware 2.2.0, `[kv n]`, `[rdv]` "SM3V", EEPROM 250-265), a controller
  board in the works: Settings, Fan - Quiet, Smart (your curve, and faster early while the motors work hard), My
  curve, Fixed, Full; full speed at the hot limit and without a temperature in every mode; the live temperature, rpm
  and the last 30 minutes. The board runs the fan itself. Without the shield the card says so, and the board leaves
  A4 / A5 alone.
- **Firmware 2.2.0 is built in**: the Electronics wizard and All firmware make every build from it (2.1.1 is still
  listed), and Settings, Updates offers the servo build's file to a board that runs the servo build.

## Page 2.9.7 (firmware 2.1.1 unchanged)

- **New pictures throughout the page**, all renders made for it in one style - a dark studio backdrop with a blue rim
  light, the same in Dark and Day: the seat emblem in the header, a full cockpit on four ball-screw actuators in the
  menu, and a gear motor (or a ball-screw actuator) on each motor card.
- **Electronics Design**: a picture on every card - the two drive choices, the motor presets (wheelchair, scooter-type,
  worm and wiper motors), the drivers (the IBT-2 on its heat sink, single- and two-channel boards, 100 A bridges, the
  shield, the boxed controllers), the power supplies (LED, adjustable, industrial, server, PC, batteries in series)
  and the servo kits. Cards for your own motor or driver keep their icon. Settings, Motor drivers: the two driver kinds
  pictured.
- **Frame Design**: *What drives it?* (gear motor with a lever, or linear actuator) and, on a seat mover, *What moves?*
  (the seat only, or seat, wheel and pedals together) are picked from picture tiles.
- **Settings, What moves the seat**: gear motors turning a lever, or ball-screw linear actuators - two picture tiles set
  every motor, and a menu beside each motor's name sets that one, for a rig that has both. The Dashboard's motor cards
  show the matching picture. Saved with the page's settings (`motor_kind` in `config.json`); until it is set, the cards
  show the actuator with the servo firmware and the gear motor otherwise. It changes only the pictures.
- The pictures (WebP, about 140 KB in all) are served by the page itself, so it still works without internet access.
  The page asks for them by its version and they carry an ETag, so a picture changed in an update shows at once.

## Page 2.9.6 (firmware 2.1.1 unchanged)

- **Frame Design, ball-screw actuators**: the Drive step asks for the **ball screw's length** and shows **turns per
  inch** beside the lead (type either; 2.54 turns per inch = a 10 mm lead). The presets fill the length in (SFX-100:
  250 mm). A check says how much travel the screw gives (the nut, the bearings and the machined ends take about
  150 mm), how long the actuator is with its servo on top and how high it holds the frame; with more travel than the
  screw gives, **Use a 350 mm ball screw** (or whatever fits) under What would make it better. The parts list and the
  PDF name the screw's length, lead and turns per inch.
- **3D test, the actuators**: a screw actuator is as long as its screw with the servo on top, its bracket low on its
  body - a rig on SFX-100s sits about 170 mm (6.7 in) off the ground at mid travel. Each one stands on a **rubber
  foot** (a pad, a steel cup and the ball stud under the rod): on the floor, on the traction-loss sub-frame (its rails
  now run right under the actuators) or on a foot plate on the cross-member under it. Lever motors: the gearbox sits
  beside the lever on a mounting block, the shaft showing.
- **3D test, the heat map**: each part is held where something is bolted to it - joints, brackets, the seat's slider,
  the yaw pivot bolt - and where it stands: levelling feet, rollers, the actuators' feet. It bends only between those,
  straight under every plate and past its last bracket; a short span bends less than a long one, and never much more
  than a 50th of its length.
- **3D test, the notes**: what runs out of travel or is close to its limit sits behind a **Notes** button at the top
  left of the view, its dot red, amber or green; closed unless you open it, and remembered.

## Page 2.9.5 (firmware 2.1.1 unchanged; beta firmware 2.2.0b1 built in)

- **Electronics Design**, a second wizard in the menu: everything between the wall socket and the motors. It keeps
  the design in `electronics.json` in the data folder and never talks to the board. `GET /elec/load`,
  `POST /elec/calc`, `POST /elec/pdf`, `POST /elec/lever`, `POST /elec/fwcat`, `POST /elec/firmware`.
- **What moves the seat**: a gear motor with a lever (wheelchair, worm and wiper motor presets, your own label's
  values, or the motor from the Frame Design), or a ball-screw actuator with an AC servo (SFX-100 style: AASD-15A with
  a 750 W or 400 W motor, or your own pulse + direction drive). One to six motors - three per board.
- **Drivers**: IBT-2 (BTS7960), Cytron MD30C, SmartDriveDuo-30 (MDDS30), MDD10A, SmartDriveDuo-60, MD13S, 100 A class
  bridges, the Monster Moto shield, or your own; Sabertooth listed with why no SMC3 firmware drives it. Two-channel
  boards are drawn and counted as boards, with one fuse each for both motors.
- **Power**: the supply sized for what the motors draw on average while driving, with a quarter to spare - pick how
  hard the motors work (35 / 50 / 75 / 100%) or take the Frame Design's figure. Industrial, LED, adjustable, 12 V
  server and PC supplies (two in series for 24 V, the upper one's ground separated from its case), batteries; one for
  all motors or one per driver board; the braking energy into a diode and capacitors or a buffer battery.
- **Protection**: a fuse and the wire for each driver board, the emergency stop with a relay, pots or Hall sensors,
  the WT901C motion sensor.
- **Build**: the wiring list pin by pin, the parts with eBay and Amazon searches and a ball-park cost, the first
  power-up step by step.
- **Pictures** of the wiring, every pin and terminal named: Whole rig, Power wiring, Signal wiring (all boards and
  each board), Braking energy, Emergency stop, Lever template, Push rod, Sensor mount, Sensor bracket, the supplies,
  and for servo actuators the actuator cut open. Each board is drawn with its own 12 V adapter in the barrel jack,
  and the parts list buys one.
- **Lever and sensor bracket templates**, 1:1 in one PDF: the lever with its sensor cap, and the C bracket that holds
  the position sensor - bent from 3 x 25 mm aluminium strip, the arms placed where the lever and the push rod never
  come, with its hole, slots and bend lines.
- **Firmware for the design**: a sketch folder in a .zip, named after the build, with its starting values set -
  driver type, PWM frequency, the motion sensor switched on when the design has one, or for servos the stroke,
  acceleration, homing and e-stop contact - and a header saying what was changed.
- **All firmware**: a table of every sketch the page can make - the published sketches, a ready-made set-up for each
  driver and servo drive - with what each runs, the driver inputs, the PWM, the motion sensor and what is different;
  the wizard's pick on top, every row downloadable. Also in Settings, Firmware update.
- **Export PDF** of the whole design, the pictures on landscape pages; examples are in docs/examples.
- **Settings, Motor drivers** (beta firmware 2.2.0b1, `[kD n]`): IBT-2 / BTS7960 or PWM + direction, chosen on the
  page and saved on the board - no recompiling; Set PWM to 20 kHz for the Cytron MD30C and MD13S.
- **Settings, Servo actuators** (beta firmware `SMC3_R4_Servo` 2.2.0b1): stroke, lead, pulses per turn, acceleration,
  homing, servo-on level, emergency-stop contact, reverse per actuator, Home again.
- The simulator (`tools/simboard.py`) runs the beta firmware too: `--fw220`, `--servo`.

## Page 2.9.4 (firmware 2.1.1 unchanged)

Tested as eight page betas; all of them are in this release. Nothing in it changes how the page talks to the board.

- **Frame Design**, a new page in the menu: a wizard that plans a motion rig before any metal is cut. It keeps the
  design in `frame.json` in the data folder. `GET /frame/load`, `POST /frame/calc`, `POST /frame/pdf`.
- **Motors**: 2 (seat mover), 3 (2 lifts + traction loss, or 3 vertical actuators), 4 (one under each corner), 5 (4
  corners + traction loss), 6 (+ surge, or a Stewart platform).
- **Drive**: a gear motor with a lever and push rod - presets for wheelchair, worm-gear and wiper motors - or a
  ball-screw actuator - SFX-100 style presets; or your own rpm, torque, gearing, lever length and swing, travel, screw
  lead and servo.
- **Size**: driver, seat and slider, wheel and wheelbase, pedals and the rest of the moving weight, each at its own
  place; the distances; metric or inches and pounds. The page works out travel, range and speed of every movement, the
  force a quick move asks for against what the actuators can make, all day and at most, and says where the seat goes
  so the rig balances.
- **Frame**: square, rectangular and round tube, C channel, T-slot; aluminium 6061 and 6063, steel; bolted or welded.
  Each member gets the lightest section that is strong and stiff enough (stress, bending, use of its allowance), or
  one size for all, or its own section and material. Channels are mirrored left and right, inwards or outwards.
- **Joints**: every place two members meet is sized for the largest force an actuator can make - L and T plates with
  through-bolts and spacer sleeves on tube, angle cleats on channel, corner brackets or joining plates with T-nuts on
  T-slot, set-screw fittings on round tube, welds - with a picture of the joint, the sizes to cut and drill, and a
  close-up of the fastener. Mounting plates for motors, actuators, the pivot, the seat slider, the wheel deck and the
  pedal plate are counted too.
- **What would make it better**: a stronger section, a brace (at the foot of a post or of a wheel upright, at the yaw
  pivot's corners, a foot under a base rail), a shorter lever, a torque limit in the drive, a better seat position -
  each with Apply, and **Fix it for me**.
- **Build**: the cut list, drawn to scale; the mounting hardware with sizes, counts and tightening torques; the parts;
  a ball-park cost; what to assemble first, as pictures; the steps.
- **3D test**: the rig with its real sections, plates and bolts, lever motors or actuators with their brackets, the
  seat on its slider, the wheelbase on a deck frame, the pedals. Orbit and zoom; a weight on the seat with its amount;
  slide the seat; move each axis or all of them, up to 150% of its range; adjust the design with sliders. **Rig**
  and **Heat map** views - the heat map shows the joints first and lets the parts bend.
- **Export PDF**: the whole design as a document - standard library only, like the rest of the page.

## Page 2.9.3, firmware 2.1.1

Tested on a rig as six page betas and five firmware betas; all of them are in this release. Page 2.9.3 works with
older firmware too - park then stays inside the travel window, and the Motion sensor check has fewer details.

- **Park.** A small **(P)** at the top right of Quick Controls lowers the seat evenly to its park position - every
  motor arriving at the same time, 60 counts/s for the one with the furthest to go - and switches the motors off there,
  so no corner sinks on its own while friction holds the other. Lit when parked; pressed again (or Enable Motors), the
  seat rises evenly back to level and SimHub has it; while it pulses, pressing it stops. After each park the page
  checks that every motor got there, that nothing moved once the motors were off and, with the motion sensor, that the
  seat sits at the angles saved with the park position. Needs firmware 1.9 or newer.
- **Park position** card in Seat Setup and in Settings: **Set the park position** (the page takes the seat; **Lower
  the lifts 10 / 2**, **Raise 10**, ▼ ▲ per motor, **Level side to side** with the sensor), **Save this as the park
  position** (the positions and the seat's angles), **Park here now** or **Back up (cancel)**; or type the positions,
  set the speed, or go back to the default (the low end of each lift's travel window, the rear centred). "Down" is the
  way each corner sinks.
- **Park mode** (firmware 2.1.1, `[kP mask]`): while the page parks the seat or sets the park position, those motors
  may go past their travel limits, Clip window and end stops - anywhere inside the SMC3 cutoff, 8 counts in from it.
  SMC3's PWMrev push is left out and the tilt limits wait. It lapses 3 s after the page's last refresh; the
  diagnostics frame's seat flags say when it is on (bit 5).
- **Motion presets in the 3D view.** A panel at the top of the 3D view moves the real seat while you watch it:
  **Wave**, **Twist**, **Heave**, **Corner** (until Stop), **Landing** (an airliner's approach, crosswind, flare,
  touchdown, rollout and braking, 30 s) and **Driving** (a lap with a launch, a hairpin over a kerb, esses, a bumpy
  straight and a sweeper where the rear steps out, 36 s). **Intensity** 10-100% of each motor's room around level,
  **Speed** 0.5-2×, **Stop** (holds), **Return to level**, **Resume SimHub**. Each starts from where the seat is,
  eases in, and no motor moves faster than 1500 counts/s.
- **Centre the pots** (Seat Setup, with the motion sensor): click the bubble in *Seat now*, or the button. The page
  levels the seat and shows each motor's level reading on a dial against 512, with its travel each way. Switch a
  motor off, move its pot's belt one tooth, switch it on: the page works out the new level reading from the sensor
  and says right way or wrong way, and how many teeth are left - it learns the counts per tooth from the first move.
  The rear slide gets **Centre is here** and its centre from the sensor's yaw. **Finish** carries on with Seat setup
  from levelling if a belt moved.
- **Start over** at the top right of Seat setup: takes the set-up off the board (the tilt limits stay), switches every
  motor on, waits until each is back, and opens Seat setup at its first step.
- **End stops past where the seat rests.** The page notes where each motor rests with the motors off; the limits step
  puts the end stop on that side 25 counts past it (or at the SMC3 cutoff) and says so.
- **Quick Controls says when Seat setup is open**, with Open Seat setup and Cancel Seat setup. Seat setup left open
  15 minutes with nothing done gives the seat back to SimHub.
- **A motor that rests past its end stop comes back** (firmware 2.1.1). At power-up and Enable Motors it creeps back,
  also with the soft start off (at 60 counts/s); its end stop counts again once it is 16 counts back inside (or after
  40 s), and until then only a move 24 counts further out than where it started, lasting 25 ms, switches it off - a
  pot glitch doesn't. While a motor comes back (creeping, from past an end stop, or parked and unparked by the page)
  and lags its goal by more than 16 counts, its drive may go up to PWMrev, at full power: a heavy corner gets back up
  from where it sank. A motor that keeps up never gets more than before.
- **Motion sensor check** (Diagnostics, and **Check (20 s)** in the Motion sensor card): 20 s of the link, nothing
  moves - a strip (green: angles, amber: looking, labelled with the baud rate tried), every gap and where the sensor
  was found again, packets and bad checksums per second, angles only or with gyro and acceleration, noise and drift at
  rest, a report and a CSV. Firmware 2.1.1 adds the board's own view (`[rdj]` → "SM3I"): bytes at any rate, times
  lost, baud changes, packet types and the set-up's result.
- **The Motion sensor card's status is one steady line** (Receiving / Looking for the sensor: trying 57600 baud…),
  red only after 25 s with nothing. **Set up the sensor** goes out only while the board receives the sensor and then
  says what took. Firmware 2.1.1 keeps the sensor all the time while Use the sensor is ticked, and sends the set-up
  only to a sensor it receives.
- **Diagnostics** name a motor that rests past its end stop or past its safety cutoff with the motors off, and a
  contactless sensor that reaches the end of its output (a TT 6127 puts out about 41-982 counts). The file's `rig`
  has `rest_with_motors_off`; a Motion sensor check's file has `imu_check`.
- Firmware 2.1.1's `FW_CAPS` adds `imuinfo1`, `park1` and `recover1`; `[rd!]` still answers 21.

## Page 2.9.2

Page only; firmware 2.1 stays. From a technical review of 2.9.1 (its four smallest, surest points - the rest is
noted under [docs/LESSONS-LEARNED.md](docs/LESSONS-LEARNED.md) for later).

- **Honest labels.** The graphs' Drive line is now **Drive (calc.)**: the PWM the board's output stage should send
  by its own rule, calculated from the telemetry and the settings the page last read or sent - not read back from
  the board and not measured on the bridge (the page can't tell whether the motor supply is on, and doesn't see
  soft start). The Sensor check calls its P / D split an **estimate**: P from Kp × error, the rest D and I together
  with the board's integer rounding and clipping, which the board doesn't report apart. The board's raw readings are
  described as what they are - a **summary** (lowest, highest, biggest step, jumps over 16 counts) of every reading
  at 4 kHz ÷ Fpid divider, not a recording - and the report says the rate the board really used.
- **Sensor checks side by side report all three parts.** 2.9.1 named the first cause only (noisy in A → the sensor
  side, else worse in B → the supply, else worse in C → the drive), so a rig with a bit of each heard about one. Now
  each motor gets the sensor side on its own (A), **what the motor power adds** (B over A) and **what holding adds**
  (C over B), each as √(new² − previous²) with the plain ratio, a new table row *Added over the one before*, and the
  advice names every source that matters, biggest first. The comparison says when the checks were taken at different
  positions or days apart.
- **Event lengths from the samples' timestamps.** An impulse or burst was n samples × 10 ms; late or missing
  telemetry frames stretched it. It is now measured from the samples' own times (plus one sample period), and the
  report carries the sample period it saw.
- **Auto-tune says when it caps the dead zone.** The dead zone is 3 × the noise + 1, capped at 4 (a bigger one
  costs accuracy on every move). Over the cap the tune used to carry on quietly; now its log says **NOISY INPUT**
  with the dead zone the noise would need, the gauge shows *capped*, the result notes it, and a new **Stop if too
  noisy** tick box (off by default) stops the tune there instead, so the signal gets fixed first (the Sensor check
  tells where the noise comes from).

## Page 2.9.1, firmware 2.1

Tested on a rig as four page betas (2.9.1b1-2.9.1b4) and one firmware beta (2.1b1); all of them are in this release.
Firmware 2.1 is 2.0 plus the games on the LED matrix - nothing else in it changed, and page 2.9.1 works with 2.0 too.
What went wrong on the way, and what was learnt from it: [docs/LESSONS-LEARNED.md](docs/LESSONS-LEARNED.md).

- **Games on the LED matrix while idle** (firmware 2.1). After 20 s without positions the matrix can play one of five
  little games that play themselves - **ping pong**, **brick breaker**, **missile defense**, **snake**, **meteor
  dodge** - or **a different one each time** (each for 45 s), instead of the oscilloscope trace. The motor bars are
  back the moment a position arrives; problems and the address still scroll over everything. Settings, LED matrix,
  **While idle** chooses it, with a live preview that runs the firmware's own game code in the browser; **Apply**
  has the board play it for 15 s at once. Saved on the board (LedFlags bits 2-4); older firmware keeps the choice and
  shows the trace.
- **Test signals start and stop gently.** A wave started wherever its cycle happened to be, so its first command
  could be up to the full amplitude away from the motor (154 counts in a test) - a hard kick that made the seat
  jiggle. Now each motor fades in from where it is over half a period (0.8-2 s), every motor of a Together signal
  (Twist, Heave, Corner, Wave) too; **Stop** eases each one back to its centre; a new amplitude or offset slides in
  and a new period continues the cycle. The Step preset still steps.
- **The Drive line.** The graphs show, next to the orange PID output, a thin dotted line for what the motor really
  gets: PWMmin added, PWMmax as the limit, and **0 while it is braked** inside the dead zone (the bridge shorts the
  motor whatever the PID says). The orange line can jitter with sensor noise while the motor gets nothing. The motor
  cards and the readouts by the graphs show it too (*braked*, *+45*, *off*), and a click on a legend entry hides or
  shows its line. Worked out by the page from what the telemetry already carries, with the firmware's own arithmetic.
- **Diagnostics, Sensor check.** Nothing moves: 10 s of every motor under one condition you set up - **A** motor
  power off, **B** motor power on but the motors switched off, **C** holding. For each motor:
  - the feedback's noise in 1 s windows (quietest, worst, and the worst 250 ms), drift, steps between readings over
    2 / 4 / 8 / 16 counts, and impulses, bursts and shifts;
  - the board's own raw readings at 4 kHz over the same 10 s, before the glitch filter: lowest, highest and the
    biggest change between two readings;
  - the PID output's jitter split into the P term (Kp × error) and the rest (D, and I);
  - how much of the time the motor was braked or driven.

  Each check is saved (the recording also as CSV). With two or three of them, the result puts the newest A, B and C
  side by side and says where the noise comes from: the sensor side (noisy already in A), the motor supply or its
  ground (quiet in A, not in B), or the drive and the control loop (only in C). The quick check adds the same
  numbers for its 3 s.
- **Contactless sensors.** Settings, Motor names, **Position sensors**: potentiometers or contactless Hall-effect
  sensors (for example TT Electronics 6127). With Hall sensors, Diagnostics and auto-tune don't talk about wipers and
  worn pots: when one jumps, the advice is its 5 V and GND, the joints, the signal wire and the motor supply, and a
  reading outside what a 6127 with output code V1 can put out (0.2-4.8 V, about 41-983 counts) is a wiring or sensor
  fault.
- **Auto-tune on a lift that sinks under its own weight** (a gearbox that can be driven backwards; on the rig the
  left corner sank with no drive and took PWM 68 to lift):
  - it stopped right after the minimum-drive step with "moves AWAY from where it is driven ... wired backwards": the
    step left Kp 20, which couldn't hold the seat, so it sank while the PID pushed. The step now remembers which way
    the load pulls and how much lifting takes; the wrong-direction watch doesn't call the seat sinking a wiring fault
    while the drive against it is below that (above it, as before);
  - PWMmin is 80% of what lifting took, not the "easier way's" 0 - going down needs no drive because of the seat's
    weight, not the motor's friction. With 0 the corner hung 42-55 counts below where it was sent and the sweep
    stopped "too lively";
  - when the seat sinks towards what the full check's answer calls "up", the run says the answer looks the wrong way
    round and uses the other way for the rest of the run (the saved answer is left alone).
- **Auto-tune's quick move** for the top speed no longer jumps the target: it sets off over 0.2 s at 1800
  counts/s, faster than the motors can go, so the top speed comes out the same without full power slamming on.
- **Auto-tune's noise at rest** is measured three times for 1 s and the middle one used (one 1.5 s reading before);
  the log says when they differ more than twice over.
- The board's count of raw jumps over 16 counts stops at 65,535 (all three motors on the rig got there in 13 h):
  reports say so instead of counting 0 more.
- The Restart dialog no longer shows an empty bullet. Texts recommend `SMC3_R4_v2.1.ino`.
- Simulator: `--fw21` (2.1); the drive and the sensor check work against every simulated firmware.

Update in this order:
1. **Firmware** (for the games): upload `SMC3_R4_v2.1.ino` with the Arduino IDE (Settings, USB cable, **WiFi chip
   until the next reset** first), or use **Sketch, Export Compiled Binary** and install the `.bin` in Settings,
   Firmware update. Same COM port as 2.0.
2. **Page:** Settings, Updates, **Update page**.

## Page 2.9, firmware 2.0

Tested on a rig as seven page betas (2.9b1-2.9b7) and four firmware test builds (1.9.7, 1.9.8, 2.0b1, 2.0b2); all of
them are in this release. **Nothing restarts the board, or either of its chips, while SimHub sends positions.** What
went wrong on the way, and what was learnt from it: [docs/LESSONS-LEARNED.md](docs/LESSONS-LEARNED.md).

- **Firmware 2.0: the board's USB port is the main chip's own.** The UNO R4 WiFi's USB connector normally belongs to
  its WiFi chip (an ESP32-S3), which relays the bytes to the main chip over a serial link. Everything that went wrong
  on the cable lived in that relay:
  - its USB output dies after some minutes of streaming, while the PC's commands still arrive (a known problem of the
    board; only a replug cleared it);
  - bytes got lost (1.9.6 fixed the main chip's side of that);
  - restarting the chip to clear the stall left the board off WiFi and silent until its RESET button was pressed
    (1.9.7), and even after that was fixed (1.9.8) the chip sometimes didn't talk to the main chip again.

  The board has a USB switch that the main chip controls. 2.0 flips it at boot: SimHub and the page talk to the main
  chip directly, at full USB speed, with nothing in between. WiFi is unchanged.
  - **A new COM port, once.** It has a new number (the browser's port list calls it UNO R4 WiFi). Point SimHub's SMC3 output at it (the
    baud rate doesn't matter on this port).
  - **Arduino IDE uploads** go through the WiFi chip: press **WiFi chip until the next reset** in Settings, USB cable
    first, or press the board's RESET twice, about a second apart. After the upload the board is back on its own
    port. Firmware updates from the page over WiFi need nothing.
  - **WiFi chip (classic)** on the same card puts the connector back where it was, saved on the board. On that
    setting the page clears the stall by having the board restart the WiFi chip (`[kE1]`); the board then re-opens
    its link to the chip, redoes the start-up handshake and lets the cable come back before WiFi.
  - Writes to the USB port never block when nothing reads it (the core's write waits for ever on a full buffer).
  - Saved settings are kept; the connector's owner is new in EEPROM 108-109.
- **The page opens the USB port itself** (Web Serial) in Chrome, Edge, Brave and Firefox 151+ on a desktop: flip the
  switch at the top to **USB** and pick the Arduino once. No PowerShell window. Browsers allow it only on a secure
  page - https, or localhost; Settings, USB cable shows the one-time step (a browser flag, or a port proxy to
  localhost). The page remembers the port, links again by itself when the cable comes back, and reopens the port
  after a silent drop. The bridges are still there for other browsers and other PCs.
- **A Restart button** next to Settings: the motors switch off, the board restarts as with its RESET button, and the
  page reconnects. Refused while SimHub sends positions, and while auto-tune, Seat setup or the full check runs.
  Needs firmware 2.0.
- **Test signals on several motors at once:** the Test Signal card's **Together** list, and the Presets **Twist** (the
  front lifts opposite each other - one goes down while the other goes up), **Heave** (the lifts together),
  **Corner** (twist plus the rear slide) and **Wave** (every motor a third of a cycle apart). Each motor moves around
  its own centre. Only what the rig has the motors for is offered.
- **Auto-tune, Test together:** every motor in use with the values it has now - each alone, then all together, then
  twisted. It shows what moving together costs each motor: more lag or running out of drive points to a shared
  supply that sags, more overshoot or ringing to a frame that flexes. It changes nothing.
- **Auto-tune on a crackling pot.** On the rig the Kps came out far too low (the right motor 52 where it had been
  252), with clean moves: the pot crackled - bursts of readings a few counts off, too small for the glitch filter -
  and that read as a restless hold. Now:
  - the hold noise is taken over the last 0.9 s (was 0.3 s), slow creep taken out, as a median spread: a burst
    counts little, a motor that really hunts counts in full;
  - the hold limits follow what the pot does at the sweep's first three, gentlest Kps (a single 3 s reading at rest
    was 1.3 on one run and 2.7 an hour before);
  - a restless hold with clean moves is checked against the last calm Kp before the sweep stops, and the stop says
    "holding gets restless", not "too lively";
  - the small-step check says why it cuts Kp, and stops cutting when a cut doesn't calm the hold;
  - the buzz limit (PID output noise) is never raised; Ki 2 is tried when Ki 5 already overshoots.
- **Version numbers.** A beta sorts before its release (2.9b1 < 2.9) and 2.0 before 2.0.1, in the page and in its
  update check; the firmware check before an update reads a beta's version too. (The betas sorted 2.0 above 2.0.1,
  so a 2.0 board would never have been offered 2.0.1.)
- **Diagnostics:** who has the board's USB port; the board's own report on its last WiFi chip restart (classic
  setting); a 1.9.7 board is told to update (that finding never showed in the betas).
- The Python bridge says which firmware it found (it always said 1.9.x).
- Simulator: `--fw20` (2.0), `--fw20-esp` (2.0, classic setting), `--fw20b1`, `--fw197`, `--fw197-stuck`,
  `--usb-stall SEC`, `--usb-stall-now`, `--fric`, `--stick`, `--pot-crackle`, `--supply-sag`; `[kO n]`, `[kZ R]`.

Update in this order:
1. **Firmware:** with SimHub closed, upload `SMC3_R4_v2.0.ino` with the Arduino IDE on the port you use today, or
   use **Sketch, Export Compiled Binary** and install the `.bin` in Settings, Firmware update. When 2.0 starts,
   Windows plays its unplug and plug sounds and a new COM port appears.
2. **SimHub:** choose the new COM port in its SMC3 output, once.
3. **Page:** Settings, Updates, **Update page**.
4. **Cable:** flip the switch at the top of the page to **USB** and pick the new port (or start the bridge once
   more).

## Page 2.8.3, firmware 1.9.6

- **Firmware 1.9.6: no more lost bytes on the USB port.**
  - The RA4M1's USB serial port has no receive FIFO: one byte waits while the next comes in, 20 µs at 500000 baud.
  - The 4 kHz motor (PID) interrupt kept the receive interrupt waiting longer than that, so bytes arriving in a burst
    were lost. Now and then that hit one of SimHub's position commands.
  - It hit the page's commands over the USB cable often enough that the board dropped out of page mode. The page's
    events said "... bytes of unreadable data arrived on the USB port"; auto-tune couldn't read the motor settings.
  - The receive interrupts of the USB port and of the motion sensor's port now come before the PID interrupt. Nothing
    else changed.
- **The page no longer calls a 1.9.5 board "1.9.4 or older".** When the board answers over the cable but doesn't switch
  over to it, the page waits longer, then says the commands arrive damaged and that 1.9.6 fixes it.
- The page repeats "stay on the cable" (`[kU1]`) twice a second, so one damaged copy doesn't end the link.
- When the bridge opens the port it now asks for the firmware number up to 6 times. The first answer could get lost
  while Windows sets the port up.
- **"No answer from the board" and a USB chip older than 0.6.0:** the page now says to update the board's USB chip
  with Arduino's standalone updater. The IDE's Firmware Updater can't do it in that state, because it needs those
  answers itself. That update fixed a board that sent nothing back over USB. Steps:
  [INSTALL, USB cable](docs/INSTALL.md#usb-cable-for-calibration).
- Diagnostics: a finding recommends 1.9.6 for boards on 1.9.2-1.9.5.
- Simulator: `--fw195`, and `--usb-lose-ku` (every `[kU1]` arrives damaged).

Update the firmware first. Either upload `SMC3_R4_v1.9.6.ino` with the Arduino IDE, or use **Sketch, Export Compiled
Binary** and install the `.bin` in Settings, Firmware update. A build with the placeholder WiFi details uses the ones
the board remembers. Then update the page (Settings, Updates, **Update page**) and start the bridge once more.

## Page 2.8.2 (firmware 1.9.5, unchanged)

- **The Windows USB bridge gets the board's data.** On a real PC nothing came back from the board (the bridge showed
  "board -> page 0 kB" and the page gave up with "The board didn't answer on COM4 in 45 s"): the bridge waited on an
  asynchronous read of the COM port that never completed there. It now reads whatever bytes are waiting, about every
  10 ms.
- When the bridge opens the port it asks the board for its firmware number and says what it found: "The board answers
  on COM4 (firmware 1.9.x)" or "No answer from the board on COM4". The page's message says so too.
- 2.8.1's bridge re-sent the page's first bytes over and over (one line lost in a rewrite), so it never noticed the page
  going back to WiFi. Fixed.
- The bridge holds up better:
  - Pulling the USB cable no longer stops it: it waits and links again when the cable is back.
  - A click in its window no longer freezes the link (the old console's QuickEdit "Select" is off while it runs).
  - A board that stops taking bytes can't hang it any more.
  - "COM4 is in use" now shows only when the port really is in use. Otherwise it says what Windows says, e.g. that the
    port doesn't exist.
  - It lets go of the port when the switch goes back to WiFi while it is still trying to reach the page, and after a
    minute without any word from the page.
  - The page may now be quiet for 10 s (was 6 s) before the bridge drops the link.
- After a network outage during a USB link, the switch stays on USB for a minute (it went back to WiFi after 6 s), so
  the bridge links again by itself once the network is back.

Update: Settings, Updates, **Update page**, then start the bridge once more (the same Win+R line).

## Page 2.8.1 (firmware 1.9.5, unchanged)

- **A WiFi / USB switch at the top of the page.** The bridge now keeps running when you go back to WiFi: it lets go of
  the COM port, so SimHub can have it, and waits. Flip the switch to USB (SimHub closed) and it opens the port and links
  again; if the port is still in use the switch says so. With no bridge running, flipping it shows the line to start
  one. `standby` (or `SMC3_STANDBY=1`, `--standby` for the Python bridge) starts the bridge waiting, e.g. with Windows.
- **The firmware version stays right** when you switch between WiFi and the cable: it showed "1.9.2" (a guess from the
  diagnostics frame) until the new connection's own version text arrived, or for good when that answer got lost. Now it
  shows the version the board last reported meanwhile, and the page asks again if the answer doesn't come.

Update: Settings, Updates, **Update page**. Then start the bridge once more (Win+R, the same line): that loads the new
bridge.

## Page 2.8 (firmware 1.9.5)

**The USB cable for calibration.** The UNO R4 WiFi's WiFi module now and then holds the board's loop up for a second
or more, so the page's moves lag and auto-tune has to redo test moves (2.7.2). With SimHub closed, the page can now
talk to the board over its USB cable instead, and the board then makes no WiFi call at all.

- **Settings, USB cable** has one line to paste into **Win+R** on the PC the board is plugged into. It starts a small
  bridge (Windows PowerShell, nothing to install) that finds the board's COM port and links it to the page. The page
  takes over from WiFi by itself - the header says **USB cable** - and goes back to WiFi when you close the bridge
  window or press **Back to WiFi**. Then start SimHub again.
- The bridge connects out to the page's web port, so the page can stay on the NAS and the PC's firewall doesn't ask.
  It waits while auto-tune, the full check, Seat setup or a firmware update runs, links again by itself after a page
  restart, and says why if the page won't take it (WiFi only, Back to WiFi, a board without 1.9.5).
- macOS, Linux (or Windows with Python and pyserial): `smc3_scope_v2.8.py --usb-bridge PORT --page URL` is the same
  bridge.
- The header shows **WiFi** or **USB cable** next to Board Connected; the auto-tune view suggests the cable while on
  WiFi; diagnostics files say which link was used. Firmware updates from the page stay WiFi only.
- Back to WiFi (and WiFi only) wait while auto-tune, the full check or Seat setup runs. If the link changes during
  auto-tune anyway (the bridge window closed, the board restarted), auto-tune stops and puts the motor's previous
  settings back - at once, or as soon as the board is reachable again.

**Firmware 1.9.5:** USB page mode. `[kU1]` over USB (the page repeats it every second; `[kU0]` or 5 s without it
ends it) sends the telemetry, `[rdd]` and `[rdu]` over USB instead of WiFi, takes USB position commands as the page's
(not held back, not counted as SimHub's) and skips every WiFi call. Without `[kU1]` nothing changes for SimHub. See
[docs/PROTOCOL.md](docs/PROTOCOL.md#usb-page-mode-firmware-195). Also: `loop()` reads the clock again after the USB
commands, so a command parsed a millisecond after the loop's start no longer makes the comms timeout wrap (one pass
at LOW POWER).

Simulator: `--usb PATH` (the board's USB port as a pseudo-terminal), `--fw194`.

Update: flash `SMC3_R4_v1.9.5.ino` (Settings, Firmware update over WiFi, or the Arduino IDE), and the page - Settings,
Updates, Update page.

## Page 2.7.3 (firmware 1.9.4, unchanged)

- **Update page just updates**: it no longer refuses with "The motors are being moved by hand (Move motors)" when
  the page holds the seat after Return to center or a dragged knob. Just before the restart it gives the seat back to
  SimHub (every motor stays where it is) and stops a test signal. It still waits for auto-tune, the full check, Seat
  setup and a firmware update, which have the board on temporary settings until they finish. The same for Go back to
  built-in.

Update: in the page - Settings, Updates, Update page. (From 2.7.2 or older, press Resume SimHub first if the page
holds the seat: the page that is running decides.)

## Page 2.7.2 (firmware 1.9.4, unchanged)

Auto-tune and the full check cope with WiFi stalls. The UNO R4 WiFi's WiFi module now and then blocks the board's loop
for a second or more: no readings arrive, and the page's targets wait and then reach the board in a burst. On a real
rig that stopped auto-tune of the rear slide twice in a row ("Couldn't see the move in the telemetry", then
"Something else is moving motor 3 (SimHub?)") and put WiFi delays into some of the measured lags.

- **A spoiled test move is done again** (up to three times): readings missing during it, readings that stop short of
  the present, targets that reached the board bunched up (so the gradual move was really a jump), or the motor setting
  off the wrong way right after such a hiccup. The log says "WiFi hiccup during that move (...) - doing it again". Only
  a link that keeps stalling stops auto-tune, with a message that says so.
- **Its own late targets aren't SimHub**: targets the page sent in the last 15 s count as its own (2.7.1 allowed
  2 s). The same in the full check, and the watcher no longer reports "SimHub driving" right after auto-tune ends.
- **SimHub waits** while auto-tune or the full check moves a motor (firmware 1.9: `[kH]`, as in Seat setup and Move
  motors), so SimHub's motion output can't get in the way.
- Simulator: `--stalls SEC` blocks the simulated board's loop for 0.6-2.5 s about every SEC seconds. Smoke test case
  14 tunes the rear slide through such stalls.

Update: in the page - Settings, Updates, Update page.

## Page 2.7.1 (firmware 1.9.4, unchanged)

- **Help, Wiring the whole rig**: one drawing of the board, the three IBT-2 bridges (RPWM, LPWM, R_EN + L_EN, VCC,
  GND, B+ / B-, M+ / M-), the motors with their pots, the motion sensor through the MAX3232, the 5V / GND strip, the
  motor supply and USB to the PC, with the connections as a table. Also in the README
  ([docs/img/wiring.png](docs/img/wiring.png)). Help also shows the motion sensor's own drawing now.
- **Update balloon**: a newer page or firmware on GitHub shows as an **Update** balloon on the header's Settings
  button (instead of text in the status line); its tooltip says what's new, and Settings then opens on the Updates
  card.
- The header shows the page's version next to the firmware's. LOW POWER is shorter (its tooltip explains it).
- Quick Controls: Return to center, Resume SimHub, Read from board and Save to EEPROM wrap their text onto two
  lines on a narrow card (at 125 % zoom, for example) instead of running over the buttons' edges.

Update: in the page - Settings, Updates, Update page.

## Page 2.7 (firmware 1.9.4, unchanged)

**Updates from GitHub.** Settings has a new **Updates** card:

- The page asks GitHub twice a day (the first time 20 s after it starts; **Check now** asks at once) what the newest
  release has, and says when there's a newer page or firmware - in the card, in the header (**Update available**),
  and once in the event log. The tick box switches the check off.
- **Update page** downloads the new page into the data folder (`updates/`), checks it (GitHub's SHA-256 of the file,
  its version, that Python can compile it) and restarts into it; the tab reloads by itself. The board isn't touched.
  It waits while anything moves the motors or a firmware update runs.
- The file you started (in Docker, the image's) stays as it was and hands over to the update at every start while
  the update is newer: the update survives restarts and re-created containers, and a newer image wins over an older
  update. An update that doesn't get as far as serving the page, or stops three times in a row within 10 minutes of
  starting, is dropped at the next start; `SMC3_NO_UPDATE=1` skips it. **Go back to built-in** undoes it.
- A restart waits until nothing is moving the motors. On Windows the started file stays as the parent of the page,
  so a console window or service wrapper still sees one program.
- **Download firmware** downloads the release's `.ino` - firmware is never installed by itself. The card says how to
  flash it (Arduino IDE over USB, or export the `.bin` for Firmware update).
- The Docker image workflow tags two-part versions too (`v2.7` -> `2.7`; its semver rule needed three parts).
- Smoke test case 13: a stand-in for GitHub's API - check, update, hand-over at restart, going back.

Update: the page only - this once by hand (or a new image); later ones from the page.

## Page 2.6.2 (firmware 1.9.4, unchanged)

Nothing changes in what the page does. New:

- **[docs/INSTALL.md](docs/INSTALL.md): running the page step by step** - Windows (with starting at login), Mac,
  Linux and Raspberry Pi (with a systemd service), Docker, Synology Container Manager, building the image yourself,
  every option, and what to check when something doesn't work.
- **A ready-made Docker image**, `ghcr.io/winreboot/smc3-scope`, for amd64 (PCs, most NAS), arm64 (Raspberry Pi 4/5,
  ARM NAS) and arm/v7 (32-bit Raspberry Pi OS). The `docker-image` workflow builds it for every release tag (`latest`,
  the version and the minor version). [scope/compose.prebuilt.yaml](scope/compose.prebuilt.yaml) runs it without
  building anything.

## Page 2.6.1 (firmware 1.9.4, unchanged)

After the first run of 2.6 on a real rig, which settled for Kp 134 and Ki 70:

- **"Falls behind"** is judged where the goal moves at full speed, and only with the drive at PWMmax. 2.5 compared the
  motor's speed in the last quarter of the move with the goal's average speed; on 2.6's shorter moves that quarter is
  all easing-out, where the goal itself slows down, so most Kp values were flagged and the sweep fell back to the
  highest unflagged one (Kp 149 x 90%), although Kp 251 already met the lag target both ways.
- **Ki** stops once a step no longer brings the leftover error down by a count - it's at the floor the dead zone and
  the pot noise set - and the smallest Ki within a count of the best is kept. 2.6 kept the last Ki it tried: Ki 70,
  for 2 counts less error than Ki 5 and 25 points more overshoot on small steps.
- **Your answer against the weight.** Diagnostics warns, and auto-tune's log says, when your answer to the full
  check's question disagrees with how that corner sinks: you saw it go up for higher numbers, but it goes towards
  higher numbers more easily (it sank that way while switched off, and needs less drive that way).

Update: the page only.

## Page 2.6 and firmware 1.9.4

- **Auto-tune moves out and back from where the seat starts**, the way you move a knob on the dashboard: up by the
  test travel, back to the start, down, back to the start (right, back, left, back for the rear slide).
  - The seat never goes further than the test travel from where it was.
  - Each direction is measured twice, going away from the start and coming back to it.
  - 2.5 went from the bottom of the travel to the top and back, so every test seemed to start by going down.
  - The small kerb-sized steps (±30 counts from the start, as big as before) and Check work the same way.
  - The top speed is timed on two equal moves, down and back up over twice the test travel, after a gentle move up.
  - A short test travel still gets a gradual move: at least 0.3 s.
  - Each test move holds 1.3 s at its end, up to 2 s for a slow motor, so a slow motor still creeping in at the
    low Kp the sweep starts with isn't taken for a restless one.
  - The "moves away from where it is driven" stop needs it to last 150 ms longer, so a cluster of pot glitches
    can't fake it (one simulated run in sixteen with a badly glitching pot on firmware 1.9.3 stopped falsely); a
    motor wired backwards still stops within a fraction of a second.
- **The sweep charts scale to the results.** 2.5's overshoot chart ran up to the limit line, so gradual test moves
  that overshoot 0-2 % drew a flat line at the bottom. The scale now fits the values (the limit line shows when it
  fits, otherwise its value is printed), and tabs switch the second chart between overshoot, off by and
  settle time, with the peak value shown.
- **Which way a lift sinks.** The full check notes which way a lift's numbers run when its corner sinks under the
  seat's weight - drifting while its motor is switched off, or sinking at low drive - and keeps it.
  - Until you answer the full check's question, auto-tune goes by that for up and down (and says so in the log).
  - Diagnostics warns when the two front lifts seem to run opposite ways for higher numbers: one of them would move
    the wrong way in games. Besides sinking, a lift that needs clearly less drive one way counts (the weight helps
    it down). Compared in SimHub's numbers, so a motor 1 mirrored with REVERSE_MOTOR1 is allowed for. The fix names
    the drag test, SimHub's Invert, REVERSE_MOTOR1 for motor 1, or swapping both the motor wires and the pot's outer
    wires.
- **Pot glitches.**
  - **Firmware 1.9.4** holds a pot reading back when it is more than 16 counts from the last good one (no motor
    moves that far in 1/4 ms), for up to 10 ms (`POT_HOLD_MS`: 40 readings at 4 kHz, fewer with SMC3Utils' PID
    divider); a change that lasts longer is real and goes through, so a broken pot still trips the cutoff, at most
    10 ms later. The glitch counter in Diagnostics still counts every raw glitch. `POT_FILTER 0` switches it off;
    build flag bit 5 tells the page whether a build has it. Nothing else changed: protocol, EEPROM and settings as
    in 1.9.3.
  - **Pot noise filter**, in the README (Hardware) and the page's Help: a drawing, the parts and the wiring rules
    for an RC filter at the Arduino - 1 kΩ in the wiper wire, 100 nF and 1 MΩ from the A pin to GND - with shielded
    cable grounded at the Arduino end only.
  - The glitch and noise findings point to it; on 1.9.4 a glitchy pot is a warning (the motor no longer kicks), and
    on older firmware the fix also suggests 1.9.4.
- Diagnostics reports the board's own firmware version text (1.9.3 showed as 1.9.2).
- Simulator: firmware 1.9.4 with its filter (`--no-potfilter` for 1.9.3); `--sag-high M`, a lift whose weight pulls
  it towards higher numbers.
- Smoke test: auto-tune goes up first and stays within the test travel of the start; a glitchy pot on 1.9.4 gives a
  warning that names the filter; the report shows the board's own version.

Update: the page as usual. Firmware 1.9.4 is optional - flash `SMC3_R4_v1.9.4.ino` over USB, or from the page
(Settings, Firmware update) once the WiFi module runs 0.4.0 or newer.

## Page 2.5 (firmware 1.9.3, unchanged)

Auto-tune, reworked after a run on a real rig:

- **Each direction on its own.** Every test moves the motor both ways - up and down for a lift, left and right for
  the rear slide - and the log, the gauges and the result show each direction's figures. (2.4.1 also tested both
  ways but only reported the worse one.) The board keeps one set of values per motor, so the worse direction still
  decides; the minimum drive is measured each way as before, and a big difference between the two gets Ki.
- **Gradual test moves.** Auto-tune first measures the motor's top speed each way with one quick move. Every test
  after that moves the target at 60% of the slower way's top speed, easing in and out: a move the motor can follow,
  like a game's. 2.4.1 jumped the target across the whole travel, so the motor ran flat out at PWMmax for most of
  every test and Kp hardly mattered: on the run that prompted this, every Kp from 193 up rose in 257-276 ms.
  - Kp is now judged on how far the motor trails the move (lag, in ms). The sweep stops once the motor follows
    within the style's target both ways (Gentle 120 ms, Normal 80, Firm 50), or when it starts to overshoot.
  - Small sharp steps (kerb-sized) still check that it stays calm.
- **Who's in the seat while it tests.**
  - **Nobody**, with your weight entered: auto-tune allows for it.
    - The overshoot limit is about a third lower (your weight carries further).
    - The lag target is a quarter lower: a stiffer Kp, because the motor is slower lifting you.
    - Test moves run at 50% of top speed, and a little Ki is kept for the weight.
    - A note says when the empty seat already uses most of PWMmax.

    On the simulator with an 82 kg rider, values tuned with the seat empty and the allowance followed as closely
    going up as values tuned with the rider in the seat (96 ms, against 127 ms without the allowance).
  - **Me**: Start gives you 15 s to get in. Stop, Space or Esc ends it at any time. While you get in, the
    "moves away from where it is driven" watch rests, so your weight pushing a lift can't trip it.
  - Stopping auto-tune or Check holds the motor where it is, taken from the median of its last readings (one
    glitchy reading must not become a target). A refusal ("Cannot start") sends nothing at all.
- **Check** tests the motor's current values (test moves both ways, and small steps), changes nothing, and says what
  to change. Typically you run it with you in the seat after tuning with the seat empty.
- **Auto-tune live** shows each test as gauges:
  - lag (rise for small steps), overshoot, settling, how far short it stops, ringing and drive used;
  - one needle per direction, with coloured bands for what's good.

  The same card shows the phases, the values running, pot noise, the minimum drive and top speed each way, and the
  Kp sweep as two small charts: lag and overshoot for each Kp, with the figures on hover.
- **Copy** puts the whole log and the result on the clipboard. It also works over plain http from the NAS, where
  browsers switch the clipboard API off.
- Small test steps go 30 counts each way. 2.4.1 stepped 15 up and 30 down, so the shorter step up often "never got
  to 90%". "Got there" now allows for the dead zone.
- **A glitchy pot can't spoil a tune.**
  - Before overshoot, settling, ringing or a wrong-way start are judged, each pot reading is compared with the
    median of the 11 around it, and one far off is replaced. Bad readings come in clusters: on the rig that prompted
    this, about 80 a second on one pot. 2.4.1 used a 3-reading median, and one cluster could stop a tune as "moved
    the wrong way".
  - The watch for a motor running away from where it is driven compares cleaned readings too.
  - The Kp sweep stops on overshoot only when it happens twice in a row.
  - A Kp whose test is spoiled right after a calm one is tested once more. A burst of bad readings can kick the
    motor itself, because the PID reacts to it.
- The full check remembers which way each lift went when you answered its question, so auto-tune can name the
  directions up and down.
- Simulator: `--load KG` (a rider: the lifts need more drive going up and less going down, and everything carries
  more weight) and `--vmax`. Smoke test: auto-tune's test moves are gradual, and Check changes nothing.

## Page 2.4.1 (firmware 1.9.3, unchanged)

Fixes for rigs whose pots glitch (the wiper losing contact now and then: single readings 16-40 counts off, sometimes
a few in a row), found in a real diagnostics file:

- **The full check no longer reports "Motors 1 and 2 are mixed up" for a glitchy pot.** Its crosstalk test compared
  two single readings in a row against 12 counts; now it looks at the median of the last 11 readings (crossed wiring
  moves the other motor and it stays moved, a glitch doesn't), and the motor's own checks at the median of 7 - from
  the first reading of each check on.
- **Moving a motor from the page judges it on 5-reading medians.** 2.4 could switch a motor off as "moved AWAY ...
  wired backwards" because of a glitch. And it now tells the cases apart: a motor that runs away fast (more than
  120 counts/s the wrong way: wired backwards) is switched off as before; one that sinks slowly, is stuck or falls
  behind (too weak, blocked, no motor power) is held where it is - switching it off would let a seat that sinks
  sink further.
- The watcher's "kept swinging around its target" needs median-filtered swings around the target itself, so a
  glitchy pot - or a motor stuck away from its target with the motor power off - no longer counts as hunting.
- Auto-tune's travel and run-away checks use a 5-reading median too.
- **The full check calls a motor "WRONG way" only when it goes the wrong way both ways** - like auto-tune since 2.4.
  One that sinks under its load at the lowest drive while it moves the right way the other way is tried with more
  drive and reported as "sinks under its load when the drive is weak" (its gearbox can be driven backwards), not as
  wired backwards.
- While the full check measures how the other motors drift (2.4), it keeps watching the motor it is about to test: one
  that runs away from its target on its own is stopped at once and reported as wired backwards.
- "Moved away from its target while driven" no longer says to swap the motor wires when the full check found the
  motor goes the right way (then it's the load: the seat's weight moved it while the drive was too weak). "Pushed at
  full power without moving" says that every motor at once means the motor power was off.
- Old WiFi module: the page and the diagnostics give the steps - close SimHub (it keeps the USB port busy), Arduino
  IDE, Tools, Firmware Updater, then upload SMC3_R4 again (the updater erases the sketch on the board) - and name
  Arduino's stand-alone updater if the IDE's fails.
- A crossed-wiring stop in the full check records the reference, the reading, the drift and how many readings it
  saw.
- Simulator: `--pot-glitches M:N`, `--sag-pull X`. Smoke test: a full check and moves from the page on glitchy pots.

## Page 2.4 (firmware 1.9.3, unchanged)

- **Move the motors from the page** (firmware 1.9). Drag a motor card's knob and that motor follows: up to
  200 counts/s, easing in and out, never past its Clip window or travel limits (hatched on the track while you
  drag; a thin line marks where it is going). Arrow keys on a selected knob move it 5 counts, with Shift 25.
- **Quick Controls, Return to center**: every motor goes back to its neutral position - SimHub's 0, the level seat
  with the rear centred (Seat setup's level, if you made one) - gently, at up to 120 counts/s.
- While the page moves the motors it **has the seat**: the board ignores SimHub's position commands (`[kH]`, as Seat
  setup does; SimHub keeps sending) and every motor runs at full power. The status bar says so and **Resume
  SimHub** lights up; it gives the seat back. The page also lets go by itself when the board restarts, when the
  page server stops (SimHub has the seat back within 3 s), or when something else moves the motors (auto-tune, a
  test signal, Seat setup, the full check, a firmware update).
- A motor that doesn't follow the page is switched off before the firmware's cutoff would trip: within 0.1 s if it
  moves away from where it is sent (wired backwards), within 0.4 s if it falls more than 120 counts behind (blocked,
  too weak). The page keeps the seat. (2.4.1: a slow one is held where it is instead.)
- **Auto-tune works with a noisy pot, and with a seat that sinks under its weight.** 2.3.1 could stop at once with
  "moved the wrong way - the motor or the pot is wired backwards" although nothing was wrong:
  - The minimum-drive search compared two single pot readings against 6 counts. A pot that reads ±2 counts at
    rest crosses that by noise alone - on the simulator, 5 runs in 6 stopped there. Movement is now judged on the
    median of nine readings against limits that grow with the pot's noise (measured first, every run).
  - A motor is only called wired backwards when it goes the wrong way **both** ways. A seat that sinks while the
    drive is still too weak to lift it goes the wrong way one way only: that is now explained in the log and the
    search carries on with more drive.
  - The step analysis, the "holds still" limits and the ringing count allow for the pot's noise too, so a noisy pot
    no longer reads as a lively motor (2.3.1 stopped the Kp sweep at the first step).
  - It says when the pot is noisy, and what usually fixes it (a 100 nF capacitor from the wiper to GND, pot wires
    away from the motor wires).
  - A safety stop now **switches the motor off with its own settings back** (firmware 1.5+), so it shows Off and
    Enable Motors is all it takes once the cause is fixed. 2.3.1 left it on with PWMmax 0, which looked Online but
    couldn't move.
  - The page re-reads the PID table after any end of auto-tune, not just a finished one.
- The full check and the watcher use the same median-based wrong-way test.
- Full check: a switched-off motor that drifts on its own (a gearbox the seat's weight can drive backwards) no
  longer reads as crossed wiring. Its drift is measured first and allowed for.
- Simulator: `--pot-noise M:SIGMA` (a noisy pot with the odd spike), `--sag M` (a gearbox the seat's weight can
  drive backwards).

## Page 2.3.1 + firmware 1.9.3

- **Firmware 1.9.3 compiles in the Arduino IDE.** 1.9.2 stopped with "sorry, unimplemented: string literal in
  function template signature": the UNO R4 boards package compiles with GCC 7, which can't have the update file's
  name inside a template's signature. It is a parameter now. Nothing else changed.
- Page 2.3.1 names `SMC3_R4_v1.9.3.ino` where it tells you what to flash; the simulator reports 1.9.3.

## Page 2.3 + firmware 1.9.2

- **Firmware update over WiFi** (firmware 1.9.2). Settings, **Firmware update**: choose the `.bin` the Arduino IDE
  exports (Sketch, Export Compiled Binary) and press Install - no USB cable, and SimHub can stay open (with its
  motion output paused).
  - The page checks the file: a program for the UNO R4 WiFi, SMC3_R4 firmware, which version, and whether that
    version can itself be updated from the page and keep the board on the network. `.hex`, `.elf`, other sketches
    and builds that would drop the board off the WiFi are refused.
  - It converts the `.bin` into the UNO R4 WiFi's `.ota` format (LZSS + header, the same as Arduino's own tools) and
    serves it at `http://<page>:<port>/ota/<number>.ota`.
  - The board switches the motors off, and its WiFi module downloads the file, checks it and programs the board
    through its bootloader - the same route as a USB upload. The board restarts, the seat creeps back with the soft
    start, and the page confirms the new version. Progress, every step and the reason for any failure show in the
    card; if anything fails before programming, the old firmware keeps running (the matrix scrolls
    `ERROR E7 UPDATE FAILED`).
  - Refused while SimHub (or SMC3Utils) is sending over USB, during Seat setup, auto-tune, a test signal or the
    full check. Needs the WiFi module's own firmware 0.4.0 or newer (0.5.0+ shows progress).
- **WiFi memory** (firmware 1.9.2): the board remembers the WiFi name and password it last joined with (EEPROM
  112-210). A build that still has the placeholders - or a wrong password - uses the remembered ones.
- Firmware: `[uP=] [uT=] [uI=] [uJ=] [uGO] [uOK]`, `[rdu]` and the "SM3U" frame; `[rdd]` frame version 5 (the WiFi
  module's firmware version, WiFi memory, the last update); motors switched off for an update report "firmware
  update"; compiles with every UNO R4 boards package from 1.0.5 on (the progress needs 1.3.0+).
- Diagnostics: the WiFi module's firmware too old for updates (or for progress), a failed update, a board that
  joined with the remembered WiFi, firmware 1.9.1 that can't be updated from the page yet; the file has the page's
  own record of the last update.
- Page: after a board restart (or any connection that is accepted and closed at once) the page no longer reconnects
  in a tight loop.
- Simulator: firmware 1.9.2 by default, with updates from the page (it fetches, decodes and checks the file like the
  WiFi module and comes back as the version inside); `--fw191`, `--wifi-fw X.Y.Z`, `--ota-fail crc|flash`.

## Page 2.2 + firmware 1.9.1

- **Soft start** (firmware 1.9.1). After the rig has been off the seat may have ridden down a little. At power-up,
  and when you press Enable Motors, each motor now creeps from wherever it is to its position - SimHub's centre at
  power-up - instead of jumping there: 60 counts/s by default, easing in and out. Once it has caught up everything
  runs normally; position commands that arrive meanwhile are followed at that speed until it has.
  - A seat that rode down past an end stop may come back; going further out (or past the SMC3 cutoff, e.g. a broken
    pot) still switches the motor off.
  - The original SMC3's PWMrev drive (full duty back from past the Clip window) stays off while a motor creeps.
  - The tilt limit waits until every motor has caught up; the board keeps full power meanwhile.
  - Settings, Loop, PWM & smoothing: **Soft start** - off, 30, 60, 120 or 250 counts/s, saved on the board at once
    (`[k 82 '=']`, EEPROM 105-107). `[rdd]` frame version 4 reports it and which motors still creep.
- Diagnostics: soft start off, a motor still creeping, or firmware 1.9 without it.
- Simulator: `--start M:POT` (where a pot is at power-up), `--old19` (firmware 1.9 without the soft start).

## Page 2.1 (firmware 1.9, unchanged)

Traction loss: rigs where motors 1 and 2 lift the front corners and motor 3, mounted horizontally, slides the rear
left and right (the seat turning about a pivot at the front) - SimHub's 2DOF + traction loss.

- **Settings, Motor names: what motor 3 does** - slides the rear (traction loss, the default) or lifts the seat like
  the other two - and which way the rear goes for higher numbers.
- **Seat setup**: motors 1 and 2 level the seat; motor 3 is **centred** (the seat pointing straight ahead) and the
  page asks which way the rear went for +10. Motor 3 stops at the **traction loss you allow** - how far the seat may
  turn each way, measured with the sensor's yaw - and the page measures how far it turns per count. Tilt reach, the
  narrowing of combined moves and the tilt limits come from motors 1 and 2 only. The limits step shows how far the
  seat turns each way inside motor 3's travel limits, and can centre it between its ends.
- **3D view**: the rig is rebuilt for traction loss: two front lifts on a yoke with the pivot in its middle, a
  horizontal rear actuator sliding a carriage on a rail, and the seat swinging about the front pivot. The rear's
  position comes straight from motor 3's pot, so it moves exactly with the rig; an arc on the floor shows its travel
  limits, the HUD and the in-world screen show the rear's turn, and a new **Rig** camera looks at the mechanics.
- **Diagnostics**: for motor 3 the full check asks whether the rear went left or right (and remembers it); the seat
  response is measured as the seat's turn; a lift that turns the seat, or a traction-loss motor that tilts it, is
  flagged (wiring or the setting doesn't match the rig). Load map and drive-asymmetry texts no longer talk about
  lifting weight for the rear slide.
- **Auto-tune** judges motor 3 by how the seat turns (with the sensor).
- **Recommendations** add a traction-loss tip per kind of sim.
- **Simulator**: `--layout tl` (the default: front lifts + rear slide, yaw and yaw rate from the sensor) or
  `--layout lifts`; `--tl-left`.

## Page 2.0 + firmware 1.9

- **Seat setup** (new section, firmware 1.9): level first, then the limits.
  - **Level the platform**: by itself with the motion sensor (each motor moves a little to learn how it tilts the
    seat, then the page levels it at the position nearest the middle of every motor), or by hand with a spirit
    level. That becomes **SimHub's centre**: the board adds a level trim to every position command, and the seat
    powers up level.
  - **Find each motor's safe travel**, both ways: it moves slowly and stops at the tilt you allow, when it pushes
    against something, at the end of its Clip window, or when you press Stop (space bar).
  - **Save the limits** on the board: **travel limits** (no position command goes past them), **end stops** (the
    motor switches off past one: E1-E3) and **tilt limits for each direction** (every motor stops: E4). A picture
    shows where the seat can tilt inside them; combined moves can be kept within what you allow.
  - The board ignores SimHub's positions while Seat setup moves the seat, so SimHub can stay running. Cancel puts
    everything back.
- **3D view** (new section): a sci-fi cockpit seat moving live with the motion sensor (or estimated from the motor
  positions), actuators glowing with their drive, a glowing outline where the motors are being sent, the sensor's
  angles, gyro and acceleration, and an attitude indicator with the tilt limits. Cameras, orbit and full screen.
  three.js is built into the page server, so it works without internet access.
- **Motion sensor**: tilt limits for each direction (firmware 1.9); **Set up the sensor** now asks for gyro and
  acceleration too, at 100 Hz.
- Auto-tune, the test signal and the full check stay inside the travel limits, centred on the level seat.
- Diagnostics: the seat set-up is in the file, with findings for a missing or unsaved set-up, an end stop that
  tripped, and a sensor sending angles only.
- **Firmware 1.9**: `[w..]` / `[k..]` seat set-up (EEPROM 66-104, also saved by `[sav]`), `[kH n]` holds SimHub's
  position commands back, `[xe1]` sends the sensor's acceleration and gyro ("SM3X"), `[rdd]` frame version 3. SimHub
  and SMC3Utils see no difference, apart from the level trim and the limits doing their job.
- **Simulator**: `--seat-tilt`, `--stops`, `--seat-setup`, acceleration and gyro from the seat's movement.

## Page 1.9.1 + firmware 1.8.1

The first published 1.9 / 1.8. (Firmware 1.8 stopped in the Arduino IDE with "'GlyphDef' does not name a
type"; 1.8.1 fixes that, and the automatic test now compiles the firmware with Arduino's own tools on every push.)


- **LED matrix redone** (firmware 1.8). The status dots are gone. After the IP address the matrix shows live
  **motor bars**, with a dot blinking where a lagging motor should be. With the motion sensor it can show a
  **seat horizon** instead, or stay **quiet**. While SimHub is idle it runs a slow **oscilloscope trace**.
- **Problems scroll in words**: `ERROR E3 MOTOR 3 CUTOFF`, `ERROR E9 NO WIFI` and so on, again and again while they
  last. A motor switched off on purpose is no longer shown as an error. Help lists every code with what to do.
- **WT901C motion sensor**, set up in Settings, Motion sensor, with no recompiling:
  - switch it on, set the mounting (swap, invert), **Level now**;
  - a **tilt limit** that stops every motor if the seat tilts past it (`ERROR E4 TILT LIMIT`);
  - **Set sensor to 100 Hz** (the factory setting is 10 Hz). The board finds the sensor's baud rate by itself.
- **Seat angle chart** in Live Graphs: roll and pitch in degrees, the range reached, the fastest movement, and a
  small horizon.
- **Diagnostics with the sensor:**
  - the full check measures the seat's own response to each step: degrees per count, **bounce** (flex) and
    **play** in the linkage;
  - findings for a silent, slow, garbled or unlevelled sensor;
  - tilt-limit trips and a lost sensor are recorded as problems.
- **Load map**: while SimHub drives, the page records where each motor falls behind or runs at full power, each
  way. It tells you, for example, that motor 1 struggles lifting above pot 600, which is what a heavy driver does.
  It works from the pots alone, and adds the seat's angle with the sensor.
- **Auto-tune watches the seat** when the sensor sends: the seat's own overshoot and ringing count, so it won't pick
  a Kp that keeps the motor calm but makes the frame bounce.
- **Simulator:** a seat with a sensor (`--imu`), plus `--flex`, `--slop`, `--heavy` and `--imu-lost-at`.

## Page 1.8.1 (firmware unchanged at 1.7)

- A single glitchy pot reading no longer distorts step measurements, so the full check doesn't report a false
  "721% overshoot", and auto-tune isn't misled either.
- The Test Signal motor menu is wider, so motor names fit, and its number boxes no longer show spinner arrows.
- A browser closing in the middle of a request no longer prints a traceback in the log.

## Page 1.8 (firmware unchanged at 1.7)

- **Motor names.** In Settings, Motor names, call each motor by where it sits: Left, Right, Rear, Front left, and
  so on, or a custom name. The names show on the motor cards, graphs, PID table, menus, recommendations,
  auto-tune and diagnostics, always next to the number.
- In the full check, the page compares the name you gave a motor with where you saw it move, and warns if they
  contradict each other.

## Page 1.7 + firmware 1.7

- **Diagnostics** (Settings):
  - **Quick check:** nothing moves.
  - **Full check:** moves each motor a little to find its direction, the drive it needs to start moving, swapped
    wiring and its step response. It can ask you which way each motor moved.
  - **Results** are in plain words, each with a fix.
  - **One self-describing file** you can give to whoever helps you.
- **Watcher.** The page records problems while you drive, with a few seconds of data around each one:
  - pot glitches;
  - a motor moving away from its target;
  - a motor stalling;
  - hunting;
  - safety cutoffs;
  - board restarts;
  - data gaps.
- **Event log** of connections, settings changes, tests and auto-tune results.
- **Firmware 1.7:** `[rdd]` returns a diagnostics frame with the reset cause, SimHub USB counters, the longest
  main-loop pause, WiFi signal strength, and, per motor, why it is off, cutoff trips, pot glitches counted at
  4 kHz and the pot range seen. It also includes a copy of the EEPROM. `[rd!]` now reports the build options too.
- Fixed a start-up race that could miss the board's firmware version.

## Page 1.6 + firmware 1.6

- **EEPROM backups** on the NAS. One is kept for every save and every bigger change, and you can switch back to
  any of them.
- **Recommended starting points** for circuit racing, rally, flight, space and trucks. They adjust your own tuned
  settings and come with SimHub tips for each kind of sim.
- **Selected motor** is highlighted across the page.
- Live graphs expand and collapse.
- **Motors in use** can be set to 1, 2 or 3; unused motors can be switched off on the board too.
- Favicon.
- **Firmware 1.6:** target smoothing and the max-speed limit are now settings (`[f a b]` sets them, `[rdf]` reads
  them) and are saved to EEPROM.

## Page 1.5 + firmware 1.5

- New dashboard look with sidebar sections, motor cards, quick controls, colour-coded graphs and the PID table.
- Named **profiles**.
- EEPROM section with download and restore.
- Test-signal presets.
- Day / Dark / Auto theme.
- System Status card.
- Works down to phone width.
- **Firmware 1.5:** `[dis]` and `[di1]`–`[di3]` are a software stop for Disable Motors.

## Page 1.4 + firmware 1.4

- **Auto-tune** per motor. It measures friction (PWMmin) and pot noise (dead zone), sweeps Kp to find the sweet
  spot, checks small moves, and adds Ki or Kd only if they help. Gentle, Normal and Firm styles; Revert undoes it.
- Settings dialog: board address, find the board on the network, auto-find.
- Day/night theme.
- Hover help on every setting.
- Kp, Ki and Kd are shown in SMC3Utils units.
- **Firmware 1.4:** position commands over WiFi keep the board at full power, so tests from the page aren't
  stuck at quarter power. `[rd!]` reports the version.

## Page 1.3 + firmware 1.3

- First release.
- **Live scope:** target, goal, feedback and PID output at 100 Hz over WiFi, while SimHub keeps the USB port.
- **Live parameter table:** Apply sends settings straight to the board; Save to EEPROM keeps them.
- Test signal: sine, square, triangle or hold a position.
- Docker image for a NAS.
- **Firmware SMC3_R4** (UNO R4 WiFi):
  - the PID loop runs in a 4 kHz timer interrupt;
  - 14-bit pot readings;
  - 25 kHz PWM at full timer resolution;
  - target smoothing;
  - a working integrator, with derivative taken on the measured position;
  - an LED matrix status display;
  - WiFi telemetry.

  The SMC3 protocol and EEPROM layout are unchanged.

## SMC3_smooth 1.0 (UNO R3)

The original SMC3 v0.70 for the UNO R3, with target smoothing and the PID fixes. It's kept for anyone staying on
an R3.
