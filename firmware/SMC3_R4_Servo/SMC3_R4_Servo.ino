//****************************************************************************************************************
// SMC3_R4.ino - SMC3-compatible 3-motor PID driver for the ARDUINO UNO R4 WiFi (Renesas RA4M1)
//
// A port of SMC3 v0.70 (RufusDufus, xsimulator.net) plus the smoothing / PID fixes from SMC3_smooth.ino,
// rebuilt for the R4 hardware:
//
//   * PID loop runs in a hardware-timer interrupt at 4 kHz (FspTimer), not a busy-wait in loop().
//   * 25 kHz PWM on D9/D10/D11 through the GPT timers (PwmOut) at full timer resolution (~1920 steps
//     instead of 256).  The SMC3Utils "PWM freq" setting still works: Timer1 value -> motors 1+2,
//     Timer2 value -> motor 3.
//   * Feedback pots read at 14 bits.  Internally positions carry 4 extra fractional bits ("Q4") on top
//     of the SMC3 10-bit scale, so all SMC3Utils numbers (clip, limits, dead zone, 0-1023 targets) keep
//     their meaning, and the PID output keeps 4 fractional bits of PWM as well.
//   * Target smoothing (low-pass + optional slew limit), real integrator with anti-windup, filtered
//     derivative-on-measurement - same design as SMC3_smooth.ino.
//   * 12x8 LED matrix: scrolls the IP address, then live motor bars (or a seat horizon with the motion sensor)
//     and an oscilloscope trace while idle; problems scroll as words ("ERROR E3 MOTOR 3 CUTOFF").
//   * Optional WitMotion WT901C motion sensor on Serial1 (D0/D1, through a MAX3232 for the -232 model): seat
//     angles in the telemetry, tilt limits for each direction, acceleration and gyro for the page's 3D view.
//     Switched on and set up from smc3_scope.
//   * Seat set-up (from smc3_scope's Seat setup): a level trim so SimHub's centre is the level seat, travel limits
//     and end stops for each motor and each direction.
//   * WiFi telemetry + live tuning: the board runs a small TCP server.  A PC tool (smc3_scope.py) connects,
//     receives 100 Hz telemetry (target / goal / feedback / PID output per motor, status, IMU angles,
//     loop timing) and sends ordinary SMC3 commands back - so you can tune Kp/Ki/Kd/PWMmin... live while
//     SimHub keeps the USB port.  Every WiFiS3 call is a blocking round-trip to the ESP32 module over a
//     115200-baud UART, so the network code is rate-limited and kept to one round-trip per telemetry burst.
//
//   SERIAL PROTOCOL, COMMAND SET AND EEPROM LAYOUT ARE UNCHANGED from SMC3 v0.70.
//   SimHub (SMC3 output) and SMC3Utils v1.x talk to this board exactly as to the original.
//   (USB CDC ignores the baud rate, so SimHub's 500000 setting is fine.)
//
//   Not carried over from the UNO sketch: the A5 "motion scaler pot" options and the broken SoftwareSerial
//   second port (Serial1 is a real UART here and is used for the IMU instead).
//
// WIRING (same as the UNO):   D2/D3 M1 ENA/ENB,  D4/D5 M2 ENA/ENB,  D6/D7 M3 ENA/ENB,
//                             D9/D10/D11 M1/M2/M3 PWM,  A0/A1/A2 M1/M2/M3 feedback pots.
//                             D0 (RX) <- MAX3232 <- WT901C TX (yellow);  D1 (TX) -> MAX3232 -> WT901C RX (green,
//                             optional: only needed to set the sensor up from the page).  Sensor VCC 5 V, GND.
//
// Pots: wiper must stay within 0-5 V (the R4 is a 5 V board, so existing wiring is fine).
//****************************************************************************************************************

// ===============================================================================================================
//  2.2.2: 2.2.1 plus WiFi after a reset (run on a DC rig as 2.2.2b1).  The servo build (pulse + direction, SERVO_STEPDIR 1)
//  and the Motion Shield's fan control haven't run on servo actuators or a built shield yet.  After flashing any build: first runs with nobody in the seat and the emergency stop in your hand.
// ===============================================================================================================

// 2.2.0b1: which motors this build drives.  0 = DC motors through H-bridges with a position sensor on each (SMC3, as
// always).  1 = servo drives that take PULSE + DIRECTION (ball-screw actuators, SFX-100 style: AASD-15A and similar AC
// servo drives, integrated servos) - no position sensors, the drive closes the loop.  The servo build is the same
// sketch with this set to 1 (SMC3_R4_Servo_v2.2.2.ino); see "SERVO BUILD" below for pins and set-up.
#ifndef SERVO_STEPDIR
#define SERVO_STEPDIR  1               // SMC3_R4_Servo: this file is the servo build (pulse + direction)
#endif

#define FW_VERSION     "2.2.2"         // shown in the USB boot banner; [ver] still answers 70 for SMC3Utils
#define FW_VERSION_NUM 22              // reported by [rd!] so smc3_scope can check what it is talking to (1.9.x = 19, 2.0 = 20, 2.1 = 21)
#define FW_BETA        0               // 1 = a beta: the matrix blinks a corner LED, the banner says BETA (2.2.0b1-b4)
#if SERVO_STEPDIR
#define FW_CAPS_BUILD  ",servo1"
#else
#define FW_CAPS_BUILD  ""
#endif
#define FW_CAPS        "SMC3CAPS:ota1,wifimem1,usbpage1,modreset2,nativeusb1,reboot1,idleanim1,imuinfo1,park1,recover1,drvsel1,boardpark1,fan1,quiet1" FW_CAPS_BUILD   // 1.9.2: what this build can do - smc3_scope looks for it in a .bin

// v2.2.2:   WiFi after the RESET button (or an upload, or Restart); run on a rig as 2.2.2b1.  The board's
//                reset restarts the main chip only; the WiFi chip keeps running with the old network sockets open,
//                and the page reconnects to those within a second, before this sketch has started.  The new start
//                then met a WiFi chip in the middle of the old session: its calls took seconds each, the loop
//                crawled (the matrix looked dark, nothing reached the page) until the page left WiFi for the USB
//                cable, which makes no WiFi calls.  Now, on a warm start (reset button, upload, Restart - not a
//                power-up) with the USB connector on the main chip, setup() restarts the WiFi chip first
//                (RestartModule(), as [kE1] has done since 1.9.7) instead of joining at once: the chip boots (5 s),
//                answers the handshake, then the board joins and the address scrolls - about 10 to 15 s after the
//                reset, and no "E9" on the matrix meanwhile.  A power-up is as before.  With the connector on the
//                WiFi chip nothing changes (its restart would drop the USB port).
// v2.2.1:   Quiet hold - against the ringing / scraping noise of DC motors holding a position that doesn't move (no
//                game running, or a pause).  The noise is the hold loop: 4000 times a second the pot reading wobbles
//                by a count, the error crosses the edge of the dead zone and the drive steps between "braked" and
//                "PWMmin + P" - or, with dead zone 0, between +PWMmin and -PWMmin - and the motor winding and gearbox
//                ring at a few kHz.  ON BY DEFAULT, level 2 (medium).  Only once a motor's target has stood still
//                (within 2 counts) for 0.2 s:
//                  1. two-edge dead zone: the motor is braked once it is within the dead zone (at least 1 count) of
//                     its target and stays braked until it is 1-3 counts further out, judged on the position
//                     averaged over about 4 ms - no more chatter on the edge from the pot's noise;
//                  2. PWMmin fades in over the first 2-6 counts outside the zone instead of stepping in at once;
//                  3. the drive is smoothed (low-pass 640 / 210 / 90 Hz for level 1 / 2 / 3) - no single-tick kicks.
//                The moment the target moves more than 2 counts (SimHub, the page, park, soft start) all three are
//                gone within one control tick (1/4000 s) - motion cues are not touched.  The price: at rest the seat
//                may sit up to (dead zone or 1) + level counts off its target (of 1023) instead of dead zone counts,
//                and gives a few counts more to a steady push.  Off = exactly as 2.2.0.  Not in the servo build (the
//                drive holds there; it answers [rdn] with 0).
//                [n on level]  on 0/1, level 1 soft, 2 medium, 3 strong (0 = keep) - saved at once in EEPROM 212-214;
//                [rdn] reads both back.  smc3_scope 2.9.9: Settings, Quiet hold.  Run on a DC rig as 2.2.1b1 (IBT-2
//                bridges, wheelchair motors, Hall sensors): soft still faintly audible, medium and strong all but
//                silent; in recordings the 3.4 kHz tone fell by about 25 dB at medium.
// v2.2.0:   the release of 2.2.0b1-b4 (everything below from 2.1.2b1 on), without the beta marker: the motor driver type
//                as a setting, the servo build, park on the board with a park button and its light, the Motion
//                Shield's fan, and coming back from the end stops with a noisy pot.  Nothing else changed from 2.2.0b4.
// v2.2.0b4: BETA.  Coming back from the end stops with a noisy pot.  A lift resting at or just past its end stop (a park
//                position past the end stops, or one that sank) used to be switched off again on Enable Motors or at
//                power-up: the creep-back exemption ended at the first reading 16 counts inside, and the next noisy
//                reading past the end stop tripped it; switched on just inside it got no exemption at all.  Now a
//                motor switched on less than 24 counts inside an end stop gets the exemption too, and it ends only
//                after the motor has stayed 16 counts inside for 0.25 s (a reading within 8 counts of the end stop
//                starts the wait again).  The other rules are as in 2.1.1: never more than 24 counts further out
//                than where it started, inside the SMC3 cutoff, each judged when it lasts 25 ms; gone after 40 s.
//                Nothing else changed.
// v2.2.0b3: BETA.  The Motion Shield's fan (board v0.8): a 4-pin PWM fan run by its EMC2301 fan chip (I2C 0x2F) from
//                the board temperature (the NTC between the motor drivers, on the ADS1115 at 0x49, input 2).  The
//                board runs the fan itself; the page only sets it.  Modes: Quiet (a built-in slow curve), Smart (your
//                curve, and faster early while the motors work hard), My curve, Fixed speed, Full.  In every mode:
//                full speed at the hot limit (70 C unless set) and when the temperature can't be read; a fan that
//                should turn and doesn't is reported; the fan chip's own watchdog runs it at full speed if the board
//                ever stops talking to it for 4 s.  Found by itself at power-up: only when SDA/SCL rise by
//                themselves (the shield's pull-ups) does the board talk on A4/A5; a board without the shield never
//                touches them.  Settings ([w value][kv n], the page only, saved at once): n 0 mode, 1 fixed %, 2
//                lowest running %, 3 hot limit C, 4 Smart's speed at full motor work %, 5-9 curve temperatures C,
//                10-14 curve speeds %; 16 try this speed for 8 s (not saved), 17 look for the fan chip again.
//                [rdv] "SM3V" frame.  FW_CAPS says "fan1".  Nothing else changed.

// v2.2.0b2: BETA.  Park on the board: the seat parks by itself when the game stops, and from a push button.
//                Every motor in use glides to its park position (set on the page; it may be past the travel limits,
//                Clip and end stops, inside the SMC3 cutoff), all arriving together and easing in and out, then the
//                motors switch off - what the page's Park does, done by the board, so it works without the page open.
//                Park on its own (off unless set): no motion from SimHub - no positions, or the same position within
//                3 counts - for 10 s to 60 min ([w s][kb 4]); it rises evenly again (to SimHub's position, every
//                motor together) as soon as SimHub moves.  With it on, the board also starts parked at power-up (the
//                motors off, the seat where it rests) and rises when the game moves.  Park button (flag bit0): a
//                momentary push button from D8 to GND (the board's pull-up; press = park, press again = up; on the
//                way down or up a press switches the motors off where the seat is).  It must read pressed for
//                150 ms and released once before it counts, so a stuck button or a noise spike does nothing.  Light
//                (flag bit1): an LED from D12 to GND through 470 ohm (or the button's own 5 V LED): on = parked,
//                blinking = on the way, a short flicker = not now.  Enable Motors while parked rises evenly too.
//                Settings ([w value][kb n], the page only, saved at once): n 0-2 park position (pot counts),
//                3 speed (counts/s, 10-300), 4 seconds without motion (0 = off), 5 flags, 6 motors in use.
//                [kb 'P'] park, [kb 'U'] unpark, [kb 'S'] stop on the way (the page only); [rdk] "SM3K" frame.
//                The diagnostics frame says DisableReason 9 for a motor the board parked.  FW_CAPS says "boardpark1".
//                Not an emergency stop: the button asks the board; an emergency stop cuts the motor power.

// v2.2.0b1: BETA.  The servo build (SERVO_STEPDIR 1): pulse + direction for servo drives - ball-screw actuators of the
//                SFX-100 kind.  SimHub still speaks SMC3 to it ([A] [B] [C] targets, three actuators per board) and
//                the dashboard sees positions as before; the drive does the position control, so PID, PWMmin and
//                the pot settings do nothing here.  A 40 kHz interrupt sends the pulses (20 kHz at most, one pulse
//                every two ticks, 25 us high); the 4 kHz control interrupt plans each actuator's speed towards its
//                smoothed target with an acceleration limit, top speed = PWMmax / 255 x 20 kHz (a quarter of it
//                after SimHub goes quiet, like SMC3's low power).  Homing: the drive can't tell where the actuator
//                is, so at power-up (and [kG 1]) the servos are released for 4 s - the seat sinks onto its bottom
//                stops - and the bottom counts as zero (what SimFeedback does); or, with home switches on A0-A2
//                (normally closed to GND), each actuator drives down until its switch opens.  Then the actuators
//                creep up to their targets (the soft start).  Disable Motors stops the pulses and the drive holds
//                the actuator where it is (the servos stay on), so the position stays known.  Settings ([w] then
//                [k f =], saved at once): f 83 = pulses for the full 0-1023 travel, 84 = acceleration in 1000
//                pulses/s^2, 86 = flags (bit0 home switches, bit1 servo-on active LOW - HIGH unless set - bit2-4
//                reverse motor 1-3, bit5 emergency-stop input on A3) (85 is 'U', the USB page command).
//                Emergency stop (flag bit5): a normally closed contact from A3 to GND.  Open (pressed, or a broken
//                wire) for 20 ms: every motor off, the servos released, the positions count as lost - after the
//                button is released (500 ms closed), Enable Motors homes first.  The same button should cut the
//                drives' servo-on supply (or their power) by itself, so the stop doesn't depend on the board.
//                Reads: [rdq] state (bit7 = emergency stop pressed), [rdp] travel pulses, [rdg] acceleration,
//                [rdh] flags + inputs (bits 0-2 home switches open, bit3 emergency-stop input open).
//                Both builds: the beta marker (matrix corner LED and the built-in LED blink once a second).
//                The DC build is 2.1.2b1 + the beta marker.

// v2.1.2b1: the motor driver type is a setting instead of a choice made when compiling.  [kD n] (the page only,
//                with all three motors switched off, not while SimHub is sending positions or during an update):
//                0 = IBT-2 / BTS7960 (two PWM inputs: RPWM on D2/D4/D6, LPWM on D9/D10/D11, R_EN + L_EN on
//                D3/D5/D7 - what MODE2 built), 1 = PWM + direction (Cytron MD30C / MD13S / SmartDriveDuo, VNH and
//                100 A class bridges: DIR or INA on D2/D4/D6, PWM on D9/D10/D11, INB on D3/D5/D7 - what MODE1
//                built).  Saved at once (EEPROM 110 = 0xD2 valid, 111 = type); a board never told uses the
//                #define below (MODE2 = IBT-2), so an existing rig behaves exactly as before.  [rd!] flags bit1 now
//                says which type is running.  With PWM + direction a switched-off motor brakes (PWM low on a
//                sign-magnitude driver) where an IBT-2 lets it coast.  Nothing changes for SimHub or SMC3Utils.

// v2.1.1: park, a motor comes back up from wherever it rests, and the motion sensor stays found.
//                Park ([kP mask], refreshed by the page, lapses 3 s after the last one): the motors in mask may go
//                anywhere inside the SMC3 cutoff (8 counts in from it) - past their Clip window, travel limits and
//                end stops - only the cutoff switches them off, SMC3's PWMrev push is left out and the tilt limits
//                wait; the page lowers the seat evenly to its park position and switches the motors off there.  The
//                diagnostics frame's seat flags say when park mode is on (bit 5).  Coming back: Enable Motors (and
//                power-up) lets a motor that rests past an end stop creep back (also with the soft start off, at
//                60 counts/s); its end stop counts again once it is 16 counts back inside (or after 40 s), and until
//                then only a move 24 counts further out than where it started, for 25 ms, switches it off (a pot
//                glitch doesn't).  While a motor creeps back, isn't back from past an end stop yet, or the page
//                parks / unparks it, and it lags its goal by more than 16 counts, its drive may go up to PWMrev (and
//                PWMrev pushes it in from outside the Clip window once its goal is 16 counts inside), at full power.
//                The motion sensor: the time since its last packet is a signed number (a packet stamped a
//                millisecond after "now" no longer looks 49 days old and lost); Set up the sensor ([iS]) goes only
//                to a sensor the board receives and sends the output and rate again at the new baud rate; [rdj]
//                answers an "SM3I" frame for smc3_scope's Motion sensor check (the baud rate tried and found, bytes at
//                any rate, times lost, baud changes, packet types, the set-up's result).  FW_CAPS says "imuinfo1",
//                "park1", "recover1"; [rd!] still answers 21.

// v2.1: idle animations - tested on a rig as 2.1b1, nothing else changed since.  While idle (no position commands
//                for 20 s) the matrix can play one of five small games instead of the oscilloscope trace: ping pong,
//                brick breaker, missile defense, snake, meteor dodge - or a different one each time (and every
//                45 s).  They play themselves, one step per matrix frame (LED_FPS), fixed-size state, nothing
//                blocks. Chosen with LedFlags bits 2-4 ([lvf], saved at once in EEPROM 58 as before): 0 the trace,
//                1-5 a game, 6 a different one each time; bit 0 still switches the idle view on.  Older firmware
//                keeps those bits and shows the trace.  A game plays over the motor bars or the seat horizon (the
//                trace, as before, only over the bars or a horizon without a sensor). [lvf] with bit 0 shows the
//                chosen one at once, for 15 s or until a position command comes (not while SimHub is sending
//                positions). smc3_scope's LED card runs the same code in JavaScript for its preview. FW_CAPS says
//                "idleanim1"; [rd!] answers 21.  Nothing else changed.

// v2.0 changes: the board's USB connector belongs to the main chip, and the page can restart the board.  Tested on
//                a rig as 2.0b1 and 2.0b2; 2.0 also carries 1.9.7 and 1.9.8 (test builds, never released on their
//                own): the USB/WiFi chip restart and its fixes, still used when the WiFi chip has the connector.
//                The protocol for SimHub and SMC3Utils is unchanged, and every saved setting is kept (2.0 adds EEPROM
//                108-109 for the connector's owner).

// v2.0, part 2 (2.0b2): [kZ 'R'] (the page only) restarts the board, as its RESET button does: the motors are switched off
//                (brakes on), the page's connection closed, then the main chip resets (NVIC_SystemReset). The WiFi
//                chip keeps running (the main chip redoes the link handshake at boot, as after RESET); on the main
//                chip's own USB port Windows sees an unplug and a plug.  Refused while SimHub is sending positions
//                (the last one less than 10 s ago) and during a firmware update.  The double-RESET mark (part 1) is
//                cleared first, so a restart soon after power-up doesn't hand the USB connector to the WiFi chip.
//                FW_CAPS says "reboot1".

// v2.0, part 1 (2.0b1): the USB connector is the main chip's.  On the UNO R4 WiFi the connector normally goes to the
//                WiFi chip (ESP32-S3), which bridges it to the main chip's UART (SCI9) at the host's baud rate - and
//                that bridge is where the USB stall (1.9.7/1.9.8 notes), the lost bytes (1.9.6) and the boot garbage
//                came from.  The board has a USB switch the main chip controls (the Arduino core flips it for its
//                HID libraries): with USB_OWNER 1 the sketch takes the connector itself at boot (__USBStart(), the
//                core's TinyUSB CDC "SerialUSB"), so SimHub and the page talk to the main chip directly - full USB
//                speed, no baud rate, nothing in between.  WiFi is unchanged (the WiFi chip stays on its own link).
//                The port is a new COM port on the PC (product "UNO R4 WiFi", the same vendor id), once.
//                What's where:  UsbPort points at SerialUSB or Serial; every USB write goes through UsbWrite(),
//                which never blocks when nobody reads the port (the core's write() would spin for ever on a full
//                buffer).  [kO n] (the page only): 0 = the WiFi chip owns the connector (saved), 1 = the main chip
//                (saved), 2 = the WiFi chip until the next reset - for an Arduino IDE upload, which goes through
//                the WiFi chip.  Two quick RESET presses (within 3 s, longer apart than the bootloader's own
//                double-tap) do the same as [kO 2] without the page.  Saved in EEPROM 108-109 (0xC4 = valid).
//                Build flags: bit 6 = the main chip has the connector now, bit 7 = that is the saved setting.
//                The chip restart ([kE1]) is refused while SimHub is sending positions (never during a game) and is
//                pointless on the native port (the WiFi chip isn't in the USB path): the page knows from bit 6.
//                FW_CAPS says "nativeusb1".

// v1.9.8 changes (test build, part of 2.0): the chip restart of 1.9.7 left the board off WiFi until its reset button was pressed.  After the
//                chip's "+RESET" the main chip kept its side of the module link (SCI1, "Serial2") and the WiFiS3
//                library's "already begun" state, so nothing re-opened the link or redid the start-up handshake
//                ("+SOFTRESETWIFI") the chip expects after it boots; every WiFi.begin() then blocked for its 15 s
//                timeout and failed, the loop crawled (the matrix scrolled at a tenth of its speed), the page's
//                USB probes went unanswered.  Now RestartModule() closes the link (modem.end()) and clears the
//                library's begun flag, and ServiceNetwork() after a restart: waits 5 s for the chip to boot, redoes
//                the handshake first (1.5 s at most, every 2 s until it answers) and only then calls WiFi.begin();
//                when the request came over the USB cable it leaves WiFi alone for 25 s so the page can link again
//                over the cable without the board being busy (page mode makes no WiFi calls; WiFi rejoins within
//                seconds of the page leaving the cable - UsbPageEnd() retries at once).  The [rdd] frame is version
//                6: five bytes report how the last restart went (count, age, when the chip answered, WiFi tries and
//                the last result), so the page can log it.  FW_CAPS says "modreset2".  Nothing else changed.

// v1.9.7 changes (test build, part of 2.0): [kE1] (the page only - over WiFi, or over USB in page mode) restarts the board's USB/WiFi chip
//                (the ESP32-S3: its "+RESET" command over the module link).  The UNO R4 WiFi's USB output dies now
//                and then after minutes of streaming (a known board problem - the chip's USB stack; the PC's
//                commands still arrive, nothing goes back, only a replug clears it): the page sends [kE1] when the
//                cable goes quiet, the chip restarts, USB re-enumerates (as a replug) and WiFi rejoins a few seconds
//                later (ServiceNetwork retries every 4 s for a minute after a restart).  Page mode and the WiFi client
//                end at once; SimHub's USB port is gone for about two seconds.  At most once per 15 s.  FW_CAPS says
//                "modreset1".  Nothing else changed.

// v1.9.6 changes: no more lost bytes on the USB port.  On the RA4M1 the USB port (Serial, SCI9) and the motion
//                sensor's port (Serial1, SCI2) have no receive FIFO: one byte waits in the receive register while
//                the next comes in - 20 us at 500000 baud.  The 4 kHz PID interrupt (priority 6, its three
//                analogRead()s take up to ~100 us) kept the core's receive interrupt (priority 12) waiting longer
//                than that, so bytes in a burst were lost: now and then one of SimHub's position frames, and often
//                enough the page's commands over the USB cable that its page mode dropped out ("456 bytes of
//                unreadable data").  Their receive and receive-error interrupts now come before the PID interrupt
//                (SERIAL_RX_IRQ_PRIORITY 4); each takes a few microseconds.  Nothing else changed.

// v1.9.5 changes: the page can talk over the USB cable instead of WiFi, for calibration with SimHub closed.  [kU1]
//                over USB switches the USB port to "page mode" for USB_PAGE_TIMEOUT_MS (5 s); the page repeats it
//                every second, and [kU0] (or 5 s without it) ends it.  While it is on, the telemetry ("SM3T"/"SM3X")
//                and the diagnostics frame go out over USB, USB position commands are the page's (the seat hold
//                doesn't drop them, and they don't count as SimHub's), and the board makes no WiFi call at all - the
//                WiFi module's round-trips are what held up the loop now and then.  The WiFi link picks up again
//                when page mode ends.  SimHub on USB is unchanged: without [kU1] nothing is different.  The
//                diagnostics flags byte gets bit 4 (USB page mode on); [rdu] answers over USB too (the version
//                text - firmware updates themselves stay WiFi only); FW_CAPS says "usbpage1".
//                Also: loop() reads the clock again after the USB commands - one parsed a millisecond after loop() took
//                "now" made "now - LastPacketMillis" wrap, so the board ran a pass at LOW POWER (and page mode would
//                have ended at once).

// v1.9.4 changes: pot glitch filter.  A pot reading that is more than POT_JUMP_COUNTS (16) away from the last good one
//                can't be the motor moving (that would be 64000 counts/s) - the wiper lost contact for a moment.  The
//                last good reading now stands in for it, for up to POT_HOLD_MS (10 ms: 40 readings at 4 kHz, fewer with
//                a PID divider) in a row, so the PID no longer kicks the motor at every glitch.  A change that lasts longer is real (a slipped pot, a broken
//                wire) and goes through - the cutoff still trips on it, at most 10 ms later.  The glitch counter
//                (diagnostics) still counts every raw glitch, so a bad pot still shows.  POT_FILTER 0 switches it off;
//                the build flags ([rd!] and the diagnostics frame, bit 5) say whether a build has it.
//                Nothing else changed: protocol, EEPROM and settings as in 1.9.3.

// v1.9.3 changes: compiles in the Arduino IDE.  1.9.2 stopped with "sorry, unimplemented: string literal in function
//                template signature": the UNO R4 boards package compiles with GCC 7, which can't have the update
//                file's name ("/update.bin") inside a template's signature; it is a parameter now.  Nothing else
//                changed.

// v1.9.2 changes: firmware update over WiFi, from smc3_scope's Settings.  The page converts the .bin the Arduino IDE
//                exports (Sketch, Export Compiled Binary) into the UNO R4 WiFi's .ota format and serves it; the board's
//                WiFi module downloads it, checks it and flashes the board - the same way it does a USB upload - and the
//                new firmware starts with the soft start.  The motors are switched off first; it is refused while
//                SimHub is sending over USB (the WiFi module flashes the board over that same link).  Needs the WiFi
//                module's firmware 0.4.0 or newer (0.5.0 or newer for a progress bar).
//                [w hi lo] + [uP=] / [uT=] set the page's web port and the file's number, [uI=] [uJ=] the page's
//                address (optional: by default the address the page connects from), [uGO] starts, [uOK] clears a
//                finished or failed update.  "SM3U" frames report how it is going.
//                The board remembers the WiFi name and password it last joined with (EEPROM 112-210): a build that
//                still has the placeholders (or a wrong password) uses the remembered ones.
//                [rdd] frame version 5 adds the WiFi module's firmware version, the WiFi memory and the last update.

// v1.9.1 changes: soft start.  At power-up, and when a motor is switched back on (Enable Motors), each motor creeps
//                from wherever it is to where it should be - SimHub's centre at power-up - at the soft-start speed
//                (default 60 counts/s, easing in and out), instead of jumping there.  Once it has caught up it runs
//                normally.  Meanwhile:
//                * a seat that rode down past an end stop while the rig was off may come back (it is switched off
//                  only if it goes 16 counts further out, or past the SMC3 cutoff - a broken pot still trips at once);
//                * the PWMrev "drive back at full reverse duty" of the original stays off, so nothing slams;
//                * the tilt limit waits until every motor has caught up (and 1.5 s more);
//                * the board stays at full power even without position commands.
//                [k 82 '='] sets the speed (counts/s, 0 = off), saved at once in EEPROM 105-107.
//                [rdd] frame version 4 adds the soft-start speed and which motors are still creeping.

// v1.9 changes:  seat set-up, made by smc3_scope's Seat setup:
//                * level trim per motor: added to every position command, so SimHub's centre (512) is the level seat
//                  (and the seat goes level at power-up);
//                * travel limits per motor, low and high separately: position commands never go past them;
//                * end stops per motor: the motor switches off (E1-E3) if its pot gets past one anyway;
//                * tilt limits for each direction - roll right/left, front up/down - instead of one for all.
//                [w hi lo] loads a value, [k f '='] stores it in field f, [kSV] saves the set-up (so does [sav]),
//                [kRL] reloads the saved one, [kCL] clears it (until saved or restarted), [kH n] lets the page hold
//                the seat for n x 100 ms: SimHub's position commands are ignored meanwhile (the page refreshes it).
//                Motion sensor: acceleration and gyro packets are read too; [iS b] with bit6 set asks the sensor for
//                angles + gyro + acceleration.  [xe1] sends them to the page after every telemetry burst ("SM3X").
//                [rdd] frame version 3 adds the seat set-up and the sensor's acceleration, gyro and temperature.
//                SimHub and SMC3Utils see no difference, apart from the level trim and the limits doing their job.

// v1.8.1 changes: compiles in the Arduino IDE.  1.8 stopped with "'GlyphDef' does not name a type": the IDE copies
//                every function's declaration to the top of the sketch, and FindGlyph() returned a GlyphDef pointer.
//                It returns an index now.  Nothing else changed.

// v1.8 changes:  LED matrix redone: no more status dots.  After the IP address it shows live motor bars (a dot
//                blinks where a lagging motor should be), a seat horizon with the motion sensor, or nothing; a
//                slow oscilloscope trace while SimHub is idle.  Problems scroll as words, e.g. "ERROR E3 MOTOR 3
//                CUTOFF" - a motor switched off on purpose is no longer shown as an error.  Codes: E0 WiFi module,
//                E1-E3 motor cutoff, E4 tilt limit, E5 no sensor, E8 no IP address, E9 no WiFi.
//                WT901C motion sensor at run time (no recompiling): the board finds the sensor's baud rate by
//                itself, [i f t] switches it on, sets the mounting and the tilt limit, [iL?] levels it, [iS?]
//                sets the sensor to 100 Hz / 115200 baud.  Tilt limit: all motors stop (E4) if the seat tilts
//                past it.  [l v f] picks the matrix view.  These settings are saved at once (EEPROM 56-65).
//                [rdd] frame version 2 adds the sensor and matrix state.  Nothing changes for SimHub/SMC3Utils.

// v1.7 changes:  diagnostics for smc3_scope's Diagnostics page.  New read code [rdd] (WiFi only) returns one
//                "SM3D" frame: cause of the last reset, SimHub/USB command counters, longest loop() pass,
//                WiFi signal, and per motor why it is off, safety-cutoff trips (and where), pot glitches seen
//                at the full 4 kHz loop rate, pot range seen - plus a copy of EEPROM 0-63 so the page can
//                tell running settings from saved ones.  [rd!] flags gain bit1 MODE2, bit2 IMU_SERIAL1 (IMU_PORT in 1.8),
//                bit3 LED_MATRIX, bit4 WIFI_STATIC_IP.  Nothing changes for SimHub or SMC3Utils.

// v1.6 changes:  target smoothing and max speed are now settings instead of compile-time constants:
//                [f a b] sets smoothing shift a (0-8) and max speed b*100 counts/s (0 = off), [rdf] reads them,
//                [sav] stores them (EEPROM 53-55; boards without them start with the defaults below).

// v1.5 changes:  new commands [dis] (disable all motors) and [di1]/[di2]/[di3] (one motor) - a software stop
//                for the "Disable Motors" button.  The motors brake and stay off until [ena] (Enable motors).

// v1.4 changes:  position commands ([A],[B],[C]) arriving over WiFi now count as "host alive", so test signals
//                and auto-tune from smc3_scope run at full power instead of the 15 s low-power fallback;
//                WiFi commands are polled every 20 ms while the page is driving a motor (100 ms otherwise);
//                new read code [rd!] -> flags (bit0 = REVERSE_MOTOR1) and firmware version.

//----------------------------------------------------------------------------------------------------------------
//  HARDWARE / PROTOCOL OPTIONS
//----------------------------------------------------------------------------------------------------------------

// MODE1: H-bridge with PWM + two direction inputs.   MODE2: IBT-2 / BTS7960 ("43A Chinese" bridge).
// 2.1.2: only the starting value - the page sets the driver type ([kD n], saved in EEPROM) without compiling.
#define MODE2

// Uncomment to reverse the direction of Motor 1 (same meaning as the original).
//#define REVERSE_MOTOR1

// Default PWM frequencies in kHz (SMC3Utils can change these; they are stored in EEPROM).
#define DEFAULT_TIMER1_KHZ 25      // motors 1 and 2
#define DEFAULT_TIMER2_KHZ 25      // motor 3 (on the R4 it can be anything, not just 4/31)

//----------------------------------------------------------------------------------------------------------------
//  SMOOTHING / PID OPTIONS  (same meaning as SMC3_smooth.ino)
//----------------------------------------------------------------------------------------------------------------

// DEFAULTS - since 1.6 both can be changed at run time from smc3_scope ([f] command) and saved to EEPROM.
// Low-pass on the commanded position. 0 = off. Time constant ~ 2^shift PID cycles:
//   at 4 kHz (Fpid/1):  4 -> 4 ms   5 -> 8 ms   6 -> 16 ms   7 -> 32 ms   8 -> 64 ms
#define TARGET_SMOOTH_SHIFT 6

// Hard limit on how fast the commanded position may move, in SMC3 counts (0-1023) per second. 0 = off.
// 2000 = full travel in about half a second. Also gives a gentle move to centre at power-up. Steps of 100.
#define TARGET_MAX_RATE 0

// Soft start (1.9.1): after power-up and Enable Motors each motor moves to its position at this speed, in counts per
// second (0 = off: straight there, as before). smc3_scope can change it; it is saved on the board.
#define SOFT_START_RATE 60

// Extra low-pass on the derivative term (0 = off, 2-4 sensible).
#define D_FILTER_SHIFT 3

// Fixed-point scaling of the I and D terms (matches original SMC3 motor 3 / v1.x). Leave alone.
#define I_SHIFT 6
#define D_SHIFT 5

//----------------------------------------------------------------------------------------------------------------
//  LED MATRIX / IMU OPTIONS
//----------------------------------------------------------------------------------------------------------------

#define LED_MATRIX 1               // 1 = use the 12x8 matrix, 0 = off
#define LED_FPS    20              // display refresh rate from loop()
// The view (motor bars / seat horizon / quiet) and the idle trace are chosen in smc3_scope's Settings and saved
// on the board; these are the values for a board that never had them set:
#define LED_DEFAULT_VIEW  0        // 0 = motor bars, 1 = seat horizon (needs the sensor), 2 = quiet
#define LED_DEFAULT_FLAGS 3        // bit0 = oscilloscope trace while idle, bit1 = repeat the IP address every minute
#define LED_IDLE_AFTER_MS 20000    // idle = no position commands (SimHub or page) for this long
#define LED_HORIZON_DEG   10.0f    // seat horizon: degrees that move/tilt the horizon to the edge of the matrix

#define IMU_PORT 1                 // 1 = listen for a WitMotion WT901C on Serial1 (D0 RX / D1 TX), 0 = leave D0/D1 alone
#define FAN_CTRL 1                 // 2.2.0b3: 1 = run the Motion Shield's 4-pin fan (found by itself at power-up: without
                                   // the shield's pull-ups on SDA/SCL, A4/A5 are left alone), 0 = never touch A4/A5

//----------------------------------------------------------------------------------------------------------------
//  WIFI / TELEMETRY OPTIONS   <<< put your network name and password here >>>
//----------------------------------------------------------------------------------------------------------------

#define ENABLE_WIFI    1                   // 0 = no networking at all
#define WIFI_SSID      "YourNetworkName"   // 2.4 GHz network (the ESP32-S3 module has no 5 GHz)
#define WIFI_PASS      "YourPassword"
// 1.9.2: the board remembers the name and password it last joined with. Leave the placeholders above and it uses the
// remembered ones (handy for builds you install from the page); put new ones in to change network.
#define WIFI_HOSTNAME  "smc3-r4"           // shows up in your router's client list
#define TELEMETRY_PORT 4210                // TCP port smc3_scope.py connects to

#define WIFI_STATIC_IP 0                   // 1 = use the fixed address below instead of DHCP
#define WIFI_IP        192, 168, 1, 50
#define WIFI_GATEWAY   192, 168, 1, 1
#define WIFI_SUBNET    255, 255, 255, 0
#define WIFI_DNS       192, 168, 1, 1

#define TELEMETRY_SAMPLE_MS 10             // one telemetry sample every 10 ms (100 Hz)
#define TELEMETRY_SEND_MS   50             // sent as a burst of 5 samples every 50 ms (one TCP write)
#define WIFI_CONNECT_TIMEOUT_MS 15000      // how long setup() waits for the network before giving up
#define WIFI_DHCP_TIMEOUT_MS    10000      // after joining, how long to wait for the router to assign an address
#define WIFI_RETRY_MS  30000               // retry a failed/lost connection this often (only when SimHub is idle)

// The full IP address scrolls across the matrix after boot, and again every IP_SCROLL_REPEAT_MS while
// WiFi is up but no scope is connected (0 = boot only).  "E0" = WiFi module not responding, "E9" = could
// not join the network (wrong name/password, 5 GHz-only or WPA3-only network), "E8" = joined but the router
// has not assigned an address yet (keeps checking).  The same text is printed once on the USB serial
// monitor at boot if a terminal has the port open.
#define IP_SCROLL_REPEAT_MS 60000
#define MARQUEE_STEP_MS     110            // ms per column; ~8 s for a full address
#define ERROR_STEP_MS       90             // ms per column for "ERROR ..." text (1.8)

//----------------------------------------------------------------------------------------------------------------
//  INTERNALS - no need to touch
//----------------------------------------------------------------------------------------------------------------

#define PID_RATE_HZ      4000      // PROCESS_PERIOD_uS 250 in the original
#define PID_IRQ_PRIORITY 6         // lower number = higher priority; matrix refresh uses the default 12
#define SERIAL_RX_IRQ_PRIORITY 4   // 1.9.6: the serial ports' receive interrupts come first (no FIFO - see v1.9.6)
#define ADC_BITS         14
#define POS_SHIFT        (ADC_BITS - 10)   // 4 fractional bits on top of the SMC3 0-1023 scale ("Q4")
#define PWM_FRAC         POS_SHIFT         // PID output also carries 4 fractional bits
#define PWM_FULL_Q       (255 << PWM_FRAC) // = 4080, the "255" of the original in Q4
#define NUM_MOTORS       3
#define START_BYTE       '['
#define END_BYTE         ']'
#define COMMS_TIMEOUT_MS 15000     // same 15 s as the original before dropping to low power
#define POT_JUMP_COUNTS  16        // a pot reading that moves more than this in one PID cycle (1/4 ms) is a glitch:
                                   // no motor can do that (it would be 64000 counts/s), the wiper lost contact
#define POT_FILTER       1         // 1.9.4: hold the last good pot reading through a glitch (0 = off, as 1.9.3)
#define POT_HOLD_MS      10        // ... for at most this long (10 ms = 40 readings at 4 kHz; fewer with SMC3Utils'
                                   // PID divider, so it stays 10 ms)

#if TARGET_MAX_RATE > 30000
#error "TARGET_MAX_RATE must be 30000 or less"
#endif
#if POT_FILTER && (POT_HOLD_MS < 1 || POT_HOLD_MS > 60)
#error "POT_HOLD_MS must be 1-60"
#endif

//    COMMAND SET (unchanged):
//
//    [Axx],[Bxx],[Cxx]         Position for Motor 1,2,3, xx = 16-bit big-endian, 0-1023
//    [Dxx],[Exx],[Fxx]         Kp x100 for motor 1,2,3
//    [Gxx],[Hxx],[Ixx]         Ki x100
//    [Jxx],[Kxx],[Lxx]         Kd x100
//    [Mxx],[Nxx],[Oxx]         Ks (derivative sample divider)
//    [Pxy],[Qxy],[Rxy]         PWMmin (x) and PWMmax (y), 0-255
//    [Sxy],[Txy],[Uxy]         Cutoff limit (x) and input clip (y); max = 1023 - value
//    [Vxy],[Wxy],[Xxy]         Feedback dead zone (x) and PWM reverse duty (y)
//    [Zx?]                     PID process divider (Fpid/x)
//    [~xy]                     PWM freq kHz for timer1 (motors 1,2) and timer2 (motor 3)
//    [rdx]                     Read a value; x = A/B/C position, a/b/c status+PWM, D..X parameters,
//                              Y status, Z PID loop count, ~ PWM freqs.  New: $ = worst ISR time in us.
//    [mo1]/[mo2]/[mo3]/[mo0]   Monitor motor n (auto-send position + status every 20 ms) / off
//    [ena]/[en1]/[en2]/[en3]   Enable motors
//    [dis]/[di1]/[di2]/[di3]   Disable motors (brake, stay off until enabled) - new in 1.5
//    [fab]                     Smoothing shift a (0-8) and max speed b*100 counts/s - new in 1.6 ([rdf] reads)
//    [rdd]                     Diagnostics frame "SM3D" (the page only: WiFi, or USB in page mode) - new in 1.7
//    [lvf]                     Matrix view v (0 bars, 1 horizon, 2 quiet) and flags f - new in 1.8 ([rdl] reads)
//    [ift]                     Sensor flags f (bit0 on, bit1 swap roll/pitch, bit2 invert roll, bit3 invert
//                              pitch) and tilt limit t degrees (0 = off) - new in 1.8 ([rdi] reads)
//    [iL?] [iC?] [iS?] [iR?]   Sensor: level now, clear level, set to 100 Hz/115200, search baud again - 1.8
//                              [iSb]: b = WitMotion rate code, bit6 set = angles + gyro + acceleration (1.9)
//    [whl]                     Value register = h*256+l (signed) - 1.9
//    [kf=]                     Seat set-up field f = value register: f = 16*motor(0-2) + 0 trim, 1 travel low,
//                              2 travel high, 3 end stop low, 4 end stop high (pot counts); f = 64 + d: tilt
//                              limit in 0.1 degree for d = 0 roll +, 1 roll -, 2 pitch +, 3 pitch - (0 = none);
//                              f = 80 / 81: the sensor's level roll / pitch x100 (saved at once) - 1.9;
//                              f = 82: soft-start speed, counts/s, 0 = off (saved at once) - 1.9.1
//    [kSV] [kRL] [kCL] [kHn]   Seat set-up: save, reload saved, clear, page holds the seat n x 100 ms - 1.9
//    [kD n]                    Motor driver type: 0 IBT-2 / BTS7960, 1 PWM + direction (the page only, all motors
//                              off; saved at once) - 2.1.2
//    [kG1]                     Servo build: release the servos and home again (the page only, all motors off) - 2.2
//    [kb n] [kbP] [kbU] [kbS]  Park on the board: setting n = value register (n 0-2 park position, 3 speed, 4 s
//                              without motion, 5 flags, 6 motors in use); park, unpark, stop (the page only) - 2.2.0b2
//    [rdk]                     Park on the board: "SM3K" frame (the page only) - 2.2.0b2
//    [kv n]                    The Motion Shield's fan: setting n = value register (0 mode, 1 fixed %, 2 lowest
//                              running %, 3 hot limit, 4 Smart's top speed, 5-9 curve temperatures, 10-14 curve
//                              speeds; 16 try a speed for 8 s, 17 look for the chip again) (the page only) - 2.2.0b3
//    [rdv]                     The fan: "SM3V" frame (the page only) - 2.2.0b3
//    [rdq] [rdp] [rdg] [rdh]   Servo build: state, travel pulses, acceleration, flags + home inputs - 2.2
//    [kU1] / [kU0]             USB only: the page is on the USB cable for the next 5 s (repeat every second) / no
//                              longer - telemetry and [rdd] come over USB, no WiFi calls meanwhile - 1.9.5
//    [xe1] / [xe0]             Sensor acceleration + gyro after every telemetry burst on / off - 1.9
//    [uP=] [uT=] [uI=] [uJ=]   Firmware update (WiFi client only): value register = the page's web port, the
//                              file's number (http://<page>:<port>/ota/<number, 4 hex digits>.ota), the page's
//                              address bytes 1-2 / 3-4 (0 = the address the page connects from) - 1.9.2
//    [uGO] / [uOK]             Start the update / clear a finished or failed one - 1.9.2
//    [sav]                     Save parameters to EEPROM (and the seat set-up, 1.9)
//    [ver]                     Software version (replies 70 so SMC3Utils is happy)

#include <EEPROM.h>
#include "FspTimer.h"
#include "pwm.h"
#if LED_MATRIX
#include "Arduino_LED_Matrix.h"
#endif
#if ENABLE_WIFI
#include <WiFiS3.h>
#include <OTAUpdate.h>                         // 1.9.2: comes with the UNO R4 boards package (no install needed)
#endif
#if FAN_CTRL
#include <Wire.h>                               // 2.2.0b3: the fan chip and the temperature sensor (A4/A5)
#endif

//----------------------------------------------------------------------------------------------------------------
//  Pins
//----------------------------------------------------------------------------------------------------------------

const uint8_t ENApin[NUM_MOTORS]      = {2, 4, 6};
const uint8_t ENBpin[NUM_MOTORS]      = {3, 5, 7};
const uint8_t PWMpin[NUM_MOTORS]      = {9, 10, 11};
const uint8_t FeedbackPin[NUM_MOTORS] = {A0, A1, A2};

PwmOut Pwm0(9);
PwmOut Pwm1(10);
PwmOut Pwm2(11);
PwmOut *Pwm[NUM_MOTORS] = {&Pwm0, &Pwm1, &Pwm2};

FspTimer PidTimer;

#if LED_MATRIX
ArduinoLEDMatrix Matrix;
uint8_t Frame[8][12];
#endif

//----------------------------------------------------------------------------------------------------------------
//  Parameters (set over serial / EEPROM, read by the ISR).  All in SMC3 units.
//----------------------------------------------------------------------------------------------------------------

volatile int  Target[NUM_MOTORS]         = {512, 512, 512};   // raw commanded position, 0-1023
volatile long Kp_x100[NUM_MOTORS]        = {100, 420, 420};
volatile long Ki_x100[NUM_MOTORS]        = {40, 40, 40};
volatile long Kd_x100[NUM_MOTORS]        = {40, 40, 40};
volatile int  Ks[NUM_MOTORS]             = {1, 1, 1};
volatile int  PWMoffset[NUM_MOTORS]      = {50, 50, 50};      // PWMmin
volatile int  PWMmax[NUM_MOTORS]         = {100, 100, 100};
volatile int  PWMrev[NUM_MOTORS]         = {200, 200, 200};
volatile int  DeadZone[NUM_MOTORS]       = {0, 0, 0};
volatile int  CutoffLimitMin[NUM_MOTORS] = {23, 23, 23};
volatile int  CutoffLimitMax[NUM_MOTORS] = {1000, 1000, 1000};
volatile int  InputClipMin[NUM_MOTORS]   = {100, 100, 100};
volatile int  InputClipMax[NUM_MOTORS]   = {923, 923, 923};
volatile int  Disable[NUM_MOTORS]        = {1, 1, 1};
const int     LiftFactor[NUM_MOTORS]     = {0, 0, 0};         // "was 10" in the original; kept at 0

volatile int  PIDProcessDivider = 1;
volatile byte PowerScale = 7;                                 // 7 normally, 9 after comms timeout
unsigned int  Timer1FreqkHz = DEFAULT_TIMER1_KHZ;
unsigned int  Timer2FreqkHz = DEFAULT_TIMER2_KHZ;

//----------------------------------------------------------------------------------------------------------------
//  Control-loop state (owned by the ISR, read by loop())
//----------------------------------------------------------------------------------------------------------------

volatile int  Feedback_q[NUM_MOTORS] = {512 << POS_SHIFT, 512 << POS_SHIFT, 512 << POS_SHIFT};  // pot, Q4
volatile int  Goal_q[NUM_MOTORS]     = {512 << POS_SHIFT, 512 << POS_SHIFT, 512 << POS_SHIFT};  // smoothed target, Q4
volatile int  PWMout_q[NUM_MOTORS]   = {0, 0, 0};              // drive magnitude incl. PWMmin, Q4 PWM units (0..4080)
volatile int  PWMpid_q[NUM_MOTORS]   = {0, 0, 0};              // raw signed PID output before PWMmin (telemetry only)

// 2.2.1: quiet hold [n on level] - see the notes at the top.  EEPROM 212 = 0x9C "valid", 213 = on, 214 = level.
#define QH_EE          212
#define QH_MOVE_Q      (2 << POS_SHIFT)                        // the target "moves" when it leaves this window
#define QH_REST_MS     200                                     // ... and "rests" after this long inside it
#define QH_IN_Q        (1 << POS_SHIFT)                        // inner edge at least 1 count (dead zone 0)
volatile uint8_t  QuietHold  = 1;                              // 1 on (the default), 0 off (as 2.2.0)
volatile uint8_t  QuietLevel = 2;                              // 1 soft, 2 medium, 3 strong
int       QhRef_q[NUM_MOTORS]  = {0, 0, 0};                    // where the target stood when it last moved
uint16_t  QhStill[NUM_MOTORS]  = {0, 0, 0};                    // control ticks it has stood still
uint8_t   QhRest[NUM_MOTORS]   = {0, 0, 0};                    // 1 = at rest: the quiet rules apply
uint8_t   QhHeld[NUM_MOTORS]   = {0, 0, 0};                    // 1 = braked inside the two-edge dead zone
long      QhOutAcc[NUM_MOTORS] = {0, 0, 0};                    // smoothed PID output, Q4 << 8
long      QhErrAcc[NUM_MOTORS] = {0, 0, 0};                    // smoothed error (target - position), Q4 << 8

long          GoalAcc[NUM_MOTORS]    = {0, 0, 0};              // smoothing accumulators, Q4 << 8 (= Q12)
long          SlewStepQ12 = 0;                                 // max goal change per PID cycle, Q12 (0 = none)
volatile uint8_t  SmoothShift = TARGET_SMOOTH_SHIFT;           // run-time smoothing (0-8)
unsigned int      MaxRate = TARGET_MAX_RATE;                   // run-time max speed, counts/s (0 = off)

// Soft start (1.9.1): a motor that has just been switched on creeps to its target, then runs normally
unsigned int      SoftRate = SOFT_START_RATE;                  // counts/s (0 = off)
long              SoftStepQ12 = 0;                             // max goal change per PID cycle while creeping, Q12
uint16_t          SoftEaseCycles = 2400;                       // PID cycles to reach full creeping speed (0.6 s)
volatile uint8_t  SoftStart[NUM_MOTORS] = {0, 0, 0};           // 1 = still creeping towards its target
volatile uint16_t SoftTicks[NUM_MOTORS] = {0, 0, 0};           // PID cycles since it started creeping
volatile int      SoftOutQ[NUM_MOTORS]  = {0, 0, 0};           // how far past an end stop it is, Q4 (0 = inside)
long              SoftOutStepQ12 = 0;                          // 2.1.1: creeping back from outside with soft start off
#define SOFT_OUT_RATE 60                                       // ... counts/s
#define SOFT_OUT_MARGIN 24                                     // 2.1.1: counts further out than it started = going away
#define SOFT_OUT_MS 25                                         // 2.1.1: ... for this long (a glitch is shorter)
uint8_t           SoftBad[NUM_MOTORS]   = {0, 0, 0};           // 2.1.1: PID cycles in a row it was too far out (ISR)
volatile uint8_t  OutBack[NUM_MOTORS]   = {0, 0, 0};           // 2.1.1: switched on from past an end stop, not back yet
unsigned long     SoftSince[NUM_MOTORS] = {0, 0, 0};           // millis() when it started (gives up after 40 s)
#define SOFT_MAX_MS  40000UL
// 2.2.0b4: a noisy pot resting at its end stop.  Switched on less than SOFT_NEAR counts inside an end stop counts as
// coming back too (one reading there may be past it); and back means SOFT_IN_COUNTS inside for SOFT_IN_MS in a row -
// a reading SOFT_IN_RESET counts from the end stop (or past it) starts the wait again.  Before, the first reading 16
// counts inside ended the exemption and the next noisy one past the end stop switched the motor off.
#define SOFT_NEAR       24
#define SOFT_IN_COUNTS  16
#define SOFT_IN_RESET   8
#define SOFT_IN_MS      250
volatile uint16_t SoftInN[NUM_MOTORS]   = {0, 0, 0};           // 2.2.0b4: PID cycles in a row well inside (ISR)
#define SOFT_EE      105                                       // EEPROM 105 = 0xB5 "valid", 106-107 = speed

// 2.1.2: the motor driver type, a setting ([kD n]); the #define MODE1 / MODE2 above is only its starting value
#define DRV_IBT2     0                                         // IBT-2 / BTS7960: two PWM inputs + enable
#define DRV_PWMDIR   1                                         // PWM + direction pin(s): Cytron, VNH, 100 A bridges
#define DRV_EE       110                                       // EEPROM 110 = 0xD2 "valid", 111 = type
#ifdef MODE1
volatile uint8_t  DriverType = DRV_PWMDIR;
#else
volatile uint8_t  DriverType = DRV_IBT2;
#endif

//----------------------------------------------------------------------------------------------------------------
//  SERVO BUILD (2.2.0b1, SERVO_STEPDIR 1): pulse + direction servo drives, three actuators per board
//
//    Motor 1: PULSE D2, DIRECTION D3, SERVO-ON D9, home switch A0 (optional)
//    Motor 2: PULSE D4, DIRECTION D5, SERVO-ON D10, home switch A1
//    Motor 3: PULSE D6, DIRECTION D7, SERVO-ON D11, home switch A2
//    Emergency-stop contact (normally closed, optional, flag bit5): A3 to GND
//    The UNO R4's pins are rated 8 mA, less than a servo drive's optocoupler inputs want, and the AASD-15A's
//    switching inputs (servo-on) run on 12-24 V: go through a ULN2803A (8 open-collector outputs, two chips for three
//    drives) - board pin -> ULN input, ULN GND to the board's GND and the 24 V supply's 0 V, ULN COM pin left open.
//    AASD-15A CN2 (DB25): pin 3 PULS+ and pin 4 SIGN+ to the board's 5V, pin 14 PULS- and pin 5 SIGN- to a ULN
//    output each; pin 9 (COM+, 12-24 V) to +24 V through the emergency stop's contact, pin 10 (COM) to 0 V, pin 6
//    (SigIn1 = SRV-ON) to a ULN output.  A board pin HIGH = the optocoupler on, so servo-on is active HIGH (the
//    default); a board that is off or restarting leaves the ULN inputs open and the servo lets go.  Set the drive to
//    position mode, pulse + direction (Pn096 0), servo-on from SigIn1 (Pn003 0); electronic gear so 20 kHz covers
//    your top speed (Pn098 = 20 on the SFX-100's AASD-15A: 500 pulses per turn, 2400 rpm at 20 kHz).  Positive
//    pulses must lift the actuator: reverse it in the drive (Pn097) or with flag bits 2-4.
//----------------------------------------------------------------------------------------------------------------
#if SERVO_STEPDIR
#define STEP_TICK_HZ      40000                // the pulse interrupt
#define STEP_IRQ_PRIORITY 5                    // above the control interrupt (6), below serial receive (4)
#define STEP_MAX_PPS      (STEP_TICK_HZ / 2)   // a pulse is one tick high and at least one tick low
#define SERVO_EE          220                  // EEPROM 220 = 0xE5 "valid", 221-222 travel, 223-224 acceleration, 225 flags
#define SERVO_SETTLE_MS   4000UL               // servos released this long before homing at the bottom
#define SERVO_READY_MS    300UL                // after switching the servos on, before the first pulse
#define HOME_SPEED_PPS    1500                 // homing speed (15 mm/s at 100 pulses per mm)
#define HOME_DEBOUNCE     8                    // control cycles a home switch must read the same (2 ms)
#define SF_SWITCHES       1                    // ServoFlags: home switches on A0-A2 (else the bottom is home)
#define SF_SON_LOW        2                    //   servo-on is active LOW (else active HIGH: through a ULN2803A)
#define SF_DIR_INV1       4                    //   bits 2-4: reverse motor 1-3
#define SF_ESTOP          32                   //   emergency-stop contact on A3 (normally closed to GND)
#define SF_ALL            63
#define ESTOP_TRIP_MS     20UL                 // open this long: stop
#define ESTOP_CLEAR_MS    500UL                // closed this long: released
#define HS_NONE           0                    // HomeState: not homed, nothing going on
#define HS_SETTLE         1                    //   servos released, the seat sinks onto its stops
#define HS_READY          2                    //   servos on, waiting for them to be ready
#define HS_SEEK           3                    //   driving to the home switches (control interrupt)
#define HS_HOMED          4                    //   homed: positions are known
const uint8_t StepPin[NUM_MOTORS] = {2, 4, 6};
const uint8_t DirPin[NUM_MOTORS]  = {3, 5, 7};
const uint8_t SonPin[NUM_MOTORS]  = {9, 10, 11};
const uint8_t HomePin[NUM_MOTORS] = {A0, A1, A2};
const uint8_t EstopPin = A3;
bool              EstopActive = false;           // the emergency stop is (was) pressed and not released yet
unsigned long     EstopOpenSince = 0, EstopClosedSince = 0;
uint16_t          EstopCount = 0;
uint16_t          TravelPulses = 10000;        // pulses for the full 0-1023 range (100 mm at 100 pulses per mm)
uint16_t          AccelK = 500;                // acceleration, 1000 pulses/s^2
uint8_t           ServoFlags = 0;
volatile int32_t  StepPos[NUM_MOTORS]  = {0, 0, 0};     // pulses sent, 0 = home (the bottom)
volatile int32_t  StepVel[NUM_MOTORS]  = {0, 0, 0};     // pulses per tick in Q16, signed - written by the control ISR
uint32_t          StepAcc[NUM_MOTORS]  = {0, 0, 0};     // (the pulse ISR's own)
uint8_t           StepHigh[NUM_MOTORS] = {0, 0, 0};
int8_t            StepDirNow[NUM_MOTORS] = {0, 0, 0};   // the direction output: +1 up, -1 down, 0 not set yet
uint8_t           DirWait[NUM_MOTORS]  = {0, 0, 0};     // ticks to wait after the direction changes
int32_t           SrvVel[NUM_MOTORS]   = {0, 0, 0};     // planned speed, pulses/s (control ISR)
volatile uint8_t  HomeState = HS_NONE;
volatile uint8_t  HomeWant = 0;                          // motors to switch on once homed (bits 0-2)
volatile uint8_t  HomeFault = 0;                         // motors whose homing failed (bits 0-2)
volatile uint8_t  SeekPhase[NUM_MOTORS] = {0, 0, 0};    // 0 done, 1 up off the switch, 2 down to the switch
volatile int32_t  SeekFrom[NUM_MOTORS]  = {0, 0, 0};
uint8_t           SeekSame[NUM_MOTORS]  = {0, 0, 0};    // debounce
unsigned long     HomeSince = 0;
bool              ServoOnNow = false;
volatile uint16_t *StepPortSet[NUM_MOTORS], *StepPortClr[NUM_MOTORS], *DirPortSet[NUM_MOTORS], *DirPortClr[NUM_MOTORS];
uint16_t          StepMask[NUM_MOTORS], DirMask[NUM_MOTORS];
#endif

long          PidCumError[NUM_MOTORS]      = {0, 0, 0};
long          PidIntegralLimit[NUM_MOTORS] = {0, 0, 0};
int           PidLastPosition[NUM_MOTORS]  = {0, 0, 0};
long          PidDTerm_x100[NUM_MOTORS]    = {0, 0, 0};
int           PidKdFilterCount[NUM_MOTORS] = {0, 0, 0};

volatile uint32_t PwmPeriodTicks[NUM_MOTORS] = {1, 1, 1};     // timer ticks per PWM period (resolution)
volatile bool     PwmHold = false;                             // set while a PWM timer is being reconfigured
int               PIDProcessCounter = 0;
volatile unsigned long LoopCount = 0;                          // PID updates done (for [rdZ])
unsigned long     LastCount = 0;
volatile uint32_t IsrCyclesMax = 0;                            // worst-case ISR length in CPU cycles

//----------------------------------------------------------------------------------------------------------------
//  Diagnostics (1.7) - read by smc3_scope with [rdd]
//----------------------------------------------------------------------------------------------------------------

#define DIS_ON      0                                          // DisableReason values
#define DIS_CUTOFF  1                                          // pot went past the safety cutoff (Max limit)
#define DIS_COMMAND 2                                          // [dis]/[di1-3] - Disable Motors or unused motor
#define DIS_BOOT    3                                          // not enabled yet after power-up
#define DIS_TILT    4                                          // 1.8: the seat tilted past the tilt limit
#define DIS_UPDATE  5                                          // 1.9.2: switched off for a firmware update
#define DIS_HOME    6                                          // 2.2: servo build - homing failed (no home switch)
#define DIS_HOMING  7                                          // 2.2: servo build - homing (released / seeking)
#define DIS_ESTOP   8                                          // 2.2: servo build - the emergency-stop input opened
#define DIS_PARKED  9                                          // 2.2.0b2: parked by the board (the game stopped, the button)

volatile uint8_t  DisableReason[NUM_MOTORS] = {DIS_BOOT, DIS_BOOT, DIS_BOOT};
volatile uint16_t CutoffTrips[NUM_MOTORS]   = {0, 0, 0};       // since power-up
volatile int16_t  CutoffAtFb[NUM_MOTORS]    = {-1, -1, -1};    // pot reading (0-1023) when the cutoff last tripped
volatile uint16_t PotJumps[NUM_MOTORS]      = {0, 0, 0};       // glitches (> POT_JUMP_COUNTS in one cycle) since power-up
volatile uint16_t PotJumpMax_q[NUM_MOTORS]  = {0, 0, 0};       // biggest cycle-to-cycle change since the last [rdd], Q4
volatile int      FbMin_q[NUM_MOTORS]       = {16383, 16383, 16383};   // pot range seen since the last [rdd], Q4
volatile int      FbRaw_q[NUM_MOTORS]       = {512 << POS_SHIFT, 512 << POS_SHIFT, 512 << POS_SHIFT};  // last raw read
volatile uint8_t  FbHeld[NUM_MOTORS]        = {0, 0, 0};       // 1.9.4: readings in a row held back as glitches
volatile int      FbMax_q[NUM_MOTORS]       = {0, 0, 0};

uint8_t       ResetFlags[3] = {0, 0, 0};                       // RSTSR0, RSTSR1, RSTSR2 as found at boot
uint8_t       ResetCwsfOk = 0;                                 // 1 = the cold/warm-start flag could be set
uint32_t      UsbFramesOk = 0;                                 // complete [xyz] commands from USB (SimHub, SMC3Utils)
uint32_t      UsbTargetFrames = 0;                             // ... of which position commands [A]/[B]/[C]
uint32_t      UsbBadBytes = 0;                                 // bytes thrown away while looking for a valid command
uint32_t      TcpFramesOk = 0;                                 // commands from smc3_scope over WiFi
unsigned long LastUsbPacketMillis = 0;
unsigned long LastUsbTargetMillis = 0;
uint32_t      LoopMaxUs = 0;                                   // longest loop() pass since the last [rdd]

//----------------------------------------------------------------------------------------------------------------
//  Serial / monitor state (loop() only)
//----------------------------------------------------------------------------------------------------------------

unsigned int RxByte = 0;
int          BufferEnd = -1;
unsigned int RxBuffer[5] = {0};
byte         errorcount = 0;
int          SerialFeedbackEnabled = 0;
unsigned long LastPacketMillis = 0;
unsigned long LastMonitorMillis = 0;
uint8_t      ReplyTarget = 0;                 // 0 = reply over USB, 1 = reply to the TCP client
bool         UsbPage = false;                 // 1.9.5: the page is on the USB cable ([kU1]): telemetry there, no WiFi
unsigned long UsbPageMillis = 0;              // ... last [kU1]
uint32_t     UsbPageStarts = 0;               // ... how often it was switched on (test / diagnostics)
bool          ModuleRestartReq = false;        // 1.9.7: [kE1] asked for the USB/WiFi chip to restart (done in loop())
unsigned long ModuleRestartAt = 0;             // when it last did (0 = never)
bool          BootModuleReset = false;        // 2.2.2: setup() restarted the WiFi chip (a warm start) - joining
uint16_t      ModuleRestarts = 0;
bool          ModuleRestartUsb = false;        // 1.9.8: the request came over the USB cable (that link comes back first)
uint8_t       ModemBackTenths = 0;             // 1.9.8: 0.1 s after the restart when the chip answered again (0 = not yet)
uint8_t       ModuleWifiTries = 0;             // 1.9.8: WiFi.begin() calls since the restart (for the report)
uint8_t       ModuleWifiLast = 0;              // 1.9.8: 0 none yet, 1 joined, 2 failed, 3 no module, 4 chip silent
#define MODULE_BOOT_MS      5000               // 1.9.8: the chip is booting - nothing on the link before this
#define MODULE_USB_FIRST_MS 25000              // 1.9.8: after a request over USB, WiFi waits this long for the cable

//----------------------------------------------------------------------------------------------------------------
//  2.0: who has the USB connector - the main chip (native CDC, "SerialUSB") or the WiFi chip (its bridge to SCI9)
//----------------------------------------------------------------------------------------------------------------
#ifndef USB_OWNER
#define USB_OWNER 1                            // default for a board without the setting: 1 = the main chip
#endif
#define USB_EE          108                    // EEPROM 108 = 0xC4 "valid", 109 = owner (0 WiFi chip, 1 main chip)
#define USB_DT_MS       3000                   // two resets this close together: the WiFi chip keeps the connector
#define USB_DT_MAGIC1   0x5C
#define USB_DT_MAGIC2   0xA3
bool          RebootReq = false;               // 2.0: [kZ 'R'] - restart the board (done in loop())
uint8_t       UsbOwner = USB_OWNER;            // the saved setting
bool          UsbNative = false;               // the main chip has the connector right now
bool          UsbTempEsp = false;              // the WiFi chip has it until the next reset ([kO 2] / double reset)
bool          UsbNativeStarted = false;        // __USBStart() done (once per boot)
bool          UsbHostSlow = false;             // the last write found the port full: don't wait for it again
unsigned long UsbDoubleResetAt = 0;            // the double-reset mark is cleared USB_DT_MS after boot
arduino::HardwareSerial *UsbPort = &Serial;    // where SimHub and the page are
void __USBStart();                             // the core: start TinyUSB (and flip the switch to the main chip)
void configure_usb_mux();                      // the variant: the switch alone
#define USB_PAGE_TIMEOUT_MS 5000              // page mode ends this long after the last [kU1]

//----------------------------------------------------------------------------------------------------------------
//  Network state (loop() only)
//----------------------------------------------------------------------------------------------------------------

#if ENABLE_WIFI
WiFiServer    TcpServer(TELEMETRY_PORT);
WiFiClient    TcpClient;
bool          WifiUp = false;
bool          ClientUp = false;
char          WifiText[20] = "E9";             // IP address as text, or an E-code, for the display and the banner
unsigned long WifiLastAttempt = 0;
unsigned long LastIpScroll = 0;
bool          PendingIpScroll = false;         // scroll the address once (it arrived late, or WiFi came back)
unsigned long NetLastSample = 0, NetLastSend = 0, NetLastPoll = 0, NetLastCheck = 0, NetLastAccept = 0;
int           TcpBufferEnd = -1;
unsigned int  TcpRxBuffer[5] = {0};

#define TEL_SAMPLE_BYTES   38
#define TEL_MAX_SAMPLES    (TELEMETRY_SEND_MS / TELEMETRY_SAMPLE_MS + 1)
#define TEL_EXTRA_BYTES    18                  // 1.9: "SM3X" payload (sensor acceleration + gyro)
uint8_t       TelBuf[6 + TEL_MAX_SAMPLES * TEL_SAMPLE_BYTES + 6 + TEL_EXTRA_BYTES];
uint8_t       TelCount = 0;
bool          TelExtras = false;               // [xe1]: the page wants "SM3X" frames (off for every new client)

// 1.9.2: WiFi memory - the name and password the board last joined with.  EEPROM 112 = 0xC7 "valid", 113 = length of
// the name, 114-145 the name, 146 = length of the password, 147-210 the password.
#define WIFI_EE        112
#define WIFI_EE_PASS   146
char          WifiMemSsid[33] = "";
char          WifiMemPass[65] = "";
bool          WifiMem = false;                 // EEPROM holds a name and password
uint8_t       WifiFrom = 0;                    // joined with 0 = the sketch's name and password, 1 = the remembered ones
uint32_t      WifiFw = 0;                      // the WiFi module's firmware, 0xMMmmpp (0 = unknown)

// 1.9.2: firmware update over WiFi
#define OTA_IDLE         0
#define OTA_PREP         1                     // motors braking
#define OTA_BEGIN        2                     // asking the WiFi module to fetch the file
#define OTA_DOWNLOAD     3
#define OTA_VERIFY       4                     // the WiFi module checks the file
#define OTA_FLASH        5                     // the WiFi module programs the board (this firmware stops here)
#define OTA_FAILED       6
#define OTA_FILE         "/update.bin"         // on the WiFi module's own storage
#define OTA_ERR_SIMHUB   -100                  // SimHub (or SMC3Utils) is sending over USB
#define OTA_ERR_OLDWIFI  -101                  // WiFi module firmware older than 0.4.0
#define OTA_ERR_NOURL    -102                  // the page didn't say where the file is
#define OTA_ERR_STALLED  -103                  // the download stopped moving
#define OTA_ERR_FLASH    -104                  // the WiFi module could not program the board
#define OTA_NO_PROGRESS  -1000                 // this boards package has no non-blocking download (before 1.3.0)
OTAUpdate     Ota;
uint8_t       OtaState = OTA_IDLE;
int16_t       OtaCode = 0;                     // 0 = fine, < 0 = why it stopped (OTA_ERR_... or the WiFi module's code)
uint32_t      OtaDone = 0, OtaTotal = 0;       // bytes downloaded / size of the file
bool          OtaProgress = false;             // the download reports its progress
uint16_t      OtaPort = 0, OtaToken = 0;       // [uP=] [uT=]
uint16_t      OtaIpHi = 0, OtaIpLo = 0;        // [uI=] [uJ=] (0 = the address the page connects from)
char          OtaUrl[64] = "";
unsigned long OtaSince = 0, OtaLastPoll = 0, OtaLastMove = 0, OtaLastFrame = 0;
bool          OtaFrameDue = false;             // send an "SM3U" frame with the next network service
#endif

static inline bool UpdateRunning()             // 1.9.2: a firmware update is under way (the motors stay off)
{
#if ENABLE_WIFI
    return OtaState >= OTA_PREP && OtaState <= OTA_FLASH;
#else
    return false;
#endif
}

int8_t UpdateShow()                            // 1.9.2, for the matrix: -1 no update, 0-100 downloaded %, 101 installing
{
#if ENABLE_WIFI
    if (!UpdateRunning()) { return -1; }
    if (OtaState >= OTA_VERIFY) { return 101; }
    if (OtaState == OTA_DOWNLOAD && OtaTotal > 0 && OtaProgress)
    {
        uint32_t pct = (OtaDone >= OtaTotal) ? 100UL : (OtaDone * 100UL) / OtaTotal;
        return (int8_t)pct;
    }
    return 0;
#else
    return -1;
#endif
}

static inline bool UpdateFailed()              // 1.9.2: the last update failed (the matrix says so until it is cleared)
{
#if ENABLE_WIFI
    return OtaState == OTA_FAILED;
#else
    return false;
#endif
}

//----------------------------------------------------------------------------------------------------------------
//  Motion sensor (WT901C) and LED matrix settings - 1.8.  Saved at once in EEPROM 56-65 (56 = 0xA6 "valid").
//----------------------------------------------------------------------------------------------------------------

uint8_t       SensorFlags  = 0;               // bit0 sensor fitted (on), bit1 swap roll/pitch, bit2 invert roll, bit3 invert pitch
uint8_t       TiltLimitDeg = 0;               // 1.8's single tilt limit, still answered by [rdi]: the tightest of the four below
int16_t       LevelRoll_x100 = 0, LevelPitch_x100 = 0;   // "Level now": raw sensor angles that count as level
uint8_t       LedView  = LED_DEFAULT_VIEW;
uint8_t       LedFlags = LED_DEFAULT_FLAGS;
bool          IdleShowing = false;             // 2.1: the idle animation is on the matrix now
unsigned long IdlePreviewFrom = 0;            // 2.1: [l] chose an animation: shown at once for a while
unsigned long IdlePreviewUntil = 0;

float         ImuRawRoll = 0, ImuRawPitch = 0, ImuYaw = 0;    // as the sensor sends them, degrees
float         SeatRoll = 0, SeatPitch = 0;                     // levelled and turned the way the sensor is mounted
unsigned long ImuLastMillis = 0;              // last angle packet
unsigned long ImuLastValid  = 0;              // last packet of any kind with a good checksum
uint32_t      ImuPackets = 0;                 // good packets since power-up
uint16_t      ImuBadSums = 0;                 // packets with a bad checksum since power-up
uint16_t      ImuAngleCount = 0, ImuRateHz = 0;   // angle packets this second / last second
unsigned long ImuRateSince = 0;
uint8_t       ImuBaudIdx = 0;                 // index into ImuBauds[]
unsigned long ImuBaudSince = 0;               // when that baud rate was set
unsigned long ImuScanUntil = 0;               // keep looking for the sensor until then even if it is not switched on
// 2.1.1: what the sensor link did - for smc3_scope's Motion sensor check ([rdj], "SM3I")
uint32_t      ImuRxBytes = 0;                 // bytes that arrived on D0 since power-up, at any baud rate
uint16_t      ImuLockLosses = 0;              // times the board lost a sensor it had found (it then looks again)
uint16_t      ImuScanSteps = 0;               // baud rate changes while looking
uint16_t      ImuTypesSeen = 0;               // packet types with a good checksum since the last [rdj] (bit n = 0x50 + n)
uint8_t       ImuLockedIdx = 255;             // the baud rate it last found the sensor at (255 = not yet)
unsigned long ImuLockedSince = 0;             // when it found it (0 = not found now)
uint8_t       ImuSetupState = 0;              // [iS]: 0 never, 1 sending, 2 refused (sensor not found), 3 sent
uint8_t       TiltHits = 0;
uint16_t      TiltTrips = 0;
unsigned long TiltGraceUntil = 0;             // no tilt check for a moment after the motors are enabled
unsigned long LastPosMillis = 0;              // last position command from SimHub or the page (idle trace)

// 1.9: acceleration and gyro from the sensor (raw: acceleration / 32768 * 16 g, gyro / 32768 * 2000 deg/s)
int16_t       ImuAcc[3]  = {0, 0, 0};
int16_t       ImuGyro[3] = {0, 0, 0};
int16_t       ImuTemp_x100 = 0;
unsigned long ImuAccMillis = 0, ImuGyroMillis = 0;
uint16_t      ImuAccCount = 0, ImuGyroCount = 0, ImuAccHz = 0, ImuGyroHz = 0;
uint16_t      AccPeak_mg = 0;                 // biggest |acceleration| - 1 g since the last telemetry burst
uint8_t       AccBurstN = 0;                  // acceleration packets since the last telemetry burst

//----------------------------------------------------------------------------------------------------------------
//  Seat set-up - 1.9.  Made by smc3_scope's Seat setup; saved with [kSV] or [sav] in EEPROM 66-104 (66 = 0xB9).
//----------------------------------------------------------------------------------------------------------------

int16_t       Trim[NUM_MOTORS]     = {0, 0, 0};          // level trim, added to every position command (counts)
int16_t       TravelLo[NUM_MOTORS] = {0, 0, 0};          // position commands never go below / above (pot counts)
int16_t       TravelHi[NUM_MOTORS] = {1023, 1023, 1023};
int16_t       EndLo[NUM_MOTORS]    = {0, 0, 0};          // the motor switches off if its pot gets past these
int16_t       EndHi[NUM_MOTORS]    = {1023, 1023, 1023};
int16_t       TiltLim_x10[4]       = {0, 0, 0, 0};       // 0.1 deg: roll + (right side down), roll - (left side down),
                                                         // pitch + (front up), pitch - (front down); 0 = no limit
volatile int  TargetLo[NUM_MOTORS] = {100, 100, 100};    // in force: the SMC3 clip and the travel limits together
volatile int  TargetHi[NUM_MOTORS] = {923, 923, 923};
volatile int  CutLo[NUM_MOTORS]    = {23, 23, 23};       // in force: the SMC3 cutoff and the end stops together (ISR)
volatile int  CutHi[NUM_MOTORS]    = {1000, 1000, 1000};
int16_t       ValueReg = 0;                              // [w hi lo]
volatile uint8_t ParkMask = 0;                           // 2.1.1 [kP mask]: motors the page may take past their limits
unsigned long ParkUntil = 0;                             // ... until then (refreshed by the page)
#define PARK_MARGIN 8                                    // park targets stay this far inside the SMC3 cutoff
bool          PageHold = false;                          // [kH n]: SimHub's position commands wait ...
unsigned long PageHoldUntil = 0;                         // ... until then
uint32_t      UsbHeldFrames = 0;                         // ... and how many were ignored

//----------------------------------------------------------------------------------------------------------------
//  2.2.0b2: park on the board - when the game stops sending motion, from a push button on D8, or from the page.
//  Settings ([w value] then [kb n], the page only, saved at once): EEPROM 230 = 0xBA valid, 231-236 park positions
//  (3 x int16, pot counts), 237-238 speed (counts/s), 239-240 park on its own after this many seconds (0 = off),
//  241 flags (bit0 button on D8, bit1 its light on D12), 242 motors in use (bits 0-2), 243 park positions set.
//----------------------------------------------------------------------------------------------------------------
#define BP_EE          230
#define BP_RUN         0                                 // BpState: SimHub (or the page) has the seat
#define BP_PARKING     1                                 //   gliding down to the park position (the board's ramp)
#define BP_PARKED      2                                 //   parked: the motors are off
#define BP_UNPARKING   3                                 //   rising back evenly
#define BP_WHY_AUTO    1                                 // BpWhy: the game stopped sending motion
#define BP_WHY_BUTTON  2                                 //   the park button
#define BP_WHY_PAGE    3                                 //   the page ([kb 'P'] / [kb 'U'])
#define BP_WHY_ENABLE  4                                 //   Enable Motors ([ena]) while parked
#define BP_WHY_BOOT    5                                 //   power-up with "park on its own" on: it starts parked
#define BP_WHY_STOP    6                                 //   stopped on the way (button, [kb 'S'], [dis]): off where it is
#define BPF_BUTTON     1                                 // BpFlags: a push button from D8 to GND
#define BPF_LED        2                                 //   its light (or any LED, through 470 ohm) from D12 to GND
#define BPE_TRIP       1                                 // BpFault: a motor switched off on the way (cutoff, tilt)
#define BPE_SHORT      2                                 //   a motor stopped more than 15 counts short (against its stop)
#define BPE_UP         4                                 //   unparking: a motor couldn't get back up - parked again
#define BP_BUTTON_PIN  8
#define BP_LED_PIN     12
#define BP_STILL       3                                 // counts: a position this close to the last one is no motion
#define BP_TOL         6                                 // counts: there
#define BP_STALL_MS    800UL                             // not moving (2 counts) this long short of it: against its stop
#define BP_WAIT_MS     6000UL                            // at most this long after the ramp, parking
#define BP_UPWAIT_MS   4000UL                            //   ... unparking
#define BP_UP_TOL      20                                // counts: back up
#define BP_BTN_MS      150UL                             // the button must read the same this long (a noise spike is shorter)
#define BP_LIVE_MS     2000UL                            // SimHub sent a position this recently: it is live
bool          BpValid = false;                           // settings saved (and the park positions of the motors in use)
int16_t       BpPos[NUM_MOTORS] = {512, 512, 512};       // park positions, pot counts
uint16_t      BpSpeed = 60;                              // counts/s for the motor with the furthest to go
uint16_t      BpAutoSec = 0;                             // park on its own after this many seconds without motion (0 = off)
uint8_t       BpFlags = 0;
uint8_t       BpUse = 7;                                 // the motors in use
uint8_t       BpPosSet = 0;                              // the park positions the page has sent (bits 0-2)
volatile uint8_t BpState = BP_RUN;                       // read by SetTarget() (loop() only, like everything here)
uint8_t       BpWhy = 0, BpFault = 0, BpMask = 0, BpRefuse = 0;
int16_t       BpFrom[NUM_MOTORS] = {0, 0, 0}, BpTo[NUM_MOTORS] = {0, 0, 0};
bool          BpToLive = false;                          // unparking: to SimHub's live position (else the centre)
unsigned long BpT0 = 0, BpDur = 0, BpSince = 0, BpRampEnd = 0, BpLastStep = 0;
int16_t       BpStallRef[NUM_MOTORS] = {0, 0, 0};
unsigned long BpStallSince[NUM_MOTORS] = {0, 0, 0};
int           CmdTarget[NUM_MOTORS] = {512, 512, 512};   // what the position commands ask for (Target while parked waits)
int16_t       BpRefT[NUM_MOTORS] = {512, 512, 512};      // motion: the last position that moved more than BP_STILL
unsigned long BpMoveMillis = 0;                          // ... when (any source) - the "park on its own" clock
unsigned long BpLastSh[NUM_MOTORS] = {0, 0, 0};          // SimHub's last position for each motor (a gap: a new start)
uint8_t       BpUnparkReq = 0;                           // SimHub moved while parked on its own: rise (done in loop())
uint16_t      BpParks = 0, BpUnparks = 0, BpPresses = 0;
bool          BpBtnRaw = false, BpBtnArmed = false, BpBtnDown = false;
unsigned long BpBtnSince = 0, BpLedFastUntil = 0;
bool          BpLedOn = false;

#if IMU_PORT
const uint32_t ImuBauds[] = {9600, 115200, 230400, 57600, 38400, 19200, 4800};
#define IMU_NBAUDS 7
#define IMU_FAST_BAUD_IDX 1                   // 115200
uint8_t       ImuCmd[12][5];                  // sensor set-up commands waiting to be sent, 120 ms apart
uint8_t       ImuCmdN = 0, ImuCmdPos = 0;
int8_t        ImuCmdBaudSwitchAt = -1;        // switch our own baud rate before sending this command
unsigned long ImuCmdLast = 0;
#endif

static inline bool SensorFresh() { return ImuLastMillis != 0 && (millis() - ImuLastMillis) < 500; }

//****************************************************************************************************************
//    Small helpers
//****************************************************************************************************************

static inline int StatusByte()
{
    return PIDProcessDivider * 16 + Disable[0] + (Disable[1] * 2) + (Disable[2] * 4);
}

// How this firmware was built - reported by [rd!] (bit0 since 1.4, the rest since 1.7)
static inline int BuildFlags()
{
    int flags = 0;
#ifdef REVERSE_MOTOR1
    flags |= 1;
#endif
#if !SERVO_STEPDIR
    if (DriverType == DRV_IBT2) { flags |= 2; }   // IBT-2 / BTS7960 wiring (else PWM + direction) - 2.1.2: the setting
#endif
#if IMU_PORT
    flags |= 4;                                // listens for the motion sensor on Serial1
#endif
#if LED_MATRIX
    flags |= 8;
#endif
#if ENABLE_WIFI && WIFI_STATIC_IP
    flags |= 16;
#endif
#if POT_FILTER
    flags |= 32;                               // 1.9.4: pot glitch filter
#endif
    if (UsbNative) { flags |= 64; }           // 2.0: the main chip has the USB connector now
    if (UsbOwner == 1) { flags |= 128; }       // 2.0: ...and that is the saved setting
    return flags;
}

static inline uint32_t CycleCount()
{
#ifdef DWT
    return DWT->CYCCNT;
#else
    return 0;
#endif
}

//****************************************************************************************************************
//    PWM output.  q is in Q4 PWM units (0..4080).  Scaled to the timer period so every timer tick is usable.
//****************************************************************************************************************

static inline void SetPwmQ(uint8_t m, int q)
{
#if SERVO_STEPDIR
    (void)m; (void)q; return;                  // 2.2: the servo build has no PWM outputs (D9-D11 are servo-on)
#endif
    if (PwmHold) { return; }
    if (q < 0) { q = 0; }
    else if (q > PWM_FULL_Q) { q = PWM_FULL_Q; }
    uint32_t ticks = ((uint32_t)q * PwmPeriodTicks[m]) / PWM_FULL_Q;
    Pwm[m]->pulseWidth_raw((int)ticks);
}

void ConfigurePwm(uint8_t m, float freqHz)
{
    PwmHold = true;
    Pwm[m]->end();
    Pwm[m]->begin(freqHz, 0.0f);
    PwmPeriodTicks[m] = Pwm[m]->get_timer()->get_period_raw();
    if (PwmPeriodTicks[m] < 1) { PwmPeriodTicks[m] = 1; }
    PwmHold = false;
}

void ApplyPwmFrequencies()
{
#if SERVO_STEPDIR
    return;                                    // 2.2: no PWM outputs in the servo build
#endif
    ConfigurePwm(0, (float)Timer1FreqkHz * 1000.0f);
    ConfigurePwm(1, (float)Timer1FreqkHz * 1000.0f);
    ConfigurePwm(2, (float)Timer2FreqkHz * 1000.0f);
}

//****************************************************************************************************************
//    Derived constants (called after EEPROM read and whenever Ki or the divider change over serial)
//****************************************************************************************************************

void UpdateSmoothingRate()
{
    // counts/s -> Q12 counts per PID cycle: rate * 4096 / PID_RATE_HZ * divider
    long q = ((long)MaxRate * 4096L / PID_RATE_HZ) * PIDProcessDivider;
    if (MaxRate > 0 && q < 1) { q = 1; }
    SlewStepQ12 = q;
    q = ((long)SoftRate * 4096L / PID_RATE_HZ) * PIDProcessDivider;    // 1.9.1: soft start
    if (SoftRate > 0 && q < 1) { q = 1; }
    SoftStepQ12 = q;
    q = ((long)SOFT_OUT_RATE * 4096L / PID_RATE_HZ) * PIDProcessDivider;   // 2.1.1: from outside, soft start off
    SoftOutStepQ12 = q < 1 ? 1 : q;
    long e = (long)PID_RATE_HZ * 6 / 10 / (PIDProcessDivider > 0 ? PIDProcessDivider : 1);
    SoftEaseCycles = (uint16_t)(e < 1 ? 1 : (e > 60000 ? 60000 : e));
}

static inline bool Creeping(uint8_t m)          // 2.1.1: creeping to its target, or not back from past an end stop yet
{
    return (SoftStart[m] || OutBack[m]) && Disable[m] == 0;
}

bool AnySoftStart()                             // 1.9.1: is any switched-on motor still creeping to its target?
{
    for (uint8_t m = 0; m < NUM_MOTORS; m++) { if (Creeping(m)) { return true; } }
    return false;
}

void UpdatePIDLimits()
{
    // Clamp the integral so the I term alone can never exceed full PWM:  Ki * CumError >> I_SHIFT >> 7 <= PWM_FULL_Q
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        PidIntegralLimit[m] = (Ki_x100[m] > 0) ? (((long)PWM_FULL_Q) << (I_SHIFT + 7)) / Ki_x100[m] : 0;
    }
}

//****************************************************************************************************************
//    Motor enable / disable
//****************************************************************************************************************

void DisableMotor(uint8_t m)          // brakes on; may be called from the ISR
{
    Disable[m] = 1;
#if SERVO_STEPDIR
    StepVel[m] = 0;                    // 2.2: the pulses stop; the drive holds the actuator where it is
    HomeWant &= (uint8_t)~(1 << m);    // (and it stays off after homing)
#else
    digitalWrite(ENApin[m], LOW);
    digitalWrite(ENBpin[m], LOW);
    SetPwmQ(m, 0);
#endif
}

void SoftStartFrom(uint8_t m)        // 1.9.1: creep from where the motor is now to its target (loop() only)
{
    // No interrupt lock needed: once SoftStart is set the ISR only lets the goal creep, so whatever it does between
    // these lines is overwritten (GoalAcc is one 32-bit store) or is a step of a fraction of a count.
    int fb = Feedback_q[m];
    int lo = CutLo[m] << POS_SHIFT, hi = CutHi[m] << POS_SHIFT;
    int out = (fb < lo) ? (lo - fb) : ((fb > hi) ? (fb - hi) : 0);
    bool near = fb < lo + (SOFT_NEAR << POS_SHIFT) || fb > hi - (SOFT_NEAR << POS_SHIFT);   // 2.2.0b4: or just inside
    SoftOutQ[m] = out > 0 ? out : (near ? 1 : 0);
    OutBack[m] = SoftOutQ[m] > 0 ? 1 : 0;        // 2.1.1: the end-stop exemption, apart from the creep
    SoftInN[m] = 0;
    SoftBad[m] = 0;
    SoftTicks[m] = 0;
    SoftStart[m] = 1;
    GoalAcc[m] = (long)fb << 8;                  // Q4 -> Q12: the goal starts exactly where the motor is
    Goal_q[m] = fb;
    PidCumError[m] = 0;                          // nothing wound up while it was off
    PidLastPosition[m] = fb;
    PidDTerm_x100[m] = 0;
    SoftSince[m] = millis();
}

#if SERVO_STEPDIR
void ServoHomeStart(bool release);
#endif

void EnableMotor(uint8_t m)           // loop() only
{
    if (UpdateRunning()) { return; }   // 1.9.2: not during a firmware update
#if SERVO_STEPDIR
    if (EstopActive) { DisableReason[m] = DIS_ESTOP; return; }   // 2.2: release the emergency stop first
    if (HomeState != HS_HOMED)         // 2.2: positions unknown - home first, then switch it on
    {
        HomeWant |= (uint8_t)(1 << m);
        DisableReason[m] = DIS_HOMING;
        if (HomeState == HS_NONE) { ServoHomeStart(true); }
        return;
    }
    if (HomeFault & (1 << m)) { DisableReason[m] = DIS_HOME; return; }   // no home switch found: home again first
    Feedback_q[m] = (int)(StepPos[m] * (1023 << POS_SHIFT) / (int32_t)TravelPulses);
    SrvVel[m] = 0;
    TiltGraceUntil = millis() + 1500;
    if (Disable[m] != 0)
    {
        SoftStartFrom(m);              // always creeps from where it is to its target
        OutBack[m] = 0;                // (no end-stop exemption: the servo build has no pots and no end stops)
        SoftOutQ[m] = 0;
    }
    DisableReason[m] = DIS_ON;
    Disable[m] = 0;
    return;
#endif
    TiltGraceUntil = millis() + 1500;  // let the seat come back inside the tilt limit first
    // 1.9.1: no jump - it creeps to its target.  2.1.1: from outside its end stops always, also with the soft start
    // off (a corner that sank while the motors were off comes back slowly instead of being switched off again)
    // 2.2.0b4: also from just inside an end stop (less than SOFT_NEAR counts): with a noisy pot the next reading may
    // be past it
    int fbe = Feedback_q[m];
    bool outside = fbe > ((CutHi[m] - SOFT_NEAR) << POS_SHIFT) || fbe < ((CutLo[m] + SOFT_NEAR) << POS_SHIFT);
    if (Disable[m] != 0)
    {
        if (SoftRate > 0 || outside) { SoftStartFrom(m); }
        else { OutBack[m] = 0; SoftOutQ[m] = 0; }   // 2.1.1: nothing left over from an earlier time
    }
    DisableReason[m] = DIS_ON;
    Disable[m] = 0;
#if !SERVO_STEPDIR
    if (DriverType == DRV_IBT2)
    {
        // IBT-2: pulse the enable low then leave it high to clear any over-temperature shutdown
        digitalWrite(ENBpin[m], LOW);
        digitalWrite(ENBpin[m], HIGH);
    }
#endif
}

#if SERVO_STEPDIR
//****************************************************************************************************************
//    2.2.0b1 SERVO BUILD: pulses, speed planning, homing, settings
//****************************************************************************************************************

// Fast pin writes for the pulse interrupt: the port's set / reset registers (one store each, no read-modify-write).
// Ports 0-4 hold every pin the UNO R4 uses; anything else falls back to digitalWrite.
static inline R_PORT0_Type *PortRegs(uint32_t port)
{
    switch (port)
    {
        case 0: return (R_PORT0_Type *)(void *)R_PORT0;
        case 1: return (R_PORT0_Type *)(void *)R_PORT1;
        case 2: return (R_PORT0_Type *)(void *)R_PORT2;
        case 3: return (R_PORT0_Type *)(void *)R_PORT3;
        case 4: return (R_PORT0_Type *)(void *)R_PORT4;
        default: return nullptr;
    }
}

void ServoPinsInit()
{
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        pinMode(StepPin[m], OUTPUT); digitalWrite(StepPin[m], LOW);
        pinMode(DirPin[m], OUTPUT);  digitalWrite(DirPin[m], LOW);
        pinMode(SonPin[m], OUTPUT);  digitalWrite(SonPin[m], (ServoFlags & SF_SON_LOW) ? HIGH : LOW);   // servo off
        pinMode(HomePin[m], (ServoFlags & SF_SWITCHES) ? INPUT_PULLUP : INPUT);
        uint32_t sp = (uint32_t)g_pin_cfg[StepPin[m]].pin, dp = (uint32_t)g_pin_cfg[DirPin[m]].pin;
        R_PORT0_Type *sb = PortRegs(sp >> 8), *db = PortRegs(dp >> 8);
        StepMask[m] = (uint16_t)(1u << (sp & 0xFF));
        DirMask[m]  = (uint16_t)(1u << (dp & 0xFF));
        StepPortSet[m] = sb ? &sb->POSR : nullptr;
        StepPortClr[m] = sb ? &sb->PORR : nullptr;
        DirPortSet[m]  = db ? &db->POSR : nullptr;
        DirPortClr[m]  = db ? &db->PORR : nullptr;
        StepDirNow[m] = 0;
    }
    pinMode(EstopPin, (ServoFlags & SF_ESTOP) ? INPUT_PULLUP : INPUT);
    ServoOnNow = false;
}

static inline void PinFast(volatile uint16_t *reg, uint16_t mask, uint8_t pin, uint8_t level)
{
    if (reg) { *reg = mask; }                    // POSR / PORR: one store sets / clears just this pin
    else { digitalWrite(pin, level); }
}

void ServoOn(bool on)
{
    bool hi = (ServoFlags & SF_SON_LOW) ? !on : on;
    for (uint8_t m = 0; m < NUM_MOTORS; m++) { digitalWrite(SonPin[m], hi ? HIGH : LOW); }
    ServoOnNow = on;
}

// The pulse interrupt, 40 kHz: a phase accumulator per motor; a pulse is one tick high (25 us), and the direction
// output changes only while the pulse output is low, two ticks before the next pulse.
void StepIsr(timer_callback_args_t *p_args)
{
    (void)p_args;
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        int32_t v = StepVel[m];
        if (StepHigh[m])
        {
            PinFast(StepPortClr[m], StepMask[m], StepPin[m], LOW);
            StepHigh[m] = 0;
            if (v != 0 && ((v > 0) ? 1 : -1) == StepDirNow[m]) { StepAcc[m] += (uint32_t)(v > 0 ? v : -v); }
            continue;
        }
        if (v == 0) { continue; }
        int8_t want = (v > 0) ? 1 : -1;
        if (want != StepDirNow[m])
        {
            bool lvl = (want > 0) != (((ServoFlags >> 2) >> m) & 1);
            if (lvl) { PinFast(DirPortSet[m], DirMask[m], DirPin[m], HIGH); }
            else     { PinFast(DirPortClr[m], DirMask[m], DirPin[m], LOW); }
            StepDirNow[m] = want;
            DirWait[m] = 2;
            StepAcc[m] = 0;
            continue;
        }
        if (DirWait[m]) { DirWait[m]--; continue; }
        uint32_t a = StepAcc[m] + (uint32_t)(v > 0 ? v : -v);
        if (a >= 65536u)
        {
            a -= 65536u;
            if (a >= 65536u) { a = 65535u; }    // never more than one pulse owed
            PinFast(StepPortSet[m], StepMask[m], StepPin[m], HIGH);
            StepHigh[m] = 1;
            StepPos[m] += want;
        }
        StepAcc[m] = a;
    }
}

FspTimer StepTimer;

bool StartStepTimer()
{
    uint8_t type = GPT_TIMER;
    int8_t ch = FspTimer::get_available_timer(type);
    if (ch < 0) { ch = FspTimer::get_available_timer(type, true); }
    if (ch < 0) { return false; }
    if (!StepTimer.begin(TIMER_MODE_PERIODIC, type, ch, (float)STEP_TICK_HZ, 0.0f, StepIsr)) { return false; }
    if (!StepTimer.setup_overflow_irq(STEP_IRQ_PRIORITY)) { return false; }
    if (!StepTimer.open()) { return false; }
    if (!StepTimer.start()) { return false; }
    return true;
}

static inline int32_t PulsesToQ4(int32_t p)
{
    return p * (1023 << POS_SHIFT) / (int32_t)TravelPulses;    // 32 bits: |p| <= 40 000, x 16 368 < 2^31
}

static inline bool HomeSwitchOpen(uint8_t m)     // normally closed to GND: open (or a broken wire) = at home
{
    return digitalRead(HomePin[m]) == HIGH;
}

// The control interrupt's part for one motor (instead of the PID): plan a speed towards the smoothed goal that can
// still stop there, within the acceleration limit, and hand it to the pulse interrupt.
static inline void ServoControl(uint8_t m)
{
    int32_t p = StepPos[m];
    int fbq = (int)PulsesToQ4(p);
    Feedback_q[m] = fbq;
    FbRaw_q[m] = fbq;
    int fbd = (fbq < 0) ? 0 : fbq;                            // (below zero while homing: the diagnostics' range is unsigned)
    if (fbd < FbMin_q[m]) { FbMin_q[m] = fbd; }
    if (fbd > FbMax_q[m]) { FbMax_q[m] = fbd; }
    int32_t cyc = PID_RATE_HZ / (PIDProcessDivider > 0 ? PIDProcessDivider : 1);
    int32_t vel;
    if (HomeState == HS_SEEK && SeekPhase[m] != 0)
    {
        bool open = HomeSwitchOpen(m);
        bool want = (SeekPhase[m] == 1) ? !open : open;      // phase 1 waits for closed, phase 2 for open
        SeekSame[m] = want ? (uint8_t)(SeekSame[m] + 1) : 0;
        int32_t moved = p - SeekFrom[m];
        if (SeekSame[m] >= HOME_DEBOUNCE)
        {
            SeekSame[m] = 0;
            if (SeekPhase[m] == 1) { SeekPhase[m] = 2; SeekFrom[m] = p; }
            else { SeekPhase[m] = 0; StepVel[m] = 0; StepPos[m] = 0; Feedback_q[m] = 0; }
        }
        else if ((SeekPhase[m] == 1 && moved > (int32_t)TravelPulses / 6) ||
                 (SeekPhase[m] == 2 && -moved > (int32_t)TravelPulses + (int32_t)TravelPulses / 4))
        {
            SeekPhase[m] = 0; StepVel[m] = 0; HomeFault |= (uint8_t)(1 << m);   // no switch where there should be one
        }
        vel = (SeekPhase[m] == 1) ? HOME_SPEED_PPS : ((SeekPhase[m] == 2) ? -HOME_SPEED_PPS : 0);
        SrvVel[m] = vel;
        StepVel[m] = vel * 65536 / STEP_TICK_HZ;
        PWMout_q[m] = (int)((vel < 0 ? -vel : vel) * PWM_FULL_Q / STEP_MAX_PPS);
        return;
    }
    if (Disable[m] != 0 || HomeState != HS_HOMED)
    {
        SrvVel[m] = 0; StepVel[m] = 0; PWMout_q[m] = 0;
        return;
    }
    int32_t goal = (int32_t)Goal_q[m] * (int32_t)TravelPulses / (1023 << POS_SHIFT);   // 32 bits: 16 383 x 32 000 < 2^31
    if (goal < 0) { goal = 0; } else if (goal > (int32_t)TravelPulses) { goal = TravelPulses; }
    int32_t err = goal - p;
    int32_t vmax = (int32_t)PWMmax[m] * STEP_MAX_PPS / 255;
    if (PowerScale > 7) { vmax >>= 2; }                      // SimHub went quiet: a quarter, like SMC3's low power
    int32_t acc = (int32_t)AccelK * 1000;
    int32_t dv = acc / cyc;
    if (dv < 1) { dv = 1; }
    int32_t ae = err < 0 ? -err : err;
    int32_t vstop = (int32_t)sqrtf(2.0f * (float)acc * (float)ae);
    if (vstop > vmax) { vstop = vmax; }
    int32_t vdes = (ae <= 1) ? 0 : ((err > 0) ? vstop : -vstop);
    int32_t v = SrvVel[m];
    if (v < vdes) { v += dv; if (v > vdes) { v = vdes; } }
    else if (v > vdes) { v -= dv; if (v < vdes) { v = vdes; } }
    SrvVel[m] = v;
    int32_t q = v * 65536 / STEP_TICK_HZ;                  // |v| <= 20 000: < 2^31
    if (q > 32768) { q = 32768; } else if (q < -32768) { q = -32768; }
    StepVel[m] = q;
    PWMout_q[m] = (int)((v < 0 ? -v : v) * PWM_FULL_Q / STEP_MAX_PPS);
}

// Homing, run from loop(): release (bottom homing) or keep holding (switches), switch on, find zero, then switch
// on the motors that asked for it - they creep up to their targets.
void ServoHomeStart(bool release)
{
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        StepVel[m] = 0; SrvVel[m] = 0; SeekPhase[m] = 0;
        if (Disable[m] == 0) { HomeWant |= (uint8_t)(1 << m); }
        Disable[m] = 1; DisableReason[m] = DIS_HOMING;
    }
    HomeFault = 0;
    HomeSince = millis();
    if (!(ServoFlags & SF_SWITCHES) && release)
    {
        ServoOn(false);
        HomeState = HS_SETTLE;
    }
    else
    {
        ServoOn(true);
        HomeState = HS_READY;
    }
}

// Emergency stop (flag bit5): every motor off, the servos released, the positions lost - homing again afterwards
void EstopTrip()
{
    EstopActive = true;
    if (EstopCount < 65535) { EstopCount++; }
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        DisableMotor(m);
        DisableReason[m] = DIS_ESTOP;
        SeekPhase[m] = 0;
        SrvVel[m] = 0;
    }
    HomeWant = 0;
    HomeState = HS_NONE;
    ServoOn(false);
}

void EstopCheck(unsigned long now)
{
    if (!(ServoFlags & SF_ESTOP)) { if (EstopActive) { EstopActive = false; } return; }
    bool open = digitalRead(EstopPin) == HIGH;          // normally closed to GND: open = pressed (or a broken wire)
    if (open)
    {
        EstopClosedSince = 0;
        if (!EstopOpenSince) { EstopOpenSince = now ? now : 1; }   // (0 = not open)
        if (!EstopActive && now - EstopOpenSince >= ESTOP_TRIP_MS) { EstopTrip(); }
    }
    else
    {
        EstopOpenSince = 0;
        if (!EstopClosedSince) { EstopClosedSince = now ? now : 1; }
        if (EstopActive && now - EstopClosedSince >= ESTOP_CLEAR_MS) { EstopActive = false; }   // the motors stay off
    }
}

void ServoTask(unsigned long now)
{
    if (UpdateRunning()) { return; }
    EstopCheck(now);
    if (EstopActive) { return; }
    if (HomeState == HS_SETTLE && now - HomeSince >= SERVO_SETTLE_MS)
    {
        ServoOn(true);
        HomeState = HS_READY;
        HomeSince = now;
    }
    else if (HomeState == HS_READY && now - HomeSince >= SERVO_READY_MS)
    {
        if (ServoFlags & SF_SWITCHES)
        {
            for (uint8_t m = 0; m < NUM_MOTORS; m++)
            {
                SeekSame[m] = 0;
                SeekFrom[m] = StepPos[m];
                SeekPhase[m] = HomeSwitchOpen(m) ? 1 : 2;           // on the switch already: up off it first
            }
            HomeState = HS_SEEK;
        }
        else
        {
            for (uint8_t m = 0; m < NUM_MOTORS; m++) { StepPos[m] = 0; Feedback_q[m] = 0; }
            HomeState = HS_HOMED;
        }
        HomeSince = now;
    }
    if (HomeState == HS_SEEK)
    {
        bool busy = false;
        for (uint8_t m = 0; m < NUM_MOTORS; m++) { if (SeekPhase[m] != 0) { busy = true; } }
        if (!busy)
        {
            HomeState = HS_HOMED;
            for (uint8_t m = 0; m < NUM_MOTORS; m++) { if (HomeFault & (1 << m)) { DisableReason[m] = DIS_HOME; } }
        }
    }
    if (HomeState == HS_HOMED && HomeWant)
    {
        uint8_t want = HomeWant;
        HomeWant = 0;
        for (uint8_t m = 0; m < NUM_MOTORS; m++)
        {
            if (!(want & (1 << m))) { continue; }
            if (HomeFault & (1 << m)) { DisableReason[m] = DIS_HOME; continue; }
            EnableMotor(m);                                         // creeps up from zero to its target
        }
    }
}

// [kG1]: release and home again - only with every motor off and SimHub quiet (the page asks for it)
void ServoRehome()
{
    bool simhub = LastUsbTargetMillis && (millis() - LastUsbTargetMillis) < 10000;
    if (simhub || UpdateRunning() || EstopActive) { return; }
    for (uint8_t m = 0; m < NUM_MOTORS; m++) { if (Disable[m] == 0) { return; } }
    HomeWant = 0;
    HomeState = HS_NONE;
    ServoHomeStart(true);
}

void WriteServoSettings()
{
    EEPROM.update(SERVO_EE, 0xE5);
    EEPROM.update(SERVO_EE + 1, (uint8_t)(TravelPulses >> 8)); EEPROM.update(SERVO_EE + 2, (uint8_t)(TravelPulses & 0xFF));
    EEPROM.update(SERVO_EE + 3, (uint8_t)(AccelK >> 8));       EEPROM.update(SERVO_EE + 4, (uint8_t)(AccelK & 0xFF));
    EEPROM.update(SERVO_EE + 5, ServoFlags);
}

void ReadServoSettings()
{
    if (EEPROM.read(SERVO_EE) != 0xE5) { return; }
    uint16_t t = (uint16_t)((EEPROM.read(SERVO_EE + 1) << 8) | EEPROM.read(SERVO_EE + 2));
    uint16_t a = (uint16_t)((EEPROM.read(SERVO_EE + 3) << 8) | EEPROM.read(SERVO_EE + 4));
    if (t >= 200 && t <= 32000) { TravelPulses = t; }
    if (a >= 10 && a <= 5000) { AccelK = a; }
    ServoFlags = EEPROM.read(SERVO_EE + 5) & SF_ALL;
}

// f 83 travel pulses, 84 acceleration (1000 pulses/s^2), 86 flags - saved at once; 83 and 86 only with every motor off
void ServoSetting(uint8_t f, int16_t v)
{
    bool allOff = true;
    for (uint8_t m = 0; m < NUM_MOTORS; m++) { if (Disable[m] == 0) { allOff = false; } }
    if (f == 83 && allOff && v >= 200 && v <= 32000) { TravelPulses = (uint16_t)v; }
    else if (f == 84 && v >= 10 && v <= 5000) { AccelK = (uint16_t)v; }
    else if (f == 86 && allOff && v >= 0 && v <= SF_ALL)
    {
        bool sonWasOn = ServoOnNow;
        ServoFlags = (uint8_t)v;
        for (uint8_t m = 0; m < NUM_MOTORS; m++)
        {
            pinMode(HomePin[m], (ServoFlags & SF_SWITCHES) ? INPUT_PULLUP : INPUT);
            StepDirNow[m] = 0;                                      // the direction output is set again on the next move
        }
        pinMode(EstopPin, (ServoFlags & SF_ESTOP) ? INPUT_PULLUP : INPUT);
        EstopOpenSince = EstopClosedSince = 0;
        ServoOn(sonWasOn);
    }
    else { return; }
    WriteServoSettings();
}

uint8_t ServoStateByte()
{
    return (uint8_t)(1 | ((HomeState == HS_HOMED) ? 2 : 0) |
                     ((HomeState == HS_SETTLE || HomeState == HS_READY || HomeState == HS_SEEK) ? 4 : 0) |
                     ((ServoFlags & SF_SWITCHES) ? 8 : 0) | ((ServoFlags & SF_SON_LOW) ? 16 : 0) | (ServoOnNow ? 32 : 0) |
                     ((HomeState == HS_SETTLE) ? 64 : 0) | (EstopActive ? 128 : 0));
}

uint8_t HomeInputs()
{
    uint8_t b = 0;
    for (uint8_t m = 0; m < NUM_MOTORS; m++) { if (digitalRead(HomePin[m]) == HIGH) { b |= (uint8_t)(1 << m); } }
    if ((ServoFlags & SF_ESTOP) && digitalRead(EstopPin) == HIGH) { b |= 8; }
    return b;
}
#endif // SERVO_STEPDIR

//****************************************************************************************************************
//    Target smoothing - identical to SMC3_smooth.ino but in Q12 (count x 4096)
//****************************************************************************************************************

static inline int SmoothTarget(uint8_t m, int target10)
{
    long diff = ((long)target10 << 12) - GoalAcc[m];
    long step;
    uint8_t sh = SmoothShift;
    if (sh > 0)
    {
        step = diff >> sh;
        if (step == 0) { step = diff; }
    }
    else
    {
        step = diff;
    }
    if (SlewStepQ12 > 0)
    {
        if (step > SlewStepQ12) { step = SlewStepQ12; }
        else if (step < -SlewStepQ12) { step = -SlewStepQ12; }
    }
    if (SoftStart[m])                           // 1.9.1: creeping after power-up / Enable Motors
    {
        long ad = (diff < 0) ? -diff : diff;
        long ss = (SoftStepQ12 > 0) ? SoftStepQ12 : SoftOutStepQ12;   // 2.1.1: from outside with soft start off
        if (ad <= (2L << 12) || ss <= 0)
        {
            SoftStart[m] = 0;                    // caught up: normal from now on (2.1.1: OutBack keeps the end-stop
        }                                        // exemption for a motor that is still outside - with PWMrev back)
        else
        {
            long lim = ss;
            uint16_t t = SoftTicks[m];
            if (t < SoftEaseCycles)              // ease in: from standstill to full creeping speed in 0.6 s
            {
                SoftTicks[m] = t + 1;
                lim = lim * (long)(t + 1) / (long)SoftEaseCycles;
            }
            long outLim = (ad >> 10) * PIDProcessDivider + 1;   // ease out: slows down over the last ~15 counts
            if (lim > outLim) { lim = outLim; }
            if (lim < 1) { lim = 1; }
            if (step > lim) { step = lim; }
            else if (step < -lim) { step = -lim; }
        }
    }
    GoalAcc[m] += step;
    return (int)((GoalAcc[m] + 128) >> 8);      // Q12 -> Q4
}

//****************************************************************************************************************
//    PID (positions in Q4, output in Q4 PWM units, same gains/scaling as SMC3_smooth.ino)
//****************************************************************************************************************

// 2.2.1: quiet hold - is this motor's target at rest?  Called every control tick, before the PID.
static inline void QuietTrack(uint8_t m, int goal_q)
{
    int d = goal_q - QhRef_q[m];
    if (d < 0) { d = -d; }
    if (!QuietHold || d > QH_MOVE_Q || Disable[m] || SoftStart[m] || OutBack[m] || (ParkMask & (1 << m)))
    {
        QhRef_q[m] = goal_q; QhStill[m] = 0; QhRest[m] = 0; QhHeld[m] = 0;   // moving: everything as before
        return;
    }
    uint16_t need = (uint16_t)((long)QH_REST_MS * (PID_RATE_HZ / 1000) / (PIDProcessDivider > 0 ? PIDProcessDivider : 1));
    if (QhStill[m] < need) { QhStill[m]++; return; }
    if (!QhRest[m])
    {
        QhRest[m] = 1; QhHeld[m] = 0;
        QhOutAcc[m] = (long)PWMpid_q[m] * 256;                 // the smoothing starts from the drive of this moment
        QhErrAcc[m] = (long)(goal_q - Feedback_q[m]) * 256;    // ... and from the error of this moment
    }
}

static inline int CalcMotorPID(uint8_t m, int goal_q, int fb_q)
{
    int Error = goal_q - fb_q;
    int dz_q = DeadZone[m] << POS_SHIFT;
    int64_t pTerm = (int64_t)Kp_x100[m] * Error;

    if ((Error <= dz_q && Error >= -dz_q) || PidIntegralLimit[m] == 0 || QhHeld[m])   // 2.2.1: or held (quiet hold)
    {
        PidCumError[m] = 0;
    }
    else
    {
        PidCumError[m] += Error;
        if (PidCumError[m] > PidIntegralLimit[m]) { PidCumError[m] = PidIntegralLimit[m]; }
        else if (PidCumError[m] < -PidIntegralLimit[m]) { PidCumError[m] = -PidIntegralLimit[m]; }
    }
    int64_t iTerm = ((int64_t)Ki_x100[m] * PidCumError[m]) >> I_SHIFT;

    PidKdFilterCount[m]++;
    if (PidKdFilterCount[m] >= Ks[m])
    {
        int Delta = fb_q - PidLastPosition[m];
        PidLastPosition[m] = fb_q;
        PidKdFilterCount[m] = 0;
        if (Delta > 4095) { Delta = 4095; } else if (Delta < -4095) { Delta = -4095; }
        int64_t dRaw = ((int64_t)Kd_x100[m] * Delta) << D_SHIFT;
        if (dRaw > 2000000000LL) { dRaw = 2000000000LL; } else if (dRaw < -2000000000LL) { dRaw = -2000000000LL; }
#if D_FILTER_SHIFT > 0
        PidDTerm_x100[m] += (long)((dRaw - PidDTerm_x100[m]) >> D_FILTER_SHIFT);
#else
        PidDTerm_x100[m] = (long)dRaw;
#endif
    }

    int64_t out = (pTerm + iTerm - PidDTerm_x100[m]) >> PowerScale;
    if (out > PWM_FULL_Q) { out = PWM_FULL_Q; } else if (out < -PWM_FULL_Q) { out = -PWM_FULL_Q; }
    return (int)out;
}

//****************************************************************************************************************
//    Drive the H-bridge from the PID result - same decision tree as the original, in Q4 units
//****************************************************************************************************************

static inline void SetOutputsMotor(uint8_t m)
{
    int fb   = Feedback_q[m];
    int goal = Goal_q[m];
    int out  = PWMout_q[m];
    int clipMax_q = InputClipMax[m] << POS_SHIFT;
    int clipMin_q = InputClipMin[m] << POS_SHIFT;
    int dz_q      = DeadZone[m]  << POS_SHIFT;
    int offset_q  = PWMoffset[m] << PWM_FRAC;
    int max_q     = PWMmax[m]    << PWM_FRAC;
    int rev_q     = PWMrev[m]    << PWM_FRAC;
    int lift_q    = LiftFactor[m] << PWM_FRAC;

    // 1.9.1: no PWMrev "drive back" into the Clip window while creeping - 2.1.1: unless the goal is 16 counts inside
    // already and the motor lags outside (a heavy corner PWMmax can't lift from there): then it comes in and follows
    // the goal (a motor that keeps up never lags that far, so it creeps as before)
    const int lagQ = 16 << POS_SHIFT;
    // 2.1.1: coming back (creeping, past an end stop, or the page parking / unparking it) and lagging its goal: the
    // drive may go up to PWMrev - a heavy corner PWMmax can't lift from the bottom comes back up
    if (PWMrev[m] > PWMmax[m] && (SoftStart[m] || OutBack[m] || (ParkMask & (1 << m))) &&
        ((goal - fb) > lagQ || (fb - goal) > lagQ))
    {
        max_q = rev_q;
    }
    bool rev = (PWMrev[m] != 0) && !(ParkMask & (1 << m)) &&     // 2.1.1: not while parking
               (!SoftStart[m] || (fb > clipMax_q && goal < clipMax_q - lagQ) || (fb < clipMin_q && goal > clipMin_q + lagQ));
    if (QhRest[m])                                  // 2.2.1: quiet hold - the target is at rest (never set when off)
    {
        QhErrAcc[m] += (((long)(goal - fb) * 256) - QhErrAcc[m]) >> 4;   // the pot's noise averaged out (about 4 ms)
        int ae = (int)(QhErrAcc[m] / 256);
        if (ae < 0) { ae = -ae; }
        int in_q = (dz_q > QH_IN_Q) ? dz_q : QH_IN_Q;
        uint8_t lvl = QuietLevel;
        if (QhHeld[m]) { if (ae > in_q + ((int)lvl << POS_SHIFT)) { QhHeld[m] = 0; QhOutAcc[m] = 0; } }   // out again: from 0
        else if (ae <= in_q) { QhHeld[m] = 1; }
        if (QhHeld[m])
        {
            dz_q = 16383 << POS_SHIFT;              // inside: the "brake" branch below
        }
        else
        {
            dz_q = -1;                              // outside: the "drive" branch below, softened
            int span = ((int)lvl * 2) << POS_SHIFT; // PWMmin fades in over 2 / 4 / 6 counts
            int x = ae - in_q;
            if (x < 0) { x = 0; }
            if (x < span) { offset_q = (int)(((long)offset_q * x) / span); }
            QhOutAcc[m] += (((long)out * 256) - QhOutAcc[m]) >> lvl;
            out = (int)(QhOutAcc[m] / 256);
        }
    }
    if (DriverType == DRV_PWMDIR)                   // 2.1.2: a setting (was #ifdef MODE1)
    {
        if ((fb > clipMax_q) && rev)
        {
            out = rev_q;
            digitalWrite(ENApin[m], LOW);  digitalWrite(ENBpin[m], HIGH);
            SetPwmQ(m, rev_q);
        }
        else if ((fb < clipMin_q) && rev)
        {
            out = rev_q;
            digitalWrite(ENApin[m], HIGH); digitalWrite(ENBpin[m], LOW);
            SetPwmQ(m, rev_q);
        }
        else if ((goal > (fb + dz_q)) || (goal < (fb - dz_q)))
        {
            if (out >= 0)
            {
                out += offset_q;
                if (out > max_q + lift_q) { out = max_q + lift_q; }
                digitalWrite(ENApin[m], HIGH); digitalWrite(ENBpin[m], LOW);
            }
            else
            {
                out = -out + offset_q;
                if (out > max_q) { out = max_q; }
                digitalWrite(ENApin[m], LOW);  digitalWrite(ENBpin[m], HIGH);
            }
            SetPwmQ(m, out);
        }
        else
        {
            digitalWrite(ENApin[m], LOW);  digitalWrite(ENBpin[m], LOW);     // brake
            out = offset_q;
            SetPwmQ(m, 0);
        }
    }
    else                                            // DRV_IBT2 (was #ifdef MODE2)
    {
        if ((fb > clipMax_q) && rev)
        {
            out = rev_q;
            digitalWrite(ENApin[m], LOW);
            SetPwmQ(m, rev_q);
        }
        else if ((fb < clipMin_q) && rev)
        {
            out = rev_q;
            digitalWrite(ENApin[m], HIGH);
            SetPwmQ(m, PWM_FULL_Q - rev_q);
        }
        else if ((goal > (fb + dz_q)) || (goal < (fb - dz_q)))
        {
            if (out >= 0)
            {
                out += offset_q;
                if (out > max_q + lift_q) { out = max_q + lift_q; }
                digitalWrite(ENApin[m], HIGH);
                SetPwmQ(m, PWM_FULL_Q - out);          // motor driven when PWM = 0 (unset)
            }
            else
            {
                out = -out + offset_q;
                if (out > max_q) { out = max_q; }
                digitalWrite(ENApin[m], LOW);
                SetPwmQ(m, out);                       // motor driven when PWM = 1 (set)
            }
        }
        else
        {
            digitalWrite(ENApin[m], LOW);              // brake
            out = offset_q;
            SetPwmQ(m, 0);
        }
    }

    PWMout_q[m] = out;
}

//****************************************************************************************************************
//    The 4 kHz control interrupt
//****************************************************************************************************************

void PidIsr(timer_callback_args_t *p_args)
{
    (void)p_args;

    PIDProcessCounter++;
    if (PIDProcessCounter < PIDProcessDivider) { return; }
    PIDProcessCounter = 0;

    uint32_t t0 = CycleCount();
#if POT_FILTER
    // 1.9.4: readings a glitch may be held for - POT_HOLD_MS at this PID rate (4 kHz / SMC3Utils' divider)
    const uint8_t holdN = (uint8_t)((POT_HOLD_MS * (PID_RATE_HZ / 1000) + PIDProcessDivider - 1) / PIDProcessDivider);
#endif

    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        Goal_q[m] = SmoothTarget(m, Target[m]);
#if SERVO_STEPDIR
        ServoControl(m);                         // 2.2: speed planning instead of the pot and the PID
        PWMpid_q[m] = (SrvVel[m] < 0) ? -PWMout_q[m] : PWMout_q[m];   // telemetry: signed, + = up
        continue;
#endif
        int fb = analogRead(FeedbackPin[m]);

        // diagnostics: pot glitches (a jump no motor could make in 1/4 ms) and the range seen - on the raw readings,
        // so a bad pot shows even with the filter below
        int jump = fb - FbRaw_q[m];
        if (jump < 0) { jump = -jump; }
        if (jump > (POT_JUMP_COUNTS << POS_SHIFT) && PotJumps[m] < 65535) { PotJumps[m]++; }
        if (jump > PotJumpMax_q[m]) { PotJumpMax_q[m] = (uint16_t)jump; }
        if (fb < FbMin_q[m]) { FbMin_q[m] = fb; }
        if (fb > FbMax_q[m]) { FbMax_q[m] = fb; }
        FbRaw_q[m] = fb;
#if POT_FILTER
        // 1.9.4: a reading this far from the last good one is a glitch, not the motor: the last good one stands in,
        // for up to POT_HOLD_MS in a row; a change that lasts longer is real and goes through
        {
            int dg = fb - Feedback_q[m];
            if (dg < 0) { dg = -dg; }
            if (dg > (POT_JUMP_COUNTS << POS_SHIFT) && FbHeld[m] < holdN)
            {
                FbHeld[m]++;
                fb = Feedback_q[m];
            }
            else
            {
                FbHeld[m] = 0;
            }
        }
#endif
        Feedback_q[m] = fb;

        bool past = (fb > (CutHi[m] << POS_SHIFT)) || (fb < (CutLo[m] << POS_SHIFT));   // SMC3 cutoff + 1.9 end stops
        if (past && (SoftStart[m] || OutBack[m]) && SoftOutQ[m] > 0)
        {
            // 1.9.1: creeping back after power-up / Enable Motors from past an END STOP (the seat rode down while the
            // rig was off) is allowed.  2.1.1: as long as it doesn't get SOFT_OUT_MARGIN counts further out than
            // where it started, and stays inside the SMC3 cutoff - each judged only when it lasts SOFT_OUT_MS: a pot
            // glitch is shorter, a broken pot (0 or 1023) or a motor running away (wired backwards) is not
            int lo = CutLo[m] << POS_SHIFT, hi = CutHi[m] << POS_SHIFT;
            int out = (fb < lo) ? (lo - fb) : (fb - hi);
            bool hard = (fb > (CutoffLimitMax[m] << POS_SHIFT)) || (fb < (CutoffLimitMin[m] << POS_SHIFT));
            uint8_t badN = (uint8_t)((SOFT_OUT_MS * (PID_RATE_HZ / 1000) + PIDProcessDivider - 1) / PIDProcessDivider);
            SoftInN[m] = 0;                     // 2.2.0b4: not back yet
            if (!hard && out <= SoftOutQ[m] + (SOFT_OUT_MARGIN << POS_SHIFT))
            {
                past = false;
                SoftBad[m] = 0;
            }
            else if (SoftBad[m] < badN)
            {
                past = false;
                SoftBad[m]++;
            }
        }
        else if (!past && SoftOutQ[m] != 0)
        {
            // back inside: once well inside (16 counts) the end stops count as usual again; just inside, pot noise
            // may still cross the end stop for a moment.  2.2.0b4: well inside for SOFT_IN_MS in a row - one reading
            // 16 counts in isn't enough with a noisy pot; a reading back near the end stop starts the wait again
            int lo = CutLo[m] << POS_SHIFT, hi = CutHi[m] << POS_SHIFT;
            int in = (fb - lo < hi - fb) ? (fb - lo) : (hi - fb);
            const uint16_t inN = (uint16_t)((SOFT_IN_MS * (PID_RATE_HZ / 1000) + PIDProcessDivider - 1) / PIDProcessDivider);
            if (!(SoftStart[m] || OutBack[m]))
            {
                SoftOutQ[m] = 0;
                SoftInN[m] = 0;
            }
            else
            {
                SoftOutQ[m] = 1;
                if (in > (SOFT_IN_COUNTS << POS_SHIFT))
                {
                    if (SoftInN[m] < 65535) { SoftInN[m]++; }
                    if (SoftInN[m] >= inN) { SoftOutQ[m] = 0; SoftInN[m] = 0; }
                }
                else if (in <= (SOFT_IN_RESET << POS_SHIFT))
                {
                    SoftInN[m] = 0;
                }
            }
            if (SoftOutQ[m] == 0) { OutBack[m] = 0; }   // 2.1.1: back - the end stops count as usual again
        }
        if (past)
        {
            if (Disable[m] == 0)                    // a new trip (not a motor that is already off)
            {
                if (CutoffTrips[m] < 65535) { CutoffTrips[m]++; }
                CutoffAtFb[m] = (int16_t)(fb >> POS_SHIFT);
                DisableReason[m] = DIS_CUTOFF;
            }
            DisableMotor(m);
        }

        QuietTrack(m, Goal_q[m]);                // 2.2.1: quiet hold - at rest?
        PWMout_q[m] = CalcMotorPID(m, Goal_q[m], fb);
        PWMpid_q[m] = PWMout_q[m];

        if (Disable[m] == 0)
        {
            SetOutputsMotor(m);
        }
        else
        {
            PWMout_q[m] = 0;
        }
    }

    LoopCount++;

    uint32_t dt = CycleCount() - t0;
    if (dt > IsrCyclesMax) { IsrCyclesMax = dt; }
}

// 1.9.6: the receive and receive-error interrupts of the USB port (SCI9) and the motion sensor's port (SCI2) get a
// higher priority than the PID interrupt - their receive register holds one byte, so they can't wait for it (see
// v1.9.6).  The core links its interrupts to the 32 ICU slots when a port begins, so this runs after each begin().
void RaiseSerialRxPriority()
{
    for (uint32_t i = 0; i < BSP_ICU_VECTOR_MAX_ENTRIES; i++)
    {
        uint32_t ev = R_ICU->IELSR[i] & R_ICU_IELSR_IELS_Msk;
        if (ev == (uint32_t)ELC_EVENT_SCI9_RXI || ev == (uint32_t)ELC_EVENT_SCI9_ERI ||
            ev == (uint32_t)ELC_EVENT_SCI2_RXI || ev == (uint32_t)ELC_EVENT_SCI2_ERI)
        {
            NVIC_SetPriority((IRQn_Type)i, SERIAL_RX_IRQ_PRIORITY);
        }
    }
}

bool StartPidTimer()
{
    uint8_t type = GPT_TIMER;
    int8_t ch = FspTimer::get_available_timer(type);          // picks GPT if one is free, else AGT
    if (ch < 0)
    {
        ch = FspTimer::get_available_timer(type, true);
    }
    if (ch < 0) { return false; }
    if (!PidTimer.begin(TIMER_MODE_PERIODIC, type, ch, (float)PID_RATE_HZ, 0.0f, PidIsr)) { return false; }
    if (!PidTimer.setup_overflow_irq(PID_IRQ_PRIORITY)) { return false; }
    if (!PidTimer.open()) { return false; }
    if (!PidTimer.start()) { return false; }
    return true;
}

//****************************************************************************************************************
//    EEPROM - layout identical to SMC3 v0.70 (addresses 0-52)
//****************************************************************************************************************

void WriteEEPRomWord(int address, int intvalue)
{
    EEPROM.update(address, (uint8_t)(intvalue / 256));
    EEPROM.update(address + 1, (uint8_t)(intvalue - 256 * (intvalue / 256)));
}

int ReadEEPRomWord(int address)
{
    int high = EEPROM.read(address);
    int low  = EEPROM.read(address + 1);
    return (high * 256) + low;
}

void WriteEEProm()
{
    EEPROM.update(0, 114);
    EEPROM.update(1, CutoffLimitMin[0]);
    EEPROM.update(2, InputClipMin[0]);
    EEPROM.update(5, DeadZone[0]);
    EEPROM.update(6, CutoffLimitMin[1]);
    EEPROM.update(7, InputClipMin[1]);
    EEPROM.update(10, DeadZone[1]);
    WriteEEPRomWord(11, Kp_x100[0]);
    WriteEEPRomWord(13, Ki_x100[0]);
    WriteEEPRomWord(15, Kd_x100[0]);
    WriteEEPRomWord(17, Kp_x100[1]);
    WriteEEPRomWord(19, Ki_x100[1]);
    WriteEEPRomWord(21, Kd_x100[1]);
    EEPROM.update(23, PWMoffset[0]);
    EEPROM.update(24, PWMoffset[1]);
    EEPROM.update(25, PWMmax[0]);
    EEPROM.update(26, PWMmax[1]);
    EEPROM.update(27, PWMrev[0]);
    EEPROM.update(28, PWMrev[1]);
    EEPROM.update(29, PWMrev[2]);
    EEPROM.update(31, CutoffLimitMin[2]);
    EEPROM.update(32, InputClipMin[2]);
    EEPROM.update(35, DeadZone[2]);
    WriteEEPRomWord(36, Kp_x100[2]);
    WriteEEPRomWord(38, Ki_x100[2]);
    WriteEEPRomWord(40, Kd_x100[2]);
    EEPROM.update(42, PWMoffset[2]);
    EEPROM.update(43, PWMmax[2]);
    WriteEEPRomWord(44, Ks[0]);
    WriteEEPRomWord(46, Ks[1]);
    WriteEEPRomWord(48, Ks[2]);
    EEPROM.update(50, constrain(PIDProcessDivider, 1, 10));
    EEPROM.update(51, Timer1FreqkHz);
    EEPROM.update(52, Timer2FreqkHz);
    EEPROM.update(53, SmoothShift);               // 1.6: smoothing and max speed, 55 = "these are valid" marker
    EEPROM.update(54, (uint8_t)(MaxRate / 100));
    EEPROM.update(55, 0x5A);
}

void ReadEEProm()
{
    if (EEPROM.read(0) != 114)          // never saved: write the defaults
    {
        WriteEEProm();
        return;
    }
    CutoffLimitMin[0] = EEPROM.read(1);  InputClipMin[0] = EEPROM.read(2);
    DeadZone[0] = EEPROM.read(5);
    CutoffLimitMin[1] = EEPROM.read(6);  InputClipMin[1] = EEPROM.read(7);
    DeadZone[1] = EEPROM.read(10);
    Kp_x100[0] = ReadEEPRomWord(11);  Ki_x100[0] = ReadEEPRomWord(13);  Kd_x100[0] = ReadEEPRomWord(15);
    Kp_x100[1] = ReadEEPRomWord(17);  Ki_x100[1] = ReadEEPRomWord(19);  Kd_x100[1] = ReadEEPRomWord(21);
    PWMoffset[0] = EEPROM.read(23);   PWMoffset[1] = EEPROM.read(24);
    PWMmax[0] = EEPROM.read(25);      PWMmax[1] = EEPROM.read(26);
    PWMrev[0] = EEPROM.read(27);      PWMrev[1] = EEPROM.read(28);      PWMrev[2] = EEPROM.read(29);
    CutoffLimitMin[2] = EEPROM.read(31); InputClipMin[2] = EEPROM.read(32);
    DeadZone[2] = EEPROM.read(35);
    Kp_x100[2] = ReadEEPRomWord(36);  Ki_x100[2] = ReadEEPRomWord(38);  Kd_x100[2] = ReadEEPRomWord(40);
    PWMoffset[2] = EEPROM.read(42);   PWMmax[2] = EEPROM.read(43);
    Ks[0] = ReadEEPRomWord(44);       Ks[1] = ReadEEPRomWord(46);       Ks[2] = ReadEEPRomWord(48);
    PIDProcessDivider = constrain(EEPROM.read(50), 1, 10);
    Timer1FreqkHz = EEPROM.read(51);
    Timer2FreqkHz = EEPROM.read(52);
    if (Timer1FreqkHz < 1 || Timer1FreqkHz > 100) { Timer1FreqkHz = DEFAULT_TIMER1_KHZ; }
    if (Timer2FreqkHz < 1 || Timer2FreqkHz > 100) { Timer2FreqkHz = DEFAULT_TIMER2_KHZ; }
    if (EEPROM.read(55) == 0x5A)                  // saved by firmware 1.6 or newer
    {
        uint8_t sh = EEPROM.read(53);
        SmoothShift = (sh > 8) ? 8 : sh;
        MaxRate = (unsigned int)EEPROM.read(54) * 100;
    }

    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        CutoffLimitMax[m] = 1023 - CutoffLimitMin[m];
        InputClipMax[m]   = 1023 - InputClipMin[m];
    }
}

// 1.9: the limits in force are the tighter of SMC3's (clip, cutoff - the same both ways) and the seat set-up's
// (travel limits, end stops - set separately each way).  Called whenever either changes.
void UpdateLimits()
{
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        int lo = (TravelLo[m] > InputClipMin[m]) ? TravelLo[m] : InputClipMin[m];
        int hi = (TravelHi[m] < InputClipMax[m]) ? TravelHi[m] : InputClipMax[m];
        if (hi < lo + 8) { lo = InputClipMin[m]; hi = InputClipMax[m]; }      // makes no sense: SMC3's alone
        int clo = (EndLo[m] > CutoffLimitMin[m]) ? EndLo[m] : CutoffLimitMin[m];
        int chi = (EndHi[m] < CutoffLimitMax[m]) ? EndHi[m] : CutoffLimitMax[m];
        if (chi < clo + 8) { clo = CutoffLimitMin[m]; chi = CutoffLimitMax[m]; }
        if (ParkMask & (1 << m))                 // 2.1.1: parking - anywhere inside the SMC3 cutoff
        {
            lo = CutoffLimitMin[m] + PARK_MARGIN; hi = CutoffLimitMax[m] - PARK_MARGIN;
            clo = CutoffLimitMin[m]; chi = CutoffLimitMax[m];
        }
        TargetLo[m] = lo;
        TargetHi[m] = hi;
        CutLo[m] = clo;
        CutHi[m] = chi;
        int t = Target[m];
        if (t < lo) { Target[m] = lo; } else if (t > hi) { Target[m] = hi; }
    }
    int16_t tight = 0;                           // 1.8's single value for [rdi]: the tightest limit, whole degrees
    for (uint8_t d = 0; d < 4; d++)
    {
        if (TiltLim_x10[d] > 0 && (tight == 0 || TiltLim_x10[d] < tight)) { tight = TiltLim_x10[d]; }
    }
    TiltLimitDeg = (tight == 0) ? 0 : (uint8_t)((tight + 5) / 10 < 1 ? 1 : ((tight + 5) / 10 > 90 ? 90 : (tight + 5) / 10));
}


// 1.8: sensor and matrix settings.  Written as soon as they change (not by [sav]), so they survive a restart
// without touching the SMC3 tuning; boards that never had them keep the defaults.
static inline void EEPromPut16(int a, int16_t v) { EEPROM.update(a, (uint8_t)((uint16_t)v >> 8)); EEPROM.update(a + 1, (uint8_t)((uint16_t)v & 0xFF)); }
static inline int16_t EEPromGet16(int a) { return (int16_t)(((uint16_t)EEPROM.read(a) << 8) | EEPROM.read(a + 1)); }

void WriteBoardSettings()
{
    EEPROM.update(57, LedView);
    EEPROM.update(58, LedFlags);
    EEPROM.update(59, SensorFlags);
    EEPROM.update(60, TiltLimitDeg);
    EEPromPut16(61, LevelRoll_x100);
    EEPromPut16(63, LevelPitch_x100);
#if IMU_PORT
    EEPROM.update(65, ImuBaudIdx);
#endif
    EEPROM.update(56, 0xA6);
}

void ReadBoardSettings()
{
    if (EEPROM.read(56) != 0xA6) { return; }
    uint8_t v = EEPROM.read(57);
    LedView = (v <= 2) ? v : LED_DEFAULT_VIEW;
    LedFlags = EEPROM.read(58);
    SensorFlags = EEPROM.read(59) & 0x0F;
    v = EEPROM.read(60);
    TiltLimitDeg = (v <= 60) ? v : 0;
    LevelRoll_x100 = EEPromGet16(61);
    LevelPitch_x100 = EEPromGet16(63);
#if IMU_PORT
    v = EEPROM.read(65);
    ImuBaudIdx = (v < IMU_NBAUDS) ? v : 0;
#endif
}

// Seat set-up in EEPROM 66-104: 66 = 0xB9 "valid", then per motor trim, travel low/high, end stop low/high (int16,
// 67 + 10 * motor), then the four tilt limits (int16, 97-104).
#define SEAT_EE 66

void WriteSeatSetup()
{
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        int a = SEAT_EE + 1 + 10 * m;
        EEPromPut16(a, Trim[m]);
        EEPromPut16(a + 2, TravelLo[m]);
        EEPromPut16(a + 4, TravelHi[m]);
        EEPromPut16(a + 6, EndLo[m]);
        EEPromPut16(a + 8, EndHi[m]);
    }
    for (uint8_t d = 0; d < 4; d++) { EEPromPut16(SEAT_EE + 31 + 2 * d, TiltLim_x10[d]); }
    EEPROM.update(SEAT_EE, 0xB9);
}

// 1.9.1: soft-start speed in EEPROM 105-107: 105 = 0xB5 "valid", 106-107 = counts/s (big-endian).
void WriteSoftStart()
{
    EEPromPut16(SOFT_EE + 1, (int16_t)SoftRate);
    EEPROM.update(SOFT_EE, 0xB5);
}

// 2.2.1: quiet hold in EEPROM 212-214: 212 = 0x9C "valid", 213 = on, 214 = level.
void WriteQuietHold()
{
    EEPROM.update(QH_EE + 1, QuietHold);
    EEPROM.update(QH_EE + 2, QuietLevel);
    EEPROM.update(QH_EE, 0x9C);
}

void ReadQuietHold()
{
    if (EEPROM.read(QH_EE) != 0x9C) { return; }     // never set: on, medium
    uint8_t lv = EEPROM.read(QH_EE + 2);
    if (lv >= 1 && lv <= 3) { QuietLevel = lv; }
    QuietHold = EEPROM.read(QH_EE + 1) ? 1 : 0;
}

void ReadSoftStart()
{
    if (EEPROM.read(SOFT_EE) != 0xB5) { return; }   // never set: the default
    int16_t v = EEPromGet16(SOFT_EE + 1);
    if (v >= 0 && v <= 1000) { SoftRate = (unsigned int)v; }
}

bool SeatSetupSaved()                            // what runs is what is saved
{
    if (EEPROM.read(SEAT_EE) != 0xB9)
    {
        for (uint8_t m = 0; m < NUM_MOTORS; m++)
        {
            if (Trim[m] != 0 || TravelLo[m] != 0 || TravelHi[m] != 1023 || EndLo[m] != 0 || EndHi[m] != 1023) { return false; }
        }
        return true;                             // nothing saved and nothing set: same thing (tilt lives in 1.8's byte)
    }
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        int a = SEAT_EE + 1 + 10 * m;
        if (EEPromGet16(a) != Trim[m] || EEPromGet16(a + 2) != TravelLo[m] || EEPromGet16(a + 4) != TravelHi[m]
            || EEPromGet16(a + 6) != EndLo[m] || EEPromGet16(a + 8) != EndHi[m]) { return false; }
    }
    for (uint8_t d = 0; d < 4; d++) { if (EEPromGet16(SEAT_EE + 31 + 2 * d) != TiltLim_x10[d]) { return false; } }
    return true;
}

void ClearSeatSetup()
{
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        Trim[m] = 0; TravelLo[m] = 0; TravelHi[m] = 1023; EndLo[m] = 0; EndHi[m] = 1023;
    }
}

void ReadSeatSetup()                             // after ReadBoardSettings(): 1.8's tilt limit is the fallback
{
    ClearSeatSetup();
    for (uint8_t d = 0; d < 4; d++) { TiltLim_x10[d] = (int16_t)TiltLimitDeg * 10; }
    if (EEPROM.read(SEAT_EE) == 0xB9)
    {
        for (uint8_t m = 0; m < NUM_MOTORS; m++)
        {
            int a = SEAT_EE + 1 + 10 * m;
            int16_t t = EEPromGet16(a);
            Trim[m] = (t >= -300 && t <= 300) ? t : 0;
            int16_t v;
            v = EEPromGet16(a + 2); TravelLo[m] = (v >= 0 && v <= 1023) ? v : 0;
            v = EEPromGet16(a + 4); TravelHi[m] = (v >= 0 && v <= 1023) ? v : 1023;
            v = EEPromGet16(a + 6); EndLo[m]    = (v >= 0 && v <= 1023) ? v : 0;
            v = EEPromGet16(a + 8); EndHi[m]    = (v >= 0 && v <= 1023) ? v : 1023;
        }
        for (uint8_t d = 0; d < 4; d++)
        {
            int16_t v = EEPromGet16(SEAT_EE + 31 + 2 * d);
            TiltLim_x10[d] = (v >= 0 && v <= 900) ? v : 0;
        }
    }
    UpdateLimits();
}

void UpdateSeatAngles();

// [k f c]
void SeatCommand(uint8_t f, uint8_t c)
{
    if (c == '=')
    {
        int16_t v = ValueReg;
        if (f >= 64 && f < 68)
        {
            if (v >= 0 && v <= 900) { TiltLim_x10[f - 64] = v; }
        }
        else if (f == 82)                        // 1.9.1: soft-start speed, counts/s (0 = off), saved at once
        {
            if (v >= 0 && v <= 1000)
            {
                SoftRate = (unsigned int)v;
                UpdateSmoothingRate();
                WriteSoftStart();
            }
            return;
        }
#if SERVO_STEPDIR
        else if (f == 83 || f == 84 || f == 86)  // 2.2: servo build settings, saved at once (85 = 'U' is taken)
        {
            ServoSetting(f, v);
            return;
        }
#endif
        else if (f == 80 || f == 81)             // the sensor's level (raw angles x100 that count as level), saved at once
        {
            if (v >= -9000 && v <= 9000)
            {
                if (f == 80) { LevelRoll_x100 = v; } else { LevelPitch_x100 = v; }
                UpdateSeatAngles();
                WriteBoardSettings();
            }
            return;
        }
        else if ((f >> 4) < NUM_MOTORS)
        {
            uint8_t m = f >> 4;
            switch (f & 15)
            {
                case 0: if (v >= -300 && v <= 300) { Trim[m] = v; } break;
                case 1: if (v >= 0 && v <= 1023) { TravelLo[m] = v; } break;
                case 2: if (v >= 0 && v <= 1023) { TravelHi[m] = v; } break;
                case 3: if (v >= 0 && v <= 1023) { EndLo[m] = v; } break;
                case 4: if (v >= 0 && v <= 1023) { EndHi[m] = v; } break;
                default: break;
            }
        }
        UpdateLimits();
    }
    else if (f == 'S' && c == 'V') { WriteSeatSetup(); }
    else if (f == 'R' && c == 'L') { ReadSeatSetup(); }
    else if (f == 'C' && c == 'L') { ClearSeatSetup(); UpdateLimits(); }
    else if (f == 'P')                           // 2.1.1 park mode for the motors in c (bits 0-2), 3 s from now
    {
        uint8_t mk = c & 7;
        ParkUntil = millis() + 3000UL;
        if (mk != ParkMask) { ParkMask = mk; UpdateLimits(); }
    }
    else if (f == 'H')                           // hold: c x 100 ms (0 = give the seat back to SimHub now)
    {
        PageHold = (c != 0);
        PageHoldUntil = millis() + (unsigned long)c * 100UL;
    }
}

//****************************************************************************************************************
//    2.0: the USB connector - main chip (native) or WiFi chip (bridge)
//****************************************************************************************************************

void UsbPageEnd();

void UsbDoubleResetMark(bool set)                // VBTBKR[2..3]: survives a reset, not a power-up (as the bootloader's double-tap)
{
#ifdef R_SYSTEM
    R_SYSTEM->PRCR = (uint16_t) 0xA502U;         // PRC1: unlock the battery-backed registers
    R_SYSTEM->VBTBKR[2] = set ? USB_DT_MAGIC1 : 0;
    R_SYSTEM->VBTBKR[3] = set ? USB_DT_MAGIC2 : 0;
    R_SYSTEM->PRCR = (uint16_t) 0xA500U;
#else
    (void)set;
#endif
}

bool UsbDoubleResetSeen()
{
#ifdef R_SYSTEM
    return R_SYSTEM->VBTBKR[2] == USB_DT_MAGIC1 && R_SYSTEM->VBTBKR[3] == USB_DT_MAGIC2;
#else
    return false;
#endif
}

// 2.1.2: the motor driver type
void ReadDriverType()
{
    if (EEPROM.read(DRV_EE) == 0xD2) { DriverType = EEPROM.read(DRV_EE + 1) ? DRV_PWMDIR : DRV_IBT2; }
}

// [kD n] (the page only): set the driver type.  Only with all three motors off - their outputs are parked low first,
// so nothing is driven while the meaning of the pins changes - and never while SimHub is sending positions or during
// a firmware update.  Saved at once.
void DriverCommand(uint8_t n)
{
#if SERVO_STEPDIR
    (void)n; return;                             // 2.2: the servo build has no H-bridge outputs
#endif
    if (n == '0' || n == '1') { n -= '0'; }
    if (n > 1) { return; }
    bool simhub = LastUsbTargetMillis && (millis() - LastUsbTargetMillis) < 10000;
    if (simhub || UpdateRunning()) { return; }
    for (uint8_t m = 0; m < NUM_MOTORS; m++) { if (Disable[m] == 0) { return; } }
    // (no lock needed: the interrupt drives only enabled motors, and only loop() - where this runs - enables one)
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        digitalWrite(ENApin[m], LOW);
        digitalWrite(ENBpin[m], LOW);
        SetPwmQ(m, 0);
    }
    DriverType = n;
    EEPROM.update(DRV_EE, 0xD2);
    EEPROM.update(DRV_EE + 1, n);
}

void ReadUsbOwner()
{
    if (EEPROM.read(USB_EE) == 0xC4) { UsbOwner = EEPROM.read(USB_EE + 1) ? 1 : 0; }
}

void WriteUsbOwner()
{
    EEPROM.update(USB_EE, 0xC4);
    EEPROM.update(USB_EE + 1, UsbOwner);
}

void UsbGoNative()                               // the connector to the main chip: TinyUSB CDC on SerialUSB
{
    if (!UsbNativeStarted) { __USBStart(); UsbNativeStarted = true; }   // starts the stack and flips the switch
    else { configure_usb_mux(); }                                       // the switch alone (the stack is up)
    SerialUSB.begin(115200);                     // (the baud rate means nothing on a native port)
    SerialUSB.dtr();                             // from now on the core ignores DTR: SimHub may not raise it
    UsbPort = &SerialUSB;
    UsbNative = true;
    UsbHostSlow = false;
    BufferEnd = -1;
}

void UsbGoEsp()                                  // the connector to the WiFi chip: its bridge to Serial (SCI9)
{
    if (UsbNativeStarted) { pinMode(21, OUTPUT); digitalWrite(21, LOW); }   // the switch back (left alone otherwise)
    Serial.begin(500000);
    RaiseSerialRxPriority();
    UsbPort = &Serial;
    UsbNative = false;
    BufferEnd = -1;
}

void UsbStart()                                  // setup(): the saved setting, unless this is the second reset in 3 s
{
    ReadUsbOwner();
    bool twice = UsbDoubleResetSeen();
    UsbDoubleResetMark(true);
    UsbDoubleResetAt = millis();
    if (UsbDoubleResetAt == 0) { UsbDoubleResetAt = 1; }
    if (twice) { UsbTempEsp = true; }
    if (UsbOwner == 1 && !UsbTempEsp) { UsbGoNative(); } else { UsbGoEsp(); }
}

void UsbOwnerCommand(uint8_t n)                  // [kO n]: 0 WiFi chip (saved), 1 main chip (saved), 2 WiFi chip until reset
{
    if (n >= '0' && n <= '2') { n = (uint8_t)(n - '0'); }
    if (n > 2) { return; }
#if ENABLE_WIFI
    if (UsbPage) { UsbPageEnd(); }               // whoever is on the cable loses it now
#endif
    if (n == 2) { UsbTempEsp = true; if (UsbNative) { UsbGoEsp(); } return; }
    UsbOwner = n;
    WriteUsbOwner();
    UsbTempEsp = false;
    if (n == 1 && !UsbNative) { UsbGoNative(); }
    else if (n == 0 && UsbNative) { UsbGoEsp(); }
}

// Every byte to the USB port goes through here.  The core's SerialUSB.write() spins until its 256-byte buffer has
// room - for ever when nobody reads the port (SimHub closed, a program holding the port without reading).  So:
// write only what fits, wait at most 10 ms for room (the PC empties the buffer in well under 1 ms when it reads),
// and once a wait has failed don't wait again until room was seen.  The WiFi chip's bridge (Serial) never blocks.
size_t UsbWrite(const uint8_t *buf, size_t n)
{
    if (!UsbNative) { return Serial.write(buf, n); }
    size_t done = 0;
    unsigned long t0 = micros();
    while (done < n)
    {
        int room = UsbPort->availableForWrite();
        if (room <= 0)
        {
            if (UsbHostSlow || (micros() - t0) > 10000UL) { UsbHostSlow = true; return done; }
            continue;
        }
        UsbHostSlow = false;
        size_t k = (size_t)room < (n - done) ? (size_t)room : (n - done);
        done += UsbPort->write(buf + done, k);
    }
    return done;
}

void UsbPrint(const char *s) { UsbWrite((const uint8_t *)s, strlen(s)); }

void RebootBoard()                               // 2.0: [kZ 'R'] - as the RESET button
{
    RebootReq = false;
    for (uint8_t m = 0; m < NUM_MOTORS; m++) { DisableMotor(m); DisableReason[m] = DIS_COMMAND; }
#if ENABLE_WIFI
    if (ClientUp) { TcpClient.stop(); ClientUp = false; }
#endif
    UsbPort->flush();
    delay(100);                                  // brakes on, the last bytes out
    UsbDoubleResetMark(false);                   // not "the second reset in 3 s"
    NVIC_SystemReset();
}

//****************************************************************************************************************
//    Serial replies (byte format unchanged)
//****************************************************************************************************************

void ReplyWrite(const uint8_t *buf, size_t n)
{
#if ENABLE_WIFI
    if (ReplyTarget == 1)
    {
        if (ClientUp) { TcpClient.write(buf, n); }
        return;
    }
#endif
    UsbWrite(buf, n);
}

void SendTwoValues(int id, int v1, int v2)
{
    uint8_t p[5] = {(uint8_t)START_BYTE, (uint8_t)id, (uint8_t)v1, (uint8_t)v2, (uint8_t)END_BYTE};
    ReplyWrite(p, 5);
}

void SendValue(int id, int value)
{
    int high = value / 256;
    int low  = value - (high * 256);
    uint8_t p[5] = {(uint8_t)START_BYTE, (uint8_t)id, (uint8_t)high, (uint8_t)low, (uint8_t)END_BYTE};
    ReplyWrite(p, 5);
}

int DeltaLoopCount()
{
    unsigned long now = LoopCount;
    unsigned long Delta;
    if ((LastCount == 0) || ((now - LastCount) > 32000))
    {
        Delta = 0;
    }
    else
    {
        Delta = now - LastCount;
    }
    LastCount = now;
    return (int)Delta;
}

// Position / goal as SMC3Utils expects them: 0-255 (0-1023 / 4)
static inline int ReportFeedback(uint8_t m)
{
    int v = Feedback_q[m] >> POS_SHIFT;
#ifdef REVERSE_MOTOR1
    if (m == 0) { v = 1023 - v; }
#endif
    return constrain(v, 0, 1023) / 4;
}

static inline int ReportGoal(uint8_t m)
{
    int v = Goal_q[m] >> POS_SHIFT;
#ifdef REVERSE_MOTOR1
    if (m == 0) { v = 1023 - v; }
#endif
    return constrain(v, 0, 1023) / 4;
}

static inline int ReportPWM(uint8_t m)
{
    return constrain(PWMout_q[m] >> PWM_FRAC, 0, 255);
}

//****************************************************************************************************************
//    Command parser (semantics unchanged from the original)
//****************************************************************************************************************

void SetTarget(uint8_t m, int value)
{
#ifdef REVERSE_MOTOR1
    if (m == 0) { value = 1023 - value; }
#endif
    value += Trim[m];                            // 1.9: level trim, then SMC3's clip and the travel limits
    if (value > TargetHi[m]) { value = TargetHi[m]; }
    else if (value < TargetLo[m]) { value = TargetLo[m]; }
    CmdTarget[m] = value;                        // 2.2.0b2: what was asked for ...
    if (BpState == BP_RUN) { Target[m] = value; }   // ... goes to the motor unless the board parks the seat
}

static inline bool PageHolds()                   // 1.9: the page has the seat ([kH n]); SimHub's positions wait
{
    if (PageHold && (long)(PageHoldUntil - millis()) <= 0) { PageHold = false; }
    return PageHold;
}

//****************************************************************************************************************
//    2.2.0b2: park on the board.  Every motor in use glides to its park position (pot counts, set by the page),
//    arriving together and easing in and out, then switches off - the same as the page's Park, but done by the board
//    itself, so it works without the page.  Started by: "park on its own" - no motion from SimHub (no positions, or
//    the same position) for BpAutoSec seconds; the park button on D8; the page ([kb 'P']).  Unparked by: SimHub
//    moving again (after parking on its own); the button; Enable Motors; the page ([kb 'U']).  While the board has
//    the seat SimHub's positions are kept (CmdTarget) but don't move the motors; unparking rises evenly to SimHub's
//    live position (or to the centre when SimHub is quiet) and gives the seat back.
//****************************************************************************************************************

static inline uint8_t EnabledMask()
{
    uint8_t mk = 0;
    for (uint8_t m = 0; m < NUM_MOTORS; m++) { if (Disable[m] == 0) { mk |= (uint8_t)(1 << m); } }
    return mk;
}

static inline int BpClampPark(uint8_t m, int v)  // anywhere inside the SMC3 cutoff, PARK_MARGIN in from it
{
    int lo = CutoffLimitMin[m] + PARK_MARGIN, hi = CutoffLimitMax[m] - PARK_MARGIN;
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline int BpCentre(uint8_t m)            // where [A/B/C 512] puts the motor (the level seat)
{
    int v = 512;
#ifdef REVERSE_MOTOR1
    if (m == 0) { v = 1023 - v; }
#endif
    v += Trim[m];
    return v > TargetHi[m] ? TargetHi[m] : (v < TargetLo[m] ? TargetLo[m] : v);
}

static inline bool BpBoardReady()                // the board may move the seat by itself now
{
    if (UpdateRunning()) { return false; }
#if SERVO_STEPDIR
    if (HomeState != HS_HOMED || EstopActive) { return false; }
#endif
    return true;
}

void BpRefreshValid()
{
    BpValid = EEPROM.read(BP_EE) == 0xBA && BpUse != 0 && (BpPosSet & BpUse) == BpUse;
}

void WriteBoardPark(uint8_t n)                   // one field, saved at once
{
    if (EEPROM.read(BP_EE) != 0xBA)              // first time: every field (the rest at their defaults)
    {
        EEPROM.update(BP_EE, 0xBA);
        n = 255;
    }
    if (n == 255 || n < NUM_MOTORS)
    {
        for (uint8_t m = 0; m < NUM_MOTORS; m++) { EEPromPut16(BP_EE + 1 + 2 * m, BpPos[m]); }
        EEPROM.update(BP_EE + 13, BpPosSet);
    }
    if (n == 255 || n == 3) { EEPromPut16(BP_EE + 7, (int16_t)BpSpeed); }
    if (n == 255 || n == 4) { EEPromPut16(BP_EE + 9, (int16_t)BpAutoSec); }
    if (n == 255 || n == 5) { EEPROM.update(BP_EE + 11, BpFlags); }
    if (n == 255 || n == 6) { EEPROM.update(BP_EE + 12, BpUse); }
}

void BpPins()                                    // the button's pull-up and the light, as the flags say
{
    if (BpFlags & BPF_BUTTON) { pinMode(BP_BUTTON_PIN, INPUT_PULLUP); }
    else { pinMode(BP_BUTTON_PIN, INPUT); BpBtnArmed = false; BpBtnDown = false; }
    if (BpFlags & BPF_LED) { pinMode(BP_LED_PIN, OUTPUT); digitalWrite(BP_LED_PIN, BpLedOn ? HIGH : LOW); }
    else { digitalWrite(BP_LED_PIN, LOW); pinMode(BP_LED_PIN, INPUT); BpLedOn = false; }
}

void ReadBoardPark()
{
    if (EEPROM.read(BP_EE) == 0xBA)
    {
        for (uint8_t m = 0; m < NUM_MOTORS; m++)
        {
            int16_t v = EEPromGet16(BP_EE + 1 + 2 * m);
            BpPos[m] = (v >= 0 && v <= 1023) ? v : 512;
        }
        uint16_t sp = (uint16_t)EEPromGet16(BP_EE + 7);
        BpSpeed = (sp >= 10 && sp <= 300) ? sp : 60;
        uint16_t as = (uint16_t)EEPromGet16(BP_EE + 9);
        BpAutoSec = (as <= 3600) ? as : 0;
        BpFlags = EEPROM.read(BP_EE + 11) & (BPF_BUTTON | BPF_LED);
        BpUse = EEPROM.read(BP_EE + 12) & 7;
        BpPosSet = EEPROM.read(BP_EE + 13) & 7;
    }
    BpRefreshValid();
    BpPins();
}

void BpSetting(uint8_t n, int16_t v)             // [w v][kb n]: 0-2 park position, 3 speed, 4 seconds (0 off), 5 flags, 6 use
{
    if (n < NUM_MOTORS)
    {
        if (v < 0 || v > 1023) { return; }
        BpPos[n] = v; BpPosSet |= (uint8_t)(1 << n);
    }
    else if (n == 3) { if (v < 10 || v > 300) { return; } BpSpeed = (uint16_t)v; }
    else if (n == 4) { if (v < 0 || v > 3600) { return; } BpAutoSec = (uint16_t)v; BpMoveMillis = millis(); }
    else if (n == 5) { BpFlags = (uint8_t)v & (BPF_BUTTON | BPF_LED); BpPins(); }
    else if (n == 6) { if ((v & 7) == 0 || v > 7) { return; } BpUse = (uint8_t)v; }
    else { return; }
    WriteBoardPark(n);
    BpRefreshValid();
}

void BpRamp(unsigned long now)                   // the ramp's Target for this moment (eased: smoothstep)
{
    float x = BpDur ? (float)(now - BpT0) / (float)BpDur : 1.0f;
    if (x > 1.0f) { x = 1.0f; }
    float e = x * x * (3.0f - 2.0f * x);
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        if (!(BpMask & (1 << m))) { continue; }
        int to = (BpState == BP_UNPARKING && BpToLive) ? CmdTarget[m] : BpTo[m];
        float dv = (float)(to - BpFrom[m]) * e;
        int v = BpFrom[m] + (int)(dv >= 0.0f ? dv + 0.5f : dv - 0.5f);
        Target[m] = v > TargetHi[m] ? TargetHi[m] : (v < TargetLo[m] ? TargetLo[m] : v);
    }
}

void BpStartRamp(unsigned long now)
{
    int dist = 0;
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        if (!(BpMask & (1 << m))) { continue; }
        int d = BpTo[m] - BpFrom[m];
        if (d < 0) { d = -d; }
        if (d > dist) { dist = d; }
        BpStallRef[m] = (int16_t)(Feedback_q[m] >> POS_SHIFT);
        BpStallSince[m] = now;
    }
    unsigned long dur = (unsigned long)dist * 1250UL / (BpSpeed ? BpSpeed : 60);   // eased: a little longer
    BpDur = dur < 1000UL ? 1000UL : dur;
    BpT0 = now;
    BpLastStep = now;
    BpRampEnd = 0;
}

void BpKeepMask()                                // park mode for the motors the board moves (limits, tilt, PWMrev)
{
    ParkUntil = millis() + 3000UL;
    if (ParkMask != BpMask) { ParkMask = BpMask; UpdateLimits(); }
}

void BpRefused(uint8_t why)
{
    BpRefuse = why;
    BpLedFastUntil = millis() + 1500UL;          // the light flickers: not now
}

// Park now.  Refused (BpRefuse): 1 no park position from the page yet, 2 update / not homed, 3 no motor on, 4 busy
bool BpParkStart(uint8_t why)
{
    if (BpState != BP_RUN) { BpRefused(4); return false; }
    if (!BpValid) { BpRefused(1); return false; }
    if (!BpBoardReady()) { BpRefused(2); return false; }
    uint8_t mk = BpUse & EnabledMask();
    if (!mk) { BpRefused(3); return false; }
    unsigned long now = millis();
    BpMask = mk;
    BpKeepMask();                                // limits widened first, so the park position is in reach
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        if (!(mk & (1 << m))) { continue; }
        BpFrom[m] = (int16_t)Target[m];
        BpTo[m] = (int16_t)BpClampPark(m, BpPos[m]);
    }
    BpState = BP_PARKING;
    BpWhy = why; BpFault = 0; BpRefuse = 0;
    BpSince = now;
    BpStartRamp(now);
    return true;
}

void BpEndParked(uint8_t fault)                  // motors off where they are: parked (also the way out of trouble)
{
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        if (!(BpMask & (1 << m))) { continue; }
        if (Disable[m] == 0) { DisableReason[m] = DIS_PARKED; }
        DisableMotor(m);
    }
    BpFault |= fault;
    BpState = BP_PARKED;
    BpSince = millis();
    if (ParkMask) { ParkMask = 0; UpdateLimits(); }
}

// Rise again: every motor in use switched on where it is, then up evenly to SimHub's live position or the centre
bool BpUnparkStart(uint8_t why)
{
    if (BpState == BP_PARKING || BpState == BP_UNPARKING) { BpRefused(4); return false; }
    if (UpdateRunning()) { BpRefused(2); return false; }
    unsigned long now = millis();
#if SERVO_STEPDIR
    if (HomeState != HS_HOMED || EstopActive)    // the positions aren't known: Enable Motors homes first, then creeps
    {
        for (uint8_t m = 0; m < NUM_MOTORS; m++) { if (BpUse & (1 << m)) { EnableMotor(m); } }
        BpState = BP_RUN; BpWhy = why; BpSince = now; BpMoveMillis = now;
        return true;
    }
#endif
    BpMask = BpUse;
    BpKeepMask();
    bool live = LastUsbTargetMillis && (now - LastUsbTargetMillis) < BP_LIVE_MS;
    BpToLive = live;
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        if (!(BpMask & (1 << m))) { continue; }
        int fb = Feedback_q[m] >> POS_SHIFT;
        if (Disable[m] == 0) { fb = Target[m]; }  // already on (one motor of a few): from where it is being sent
        int lo = TargetLo[m], hi = TargetHi[m];
        BpFrom[m] = (int16_t)(fb < lo ? lo : (fb > hi ? hi : fb));
        BpTo[m] = (int16_t)(live ? CmdTarget[m] : BpCentre(m));
        Target[m] = BpFrom[m];
    }
    BpState = BP_UNPARKING;                      // (before EnableMotor: SimHub's positions wait from now on)
    BpWhy = why; BpFault = 0; BpRefuse = 0;
    BpSince = now;
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        if (!(BpMask & (1 << m)) || Disable[m] == 0) { continue; }
        SoftStartFrom(m);                        // the goal starts exactly where the motor is (no jump)
        EnableMotor(m);
    }
    BpStartRamp(now);
    BpUnparks++;
    return true;
}

void BpStopHere()                                // the button / [kb 'S'] on the way: off where it is
{
    if (BpState == BP_PARKING || BpState == BP_UNPARKING)
    {
        BpWhy = BP_WHY_STOP;
        BpEndParked(0);
    }
}

void BpButtonPress()
{
    BpPresses++;
    if (BpState == BP_PARKING || BpState == BP_UNPARKING) { BpStopHere(); return; }
    if (BpState == BP_PARKED) { BpUnparkStart(BP_WHY_BUTTON); return; }
    // running: park - or, when the page is moving the seat (its park, Seat setup), switch off where it is
    if (PageHolds() || ParkMask)
    {
        BpMask = BpUse & EnabledMask();
        if (BpMask) { BpWhy = BP_WHY_STOP; BpFault = 0; BpEndParked(0); }
        return;
    }
    if (BpUse & EnabledMask()) { BpParkStart(BP_WHY_BUTTON); }
    else { BpUnparkStart(BP_WHY_BUTTON); }       // the motors are off: bring the seat up evenly
}

void BpButtonTask(unsigned long now)
{
    if (!(BpFlags & BPF_BUTTON)) { return; }
    bool low = digitalRead(BP_BUTTON_PIN) == LOW;  // pressed: the contact pulls D8 to GND
    if (low != BpBtnRaw) { BpBtnRaw = low; BpBtnSince = now; return; }
    if (now - BpBtnSince < BP_BTN_MS) { return; }
    if (!low) { BpBtnArmed = true; BpBtnDown = false; return; }   // released (needed once before the first press)
    if (!BpBtnArmed || BpBtnDown) { return; }
    BpBtnDown = true;
    BpButtonPress();
}

void BpLedTask(unsigned long now)                // on = parked, blinking = on the way, off = running
{
    if (!(BpFlags & BPF_LED)) { return; }
    bool on;
    if ((long)(BpLedFastUntil - now) > 0) { on = ((now / 80) & 1) != 0; }
    else if (BpState == BP_PARKED) { on = true; }
    else if (BpState == BP_PARKING || BpState == BP_UNPARKING) { on = ((now / 250) & 1) != 0; }
    else { on = false; }
    if (on != BpLedOn) { BpLedOn = on; digitalWrite(BP_LED_PIN, on ? HIGH : LOW); }
}

// a position command for motor m (after SetTarget): motion resets the "park on its own" clock; SimHub moving again
// unparks a seat that parked on its own
void BpSawTarget(uint8_t m, bool simhub)
{
    unsigned long now = millis();
    if (simhub)
    {
        // the first position after a gap (SimHub just started, or a game after the menus) only says where SimHub is:
        // what it sends next decides whether it moves (a still neutral position is no reason to rise)
        bool gap = BpLastSh[m] == 0 || (now - BpLastSh[m]) > 1000UL;
        BpLastSh[m] = now;
        if (gap) { BpRefT[m] = (int16_t)CmdTarget[m]; return; }
    }
    int d = CmdTarget[m] - BpRefT[m];
    if (d < 0) { d = -d; }
    if (d <= BP_STILL) { return; }
    BpRefT[m] = (int16_t)CmdTarget[m];
    BpMoveMillis = now;
    if (simhub && BpState == BP_PARKED && (BpWhy == BP_WHY_AUTO || BpWhy == BP_WHY_BOOT) &&
        !(BpFault & (BPE_TRIP | BPE_UP)))
    {
        BpUnparkReq = BP_WHY_AUTO;
    }
}

void BoardParkTask(unsigned long now)            // loop()
{
    BpButtonTask(now);
    if (BpUnparkReq)
    {
        uint8_t w = BpUnparkReq;
        BpUnparkReq = 0;
        if (BpState == BP_PARKED && !PageHolds()) { BpUnparkStart(w); }
    }
    if (BpState == BP_RUN)
    {
        if (BpAutoSec && BpValid && BpBoardReady() && !PageHolds() && !ParkMask && !AnySoftStart() &&
            (BpUse & EnabledMask()) && (now - BpMoveMillis) > (unsigned long)BpAutoSec * 1000UL)
        {
            BpParkStart(BP_WHY_AUTO);
        }
    }
    else if (BpState == BP_PARKING || BpState == BP_UNPARKING)
    {
        BpKeepMask();
        // a motor switched off on the way: [dis] (stop, no fault), or a cutoff / tilt trip - all off, parked
        uint8_t off = BpMask & ~EnabledMask();
        if (off)
        {
            bool cmd = true;
            for (uint8_t m = 0; m < NUM_MOTORS; m++)
            {
                if ((off & (1 << m)) && DisableReason[m] != DIS_COMMAND) { cmd = false; }
            }
            if (cmd) { BpWhy = BP_WHY_STOP; }
            BpEndParked(cmd ? 0 : BPE_TRIP);
        }
        else
        {
            // a loop pass held up (the WiFi module can block it for a second): the glide waits instead of jumping on
            if ((now - BpT0) < BpDur && (now - BpLastStep) > 50UL) { BpT0 += now - BpLastStep; }
            BpLastStep = now;
            BpRamp(now);
            if ((now - BpT0) >= BpDur)
            {
                if (!BpRampEnd) { BpRampEnd = now; }
                bool done = true;
                uint8_t far = 0;
                for (uint8_t m = 0; m < NUM_MOTORS; m++)
                {
                    if (!(BpMask & (1 << m))) { continue; }
                    int fb = Feedback_q[m] >> POS_SHIFT;
                    int sf = fb - BpStallRef[m];
                    if (sf > 2 || sf < -2) { BpStallRef[m] = (int16_t)fb; BpStallSince[m] = now; }
                    int d = fb - Target[m];
                    if (d < 0) { d = -d; }
                    int tol = (BpState == BP_PARKING) ? BP_TOL : BP_UP_TOL;
                    if (d <= tol) { continue; }
                    if (d > (BpState == BP_PARKING ? 15 : BP_UP_TOL)) { far |= (uint8_t)(1 << m); }
                    if (BpState == BP_PARKING && (now - BpRampEnd) > 1000UL && (now - BpStallSince[m]) >= BP_STALL_MS)
                    {
                        continue;                // against its stop short of the park position: that's fine
                    }
                    done = false;
                }
                unsigned long wait = (BpState == BP_PARKING) ? BP_WAIT_MS : BP_UPWAIT_MS;
                if (done || (now - BpRampEnd) > wait)
                {
                    if (BpState == BP_PARKING)
                    {
                        BpEndParked(far ? BPE_SHORT : 0);
                        BpParks++;
                    }
                    else if (far)
                    {
                        BpEndParked(BPE_UP);     // it can't come back up: off again (rather than trip later)
                    }
                    else
                    {
                        for (uint8_t m = 0; m < NUM_MOTORS; m++)
                        {
                            if (BpMask & (1 << m)) { Target[m] = BpToLive ? CmdTarget[m] : BpTo[m]; }
                        }
                        BpState = BP_RUN;        // SimHub has the seat again
                        BpSince = now;
                        BpMoveMillis = now;      // "park on its own" waits its full time again
                        for (uint8_t m = 0; m < NUM_MOTORS; m++) { BpRefT[m] = (int16_t)CmdTarget[m]; }
                        ParkMask = 0;
                        UpdateLimits();
                    }
                }
            }
        }
    }
    BpLedTask(now);
}

//----------------------------------------------------------------------------------------------------------------
//  2.2.0b3: the Motion Shield's fan (board v0.8).  A 4-pin PWM fan on J_FAN, driven by an EMC2301 fan chip (I2C 0x2F,
//  26 kHz PWM, counts the fan's speed pulses); the board temperature comes from the NTC between the motor drivers
//  (10k B3950 with 10k to 5 V, on the ADS1115 at 0x49, input AIN2).  loop() does one I2C transfer every 100 ms at most
//  (about 0.3 ms each at 100 kHz, never longer than the 3 ms timeout) and decides the speed once a second.
//  Settings ([w value][kv n], the page only, saved at once): EEPROM 250 = 0xF5 valid, 251 mode, 252 fixed %,
//  253 lowest running %, 254 hot limit (C), 255 Smart's speed at full motor work (%), 256-260 curve temperatures (C),
//  261-265 curve speeds (%).
//----------------------------------------------------------------------------------------------------------------
#define FAN_EE          250
#define FAN_ADDR        0x2F                     // EMC2301
#define FAN_ADC_ADDR    0x49                     // ADS1115 with ADDR on VDD
#define FAN_M_QUIET     0                        // FanMode: a built-in slow curve
#define FAN_M_SMART     1                        //   your curve, and faster early while the motors work hard
#define FAN_M_CURVE     2                        //   your curve
#define FAN_M_FIXED     3                        //   one speed
#define FAN_M_FULL      4                        //   full speed
#define FAN_NPTS        5                        // points on a curve
#define FP_CHIP         1                        // FanPresent: the fan chip answers
#define FP_ADC          2                        //   the temperature converter answers
#define FP_PULLUP       4                        //   SDA and SCL have pull-ups (the shield is there): the bus is in use
#define FP_LOOKED       8                        //   looked for at power-up
#define FANF_STALL      1                        // FanFault: it should turn and doesn't (or gives no speed signal)
#define FANF_SENSOR     2                        //   no sensible temperature: full speed
#define FANF_HOT        4                        //   at the hot limit: full speed
#define FANF_NOPWM      8                        //   it keeps turning at 0 %: a fan without speed control (3 wires)?
#define FANF_WATCH      16                       //   the fan chip's watchdog ran it at full speed (since power-up)
#define FANF_LOST       32                       //   the fan chip stopped answering (looked for again every 10 s)
#define FAN_WHY_MODE    0                        // FanWhy: the speed comes from the mode
#define FAN_WHY_HOT     1                        //   the hot limit
#define FAN_WHY_SENSOR  2                        //   no temperature
#define FAN_WHY_KICK    3                        //   starting from standstill: 40 % for 1.5 s
#define FAN_WHY_TRY     4                        //   the page's "try this speed"
#define FAN_NO_TEMP     (-32768)
#define FAN_KICK_PCT    40
#define FAN_KICK_MS     1500UL
#define FAN_TRY_MS      8000UL
#define FAN_UP_STEP     10                       // % per second up (the hot limit, no sensor and Full: at once)
#define FAN_DOWN_STEP   3                        // % per second down
#define FAN_HYST_X10    20                       // the curve slows down only once it is 2.0 C cooler
#define FAN_HOT_HYST    3                        // the hot limit ends 3 C below it
#define FAN_STALL_PCT   30                       // from this speed a fan must give speed pulses ...
#define FAN_STALL_MS    6000UL                   // ... within this long
const uint8_t FanQuietT[FAN_NPTS] = {35, 45, 55, 62, 70};   // Quiet: off when cool, slow until it is really warm
const uint8_t FanQuietD[FAN_NPTS] = {0, 25, 35, 60, 100};
uint8_t       FanPresent = 0;
bool          FanValid = false;                  // settings saved
uint8_t       FanMode = FAN_M_SMART, FanFixed = 50, FanMinRun = 25, FanHot = 70, FanBoost = 60;
uint8_t       FanCurveT[FAN_NPTS] = {30, 40, 50, 60, 70};
uint8_t       FanCurveD[FAN_NPTS] = {0, 30, 45, 70, 100};
uint8_t       FanOut = 0, FanDrive = 0, FanTarget = 0, FanWhy = 0, FanFault = 0, FanLoad = 0, FanProduct = 0;
uint8_t       FanStep = 0, FanChipErr = 0, FanAdcErr = 0, FanTempBad = 0, FanTryPct = 0, FanLastSet = 255;
bool          FanHotOn = false, FanWdOn = false, FanTempOk = false;
int16_t       FanTemp_x10 = FAN_NO_TEMP, FanCurveTemp_x10 = FAN_NO_TEMP, FanAdcRaw = 0;
int16_t       FanTempHist[3] = {0, 0, 0};
float         FanTempF = 0.0f;                   // C, smoothed
uint8_t       FanTempN = 0;
uint16_t      FanRpm = 0, FanCount = 0, FanRpmMax = 0, FanStalls = 0, FanWatches = 0, FanBusErrs = 0;
uint32_t      FanLoadAcc = 0;                    // motor work, % x 256 (fast up, slow down)
unsigned long FanStepAt = 0, FanCtlAt = 0, FanKickUntil = 0, FanTryUntil = 0, FanLostAt = 0, FanLastWrite = 0;
unsigned long FanStallSince = 0, FanNoPwmSince = 0, FanFullSince = 0;

#if FAN_CTRL
bool FanBusErr(uint8_t *run)                     // one failed transfer; 5 in a row: that chip is gone
{
    if (FanBusErrs < 65535) { FanBusErrs++; }
    if (*run < 255) { (*run)++; }
    return false;
}

bool FanRestart[2] = {true, true};               // read with a repeated start (else a STOP before the read) - chip, ADC

bool FanReadOnce(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n, bool restart)
{
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(!restart) != 0) { return false; }   // the register's address (sendStop = !restart)
    if (Wire.requestFrom(addr, (size_t)n) != n) { return false; }
    for (uint8_t i = 0; i < n; i++) { buf[i] = (uint8_t)Wire.read(); }
    return true;
}

bool FanRead(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n)
{
    uint8_t *run = (addr == FAN_ADDR) ? &FanChipErr : &FanAdcErr;
    bool *rs = &FanRestart[addr == FAN_ADDR ? 0 : 1];
    if (FanReadOnce(addr, reg, buf, n, *rs)) { *run = 0; return true; }
    if (*rs && FanReadOnce(addr, reg, buf, n, false)) { *rs = false; *run = 0; return true; }   // no repeated start here:
    return FanBusErr(run);                                                                  // a STOP between works too
}

bool FanWrite(uint8_t addr, uint8_t reg, const uint8_t *buf, uint8_t n)
{
    uint8_t *run = (addr == FAN_ADDR) ? &FanChipErr : &FanAdcErr;
    Wire.beginTransmission(addr);
    Wire.write(reg);
    for (uint8_t i = 0; i < n; i++) { Wire.write(buf[i]); }
    if (Wire.endTransmission() != 0) { return FanBusErr(run); }
    *run = 0;
    return true;
}

bool FanWrite8(uint8_t reg, uint8_t v) { return FanWrite(FAN_ADDR, reg, &v, 1); }

// The shield's 4.7k pull-ups: SDA and SCL read high, and rise again at once after being pulled low for a moment.
// A pin with nothing on it stays low (its own charge), so a board without the shield fails here and A4/A5 are left
// as inputs.  (Pulling SDA low and letting go with SCL high is a START and a STOP on the bus: harmless.)
bool FanBusPulledUp()
{
    const uint8_t pins[2] = {SDA, SCL};
    for (uint8_t i = 0; i < 2; i++)
    {
        pinMode(pins[i], INPUT);
        delayMicroseconds(50);
        if (digitalRead(pins[i]) != HIGH) { return false; }
        digitalWrite(pins[i], LOW);
        pinMode(pins[i], OUTPUT);
        delayMicroseconds(5);
        pinMode(pins[i], INPUT);
        delayMicroseconds(20);                   // 4.7k x 100 pF rises in well under 1 us
        if (digitalRead(pins[i]) != HIGH) { return false; }
    }
    return true;
}

bool FanFindChip()                               // the EMC230x answers with its ids: set it up
{
    uint8_t id[2];
    if (!FanRead(FAN_ADDR, 0xFD, id, 2)) { return false; }          // FDh product, FEh maker
    if (id[1] != 0x5D || id[0] < 0x34 || id[0] > 0x37) { return false; }   // SMSC/Microchip EMC2305/3/2/1
    FanProduct = id[0];
    bool ok = FanWrite8(0x20, 0x40)              // its watchdog only at power-up for now (the board may have restarted
                                                 // with it running all the time); loop() switches it on again
           && FanWrite8(0x2A, 0x00)              // PWM polarity normal
           && FanWrite8(0x2B, 0x00)              // open drain (the fan pulls PWM up itself)
           && FanWrite8(0x2D, 0x00)              // 26 kHz
           && FanWrite8(0x31, 0x01)              // ... not divided
           && FanWrite8(0x32, 0x0B);             // direct drive (no RPM loop), 500 rpm range (x1), 5 edges, 400 ms
    if (!ok) { return false; }
    FanPresent |= FP_CHIP;
    FanFault &= (uint8_t)~FANF_LOST;
    FanLastSet = 255;                            // write the speed again
    FanWdOn = false;                             // ... and the watchdog
    return true;
}

bool FanFindAdc()
{
    uint8_t c[2];
    if (!FanRead(FAN_ADC_ADDR, 0x01, c, 2)) { return false; }       // its config register answers
    FanPresent |= FP_ADC;
    return true;
}

bool FanAdcStart()                               // one conversion of AIN2 against ground, +-6.144 V, 128 per s (8 ms)
{
    const uint8_t cfg[2] = {0xE1, 0x83};
    return FanWrite(FAN_ADC_ADDR, 0x01, cfg, 2);
}

void FanAdcSample(int16_t raw)                   // the NTC: 10k B3950 to ground, 10k from 5 V
{
    FanAdcRaw = raw;
    float v = (float)raw * (6.144f / 32768.0f);
    bool ok = v > 0.05f && v < 4.95f;
    float t = 0.0f;
    if (ok)
    {
        float r = 10000.0f * v / (5.0f - v);
        t = 1.0f / (1.0f / 298.15f + logf(r / 10000.0f) / 3950.0f) - 273.15f;
        ok = t > -30.0f && t < 130.0f;
    }
    if (!ok)
    {
        if (FanTempBad < 255) { FanTempBad++; }
        if (FanTempBad >= 3) { FanTempOk = false; FanTemp_x10 = FAN_NO_TEMP; FanTempN = 0; }
        return;
    }
    FanTempBad = 0;
    int16_t s = (int16_t)lroundf(t * 10.0f);
    FanTempHist[0] = FanTempHist[1]; FanTempHist[1] = FanTempHist[2]; FanTempHist[2] = s;
    if (FanTempN < 3) { FanTempN++; }
    int16_t med = s;
    if (FanTempN >= 3)                           // the middle one of the last three: a single bad reading counts for nothing
    {
        int16_t a = FanTempHist[0], b = FanTempHist[1], c = FanTempHist[2];
        if (a > b) { int16_t x = a; a = b; b = x; }   // a <= b
        med = (c <= a) ? a : (c >= b ? b : c);
    }
    if (!FanTempOk || FanTemp_x10 == FAN_NO_TEMP) { FanTempF = (float)med / 10.0f; }
    else { FanTempF += ((float)med / 10.0f - FanTempF) * 0.3f; }   // smoothed over a few seconds
    FanTemp_x10 = (int16_t)lroundf(FanTempF * 10.0f);
    FanTempOk = true;
}
#endif

uint8_t FanCurveAt(const uint8_t *ct, const uint8_t *cd, int16_t t_x10)   // speed % at this temperature (sorted copy)
{
    uint8_t t[FAN_NPTS], d[FAN_NPTS];
    for (uint8_t i = 0; i < FAN_NPTS; i++) { t[i] = ct[i]; d[i] = cd[i]; }
    for (uint8_t i = 1; i < FAN_NPTS; i++)
    {
        for (uint8_t j = i; j > 0 && t[j - 1] > t[j]; j--)
        {
            uint8_t a = t[j]; t[j] = t[j - 1]; t[j - 1] = a;
            a = d[j]; d[j] = d[j - 1]; d[j - 1] = a;
        }
    }
    if (t_x10 <= (int16_t)t[0] * 10) { return d[0]; }
    for (uint8_t i = 1; i < FAN_NPTS; i++)
    {
        int16_t t1 = (int16_t)t[i] * 10;
        if (t_x10 <= t1)
        {
            int16_t t0 = (int16_t)t[i - 1] * 10;
            if (t1 <= t0) { return d[i]; }
            long v = (long)d[i - 1] * 10 + ((long)d[i] - d[i - 1]) * 10 * (t_x10 - t0) / (t1 - t0);
            return (uint8_t)constrain((v + 5) / 10, 0L, 100L);
        }
    }
    return d[FAN_NPTS - 1];
}

uint8_t FanSmartBoost()                          // Smart: motor work 20 % or less (holding) -> nothing, 60 % -> FanBoost
{
    long w = (long)(FanLoadAcc >> 8);
    if (w <= 20) { return 0; }
    long v = (long)FanBoost * (w - 20) / 40;
    return (uint8_t)constrain(v, 0L, (long)FanBoost);
}

void WriteFan(uint8_t n)                         // one field, saved at once
{
    EEPROM.update(FAN_EE, 0xF5);
    if (n == 0) { EEPROM.update(FAN_EE + 1, FanMode); }
    else if (n == 1) { EEPROM.update(FAN_EE + 2, FanFixed); }
    else if (n == 2) { EEPROM.update(FAN_EE + 3, FanMinRun); }
    else if (n == 3) { EEPROM.update(FAN_EE + 4, FanHot); }
    else if (n == 4) { EEPROM.update(FAN_EE + 5, FanBoost); }
    else if (n >= 5 && n < 5 + FAN_NPTS) { EEPROM.update(FAN_EE + 6 + (n - 5), FanCurveT[n - 5]); }
    else if (n >= 10 && n < 10 + FAN_NPTS) { EEPROM.update(FAN_EE + 11 + (n - 10), FanCurveD[n - 10]); }
    FanValid = true;
}

void ReadFanSettings()                           // a board that never had them keeps the defaults above
{
    if (EEPROM.read(FAN_EE) != 0xF5) { return; }
    uint8_t v = EEPROM.read(FAN_EE + 1); if (v <= FAN_M_FULL) { FanMode = v; }
    v = EEPROM.read(FAN_EE + 2); if (v <= 100) { FanFixed = v; }
    v = EEPROM.read(FAN_EE + 3); if (v >= 10 && v <= 60) { FanMinRun = v; }
    v = EEPROM.read(FAN_EE + 4); if (v >= 40 && v <= 95) { FanHot = v; }
    v = EEPROM.read(FAN_EE + 5); if (v <= 100) { FanBoost = v; }
    for (uint8_t i = 0; i < FAN_NPTS; i++)
    {
        v = EEPROM.read(FAN_EE + 6 + i); if (v <= 120) { FanCurveT[i] = v; }
        v = EEPROM.read(FAN_EE + 11 + i); if (v <= 100) { FanCurveD[i] = v; }
    }
    FanValid = true;
}

void FanSetting(uint8_t n, int16_t v)            // [w v][kv n]
{
    if (n == 0 && v >= 0 && v <= FAN_M_FULL) { FanMode = (uint8_t)v; WriteFan(n); }
    else if (n == 1 && v >= 0 && v <= 100) { FanFixed = (uint8_t)v; WriteFan(n); }
    else if (n == 2 && v >= 10 && v <= 60) { FanMinRun = (uint8_t)v; WriteFan(n); }
    else if (n == 3 && v >= 40 && v <= 95) { FanHot = (uint8_t)v; WriteFan(n); }
    else if (n == 4 && v >= 0 && v <= 100) { FanBoost = (uint8_t)v; WriteFan(n); }
    else if (n >= 5 && n < 5 + FAN_NPTS && v >= 0 && v <= 120) { FanCurveT[n - 5] = (uint8_t)v; WriteFan(n); }
    else if (n >= 10 && n < 10 + FAN_NPTS && v >= 0 && v <= 100) { FanCurveD[n - 10] = (uint8_t)v; WriteFan(n); }
    else if (n == 16)                            // try this speed for 8 s (255: stop trying) - not saved
    {
        if (v >= 0 && v <= 100) { FanTryPct = (uint8_t)v; FanTryUntil = millis() + FAN_TRY_MS; FanCtlAt = 0; }
        else { FanTryUntil = 0; FanCtlAt = 0; }
    }
    else if (n == 17) { FanLostAt = 0; }         // look for the chip again now (if it isn't there)
}

void FanTask(unsigned long now);

void FanBegin()                                  // setup(), before WiFi: found? then a first speed at once
{
#if FAN_CTRL
    FanPresent = FP_LOOKED;
    if (!FanBusPulledUp()) { return; }           // no shield: A4/A5 stay inputs, nothing else happens
    FanPresent |= FP_PULLUP;
    Wire.begin();
    Wire.setClock(100000);
    Wire.setWireTimeout(3000);                   // never wait longer than 3 ms for the bus
    if (FanFindAdc() && FanAdcStart())
    {
        delay(12);                               // one conversion (8 ms) - setup() only
        uint8_t b[2];
        for (uint8_t i = 0; i < 3 && FanRead(FAN_ADC_ADDR, 0x00, b, 2); i++)
        {
            FanAdcSample((int16_t)((b[0] << 8) | b[1]));
            if (i < 2 && FanAdcStart()) { delay(12); } else { break; }
        }
    }
    if (FanFindChip())                           // writing the speed also stops its power-up watchdog
    {
        FanCtlAt = 0;
        FanTask(millis());                       // a first speed from the temperature (no ramp)
    }
    else { FanLostAt = millis(); }
#endif
}

void FanWatchdogPause()                          // before something that blocks loop() for seconds (a WiFi connect):
{                                                // the fan keeps its speed instead of going to full speed meanwhile
#if FAN_CTRL
    if ((FanPresent & FP_CHIP) && FanWdOn && FanWrite8(0x20, 0x40)) { FanWdOn = false; }   // loop() switches it on again
#endif
}

void FanControl(unsigned long now)               // once a second: the speed, from the mode and the temperature
{
    uint8_t want = 100, why = FAN_WHY_MODE;
    if (FanTempOk)                               // the curve's temperature only falls once it is 2 C cooler
    {
        if (FanCurveTemp_x10 == FAN_NO_TEMP || FanTemp_x10 > FanCurveTemp_x10) { FanCurveTemp_x10 = FanTemp_x10; }
        else if (FanTemp_x10 + FAN_HYST_X10 < FanCurveTemp_x10) { FanCurveTemp_x10 = FanTemp_x10 + FAN_HYST_X10; }
    }
    else { FanCurveTemp_x10 = FAN_NO_TEMP; }
    int16_t tc = FanCurveTemp_x10;
    switch (FanMode)
    {
        case FAN_M_QUIET: want = FanCurveAt(FanQuietT, FanQuietD, tc); break;
        case FAN_M_SMART: want = FanCurveAt(FanCurveT, FanCurveD, tc); { uint8_t b = FanSmartBoost(); if (b > want) { want = b; } } break;
        case FAN_M_CURVE: want = FanCurveAt(FanCurveT, FanCurveD, tc); break;
        case FAN_M_FIXED: want = FanFixed; break;
        default: want = 100; break;
    }
    if (FanTryUntil && (long)(FanTryUntil - now) > 0) { want = FanTryPct; why = FAN_WHY_TRY; }
    else { FanTryUntil = 0; }
    if (!FanTempOk) { want = 100; why = FAN_WHY_SENSOR; FanFault |= FANF_SENSOR; FanHotOn = false; }
    else
    {
        FanFault &= (uint8_t)~FANF_SENSOR;
        if (FanTemp_x10 >= (int16_t)FanHot * 10) { FanHotOn = true; }
        else if (FanTemp_x10 < ((int16_t)FanHot - FAN_HOT_HYST) * 10) { FanHotOn = false; }
        if (FanHotOn) { want = 100; why = FAN_WHY_HOT; }
    }
    if (FanHotOn) { FanFault |= FANF_HOT; } else { FanFault &= (uint8_t)~FANF_HOT; }
    if (want > 100) { want = 100; }
    if (want > 0 && want < FanMinRun) { want = FanMinRun; }
    FanTarget = want;
    uint8_t was = FanOut;
    bool atOnce = why == FAN_WHY_HOT || why == FAN_WHY_SENSOR || why == FAN_WHY_TRY || FanMode == FAN_M_FULL || FanCtlAt == 0;
    if (want >= FanOut)
    {
        int u = (int)FanOut + FAN_UP_STEP;
        if (u < (int)FanMinRun) { u = FanMinRun; }   // from standstill straight to the lowest running speed
        FanOut = (atOnce || u > (int)want) ? want : (uint8_t)u;
    }
    else
    {
        int o = atOnce ? want : (int)FanOut - FAN_DOWN_STEP;
        if (o < (int)want) { o = want; }
        if (want == 0 && o < (int)FanMinRun) { o = 0; }   // below the lowest running speed: off
        FanOut = (uint8_t)o;
    }
    if (was == 0 && FanOut > 0) { FanKickUntil = now + FAN_KICK_MS; }
    FanDrive = FanOut;
    if (FanKickUntil && (long)(FanKickUntil - now) > 0 && FanDrive < FAN_KICK_PCT) { FanDrive = FAN_KICK_PCT; why = FAN_WHY_KICK; }
    FanWhy = why;

    // does it turn?  From 30 % a fan must give speed pulses within 6 s; at 0 % (after 15 s) it should have slowed
    bool kicking = FanKickUntil && (long)(FanKickUntil - now) > 0;
    if (FanDrive >= FAN_STALL_PCT && !kicking && FanRpm == 0)
    {
        if (!FanStallSince) { FanStallSince = now; }
        if ((now - FanStallSince) >= FAN_STALL_MS && !(FanFault & FANF_STALL)) { FanFault |= FANF_STALL; if (FanStalls < 65535) { FanStalls++; } }
    }
    else { FanStallSince = 0; if (FanRpm > 0) { FanFault &= (uint8_t)~FANF_STALL; } }
    if (FanDrive >= 90 && FanRpm > 0)            // its top speed: what "it keeps turning at 0 %" is measured against
    {
        if (!FanFullSince) { FanFullSince = now; }
        if ((now - FanFullSince) >= 5000UL && FanRpm > FanRpmMax) { FanRpmMax = FanRpm; }
    }
    else { FanFullSince = 0; }
    if (FanDrive == 0 && FanRpmMax && FanRpm > (uint16_t)(FanRpmMax * 4UL / 5UL))
    {
        if (!FanNoPwmSince) { FanNoPwmSince = now; }
        if ((now - FanNoPwmSince) >= 15000UL) { FanFault |= FANF_NOPWM; }
    }
    else { FanNoPwmSince = 0; if (FanDrive == 0) { FanFault &= (uint8_t)~FANF_NOPWM; } }
}

void FanTask(unsigned long now)                  // loop(): at most one I2C transfer per 100 ms
{
#if FAN_CTRL
    if (!(FanPresent & FP_PULLUP)) { return; }
    if (!(FanPresent & FP_CHIP))                 // gone (or never answered): look again every 10 s
    {
        if (FanLostAt == 0 || (now - FanLostAt) >= 10000UL)
        {
            FanLostAt = now ? now : 1;
            if (!(FanPresent & FP_ADC)) { FanFindAdc(); }
            if (FanFindChip()) { FanCtlAt = 0; FanStep = 0; FanStepAt = now; }
        }
        return;
    }
    // motor work: the drive of every motor that is on, averaged (fast up, slow down: about 3 s / 60 s)
    static unsigned long loadAt = 0;
    if (now - loadAt >= 100UL)
    {
        loadAt = now;
        uint32_t sum = 0;
        for (uint8_t m = 0; m < NUM_MOTORS; m++) { if (Disable[m] == 0) { sum += (uint32_t)ReportPWM(m); } }
        uint32_t w = sum * 100UL * 256UL / (255UL * NUM_MOTORS);
        if (w > FanLoadAcc) { FanLoadAcc += (w - FanLoadAcc) / 30; } else { FanLoadAcc -= (FanLoadAcc - w) / 600; }
        unsigned long ld = (unsigned long)(FanLoadAcc >> 8);
        FanLoad = (uint8_t)(ld > 100UL ? 100UL : ld);
    }
    if (FanCtlAt == 0)                           // right after finding it: decide at once
    {
        FanControl(now);
        FanCtlAt = now ? now : 1;
        uint8_t set = (uint8_t)(((uint16_t)FanDrive * 255U + 50U) / 100U);
        if (FanWrite8(0x30, set)) { FanLastSet = set; FanLastWrite = now; }
        FanStep = 0; FanStepAt = now;
        return;
    }
    if (now - FanStepAt < 100UL) { return; }
    FanStepAt = now;
    uint8_t b[2];
    switch (FanStep)
    {
        case 0:                                  // start a temperature conversion
            if (FanPresent & FP_ADC) { if (!FanAdcStart() && FanAdcErr >= 5) { FanPresent &= (uint8_t)~FP_ADC; FanTempOk = false; FanTemp_x10 = FAN_NO_TEMP; } }
            else if ((now - FanLostAt) >= 10000UL) { FanLostAt = now; FanFindAdc(); }
            break;
        case 1:                                  // ... read it (100 ms later; it takes 8 ms)
            if (FanPresent & FP_ADC)
            {
                if (FanRead(FAN_ADC_ADDR, 0x00, b, 2)) { FanAdcSample((int16_t)((b[0] << 8) | b[1])); }
                else if (FanAdcErr >= 5) { FanPresent &= (uint8_t)~FP_ADC; FanTempOk = false; FanTemp_x10 = FAN_NO_TEMP; }
            }
            break;
        case 2:                                  // the fan's speed (reading 3Eh latches 3Fh)
            if (FanRead(FAN_ADDR, 0x3E, b, 2))
            {
                FanCount = (uint16_t)(((uint16_t)b[0] << 5) | (b[1] >> 3));
                unsigned long r = (FanCount == 0 || FanCount >= 0x1FF8) ? 0UL : 3932160UL / FanCount;   // 2-pole fan
                FanRpm = (uint16_t)(r > 65535UL ? 65535UL : r);
            }
            break;
        case 3:                                  // status (read to clear): bit7 its watchdog ran the fan at full speed
            if (FanRead(FAN_ADDR, 0x24, b, 1) && (b[0] & 0x80))
            {
                if (FanWatches < 65535) { FanWatches++; }
                FanFault |= FANF_WATCH;
                FanWdOn = false; FanLastSet = 255;   // set it up again below
            }
            break;
        case 4:                                  // decide, and write the speed when it changes (and every 2 s)
        {
            FanControl(now);
            FanCtlAt = now;
            uint8_t set = (uint8_t)(((uint16_t)FanDrive * 255U + 50U) / 100U);
            if (set != FanLastSet || (now - FanLastWrite) >= 2000UL)
            {
                if (FanWrite8(0x30, set)) { FanLastSet = set; FanLastWrite = now; }
            }
            break;
        }
        case 5:                                  // from now on its watchdog runs all the time: 4 s without a word
            if (!FanWdOn && FanWrite8(0x20, 0x60)) { FanWdOn = true; }   // from the board = full speed (DIS_TO kept)
            break;
        default: break;
    }
    FanStep = (uint8_t)((FanStep + 1) % 10);     // one round a second
    if (FanChipErr >= 5)                         // it stopped answering: look for it every 10 s
    {
        FanPresent &= (uint8_t)~FP_CHIP;
        FanFault |= FANF_LOST;
        FanLostAt = now ? now : 1;
        FanChipErr = 0;
        FanRpm = 0;
    }
#else
    (void)now;
#endif
}

#if ENABLE_WIFI
void SendDiag();
void SendImuInfo();                              // 2.1.1
void SendOtaFrame();
void OtaCommand(uint8_t a, uint8_t b);
#endif
void ImuCommand(uint8_t a, uint8_t b);
static inline uint8_t SensorState();
void UsbPageCommand(uint8_t n);
#if ENABLE_WIFI
void SendBoardPark();                            // 2.2.0b2
void SendFan();                                  // 2.2.0b3
#endif

// source 0 = USB (SimHub / SMC3Utils), 1 = TCP (smc3_scope.py).  Same command set on both.
// "Host alive" for the comms-timeout power reduction = any USB packet, or a position command over TCP
// (reading telemetry alone must not keep the rig at full power).
// 1.9.5: in USB page mode the USB commands are the page's: counted as the page's, never held for the seat set-up, and
// (as over WiFi) only its position commands keep the rig at full power.
unsigned long TcpLastTargetMillis = 0;

void ParseCommand(const unsigned int *buf, uint8_t source)
{
    bool isTarget = (buf[0] == 'A' || buf[0] == 'B' || buf[0] == 'C');
    bool usbPage = (source == 0 && UsbPage);
    bool fromPage = (source == 1 || usbPage);
    if ((source == 0 && !usbPage) || isTarget) { LastPacketMillis = millis(); }
    if (isTarget) { LastPosMillis = millis(); }
    if (fromPage && isTarget) { TcpLastTargetMillis = millis(); }
    if (source == 0 && !usbPage)
    {
        UsbFramesOk++;
        LastUsbPacketMillis = millis();
        if (isTarget) { UsbTargetFrames++; LastUsbTargetMillis = LastUsbPacketMillis; }
    }
    else
    {
        TcpFramesOk++;
    }
    (void)fromPage;                              // (only used with WiFi)
    ReplyTarget = source;
    unsigned int b1 = buf[1];
    unsigned int b2 = buf[2];
    int word = (int)((b1 * 256) + b2);

    if (isTarget && source == 0 && !usbPage && PageHolds())  // Seat setup is moving the seat: SimHub waits (1.9)
    {
        UsbHeldFrames++;
        ReplyTarget = 0;
        return;
    }

    switch (buf[0])
    {
        case 'A': SetTarget(0, word); BpSawTarget(0, source == 0 && !usbPage); break;   // 2.2.0b2: motion?
        case 'B': SetTarget(1, word); BpSawTarget(1, source == 0 && !usbPage); break;
        case 'C': SetTarget(2, word); BpSawTarget(2, source == 0 && !usbPage); break;

        case 'r':
            if (b1 == 'd')
            {
                switch (b2)
                {
                    case 'A': SendTwoValues('A', ReportFeedback(0), ReportGoal(0)); break;
                    case 'B': SendTwoValues('B', ReportFeedback(1), ReportGoal(1)); break;
                    case 'C': SendTwoValues('C', ReportFeedback(2), ReportGoal(2)); break;
                    case 'a': SendTwoValues('a', StatusByte(), ReportPWM(0)); break;
                    case 'b': SendTwoValues('b', StatusByte(), ReportPWM(1)); break;
                    case 'c': SendTwoValues('c', StatusByte(), ReportPWM(2)); break;
                    case 'D': SendValue('D', Kp_x100[0]); break;
                    case 'E': SendValue('E', Kp_x100[1]); break;
                    case 'F': SendValue('F', Kp_x100[2]); break;
                    case 'G': SendValue('G', Ki_x100[0]); break;
                    case 'H': SendValue('H', Ki_x100[1]); break;
                    case 'I': SendValue('I', Ki_x100[2]); break;
                    case 'J': SendValue('J', Kd_x100[0]); break;
                    case 'K': SendValue('K', Kd_x100[1]); break;
                    case 'L': SendValue('L', Kd_x100[2]); break;
                    case 'M': SendValue('M', Ks[0]); break;
                    case 'N': SendValue('N', Ks[1]); break;
                    case 'O': SendValue('O', Ks[2]); break;
                    case 'P': SendTwoValues('P', PWMoffset[0], PWMmax[0]); break;
                    case 'Q': SendTwoValues('Q', PWMoffset[1], PWMmax[1]); break;
                    case 'R': SendTwoValues('R', PWMoffset[2], PWMmax[2]); break;
                    case 'S': SendTwoValues('S', CutoffLimitMin[0], InputClipMin[0]); break;
                    case 'T': SendTwoValues('T', CutoffLimitMin[1], InputClipMin[1]); break;
                    case 'U': SendTwoValues('U', CutoffLimitMin[2], InputClipMin[2]); break;
                    case 'V': SendTwoValues('V', DeadZone[0], PWMrev[0]); break;
                    case 'W': SendTwoValues('W', DeadZone[1], PWMrev[1]); break;
                    case 'X': SendTwoValues('X', DeadZone[2], PWMrev[2]); break;
                    case 'Y': SendTwoValues('Y', StatusByte(), 0); break;
                    case 'Z': SendValue('Z', DeltaLoopCount()); break;
                    case '~': SendTwoValues('~', Timer1FreqkHz, Timer2FreqkHz); break;
                    case '$':                                              // new: worst ISR time in microseconds
                    {
                        uint32_t us = IsrCyclesMax / (F_CPU / 1000000UL);
                        IsrCyclesMax = 0;
                        SendValue('$', (int)constrain(us, 0UL, 65535UL));
                        break;
                    }
                    case 'f': SendTwoValues('f', SmoothShift, MaxRate / 100); break;   // 1.6: smoothing, max speed
                    case 'n': SendTwoValues('n', SERVO_STEPDIR ? 0 : QuietHold, QuietLevel); break;   // 2.2.1: quiet hold on, level
                    case '!': SendTwoValues('!', BuildFlags(), FW_VERSION_NUM); break; // 1.4: build flags + version
#if SERVO_STEPDIR
                    case 'q': SendTwoValues('q', ServoStateByte(), HomeFault | (HomeWant << 3)); break;   // 2.2: servo state
                    case 'p': SendValue('p', TravelPulses); break;                                         // 2.2: travel pulses
                    case 'g': SendValue('g', AccelK); break;                                               // 2.2: acceleration
                    case 'h': SendTwoValues('h', ServoFlags, HomeInputs()); break;                         // 2.2: flags, inputs
#endif
                    case 'l': SendTwoValues('l', LedView, LedFlags); break;            // 1.8: matrix view + flags
                    case 'i': SendTwoValues('i', SensorState(), TiltLimitDeg); break;  // 1.8: sensor state + tilt limit
#if ENABLE_WIFI
                    case 'd': if (fromPage) { SendDiag(); } break;         // 1.7: diagnostics frame (the page only)
                    case 'j': if (fromPage) { SendImuInfo(); } break;      // 2.1.1: the motion sensor link (the page only)
                    case 'u': if (fromPage) { SendOtaFrame(); } break;     // 1.9.2: update state + version text
                    case 'k': if (fromPage) { SendBoardPark(); } break;    // 2.2.0b2: park on the board
                    case 'v': if (fromPage) { SendFan(); } break;          // 2.2.0b3: the Motion Shield's fan
#endif
                    default: break;
                }
            }
            break;

        case 'D': Kp_x100[0] = word; break;
        case 'E': Kp_x100[1] = word; break;
        case 'F': Kp_x100[2] = word; break;
        case 'G': Ki_x100[0] = word; UpdatePIDLimits(); break;
        case 'H': Ki_x100[1] = word; UpdatePIDLimits(); break;
        case 'I': Ki_x100[2] = word; UpdatePIDLimits(); break;
        case 'J': Kd_x100[0] = word; break;
        case 'K': Kd_x100[1] = word; break;
        case 'L': Kd_x100[2] = word; break;
        case 'M': Ks[0] = word; break;
        case 'N': Ks[1] = word; break;
        case 'O': Ks[2] = word; break;
        case 'P': PWMoffset[0] = b1; PWMmax[0] = b2; break;
        case 'Q': PWMoffset[1] = b1; PWMmax[1] = b2; break;
        case 'R': PWMoffset[2] = b1; PWMmax[2] = b2; break;
        case 'S': CutoffLimitMin[0] = b1; CutoffLimitMax[0] = 1023 - b1; InputClipMin[0] = b2; InputClipMax[0] = 1023 - b2; UpdateLimits(); break;
        case 'T': CutoffLimitMin[1] = b1; CutoffLimitMax[1] = 1023 - b1; InputClipMin[1] = b2; InputClipMax[1] = 1023 - b2; UpdateLimits(); break;
        case 'U': CutoffLimitMin[2] = b1; CutoffLimitMax[2] = 1023 - b1; InputClipMin[2] = b2; InputClipMax[2] = 1023 - b2; UpdateLimits(); break;
        case 'V': DeadZone[0] = b1; PWMrev[0] = b2; break;
        case 'W': DeadZone[1] = b1; PWMrev[1] = b2; break;
        case 'X': DeadZone[2] = b1; PWMrev[2] = b2; break;
        case 'Z': PIDProcessDivider = constrain((int)b1, 1, 10); UpdateSmoothingRate(); break;
        case 'f': SmoothShift = (uint8_t)((b1 > 8) ? 8 : b1); MaxRate = b2 * 100; UpdateSmoothingRate(); break;   // 1.6
        case 'n':                                                // 2.2.1: quiet hold on / off, level - saved at once
            if (b2 >= 1 && b2 <= 3) { QuietLevel = (uint8_t)b2; }
            QuietHold = b1 ? 1 : 0;
            WriteQuietHold();
            break;
        case '~':
            if (b1 >= 1 && b1 <= 100) { Timer1FreqkHz = b1; }
            if (b2 >= 1 && b2 <= 100) { Timer2FreqkHz = b2; }
            ApplyPwmFrequencies();
            break;

        case 'l':                                                // 1.8: matrix view and flags, saved at once
            if (b1 <= 2)
            {
                LedView = b1;
                LedFlags = b2;                                   // 2.1: bits 2-4 = the idle animation (0 = the trace)
                WriteBoardSettings();
                bool simhub = LastUsbTargetMillis && (millis() - LastUsbTargetMillis) < 10000;
                if ((b2 & 1) && !simhub)                         // 2.1: show it now, for 15 s or until a position comes
                {
                    IdlePreviewFrom = millis(); IdlePreviewUntil = IdlePreviewFrom + 15000UL; IdleShowing = false;
                }
            }
            break;
        case 'i':                                                // 1.8: motion sensor
            ImuCommand(b1, b2);
            break;
        case 'w': ValueReg = (int16_t)(uint16_t)word; break;     // 1.9: value register for [k]
        case 'k':                                                // 1.9: seat set-up
            if (b1 == 'U') { if (source == 0) { UsbPageCommand((uint8_t)b2); } }   // 1.9.5: page on the USB cable
            else if (b1 == 'E')                                  // 1.9.7: restart the USB/WiFi chip (the page only)
            {
                // 2.0: never while SimHub is sending positions (a game is on), and not on the native port
                bool simhub = LastUsbTargetMillis && (millis() - LastUsbTargetMillis) < 10000;
                if ((source == 1 || usbPage) && (b2 == 1 || b2 == '1') && !simhub && !UsbNative) { ModuleRestartReq = true; ModuleRestartUsb = usbPage; }
            }
#if SERVO_STEPDIR
            else if (b1 == 'G' && b2 != '=')                     // 2.2: release the servos and home again (the page only)
            {
                if (fromPage && (b2 == 1 || b2 == '1')) { ServoRehome(); }
            }
#endif
            else if (b1 == 'b')                                  // 2.2.0b2: park on the board (the page only)
            {
                if (fromPage)
                {
                    if (b2 == 'P') { BpParkStart(BP_WHY_PAGE); }
                    else if (b2 == 'U') { BpUnparkStart(BP_WHY_PAGE); }
                    else if (b2 == 'S') { BpStopHere(); }
                    else if (b2 < 16) { BpSetting((uint8_t)b2, ValueReg); }
                }
            }
            else if (b1 == 'v')                                  // 2.2.0b3: the Motion Shield's fan (the page only)
            {
                if (fromPage && b2 < 32) { FanSetting((uint8_t)b2, ValueReg); }
            }
            else if (b1 == 'D' && b2 != '=')                     // 2.1.2: motor driver type (the page only)
            {
                if (fromPage) { DriverCommand((uint8_t)b2); }
            }
            else if (b1 == 'O')                                  // 2.0: who owns the USB connector (the page only)
            {
                if (fromPage) { UsbOwnerCommand((uint8_t)b2); }
            }
            else if (b1 == 'Z')                                  // 2.0: restart the board (the page only)
            {
                bool simhub = LastUsbTargetMillis && (millis() - LastUsbTargetMillis) < 10000;
                if (fromPage && b2 == 'R' && !simhub && !UpdateRunning()) { RebootReq = true; }
            }
            else { SeatCommand((uint8_t)b1, (uint8_t)b2); }
            break;
#if ENABLE_WIFI
        case 'x':                                                // 1.9: sensor acceleration + gyro frames
            if (b1 == 'e' && fromPage) { TelExtras = (b2 == '1' || b2 == 1); }
            break;
        case 'u':                                                // 1.9.2: firmware update (from the page only)
            if (source == 1) { OtaCommand((uint8_t)b1, (uint8_t)b2); }
            break;
#endif
        case 'm':
            if (b1 == 'o')
            {
                if (b2 >= '0' && b2 <= '3') { SerialFeedbackEnabled = b2 - '0'; }
            }
            break;
        case 's':
            if (b1 == 'a' && b2 == 'v') { WriteEEProm(); WriteSeatSetup(); }   // 1.9: the seat set-up too
            break;
        case 'v':
            if (b1 == 'e' && b2 == 'r') { SendValue('v', 70); }   // reports as v0.70 so SMC3Utils accepts it
            break;
        case 'd':
            if (b1 == 'i')                                       // new in 1.5: software stop
            {
                if (b2 == 's')
                {
                    for (uint8_t m = 0; m < NUM_MOTORS; m++) { DisableReason[m] = DIS_COMMAND; DisableMotor(m); }
                }
                else if (b2 >= '1' && b2 <= '3')
                {
                    DisableReason[b2 - '1'] = DIS_COMMAND;
                    DisableMotor(b2 - '1');
                }
            }
            break;
        case 'e':
            if (b1 == 'n')
            {
                if (BpState == BP_PARKED && (b2 == 'a' || (b2 >= '1' && b2 <= '3')))
                {
                    BpUnparkStart(BP_WHY_ENABLE);                // 2.2.0b2: parked by the board - rise evenly
                }
                else if (BpState != BP_RUN) { }                  // on the way down / up: the board finishes first
                else if (b2 == 'a') { EnableMotor(0); EnableMotor(1); EnableMotor(2); }
                else if (b2 == '1') { EnableMotor(0); }
                else if (b2 == '2') { EnableMotor(1); }
                else if (b2 == '3') { EnableMotor(2); }
            }
            break;
        default: break;
    }
    ReplyTarget = 0;
}

void CheckSerial()
{
    while (UsbPort->available())
    {
        if (BufferEnd == -1)
        {
            RxByte = UsbPort->read();
            if (RxByte != START_BYTE) { errorcount++; UsbBadBytes++; } else { BufferEnd = 0; }
        }
        else
        {
            RxByte = UsbPort->read();
            RxBuffer[BufferEnd] = RxByte;
            BufferEnd++;
            if (BufferEnd > 3)
            {
                if (RxBuffer[3] == END_BYTE) { ParseCommand(RxBuffer, 0); } else { errorcount++; UsbBadBytes += 5; }
                BufferEnd = -1;
            }
        }
    }
}

void SendMonitorData()
{
    if (SerialFeedbackEnabled < 1 || SerialFeedbackEnabled > 3) { return; }
    uint8_t m = SerialFeedbackEnabled - 1;
    SendTwoValues('A' + m, ReportFeedback(m), ReportGoal(m));
    SendTwoValues('a' + m, StatusByte(), ReportPWM(m));
}

//****************************************************************************************************************
//    WitMotion WT901C motion sensor (Serial1, 1.8).  11-byte packets: 0x55, type, 8 data bytes, checksum (sum of
//    the first 10).  Type 0x53 = angles: roll, pitch, yaw as int16 / 32768 * 180 degrees.  1.9 also reads 0x51 =
//    acceleration (/ 32768 * 16 g) + temperature (/ 100 C) and 0x52 = angular rate (/ 32768 * 2000 deg/s).  The board tries the
//    usual baud rates until packets with good checksums arrive.  Set-up commands are FF AA reg lo hi, after an
//    unlock (FF AA 69 88 B5), at least 100 ms apart.
//****************************************************************************************************************

static inline uint8_t SensorState()       // [rdi] byte 1
{
    uint8_t v = SensorFlags & 0x0F;
    if (SensorFresh()) { v |= 0x10; }
    if (ImuLastValid != 0 && (millis() - ImuLastValid) < 3000) { v |= 0x20; }
#if IMU_PORT
    if (ImuCmdN > 0) { v |= 0x40; }
#endif
    unsigned long now = millis();                // 1.9: acceleration and gyro arriving too
    if (ImuAccMillis != 0 && ImuGyroMillis != 0 && (now - ImuAccMillis) < 500 && (now - ImuGyroMillis) < 500) { v |= 0x80; }
    return v;
}

static inline float Wrap180(float a)
{
    while (a >= 180.0f) { a -= 360.0f; }
    while (a < -180.0f) { a += 360.0f; }
    return a;
}

void UpdateSeatAngles()
{
    float r = Wrap180(ImuRawRoll - LevelRoll_x100 / 100.0f);
    float p = Wrap180(ImuRawPitch - LevelPitch_x100 / 100.0f);
    if (SensorFlags & 2) { float t = r; r = p; p = t; }
    if (SensorFlags & 4) { r = -r; }
    if (SensorFlags & 8) { p = -p; }
    SeatRoll = r;
    SeatPitch = p;
}

// Tilt limits: three angle packets in a row past a limit stop every motor (E4).  Enable motors again from the
// page (or [ena]) once the cause is fixed; the check pauses 1.5 s after enabling so the seat can come back.
// 1.9: a limit for each direction (0 = none) - roll right/left, front up/down.
void CheckTilt(unsigned long now)
{
    bool any = TiltLim_x10[0] || TiltLim_x10[1] || TiltLim_x10[2] || TiltLim_x10[3];
    if (AnySoftStart() || ParkMask) { TiltGraceUntil = now + 1500; }   // 1.9.1: the seat is still creeping back - wait for
                                                // it (2.1.1: and no tilt limit while the page parks the seat)
    if (!(SensorFlags & 1) || !any || (long)(now - TiltGraceUntil) < 0) { TiltHits = 0; return; }
    bool past = (TiltLim_x10[0] && SeatRoll  >  TiltLim_x10[0] * 0.1f) || (TiltLim_x10[1] && SeatRoll  < -TiltLim_x10[1] * 0.1f)
             || (TiltLim_x10[2] && SeatPitch >  TiltLim_x10[2] * 0.1f) || (TiltLim_x10[3] && SeatPitch < -TiltLim_x10[3] * 0.1f);
    if (!past) { TiltHits = 0; return; }
    if (++TiltHits < 3) { return; }
    TiltHits = 0;
    bool hit = false;
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        if (Disable[m] == 0) { hit = true; DisableReason[m] = DIS_TILT; DisableMotor(m); }
    }
    if (hit && TiltTrips < 65535) { TiltTrips++; }
}

#if IMU_PORT
void ImuSetBaud(uint8_t idx)
{
    ImuBaudIdx = idx % IMU_NBAUDS;
    Serial1.end();
    Serial1.begin(ImuBauds[ImuBaudIdx]);
    RaiseSerialRxPriority();                     // 1.9.6
    ImuBaudSince = millis();
}

void PollImu()
{
    static uint8_t buf[11];
    static uint8_t n = 0;
    static uint8_t goodRun = 0;                 // good packets in a row: one alone could be noise at the wrong baud
    int budget = 128;                           // never spend long here, whatever arrives

    while (Serial1.available() && budget-- > 0)
    {
        uint8_t c = Serial1.read();
        ImuRxBytes++;                           // 2.1.1: at any baud rate - tells a silent sensor from a wrong rate
        if (n == 0)
        {
            if (c == 0x55) { buf[n++] = c; }
            continue;
        }
        buf[n++] = c;
        if (n == 2 && (c < 0x50 || c > 0x5F)) { n = (c == 0x55) ? 1 : 0; continue; }   // not a packet type: resync
        if (n < 11) { continue; }
        n = 0;

        uint8_t sum = 0;
        for (uint8_t i = 0; i < 10; i++) { sum += buf[i]; }
        if (sum != buf[10]) { if (ImuBadSums < 65535) { ImuBadSums++; } goodRun = 0; continue; }
        if (goodRun < 255) { goodRun++; }
        if (goodRun < 2) { continue; }

        unsigned long now = millis();
        ImuLastValid = now;
        ImuPackets++;
        ImuTypesSeen |= (uint16_t)(1u << (buf[1] - 0x50));   // 2.1.1: which kinds the sensor sends
        if (buf[1] == 0x53)
        {
            int16_t r = (int16_t)((buf[3] << 8) | buf[2]);
            int16_t p = (int16_t)((buf[5] << 8) | buf[4]);
            int16_t y = (int16_t)((buf[7] << 8) | buf[6]);
            ImuRawRoll  = r / 32768.0f * 180.0f;
            ImuRawPitch = p / 32768.0f * 180.0f;
            ImuYaw      = y / 32768.0f * 180.0f;
            ImuLastMillis = now;
            ImuAngleCount++;
            UpdateSeatAngles();
            CheckTilt(now);
        }
        else if (buf[1] == 0x51)                // 1.9: acceleration (x, y, z / 32768 * 16 g) and temperature
        {
            for (uint8_t i = 0; i < 3; i++) { ImuAcc[i] = (int16_t)((buf[3 + 2 * i] << 8) | buf[2 + 2 * i]); }
            ImuTemp_x100 = (int16_t)((buf[9] << 8) | buf[8]);
            ImuAccMillis = now;
            ImuAccCount++;
            float ax = ImuAcc[0], ay = ImuAcc[1], az = ImuAcc[2];
            float dev = sqrtf(ax * ax + ay * ay + az * az) * (1000.0f / 2048.0f) - 1000.0f;   // 2048 = 1 g
            if (dev < 0) { dev = -dev; }
            uint16_t mg = (dev > 65000.0f) ? 65000 : (uint16_t)dev;
            if (mg > AccPeak_mg) { AccPeak_mg = mg; }
            if (AccBurstN < 255) { AccBurstN++; }
        }
        else if (buf[1] == 0x52)                // 1.9: angular rate (x, y, z / 32768 * 2000 deg/s)
        {
            for (uint8_t i = 0; i < 3; i++) { ImuGyro[i] = (int16_t)((buf[3 + 2 * i] << 8) | buf[2 + 2 * i]); }
            ImuGyroMillis = now;
            ImuGyroCount++;
        }
    }
}

void ImuQueue(uint8_t reg, uint16_t val)
{
    if (ImuCmdN >= 12) { return; }
    uint8_t *c = ImuCmd[ImuCmdN++];
    c[0] = 0xFF; c[1] = 0xAA; c[2] = reg; c[3] = (uint8_t)(val & 0xFF); c[4] = (uint8_t)(val >> 8);
}

// Output angles only (1100 bytes/s at 100 Hz), or - 1.9, for smc3_scope's 3D view - angles, gyro and acceleration
// (3300 bytes/s: a 150 ms hold-up of loop() by a WiFi call still fits the 512-byte receive buffer; a longer one
// costs a few packets, nothing else).  rateCode (WitMotion: 0x06 10 Hz, 0x08 50 Hz, 0x09 100 Hz, 0x0B 200 Hz),
// 115200 baud, saved in the sensor.  Needs D1 -> MAX3232 -> sensor RX.  Saved at the old baud and again at the
// new one, because sensors differ in when the new baud rate takes effect.
void ImuStartSetup(uint8_t rateCode, bool all)
{
    if (ImuCmdN > 0) { return; }
    if (rateCode < 0x01 || rateCode > 0x0B) { rateCode = 0x09; }
    ImuCmdPos = 0;
    ImuQueue(0x69, 0xB588);                     // unlock
    ImuQueue(0x02, all ? 0x000E : 0x0008);      // output: angles (0x53), + acceleration (0x51) and gyro (0x52)
    ImuQueue(0x03, rateCode);                   // output rate
    ImuQueue(0x00, 0x0000);                     // save
    ImuQueue(0x69, 0xB588);
    ImuQueue(0x04, 0x0006);                     // 115200 baud
    ImuQueue(0x00, 0x0000);                     // save (sensors that switch on save)
    ImuCmdBaudSwitchAt = (int8_t)ImuCmdN;
    ImuQueue(0x69, 0xB588);                     // ... and again at 115200 (sensors that switch at once) - 2.1.1:
    ImuQueue(0x02, all ? 0x000E : 0x0008);      // the output and the rate too, in case the sensor dropped them
    ImuQueue(0x03, rateCode);
    ImuQueue(0x00, 0x0000);
    ImuSetupState = 1;
    ImuCmdLast = millis();
}

void ServiceImu(unsigned long now)
{
    if (now - ImuRateSince >= 1000)
    {
        ImuRateSince = now;
        ImuRateHz = ImuAngleCount;
        ImuAngleCount = 0;
        ImuAccHz = ImuAccCount;   ImuAccCount = 0;
        ImuGyroHz = ImuGyroCount; ImuGyroCount = 0;
    }

    if (ImuCmdN > 0)                            // set-up in progress
    {
        if (now - ImuCmdLast >= 120)
        {
            if ((int8_t)ImuCmdPos == ImuCmdBaudSwitchAt) { ImuSetBaud(IMU_FAST_BAUD_IDX); }
            Serial1.write(ImuCmd[ImuCmdPos], 5);
            ImuCmdPos++;
            ImuCmdLast = now;
            if (ImuCmdPos >= ImuCmdN)
            {
                ImuCmdN = 0;
                ImuCmdPos = 0;
                ImuCmdBaudSwitchAt = -1;
                ImuSetupState = 3;
                ImuLockedSince = 0;             // 2.1.1: found afresh at the new rate (not counted as lost)
                ImuScanUntil = now + 30000;     // if it didn't take, find the sensor again wherever it is
                ImuBaudSince = now;
            }
        }
        return;
    }

    // 2.1.1: the age is signed.  loop() took "now" before PollImu() stamped the packets with millis(), so the last
    // one can be a millisecond newer than "now"; unsigned, now - ImuLastValid then wrapped to ~49 days, the sensor
    // looked silent and the board went looking for it at the next baud rate - every few seconds while it may scan.
    long age = (long)(now - ImuLastValid);
    bool locked = ImuLastValid != 0 && age < 3000 && (long)(ImuLastValid - ImuBaudSince) > 0;
    if (locked)
    {
        if (ImuLockedSince == 0) { ImuLockedSince = now ? now : 1; ImuLockedIdx = ImuBaudIdx; }
        static uint8_t savedIdx = 255;
        if (savedIdx != ImuBaudIdx && EEPROM.read(65) != ImuBaudIdx && EEPROM.read(56) == 0xA6)
        {
            EEPROM.update(65, ImuBaudIdx);      // start at this baud rate next time
        }
        savedIdx = ImuBaudIdx;
        return;
    }
    if (ImuLockedSince != 0)                    // 2.1.1: it had the sensor and lost it
    {
        ImuLockedSince = 0;
        if (ImuLockLosses < 65535) { ImuLockLosses++; }
    }
    // Not receiving: try the next baud rate - while the sensor is switched on, for the first minute after
    // power-up, or for 30 s after the page asked.
    bool scan = (SensorFlags & 1) || now < 60000UL || (long)(ImuScanUntil - now) > 0;
    if (scan && now - ImuBaudSince >= 1500)
    {
        ImuSetBaud(ImuBaudIdx + 1);
        if (ImuScanSteps < 65535) { ImuScanSteps++; }
    }
}
#endif // IMU_PORT

// [i a b]: a < 16 -> sensor flags a and tilt limit b (degrees, 0 = off).  a = 'L' level now, 'C' clear the
// level, 'S' set the sensor to rate code b (0 = 100 Hz) at 115200 baud, 'R' search for the sensor again.
void ImuCommand(uint8_t a, uint8_t b)
{
    if (a < 16)
    {
        SensorFlags = a;
        if (b != 255)                            // 1.8's single limit: all four directions (255 = leave them, 1.9)
        {
            uint8_t t = (b <= 60) ? b : 60;
            for (uint8_t d = 0; d < 4; d++) { TiltLim_x10[d] = (int16_t)t * 10; }
            UpdateLimits();
            if (EEPROM.read(SEAT_EE) == 0xB9) { WriteSeatSetup(); }
        }
        UpdateSeatAngles();
        WriteBoardSettings();
    }
    else if (a == 'L')
    {
        if (!SensorFresh()) { return; }
        LevelRoll_x100 = (int16_t)(ImuRawRoll * 100.0f);
        LevelPitch_x100 = (int16_t)(ImuRawPitch * 100.0f);
        UpdateSeatAngles();
        WriteBoardSettings();
    }
    else if (a == 'C')
    {
        LevelRoll_x100 = 0;
        LevelPitch_x100 = 0;
        UpdateSeatAngles();
        WriteBoardSettings();
    }
#if IMU_PORT
    else if (a == 'S')
    {
        // 2.1.1: only to a sensor the board is receiving now - the commands go out at the board's baud rate, and while
        // it is still looking that is the wrong one (the sensor ignores them, or takes only some)
        if (ImuCmdN > 0) { return; }
        if (ImuLockedSince == 0) { ImuSetupState = 2; return; }
        // b = 0: 100 Hz, angles only (1.8).  1.9: low nibble = WitMotion rate code, bit6 = angles + gyro + acceleration
        if (b == 0) { ImuStartSetup(0x09, false); }
        else        { ImuStartSetup((b & 0x0F) ? (b & 0x0F) : 0x09, (b & 0x40) != 0); }
    }
    else if (a == 'R')
    {
        ImuScanUntil = millis() + 30000;        // a sensor that is already found stays found
    }
#endif
}

//****************************************************************************************************************
//    WiFi: TCP server for telemetry out / SMC3 commands in
//
//    Telemetry frame (little-endian):  'S' 'M' '3' 'T', uint8 version(1), uint8 sampleCount, then per sample:
//      uint32 millis
//      3 x { int16 target(0-1023), int16 goal(Q4), int16 feedback(Q4), int16 pid(Q4, signed, before PWMmin) }
//      uint8 statusByte, uint8 powerScale, int16 roll*100, int16 pitch*100, int16 yaw*100 (seat angles from the
//      motion sensor, levelled and turned to its mounting; -32768 = no data), uint16 isrMaxMicros
//    = 38 bytes per sample.  Commands from the client use the exact SMC3 "[xyz]" format; replies to [rd?]
//    go back over the same connection.
//    1.9, after [xe1] only: every burst is followed by 'S' 'M' '3' 'X', uint8 version (1), uint8 length (18), then
//      int16 acceleration x, y, z (raw, / 32768 * 16 g), int16 gyro x, y, z (raw, / 32768 * 2000 deg/s),
//      int16 temperature x100, uint16 biggest |acceleration| - 1 g since the last burst (milli-g),
//      uint8 flags (bit0 acceleration fresh, bit1 gyro fresh), uint8 acceleration packets since the last burst.
//****************************************************************************************************************

#if ENABLE_WIFI

static inline void Put16(uint8_t *p, int v)  { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)((v >> 8) & 0xFF); }
static inline void Put32(uint8_t *p, uint32_t v) { p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; p[2] = (v >> 16) & 0xFF; p[3] = (v >> 24) & 0xFF; }

bool ReadIpText();

// ---- WiFi memory (1.9.2) ----

static inline bool SketchHasWifi()             // the sketch has a real network name, not the placeholder
{
    return WIFI_SSID[0] != 0 && strcmp(WIFI_SSID, "YourNetworkName") != 0;
}

void ReadWifiMemory()
{
    WifiMem = false;
    if (EEPROM.read(WIFI_EE) != 0xC7) { return; }
    uint8_t n = EEPROM.read(WIFI_EE + 1), k = EEPROM.read(WIFI_EE_PASS);
    if (n == 0 || n > 32 || k > 64) { return; }
    for (uint8_t i = 0; i < n; i++) { WifiMemSsid[i] = (char)EEPROM.read(WIFI_EE + 2 + i); }
    WifiMemSsid[n] = 0;
    for (uint8_t i = 0; i < k; i++) { WifiMemPass[i] = (char)EEPROM.read(WIFI_EE_PASS + 1 + i); }
    WifiMemPass[k] = 0;
    WifiMem = true;
}

void WriteWifiMemory(const char *ssid, const char *pass)
{
    size_t n = strlen(ssid), k = strlen(pass);
    if (n == 0 || n > 32 || k > 64) { return; }
    if (WifiMem && strcmp(ssid, WifiMemSsid) == 0 && strcmp(pass, WifiMemPass) == 0) { return; }   // nothing new
    EEPROM.update(WIFI_EE, 0);                  // not valid while it is being written
    EEPROM.update(WIFI_EE + 1, (uint8_t)n);
    for (size_t i = 0; i < n; i++) { EEPROM.update(WIFI_EE + 2 + (int)i, (uint8_t)ssid[i]); }
    EEPROM.update(WIFI_EE_PASS, (uint8_t)k);
    for (size_t i = 0; i < k; i++) { EEPROM.update(WIFI_EE_PASS + 1 + (int)i, (uint8_t)pass[i]); }
    EEPROM.update(WIFI_EE, 0xC7);
    strcpy(WifiMemSsid, ssid);
    strcpy(WifiMemPass, pass);
    WifiMem = true;
}

uint32_t ParseWifiFw(const char *s)            // "0.5.2" -> 0x000502; 0 = unknown ("99.99.99" = no answer)
{
    uint32_t part[3] = {0, 0, 0};
    uint8_t i = 0;
    bool digit = false;
    for (; s && *s && i < 3; s++)
    {
        if (*s >= '0' && *s <= '9') { part[i] = part[i] * 10 + (uint32_t)(*s - '0'); digit = true; if (part[i] > 255) { return 0; } }
        else if (*s == '.') { i++; }
        else { break; }
    }
    if (!digit || part[0] >= 99) { return 0; }
    return (part[0] << 16) | (part[1] << 8) | part[2];
}

bool ConnectWifi()
{
    WifiLastAttempt = millis();
    if (WiFi.status() == WL_NO_MODULE)
    {
        strcpy(WifiText, "E0");
        WifiUp = false;
        return false;
    }
    if (WifiFw == 0) { WifiFw = ParseWifiFw(WiFi.firmwareVersion()); }   // 1.9.2: for the firmware update
    WiFi.setHostname(WIFI_HOSTNAME);
#if WIFI_STATIC_IP
    WiFi.config(IPAddress(WIFI_IP), IPAddress(WIFI_DNS), IPAddress(WIFI_GATEWAY), IPAddress(WIFI_SUBNET));
#endif
    WiFi.setTimeout(WIFI_CONNECT_TIMEOUT_MS);
    // 1.9.2: the sketch's name and password first (remembered once they work), then the remembered ones - so a build
    // that still has the placeholders, or an old password, keeps the board on the network
    int st = WL_CONNECT_FAILED;
    bool sketch = SketchHasWifi();
    if (sketch)
    {
        st = WiFi.begin(WIFI_SSID, WIFI_PASS);
        if (st == WL_CONNECTED) { WifiFrom = 0; WriteWifiMemory(WIFI_SSID, WIFI_PASS); }
    }
    if (st != WL_CONNECTED && WifiMem && !(sketch && strcmp(WifiMemSsid, WIFI_SSID) == 0 && strcmp(WifiMemPass, WIFI_PASS) == 0))
    {
        st = WiFi.begin(WifiMemSsid, WifiMemPass);
        if (st == WL_CONNECTED) { WifiFrom = 1; }
    }
    if (st != WL_CONNECTED)
    {
        strcpy(WifiText, "E9");
        WifiUp = false;
        return false;
    }

    // The module says "connected" as soon as it has joined the access point, before DHCP has finished,
    // so localIP() returns 0.0.0.0 for a while.  Poll until a real address shows up.
    unsigned long t0 = millis();
    bool haveIp = false;
    while (!haveIp && (millis() - t0) < WIFI_DHCP_TIMEOUT_MS)
    {
        haveIp = ReadIpText();
        if (!haveIp) { delay(250); }
    }
    if (!haveIp) { strcpy(WifiText, "E8"); }    // joined, no lease yet - ServiceNetwork() keeps checking

    WifiUp = true;
    TcpServer.begin();
    return true;
}

// Reads the current address into WifiText.  Returns false (and leaves WifiText alone) while it is 0.0.0.0.
bool ReadIpText()
{
    IPAddress ip = WiFi.localIP();
    if (ip[0] == 0 && ip[1] == 0 && ip[2] == 0 && ip[3] == 0) { return false; }
    snprintf(WifiText, sizeof(WifiText), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
    return true;
}

// 1.9.5: to the page, wherever it is - the USB cable in page mode, else the WiFi client
bool PageWrite(const uint8_t *buf, size_t n)
{
    if (UsbPage) { UsbWrite(buf, n); return true; }
    if (!ClientUp) { return false; }
    if (TcpClient.write(buf, n) == 0) { ClientUp = false; return false; }
    return true;
}

void TelemetrySample(unsigned long now)
{
    if (TelCount >= TEL_MAX_SAMPLES) { return; }
    uint8_t *p = TelBuf + 6 + TelCount * TEL_SAMPLE_BYTES;
    Put32(p, (uint32_t)now); p += 4;
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        Put16(p, Target[m]);     p += 2;
        Put16(p, Goal_q[m]);     p += 2;
        Put16(p, Feedback_q[m]); p += 2;
        Put16(p, PWMpid_q[m]);   p += 2;
    }
    *p++ = (uint8_t)StatusByte();
    *p++ = PowerScale;
    if (SensorFresh())                           // seat angles x100; -32768 = no sensor data (1.8)
    {
        Put16(p, (int)constrain(SeatRoll * 100.0f, -32767.0f, 32767.0f));  p += 2;
        Put16(p, (int)constrain(SeatPitch * 100.0f, -32767.0f, 32767.0f)); p += 2;
        Put16(p, (int)constrain(ImuYaw * 100.0f, -32767.0f, 32767.0f));    p += 2;
    }
    else
    {
        Put16(p, -32768); p += 2;
        Put16(p, -32768); p += 2;
        Put16(p, -32768); p += 2;
    }
    uint32_t us = IsrCyclesMax / (F_CPU / 1000000UL);
    Put16(p, (int)(us > 65535 ? 65535 : us));
    TelCount++;
}

void TelemetrySend()
{
    if (TelCount == 0) { return; }
    TelBuf[0] = 'S'; TelBuf[1] = 'M'; TelBuf[2] = '3'; TelBuf[3] = 'T';
    TelBuf[4] = 1;
    TelBuf[5] = TelCount;
    size_t n = 6 + (size_t)TelCount * TEL_SAMPLE_BYTES;
    if (TelExtras)                               // 1.9: the sensor's acceleration and gyro, in the same write
    {
        uint8_t *x = TelBuf + n;
        unsigned long now = millis();
        x[0] = 'S'; x[1] = 'M'; x[2] = '3'; x[3] = 'X'; x[4] = 1; x[5] = TEL_EXTRA_BYTES;
        uint8_t *p = x + 6;
        for (uint8_t i = 0; i < 3; i++) { Put16(p, ImuAcc[i]);  p += 2; }
        for (uint8_t i = 0; i < 3; i++) { Put16(p, ImuGyro[i]); p += 2; }
        Put16(p, ImuTemp_x100); p += 2;
        Put16(p, AccPeak_mg);   p += 2;
        uint8_t fl = 0;
        if (ImuAccMillis != 0 && (now - ImuAccMillis) < 500)   { fl |= 1; }
        if (ImuGyroMillis != 0 && (now - ImuGyroMillis) < 500) { fl |= 2; }
        *p++ = fl;
        *p++ = AccBurstN;
        n += 6 + TEL_EXTRA_BYTES;
    }
    AccPeak_mg = 0;                              // per burst, sent or not
    AccBurstN = 0;
    PageWrite(TelBuf, n);
    TelCount = 0;
}

// [rdd] -> one "SM3D" frame, little-endian:  'S' 'M' '3' 'D', uint8 version (1), uint8 payload length, then
//   uint32 millis | uint8 RSTSR0, RSTSR1, RSTSR2 as found at boot | uint8 flags: bit0 = cold/warm flag usable,
//   bits1-2 = SMC3Utils monitor mode | uint32 USB commands ok, USB position commands, USB bytes thrown away,
//   WiFi commands ok | uint16 ms since the last USB command, ms since the last USB position command
//   (65535 = longer, or never) | uint32 longest loop() pass in us since the last [rdd] | int8 WiFi RSSI dBm |
//   uint8 build flags | uint8 firmware number | per motor: uint8 why it is off (0 on, 1 cutoff, 2 command,
//   3 boot), uint16 cutoff trips, int16 pot (0-1023) at the last trip or -1, uint16 pot glitches, uint16 biggest
//   one-cycle pot change since the last [rdd] (Q4), uint16 lowest and highest pot reading since then (Q4) |
//   uint8 n, then EEPROM bytes 0..n-1.
//   Version 2 (1.8) adds, after the EEPROM copy:  uint8 sensor state ([rdi] byte 1), uint8 tilt limit, uint8 baud
//   index, uint32 baud, uint16 angle packets in the last second, uint32 good packets, uint16 bad checksums,
//   uint16 ms since the last angle packet (65535 = longer/never), int16 raw roll, raw pitch, yaw (x100),
//   int16 level roll, level pitch (x100), uint16 tilt trips, uint8 matrix view, uint8 matrix flags,
//   uint8 error code on the matrix (255 = none).
//   Version 3 (1.9) adds:  per motor int16 level trim, travel low, travel high, end stop low, end stop high |
//   int16 tilt limits x10 (roll +, roll -, pitch +, pitch -) | uint8 flags: bit0 seat set-up saved (what runs is in
//   EEPROM), bit1 a seat set-up is in EEPROM, bit2 "SM3X" frames on, bit3 the page holds the seat | uint32 SimHub
//   position commands ignored while the page held the seat | uint16 acceleration and gyro packets in the last
//   second | int16 raw acceleration x, y, z, raw gyro x, y, z, temperature x100.
//   Version 4 (1.9.1) adds:  uint16 soft-start speed (counts/s, 0 = off) | uint8 motors still creeping (bit n =
//   motor n+1).
//   1.9.5: flags bit4 = USB page mode on.
//   Version 6 (1.9.8) adds:  uint8 USB/WiFi chip restarts ([kE1]) since boot | uint16 seconds since the last one
//   (65535 = never) | uint8 tenths of a second after it when the chip answered the handshake again (0 = not yet)
//   | uint8 WiFi tries since it (low nibble) and the last result (high nibble: 0 none yet, 1 joined, 2 failed,
//   3 no module, 4 the chip doesn't answer).  The payload is 255 bytes now - the frame's limit.
// Only ever sent to the page (the WiFi client, or USB in page mode), so SimHub and SMC3Utils on USB never see it.
uint8_t MatrixError();
int8_t  LastRssi = -127;                         // 1.9.5: in USB page mode the last reading is sent (no WiFi calls)

void SendDiag()
{
    uint8_t buf[6 + 255];
    uint8_t *p = buf + 6;
    unsigned long now = millis();
    Put32(p, (uint32_t)now); p += 4;
    *p++ = ResetFlags[0]; *p++ = ResetFlags[1]; *p++ = ResetFlags[2];
    *p++ = (uint8_t)(ResetCwsfOk | ((SerialFeedbackEnabled & 3) << 1));
    Put32(p, UsbFramesOk);     p += 4;
    Put32(p, UsbTargetFrames); p += 4;
    Put32(p, UsbBadBytes);     p += 4;
    Put32(p, TcpFramesOk);     p += 4;
    unsigned long a = LastUsbPacketMillis ? (now - LastUsbPacketMillis) : 65535UL;
    unsigned long b = LastUsbTargetMillis ? (now - LastUsbTargetMillis) : 65535UL;
    Put16(p, (int)(a > 65535UL ? 65535UL : a)); p += 2;
    Put16(p, (int)(b > 65535UL ? 65535UL : b)); p += 2;
    Put32(p, LoopMaxUs); p += 4;
    LoopMaxUs = 0;
    if (!UsbPage)
    {
        int32_t rssi = WiFi.RSSI();               // one modem round-trip, only when asked
        if (rssi < -127) { rssi = -127; } else if (rssi > 0) { rssi = 0; }
        LastRssi = (int8_t)rssi;
    }
    *p++ = (uint8_t)LastRssi;
    *p++ = (uint8_t)BuildFlags();
    *p++ = (uint8_t)FW_VERSION_NUM;
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        *p++ = DisableReason[m];
        Put16(p, CutoffTrips[m]);  p += 2;
        Put16(p, CutoffAtFb[m]);   p += 2;
        Put16(p, PotJumps[m]);     p += 2;
        Put16(p, PotJumpMax_q[m]); p += 2;
        Put16(p, FbMin_q[m]);      p += 2;
        Put16(p, FbMax_q[m]);      p += 2;
        int fb = Feedback_q[m];                    // start a new interval for the per-read values
        if (fb < 0) { fb = 0; }                    // (2.2 servo build: below zero while homing)
        PotJumpMax_q[m] = 0;
        FbMin_q[m] = fb;
        FbMax_q[m] = fb;
    }
    *p++ = 72;
    for (int i = 0; i < 72; i++) { *p++ = EEPROM.read(i); }
    *p++ = SensorState();
    *p++ = TiltLimitDeg;
#if IMU_PORT
    *p++ = ImuBaudIdx;
    Put32(p, ImuBauds[ImuBaudIdx]); p += 4;
#else
    *p++ = 255;
    Put32(p, 0); p += 4;
#endif
    Put16(p, ImuRateHz); p += 2;
    Put32(p, ImuPackets); p += 4;
    Put16(p, ImuBadSums); p += 2;
    unsigned long age = ImuLastMillis ? (now - ImuLastMillis) : 65535UL;
    Put16(p, (int)(age > 65535UL ? 65535UL : age)); p += 2;
    Put16(p, (int)constrain(ImuRawRoll * 100.0f, -32767.0f, 32767.0f));  p += 2;
    Put16(p, (int)constrain(ImuRawPitch * 100.0f, -32767.0f, 32767.0f)); p += 2;
    Put16(p, (int)constrain(ImuYaw * 100.0f, -32767.0f, 32767.0f));      p += 2;
    Put16(p, LevelRoll_x100);  p += 2;
    Put16(p, LevelPitch_x100); p += 2;
    Put16(p, TiltTrips); p += 2;
    *p++ = LedView;
    *p++ = LedFlags;
    *p++ = MatrixError();
    for (uint8_t m = 0; m < NUM_MOTORS; m++)       // version 3 (1.9): seat set-up and the rest of the sensor
    {
        Put16(p, Trim[m]);     p += 2;
        Put16(p, TravelLo[m]); p += 2;
        Put16(p, TravelHi[m]); p += 2;
        Put16(p, EndLo[m]);    p += 2;
        Put16(p, EndHi[m]);    p += 2;
    }
    for (uint8_t d = 0; d < 4; d++) { Put16(p, TiltLim_x10[d]); p += 2; }
    uint8_t fl = 0;
    if (SeatSetupSaved()) { fl |= 1; }
    if (EEPROM.read(SEAT_EE) == 0xB9) { fl |= 2; }
    if (TelExtras) { fl |= 4; }
    if (PageHolds()) { fl |= 8; }
    if (UsbPage) { fl |= 16; }
    if (ParkMask) { fl |= 32; }                  // 2.1.1: park mode on
    *p++ = fl;
    Put32(p, UsbHeldFrames); p += 4;
    Put16(p, ImuAccHz);  p += 2;
    Put16(p, ImuGyroHz); p += 2;
    for (uint8_t i = 0; i < 3; i++) { Put16(p, ImuAcc[i]);  p += 2; }
    for (uint8_t i = 0; i < 3; i++) { Put16(p, ImuGyro[i]); p += 2; }
    Put16(p, ImuTemp_x100); p += 2;
    Put16(p, (int)SoftRate); p += 2;            // version 4 (1.9.1): soft start
    uint8_t cr = 0;
    for (uint8_t m = 0; m < NUM_MOTORS; m++) { if (Creeping(m)) { cr |= (uint8_t)(1 << m); } }
    *p++ = cr;
    *p++ = (uint8_t)(WifiFw >> 16);              // version 5 (1.9.2): WiFi module firmware, WiFi memory, last update
    *p++ = (uint8_t)(WifiFw >> 8);
    *p++ = (uint8_t)WifiFw;
    uint8_t wf = 0;
    if (WifiMem) { wf |= 1; }
    if (WifiFrom == 1) { wf |= 2; }
    if (!SketchHasWifi()) { wf |= 4; }
    *p++ = wf;
    *p++ = OtaState;
    Put16(p, OtaCode); p += 2;
    *p++ = (uint8_t)(ModuleRestarts > 255 ? 255 : ModuleRestarts);   // version 6 (1.9.8): the last chip restart
    unsigned long ra = ModuleRestartAt ? (now - ModuleRestartAt) / 1000 : 65535UL;
    Put16(p, (int)(ra > 65535UL ? 65535UL : ra)); p += 2;
    *p++ = ModemBackTenths;
    *p++ = (uint8_t)((ModuleWifiTries > 15 ? 15 : ModuleWifiTries) | (ModuleWifiLast << 4));
    size_t len = (size_t)(p - (buf + 6));
    buf[0] = 'S'; buf[1] = 'M'; buf[2] = '3'; buf[3] = 'D';
    buf[4] = 6;
    buf[5] = (uint8_t)len;
    PageWrite(buf, 6 + len);
}

// 2.1.1: "SM3I" - the motion sensor link, for smc3_scope's Motion sensor check ([rdj], the page only).  Little-endian:
//   'S' 'M' '3' 'I', uint8 version (1), uint8 length (42), then uint8 sensor state ([rdi] byte 1) | uint8 baud index
//   being tried | uint32 that baud rate | uint8 index it last found the sensor at (255 none) | uint8 number of baud
//   rates it tries | uint8 why it may look (bit0 switched on, bit1 first minute after power-up, bit2 the page asked)
//   | uint8 set-up (0 never, 1 sending, 2 refused - not found, 3 sent) | uint16 angles/s | uint16 acceleration/s |
//   uint16 gyro/s | uint32 good packets | uint16 bad checksums | uint32 bytes received at any rate | uint16 times it
//   lost the sensor | uint16 baud changes while looking | uint16 packet types since the last [rdj] (bit n = 0x50 + n)
//   | uint16 ms since the last good packet (65535 none) | uint16 ms since the last angles (65535 none) | uint16 s since
//   it found the sensor (65535 not found now) | uint32 uptime ms.
void SendImuInfo()
{
    uint8_t buf[6 + 48];
    uint8_t *p = buf + 6;
    unsigned long now = millis();
    *p++ = SensorState();
#if IMU_PORT
    *p++ = ImuBaudIdx;
    Put32(p, ImuBauds[ImuBaudIdx]); p += 4;
    *p++ = ImuLockedIdx;
    *p++ = IMU_NBAUDS;
    uint8_t why = 0;
    if (SensorFlags & 1) { why |= 1; }
    if (now < 60000UL) { why |= 2; }
    if ((long)(ImuScanUntil - now) > 0) { why |= 4; }
    *p++ = why;
#else
    *p++ = 255;
    Put32(p, 0); p += 4;
    *p++ = 255;
    *p++ = 0;
    *p++ = 0;
#endif
    *p++ = ImuSetupState;
    Put16(p, ImuRateHz); p += 2;
    Put16(p, ImuAccHz);  p += 2;
    Put16(p, ImuGyroHz); p += 2;
    Put32(p, ImuPackets); p += 4;
    Put16(p, ImuBadSums); p += 2;
    Put32(p, ImuRxBytes); p += 4;
    Put16(p, ImuLockLosses); p += 2;
    Put16(p, ImuScanSteps);  p += 2;
    Put16(p, ImuTypesSeen);  p += 2;
    ImuTypesSeen = 0;
    long av = ImuLastValid ? (long)(now - ImuLastValid) : 65535L;
    long aa = ImuLastMillis ? (long)(now - ImuLastMillis) : 65535L;
    long ls = ImuLockedSince ? (long)(now - ImuLockedSince) / 1000L : 65535L;
    Put16(p, (int)constrain(av, 0L, 65535L)); p += 2;
    Put16(p, (int)constrain(aa, 0L, 65535L)); p += 2;
    Put16(p, (int)constrain(ls, 0L, 65535L)); p += 2;
    Put32(p, (uint32_t)now); p += 4;
    size_t len = (size_t)(p - (buf + 6));
    buf[0] = 'S'; buf[1] = 'M'; buf[2] = '3'; buf[3] = 'I';
    buf[4] = 1;
    buf[5] = (uint8_t)len;
    PageWrite(buf, 6 + len);
}

//****************************************************************************************************************
//    Firmware update over WiFi (1.9.2).  The page converts the .bin into the UNO R4 WiFi's .ota format and serves it at
//    http://<page>:<port>/ota/<token>.ota; the WiFi module downloads it into its own storage, checks it (magic number,
//    CRC) and programs this board through its bootloader - exactly as it does a USB upload - then starts it.  If
//    anything goes wrong before the programming starts, the running firmware carries on and says why.
//
//    "SM3U" frame (after [rdu], on every change and 4 times a second while it runs), little-endian:
//      'S' 'M' '3' 'U', uint8 version (1), uint8 length (23), then uint8 state (0 idle, 1 stopping the motors,
//      2 starting, 3 downloading, 4 checking, 5 installing, 6 failed) | int16 code (0, or why it stopped: -100 SimHub
//      is sending over USB, -101 WiFi module firmware too old, -102 no address for the file, -103 the download stopped,
//      -104 programming failed, else the WiFi module's code) | uint32 bytes downloaded | uint32 file size | uint8
//      flags (bit0 the download reports progress, bit1 WiFi details remembered) | uint8 WiFi module firmware major,
//      minor, patch | char[8] this firmware's version ("1.9.2", zero-padded) - the page checks it after an update.
//****************************************************************************************************************

// UNO R4 boards package 1.3.0 added the non-blocking download (WiFi module 0.5.0); older ones only have the blocking one.
// (1.9.3: no string literal in these signatures - the boards package's GCC 7 can't compile that.)
struct OtaCompat
{
    template <typename T> static auto Start(T &o, const char *url, const char *path, int)
        -> decltype((int)o.startDownload(url, path))
    {
        return (int)o.startDownload(url, path);
    }
    template <typename T> static int Start(T &, const char *, const char *, long) { return OTA_NO_PROGRESS; }
    template <typename T> static auto Progress(T &o, int) -> decltype((int)o.downloadProgress())
    {
        return (int)o.downloadProgress();
    }
    template <typename T> static int Progress(T &, long) { return OTA_NO_PROGRESS; }
};

// 2.2.0b3: "SM3V" - the Motion Shield's fan ([rdv], the page only).  Little-endian: 'S' 'M' '3' 'V', uint8 version (1),
//   uint8 length (43), then uint8 present (bit0 fan chip, bit1 temperature converter, bit2 SDA/SCL pull-ups seen,
//   bit3 looked) | uint8 mode (0 Quiet, 1 Smart, 2 My curve, 3 Fixed, 4 Full) | uint8 drive % now (with the start
//   kick) | uint8 speed % (ramped) | uint8 target % | uint8 why (0 the mode, 1 hot limit, 2 no temperature, 3 starting,
//   4 trying a speed) | uint8 faults (bit0 doesn't turn, bit1 no temperature, bit2 hot, bit3 keeps turning at 0 %,
//   bit4 watchdog went off, bit5 chip stopped answering) | uint8 motor work % | uint8 settings saved | uint8 chip id |
//   int16 temperature x10 C (-32768 none) | int16 the curve's temperature x10 | uint16 rpm | uint16 speed count |
//   int16 converter reading | uint16 top rpm seen | uint8 fixed % | uint8 lowest running % | uint8 hot limit C |
//   uint8 Smart's top % | uint8 curve temperatures x5 | uint8 curve speeds x5 | uint16 times it didn't turn |
//   uint16 watchdog times | uint16 I2C errors | uint8 s left trying a speed.
void SendFan()
{
    uint8_t buf[6 + 44];
    uint8_t *p = buf + 6;
    unsigned long now = millis();
    *p++ = FanPresent; *p++ = FanMode; *p++ = FanDrive; *p++ = FanOut; *p++ = FanTarget; *p++ = FanWhy;
    *p++ = FanFault; *p++ = FanLoad; *p++ = (uint8_t)(FanValid ? 1 : 0); *p++ = FanProduct;
    Put16(p, FanTemp_x10); p += 2;
    Put16(p, FanCurveTemp_x10); p += 2;
    Put16(p, (int)FanRpm); p += 2;
    Put16(p, (int)FanCount); p += 2;
    Put16(p, FanAdcRaw); p += 2;
    Put16(p, (int)FanRpmMax); p += 2;
    *p++ = FanFixed; *p++ = FanMinRun; *p++ = FanHot; *p++ = FanBoost;
    for (uint8_t i = 0; i < FAN_NPTS; i++) { *p++ = FanCurveT[i]; }
    for (uint8_t i = 0; i < FAN_NPTS; i++) { *p++ = FanCurveD[i]; }
    Put16(p, (int)FanStalls); p += 2;
    Put16(p, (int)FanWatches); p += 2;
    Put16(p, (int)FanBusErrs); p += 2;
    unsigned long left = (FanTryUntil && (long)(FanTryUntil - now) > 0) ? (FanTryUntil - now + 999UL) / 1000UL : 0;
    *p++ = (uint8_t)left;
    size_t len = (size_t)(p - (buf + 6));
    buf[0] = 'S'; buf[1] = 'M'; buf[2] = '3'; buf[3] = 'V';
    buf[4] = 1;
    buf[5] = (uint8_t)len;
    PageWrite(buf, 6 + len);
}

// 2.2.0b2: "SM3K" - park on the board ([rdk], the page only).  Little-endian: 'S' 'M' '3' 'K', uint8 version (1),
//   uint8 length (37), then uint8 state (0 running, 1 parking, 2 parked, 3 unparking) | uint8 why (1 the game stopped,
//   2 the button, 3 the page, 4 Enable Motors, 5 power-up, 6 stopped on the way) | uint8 fault (bit0 a motor switched
//   off on the way, bit1 one stopped short, bit2 one couldn't get back up) | uint8 motors it moves | uint8 settings
//   valid (bit0) + park positions set (bits 1-3) | uint8 motors in use | uint8 flags (bit0 button, bit1 light) |
//   uint8 button (bit0 pressed now, bit1 seen released, bit2 counted as held) | uint8 last refusal (0 none, 1 no park
//   position, 2 update / not homed, 3 no motor on, 4 busy) | int16 park position x3 | uint16 speed | uint16 seconds
//   (0 off) | uint16 s since the last motion (65535 more) | uint16 s until it parks on its own (65535 not counting) |
//   uint16 parks | uint16 unparks | uint16 button presses | uint16 ms in this state / 100 (65535 more) | int16 where
//   each motor goes x3 (this ramp).
void SendBoardPark()
{
    uint8_t buf[6 + 40];
    uint8_t *p = buf + 6;
    unsigned long now = millis();
    *p++ = BpState; *p++ = BpWhy; *p++ = BpFault; *p++ = BpMask;
    *p++ = (uint8_t)((EEPROM.read(BP_EE) == 0xBA ? 1 : 0) | (BpPosSet << 1));
    *p++ = BpUse; *p++ = BpFlags;
    *p++ = (uint8_t)((BpBtnRaw ? 1 : 0) | (BpBtnArmed ? 2 : 0) | (BpBtnDown ? 4 : 0));
    *p++ = BpRefuse;
    for (uint8_t m = 0; m < NUM_MOTORS; m++) { Put16(p, BpPos[m]); p += 2; }
    Put16(p, BpSpeed); p += 2;
    Put16(p, BpAutoSec); p += 2;
    unsigned long still = (now - BpMoveMillis) / 1000UL;
    Put16(p, (int)(still > 65535UL ? 65535UL : still)); p += 2;
    unsigned long left = 65535UL;
    if (BpState == BP_RUN && BpAutoSec && BpValid && (BpUse & EnabledMask()))
    {
        unsigned long el = now - BpMoveMillis, lim = (unsigned long)BpAutoSec * 1000UL;
        left = el >= lim ? 0 : (lim - el + 999UL) / 1000UL;
    }
    Put16(p, (int)left); p += 2;
    Put16(p, BpParks); p += 2;
    Put16(p, BpUnparks); p += 2;
    Put16(p, BpPresses); p += 2;
    unsigned long in = (now - BpSince) / 100UL;
    Put16(p, (int)(in > 65535UL ? 65535UL : in)); p += 2;
    for (uint8_t m = 0; m < NUM_MOTORS; m++) { Put16(p, BpTo[m]); p += 2; }
    size_t len = (size_t)(p - (buf + 6));
    buf[0] = 'S'; buf[1] = 'M'; buf[2] = '3'; buf[3] = 'K';
    buf[4] = 1;
    buf[5] = (uint8_t)len;
    PageWrite(buf, 6 + len);
}

void SendOtaFrame()
{
    uint8_t b[6 + 23];
    uint8_t *p = b + 6;
    *p++ = OtaState;
    Put16(p, OtaCode); p += 2;
    Put32(p, OtaDone); p += 4;
    Put32(p, OtaTotal); p += 4;
    *p++ = (uint8_t)((OtaProgress ? 1 : 0) | (WifiMem ? 2 : 0));
    *p++ = (uint8_t)(WifiFw >> 16);
    *p++ = (uint8_t)(WifiFw >> 8);
    *p++ = (uint8_t)WifiFw;
    const char *v = FW_VERSION;
    for (uint8_t i = 0; i < 8; i++) { *p++ = (uint8_t)(*v ? *v++ : 0); }
    b[0] = 'S'; b[1] = 'M'; b[2] = '3'; b[3] = 'U'; b[4] = 1; b[5] = 23;
    OtaFrameDue = false;
    OtaLastFrame = millis();
    PageWrite(b, sizeof(b));                     // 1.9.5: over USB in page mode (the version text; updates stay WiFi)
}

void OtaFail(int code)
{
    OtaCode = (int16_t)constrain(code, -32768, 32767);
    if (OtaCode == 0) { OtaCode = OTA_ERR_FLASH; }
    OtaState = OTA_FAILED;
    OtaFrameDue = true;
}

static inline bool UsbBusy(unsigned long now)  // SimHub / SMC3Utils sent something over USB in the last 3 s
{
    return LastUsbPacketMillis != 0 && (now - LastUsbPacketMillis) < 3000UL;
}

void OtaStart()
{
    if (UpdateRunning()) { return; }
    unsigned long now = millis();
    OtaCode = 0;
    OtaDone = OtaTotal = 0;
    OtaProgress = false;
    // where the file is: the page's address (as given, or the one it connects from), its web port, the file's number
    uint8_t ip[4] = {(uint8_t)(OtaIpHi >> 8), (uint8_t)OtaIpHi, (uint8_t)(OtaIpLo >> 8), (uint8_t)OtaIpLo};
    if (OtaIpHi == 0 && OtaIpLo == 0 && ClientUp)
    {
        IPAddress a = TcpClient.remoteIP();
        for (uint8_t i = 0; i < 4; i++) { ip[i] = a[i]; }
    }
    if ((ip[0] | ip[1] | ip[2] | ip[3]) == 0 || OtaPort == 0) { OtaFail(OTA_ERR_NOURL); return; }
    snprintf(OtaUrl, sizeof(OtaUrl), "http://%u.%u.%u.%u:%u/ota/%04x.ota", ip[0], ip[1], ip[2], ip[3],
             (unsigned)OtaPort, (unsigned)OtaToken);
    if (UsbBusy(now)) { OtaFail(OTA_ERR_SIMHUB); return; }
    if (WifiFw == 0) { WifiFw = ParseWifiFw(WiFi.firmwareVersion()); }
    if (WifiFw != 0 && WifiFw < 0x000400UL) { OtaFail(OTA_ERR_OLDWIFI); return; }
    for (uint8_t m = 0; m < NUM_MOTORS; m++) { DisableReason[m] = DIS_UPDATE; DisableMotor(m); }
    OtaState = OTA_PREP;
    OtaSince = now;
    OtaFrameDue = true;
}

// [u a b] from the page
void OtaCommand(uint8_t a, uint8_t b)
{
    if (b == '=')
    {
        uint16_t v = (uint16_t)ValueReg;
        if (a == 'P') { OtaPort = v; }
        else if (a == 'T') { OtaToken = v; }
        else if (a == 'I') { OtaIpHi = v; }
        else if (a == 'J') { OtaIpLo = v; }
    }
    else if (a == 'G' && b == 'O') { OtaStart(); }
    else if (a == 'O' && b == 'K')
    {
        if (!UpdateRunning()) { OtaState = OTA_IDLE; OtaCode = 0; OtaDone = OtaTotal = 0; OtaFrameDue = true; }
    }
}

void ServiceOta(unsigned long now)             // loop(): one step at a time
{
    switch (OtaState)
    {
        case OTA_PREP:                           // give the brakes a moment
            if (now - OtaSince < 300) { return; }
            OtaState = OTA_BEGIN;
            OtaFrameDue = true;
            return;

        case OTA_BEGIN:
        {
            int r = (int)Ota.begin(OTA_FILE);    // clears the WiFi module's storage for the file
            if (r != 0) { OtaFail(r); return; }
            int size = (WifiFw == 0 || WifiFw >= 0x000500UL) ? OtaCompat::Start(Ota, OtaUrl, OTA_FILE, 0) : OTA_NO_PROGRESS;
            if (size == OTA_NO_PROGRESS)
            {
                // WiFi module 0.4.x, or a boards package before 1.3.0: a blocking download (up to a minute, no
                // progress; the page waits and the matrix shows the update)
                OtaState = OTA_DOWNLOAD;
                OtaProgress = false;
                if (ClientUp) { SendOtaFrame(); }
                size = Ota.download(OtaUrl, OTA_FILE);
                if (size <= 0) { OtaFail(size == 0 ? OTA_ERR_STALLED : size); return; }
                OtaTotal = OtaDone = (uint32_t)size;
                OtaState = OTA_VERIFY;
                OtaFrameDue = true;
                return;
            }
            if (size <= 0) { OtaFail(size == 0 ? OTA_ERR_STALLED : size); return; }
            OtaTotal = (uint32_t)size;
            OtaDone = 0;
            OtaProgress = true;
            OtaState = OTA_DOWNLOAD;
            OtaLastPoll = OtaLastMove = now;
            OtaFrameDue = true;
            return;
        }

        case OTA_DOWNLOAD:
        {
            if (now - OtaLastPoll < 200) { return; }
            OtaLastPoll = now;
            int p = OtaCompat::Progress(Ota, 0);
            if (p < 0) { OtaFail(p); return; }
            if ((uint32_t)p != OtaDone) { OtaDone = (uint32_t)p; OtaLastMove = now; }
            if (OtaDone >= OtaTotal) { OtaState = OTA_VERIFY; OtaFrameDue = true; }
            else if (now - OtaLastMove > 20000UL) { OtaFail(OTA_ERR_STALLED); }
            return;
        }

        case OTA_VERIFY:
        {
            int r = (int)Ota.verify();           // magic number and CRC of what arrived
            if (r != 0) { OtaFail(r); return; }
            if (UsbBusy(now)) { OtaFail(OTA_ERR_SIMHUB); return; }   // programming goes over the USB link's serial line
            OtaState = OTA_FLASH;
            OtaSince = now;
            OtaFrameDue = true;
            return;
        }

        case OTA_FLASH:
            if (now - OtaSince < 400) { return; }   // the "installing" frame and the matrix get out first
            if (UsbBusy(now)) { OtaFail(OTA_ERR_SIMHUB); return; }
            // The WiFi module resets this board into its bootloader, programs it and starts the new firmware; this call
            // only comes back if that could not even begin.
            (void)Ota.update(OTA_FILE);
            OtaFail(OTA_ERR_FLASH);
            return;

        default:
            return;
    }
}

void FeedTcpByte(unsigned int c)
{
    if (TcpBufferEnd == -1)
    {
        if (c == START_BYTE) { TcpBufferEnd = 0; }
    }
    else
    {
        TcpRxBuffer[TcpBufferEnd++] = c;
        if (TcpBufferEnd > 3)
        {
            if (TcpRxBuffer[3] == END_BYTE) { ParseCommand(TcpRxBuffer, 1); }
            TcpBufferEnd = -1;
        }
    }
}

void UsbPageEnd();

void RestartModule()                             // 1.9.7: [kE1] - see the v1.9.7 notes
{
    ModuleRestartReq = false;
    if (ModuleRestartAt && (millis() - ModuleRestartAt) < 15000) { return; }
    ModuleRestarts++;
    bool viaUsb = ModuleRestartUsb;              // UsbPageEnd() may clear it
    if (UsbPage) { UsbPageEnd(); }
    ModuleRestartUsb = viaUsb;
    if (ClientUp) { TcpClient.stop(); ClientUp = false; }
    std::string res;
    modem.timeout(300);                          // the chip restarts instead of answering
    modem.write(std::string(PROMPT(_RESET)), res, "%s", CMD(_RESET));
    modem.timeout(MODEM_TIMEOUT);
    // 1.9.8: this side of the link starts over too - the next WiFi call re-opens the port and redoes the
    // start-up handshake, which is what the reset button did when 1.9.7 left the board off WiFi
    modem.end();
    modem.beginned = false;
    WifiUp = false;
    strcpy(WifiText, "E9");
    ModuleRestartAt = millis();
    if (ModuleRestartAt == 0) { ModuleRestartAt = 1; }   // 0 means "never"
    WifiLastAttempt = ModuleRestartAt;
    ModemBackTenths = 0;
    ModuleWifiTries = 0;
    ModuleWifiLast = 0;
}

// 1.9.8: after a chip restart, before any WiFi.begin(): true once the chip answers the handshake again.
// Blocks 1.5 s at most (three tries at 500 ms) and is asked every 2 s, so the loop keeps running.
bool ModuleHandshake(unsigned long now)
{
    if (modem.beginned) { return true; }
    if ((now - WifiLastAttempt) < 2000) { return false; }
    WifiLastAttempt = now;
    modem.begin();
    if (!modem.beginned) { ModuleWifiLast = 4; return false; }
    unsigned long t = (now - ModuleRestartAt) / 100;
    ModemBackTenths = (uint8_t)(t < 1 ? 1 : (t > 255 ? 255 : t));
    WifiLastAttempt = 0;                         // WiFi may follow at once
    return true;
}

void ServiceNetwork(unsigned long now)
{
    if (!WifiUp)
    {
        // Reconnect attempts block for up to WIFI_CONNECT_TIMEOUT_MS, so only try while SimHub is quiet.
        // 1.9.7: every 4 s for a minute after the chip was restarted.  1.9.8: not before the chip has booted and
        // answered the handshake; and when the page asked over the USB cable, that link comes back first - WiFi
        // waits MODULE_USB_FIRST_MS unless the page has left the cable again (UsbPageEnd clears the wait).
        bool hostIdle = (now - LastPacketMillis) > 5000;
        // (now is loop()'s clock from before RestartModule(), which itself takes 300 ms: never let that go negative)
        unsigned long since = ((long)(now - ModuleRestartAt) < 0) ? 0 : now - ModuleRestartAt;
        bool afterReset = ModuleRestartAt && since < 60000;
        unsigned long retry = WIFI_RETRY_MS;
        if (afterReset)
        {
            if (since < MODULE_BOOT_MS) { return; }
            if (!ModuleHandshake(now)) { return; }
            if (ModuleRestartUsb && since < MODULE_USB_FIRST_MS) { return; }
            retry = 4000UL;
        }
        if (hostIdle && (now - WifiLastAttempt) > retry)
        {
            FanWatchdogPause();                 // 2.2.0b3: this blocks for seconds - the fan keeps its speed meanwhile
            bool ok = ConnectWifi();
            if (ModuleRestartAt)
            {
                if (ModuleWifiTries < 255) { ModuleWifiTries++; }
                ModuleWifiLast = ok ? 1 : (WifiText[0] == 'E' && WifiText[1] == '0' ? 3 : 2);
            }
            if (ok && WifiText[0] != 'E') { PendingIpScroll = true; }   // back: show the address once
        }
        return;
    }

    if (!ClientUp)
    {
        if (now - NetLastAccept >= 500)                 // one round-trip every 500 ms while nobody is connected
        {
            NetLastAccept = now;
            WiFiClient c = TcpServer.available();
            if (c)
            {
                TcpClient = c;
                ClientUp = true;
                TelCount = 0;
                TelExtras = false;                      // a new page asks for them if it wants them
                TcpBufferEnd = -1;
                NetLastSample = NetLastSend = NetLastPoll = NetLastCheck = now;
            }
            else if (now - NetLastCheck >= 10000)       // every 10 s make sure the WiFi link itself is still up
            {
                NetLastCheck = now;
                if (WiFi.status() != WL_CONNECTED) { WifiUp = false; }
                else if (WifiText[0] == 'E') { if (ReadIpText()) { PendingIpScroll = true; } }   // E8: lease arrived late
            }
        }
        return;
    }

    if (now - NetLastSample >= TELEMETRY_SAMPLE_MS)     // free: just reads ISR variables into the buffer
    {
        NetLastSample += TELEMETRY_SAMPLE_MS;
        if (now - NetLastSample > 200) { NetLastSample = now; }
        TelemetrySample(now);
    }
    if (now - NetLastSend >= TELEMETRY_SEND_MS)         // one modem round-trip
    {
        NetLastSend = now;
        TelemetrySend();
    }
    // Commands from the PC tool: every 100 ms normally, every 20 ms while it is driving a motor (test signal /
    // auto-tune), so its position commands are not bunched up.  One round-trip per poll plus one per chunk.
    unsigned long pollMs = (now - TcpLastTargetMillis < 2000) ? 20 : 100;
    if (ClientUp && now - NetLastPoll >= pollMs)
    {
        NetLastPoll = now;
        int avail = TcpClient.available();
        uint8_t chunk[64];
        while (avail > 0)
        {
            int n = TcpClient.read(chunk, (size_t)(avail > 64 ? 64 : avail));
            if (n <= 0) { break; }
            for (int i = 0; i < n; i++) { FeedTcpByte(chunk[i]); }
            avail -= n;
        }
    }
    // 1.9.2: firmware update state - on every change, and 4 times a second while it runs
    if (ClientUp && (OtaFrameDue || (UpdateRunning() && now - OtaLastFrame >= 250))) { SendOtaFrame(); }
    if (ClientUp && now - NetLastCheck >= 2000)         // one round-trip; detect a vanished client
    {
        NetLastCheck = now;
        if (!TcpClient.connected()) { ClientUp = false; }
    }
    if (!ClientUp)
    {
        TcpClient.stop();
        TelCount = 0;
    }
}

// 1.9.5: USB page mode.  [kU1] from USB switches it on (or keeps it on) for USB_PAGE_TIMEOUT_MS, [kU0] ends it.
// Not while a firmware update runs: that needs the WiFi module.
void UsbPageEnd()
{
    UsbPage = false;
    TelCount = 0;
    TelExtras = false;                           // the page asks for them again wherever it connects next
    NetLastSample = NetLastSend = NetLastPoll = NetLastCheck = NetLastAccept = millis();
#if ENABLE_WIFI
    if (!WifiUp)                                 // 1.9.8: the page left the cable while WiFi is down (chip restart):
    {                                            // rejoin now rather than at the next 30 s / 25 s mark
        ModuleRestartUsb = false;
        WifiLastAttempt = 0;
    }
#endif
}

void UsbPageCommand(uint8_t n)
{
    if (n == 0 || n == '0') { if (UsbPage) { UsbPageEnd(); } return; }
    if (UpdateRunning()) { return; }
    unsigned long now = millis();
    UsbPageMillis = now;
    if (UsbPage) { return; }
    if (ClientUp)                                // the page left WiFi for the cable: drop the old connection
    {
        TcpClient.stop();
        ClientUp = false;
    }
    UsbPage = true;
    UsbPageStarts++;
    TelCount = 0;
    TelExtras = false;
    NetLastSample = NetLastSend = now;
}

void ServiceUsbPage(unsigned long now)           // loop() in page mode, instead of ServiceOta()/ServiceNetwork()
{
    if ((long)(now - UsbPageMillis) > (long)USB_PAGE_TIMEOUT_MS) { UsbPageEnd(); return; }
    if (now - NetLastSample >= TELEMETRY_SAMPLE_MS)
    {
        NetLastSample += TELEMETRY_SAMPLE_MS;
        if (now - NetLastSample > 200) { NetLastSample = now; }
        TelemetrySample(now);
    }
    if (now - NetLastSend >= TELEMETRY_SEND_MS)
    {
        NetLastSend = now;
        TelemetrySend();
    }
}

#else
void UsbPageCommand(uint8_t) {}                  // no WiFi build: no telemetry to send, nothing changes
#endif // ENABLE_WIFI

//****************************************************************************************************************
//    LED matrix (1.8).  One thing at a time, readable from across the room:
//      * the IP address scrolls after power-up (and every minute while the page isn't connected);
//      * problems scroll as words, "ERROR E3 MOTOR 3 CUTOFF", again and again while they last;
//      * otherwise the chosen view: motor bars, the seat horizon (motion sensor), or quiet;
//      * motor bars view while SimHub is idle: a slow oscilloscope trace.
//    The code between the BEGIN/END markers only uses the globals listed here, so the preview tool can build it on
//    a PC: Frame, Disable, DisableReason, Feedback_q, Goal_q, TargetLo/Hi, SeatRoll/SeatPitch, SensorFresh(),
//    SensorFlags, LedView, LedFlags, LastPosMillis, WifiText, WifiUp, ClientUp, PendingIpScroll, LastIpScroll,
//    UpdateShow(), UpdateFailed() (1.9.2).
//****************************************************************************************************************

// ==== LED MATRIX BEGIN ====
#if LED_MATRIX

struct GlyphDef { char c; uint8_t w; uint8_t col[5]; };   // up to 5 columns, bit0 = top row
const GlyphDef Font[] = {
    {'0', 3, {0x1F, 0x11, 0x1F, 0x00, 0x00}},
    {'1', 3, {0x12, 0x1F, 0x10, 0x00, 0x00}},
    {'2', 3, {0x1D, 0x15, 0x17, 0x00, 0x00}},
    {'3', 3, {0x11, 0x15, 0x1F, 0x00, 0x00}},
    {'4', 3, {0x07, 0x04, 0x1F, 0x00, 0x00}},
    {'5', 3, {0x17, 0x15, 0x1D, 0x00, 0x00}},
    {'6', 3, {0x1F, 0x15, 0x1D, 0x00, 0x00}},
    {'7', 3, {0x01, 0x19, 0x07, 0x00, 0x00}},
    {'8', 3, {0x1F, 0x15, 0x1F, 0x00, 0x00}},
    {'9', 3, {0x17, 0x15, 0x1F, 0x00, 0x00}},
    {'A', 3, {0x1E, 0x05, 0x1E, 0x00, 0x00}},
    {'B', 3, {0x1F, 0x15, 0x0A, 0x00, 0x00}},
    {'C', 3, {0x0E, 0x11, 0x11, 0x00, 0x00}},
    {'D', 3, {0x1F, 0x11, 0x0E, 0x00, 0x00}},
    {'E', 3, {0x1F, 0x15, 0x11, 0x00, 0x00}},
    {'F', 3, {0x1F, 0x05, 0x01, 0x00, 0x00}},
    {'G', 3, {0x0E, 0x11, 0x1D, 0x00, 0x00}},
    {'H', 3, {0x1F, 0x04, 0x1F, 0x00, 0x00}},
    {'I', 3, {0x11, 0x1F, 0x11, 0x00, 0x00}},
    {'J', 3, {0x08, 0x10, 0x0F, 0x00, 0x00}},
    {'K', 3, {0x1F, 0x04, 0x1B, 0x00, 0x00}},
    {'L', 3, {0x1F, 0x10, 0x10, 0x00, 0x00}},
    {'M', 5, {0x1F, 0x02, 0x04, 0x02, 0x1F}},
    {'N', 4, {0x1F, 0x02, 0x04, 0x1F, 0x00}},
    {'O', 3, {0x0E, 0x11, 0x0E, 0x00, 0x00}},
    {'P', 3, {0x1F, 0x05, 0x02, 0x00, 0x00}},
    {'Q', 3, {0x0E, 0x19, 0x16, 0x00, 0x00}},
    {'R', 3, {0x1F, 0x05, 0x1A, 0x00, 0x00}},
    {'S', 3, {0x12, 0x15, 0x09, 0x00, 0x00}},
    {'T', 3, {0x01, 0x1F, 0x01, 0x00, 0x00}},
    {'U', 3, {0x1F, 0x10, 0x1F, 0x00, 0x00}},
    {'V', 3, {0x0F, 0x10, 0x0F, 0x00, 0x00}},
    {'W', 5, {0x1F, 0x08, 0x04, 0x08, 0x1F}},
    {'X', 3, {0x1B, 0x04, 0x1B, 0x00, 0x00}},
    {'Y', 3, {0x03, 0x1C, 0x03, 0x00, 0x00}},
    {'Z', 3, {0x19, 0x15, 0x13, 0x00, 0x00}},
    {'.', 1, {0x10, 0x00, 0x00, 0x00, 0x00}},
    {':', 1, {0x0A, 0x00, 0x00, 0x00, 0x00}},
    {'!', 1, {0x17, 0x00, 0x00, 0x00, 0x00}},
    {'-', 2, {0x04, 0x04, 0x00, 0x00, 0x00}},
    {'/', 3, {0x18, 0x04, 0x03, 0x00, 0x00}},
    {' ', 2, {0x00, 0x00, 0x00, 0x00, 0x00}},
};
#define FONT_N (sizeof(Font) / sizeof(Font[0]))

// Returns an index into Font[], not a pointer: the Arduino IDE copies every function's declaration to the top of
// the sketch, where the GlyphDef type doesn't exist yet - so no sketch type may appear in a function signature.
uint8_t FindGlyph(char c)
{
    if (c >= 'a' && c <= 'z') { c = (char)(c - 32); }
    for (uint8_t i = 0; i < FONT_N; i++) { if (Font[i].c == c) { return i; } }
    return (uint8_t)(FONT_N - 1);               // unknown -> space (last entry)
}

void FrameClear()
{
    memset(Frame, 0, sizeof(Frame));
}

void FramePixel(int row, int col, uint8_t on)
{
    if (row < 0 || row > 7 || col < 0 || col > 11) { return; }
    Frame[row][col] = on ? 1 : 0;
}

void FrameToggle(int row, int col)
{
    if (row < 0 || row > 7 || col < 0 || col > 11) { return; }
    Frame[row][col] ^= 1;
}

// Text drawn at a fixed place (rows row..row+4)
void DrawText(int col, int row, const char *s)
{
    for (; *s; s++)
    {
        const GlyphDef *g = &Font[FindGlyph(*s)];
        for (int c = 0; c < g->w; c++)
        {
            for (int r = 0; r < 5; r++) { if ((g->col[c] >> r) & 1) { FramePixel(row + r, col + c, 1); } }
        }
        col += g->w + 1;
    }
}

// ---- Scrolling text (non-blocking; rows 1-5) ----

#define MARQUEE_MAX_COLS 200
uint8_t       MarqueeBits[MARQUEE_MAX_COLS];   // one byte per column, bit r = pixel in text row r (0-4)
int           MarqueeLen = 0;
int           MarqueeOffset = 0;
bool          MarqueeActive = false;
uint8_t       MarqueeKind = 0;                 // 0 = address, 1 = urgent problem, 2 = other problem
unsigned long MarqueeLastStep = 0;

void MarqueeStart(const char *s, uint8_t kind)
{
    MarqueeLen = 0;
    for (int i = 0; i < 12; i++) { MarqueeBits[MarqueeLen++] = 0; }        // lead-in: text enters from the right
    for (const char *p = s; *p != 0 && MarqueeLen < MARQUEE_MAX_COLS; p++)
    {
        const GlyphDef *g = &Font[FindGlyph(*p)];
        for (int c = 0; c < g->w && MarqueeLen < MARQUEE_MAX_COLS; c++) { MarqueeBits[MarqueeLen++] = g->col[c]; }
        if (MarqueeLen < MARQUEE_MAX_COLS) { MarqueeBits[MarqueeLen++] = 0; }   // one blank column between letters
    }
    MarqueeOffset = 0;
    MarqueeActive = true;
    MarqueeKind = kind;
    MarqueeLastStep = millis();
}

void DrawMarquee(unsigned long now)
{
    if (now - MarqueeLastStep >= (MarqueeKind == 0 ? (unsigned long)MARQUEE_STEP_MS : (unsigned long)ERROR_STEP_MS))
    {
        MarqueeLastStep = now;
        MarqueeOffset++;
        if (MarqueeOffset > MarqueeLen) { MarqueeActive = false; return; }
    }
    for (int c = 0; c < 12; c++)
    {
        int i = MarqueeOffset + c;
        uint8_t bits = (i >= 0 && i < MarqueeLen) ? MarqueeBits[i] : 0;
        for (int r = 0; r < 5; r++) { FramePixel(1 + r, c, (bits >> r) & 1); }
    }
}

// ---- Problems ----
// Codes: 0 WiFi module, 1-3 motor cutoff, 4 tilt limit, 5 sensor switched on but silent, 7 firmware update failed
// (1.9.2), 8 no IP address, 9 no WiFi.

#define ERR_MAX 8
uint8_t       ErrCodes[ERR_MAX];
uint8_t       ErrN = 0;
uint8_t       ErrNext = 0;                     // round robin through several problems
unsigned long ErrNextAt = 0;                   // next problem scroll not before this

void CollectErrors(unsigned long now)
{
    ErrN = 0;
    bool tilt = false;
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        if (Disable[m] && DisableReason[m] == DIS_CUTOFF) { ErrCodes[ErrN++] = 1 + m; }
        if (Disable[m] && DisableReason[m] == DIS_TILT) { tilt = true; }
    }
    if (tilt) { ErrCodes[ErrN++] = 4; }
    if ((SensorFlags & 1) && !SensorFresh() && now > 8000) { ErrCodes[ErrN++] = 5; }
    if (UpdateFailed()) { ErrCodes[ErrN++] = 7; }   // 1.9.2: until the page clears it, or the next update
#if ENABLE_WIFI
    // 2.2.2: not while the WiFi chip restarts after a warm start (up to 30 s) - that is not a problem yet
    bool bootJoin = BootModuleReset && !WifiUp && ModuleRestartAt && (now - ModuleRestartAt) < 30000UL;
    if (bootJoin) { }
    else if (WifiText[0] == 'E') { ErrCodes[ErrN++] = (uint8_t)(WifiText[1] - '0'); }
    else if (!WifiUp) { ErrCodes[ErrN++] = 9; }
#endif
}

uint8_t MatrixError()                          // first problem, for [rdd] (255 = none)
{
    CollectErrors(millis());
    return ErrN ? ErrCodes[0] : 255;
}

void ErrorText(uint8_t code, char *out, size_t n)
{
    switch (code)
    {
        case 0:  snprintf(out, n, "ERROR E0 WIFI MODULE"); break;
        case 1: case 2: case 3: snprintf(out, n, "ERROR E%u MOTOR %u CUTOFF", (unsigned)code, (unsigned)code); break;
        case 4:  snprintf(out, n, "ERROR E4 TILT LIMIT"); break;
        case 5:  snprintf(out, n, "ERROR E5 NO SENSOR"); break;
        case 7:  snprintf(out, n, "ERROR E7 UPDATE FAILED"); break;
        case 8:  snprintf(out, n, "ERROR E8 NO IP ADDRESS"); break;
        case 9:  snprintf(out, n, "ERROR E9 NO WIFI"); break;
        default: snprintf(out, n, "ERROR E%u", (unsigned)code); break;
    }
}

// ---- Views ----

static inline int HalfSteps(uint8_t m, int q)   // position (Q4) -> bar height in half pixels, 2..16
{
    int lo = TargetLo[m], hi = TargetHi[m];       // the range in force (SMC3 clip + travel limits, 1.9)
    if (hi - lo < 16) { lo = 0; hi = 1023; }
    long v = ((long)q * 16) >> POS_SHIFT;        // 1/16 count
    long h = 2 + ((v - (long)lo * 16) * 14 + (long)(hi - lo) * 8) / ((long)(hi - lo) * 16);
    if (h < 2) { h = 2; } else if (h > 16) { h = 16; }
    return (int)h;
}

// Three bars (columns 1-2, 5-6, 9-10), as high as each motor is; the two columns of a bar differ by half a pixel
// when the motor is in between.  A dot blinks where a motor should be when it is well behind.  A motor switched
// off on purpose shows a dash at the bottom; one stopped by a cutoff or the tilt limit blinks full height.
void DrawBars(bool blink)
{
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        int x = 1 + 4 * m;
        if (Disable[m])
        {
            if (DisableReason[m] == DIS_CUTOFF || DisableReason[m] == DIS_TILT)
            {
                if (blink) { for (int r = 0; r < 8; r++) { FramePixel(r, x, 1); FramePixel(r, x + 1, 1); } }
            }
            else
            {
                FramePixel(7, x, 1); FramePixel(7, x + 1, 1);
            }
            continue;
        }
        int h2 = HalfSteps(m, Feedback_q[m]);
        int left = h2 / 2, right = (h2 + 1) / 2;
        for (int r = 8 - left; r < 8; r++)  { FramePixel(r, x, 1); }
        for (int r = 8 - right; r < 8; r++) { FramePixel(r, x + 1, 1); }
        int t2 = HalfSteps(m, Goal_q[m]);
        int d = t2 - h2;
        if ((d >= 3 || d <= -3) && blink)
        {
            int row = 8 - (t2 + 1) / 2;
            FrameToggle(row, x); FrameToggle(row, x + 1);
        }
    }
}

// Seat horizon: the edge between dark and lit is the seat - it moves up when the seat's front goes up and tilts
// with the seat's roll (mounting and direction are set in the page).  LED_HORIZON_DEG puts it at the edge.
void DrawHorizon()
{
    float fs = LED_HORIZON_DEG;
    float pitch = SeatPitch, roll = SeatRoll;
    if (pitch > fs) { pitch = fs; } else if (pitch < -fs) { pitch = -fs; }
    if (roll > fs) { roll = fs; } else if (roll < -fs) { roll = -fs; }
    float yc = 4.0f - (pitch / fs) * 4.0f;           // row of the edge at the centre
    float slope = (roll / fs) * 0.6f;               // rows per column
    for (int c = 0; c < 12; c++)
    {
        float edge = yc + slope * ((float)c - 5.5f);
        for (int r = 0; r < 8; r++) { if ((float)r + 0.5f > edge) { FramePixel(r, c, 1); } }
    }
}

// Oscilloscope trace while idle
void DrawIdleTrace(unsigned long now)
{
    float ph = (float)(now % 100000UL) * 0.0025f;
    int prev = -1;
    for (int c = 0; c < 12; c++)
    {
        float y = 3.5f + 2.6f * sinf(ph + (float)c * 0.55f);
        int r = (int)(y + 0.5f);
        if (prev < 0) { prev = r; }
        if (r > prev + 1)      { for (int rr = prev + 1; rr <= r; rr++) { FramePixel(rr, c, 1); } }   // join steep parts
        else if (r < prev - 1) { for (int rr = r; rr < prev; rr++) { FramePixel(rr, c, 1); } }
        else                   { FramePixel(r, c, 1); }
        prev = r;
    }
}

// ---- 2.1: idle animations - five small games that play themselves while the rig waits -------------------------
// LedFlags bits 2-4 choose what the matrix shows while idle (bit 0 on): 0 the oscilloscope trace (as before), 1 ping
// pong, 2 brick breaker, 3 missile defense, 4 snake, 5 meteor dodge, 6 a different one each time (and every 45 s).
// One step per matrix frame (LED_FPS, 20 a second); everything is fixed-size, nothing blocks. smc3_scope's LED card
// runs the same code in JavaScript for its preview - keep the two in step.
#define IG_TRACE   0
#define IG_ROTATE  6
#define IG_GAMES   5
#define IG_ROT_FRAMES 900                       // a different one every 45 s in IG_ROTATE

uint32_t IgSeed = 0x2F6B1D3Bu;
uint8_t  IgGame = 1;                            // 1..5: the game playing now
uint8_t  IgLast = 0;                            // IG_ROTATE: the one before
uint16_t IgF = 0;                               // frames since the game started
uint16_t IgRun = 0;                             // frames since the idle animation started (IG_ROTATE)

static inline uint32_t IgRand()
{
    IgSeed ^= IgSeed << 13; IgSeed ^= IgSeed >> 17; IgSeed ^= IgSeed << 5;
    return IgSeed;
}
static inline int IgRnd(int n) { return (int)(IgRand() % (uint32_t)n); }
static inline int IgAbs(int v) { return v < 0 ? -v : v; }
static inline int IgSgn(int v) { return (v > 0) - (v < 0); }
static inline int IgClamp(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline void IgPx(int x, int y) { FramePixel(y, x, 1); }

// a straight line from (x0,y0) to (x1,y1), one cell per step (Bresenham); returns the number of cells
int IgLine(int x0, int y0, int x1, int y1, int8_t *xs, int8_t *ys, int maxn)
{
    int dx = IgAbs(x1 - x0), dy = -IgAbs(y1 - y0), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1, err = dx + dy, n = 0;
    while (n < maxn)
    {
        xs[n] = (int8_t)x0; ys[n] = (int8_t)y0; n++;
        if (x0 == x1 && y0 == y1) { break; }
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
    return n;
}

// ---- 1: ping pong - two paddles rally; now and then one misses, blinks, and the ball is served again ----
struct IgPong { int8_t pl, pr, bx, by, dx, dy, pause, blink, serve, hits, missAfter, missSide; } Pg;

void IgPongStart()
{
    Pg.pl = 2; Pg.pr = 3; Pg.bx = 5; Pg.by = 3; Pg.dx = 1; Pg.dy = 1;
    Pg.pause = 0; Pg.blink = -1; Pg.serve = 1; Pg.hits = 0; Pg.missAfter = 9; Pg.missSide = 1;
}

void IgPongDraw(bool ball, bool showL, bool showR)
{
    for (int i = 0; i < 3; i++) { if (showL) { IgPx(0, Pg.pl + i); } if (showR) { IgPx(11, Pg.pr + i); } }
    if (ball) { IgPx(Pg.bx, Pg.by); }
}

void IgPongStep()
{
    if (Pg.pause > 0)
    {
        Pg.pause--;
        bool off = (Pg.pause / 3) % 2;
        IgPongDraw(false, !(Pg.blink == 0 && off), !(Pg.blink == 1 && off));
        if (Pg.pause == 0)
        {
            Pg.bx = Pg.serve == 1 ? 6 : 5; Pg.by = (int8_t)(2 + IgRnd(4)); Pg.dx = Pg.serve; Pg.dy = IgRnd(2) ? 1 : -1;
        }
        return;
    }
    bool late = Pg.hits >= Pg.missAfter;                       // the next one gets missed
    if ((IgF % 2) == 0)                                        // the ball: 10 cells a second
    {
        int ny = Pg.by + Pg.dy;
        if (ny < 0 || ny > 7) { Pg.dy = -Pg.dy; ny = Pg.by + Pg.dy; }
        int nx = Pg.bx + Pg.dx;
        if (nx == 0 || nx == 11)
        {
            int side = nx == 0 ? 0 : 1, top = side == 0 ? Pg.pl : Pg.pr;
            if (top <= ny && ny <= top + 2 && !(late && side == Pg.missSide))
            {
                Pg.hits++;
                Pg.dx = -Pg.dx;
                int off = ny - top;                            // where it hits the paddle sets the angle
                Pg.dy = off == 0 ? -1 : (off == 2 ? 1 : IgRnd(3) - 1);
                nx = Pg.bx + Pg.dx;
                if (ny + Pg.dy < 0 || ny + Pg.dy > 7) { Pg.dy = -Pg.dy; }
            }
            else                                               // missed: that paddle blinks, then a new serve
            {
                Pg.bx = (int8_t)nx; Pg.by = (int8_t)ny;
                IgPongDraw(true, true, true);
                Pg.hits = 0; Pg.missAfter = (int8_t)(7 + IgRnd(5)); Pg.pause = 24; Pg.blink = (int8_t)side;
                Pg.serve = side == 0 ? -1 : 1; Pg.missSide ^= 1;
                return;
            }
        }
        Pg.bx = (int8_t)nx; Pg.by = (int8_t)ny;
    }
    else                                                       // the paddles follow the ball, one cell a step
    {
        int tl = Pg.dx < 0 ? IgClamp(Pg.by - 1, 0, 5) : 2, tr = Pg.dx > 0 ? IgClamp(Pg.by - 1, 0, 5) : 2;
        if (late && Pg.missSide == 1 && Pg.dx > 0 && Pg.bx > 7) { tr = Pg.pr; }   // (this one is too late)
        if (late && Pg.missSide == 0 && Pg.dx < 0 && Pg.bx < 4) { tl = Pg.pl; }
        Pg.pl += IgSgn(tl - Pg.pl); Pg.pr += IgSgn(tr - Pg.pr);
    }
    IgPongDraw(true, true, true);
}

// ---- 2: brick breaker - two rows of bricks; the player aims its bounces at the bricks that are left ----
#define IG_X 0                                 // a ball: int8_t[4] = x, y, dx, dy (plain arrays: the Arduino IDE writes
#define IG_Y 1                                 //  prototypes for every function, ahead of any struct)
#define IG_DX 2
#define IG_DY 3
struct IgBrk { uint16_t bricks; int8_t px, aim, plannedFor, flash; int8_t b[4]; } Bk;   // px: the paddle's left cell, -1..10

static inline bool IgBrick(uint16_t bk, int x, int y) { return y >= 0 && y <= 1 && x >= 0 && x <= 11 && (bk >> (y * 6 + x / 2)) & 1; }

// one step of a ball: walls, ceiling, bricks (it bounces off the brick it breaks). The paddle is the caller's.
bool IgBallStep(int8_t *b, uint16_t *bk)
{
    if (b[IG_X] + b[IG_DX] < 0 || b[IG_X] + b[IG_DX] > 11) { b[IG_DX] = (int8_t)-b[IG_DX]; }
    if (b[IG_Y] + b[IG_DY] < 0) { b[IG_DY] = 1; }
    int x = b[IG_X], y = b[IG_Y], nx = x + b[IG_DX], ny = y + b[IG_DY];
    if (IgBrick(*bk, x, ny))       { *bk &= (uint16_t)~(1u << (ny * 6 + x / 2)); b[IG_DY] = (int8_t)-b[IG_DY]; return true; }
    if (IgBrick(*bk, nx, y))       { *bk &= (uint16_t)~(1u << (y * 6 + nx / 2)); b[IG_DX] = (int8_t)-b[IG_DX]; return true; }
    if (IgBrick(*bk, nx, ny))      { *bk &= (uint16_t)~(1u << (ny * 6 + nx / 2)); b[IG_DY] = (int8_t)-b[IG_DY]; return true; }
    b[IG_X] = (int8_t)nx; b[IG_Y] = (int8_t)ny;
    return false;
}

int IgBrkLanding()                                             // where the ball comes down to row 6
{
    int8_t b[4]; memcpy(b, Bk.b, 4); uint16_t bk = Bk.bricks;
    for (int i = 0; i < 80; i++)
    {
        if (b[IG_DY] > 0 && b[IG_Y] == 6) { return b[IG_X]; }
        IgBallStep(b, &bk);
    }
    return b[IG_X];
}

// From the paddle at lx, sent off with d (-1, 0, +1): the steps until it breaks a brick (999: it doesn't on the way up).
// back: where it comes down again when it doesn't.
int IgBrkTry(int lx, int d, uint16_t bk, int *back)
{
    int8_t b[4] = {(int8_t)lx, 6, (int8_t)d, -1};
    for (int t = 0; t < 40; t++)
    {
        if (IgBallStep(b, &bk)) { return t; }
        if (b[IG_Y] >= 6 && b[IG_DY] > 0) { break; }
    }
    *back = b[IG_X];
    return 999;
}

int IgBrkPlan(int lx)                                          // which part of the paddle (-1, 0, +1) breaks a brick soonest
{
    static const int8_t tries[3] = {0, -1, 1};
    int best = 0, bestT = 999;
    for (int k = 0; k < 3; k++)                                // this bounce, or the one after it
    {
        int d = tries[k], back = lx;
        if (lx - d < 0 || lx - d > 11) { continue; }          // (the paddle's middle must be on the matrix)
        int t = IgBrkTry(lx, d, Bk.bricks, &back);
        if (t == 999)
        {
            for (int k2 = 0; k2 < 3; k2++)
            {
                int d2 = tries[k2], back2 = back;
                if (back - d2 < 0 || back - d2 > 11) { continue; }
                int t2 = IgBrkTry(back, d2, Bk.bricks, &back2);
                if (t2 < 999 && 40 + t2 < t) { t = 40 + t2; }
            }
        }
        if (t < bestT) { best = d; bestT = t; }
    }
    if (bestT == 999)                                          // nothing within two bounces: try something else
    {
        best = tries[IgRnd(3)];
        if (lx - best < 0 || lx - best > 11) { best = 0; }
    }
    return best;
}

void IgBrkStart()
{
    Bk.bricks = 0x0FFF; Bk.px = (int8_t)(2 + IgRnd(6)); Bk.aim = 0; Bk.plannedFor = -1; Bk.flash = 0;   // a different
    Bk.b[IG_X] = (int8_t)(Bk.px + 1); Bk.b[IG_Y] = 6; Bk.b[IG_DX] = IgRnd(2) ? 1 : -1; Bk.b[IG_DY] = -1;   // serve each wall
}

void IgBrkDraw()
{
    for (int y = 0; y < 2; y++) { for (int x = 0; x < 12; x++) { if (IgBrick(Bk.bricks, x, y)) { IgPx(x, y); } } }
    for (int k = 0; k < 3; k++) { IgPx(Bk.px + k, 7); }
    IgPx(Bk.b[IG_X], Bk.b[IG_Y]);
}

void IgBrkStep()
{
    if (Bk.flash > 0)                                          // cleared: the wall blinks, then it starts over
    {
        Bk.flash--;
        for (int k = 0; k < 3; k++) { IgPx(Bk.px + k, 7); }
        if ((Bk.flash / 4) % 2 == 0) { for (int y = 0; y < 2; y++) { for (int x = 0; x < 12; x++) { IgPx(x, y); } } }
        if (Bk.flash == 0) { IgBrkStart(); IgF = 0; }
        return;
    }
    if (IgF < 10) { IgBrkDraw(); return; }
    if ((IgF % 2) == 0)                                        // the ball: 10 cells a second
    {
        if (Bk.b[IG_DY] > 0 && Bk.b[IG_Y] == 6)                // on the paddle: the part it hits sets the way back
        {
            Bk.b[IG_DX] = (int8_t)IgClamp(Bk.b[IG_X] - (Bk.px + 1), -1, 1); Bk.b[IG_DY] = -1; Bk.plannedFor = -1;
        }
        IgBallStep(Bk.b, &Bk.bricks);
        if (Bk.bricks == 0) { Bk.flash = 32; IgBrkDraw(); return; }
    }
    if (Bk.b[IG_DY] > 0)                                       // the player: under the ball, with the part that aims best
    {
        int lx = IgBrkLanding();
        if (Bk.plannedFor != lx) { Bk.aim = (int8_t)IgBrkPlan(lx); Bk.plannedFor = (int8_t)lx; }
        int want = IgClamp(lx - 1 - Bk.aim, -1, 10);          // (the paddle may hide one cell off the edge, so it
        if (lx - want != 1 + Bk.aim) { want = IgClamp(lx - 1, -1, 10); }   //  can send a ball at the wall straight up)
        Bk.px += IgSgn(want - Bk.px);                          // (twice the ball's speed: it always gets there)
    }
    else if ((IgF % 2) == 1) { Bk.px += IgSgn(IgClamp(Bk.b[IG_X] - 1, -1, 10) - Bk.px); }   // going up: drift under it
    IgBrkDraw();
}

// ---- 3: missile defense - missiles come down at four cities, the base shoots them down; once a wave one gets through
#define IG_MD_MIS 4
#define IG_MD_INT 3
#define IG_MD_BLA 3
struct IgMis   { int8_t x0, x1, len, i, rate, watched, through, used; int8_t xs[20], ys[20]; };
struct IgInt   { int8_t len, i, used; int8_t xs[16], ys[16]; };
struct IgBlast { int8_t x, y, age, used; };
struct IgMd
{
    IgMis m[IG_MD_MIS]; IgInt it[IG_MD_INT]; IgBlast bl[IG_MD_BLA];
    uint8_t alive, hitCity, hitAge, spawned, throughAt, restore, restoreF;
    uint16_t nextSpawn;
} Md;
static const int8_t IgCityX[4][2] = {{0, 1}, {3, -1}, {8, -1}, {10, 11}};   // each city's cells on row 7

void IgMdStart()
{
    memset(&Md, 0, sizeof(Md));
    Md.alive = 0x0F; Md.hitCity = 255; Md.nextSpawn = 5; Md.throughAt = (uint8_t)(6 + IgRnd(6)); Md.restore = 0;
}

bool IgMdCity(int c, int x) { return IgCityX[c][0] == x || IgCityX[c][1] == x; }

void IgMdStep()
{
    if (Md.restore > 0)                                        // end of the wave: the cities come back, one by one
    {
        Md.restoreF++;
        if (Md.restoreF % 6 == 0) { for (int c = 0; c < 4; c++) { if (!((Md.alive >> c) & 1)) { Md.alive |= (uint8_t)(1 << c); break; } } }
        if (Md.alive == 0x0F && Md.restoreF >= 34) { IgMdStart(); IgF = 0; }
    }
    else if (IgF >= Md.nextSpawn && Md.spawned < 14)           // a new one comes in
    {
        for (int k = 0; k < IG_MD_MIS; k++)
        {
            IgMis &m = Md.m[k];
            if (m.used) { continue; }
            int c = IgRnd(4);
            for (int t = 0; t < 4 && !((Md.alive >> c) & 1); t++) { c = (c + 1) & 3; }
            int tx = IgCityX[c][IgCityX[c][1] >= 0 ? IgRnd(2) : 0];
            m.used = 1; m.i = 0; m.rate = (int8_t)(5 + IgRnd(2)); m.watched = 0;
            m.through = (Md.spawned == Md.throughAt) ? 1 : 0;
            m.len = (int8_t)IgLine(IgRnd(12), 0, tx, 7, m.xs, m.ys, 20);
            Md.spawned++;
            break;
        }
        Md.nextSpawn = (uint16_t)(IgF + 15 + IgRnd(16));
    }
    else if (Md.spawned >= 14)                                 // all in: the wave ends once the sky is clear
    {
        bool busy = false;
        for (int k = 0; k < IG_MD_MIS; k++) { busy |= Md.m[k].used; }
        for (int k = 0; k < IG_MD_INT; k++) { busy |= Md.it[k].used; }
        for (int k = 0; k < IG_MD_BLA; k++) { busy |= Md.bl[k].used; }
        if (!busy && Md.hitAge == 0) { Md.restore = 1; Md.restoreF = 0; }
    }
    for (int k = 0; k < IG_MD_MIS; k++)                        // incoming: one cell every 5-6 frames
    {
        IgMis &m = Md.m[k];
        if (!m.used) { continue; }
        if (IgF % m.rate == 0 && m.i < m.len - 1) { m.i++; }
        if (m.ys[m.i] >= 3 && !m.watched && !m.through)       // the base fires at it, a little ahead
        {
            m.watched = 1;
            int lead = m.i + 2 < m.len - 1 ? m.i + 2 : m.len - 1;
            int ax = m.xs[lead], ay = m.ys[lead];
            for (int j = 0; j < IG_MD_INT; j++)
            {
                IgInt &t = Md.it[j];
                if (t.used) { continue; }
                t.used = 1; t.i = 0; t.len = (int8_t)IgLine(ax <= 5 ? 5 : 6, 5, ax, ay, t.xs, t.ys, 16);
                break;
            }
        }
    }
    for (int j = 0; j < IG_MD_INT; j++)                        // outgoing: one cell a frame
    {
        IgInt &t = Md.it[j];
        if (!t.used) { continue; }
        t.i++;
        if (t.i >= t.len - 1)
        {
            t.used = 0;
            for (int q = 0; q < IG_MD_BLA; q++)
            {
                if (Md.bl[q].used) { continue; }
                Md.bl[q].used = 1; Md.bl[q].age = 0; Md.bl[q].x = t.xs[t.len - 1]; Md.bl[q].y = t.ys[t.len - 1];
                break;
            }
        }
    }
    static const int8_t rad[9] = {0, 1, 1, 2, 2, 2, 1, 1, 0};
    for (int q = 0; q < IG_MD_BLA; q++)                        // a blast takes out what it catches
    {
        IgBlast &b = Md.bl[q];
        if (!b.used) { continue; }
        b.age++;
        int r = rad[b.age / 2 < 8 ? b.age / 2 : 8];
        for (int k = 0; k < IG_MD_MIS; k++)
        {
            IgMis &m = Md.m[k];
            if (m.used && IgAbs(m.xs[m.i] - b.x) + IgAbs(m.ys[m.i] - b.y) <= (r > 1 ? r : 1)) { m.used = 0; }
        }
        if (b.age >= 18) { b.used = 0; }
    }
    for (int k = 0; k < IG_MD_MIS; k++)                        // one that got through
    {
        IgMis &m = Md.m[k];
        if (!m.used || m.i < m.len - 1) { continue; }
        m.used = 0;
        for (int c = 0; c < 4; c++)
        {
            if (((Md.alive >> c) & 1) && IgMdCity(c, m.xs[m.len - 1])) { Md.alive &= (uint8_t)~(1 << c); Md.hitCity = (uint8_t)c; Md.hitAge = 1; }
        }
    }
    // draw: the base, the cities, a city that was just hit, the trails, the interceptors, the blasts
    IgPx(5, 7); IgPx(6, 7); IgPx(5, 6); IgPx(6, 6);
    for (int c = 0; c < 4; c++) { if ((Md.alive >> c) & 1) { for (int e = 0; e < 2; e++) { if (IgCityX[c][e] >= 0) { IgPx(IgCityX[c][e], 7); } } } }
    if (Md.hitAge > 0)
    {
        if (Md.hitAge < 24 && ((Md.hitAge / 3) % 2) == 0)
        {
            for (int e = 0; e < 2; e++) { int x = IgCityX[Md.hitCity][e]; if (x >= 0) { IgPx(x, 7); IgPx(x, 6); } }
        }
        Md.hitAge = Md.hitAge >= 24 ? 0 : Md.hitAge + 1;
    }
    for (int k = 0; k < IG_MD_MIS; k++) { IgMis &m = Md.m[k]; if (m.used) { for (int p = 0; p <= m.i; p++) { IgPx(m.xs[p], m.ys[p]); } } }
    for (int j = 0; j < IG_MD_INT; j++) { IgInt &t = Md.it[j]; if (t.used) { IgPx(t.xs[t.i], t.ys[t.i]); } }
    for (int q = 0; q < IG_MD_BLA; q++)
    {
        IgBlast &b = Md.bl[q];
        if (!b.used) { continue; }
        int r = rad[b.age / 2 < 8 ? b.age / 2 : 8];
        if (r == 0) { IgPx(b.x, b.y); continue; }
        for (int x = b.x - r; x <= b.x + r; x++) { for (int y = b.y - r; y <= b.y + r; y++) { if (IgAbs(x - b.x) + IgAbs(y - b.y) == r) { IgPx(x, y); } } }
    }
}

// ---- 4: snake - it hunts a blinking dot and grows; at full length it blinks and starts again ----
#define IG_SN_MAX 96
#define IG_SN_FULL 15
struct IgSnake { uint8_t body[IG_SN_MAX]; uint8_t len, food, done; } Sn;   // body[0] = the head, cell = y * 12 + x
uint8_t IgPrev[96], IgQ[96], IgPath[96], IgBlocked[96];

// shortest way from a to b around the blocked cells; fills IgPath (first step first) and returns its length, or -1
int IgBfs(uint8_t a, uint8_t b)
{
    memset(IgPrev, 255, sizeof(IgPrev));
    int qh = 0, qt = 0;
    IgQ[qt++] = a; IgPrev[a] = a;
    while (qh < qt)
    {
        uint8_t c = IgQ[qh++];
        if (c == b)
        {
            int n = 0;
            for (uint8_t p = c; p != a; p = IgPrev[p]) { n++; }
            int k = n;
            for (uint8_t p = c; p != a; p = IgPrev[p]) { IgPath[--k] = p; }
            return n;
        }
        int cx = c % 12, cy = c / 12;
        static const int8_t ddx[4] = {1, -1, 0, 0}, ddy[4] = {0, 0, 1, -1};
        for (int d = 0; d < 4; d++)
        {
            int nx = cx + ddx[d], ny = cy + ddy[d];
            if (nx < 0 || nx > 11 || ny < 0 || ny > 7) { continue; }
            uint8_t n = (uint8_t)(ny * 12 + nx);
            if (IgPrev[n] != 255 || IgBlocked[n]) { continue; }
            IgPrev[n] = c; IgQ[qt++] = n;
        }
    }
    return -1;
}

void IgSnakeBlock(const uint8_t *body, int from, int to)        // block body[from..to-1]
{
    memset(IgBlocked, 0, sizeof(IgBlocked));
    for (int i = from; i < to; i++) { IgBlocked[body[i]] = 1; }
}

void IgSnakeFood()
{
    uint8_t freeN = 0, pick;
    memset(IgBlocked, 0, sizeof(IgBlocked));
    for (int i = 0; i < Sn.len; i++) { IgBlocked[Sn.body[i]] = 1; }
    for (int c = 0; c < 96; c++) { freeN += !IgBlocked[c]; }
    pick = (uint8_t)IgRnd(freeN);
    for (int c = 0; c < 96; c++) { if (!IgBlocked[c]) { if (pick == 0) { Sn.food = (uint8_t)c; return; } pick--; } }
}

void IgSnakeStart()
{
    Sn.len = 3; Sn.body[0] = 4 * 12 + 3; Sn.body[1] = 4 * 12 + 2; Sn.body[2] = 4 * 12 + 1;
    Sn.food = 4 * 12 + 8; Sn.done = 0;
}

bool IgSnakeSafe(int n)                                         // after following IgPath[0..n-1], can the head still reach the tail?
{
    static uint8_t b[IG_SN_MAX + 1];
    int len = Sn.len;
    memcpy(b, Sn.body, len);
    uint8_t path[IG_SN_MAX];
    memcpy(path, IgPath, n);
    for (int i = 0; i < n; i++)
    {
        memmove(b + 1, b, len);
        b[0] = path[i];
        if (i < n - 1) { /* the tail moves on */ } else { len++; }
    }
    if (len > IG_SN_MAX) { len = IG_SN_MAX; }
    IgSnakeBlock(b, 1, len - 1);
    bool ok = IgBfs(b[0], b[len - 1]) >= 0;
    memcpy(IgPath, path, n);
    return ok;
}

void IgSnakeStep()
{
    if (Sn.done > 0)
    {
        Sn.done--;
        if ((Sn.done / 4) % 2 == 0) { for (int i = 0; i < Sn.len; i++) { IgPx(Sn.body[i] % 12, Sn.body[i] / 12); } }
        if (Sn.done == 0) { IgSnakeStart(); IgF = 0; }
        return;
    }
    if ((IgF % 3) == 0)                                         // a step every 3 frames
    {
        int nxt = -1;
        IgSnakeBlock(Sn.body, 0, Sn.len - 1);
        int n = IgBfs(Sn.body[0], Sn.food);
        if (n > 0 && IgSnakeSafe(n)) { nxt = IgPath[0]; }
        else                                                    // follow the tail until the way to the dot is safe
        {
            IgSnakeBlock(Sn.body, 1, Sn.len - 1);
            int t = IgBfs(Sn.body[0], Sn.body[Sn.len - 1]);
            if (t > 0) { nxt = IgPath[0]; }
            else
            {
                IgSnakeBlock(Sn.body, 0, Sn.len - 1);
                static const int8_t ddx[4] = {1, -1, 0, 0}, ddy[4] = {0, 0, 1, -1};
                int hx = Sn.body[0] % 12, hy = Sn.body[0] / 12;
                for (int d = 0; d < 4 && nxt < 0; d++)
                {
                    int x = hx + ddx[d], y = hy + ddy[d];
                    if (x >= 0 && x <= 11 && y >= 0 && y <= 7 && !IgBlocked[y * 12 + x]) { nxt = y * 12 + x; }
                }
            }
        }
        if (nxt < 0) { Sn.done = 40; }                          // boxed in: blink and start again
        else
        {
            bool eat = nxt == Sn.food;
            if (eat && Sn.len < IG_SN_MAX) { Sn.len++; }
            memmove(Sn.body + 1, Sn.body, Sn.len - 1);
            Sn.body[0] = (uint8_t)nxt;
            if (eat)
            {
                if (Sn.len >= IG_SN_FULL) { Sn.done = 40; }
                else { IgSnakeFood(); }
            }
        }
    }
    for (int i = 0; i < Sn.len; i++) { IgPx(Sn.body[i] % 12, Sn.body[i] / 12); }
    if (!Sn.done && ((IgF / 4) % 2) == 0) { IgPx(Sn.food % 12, Sn.food / 12); }   // the dot blinks
}

// ---- 5: meteor dodge - a little ship shoots the meteors it can reach and steps out of the way of the rest ----
#define IG_MT_N 6
struct IgMeteor { int8_t x, y, rate, used; };
struct IgShot   { int8_t x, y, used; };
struct IgBurst  { int8_t x, y, age, used; };
struct IgMt { int8_t sx; uint16_t nextSpawn; IgMeteor m[IG_MT_N]; IgShot s[2]; IgBurst b[4]; } Mt;

void IgMtStart() { memset(&Mt, 0, sizeof(Mt)); Mt.sx = 5; Mt.nextSpawn = 4; }

void IgMtFire()
{
    for (int k = 0; k < 2; k++) { if (!Mt.s[k].used) { Mt.s[k].used = 1; Mt.s[k].x = Mt.sx; Mt.s[k].y = 5; return; } }
}

int IgMtShots(int x)                                            // shots in the air (in column x, or all with x < 0)
{
    int n = 0;
    for (int k = 0; k < 2; k++) { if (Mt.s[k].used && (x < 0 || Mt.s[k].x == x)) { n++; } }
    return n;
}

void IgMtStep()
{
    if (IgF >= Mt.nextSpawn)
    {
        for (int k = 0; k < IG_MT_N; k++)
        {
            if (Mt.m[k].used) { continue; }
            Mt.m[k].used = 1; Mt.m[k].x = (int8_t)IgRnd(12); Mt.m[k].y = 0; Mt.m[k].rate = (int8_t)(4 + IgRnd(4));
            break;
        }
        Mt.nextSpawn = (uint16_t)(IgF + 8 + IgRnd(11));
    }
    for (int k = 0; k < IG_MT_N; k++) { if (Mt.m[k].used && IgF % Mt.m[k].rate == 0) { Mt.m[k].y++; } }
    for (int k = 0; k < 2; k++) { if (Mt.s[k].used) { Mt.s[k].y--; } }
    for (int k = 0; k < 2; k++)                                 // a shot meets a meteor: a burst
    {
        IgShot &s = Mt.s[k];
        if (!s.used) { continue; }
        for (int j = 0; j < IG_MT_N; j++)
        {
            IgMeteor &m = Mt.m[j];
            if (m.used && m.x == s.x && (m.y == s.y || m.y == s.y + 1))
            {
                m.used = 0; s.used = 0;
                for (int q = 0; q < 4; q++) { if (!Mt.b[q].used) { Mt.b[q].used = 1; Mt.b[q].x = m.x; Mt.b[q].y = m.y > s.y ? m.y : s.y; Mt.b[q].age = 0; break; } }
                break;
            }
        }
    }
    for (int k = 0; k < 2; k++) { if (Mt.s[k].used && Mt.s[k].y < 0) { Mt.s[k].used = 0; } }
    for (int k = 0; k < IG_MT_N; k++) { if (Mt.m[k].used && Mt.m[k].y > 7) { Mt.m[k].used = 0; } }
    int danger = -1, target = -1;                               // the pilot
    for (int k = 0; k < IG_MT_N; k++)
    {
        IgMeteor &m = Mt.m[k];
        if (!m.used) { continue; }
        if (danger < 0 && m.y >= 4 && IgAbs(m.x - Mt.sx) <= 1) { danger = k; }
        if (target < 0 || m.y > Mt.m[target].y) { target = k; }
    }
    if ((IgF % 2) == 0)
    {
        if (danger >= 0 && IgMtShots(Mt.m[danger].x) == 0)
        {
            int dxm = Mt.m[danger].x;
            if (dxm == Mt.sx) { if ((IgF % 4) == 0 && IgMtShots(-1) < 2) { IgMtFire(); } }
            else
            {
                int step = dxm < Mt.sx ? 1 : -1;                // step away from it
                if (Mt.sx + step >= 1 && Mt.sx + step <= 10) { Mt.sx += step; }
            }
        }
        else if (target >= 0)
        {
            int tgt = IgClamp(Mt.m[target].x, 1, 10);
            if (tgt != Mt.sx) { Mt.sx += IgSgn(tgt - Mt.sx); }
            else if (IgMtShots(-1) < 2 && IgMtShots(Mt.sx) == 0) { IgMtFire(); }
        }
    }
    IgPx(Mt.sx - 1, 7); IgPx(Mt.sx, 7); IgPx(Mt.sx + 1, 7); IgPx(Mt.sx, 6);
    for (int k = 0; k < IG_MT_N; k++) { if (Mt.m[k].used) { IgPx(Mt.m[k].x, Mt.m[k].y); } }
    for (int k = 0; k < 2; k++) { if (Mt.s[k].used) { IgPx(Mt.s[k].x, Mt.s[k].y); } }
    for (int q = 0; q < 4; q++)
    {
        IgBurst &b = Mt.b[q];
        if (!b.used) { continue; }
        b.age++;
        if (b.age <= 2)      { IgPx(b.x + 1, b.y); IgPx(b.x - 1, b.y); IgPx(b.x, b.y + 1); IgPx(b.x, b.y - 1); }
        else if (b.age <= 4) { IgPx(b.x + 1, b.y + 1); IgPx(b.x - 1, b.y - 1); IgPx(b.x - 1, b.y + 1); IgPx(b.x + 1, b.y - 1); }
        else                 { b.used = 0; }
    }
}

// ---- which one, and one frame of it ----
uint8_t IdleMode() { return (uint8_t)((LedFlags >> 2) & 7); }

void IgStart(uint8_t game)
{
    IgGame = game; IgF = 0;
    switch (game)
    {
        case 1: IgPongStart(); break;
        case 2: IgBrkStart(); break;
        case 3: IgMdStart(); break;
        case 4: IgSnakeStart(); break;
        default: IgMtStart(); break;
    }
}

void IdleBegin(uint32_t seed)                                    // the matrix just went idle (or a preview starts)
{
    IgSeed = seed ? seed : 0x2F6B1D3Bu;
    IgRun = 0;
    uint8_t mode = IdleMode();
    if (mode == IG_ROTATE) { IgLast = (uint8_t)(IgLast % IG_GAMES + 1); IgStart(IgLast); }
    else if (mode >= 1 && mode <= IG_GAMES) { IgStart(mode); }
}

void IdleFrame(unsigned long now)                               // one frame of the idle animation (LED_FPS a second)
{
    uint8_t mode = IdleMode();
    if (mode == IG_TRACE || mode > IG_ROTATE) { DrawIdleTrace(now); return; }
    if (mode == IG_ROTATE && ++IgRun >= IG_ROT_FRAMES) { IgRun = 0; IgLast = (uint8_t)(IgLast % IG_GAMES + 1); IgStart(IgLast); }
    switch (IgGame)
    {
        case 1: IgPongStep(); break;
        case 2: IgBrkStep(); break;
        case 3: IgMdStep(); break;
        case 4: IgSnakeStep(); break;
        default: IgMtStep(); break;
    }
    IgF++;
}

void UpdateMatrix()
{
    static unsigned long last = 0;
    unsigned long now = millis();
    if (now - last < (1000 / LED_FPS)) { return; }
    last = now;
    bool blink = (now / 250) & 1;

    FrameClear();
    CollectErrors(now);

    int8_t up = UpdateShow();                    // 1.9.2: firmware update - "UP" and how far the download got
    if (up >= 0)
    {
        DrawText(2, 0, "UP");
        if (up > 100)                            // the WiFi module checks and installs it: the bar blinks
        {
            if (blink) { for (int c = 0; c < 12; c++) { FramePixel(7, c, 1); } }
        }
        else
        {
            int n = (up * 12 + 50) / 100;
            for (int c = 0; c < n; c++) { FramePixel(7, c, 1); }
            if (n < 12) { FramePixel(7, n, blink); }
        }
        Matrix.renderBitmap(Frame, 8, 12);
        return;
    }

    if (!MarqueeActive)
    {
#if ENABLE_WIFI
        if (PendingIpScroll)
        {
            PendingIpScroll = false;
            MarqueeStart(WifiText, 0);
            LastIpScroll = now;
        }
        else
#endif
        if (ErrN > 0 && (long)(now - ErrNextAt) >= 0)
        {
            if (ErrNext >= ErrN) { ErrNext = 0; }
            uint8_t code = ErrCodes[ErrNext++];
            char text[32];
            ErrorText(code, text, sizeof(text));
            MarqueeStart(text, (code >= 1 && code <= 4) ? 1 : 2);
        }
#if ENABLE_WIFI
        // Re-scroll the address every minute while the page isn't connected (and nothing is wrong)
        else if (ErrN == 0 && (LedFlags & 2) && WifiUp && !ClientUp && !UsbPage && WifiText[0] != 'E'
                 && (now - LastIpScroll) >= IP_SCROLL_REPEAT_MS)
        {
            LastIpScroll = now;
            MarqueeStart(WifiText, 0);
        }
#endif
    }

    if (MarqueeActive)
    {
        DrawMarquee(now);
        if (!MarqueeActive && MarqueeKind != 0)
        {
            ErrNextAt = now + (MarqueeKind == 1 ? 1500UL : 8000UL);   // a moment of the view between scrolls
        }
    }
    else
    {
        // 2.1: idle = no position commands for 20 s, or the page just chose an animation (shown at once, until a
        // position command comes). A game plays over the motor bars or the seat horizon; the trace, as before, not
        // over a live horizon.
        bool idle = (now - LastPosMillis) > LED_IDLE_AFTER_MS
                    || ((long)(IdlePreviewUntil - now) > 0 && (long)(LastPosMillis - IdlePreviewFrom) < 0);
        uint8_t im = IdleMode();
        bool anim = idle && (LedFlags & 1) && ErrN == 0 && LedView != 2
                    && ((im >= 1 && im <= IG_ROTATE) || !(LedView == 1 && SensorFresh()));
        if (anim != IdleShowing)
        {
            IdleShowing = anim;
            if (anim) { IdleBegin((uint32_t)micros() ^ ((uint32_t)now << 11) ^ 0x9E3779B9u); }
        }
        if (anim)                                { IdleFrame(now); }
        else if (LedView == 1 && SensorFresh())  { DrawHorizon(); }
        else if (LedView == 2)                   { FramePixel(7, 11, (now % 3000UL) < 150); }   // quiet: heartbeat
        else                                     { DrawBars(blink); }
    }
#if FW_BETA
    FramePixel(0, 11, ((now / 500) & 1) != 0);   // 2.2.0b1: the top-right LED blinks - beta firmware
#endif
    Matrix.renderBitmap(Frame, 8, 12);
}

#else
uint8_t MatrixError() { return 255; }          // no matrix: nothing shown
#endif // LED_MATRIX
// ==== LED MATRIX END ====

//****************************************************************************************************************
//    setup / loop
//****************************************************************************************************************

void setup()
{
#ifdef R_SYSTEM
    // Why did the board (re)start?  Keep the reset flags for [rdd], then clear them so the next reset is reported
    // on its own.  RSTSR2.CWSF: 0 = cold start (the supply was really off or collapsed), set to 1 here, and only a
    // power-on reset clears it again - so after a reset button / upload / watchdog it reads 1 ("warm").
    ResetFlags[0] = R_SYSTEM->RSTSR0;
    ResetFlags[1] = (uint8_t)R_SYSTEM->RSTSR1;
    ResetFlags[2] = R_SYSTEM->RSTSR2;
    R_SYSTEM->RSTSR0 = 0;
    R_SYSTEM->RSTSR1 = 0;
    R_SYSTEM->RSTSR2 = 1;
    ResetCwsfOk = (R_SYSTEM->RSTSR2 & 1) ? 1 : 0;
#endif

    UsbStart();                                  // 2.0: the connector to the main chip, or the WiFi chip's bridge
    RaiseSerialRxPriority();                     // 1.9.6: before the PID interrupt starts - see v1.9.6

#ifdef DWT
    // cycle counter for ISR load measurement
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif

#if SERVO_STEPDIR
    ReadServoSettings();                        // 2.2: the pins depend on the flags (servo-on level, home switches)
    ServoPinsInit();                            // servos off: the seat sinks onto its stops while the board starts
    HomeSince = millis();
#else
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        pinMode(ENApin[m], OUTPUT);
        pinMode(ENBpin[m], OUTPUT);
        digitalWrite(ENApin[m], LOW);
        digitalWrite(ENBpin[m], LOW);
    }
#endif
    pinMode(LED_BUILTIN, OUTPUT);

    analogReadResolution(ADC_BITS);
#if !SERVO_STEPDIR
    for (uint8_t m = 0; m < NUM_MOTORS; m++) { (void)analogRead(FeedbackPin[m]); }   // configure the pins now, not in the ISR
#endif

    // 1. PWM first - it must get the GPT channels that belong to D9/D10/D11
    ReadEEProm();
    ReadBoardSettings();
    ReadSeatSetup();                            // 1.9: level trim and limits (needs the two above)
    ReadSoftStart();                            // 1.9.1: soft-start speed
    ReadDriverType();                           // 2.1.2: IBT-2 or PWM + direction
    ReadQuietHold();                            // 2.2.1: quiet hold on / off and its level
    ReadBoardPark();                            // 2.2.0b2: park on the board (and the button's pins)
    ReadFanSettings();                          // 2.2.0b3: the Motion Shield's fan - found, and a first speed, before
    FanBegin();                                 //   WiFi (whose connect takes seconds)
#if IMU_PORT
    Serial1.begin(ImuBauds[ImuBaudIdx]);        // the baud rate that worked last time (9600 if never)
    RaiseSerialRxPriority();                     // 1.9.6
    ImuBaudSince = millis();
#endif
    ApplyPwmFrequencies();
    for (uint8_t m = 0; m < NUM_MOTORS; m++) { SetPwmQ(m, 0); }
    UpdatePIDLimits();
    UpdateSmoothingRate();

    // 2. Start the smoothed goals from wherever the motors actually are; the target is the centre - with a level
    //    trim (1.9) that is the level seat.  1.9.1: with the soft start the goal starts exactly at the pot (even
    //    past a travel limit - the seat may have ridden down while the rig was off) and creeps to the centre once
    //    the motors are switched on (EnableMotor() below); without it, as before, from inside the travel limits.
    for (uint8_t m = 0; m < NUM_MOTORS; m++)
    {
        SetTarget(m, 512);
        BpRefT[m] = (int16_t)CmdTarget[m];      // 2.2.0b2: motion is measured from here
#if SERVO_STEPDIR
        int fb = 0;                             // 2.2: unknown until homed - the bottom
#else
        int fb = analogRead(FeedbackPin[m]);
#endif
        int fb10 = constrain(fb >> POS_SHIFT, TargetLo[m], TargetHi[m]);
        GoalAcc[m] = (SoftRate > 0) ? ((long)fb << 8) : ((long)fb10 << 12);
        Goal_q[m] = (SoftRate > 0) ? fb : (fb10 << POS_SHIFT);
        Feedback_q[m] = fb;
        FbRaw_q[m] = fb;
        FbHeld[m] = 0;
        PidLastPosition[m] = fb;
    }

    // 3. LED matrix (takes one of the remaining timers)
#if LED_MATRIX
    Matrix.begin();
    FrameClear();
    DrawText(2, 1, "R4");                       // stays up while WiFi connects
    Matrix.renderBitmap(Frame, 8, 12);
    delay(600);
#endif

    // 3b. WiFi - done before the motors are enabled because WiFi.begin() blocks for up to the timeout.
#if ENABLE_WIFI
    ReadWifiMemory();                           // 1.9.2: the name and password it last joined with
    bool wifiOk = false;
#ifdef R_SYSTEM
    // 2.2.2: a warm start (reset button, upload, Restart) with the connector on the main chip: the WiFi chip kept
    // running through the reset - restart it and join from loop() (ServiceNetwork), as after [kE1]
    if ((ResetFlags[2] & 1) && UsbNative && WiFi.status() != WL_NO_MODULE)
    {
        RestartModule();
        BootModuleReset = (ModuleRestartAt != 0);
    }
#endif
    if (!BootModuleReset) { wifiOk = ConnectWifi(); }
    if (*UsbPort)                               // a terminal has the USB port open: print one text line
    {
        UsbPrint(wifiOk ? "SMC3_R4 v" FW_VERSION " WiFi connected, IP "
                        : (BootModuleReset ? "SMC3_R4 v" FW_VERSION " WiFi chip restarted, joining"
                                           : "SMC3_R4 v" FW_VERSION " WiFi failed, code "));
        if (!BootModuleReset) { UsbPrint(WifiText); }
#if FW_BETA
        UsbPrint(" BETA - not tested on a rig yet");
#endif
        UsbPrint(" " FW_CAPS "\r\n");          // 1.9.2: the page finds this text in a .bin to see what it can do
    }
#if LED_MATRIX
    if (wifiOk && WifiText[0] != 'E') { PendingIpScroll = true; }   // the address scrolls once the loop runs
    LastIpScroll = millis();                    // (a WiFi problem scrolls as an ERROR instead)
#endif
#endif

    BpState = BP_RUN; BpWhy = 0; BpFault = 0; BpMask = 0;   // 2.2.0b2 (a fresh start)
    // 4. Control loop
    bool ok = StartPidTimer();
    if (!ok)
    {
        // No timer available: leave everything disabled and flash the built-in LED forever.
        while (1) { digitalWrite(LED_BUILTIN, HIGH); delay(100); digitalWrite(LED_BUILTIN, LOW); delay(100); }
    }

#if SERVO_STEPDIR
    if (!StartStepTimer())                       // 2.2: the pulse interrupt
    {
        while (1) { digitalWrite(LED_BUILTIN, HIGH); delay(100); digitalWrite(LED_BUILTIN, LOW); delay(100); }
    }
    HomeWant = 7;                                // home (the servos were released since the board started), then on
    HomeState = HS_SETTLE;
    for (uint8_t m = 0; m < NUM_MOTORS; m++) { DisableReason[m] = DIS_HOMING; }
    if (ServoFlags & SF_SWITCHES) { ServoHomeStart(false); }
#else
    // 5. Enable the motors (same as the original, which enables at startup) - 2.2.0b2: unless "park on its own" is
    //    on: then the board starts parked (the motors off, the seat where it rests) and rises evenly when SimHub
    //    moves (or the button / Enable Motors)
    if (BpAutoSec && BpValid)
    {
        BpState = BP_PARKED; BpWhy = BP_WHY_BOOT; BpMask = BpUse; BpSince = millis();
        for (uint8_t m = 0; m < NUM_MOTORS; m++) { DisableReason[m] = DIS_PARKED; }
    }
    else
    {
        for (uint8_t m = 0; m < NUM_MOTORS; m++) { EnableMotor(m); }
    }
#endif
    LastPacketMillis = millis();
    LastPosMillis = millis();
    BpMoveMillis = millis();
}

void loop()
{
    unsigned long now = millis();
    uint32_t loopStartUs = micros();

    if (UsbDoubleResetAt && (now - UsbDoubleResetAt) > USB_DT_MS) { UsbDoubleResetAt = 0; UsbDoubleResetMark(false); }
    CheckSerial();
    if (RebootReq) { RebootBoard(); return; }   // 2.0
    now = millis();                             // 1.9.5: the commands just parsed stamped millis() - keep "now" at or after
                                                // them, or "now - LastPacketMillis" wraps (a one-pass LOW POWER, and page
                                                // mode ending at once)

#if IMU_PORT
    PollImu();
    ServiceImu(now);
#endif
#if SERVO_STEPDIR
    ServoTask(now);                             // 2.2: homing
#endif
#if FW_BETA
    {
        static bool betaLed = false;            // 2.2.0b1: the built-in LED blinks once a second - a beta
        bool on = ((now / 500) & 1) != 0;
        if (on != betaLed) { betaLed = on; digitalWrite(LED_BUILTIN, on ? HIGH : LOW); }
    }
#endif

    if (now - LastMonitorMillis >= 20)          // every 20 ms, like the original
    {
        LastMonitorMillis = now;
        SendMonitorData();
    }

    // Comms timeout -> quarter power, as in the original (PowerScale 9 instead of 7) - 1.9.1: not while a motor is
    // still creeping to its position after power-up (it may need full power to lift the seat back)
    BoardParkTask(now);                         // 2.2.0b2: park on the board (the game stopped, the button)
    FanTask(now);                               // 2.2.0b3: the Motion Shield's fan (one I2C transfer per 100 ms at most)
    if (ParkMask && (long)(ParkUntil - now) <= 0) { ParkMask = 0; UpdateLimits(); }   // 2.1.1: the page went away
    bool creeping = AnySoftStart() || BpState == BP_PARKING || BpState == BP_UNPARKING;   // 2.2.0b2: full power
    PowerScale = ((now - LastPacketMillis) > COMMS_TIMEOUT_MS && !creeping) ? 9 : 7;
    if (creeping)
    {
        for (uint8_t m = 0; m < NUM_MOTORS; m++)
        {
            if (SoftStart[m] && (now - SoftSince[m]) > SOFT_MAX_MS) { SoftStart[m] = 0; }   // never stuck creeping
            if (OutBack[m] && !SoftStart[m] && (now - SoftSince[m]) > SOFT_MAX_MS) { OutBack[m] = 0; }  // nor outside
        }
    }

#if ENABLE_WIFI
    if (ModuleRestartReq) { RestartModule(); }  // 1.9.7: [kE1] from the page
    if (UsbPage)                                // 1.9.5: the page is on the USB cable - no WiFi calls at all
    {
        ServiceUsbPage(now);
    }
    else
    {
        ServiceOta(now);                        // 1.9.2: firmware update, one step per pass
        ServiceNetwork(now);
    }
#endif

#if LED_MATRIX
    UpdateMatrix();
#endif

    uint32_t loopUs = micros() - loopStartUs;       // a long pass delays SimHub's commands (diagnostics)
    if (loopUs > LoopMaxUs) { LoopMaxUs = loopUs; }
}
