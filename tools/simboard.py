"""
Simulated SMC3_R4 board (firmware 1.9, or 1.3-1.8 behaviour with --fw) - try smc3_scope without a rig, and
test its tuning and diagnostics against known faults.

  python3 tools/simboard.py 4210 --tuned            then:  python3 scope/smc3_scope.py --host 127.0.0.1

Same TCP protocol, telemetry and control law as the firmware; worm-geared motor model; plus fault injection:

  --reverse M          motor M's drive is reversed (motor wires swapped)
  --swap-motors A,B    channel A's bridge drives physical motor B and vice versa
  --swap-pots A,B      feedback channel A reads physical pot B and vice versa
  --noisy M            pot noise of 5 counts on motor M
  --glitch M           pot wiper drops out (reads ~0 for 1 ms) every ~1.5 s
  --dead M             no power reaches motor M
  --slip M             pot of motor M doesn't turn with it (slipped coupling)
  --oneway M           motor M can only move up (one half of the bridge dead)
  --simhub             a fake SimHub drives all three motors over "USB"
  --simhub-after SEC   ... starting SEC seconds after the first client connects
                       (or send [zs1] / [zs0] over TCP to switch it on / off)
  --reboot-at SEC      board restarts SEC seconds after start (cold start, connection dropped)
  --pwmmax0 M          motor M starts with PWMmax 0 (as after an auto-tune safety stop)
  --hunt M             motor M starts with Kp 1600 (hunts at rest)
  --fw N               13, 14, 15, 16, 17, 18 or 19 (default 19)

Rig layout (page 2.1):
  --layout tl          default: motors 1 and 2 lift the front corners (roll from their difference, pitch from their
                       average, 0.03 degrees per count, the rear rides on a pivot) and motor 3 slides the rear left
                       and right - traction loss, the seat turning about a pivot at the front, 0.02 degrees per
                       count, higher numbers = rear to the RIGHT
  --layout lifts       three lifts: roll from motors 1 and 2, pitch from their average against motor 3
  --tl-left            (tl) higher numbers move the rear to the LEFT instead

Motion sensor (firmware 1.8): a WT901C on the seat (mounted 1.3/-0.8 degrees off level):
  --imu HZ             sensor fitted, sending at HZ (10 = factory setting, 100 after "set to 100 Hz")
  --imu-no-tx          the board's TX isn't wired to the sensor, so "set to 100 Hz" does nothing
  --imu-lost-at SEC    the sensor goes quiet SEC seconds after start
  --flex               bouncy seat: the frame flexes (4 Hz, little damping) instead of following stiffly
  --slop M:COUNTS      play in motor M's linkage: the seat doesn't follow until the motor moves COUNTS
  --heavy M            heavy load on motor M: lifting needs much more drive, the more the higher it is
  --pot-noise M:SIGMA  pot noise of SIGMA counts (1 sigma) on motor M, with the odd bigger spike - like a pot whose
                       wires pick up the motor's PWM (page 2.4: auto-tune must not take that for a wrong-way move)
  --sag M              motor M's gearbox can be driven backwards: the seat's weight pulls it towards lower numbers
                       whenever the drive is weak (it sinks while gently driven up)
  --sag-pull X         how hard (drive units, default 0.09; 0.2 = it sinks even at a fifth of full drive)
  --sag-high M         like --sag, but the weight pulls motor M towards HIGHER numbers (a lift whose numbers run the
                       other way - the full check notices which way a corner sinks, page 2.6)
  --pot-glitches M:N   motor M's pot wiper loses contact about N times a second: single readings 16-40 counts off,
                       now and then a burst of them lasting up to 25 ms (page 2.4.1: nothing may take that for a move)
  --no-potfilter       firmware 1.9.3: no pot glitch filter - the PID and the telemetry see every glitch (the default
                       is 1.9.4, which holds the last good reading through a glitch of up to 10 ms)
  --sensor-on          start with the sensor switched on in the board's settings

Seat set-up (firmware 1.9):
  --seat-tilt R:P      the seat isn't level with every motor at 512: R degrees roll, P degrees pitch
  --stops M:LO:HI      motor M hits a mechanical stop at pot LO and HI (default 30 and 993 for every motor)
  --seat-setup         start with a saved seat set-up (level trims, travel limits, end stops, tilt limits)

Soft start (firmware 1.9.1): after power-up and Enable Motors each motor creeps to its position (60 counts/s):
  --start M:POT        motor M's pot reads POT at power-up (the seat rode down while the rig was off); the board then
                       heads for its centre (512 + level trim), as the real one does
  --old19              firmware 1.9 without the soft start (diagnostics frame version 3)

Firmware update over WiFi (firmware 1.9.2+; the simulator says 1.9.4, the default): [uP=] [uT=] [uI=] [uJ=] [uGO] [uOK] [rdu]; the board fetches
http://<page>:<port>/ota/<token>.ota, decodes and checks it like the UNO R4 WiFi's WiFi module (magic, LZSS, CRC),
"programs" itself - it drops the connection, stays away ~4 s and comes back as the version in the file (1.9.2+ with
updates, 1.9.1 soft start only, 1.9 neither), with the soft start - and remembers its WiFi like 1.9.2 does.
  --fw191              firmware 1.9.1 (soft start, no updates from the page; diagnostics frame version 4)
  --wifi-fw X.Y.Z      the WiFi module's own firmware (default 0.5.2; 0.4.x = no progress while downloading,
                       older = refused)
  --ota-fail WHAT      crc = the file arrives damaged, flash = the WiFi module can't program the board

The USB port (page 2.8, firmware 1.9.5 USB page mode; the simulator says 1.9.6 unless an older version is asked for):
  --usb PATH           the board's USB serial port, as a pseudo-terminal: PATH becomes a link to it (open it like
                       COM5 - with smc3_scope.py --usb-bridge PATH --page ...). Over it the board speaks SMC3 as to
                       SimHub; after [kU1] (every second, or it ends after 5 s) it streams telemetry there instead and
                       stops serving WiFi, as 1.9.5 does
  --fw194              firmware 1.9.4: no USB page mode ([kU] is ignored, USB only answers SMC3 commands)
  --fw195              firmware 1.9.5
  --fw196              firmware 1.9.6
  --fw197              firmware 1.9.7 (the default is 1.9.8)
  --fw20               firmware 2.0: the USB connector is the main chip's (native port, no stall), [kZ R] restarts
                       the board; --fw20-esp: 2.0 with the WiFi chip on the connector (the saved setting 0);
                       --fw20b1: the test build 2.0b1 (no [kZ R])
  (1.9.7 and 1.9.8 were test builds, never released; 2.0 has their chip-restart handling on the classic setting)
  --usb-stall SEC      SEC s after page mode first starts, the board's USB output dies (nothing reaches the PC, the
                       PC's commands still arrive) until the port re-enumerates: the UNO R4 WiFi's known stall (page 2.9)
  --usb-lose-ku        every [kU1] over USB arrives damaged (counted as thrown-away bytes), as 1.9.5 could lose
                       them: the board answers but never switches to the cable (page 2.8.3)
  --usb-reset SEC      opening the USB port resets the board (as some USB-serial boards do): it restarts when the
                       first bytes arrive and doesn't answer for SEC seconds (WiFi joining in setup())
  --usb-unplug AT,FOR  test (page 2.8.2): AT s after the page first uses the cable, the cable is pulled (the port
                       goes away) for FOR s, then it is back as a new port

Park on the board (firmware 2.2.0b2, --fw222): the board parks the seat by itself when SimHub sends no motion (none, or
the same position) for the set time, and from a park button on D8; [kb n] settings, [kb P/U/S], [rdk] "SM3K".
  --bp-auto SEC        park on its own after SEC s, saved at start (with --bp-pos 150,150,512: the park positions)
  [zs2] over TCP       the fake SimHub sends one still position (a menu, a paused game); [zs1] moving, [zs0] off
  [zb 1] / [zb 0]      press / release the park button (simulator only)

Quiet hold (firmware 2.2.1, --fw221): [n on level] and [rdn] - the setting only; the simulated motors don't ring.

The Motion Shield's fan (firmware 2.2.0b3, --fw223 --fan): the board runs a 4-pin fan from the board temperature;
[kv n] settings, [rdv] "SM3V".  The board warms with the motors' work and cools with the fan's air.
  --fan-kind K         pwm (default), stuck (doesn't turn), 3pin (no speed control), 2pin (no speed signal)
  --fan-ambient C      the air around the board (default 25)
  [zv n] over TCP      simulator only: the air around the board is n C (the board follows within a minute or two);
                       [zv 200+n]: the board itself jumps to n C
  [zn n]               simulator only: the temperature sensor 0 fine, 1 open, 2 shorted
  [zf n]               simulator only: the fan 0 a PWM fan, 1 stuck, 2 3-pin, 3 2-pin
"""
import argparse, math, os, random, re, select, socket, struct, threading, time, urllib.request, zlib

ap = argparse.ArgumentParser()
ap.add_argument("port", type=int)
ap.add_argument("--bind", default="127.0.0.1")
ap.add_argument("--reverse", type=int, default=0)
ap.add_argument("--swap-motors", default="")
ap.add_argument("--swap-pots", default="")
ap.add_argument("--noisy", type=int, default=0)
ap.add_argument("--glitch", type=int, default=0)
ap.add_argument("--dead", type=int, default=0)
ap.add_argument("--slip", type=int, default=0)
ap.add_argument("--oneway", type=int, default=0)
ap.add_argument("--simhub", action="store_true")
ap.add_argument("--simhub-after", type=float, default=0)
ap.add_argument("--reboot-at", type=float, default=0)
ap.add_argument("--pwmmax0", type=int, default=0)
ap.add_argument("--hunt", type=int, default=0)
ap.add_argument("--fw", type=int, default=19)
ap.add_argument("--imu", type=float, default=0)
ap.add_argument("--imu-no-tx", action="store_true")
ap.add_argument("--imu-lost-at", type=float, default=0)
ap.add_argument("--imu-baud", type=int, default=0, help="the sensor's baud rate at start (default 9600 at <= 20 Hz, else 115200; 460800 = one the board doesn't try)")
ap.add_argument("--imu-angles-only", action="store_true", help="the sensor sends angles only (no acceleration / gyro)")
ap.add_argument("--imu-race", action="store_true", help="firmware <= 2.1's timing bug: with the sensor switched on the board loses it every few seconds")
ap.add_argument("--fw220", action="store_true", help="firmware 2.2.0b1 (DC build): 2.1.2b1 + the beta LED")
ap.add_argument("--servo", action="store_true", help="firmware 2.2.0b1 servo build (SERVO_STEPDIR): step/direction servo "
                "actuators, open loop, homed at power-up; no pots")
ap.add_argument("--servo-switches", action="store_true", help="servo build: home switches saved as the home method at start")
ap.add_argument("--servo-broken", type=int, default=0, help="servo build: motor M's home switch never closes (broken wire)")
ap.add_argument("--servo-wrongdir", type=int, default=0, help="servo build: motor M's drive turns the other way (Pn097)")
ap.add_argument("--servo-start", type=float, default=2500, help="servo build: where the actuators are at power-up (pulses)")
ap.add_argument("--fw2200", action="store_true", help="firmware 2.2.0: the release of 2.2.0b4 (no beta marks)")
ap.add_argument("--fw221", action="store_true", help="firmware 2.2.1: 2.2.0 + quiet hold ([n on level], [rdn]; on, medium at start)")
ap.add_argument("--fw224", action="store_true", help="firmware 2.2.0b4: 2.2.0b3 + coming back from the end stops with a noisy pot (switched on within 24 counts of an end stop counts too; back = 16 counts inside for 0.25 s)")
ap.add_argument("--fw223", action="store_true", help="firmware 2.2.0b3: 2.2.0b2 + the Motion Shield's fan ([kv], [rdv] SM3V); with --fan the shield is there")
ap.add_argument("--fan", action="store_true", help="2.2.0b3: the Motion Shield is there - its fan chip and the board's temperature")
ap.add_argument("--fan-kind", default="pwm", choices=["pwm", "stuck", "3pin", "2pin"], help="2.2.0b3: the fan on J_FAN (stuck: doesn't turn; 3pin: no speed control; 2pin: no speed signal)")
ap.add_argument("--fan-ambient", type=float, default=25.0, help="2.2.0b3: the air around the board, C (the board warms with the motors' work)")
ap.add_argument("--fw222", action="store_true", help="firmware 2.2.0b2: 2.2.0b1 + park on the board (on its own when the game stops, a park button on D8, [kb], [rdk] SM3K); with --servo the servo build")
ap.add_argument("--bp-auto", type=int, default=-1, help="2.2.0b2: park on its own after this many seconds, saved at start (with --bp-pos)")
ap.add_argument("--bp-pos", default="", help="2.2.0b2: park positions saved at start, e.g. 150,150,512")
ap.add_argument("--fw212", action="store_true", help="firmware 2.1.2b1: 2.1.1 + the motor driver type as a setting ([kD n], EEPROM 110-111)")
ap.add_argument("--drv", type=int, default=-1, help="2.1.2b1: the driver type saved at start (0 IBT-2, 1 PWM + direction; default: never set)")
ap.add_argument("--fw211b1", action="store_true", help="firmware 2.1.1b1: 2.1 + the sensor lock fixed, [rdj] SM3I, set-up only to a found sensor")
ap.add_argument("--fw2112", action="store_true", help="firmware 2.1.1b2: 2.1.1b1 + a motor creeps back from outside its end stops (robust to glitches, also with soft start off)")
ap.add_argument("--fw211", action="store_true", help="firmware 2.1.1: park, coming back up from wherever a motor rests, the sensor lock fix")
ap.add_argument("--fw2115", action="store_true", help="firmware 2.1.1b5: 2.1.1b4 + up to PWMrev's drive for a motor coming back that lags")
ap.add_argument("--fw2114", action="store_true", help="firmware 2.1.1b4: 2.1.1b3 + park mode ([kP mask])")
ap.add_argument("--fw2113", action="store_true", help="firmware 2.1.1b3: 2.1.1b2 with the end-stop exemption apart from the creep (PWMrev back, full power until back)")
ap.add_argument("--lift-hard", default="", help="M:FROM:EXTRA - lifting motor M needs EXTRA more drive past physical position FROM (the sunk end of a --sag / --sag-high lift: a corner PWMmax can't lift from there)")
ap.add_argument("--pot-offset", action="append", default=[], help="M:N - motor M's pot reads N counts more than where the motor is (its belt sits that far round)")
ap.add_argument("--tooth", type=float, default=37.0, help="counts one tooth of the pot belt moves the reading ([zt]: simulator only)")
ap.add_argument("--flex", action="store_true")
ap.add_argument("--slop", default="")
ap.add_argument("--supply-sag", type=float, default=0.0,
                help="test (page 2.9): a weak shared motor supply - when the motors together ask for more than 0.6 of "
                     "full drive, every motor gets less, by 1/(1 + SAG x the excess)")
ap.add_argument("--pot-crackle", default="",
                help="test (page 2.9): M:N - motor M's pot crackles about N times a second: bursts of 50-300 ms of "
                     "readings up to +-10 counts off - too small for the glitch filter, so the hold looks restless now "
                     "and then whatever the Kp (a worn track / dirty wiper)")
ap.add_argument("--stick", default="",
                help="test (page 2.9): M:FACTOR - motor M needs FACTOR x its friction to break loose from standstill "
                     "(stick-slip: held just short of the target it jerks now and then), e.g. 3:1.35")
ap.add_argument("--fric", action="append", default=[],
                help="test (page 2.9): M:PLUS:MINUS - motor M's friction (fraction of full drive) when driven towards "
                     "higher / lower counts, e.g. 3:0.23:0.19 for a rear slide that is harder to push left")
ap.add_argument("--heavy", type=int, default=0)
ap.add_argument("--pot-noise", default="")
ap.add_argument("--sag", type=int, default=0)
ap.add_argument("--sag-high", type=int, default=0,
                help="like --sag, but the seat's weight pulls this motor towards HIGHER numbers (a lift whose numbers "
                     "run the other way)")
ap.add_argument("--sag-pull", type=float, default=0.09)
ap.add_argument("--pot-glitches", action="append", default=[])
ap.add_argument("--sensor-on", action="store_true")
ap.add_argument("--seat-tilt", default="")
ap.add_argument("--deg-per-count", type=float, default=0.03, help="degrees the seat tilts per pot count of a lift (0.03; a real rig 0.005-0.01)")
ap.add_argument("--stops", action="append", default=[])
ap.add_argument("--seat-setup", action="store_true")
ap.add_argument("--layout", choices=["tl", "lifts"], default="tl")
ap.add_argument("--start", action="append", default=[])
ap.add_argument("--old19", action="store_true")
ap.add_argument("--fw191", action="store_true")
ap.add_argument("--wifi-fw", default="0.5.2")
ap.add_argument("--ota-fail", choices=["crc", "flash"], default=None)
ap.add_argument("--tl-left", action="store_true")
ap.add_argument("--load", type=float, default=0.0,
                help="a rider of this many kg: the lifts need more drive going up and less going down, every motor "
                     "carries more weight (slower to start and stop), the rear slide more friction")
ap.add_argument("--stalls", type=float, default=0.0,
                help="WiFi stalls (page 2.7.2): about every SEC seconds the board's loop blocks for 0.6-2.5 s - no "
                     "telemetry (the readings in between are lost) and the page's commands wait, then arrive in a burst")
ap.add_argument("--vmax", type=float, default=2200.0, help="counts/s at full drive (default 2200; ~1000 is a slow rig)")
ap.add_argument("--no-potfilter", action="store_true", help="firmware 1.9.3: no pot glitch filter (the PID sees every glitch)")
ap.add_argument("--tuned", action="store_true", help="start with sane settings (Kp 250, Ki 0, Kd 0, PWMmin 30, dead zone 2)")
ap.add_argument("--usb", default="", help="the board's USB port as a pseudo-terminal, linked at this path (page 2.8)")
ap.add_argument("--fw194", action="store_true", help="firmware 1.9.4: no USB page mode")
ap.add_argument("--fw195", action="store_true", help="firmware 1.9.5")
ap.add_argument("--fw196", action="store_true", help="firmware 1.9.6")
ap.add_argument("--fw197", action="store_true", help="firmware 1.9.7: the chip restart of 2.9/b2 (WiFi back 4 s later, no report)")
ap.add_argument("--fw20", action="store_true", help="firmware 2.0: native USB port (the main chip has the connector), [kZ R] reboot")
ap.add_argument("--fw20b1", action="store_true", help="the test build 2.0b1 (native USB, no [kZ R] reboot)")
ap.add_argument("--fw21", action="store_true", help="firmware 2.1: 2.0 + the idle animations (LED flags bits 2-4); [rd!] says 21")
ap.add_argument("--fw20-esp", action="store_true", help="firmware 2.0 with the WiFi chip on the connector (saved setting 0)")
ap.add_argument("--fw197-stuck", action="store_true",
                help="test (page 2.9): firmware 1.9.7 as it really behaved after [kE1] - the board never rejoins WiFi and "
                     "answers nothing on the cable either, until its reset button is pressed (never, here)")
ap.add_argument("--usb-stall-now", action="store_true", help="test (page 2.9): the USB output is stalled from power-up, until the port re-enumerates")
ap.add_argument("--usb-stall", type=float, default=0.0,
                help="test (page 2.9): SEC s after page mode first starts, the board's USB output dies (the UNO R4 WiFi's known "
                     "stall: input still works) until the port re-enumerates ([kE1], or --usb-unplug)")
ap.add_argument("--usb-lose-ku", action="store_true",
                help="test (page 2.8.3): every [kU1] over USB arrives damaged, as 1.9.5 could lose them")
ap.add_argument("--usb-reset", type=float, default=0.0, help="opening the USB port restarts the board, silent SEC s")
ap.add_argument("--usb-drop-rdu", type=int, default=0, help="test: the first N [rdu] over USB go unanswered (page 2.8.1)")
ap.add_argument("--usb-mute", action="store_true", help="test: nothing the board sends over USB reaches the PC")
ap.add_argument("--usb-unplug", default="", help="test AT,FOR: AT s after the page first uses the cable, pull it for FOR s")
args = ap.parse_args()

PID_HZ, SUB = 4000, 40
DT = 1.0 / PID_HZ
VMAX, TAU, TLAG = args.vmax, 0.09, 0.006
FRIC_UP, FRIC_DN = 0.13, 0.05
FULL = 4080
drvmap, potmap = [0, 1, 2], [0, 1, 2]
if args.swap_motors:
    a, b = [int(x) - 1 for x in args.swap_motors.split(",")]
    drvmap[a], drvmap[b] = b, a
if args.swap_pots:
    a, b = [int(x) - 1 for x in args.swap_pots.split(",")]
    potmap[a], potmap[b] = b, a
SLOP = [0.0, 0.0, 0.0]
POT_NOISE = {}                                # --pot-noise: motor index -> sigma ("1:5" or "1:5,2:5")
if args.pot_noise:
    for pn_ in args.pot_noise.split(","):
        m_, c_ = pn_.split(":")
        POT_NOISE[int(m_) - 1] = float(c_)
SAG_PULL = args.sag_pull                      # --sag: the seat's weight, in drive units (1 = full PWM)
POT_GLITCH = {}                               # --pot-glitches: motor index -> glitches per second
for g_ in args.pot_glitches:
    m_, n_ = g_.split(":")
    POT_GLITCH[int(m_) - 1] = float(n_)
GLITCH_BURST = [{"left": 0, "off": 0.0} for _ in range(3)]
FRIC_M = {}                                   # --fric: motor index -> (towards higher counts, towards lower)
for f_ in args.fric:
    m_, a_, b_ = f_.split(":")
    FRIC_M[int(m_) - 1] = (float(a_), float(b_))
CRACKLE = {}                                  # --pot-crackle: motor index -> bursts per second
CRACKLE_LEFT = {}
if args.pot_crackle:
    m_, n_ = args.pot_crackle.split(":")
    CRACKLE[int(m_) - 1] = float(n_)
STICK = {}                                    # --stick: motor index -> breakaway factor
if args.stick:
    m_, f_ = args.stick.split(":")
    STICK[int(m_) - 1] = float(f_)
if args.slop:
    m_, c_ = args.slop.split(":")
    SLOP[int(m_) - 1] = float(c_)
DEG_PER_COUNT = args.deg_per_count                # --deg-per-count (2.9.8b3): how much the lifts tilt the seat
YAW_PER_COUNT = 0.02                          # --layout tl: degrees the seat turns per count of motor 3
TL_DIR = -1 if args.tl_left else 1            # +1: higher numbers move the rear to the right
SENSOR_OFFSET = (1.3, -0.8)                   # the sensor isn't mounted perfectly level
SEAT_TILT = tuple(float(x) for x in args.seat_tilt.split(":")) if args.seat_tilt else (0.0, 0.0)
STOPS = [[30.0, 993.0] for _ in range(3)]     # mechanical ends of each motor's travel (pot counts)
LIFT_HARD = None                              # 2.9.3b3 --lift-hard M:FROM:EXTRA
if args.lift_hard:
    _m, _f, _e = args.lift_hard.split(":")
    LIFT_HARD = (int(_m) - 1, float(_f), float(_e))
POT_OFF = [0.0, 0.0, 0.0]                     # 2.9.3: where each pot's belt sits (counts added to the reading)
for po_ in args.pot_offset:
    m_, n_ = po_.split(":")
    POT_OFF[int(m_) - 1] = float(n_)
START = {}                                    # --start: where the pots are at power-up
for st_ in args.start:
    m_, pot_ = st_.split(":")
    START[int(m_) - 1] = float(pot_)
FW = {"ver": ("1.9" if args.old19 else ("1.9.1" if args.fw191 else ("1.9.3" if args.no_potfilter else
       ("1.9.4" if args.fw194 else ("1.9.5" if args.fw195 else ("1.9.6" if args.fw196 else ("1.9.7" if (args.fw197 or args.fw197_stuck) else ("2.0b1" if args.fw20b1 else ("2.2.0b1" if (args.fw220 or args.servo) else ("2.1.2b1" if args.fw212 else ("2.1.1" if args.fw211 else ("2.1.1b5" if args.fw2115 else ("2.1.1b4" if args.fw2114 else ("2.1.1b3" if args.fw2113 else ("2.1.1b2" if args.fw2112 else ("2.1.1b1" if args.fw211b1 else ("2.1" if args.fw21 else ("2.0" if (args.fw20 or args.fw20_esp) else "1.9.8")))))))))))))))))) if args.fw >= 19
      else f"{args.fw // 10}.{args.fw % 10}"}
if args.fw222 and args.fw >= 19:
    FW["ver"] = "2.2.0b2"
if args.fw223 and args.fw >= 19:
    FW["ver"] = "2.2.0b3"
if args.fw224 and args.fw >= 19:
    FW["ver"] = "2.2.0b4"
if args.fw2200 and args.fw >= 19:
    FW["ver"] = "2.2.0"
if args.fw221 and args.fw >= 19:
    FW["ver"] = "2.2.1"
QUIET = [1, 2]                           # firmware 2.2.1: quiet hold on, level (1 soft, 2 medium, 3 strong)


def _vt(v):
    m = re.match(r"(\d+(?:\.\d+)*)", str(v or ""))      # ("2.0b1" -> (2, 0): the beta mark is ignored here)
    return tuple(int(x) for x in m.group(1).split(".")) if m else (0,)


def fwnum():                                  # what [rd!] and [rdd] report: 19 for 1.9.x, 20 for 2.0, 21 for 2.1
    v = _vt(FW["ver"])
    return v[0] * 10 + (v[1] if len(v) > 1 else 0) if v >= (2, 0) else min(args.fw, 19)


def native_fw():                              # firmware 2.0: the USB connector can be the main chip's
    return args.fw >= 19 and _vt(FW["ver"]) >= (2, 0)


def reboot_fw():                              # firmware 2.0 (2.0b2 on): [kZ 'R'] restarts the board
    return native_fw() and FW["ver"] != "2.0b1"


REBOOT = {"at": 0.0, "count": 0}


USBO = {"native": bool(args.fw20), "saved": bool(args.fw20)}   # 2.0: who has the USB connector now / as saved


def soft_fw():                                # firmware 1.9.1: soft start
    return args.fw >= 19 and _vt(FW["ver"]) >= (1, 9, 1)


_PF = {"ver": None, "on": False}


def pot_filter():                             # firmware 1.9.4: pot glitch filter (follows an update from the page)
    if _PF["ver"] != FW["ver"]:               # (called 12000 times a second: parse the version only when it changes)
        _PF["ver"], _PF["on"] = FW["ver"], args.fw >= 19 and _vt(FW["ver"]) >= (1, 9, 4)
    return _PF["on"]


DRV = {"type": 0}                             # 2.1.2b1: 0 IBT-2, 1 PWM + direction
FREQ = [25, 25]                               # [~xy]: PWM kHz for motors 1+2 and motor 3 (2.9.5: kept, read back)


def drv_fw():                                 # firmware 2.1.2b1: the driver type is a setting ([kD n])
    return args.fw >= 19 and _vt(FW["ver"]) >= (2, 1, 2)


def servo_fw():                               # firmware 2.2.0b1 servo build (SERVO_STEPDIR 1)
    return args.servo and _vt(FW["ver"]) >= (2, 2)


HS_NONE, HS_SETTLE, HS_READY, HS_SEEK, HS_HOMED = 0, 1, 2, 3, 4
SF_SWITCHES, SF_SON_LOW, SF_ESTOP = 1, 2, 32
SERVO = {"travel": 10000, "accel": 500, "flags": SF_SWITCHES if args.servo_switches else 0,   # EEPROM 220-225
         "state": HS_NONE, "since": 0.0, "want": 0, "fault": 0, "son": False,
         "pos": [0.0, 0.0, 0.0], "v": [0, 0, 0], "seek": [0, 0, 0], "from": [0.0, 0.0, 0.0], "same": [0, 0, 0],
         "phys": [args.servo_start] * 3, "off": [0.0, 0.0, 0.0], "rehomes": 0,
         "estop_in": False, "estop": False, "es_open": 0.0, "es_closed": 0.0}      # [ze 1/0]: the button (simulator only)
SERVO_SW_AT = 150.0                           # the home switch opens below this (pulses above the bottom)
SERVO_SINK_PPS = 4000.0                       # released, the seat's weight back-drives the ball screws this fast


def servo_sign(m):                            # +1: more pulses = up; -1 when the drive and the flag disagree
    wrong = args.servo_wrongdir == m + 1
    inv = bool((SERVO["flags"] >> 2 >> m) & 1)
    return -1.0 if wrong != inv else 1.0


def servo_switch_open(m):                     # normally closed to GND: open (or a broken wire) = at home
    return args.servo_broken == m + 1 or SERVO["phys"][m] <= SERVO_SW_AT


def servo_on(on):
    S = SERVO
    if on and not S["son"]:                   # the drive holds where the actuator is now
        for m in range(3):
            S["off"][m] = S["phys"][m] - servo_sign(m) * S["pos"][m]
    S["son"] = on


def servo_set_pos(m, v):                      # the board's count changes; the actuator doesn't move
    S = SERVO
    S["pos"][m] = v
    S["off"][m] = S["phys"][m] - servo_sign(m) * v


def servo_home_start(release, now=None):
    S = SERVO
    for m in range(3):
        S["v"][m] = 0; S["seek"][m] = 0
        if not C[m].disabled:
            S["want"] |= 1 << m
        C[m].disabled, C[m].reason = True, 7
    S["fault"] = 0
    S["since"] = now if now is not None else time.time()
    if not (S["flags"] & SF_SWITCHES) and release:
        servo_on(False); S["state"] = HS_SETTLE
    else:
        servo_on(True); S["state"] = HS_READY


def servo_boot():
    S = SERVO
    S["pos"] = [0.0, 0.0, 0.0]; S["v"] = [0, 0, 0]; S["seek"] = [0, 0, 0]; S["fault"] = 0
    S["son"] = False                          # reset: SON released (pins are inputs) - the seat sinks
    S["want"] = 7; S["state"] = HS_SETTLE; S["since"] = time.time()
    for c in C:
        c.disabled, c.reason = True, 7
        c.fb_q = c.raw_q = c.lastpos = 0; c.goal_acc = 0; c.goal_q = 0
    if S["flags"] & SF_SWITCHES:
        servo_home_start(False)


def servo_estop(now):
    S = SERVO
    if not S["flags"] & SF_ESTOP:
        S["estop"] = False
        return
    if S["estop_in"]:
        S["es_closed"] = 0.0
        S["es_open"] = S["es_open"] or now
        if not S["estop"] and now - S["es_open"] >= 0.02:
            S["estop"] = True
            for c in C:
                c.disabled, c.reason = True, 8
            S["v"][:] = [0, 0, 0]; S["seek"][:] = [0, 0, 0]
            S["want"] = 0; S["state"] = HS_NONE
            servo_on(False)
            print("simboard: emergency stop", flush=True)
    else:
        S["es_open"] = 0.0
        S["es_closed"] = S["es_closed"] or now
        if S["estop"] and now - S["es_closed"] >= 0.5:
            S["estop"] = False


def servo_task(now):
    S = SERVO
    if 1 <= OTA["state"] <= 5:
        return
    servo_estop(now)
    if S["estop"]:
        return
    if S["state"] == HS_SETTLE and now - S["since"] >= 4.0:
        servo_on(True); S["state"] = HS_READY; S["since"] = now
    elif S["state"] == HS_READY and now - S["since"] >= 0.3:
        if S["flags"] & SF_SWITCHES:
            for m in range(3):
                S["same"][m] = 0; S["from"][m] = S["pos"][m]
                S["seek"][m] = 1 if servo_switch_open(m) else 2
            S["state"] = HS_SEEK
        else:
            for m in range(3):
                servo_set_pos(m, 0.0)
            S["state"] = HS_HOMED
        S["since"] = now
    if S["state"] == HS_SEEK and not any(S["seek"]):
        S["state"] = HS_HOMED
        for m in range(3):
            if S["fault"] & (1 << m):
                C[m].reason = 6
    if S["state"] == HS_HOMED and S["want"]:
        want, S["want"] = S["want"], 0
        for m in range(3):
            if not want & (1 << m):
                continue
            if S["fault"] & (1 << m):
                C[m].reason = 6; continue
            enable(C[m])


def servo_rehome():                           # [kG1]
    simhub = usb["last_tgt"] and time.time() - usb["last_tgt"] < 10.0
    if simhub or (1 <= OTA["state"] <= 5) or SERVO["estop"] or not all(c.disabled for c in C):
        return False
    SERVO["want"] = 0; SERVO["state"] = HS_NONE; SERVO["rehomes"] += 1
    servo_home_start(True)
    print("simboard [kG1]: homing again", flush=True)
    return True


def servo_setting(f, v):                      # fields 83 travel, 84 acceleration, 86 flags
    S = SERVO
    all_off = all(c.disabled for c in C)
    if f == 83 and all_off and 200 <= v <= 32000: S["travel"] = v
    elif f == 84 and 10 <= v <= 5000: S["accel"] = v
    elif f == 86 and all_off and 0 <= v <= 63:
        son = S["son"]
        S["son"] = False
        S["flags"] = v
        servo_on(son)
    else:
        return
    print(f"simboard servo setting {f} = {v}", flush=True)


def servo_state_byte():
    S = SERVO
    return (1 | (2 if S["state"] == HS_HOMED else 0) | (4 if S["state"] in (HS_SETTLE, HS_READY, HS_SEEK) else 0) |
            (8 if S["flags"] & SF_SWITCHES else 0) | (16 if S["flags"] & SF_SON_LOW else 0) | (32 if S["son"] else 0) |
            (64 if S["state"] == HS_SETTLE else 0) | (128 if S["estop"] else 0))


def servo_inputs():
    return sum(1 << m for m in range(3) if servo_switch_open(m)) | (8 if (SERVO["flags"] & SF_ESTOP and SERVO["estop_in"]) else 0)


def servo_ctl(c):
    """ServoControl(): the speed planner instead of the pot and the PID (one 4 kHz tick)."""
    S = SERVO; m = c.i; tr = S["travel"]
    p = int(S["pos"][m])
    fbq = int(p * 16368 / tr)
    c.fb_q = c.raw_q = fbq
    fbd = max(0, fbq)                         # (below zero while homing: the diagnostics' range is unsigned)
    c.fmin = min(c.fmin, fbd); c.fmax = max(c.fmax, fbd)
    if S["state"] == HS_SEEK and S["seek"][m]:
        op = servo_switch_open(m)
        want = (not op) if S["seek"][m] == 1 else op
        S["same"][m] = S["same"][m] + 1 if want else 0
        moved = p - S["from"][m]
        if S["same"][m] >= 8:
            S["same"][m] = 0
            if S["seek"][m] == 1:
                S["seek"][m] = 2; S["from"][m] = p
            else:
                S["seek"][m] = 0; S["v"][m] = 0; servo_set_pos(m, 0.0); c.fb_q = 0
        elif (S["seek"][m] == 1 and moved > tr // 6) or (S["seek"][m] == 2 and -moved > tr + tr // 4):
            S["seek"][m] = 0; S["v"][m] = 0; S["fault"] |= 1 << m
        vel = 1500 if S["seek"][m] == 1 else (-1500 if S["seek"][m] == 2 else 0)
        S["v"][m] = vel
        c.pid_q = vel * FULL // 20000
        return
    if c.disabled or S["state"] != HS_HOMED:
        S["v"][m] = 0; c.pid_q = 0
        return
    goal = int(c.goal_q * tr / 16368)
    goal = max(0, min(tr, goal))
    err = goal - p
    vmax = c.pwmmax * 20000 // 255
    if power_scale > 7:
        vmax >>= 2
    acc = S["accel"] * 1000
    dv = max(1, acc // PID_HZ)
    ae = abs(err)
    vstop = min(int(math.sqrt(2.0 * acc * ae)), vmax)
    vdes = 0 if ae <= 1 else (vstop if err > 0 else -vstop)
    v = S["v"][m]
    if v < vdes: v = min(v + dv, vdes)
    elif v > vdes: v = max(v - dv, vdes)
    S["v"][m] = v
    c.pid_q = int(v * FULL / 20000)


def servo_phys():
    """The pulses move the actuators (a servo follows within a few pulses); released, they sink to the bottom."""
    S = SERVO
    top = S["travel"] * 1.03
    for m in range(3):
        if S["son"]:
            S["pos"][m] += S["v"][m] * DT
            ph = S["off"][m] + servo_sign(m) * S["pos"][m]
            if ph < 0.0 or ph > top:          # the nut at a mechanical end: the drive faults in reality
                ph = max(0.0, min(top, ph))
            S["phys"][m] = ph
        else:
            S["phys"][m] = max(0.0, S["phys"][m] - SERVO_SINK_PPS * DT)
        P[m].x = P[m].pot_x = P[m].link = S["phys"][m] * 1023.0 / S["travel"]


def build_flags():                            # what [rd!] and the diagnostics frame say about the build
    f = (2 | 4 | 8) if args.fw >= 18 else (2 | 8) if args.fw >= 17 else 0
    if drv_fw() and (DRV["type"] == 1 or servo_fw()):
        f &= ~2                               # 2.1.2b1: bit1 = the running driver type is IBT-2 (2.2: DC build only)
    f |= (32 if pot_filter() else 0)
    if native_fw():
        f |= (64 if USBO["native"] else 0) | (128 if USBO["saved"] else 0)
    return f


def ota_fw():                                 # firmware 1.9.2: updates from the page, WiFi memory
    return args.fw >= 19 and _vt(FW["ver"]) >= (1, 9, 2)


def usbpage_fw():                             # firmware 1.9.5: the page can use the USB cable
    return args.fw >= 19 and _vt(FW["ver"]) >= (1, 9, 5)


USBP = {"on": False, "ka": 0.0, "starts": 0, "fd": None, "extras": False,   # 1.9.5 USB page mode
        "stalled": False, "replug": 0.0, "resets": 0}                          # 2.9: the stall, and [kE1] restarts


WIFI_FW = tuple(int(x) for x in args.wifi_fw.split("."))
OTA = {"state": 0, "code": 0, "done": 0, "total": 0, "progress": False, "seq": 0, "port": 0, "token": 0, "ip": [0, 0],
       "url": "", "blocked": False, "placeholder": False}
OFFLINE_UNTIL = [0.0]                         # "programming": the board doesn't answer until then
SOFT = {"rate": 60}                           # counts/s (0 = off), EEPROM 105-107
for st_ in args.stops:
    m_, lo_, hi_ = st_.split(":")
    STOPS[int(m_) - 1] = [float(lo_), float(hi_)]
BAUDS = [9600, 115200, 230400, 57600, 38400, 19200, 4800]


class Phys:                                   # the motor + linkage + pot
    def __init__(self, i):
        self.i = i
        self.x = START.get(i, 512.0 + random.uniform(-30, 30)); self.v = 0.0; self.dl = 0.0; self.drive = 0.0; self.brake = True
        self.pot_x = self.x                       # where the pot thinks it is (differs only with --slip)
        self.link = self.x                        # where the seat's end of the linkage is (differs with --slop)


class Seat:                                   # the seat on the three linkages, and the sensor on it
    def __init__(self):
        self.roll = self.pitch = 0.0; self.vr = self.vp = 0.0
        self.yaw = 0.0; self.vy = 0.0; self.vy_prev = 0.0  # tl: the seat's turn, + = rear to the right (nose left)
        self.rate = args.imu; self.baud = args.imu_baud or (9600 if args.imu <= 20 else 115200)
        self.last_out = 0.0; self.out = None      # last reading the board received (raw roll, raw pitch, yaw)
        self.last_send = 0.0                      # 2.9.3: when the sensor last sent (whether the board could read it)
        self.packets = 0; self.bad = 0
        self.all = not args.imu_angles_only       # factory: acceleration, gyro and angles; [iS 0] = angles only
        self.unlocked = False; self.baud_pending = None   # 2.9.3: the sensor's own register writes
        self.acc = (0, 0, 2048); self.gyro = (0, 0, 0); self.acc_t = 0.0; self.acc_n = 0; self.peak = 0
        self.vr_prev = 0.0; self.vp_prev = 0.0


SEAT = Seat()


class Chan:                                   # the firmware's per-motor state
    def __init__(self, i):
        self.i = i
        self.target = 512; self.goal_acc = 512 << 12; self.goal_q = 512 << 4
        self.cmd = 512                                                              # 2.2.0b2 CmdTarget
        self.kp, self.ki, self.kd, self.ks = 100, 40, 40, 1
        self.pwmmin, self.pwmmax, self.pwmrev, self.dz = 50, 100, 200, 0
        self.cut, self.clip = 23, 100
        self.cum = 0; self.ilim = 0; self.lastpos = 512 << 4; self.dterm = 0; self.kdcnt = 0
        self.disabled = True; self.reason = 3; self.fb_q = 512 << 4; self.pid_q = 0
        self.raw_q = 512 << 4; self.held = 0                                        # 1.9.4 pot glitch filter
        self.trips = 0; self.trip_at = -1; self.jumps = 0; self.jmax = 0; self.fmin = 16383; self.fmax = 0
        self.trim, self.tlo, self.thi, self.elo, self.ehi = 0, 0, 1023, 0, 1023     # 1.9 seat set-up
        self.soft, self.soft_ticks, self.soft_out, self.soft_since = False, 0, 0, 0.0   # 1.9.1 soft start
        self.soft_bad = 0                                                              # 2.1.1b2
        self.out_back = False                                                          # 2.1.1b3
        self.in_n = 0                                                                  # 2.2.0b4
        self.update_ilim()

    def window(self):                         # target limits in force: SMC3 clip and the travel limits (1.9)
        if PARK["mask"] & (1 << self.i):      # 2.1.1b4 park mode: anywhere inside the cutoff
            return self.cut + 8, 1023 - self.cut - 8
        lo, hi = max(self.clip, self.tlo), min(1023 - self.clip, self.thi)
        return (self.clip, 1023 - self.clip) if hi < lo + 8 else (lo, hi)

    def cut_window(self):                     # cutoff in force: SMC3 Max limit and the end stops (1.9)
        if PARK["mask"] & (1 << self.i):
            return self.cut, 1023 - self.cut
        lo, hi = max(self.cut, self.elo), min(1023 - self.cut, self.ehi)
        return (self.cut, 1023 - self.cut) if hi < lo + 8 else (lo, hi)

    def set_target(self, v):                  # SetTarget(): level trim, then the window (1.9)
        if args.fw >= 19:
            v += self.trim
        lo, hi = self.window()
        self.cmd = int(max(lo, min(hi, v)))   # 2.2.0b2: what was asked for ...
        if BP["state"] == BP_RUN or not bp_fw():
            self.target = self.cmd            # ... reaches the motor unless the board parks the seat

    def update_ilim(self):
        self.ilim = ((FULL << 13) // self.ki) if self.ki > 0 else 0


lock = threading.Lock()
TICKS = [0]
SIMHUB = [False]                          # switched with [zs1] / [zs0] from any client (simulator only)
SIMHUB_STILL = [False]                    # [zs2]: SimHub sends one still position (a menu, a paused game)
HOLD = [0.0]                              # 1.9 [kH n]: SimHub's positions are ignored until then
PARK = {"mask": 0, "until": 0.0}          # 2.1.1b4 [kP mask]: park mode, 3 s from the last one


# ---- 2.2.0b2: park on the board (as the firmware: EEPROM 230-243, BpState, [kb], [rdk] SM3K) ----
BP_RUN, BP_PARKING, BP_PARKED, BP_UNPARKING = 0, 1, 2, 3
BPW_AUTO, BPW_BUTTON, BPW_PAGE, BPW_ENABLE, BPW_BOOT, BPW_STOP = 1, 2, 3, 4, 5, 6
BPE_TRIP, BPE_SHORT, BPE_UP = 1, 2, 4
BP = {"ee": False, "pos": [512, 512, 512], "speed": 60, "auto": 0, "flags": 0, "use": 7, "posset": 0,   # saved
      "state": BP_RUN, "why": 0, "fault": 0, "mask": 0, "refuse": 0, "frm": [0, 0, 0], "to": [0, 0, 0], "live": False,
      "t0": 0.0, "dur": 0.0, "ramp_end": 0.0, "since": 0.0, "stall_ref": [0, 0, 0], "stall_t": [0.0, 0.0, 0.0],
      "ref": [512, 512, 512], "move_t": 0.0, "last_sh": [0.0, 0.0, 0.0], "unpark_req": 0,
      "parks": 0, "unparks": 0, "presses": 0,
      "pin_low": False, "raw": False, "raw_t": 0.0, "armed": False, "down": False, "led_fast": 0.0}   # [zb 1/0]: the button
if args.bp_pos:
    BP["pos"] = [int(x) for x in args.bp_pos.split(",")][:3]; BP["posset"] = 7; BP["ee"] = True
if args.bp_auto >= 0:
    BP["auto"] = args.bp_auto; BP["ee"] = True


def bp_fw():                                  # firmware 2.2.0b2 and newer
    v = FW["ver"]
    if args.fw < 19 or _vt(v) < (2, 2):
        return False
    m = re.match(r"2\.2(?:\.0)?b(\d*)$", v)
    return not m or int(m.group(1) or 0) >= 2


def bp_valid():
    return BP["ee"] and BP["use"] != 0 and (BP["posset"] & BP["use"]) == BP["use"]


def bp_enabled_mask():
    return sum(1 << i for i, c in enumerate(C) if not c.disabled)


def bp_ready():
    if 1 <= OTA["state"] <= 5:
        return False
    if servo_fw() and (SERVO["state"] != HS_HOMED or SERVO["estop"]):
        return False
    return True


def bp_refused(why):
    BP["refuse"] = why; BP["led_fast"] = time.time() + 1.5


def bp_keep_mask():
    park_set(BP["mask"])


def bp_clamp_park(i, v):
    c = C[i]
    return max(c.cut + 8, min(1023 - c.cut - 8, v))


def bp_centre(i):
    c = C[i]
    lo, hi = c.window()
    return int(max(lo, min(hi, 512 + c.trim)))


def bp_start_ramp(now):
    dist = 0
    for i in range(3):
        if BP["mask"] & (1 << i):
            dist = max(dist, abs(BP["to"][i] - BP["frm"][i]))
            BP["stall_ref"][i] = C[i].fb_q >> 4; BP["stall_t"][i] = now
    BP["dur"] = max(1.0, dist * 1.25 / (BP["speed"] or 60))
    BP["t0"], BP["ramp_end"] = now, 0.0


def bp_park(why):
    if BP["state"] != BP_RUN:
        bp_refused(4); return False
    if not bp_valid():
        bp_refused(1); return False
    if not bp_ready():
        bp_refused(2); return False
    mk = BP["use"] & bp_enabled_mask()
    if not mk:
        bp_refused(3); return False
    now = time.time()
    BP["mask"] = mk
    bp_keep_mask()
    for i in range(3):
        if mk & (1 << i):
            BP["frm"][i] = C[i].target; BP["to"][i] = bp_clamp_park(i, BP["pos"][i])
    BP.update(state=BP_PARKING, why=why, fault=0, refuse=0, since=now)
    bp_start_ramp(now)
    print(f"simboard: board park ({why}) -> {BP['to']}", flush=True)
    return True


def bp_end_parked(fault):
    for i, c in enumerate(C):
        if BP["mask"] & (1 << i):
            if not c.disabled:
                c.reason = 9
            c.disabled = True
            if servo_fw(): SERVO["want"] &= ~(1 << i); SERVO["v"][i] = 0
    BP["fault"] |= fault
    BP["state"], BP["since"] = BP_PARKED, time.time()
    if PARK["mask"]:
        park_set(0)


def bp_unpark(why):
    if BP["state"] in (BP_PARKING, BP_UNPARKING):
        bp_refused(4); return False
    if 1 <= OTA["state"] <= 5:
        bp_refused(2); return False
    now = time.time()
    if servo_fw() and (SERVO["state"] != HS_HOMED or SERVO["estop"]):
        for i, c in enumerate(C):
            if BP["use"] & (1 << i): enable(c)
        BP.update(state=BP_RUN, why=why, since=now, move_t=now)
        return True
    BP["mask"] = BP["use"]
    bp_keep_mask()
    live = usb["last_tgt"] and now - usb["last_tgt"] < 2.0
    BP["live"] = bool(live)
    for i, c in enumerate(C):
        if BP["mask"] & (1 << i):
            fb = (c.fb_q >> 4) if c.disabled else c.target
            lo, hi = c.window()
            BP["frm"][i] = int(max(lo, min(hi, fb)))
            BP["to"][i] = c.cmd if live else bp_centre(i)
            c.target = BP["frm"][i]
    BP.update(state=BP_UNPARKING, why=why, fault=0, refuse=0, since=now)
    for i, c in enumerate(C):
        if BP["mask"] & (1 << i) and c.disabled:
            if not servo_fw():
                soft_start_from(c)
            enable(c)
    board["grace"] = now + 1.5
    bp_start_ramp(now)
    BP["unparks"] += 1
    print(f"simboard: board unpark ({why}) -> {'SimHub' if live else BP['to']}", flush=True)
    return True


def bp_stop_here():
    if BP["state"] in (BP_PARKING, BP_UNPARKING):
        BP["why"] = BPW_STOP
        bp_end_parked(0)


def bp_press():
    BP["presses"] += 1
    st = BP["state"]
    if st in (BP_PARKING, BP_UNPARKING):
        bp_stop_here(); return
    if st == BP_PARKED:
        bp_unpark(BPW_BUTTON); return
    if time.time() < HOLD[0] or PARK["mask"]:
        BP["mask"] = BP["use"] & bp_enabled_mask()
        if BP["mask"]:
            BP.update(why=BPW_STOP, fault=0); bp_end_parked(0)
        return
    if BP["use"] & bp_enabled_mask():
        bp_park(BPW_BUTTON)
    else:
        bp_unpark(BPW_BUTTON)


def bp_saw(i, simhub):
    """A position command for motor i (after set_target): motion resets the clock; SimHub moving unparks."""
    now = time.time()
    c = C[i]
    if simhub:
        gap = not BP["last_sh"][i] or now - BP["last_sh"][i] > 1.0
        BP["last_sh"][i] = now
        if gap:
            BP["ref"][i] = c.cmd; return
    if abs(c.cmd - BP["ref"][i]) <= 3:
        return
    BP["ref"][i] = c.cmd; BP["move_t"] = now
    if simhub and BP["state"] == BP_PARKED and BP["why"] in (BPW_AUTO, BPW_BOOT) and not (BP["fault"] & (BPE_TRIP | BPE_UP)):
        BP["unpark_req"] = BPW_AUTO


def bp_task(now):
    """loop()'s BoardParkTask, every 10 ms here (under the lock)."""
    if not bp_fw():
        return
    if BP["flags"] & 1:                       # the button: 150 ms the same, released once first
        low = BP["pin_low"]
        if low != BP["raw"]:
            BP["raw"], BP["raw_t"] = low, now
        elif now - BP["raw_t"] >= 0.15:
            if not low:
                BP["armed"], BP["down"] = True, False
            elif BP["armed"] and not BP["down"]:
                BP["down"] = True
                bp_press()
    else:
        BP["armed"] = BP["down"] = False
    if BP["unpark_req"]:
        w, BP["unpark_req"] = BP["unpark_req"], 0
        if BP["state"] == BP_PARKED and now >= HOLD[0]:
            bp_unpark(w)
    st = BP["state"]
    if st == BP_RUN:
        if (BP["auto"] and bp_valid() and bp_ready() and now >= HOLD[0] and not PARK["mask"] and not any_soft() and
                (BP["use"] & bp_enabled_mask()) and now - BP["move_t"] > BP["auto"]):
            bp_park(BPW_AUTO)
        return
    if st not in (BP_PARKING, BP_UNPARKING):
        return
    bp_keep_mask()
    off = BP["mask"] & ~bp_enabled_mask()
    if off:
        cmd = all(C[i].reason == 2 for i in range(3) if off & (1 << i))
        if cmd:
            BP["why"] = BPW_STOP
        bp_end_parked(0 if cmd else BPE_TRIP)
        return
    x = min(1.0, (now - BP["t0"]) / BP["dur"]) if BP["dur"] else 1.0
    e = x * x * (3 - 2 * x)
    for i, c in enumerate(C):
        if BP["mask"] & (1 << i):
            to = c.cmd if (st == BP_UNPARKING and BP["live"]) else BP["to"][i]
            lo, hi = c.window()
            c.target = int(max(lo, min(hi, BP["frm"][i] + round((to - BP["frm"][i]) * e))))
    if x < 1.0:
        return
    if not BP["ramp_end"]:
        BP["ramp_end"] = now
    done, far = True, 0
    for i, c in enumerate(C):
        if not BP["mask"] & (1 << i):
            continue
        fb = c.fb_q >> 4
        if abs(fb - BP["stall_ref"][i]) > 2:
            BP["stall_ref"][i], BP["stall_t"][i] = fb, now
        d = abs(fb - c.target)
        if d <= (6 if st == BP_PARKING else 20):
            continue
        if d > (15 if st == BP_PARKING else 20):
            far |= 1 << i
        if st == BP_PARKING and now - BP["ramp_end"] > 1.0 and now - BP["stall_t"][i] >= 0.8:
            continue
        done = False
    if done or now - BP["ramp_end"] > (6.0 if st == BP_PARKING else 4.0):
        if st == BP_PARKING:
            bp_end_parked(BPE_SHORT if far else 0); BP["parks"] += 1
            print(f"simboard: board parked (fault {BP['fault']})", flush=True)
        elif far:
            bp_end_parked(BPE_UP)
            print("simboard: board unpark - a motor couldn't get back up: parked again", flush=True)
        else:
            for i, c in enumerate(C):
                if BP["mask"] & (1 << i):
                    c.target = c.cmd if BP["live"] else BP["to"][i]
            BP.update(state=BP_RUN, since=now, move_t=now)
            BP["ref"] = [c.cmd for c in C]
            park_set(0)
            PARK["mask"] = 0
            for c in C:
                lo, hi = c.window(); c.target = max(lo, min(hi, c.target))
            print("simboard: board unparked - SimHub has the seat", flush=True)


def bp_setting(n, v):
    if n < 3:
        if not 0 <= v <= 1023: return
        BP["pos"][n] = v; BP["posset"] |= 1 << n
    elif n == 3:
        if not 10 <= v <= 300: return
        BP["speed"] = v
    elif n == 4:
        if not 0 <= v <= 3600: return
        BP["auto"] = v; BP["move_t"] = time.time()
    elif n == 5:
        BP["flags"] = v & 3
        if not v & 1: BP["armed"] = BP["down"] = False
    elif n == 6:
        if not 1 <= v <= 7: return
        BP["use"] = v
    else:
        return
    BP["ee"] = True


def bp_frame():
    now = time.time()
    left = 65535
    if BP["state"] == BP_RUN and BP["auto"] and bp_valid() and (BP["use"] & bp_enabled_mask()):
        left = max(0, int(math.ceil(BP["auto"] - (now - BP["move_t"]))))
    pl = struct.pack("<9B3hHHHHHHHH3h", BP["state"], BP["why"], BP["fault"], BP["mask"],
                     (1 if BP["ee"] else 0) | (BP["posset"] << 1), BP["use"], BP["flags"],
                     (1 if BP["raw"] else 0) | (2 if BP["armed"] else 0) | (4 if BP["down"] else 0), BP["refuse"],
                     *BP["pos"], BP["speed"], BP["auto"], min(65535, int(now - BP["move_t"])), left,
                     BP["parks"], BP["unparks"], BP["presses"], min(65535, int((now - BP["since"]) * 10)), *BP["to"])
    return b"SM3K" + bytes([1, len(pl)]) + pl


def bp_led(now):                              # what the light on D12 shows (the simulator's [zb] answer)
    if not BP["flags"] & 2: return 0
    if now < BP["led_fast"]: return 3
    return {BP_PARKED: 1, BP_PARKING: 2, BP_UNPARKING: 2}.get(BP["state"], 0)

# ---- 2.2.0b3: the Motion Shield's fan (as the firmware: EMC2301 + the board's NTC, EEPROM 250-265, [kv n], [rdv] SM3V).
# --fan: the shield is there (the board finds the fan chip and the temperature); without it the board only "looked".
# The world: the board warms with the motors' work and cools with the fan's airflow; the fan follows its PWM.
FM_QUIET, FM_SMART, FM_CURVE, FM_FIXED, FM_FULL = range(5)
FP_CHIP, FP_ADC, FP_PULLUP, FP_LOOKED = 1, 2, 4, 8
FANF_STALL, FANF_SENSOR, FANF_HOT, FANF_NOPWM, FANF_WATCH, FANF_LOST = 1, 2, 4, 8, 16, 32
FWHY_MODE, FWHY_HOT, FWHY_SENSOR, FWHY_KICK, FWHY_TRY = range(5)
FAN_QUIET = ([35, 45, 55, 62, 70], [0, 25, 35, 60, 100])
FAN_KINDS = {"pwm": 0, "stuck": 1, "3pin": 2, "2pin": 3}
FAN = {"ee": False, "mode": FM_SMART, "fixed": 50, "minrun": 25, "hot": 70, "boost": 60,
       "ct": [30, 40, 50, 60, 70], "cd": [0, 30, 45, 70, 100]}


def fan_fw():                                 # firmware 2.2.0b3 and newer
    v = FW["ver"]
    if args.fw < 19 or _vt(v) < (2, 2):
        return False
    m = re.match(r"2\.2(?:\.0)?b(\d*)$", v)
    return not m or int(m.group(1) or 0) >= 3


def fan_boot(now):
    """Power-up: the settings stay (EEPROM); the board looks for the shield and decides a first speed at once."""
    FAN.update({"present": FP_LOOKED, "out": 0, "drive": 0, "target": 0, "why": 0, "fault": 0, "load": 0.0,
                "temp": None, "ctemp": None, "hot_on": False, "rpm": 0, "count": 0, "adc": 0, "rpm_max": 0, "stalls": 0,
                "watches": 0, "buserrs": 0, "kick_until": 0.0, "try_until": 0.0, "try_pct": 0, "stall_since": 0.0,
                "nopwm_since": 0.0, "full_since": 0.0, "ctl_at": 0.0, "bad": 0, "hist": [], "step_at": now})
    FAN.setdefault("t_board", float(args.fan_ambient) + 2.0)
    FAN.setdefault("ambient", float(args.fan_ambient))
    FAN.setdefault("fan_rpm", 0.0)
    FAN.setdefault("kind", FAN_KINDS.get(args.fan_kind, 0))
    FAN.setdefault("ntc", 0)
    FAN.setdefault("drv", [0.0, 0.0, 0.0])
    FAN.setdefault("phys_at", now)
    if not (fan_fw() and args.fan):
        return
    FAN["present"] |= FP_PULLUP | FP_ADC | FP_CHIP
    for _ in range(3):
        fan_sample()
    fan_control(now)
    FAN["ctl_at"] = now


def fan_curve_at(ct, cd, t):
    pts = sorted(zip(ct, cd), key=lambda p: p[0])     # stable, as the firmware's insertion sort
    if t is None or t <= pts[0][0]:
        return pts[0][1]
    for (t0, d0), (t1, d1) in zip(pts, pts[1:]):
        if t <= t1:
            if t1 <= t0:
                return d1
            num, den = (d1 - d0) * 10 * (int(round(t * 10)) - t0 * 10), (t1 - t0) * 10
            q = abs(num) // den                       # C's integer division: towards zero
            v = d0 * 10 + (q if num >= 0 else -q)
            return max(0, min(100, (v + 5) // 10))
    return pts[-1][1]


def fan_sample():
    """One temperature conversion (1 Hz): the NTC's voltage, the middle one of the last three, smoothed."""
    t = FAN["t_board"] + random.uniform(-0.05, 0.05)
    if FAN["ntc"] == 1: v = 5.0
    elif FAN["ntc"] == 2: v = 0.0
    else:
        r = 10000.0 * math.exp(3950.0 * (1.0 / (t + 273.15) - 1.0 / 298.15))
        v = 5.0 * r / (10000.0 + r)
    FAN["adc"] = max(-32768, min(32767, int(round(v / 6.144 * 32768))))
    ok = 0.05 < v < 4.95
    if ok:
        r = 10000.0 * v / (5.0 - v)
        t = 1.0 / (1.0 / 298.15 + math.log(r / 10000.0) / 3950.0) - 273.15
        ok = -30.0 < t < 130.0
    if not ok:
        FAN["bad"] += 1
        if FAN["bad"] >= 3:
            FAN["temp"] = None; FAN["hist"] = []
        return
    FAN["bad"] = 0
    FAN["hist"] = (FAN["hist"] + [int(round(t * 10))])[-3:]
    med = sorted(FAN["hist"])[1] if len(FAN["hist"]) == 3 else FAN["hist"][-1]
    FAN["temp"] = med / 10.0 if FAN["temp"] is None else FAN["temp"] + (med / 10.0 - FAN["temp"]) * 0.3


def fan_control(now):
    """Once a second, as the firmware's FanControl()."""
    f = FAN
    t = f["temp"]
    if t is not None:
        tx = round(t * 10)
        if f["ctemp"] is None or tx > f["ctemp"]: f["ctemp"] = tx
        elif tx + 20 < f["ctemp"]: f["ctemp"] = tx + 20
    else:
        f["ctemp"] = None
    tc = None if f["ctemp"] is None else f["ctemp"] / 10.0
    why = FWHY_MODE
    if f["mode"] == FM_QUIET: want = fan_curve_at(*FAN_QUIET, tc)
    elif f["mode"] == FM_SMART:
        want = fan_curve_at(f["ct"], f["cd"], tc)
        w = int(f["load"])
        b = 0 if w <= 20 else min(f["boost"], f["boost"] * (w - 20) // 40)
        want = max(want, b)
    elif f["mode"] == FM_CURVE: want = fan_curve_at(f["ct"], f["cd"], tc)
    elif f["mode"] == FM_FIXED: want = f["fixed"]
    else: want = 100
    if f["try_until"] and f["try_until"] > now:
        want, why = f["try_pct"], FWHY_TRY
    else:
        f["try_until"] = 0.0
    if t is None:
        want, why = 100, FWHY_SENSOR; f["fault"] |= FANF_SENSOR; f["hot_on"] = False
    else:
        f["fault"] &= ~FANF_SENSOR
        if round(t * 10) >= f["hot"] * 10: f["hot_on"] = True
        elif round(t * 10) < (f["hot"] - 3) * 10: f["hot_on"] = False
        if f["hot_on"]: want, why = 100, FWHY_HOT
    f["fault"] = (f["fault"] | FANF_HOT) if f["hot_on"] else (f["fault"] & ~FANF_HOT)
    want = min(100, want)
    if 0 < want < f["minrun"]: want = f["minrun"]
    f["target"] = want
    was = f["out"]
    at_once = why in (FWHY_HOT, FWHY_SENSOR, FWHY_TRY) or f["mode"] == FM_FULL or not f["ctl_at"]
    if want >= f["out"]:
        u = max(f["out"] + 10, f["minrun"])
        f["out"] = want if (at_once or u > want) else u
    else:
        o = want if at_once else f["out"] - 3
        o = max(o, want)
        if want == 0 and o < f["minrun"]: o = 0
        f["out"] = o
    if was == 0 and f["out"] > 0: f["kick_until"] = now + 1.5
    f["drive"] = f["out"]
    if f["kick_until"] > now and f["drive"] < 40:
        f["drive"], why = 40, FWHY_KICK
    f["why"] = why
    kicking = f["kick_until"] > now
    if f["drive"] >= 30 and not kicking and f["rpm"] == 0:
        if not f["stall_since"]: f["stall_since"] = now
        if now - f["stall_since"] >= 6.0 and not f["fault"] & FANF_STALL:
            f["fault"] |= FANF_STALL; f["stalls"] = min(65535, f["stalls"] + 1)
    else:
        f["stall_since"] = 0.0
        if f["rpm"] > 0: f["fault"] &= ~FANF_STALL
    if f["drive"] >= 90 and f["rpm"] > 0:
        if not f["full_since"]: f["full_since"] = now
        if now - f["full_since"] >= 5.0 and f["rpm"] > f["rpm_max"]: f["rpm_max"] = f["rpm"]
    else:
        f["full_since"] = 0.0
    if f["drive"] == 0 and f["rpm_max"] and f["rpm"] > f["rpm_max"] * 4 // 5:
        if not f["nopwm_since"]: f["nopwm_since"] = now
        if now - f["nopwm_since"] >= 15.0: f["fault"] |= FANF_NOPWM
    else:
        f["nopwm_since"] = 0.0
        if f["drive"] == 0: f["fault"] &= ~FANF_NOPWM


def fan_world(now):
    """The board's temperature and the fan's speed (the simulator's physics)."""
    f = FAN
    dt = max(0.0, min(1.0, now - f["phys_at"])); f["phys_at"] = now
    if dt <= 0: return
    duty = (f["drive"] / 100.0) if (f["present"] & FP_CHIP) else 0.0
    if f["kind"] == 1: want = 0.0
    elif f["kind"] == 2: want = 2000.0
    elif duty <= 0.001: want = 0.0
    elif duty < 0.2: want = 460.0
    else: want = 460.0 + (duty - 0.2) / 0.8 * 1540.0
    f["fan_rpm"] += (want - f["fan_rpm"]) * min(1.0, dt / 1.5)
    work = sum(f["drv"]) / 3.0
    p = 2.0 + 40.0 * work                        # watts warming the board
    r = 1.0 - 0.65 * min(1.0, f["fan_rpm"] / 2000.0)   # C per watt: less with more air
    teq = f["ambient"] + p * r
    f["t_board"] += (teq - f["t_board"]) * min(1.0, dt / 60.0)


def fan_task(now):
    """loop(): the world, the motors' work (10 Hz), one round of readings and a decision a second."""
    if not fan_fw():
        return
    fan_world(now)
    f = FAN
    if not (f["present"] & FP_CHIP):
        return
    if now - f.get("load_at", 0.0) >= 0.1:
        f["load_at"] = now
        en = [d if not C[i].disabled else 0.0 for i, d in enumerate(f["drv"])]
        w = sum(en) / 3.0 * 100.0
        if w > f["load"]: f["load"] += (w - f["load"]) / 30.0
        else: f["load"] -= (f["load"] - w) / 600.0
    if now - f["step_at"] < 1.0:
        return
    f["step_at"] = now
    fan_sample()
    if f["kind"] == 3 or f["fan_rpm"] < 480: f["count"], f["rpm"] = 0x1FFF, 0
    else:
        f["count"] = min(0x1FFF, int(round(3932160.0 / f["fan_rpm"]))); f["rpm"] = min(65535, 3932160 // f["count"])
    fan_control(now)
    f["ctl_at"] = now


def fan_save(n):
    FAN["ee"] = True


def fan_setting(n, v):
    """[w v][kv n] (the page only): 0 mode, 1 fixed, 2 lowest running, 3 hot, 4 Smart's top, 5-9 / 10-14 the curve;
    16 try a speed for 8 s (255: stop), 17 look for the chip again."""
    f = FAN
    if n == 0 and 0 <= v <= FM_FULL: f["mode"] = v; fan_save(n)
    elif n == 1 and 0 <= v <= 100: f["fixed"] = v; fan_save(n)
    elif n == 2 and 10 <= v <= 60: f["minrun"] = v; fan_save(n)
    elif n == 3 and 40 <= v <= 95: f["hot"] = v; fan_save(n)
    elif n == 4 and 0 <= v <= 100: f["boost"] = v; fan_save(n)
    elif 5 <= n < 10 and 0 <= v <= 120: f["ct"][n - 5] = v; fan_save(n)
    elif 10 <= n < 15 and 0 <= v <= 100: f["cd"][n - 10] = v; fan_save(n)
    elif n == 16:
        if 0 <= v <= 100: f["try_pct"] = v; f["try_until"] = time.time() + 8.0; f["step_at"] = 0.0
        else: f["try_until"] = 0.0; f["step_at"] = 0.0


def fan_frame():
    f = FAN
    now = time.time()
    left = int(math.ceil(f["try_until"] - now)) if f["try_until"] and f["try_until"] > now else 0
    tx = -32768 if f["temp"] is None else int(round(f["temp"] * 10))
    cx = -32768 if f["ctemp"] is None else int(f["ctemp"])
    pl = struct.pack("<10BhhHHhH4B5B5BHHHB", f["present"], f["mode"], f["drive"], f["out"], f["target"], f["why"],
                     f["fault"], min(100, int(f["load"])), 1 if f["ee"] else 0, 0x37 if f["present"] & FP_CHIP else 0,
                     tx, cx, f["rpm"], f["count"], f["adc"], f["rpm_max"], f["fixed"], f["minrun"], f["hot"], f["boost"],
                     *f["ct"], *f["cd"], f["stalls"], f["watches"], f["buserrs"], max(0, min(255, left)))
    return b"SM3V" + bytes([1, len(pl)]) + pl


def park_fw():
    return args.fw >= 19 and _vt(FW["ver"]) >= (2, 1, 1) and FW["ver"] not in ("2.1.1b1", "2.1.1b2", "2.1.1b3")


def recover_fw():                             # firmware 2.1.1b5: a lagging motor coming back gets up to PWMrev's drive
    return park_fw() and FW["ver"] != "2.1.1b4"


def park_set(mask):
    PARK["until"] = time.time() + 3.0
    if mask != PARK["mask"]:
        PARK["mask"] = mask
        for c in C:
            lo, hi = c.window(); c.target = max(lo, min(hi, c.target))
EXTRAS_ANY = [False]
VREG = [0]                                # 1.9 [w hi lo]
def soft_start_from(c):
    """1.9.1: creep from where the motor is to its target (EnableMotor / power-up)."""
    lo, hi = c.cut_window()
    fb = c.fb_q
    c.soft_out = (lo * 16 - fb) if fb < lo * 16 else ((fb - hi * 16) if fb > hi * 16 else 0)
    if creep_near() and not c.soft_out and (fb < (lo + 24) * 16 or fb > (hi - 24) * 16):
        c.soft_out = 1                            # 2.2.0b4: just inside counts too
    c.in_n = 0
    c.soft_ticks, c.soft, c.soft_bad = 0, True, 0
    c.out_back = c.soft_out > 0                   # 2.1.1b3: the end-stop exemption, apart from the creep
    c.goal_acc = fb << 8; c.goal_q = fb
    c.cum = 0; c.lastpos = fb; c.dterm = 0
    c.soft_since = time.time()


def creeping(c):                               # 2.1.1b3: creeping, or not back from past an end stop yet
    return (c.soft or (creep_b3() and c.out_back)) and not c.disabled


def any_soft():
    return any(creeping(c) for c in C)


def creep_b3():                               # firmware 2.1.1b3: the end-stop exemption apart from the creep
    return args.fw >= 19 and _vt(FW["ver"]) >= (2, 1, 1) and FW["ver"] not in ("2.1.1b1", "2.1.1b2")


def creep_near():                             # firmware 2.2.0b4: from just inside an end stop too; back after 0.25 s
    return args.fw >= 19 and _vt(FW["ver"]) >= (2, 2, 0) and FW["ver"] not in ("2.2.0b1", "2.2.0b2", "2.2.0b3")


def creep_fix():                              # firmware 2.1.1b2: back from outside its end stops, robustly
    return args.fw >= 19 and FW["ver"] not in ("2.1.1b1",) and _vt(FW["ver"]) >= (2, 1, 1)


def enable(c):
    if servo_fw():                            # 2.2.0b1 servo build: home first; then creep up from where it is
        S = SERVO
        if S["estop"]:
            c.reason = 8; return
        if S["state"] != HS_HOMED:
            S["want"] |= 1 << c.i; c.reason = 7
            if S["state"] == HS_NONE:
                servo_home_start(True)
            return
        if S["fault"] & (1 << c.i):
            c.reason = 6; return
        c.fb_q = int(int(S["pos"][c.i]) * 16368 / S["travel"]); S["v"][c.i] = 0
        if c.disabled:
            soft_start_from(c)
            c.out_back, c.soft_out = False, 0
        c.disabled, c.reason = False, 0
        return
    lo, hi = c.cut_window()
    nr = 24 if creep_near() else 0            # 2.2.0b4: just inside too
    outside = c.fb_q > (hi - nr) * 16 or c.fb_q < (lo + nr) * 16
    if c.disabled and soft_fw() and (SOFT["rate"] > 0 or (creep_fix() and outside)):
        soft_start_from(c)
    elif c.disabled and creep_b3():
        c.out_back, c.soft_out = False, 0
    c.disabled, c.reason = False, 0


TILT4 = [0, 0, 0, 0]                      # 1.9 tilt limits x10: roll +, roll -, pitch +, pitch -
state = {}


eeprom = None
P = [Phys(i) for i in range(3)]


def boot(cold=True):
    """Power-up: params from 'EEPROM', motors enabled, counters reset."""
    global C, power_scale, last_target_t, t0, fshift, frate, usb, eeprom, reset_flags, board
    C = [Chan(i) for i in range(3)]
    fshift, frate = 6, 0
    # 1.8 board settings (EEPROM 56-65), sensor and matrix state
    board = {"view": 0, "lflags": 3, "sflags": 1 if args.sensor_on else 0, "tilt": 0, "lv_r": 0, "lv_p": 0,
             "baud_idx": 0, "tilt_hits": 0, "tilt_trips": 0, "grace": time.time() + 1.5, "last_pos": time.time(),
             "setup_until": 0.0, "scan_until": 0.0}
    first = eeprom is None
    if first:                                 # very first power-up: defaults (+ --hunt) become the saved values
        if args.tuned:
            for c in C:
                c.kp, c.ki, c.kd, c.pwmmin, c.dz = 250, 0, 0, 30, 2
                c.update_ilim()
        if args.hunt:
            h = C[args.hunt - 1]
            h.kp, h.ki, h.kd, h.dz, h.pwmmin = 2600, 0, 0, 0, 90
        eeprom = bytearray(128)
        save_eeprom()
        if args.drv in (0, 1) and drv_fw():
            eeprom[110], eeprom[111] = 0xD2, args.drv
        if args.seat_setup and args.fw >= 19:   # a seat set-up made earlier (Seat setup in the page)
            for c, (tr, lo, hi) in zip(C, ((18, 140, 880), (-24, 150, 870), (6, 160, 860))):
                c.trim, c.tlo, c.thi, c.elo, c.ehi = tr, lo, hi, lo - 15, hi + 15
            TILT4[:] = [130, 130, 110, 110]
            save_seat()
        if args.pwmmax0:                      # running-only, like auto-tune's safety stop
            C[args.pwmmax0 - 1].pwmmax = 0
    else:
        load_eeprom()
    if eeprom[56] == 0xA6:
        board.update(view=eeprom[57], lflags=eeprom[58], sflags=eeprom[59] & 15, tilt=eeprom[60],
                     lv_r=struct.unpack(">h", bytes(eeprom[61:63]))[0], lv_p=struct.unpack(">h", bytes(eeprom[63:65]))[0],
                     baud_idx=eeprom[65] % 7)
    if args.fw >= 19:
        load_seat()
    DRV["type"] = (1 if eeprom[111] else 0) if (drv_fw() and eeprom[110] == 0xD2) else 0
    if soft_fw() and eeprom[105] == 0xB5:
        SOFT["rate"] = struct.unpack(">h", bytes(eeprom[106:108]))[0]
    link_reset(time.time()); SEAT.packets = 0; SEAT.bad = 0
    for c in C:
        p = P[potmap[c.i]]
        c.fb_q = int(p.pot_x * 16); c.lastpos = c.fb_q; c.raw_q = c.fb_q; c.held = 0
        lo, hi = c.window()
        c.goal_acc = (max(lo, min(hi, int(p.pot_x))) << 12); c.goal_q = c.goal_acc >> 8
        if args.fw >= 19 and (any(ch.trim for ch in C) or START):
            c.set_target(512)                 # 1.9 with a seat set-up: the centre - the level seat
        else:                                 # (simplified: the real board also heads for 512 without one)
            c.target = max(lo, min(hi, int(p.pot_x)))
        c.disabled, c.reason = True, 3
        c.cmd = c.target
        if bp_fw() and not servo_fw() and BP["auto"] and bp_valid():
            c.reason = 9                      # 2.2.0b2: park on its own on - it starts parked
        elif not servo_fw():
            enable(c)                         # 1.9.1: creeps from where it is
    if servo_fw():
        servo_boot()                          # 2.2.0b1 servo build: released, settle, home, then on
    BP.update(state=BP_RUN, why=0, fault=0, mask=0, move_t=time.time(), since=time.time(), last_sh=[0.0, 0.0, 0.0],
              ref=[c.cmd for c in C], unpark_req=0)
    if bp_fw() and not servo_fw() and BP["auto"] and bp_valid():
        BP.update(state=BP_PARKED, why=BPW_BOOT, mask=BP["use"])
    fan_boot(time.time())                     # 2.2.0b3: the shield's fan (a first speed at once)
    power_scale = 7
    last_target_t = 0.0
    t0 = time.time()
    usb = {"ok": 0, "tgt": 0, "bad": 0, "tcp": 0, "last": 0.0, "last_tgt": 0.0}
    reset_flags = [1, 0, 0] if cold else [0, 0, 1]
    USBP["on"] = False


def save_eeprom():
    e = eeprom
    e[0] = 114
    for i, (cut, clip, dz) in enumerate([(1, 2, 5), (6, 7, 10), (31, 32, 35)]):
        e[cut], e[clip], e[dz] = C[i].cut, C[i].clip, C[i].dz
    for i, (kp, ki, kd) in enumerate([(11, 13, 15), (17, 19, 21), (36, 38, 40)]):
        for a, v in ((kp, C[i].kp), (ki, C[i].ki), (kd, C[i].kd)):
            e[a], e[a + 1] = (v >> 8) & 255, v & 255
    e[23], e[24], e[42] = C[0].pwmmin, C[1].pwmmin, C[2].pwmmin
    e[25], e[26], e[43] = C[0].pwmmax, C[1].pwmmax, C[2].pwmmax
    e[27], e[28], e[29] = C[0].pwmrev, C[1].pwmrev, C[2].pwmrev
    for i, a in enumerate((44, 46, 48)):
        e[a], e[a + 1] = (C[i].ks >> 8) & 255, C[i].ks & 255
    e[50], e[51], e[52] = 1, FREQ[0], FREQ[1]
    if args.fw >= 16:
        e[53], e[54], e[55] = fshift, frate // 100, 0x5A


def save_board():
    e = eeprom
    e[57], e[58], e[59], e[60] = board["view"], board["lflags"], board["sflags"], tilt_deg()
    e[61:63] = struct.pack(">h", board["lv_r"]); e[63:65] = struct.pack(">h", board["lv_p"])
    e[65] = board["baud_idx"]; e[56] = 0xA6


def tilt_deg():                               # 1.8's single tilt limit: the tightest of the four (1.9)
    if args.fw < 19:
        return board["tilt"]
    nz = [t for t in TILT4 if t > 0]
    return min(90, max(1, (min(nz) + 5) // 10)) if nz else 0


def seat_bytes():
    b = b""
    for c in C:
        b += struct.pack(">5h", c.trim, c.tlo, c.thi, c.elo, c.ehi)
    return b + struct.pack(">4h", *TILT4)


def save_seat():                              # [kSV] / [sav]: EEPROM 66-104
    eeprom[67:105] = seat_bytes(); eeprom[66] = 0xB9


def clear_seat():
    for c in C:
        c.trim, c.tlo, c.thi, c.elo, c.ehi = 0, 0, 1023, 0, 1023


def load_seat():                              # [kRL] and power-up; 1.8's single tilt limit as the fallback
    clear_seat()
    TILT4[:] = [board["tilt"] * 10] * 4
    if eeprom[66] == 0xB9:
        for i, c in enumerate(C):
            c.trim, c.tlo, c.thi, c.elo, c.ehi = struct.unpack(">5h", bytes(eeprom[67 + 10 * i: 77 + 10 * i]))
        TILT4[:] = struct.unpack(">4h", bytes(eeprom[97:105]))
    for c in C:
        lo, hi = c.window(); c.target = max(lo, min(hi, c.target))


def seat_saved():
    if eeprom[66] != 0xB9:
        return all((c.trim, c.tlo, c.thi, c.elo, c.ehi) == (0, 0, 1023, 0, 1023) for c in C)
    return bytes(eeprom[67:105]) == seat_bytes()


def sensor_fresh(now):
    return SEAT.out is not None and now - SEAT.last_out < 0.5


def seat_angles():
    """Telemetry angles: levelled, then turned the way the sensor is mounted (board settings)."""
    r = SEAT.out[0] - board["lv_r"] / 100.0
    p = SEAT.out[1] - board["lv_p"] / 100.0
    f = board["sflags"]
    if f & 2: r, p = p, r
    if f & 4: r = -r
    if f & 8: p = -p
    return r, p


def matrix_error(now):
    for i, c in enumerate(C):
        if c.disabled and c.reason == 1: return i + 1
    if any(c.disabled and c.reason == 4 for c in C): return 4
    if (board["sflags"] & 1) and not sensor_fresh(now) and now - t0 > 8: return 5
    return 255


def imu_fix():                                 # firmware 2.1.1: the lock kept, [rdj] SM3I, set-up only to a found sensor
    return args.fw >= 19 and _vt(FW["ver"]) >= (2, 1, 1)


LINK = {}                                     # 2.9.3: the board's side of the sensor link (PollImu / ServiceImu)


def link_reset(now):
    LINK.clear()
    LINK.update(since=now, last_valid=0.0, locked_since=0.0, locked_idx=255, losses=0, steps=0, rx=0, types=0, q=[],
                pos=0, switch_at=-1, cmd_last=0.0, setup_state=0, rate_n=0, rate_hz=0, acc_n=0, acc_hz=0, rate_since=now)


def imu_hear(reg, val):
    """The sensor gets one register write (WitMotion: FF AA reg lo hi) - only at its own baud rate."""
    if reg == 0x69:
        SEAT.unlocked = True
    elif not SEAT.unlocked:
        return
    elif reg == 0x02:
        SEAT.all = bool(val & 0x06) and args.fw >= 19
    elif reg == 0x03:
        SEAT.rate = {6: 10, 7: 20, 8: 50, 9: 100, 11: 200}.get(val, 100)
    elif reg == 0x04:
        SEAT.baud_pending = {1: 4800, 2: 9600, 3: 19200, 4: 38400, 5: 57600, 6: 115200, 7: 230400}.get(val)
    elif reg == 0x00 and SEAT.baud_pending:   # this sensor takes a new baud rate when it saves
        SEAT.baud, SEAT.baud_pending = SEAT.baud_pending, None


def sensor_link(now, powered):
    """2.9.3: the board's baud scan, the set-up queue, and whether a packet from the sensor can be read at all.
    Returns True when the board reads the packet the sensor sends now."""
    L = LINK
    if not L:
        link_reset(now)
    if now - L["rate_since"] >= 1.0:          # per second, like ImuRateHz
        L["rate_since"] = now
        L["rate_hz"], L["rate_n"], L["acc_hz"], L["acc_n"] = L["rate_n"], 0, L["acc_n"], 0
    if L["q"]:                                # set-up commands, 120 ms apart, at the board's rate
        if now - L["cmd_last"] >= 0.12:
            if L["pos"] == L["switch_at"]:
                board["baud_idx"] = 1; L["since"] = now
            reg, val = L["q"][L["pos"]]
            if powered and not args.imu_no_tx and BAUDS[board["baud_idx"]] == SEAT.baud:
                imu_hear(reg, val)
            L["pos"] += 1; L["cmd_last"] = now
            if L["pos"] >= len(L["q"]):
                L["q"], L["pos"], L["switch_at"], L["setup_state"] = [], 0, -1, 3
                if imu_fix():
                    L["locked_since"] = 0.0
                board["scan_until"] = now + 30.0; L["since"] = now
    sends = powered and SEAT.rate and now - SEAT.last_send >= 1.0 / SEAT.rate - 0.002
    readable = False
    if sends:
        SEAT.last_send = now
        L["rx"] += 11 * (3 if SEAT.all else 1)
        if BAUDS[board["baud_idx"]] == SEAT.baud:
            readable = True
            L["last_valid"] = now; L["types"] |= 0x0E if SEAT.all else 0x08
            L["rate_n"] += 1; L["acc_n"] += 1 if SEAT.all else 0
        elif random.random() < 0.05:          # bytes at the wrong rate look like a packet now and then
            SEAT.bad += 1
    if not L["q"]:                            # ServiceImu
        locked = bool(L["last_valid"]) and now - L["last_valid"] < 3.0 and L["last_valid"] > L["since"]
        scan = bool(board["sflags"] & 1) or now - t0 < 60.0 or board["scan_until"] > now
        if (locked and args.imu_race and not imu_fix() and scan and now - L["since"] >= 1.5
                and random.random() < 0.03):  # firmware <= 2.1: a packet "from the future" - the sensor looks silent
            locked = False
        if locked:
            if not L["locked_since"]:
                L["locked_since"] = now; L["locked_idx"] = board["baud_idx"]
                if eeprom[56] == 0xA6 and eeprom[65] != board["baud_idx"]:
                    eeprom[65] = board["baud_idx"]
        else:
            if L["locked_since"]:
                L["locked_since"] = 0.0; L["losses"] += 1
            if scan and now - L["since"] >= 1.5:
                board["baud_idx"] = (board["baud_idx"] + 1) % 7; L["since"] = now; L["steps"] += 1
    return readable


def imu_rate():
    """Angles per second the board reports: the sensor's own rate once found for a second, else what it counted."""
    L = LINK
    if L and L["locked_since"] and time.time() - L["locked_since"] >= 1.0 and sensor_fresh(time.time()):
        return int(SEAT.rate)
    return int(L.get("rate_hz", 0)) if sensor_fresh(time.time()) else 0


def imu_info_frame():
    """2.1.1 "SM3I" ([rdj]): the sensor link, for the page's Motion sensor check."""
    now = time.time(); L = LINK
    why = (1 if board["sflags"] & 1 else 0) | (2 if now - t0 < 60 else 0) | (4 if board["scan_until"] > now else 0)
    av = min(65535, int((now - L["last_valid"]) * 1000)) if L["last_valid"] else 65535
    aa = min(65535, int((now - SEAT.last_out) * 1000)) if SEAT.out is not None else 65535
    ls = min(65535, int(now - L["locked_since"])) if L["locked_since"] else 65535
    acc = int(SEAT.rate) if (SEAT.all and imu_rate()) else 0
    pl = struct.pack("<BBIBBBBHHHIHIHHHHHHI", sensor_state(now), board["baud_idx"], BAUDS[board["baud_idx"]],
                     L["locked_idx"], 7, why, L["setup_state"], imu_rate(), acc, acc, SEAT.packets & 0xFFFFFFFF,
                     SEAT.bad & 0xFFFF, L["rx"] & 0xFFFFFFFF, min(65535, L["losses"]), min(65535, L["steps"]),
                     L["types"], av, aa, ls, int((now - t0) * 1000) & 0xFFFFFFFF)
    L["types"] = 0
    return b"SM3I" + bytes([1, len(pl)]) + pl


def sensor_tick(now):
    """Called every 10 ms: the sensor sends at its rate; the board reads it if it is at the sensor's baud rate (2.9.3),
    levels, turns and checks the tilt limit."""
    powered = bool(args.imu) and not (args.imu_lost_at and now - started > args.imu_lost_at)
    if not args.imu:
        return
    if not sensor_link(now, powered):
        return
    q = lambda d: round(d * 32768 / 180) * 180 / 32768
    SEAT.out = (q(SEAT.roll + SENSOR_OFFSET[0] + random.gauss(0, 0.015)),
                q(SEAT.pitch + SENSOR_OFFSET[1] + random.gauss(0, 0.015)), q(((37.5 + SEAT.yaw + random.gauss(0, 0.05)) + 180) % 360 - 180))
    dt = max(1e-3, now - SEAT.last_out)
    SEAT.last_out = now; SEAT.packets += 3 if SEAT.all else 1
    if SEAT.all:                              # acceleration (g) and gyro (deg/s) as the sensor sends them, raw
        rr, pp = math.radians(SEAT.out[0]), math.radians(SEAT.out[1])
        ar = (SEAT.vr - SEAT.vr_prev) / dt; ap_ = (SEAT.vp - SEAT.vp_prev) / dt      # deg/s^2
        ay_ = (SEAT.vy - SEAT.vy_prev) / dt
        SEAT.vr_prev, SEAT.vp_prev, SEAT.vy_prev = SEAT.vr, SEAT.vp, SEAT.vy
        lever = 0.35 / 9.81 * math.pi / 180.0                                          # 35 cm above the pivot
        gx = math.sin(pp) + ap_ * lever + random.gauss(0, 0.004)
        gy = -math.sin(rr) * math.cos(pp) - ar * lever + ay_ * 1.0 / 9.81 * math.pi / 180.0 + random.gauss(0, 0.004)
        gz = math.cos(rr) * math.cos(pp) + random.gauss(0, 0.006)
        cl = lambda v: max(-32767, min(32767, int(round(v))))
        SEAT.acc = (cl(gx * 2048), cl(gy * 2048), cl(gz * 2048))
        SEAT.gyro = (cl((SEAT.vr + random.gauss(0, 0.08)) * 16.384), cl((SEAT.vp + random.gauss(0, 0.08)) * 16.384),
                     cl((SEAT.vy + random.gauss(0, 0.05)) * 16.384))
        SEAT.acc_t = now; SEAT.acc_n += 1; SEAT.packets += 0
        SEAT.peak = max(SEAT.peak, int(abs(math.sqrt(gx * gx + gy * gy + gz * gz) - 1.0) * 1000))
    lim = board["tilt"]
    if args.fw >= 19:
        r, p = seat_angles()
        past = ((TILT4[0] and r > TILT4[0] / 10.0) or (TILT4[1] and r < -TILT4[1] / 10.0)
                or (TILT4[2] and p > TILT4[2] / 10.0) or (TILT4[3] and p < -TILT4[3] / 10.0))
        lim = 1 if any(TILT4) else 0
    if any_soft() or PARK["mask"]:            # 1.9.1: the tilt limit waits while the seat creeps back (2.1.1b4: parks)
        board["grace"] = now + 1.5
    if (board["sflags"] & 1) and lim and now >= board["grace"]:
        r, p = seat_angles()
        if (past if args.fw >= 19 else (abs(r) > lim or abs(p) > lim)):
            board["tilt_hits"] += 1
            if board["tilt_hits"] >= 3:
                board["tilt_hits"] = 0
                hit = False
                for c in C:
                    if not c.disabled: c.disabled, c.reason, hit = True, 4, True
                if hit: board["tilt_trips"] += 1
        else:
            board["tilt_hits"] = 0
    else:
        board["tilt_hits"] = 0


def load_eeprom():
    global fshift, frate
    e = eeprom
    w = lambda a: e[a] * 256 + e[a + 1]
    for i, (cut, clip, dz) in enumerate([(1, 2, 5), (6, 7, 10), (31, 32, 35)]):
        C[i].cut, C[i].clip, C[i].dz = e[cut], e[clip], e[dz]
    for i, (kp, ki, kd) in enumerate([(11, 13, 15), (17, 19, 21), (36, 38, 40)]):
        C[i].kp, C[i].ki, C[i].kd = w(kp), w(ki), w(kd); C[i].update_ilim()
    for i, (a, b, r) in enumerate([(23, 25, 27), (24, 26, 28), (42, 43, 29)]):
        C[i].pwmmin, C[i].pwmmax, C[i].pwmrev = e[a], e[b], e[r]
    for i, a in enumerate((44, 46, 48)):
        C[i].ks = max(1, w(a))
    if e[55] == 0x5A:
        fshift, frate = min(8, e[53]), e[54] * 100


def chan_tick(c):
    """One PID cycle for channel c: returns the signed drive (-1..1) and brake flag for its bridge."""
    diff = (c.target << 12) - c.goal_acc
    step = (diff >> fshift) if fshift else diff
    if step == 0: step = diff
    if frate:
        lim = int(frate * 4096 / 4000); step = max(-lim, min(lim, step))
    if c.soft:                                # 1.9.1: creeping after power-up / Enable Motors
        ad = abs(diff)
        sstep = int(SOFT["rate"] * 4096 / 4000) or (int(60 * 4096 / 4000) if creep_fix() else 0)
        if (ad <= (2 << 12) and (c.soft_out <= 1 or not creep_fix() or creep_b3())) or sstep <= 0:
            c.soft = False
        elif ad <= (2 << 12):
            pass                              # 2.1.1b2: there, but the motor is still outside its end stops
        else:
            lim = sstep
            if c.soft_ticks < 2400:
                c.soft_ticks += 1; lim = lim * c.soft_ticks // 2400
            lim = max(1, min(lim, (ad >> 10) + 1))
            step = max(-lim, min(lim, step))
    c.goal_acc += step
    c.goal_q = (c.goal_acc + 128) >> 8
    if servo_fw():                            # 2.2.0b1 servo build: no pot, no PID, no end stops
        servo_ctl(c)
        return 0.0, True
    p = P[potmap[c.i]]
    noise = 5.0 if args.noisy == c.i + 1 else POT_NOISE.get(c.i, 0.35)
    pos = p.pot_x + random.gauss(0, noise)
    if c.i in POT_NOISE and random.random() < 0.02:                  # --pot-noise: the odd bigger spike
        pos += random.choice((-1, 1)) * random.uniform(2.0, 4.0) * noise
    if c.i in POT_GLITCH:                                            # --pot-glitches: the wiper loses contact
        gb = GLITCH_BURST[c.i]
        if gb["left"] > 0:
            gb["left"] -= 1
            if random.random() < 0.5:
                pos += gb["off"]
        elif random.random() < POT_GLITCH[c.i] / PID_HZ:
            off = random.choice((-1, 1)) * random.uniform(16.0, 40.0)
            if random.random() < 0.15:                               # contact bounce: a burst up to 25 ms
                gb["left"], gb["off"] = random.randint(4, 100), off
            pos += off
    if c.i in CRACKLE:                                               # --pot-crackle: a restless patch now and then
        if CRACKLE_LEFT.get(c.i, 0) > 0:
            CRACKLE_LEFT[c.i] -= 1
            pos += random.uniform(-10.0, 10.0)
        elif random.random() < CRACKLE[c.i] / PID_HZ:
            CRACKLE_LEFT[c.i] = random.randint(int(0.05 * PID_HZ), int(0.3 * PID_HZ))
    TICKS[0] += 1
    if args.glitch == c.i + 1 and (TICKS[0] // 3) % 6000 < 4:     # wiper drops out for ~1 ms every 1.5 s
        pos = random.uniform(150, 300)
    fb = max(0, min(16383, int(round(pos * 16))))
    j = abs(fb - c.raw_q)                     # diagnostics count the raw glitches, filter or not
    if j > 16 * 16 and c.jumps < 65535: c.jumps += 1
    c.jmax = max(c.jmax, j); c.fmin = min(c.fmin, fb); c.fmax = max(c.fmax, fb)
    c.raw_q = fb
    if pot_filter():                          # 1.9.4: hold the last good reading through a glitch, up to 40 readings
        if abs(fb - c.fb_q) > 16 * 16 and c.held < 40:
            c.held += 1; fb = c.fb_q
        else:
            c.held = 0
    c.fb_q = fb
    clo, chi = c.cut_window() if args.fw >= 19 else (c.cut, 1023 - c.cut)
    past = fb > (chi << 4) or fb < (clo << 4)
    if past and (c.soft or (creep_b3() and c.out_back)) and c.soft_out > 0:   # 1.9.1: back from past an end stop
        out_q = (clo << 4) - fb if fb < (clo << 4) else fb - (chi << 4)
        hard = fb > ((1023 - c.cut) << 4) or fb < (c.cut << 4)
        c.in_n = 0                            # 2.2.0b4: not back yet
        if creep_fix():                       # 2.1.1b2: against where it started + 24, only when it lasts 25 ms
            if not hard and out_q <= c.soft_out + (24 << 4):
                past = False; c.soft_bad = 0
            elif c.soft_bad < 100:
                past = False; c.soft_bad += 1
        elif not hard and out_q <= c.soft_out + (16 << 4):
            past = False; c.soft_out = min(c.soft_out, out_q)
    elif not past and c.soft_out:             # well inside (16 counts): the end stops count as usual again
        inside = min(fb - (clo << 4), (chi << 4) - fb)
        if creep_near():                      # 2.2.0b4: 16 inside for 0.25 s; within 8 of the end stop starts again
            if not (c.soft or c.out_back):
                c.soft_out, c.in_n = 0, 0
            else:
                c.soft_out = 1
                if inside > (16 << 4):
                    c.in_n += 1
                    if c.in_n >= PID_HZ // 4: c.soft_out, c.in_n = 0, 0
                elif inside <= (8 << 4):
                    c.in_n = 0
        else:
            c.soft_out = 0 if (inside > (16 << 4) or not (c.soft or (creep_b3() and c.out_back))) else 1
        if c.soft_out == 0: c.out_back = False
    if past:
        if not c.disabled:
            c.trips += 1; c.trip_at = fb >> 4; c.reason = 1
        c.disabled = True
    err = c.goal_q - fb; dzq = c.dz << 4
    pt = c.kp * err
    if (-dzq <= err <= dzq) or c.ilim == 0: c.cum = 0
    else:
        c.cum += err; c.cum = max(-c.ilim, min(c.ilim, c.cum))
    it = (c.ki * c.cum) >> 6
    c.kdcnt += 1
    if c.kdcnt >= c.ks:
        d = fb - c.lastpos; c.lastpos = fb; c.kdcnt = 0
        d = max(-4095, min(4095, d))
        c.dterm += (((c.kd * d) << 5) - c.dterm) >> 3
    out = (pt + it - c.dterm) >> power_scale; out = max(-FULL, min(FULL, out))
    c.pid_q = out
    if c.disabled:
        return 0.0, True
    cmax, cmin = (1023 - c.clip) << 4, c.clip << 4
    offq, maxq, revq = c.pwmmin << 4, c.pwmmax << 4, c.pwmrev << 4
    if (recover_fw() and c.pwmrev > c.pwmmax and (c.soft or c.out_back or PARK["mask"] & (1 << c.i)) and
            abs(c.goal_q - fb) > 256):
        maxq = revq                           # 2.1.1b5: coming back and lagging - up to PWMrev
    rev = c.pwmrev and not c.soft             # 1.9.1: no PWMrev drive while creeping
    if PARK["mask"] & (1 << c.i):             # 2.1.1b4: not while parking
        c_park = True
    else:
        c_park = False
    if c.pwmrev and c.soft and creep_b3():    # 2.1.1b3: unless the goal is 16 counts inside and the motor lags outside
        rev = (fb > cmax and c.goal_q < cmax - 256) or (fb < cmin and c.goal_q > cmin + 256)
    if c_park:
        rev = False
    if fb > cmax and rev: return -revq / FULL, False
    if fb < cmin and rev: return revq / FULL, False
    if c.goal_q > fb + dzq or c.goal_q < fb - dzq:
        if out >= 0: return min(out + offq, maxq) / FULL, False
        return -min(-out + offq, maxq) / FULL, False
    return 0.0, True


def _lifts(i):
    return args.layout == "lifts" or i != 2


def phys_tick(p, d, brake):
    kg = args.load
    tau = TAU * (1.0 + kg / 100.0)            # --load: the rider's weight is slower to get going and to stop
    if args.reverse == p.i + 1: d = -d
    if args.dead == p.i + 1: d, brake = 0.0, True
    if args.oneway == p.i + 1 and d < 0: d = 0.0
    p.dl += (d - p.dl) * DT / (0.035 if args.hunt == p.i + 1 else TLAG)   # --hunt: sluggish drive -> limit cycle
    if args.sag == p.i + 1 or args.sag_high == p.i + 1:   # --sag: back-drivable; the weight pulls it down
        sgn = 1.0 if args.sag_high == p.i + 1 else -1.0      # --sag-high: "down" is towards higher numbers
        net = (0.0 if brake else p.dl) + sgn * (SAG_PULL + (0.0012 * kg if _lifts(p.i) else 0.0))
        fr = FRIC_UP if net * -sgn > 0 else FRIC_DN       # lifting is the harder way
        if LIFT_HARD and LIFT_HARD[0] == p.i and net * -sgn > 0 and (p.x - LIFT_HARD[1]) * sgn > 0:
            fr += LIFT_HARD[2]                    # --lift-hard: the sunk end needs more than PWMmax to lift
        deff = math.copysign(max(0.0, abs(net) - fr), net) if net != 0 else 0.0
        if brake:                             # the bridge brakes: it sinks slowly
            p.v += (deff * VMAX * 0.15 - p.v) * DT / 0.012
        else:
            p.v += (deff * VMAX - p.v) * DT / tau
    else:
        fr = FRIC_UP if p.dl > 0 else FRIC_DN
        if p.i in FRIC_M:                     # --fric: this motor's own friction each way
            fr = FRIC_M[p.i][0] if p.dl > 0 else FRIC_M[p.i][1]
        if p.i in STICK and abs(p.v) < 3.0:   # --stick: standing still, it takes more to break loose
            fr *= STICK[p.i]
        if args.heavy == p.i + 1 and p.dl > 0:   # --heavy: lifting this corner needs a lot more, worse near the top
            fr = 0.22 + 0.30 * max(0.0, (p.x - 560) / 300.0)
        if kg:                                # --load: a worm gear lifting the rider / sliding the rider
            if _lifts(p.i):
                fr = fr + 0.0012 * kg if p.dl > 0 else max(0.01, fr - 0.0004 * kg)
            else:
                fr += 0.0006 * kg
        deff = math.copysign(max(0.0, abs(p.dl) - fr), p.dl) if p.dl != 0 else 0.0
        if brake or deff == 0.0:
            p.v += -p.v * DT / (0.012 * (1.0 + kg / 100.0))
        else:
            p.v += (deff * VMAX - p.v) * DT / tau
    p.x += p.v * DT
    lo_, hi_ = STOPS[p.i]                     # mechanical ends (--stops)
    if p.x < lo_: p.x, p.v = lo_, 0.0
    if p.x > hi_: p.x, p.v = hi_, 0.0
    if args.slip != p.i + 1:
        p.pot_x = p.x + POT_OFF[p.i]
    h = SLOP[p.i] / 2.0                       # --slop: the linkage only follows once the play is taken up
    p.link = min(max(p.link, p.x - h), p.x + h)


def seat_tick():
    """Seat angle from the linkages: stiff (follows within a few ms) or, with --flex, a bouncy spring."""
    x1, x2, x3 = ((1024 - P[i].link) if args.sag_high == i + 1 else P[i].link   # --sag-high: that lift's
                  for i in range(3))                                           # numbers run the other way
    roll_t = DEG_PER_COUNT * (x1 - x2) / 2.0 + SEAT_TILT[0]
    if args.layout == "tl":                   # front lifts, the rear on a pivot; motor 3 turns the seat
        pitch_t = DEG_PER_COUNT * ((x1 + x2) / 2.0 - 512) + SEAT_TILT[1]
        yaw_t = YAW_PER_COUNT * TL_DIR * (x3 - 512)
    else:
        pitch_t = DEG_PER_COUNT * ((x1 + x2) / 2.0 - x3) + SEAT_TILT[1]
        yaw_t = 0.0
    wn, z = (2 * math.pi * 4.0, 0.12) if args.flex else (2 * math.pi * 22.0, 0.8)
    for ang, vel, tgt in (("roll", "vr", roll_t), ("pitch", "vp", pitch_t), ("yaw", "vy", yaw_t)):
        a, v = getattr(SEAT, ang), getattr(SEAT, vel)
        acc = wn * wn * (tgt - a) - 2 * z * wn * v
        v += acc * DT; a += v * DT
        setattr(SEAT, ang, a); setattr(SEAT, vel, v)


samples = []
clients = []
started = time.time()
first_client = [None]


def sim_loop():
    global power_scale
    nxt = time.time()
    rebooted = False
    while True:
        nxt += 0.01
        with lock:
            if REBOOT["at"] and time.time() >= REBOOT["at"]:     # 2.0: [kZ R] - as the RESET button
                REBOOT["at"] = 0.0
                REBOOT["count"] += 1
                boot(cold=False)
                reset_flags[:] = [0, 4, 1]                     # RSTSR1.SWRF: a software reset
                samples.clear()
                for c in list(clients):
                    try: c.close()
                    except OSError: pass
                clients.clear()
                OFFLINE_UNTIL[0] = time.time() + 3.0           # booting, rejoining WiFi
                if args.usb:
                    USBP["replug"] = time.time() + 0.05        # the main chip's USB port goes away and comes back
                print("simboard restarted ([kZ R])", flush=True)
            if args.reboot_at and not rebooted and time.time() - started > args.reboot_at:
                rebooted = True
                boot(cold=True)
                samples.clear()
                for c in list(clients):
                    try: c.close()
                    except OSError: pass
                clients.clear()
            bp_task(time.time())                  # 2.2.0b2: park on the board
            fan_task(time.time())                 # 2.2.0b3: the Motion Shield's fan
            soft_now = any_soft() or BP["state"] in (BP_PARKING, BP_UNPARKING)   # 1.9.1: full power while creeping; give up after 40 s
            power_scale = 9 if ((time.time() - last_target_t) > 15 and not soft_now) else 7
            if soft_now:
                for c in C:
                    if c.soft and time.time() - c.soft_since > 40: c.soft = False
                    if c.out_back and not c.soft and time.time() - c.soft_since > 40: c.out_back = False
            if PARK["mask"] and time.time() > PARK["until"]:   # 2.1.1b4: the page went away
                park_set(0)
            for _ in range(SUB):
                out = [chan_tick(c) for c in C]
                FAN["drv"] = [0.0 if br else abs(d) for d, br in out]   # 2.2.0b3: the motors' work (the fan's Smart mode)
                if args.supply_sag:                   # --supply-sag: one supply for every motor
                    tot = sum(abs(d) for d, br in out if not br)
                    if tot > 0.6:
                        k = 1.0 / (1.0 + args.supply_sag * (tot - 0.6))
                        out = [(d * k, br) for d, br in out]
                if servo_fw():
                    servo_phys()
                else:
                    for i in range(3):
                        d, br = out[i]
                        phys_tick(P[drvmap[i]], d, br)
                seat_tick()
            now = time.time()
            if servo_fw():
                servo_task(now)
            sensor_tick(now)
            ms = int((now - t0) * 1000)
            status = 16 + sum((1 << i) for i, c in enumerate(C) if c.disabled)
            body = struct.pack("<I", ms & 0xFFFFFFFF)
            for c in C:
                body += struct.pack("<hhhh", c.target, c.goal_q, c.fb_q, c.pid_q)
            if args.fw >= 18 and sensor_fresh(now):
                r, p = seat_angles()
                cl = lambda v: max(-32767, min(32767, int(v * 100)))
                body += struct.pack("<BBhhhH", status, power_scale, cl(r), cl(p), cl(SEAT.out[2]), 70)
            elif args.fw >= 18:
                body += struct.pack("<BBhhhH", status, power_scale, -32768, -32768, -32768, 70)
            else:
                body += struct.pack("<BBhhhH", status, power_scale, 0, 0, 0, 70)
            samples.append(body)
            if len(samples) > 50: del samples[:-50]
        sl = nxt - time.time()
        if sl > 0: time.sleep(sl)
        else: nxt = time.time()


STALL = {"until": 0.0, "n": 0}


def stall_maker():
    """--stalls: the R4's WiFi module now and then blocks the board's loop for a second or two."""
    rnd = random.Random(7)
    while args.stalls:
        time.sleep(rnd.uniform(0.5, 1.5) * args.stalls)
        STALL["until"] = time.time() + rnd.uniform(0.6, 2.5)
        STALL["n"] += 1


def fake_simhub():
    """Like SimHub's SMC3 output over USB: all three targets, ~200 updates/s, gentle road-like motion."""
    global last_target_t
    while True:
        time.sleep(0.005)
        fc = first_client[0]
        on = SIMHUB[0] or args.simhub or (args.simhub_after and fc and time.time() - fc > args.simhub_after)
        if not on:
            continue
        t = time.time()
        with lock:
            held = args.fw >= 19 and t < HOLD[0]  # 1.9: the page holds the seat - SimHub's positions wait
            for i, c in enumerate(C):
                v = 512 + 120 * math.sin(t * (0.7 + 0.3 * i)) + 25 * math.sin(t * 7.3 + i)
                if args.heavy:                    # a bit more travel, so the heavy corner reaches its hard part
                    v = 512 + 200 * math.sin(t * (0.7 + 0.3 * i)) + 25 * math.sin(t * 7.3 + i)
                if SIMHUB_STILL[0]:
                    v = 512                       # [zs2]: a still position (a menu, a paused game)
                if held:
                    usb["held"] = usb.get("held", 0) + 1
                else:
                    c.set_target(int(v))
                    if bp_fw(): bp_saw(i, True)
                usb["tgt"] += 1; usb["ok"] += 1
            usb["last"] = usb["last_tgt"] = t
            last_target_t = t                     # (held or not, like the firmware: SimHub is alive)
            board["last_pos"] = t


def reply2(code, a, b): return b"[" + code.encode() + bytes([a & 255, b & 255]) + b"]"
def replyw(code, v): return b"[" + code.encode() + bytes([(v >> 8) & 255, v & 255]) + b"]"


def diag_frame():
    now = time.time()
    ms = int((now - t0) * 1000)
    since = lambda x: 65535 if not x else min(65535, int((now - x) * 1000))
    pl = struct.pack("<I3BB4I2HIbBB", ms, *reset_flags, 1, usb["ok"], usb["tgt"], usb["bad"], usb["tcp"],
                     since(usb["last"]), since(usb["last_tgt"]), random.randint(800, 4000), -58,
                     build_flags(), fwnum())
    for c in C:
        pl += struct.pack("<BHhHHHH", c.reason, c.trips, c.trip_at, c.jumps, min(65535, c.jmax), c.fmin, c.fmax)
        c.jmax, c.fmin, c.fmax = 0, max(0, c.fb_q), max(0, c.fb_q)
    if args.fw < 18:
        pl += bytes([64]) + bytes(eeprom[:64])
        return b"SM3D" + bytes([1, len(pl)]) + pl
    pl += bytes([72]) + bytes(eeprom[:72])
    fresh = sensor_fresh(now)
    raw = SEAT.out or (0.0, 0.0, 0.0)
    cl = lambda v: max(-32767, min(32767, int(v * 100)))
    age = 65535 if SEAT.out is None else min(65535, int((now - SEAT.last_out) * 1000))
    rate = imu_rate()
    pl += struct.pack("<BBBIHIHHhhhhhHBBB", sensor_state(now), tilt_deg(), board["baud_idx"], BAUDS[board["baud_idx"]],
                      rate, SEAT.packets, SEAT.bad, age, cl(raw[0]), cl(raw[1]), cl(raw[2]), board["lv_r"], board["lv_p"],
                      board["tilt_trips"], board["view"], board["lflags"], matrix_error(now))
    if args.fw < 19:
        return b"SM3D" + bytes([2, len(pl)]) + pl
    for c in C:                               # version 3 (1.9): seat set-up and the rest of the sensor
        pl += struct.pack("<5h", c.trim, c.tlo, c.thi, c.elo, c.ehi)
    pl += struct.pack("<4h", *TILT4)
    fl = (1 if seat_saved() else 0) | (2 if eeprom[66] == 0xB9 else 0) | (4 if EXTRAS_ANY[0] else 0) | \
        (8 if time.time() < HOLD[0] else 0) | (16 if USBP["on"] else 0) | (32 if PARK["mask"] else 0)
    hz = int(SEAT.rate) if (fresh and SEAT.all and imu_rate()) else 0
    pl += struct.pack("<BIHH3h3hh", fl, usb.get("held", 0), hz, hz, *SEAT.acc, *SEAT.gyro, 2950)
    if not soft_fw():
        return b"SM3D" + bytes([3, len(pl)]) + pl
    pl += struct.pack("<HB", SOFT["rate"], sum(1 << i for i, c in enumerate(C) if creeping(c)))
    if not ota_fw():
        return b"SM3D" + bytes([4, len(pl)]) + pl
    wf = 1 | (6 if OTA["placeholder"] else 0)     # remembered; joined with it + a build with the placeholders
    pl += struct.pack("<3BBBh", *WIFI_FW, wf, OTA["state"], OTA["code"])
    if _vt(FW["ver"]) < (1, 9, 8):
        return b"SM3D" + bytes([5, len(pl)]) + pl
    age = 65535 if not MODR["at"] else min(65535, int(now - MODR["at"]))     # version 6 (1.9.8): the restart report
    back = 0 if (not MODR["at"] or now < MODR["chip_back"]) else max(1, min(255, int((MODR["chip_back"] - MODR["at"]) * 10)))
    if not MODR["at"]: tl = 0
    elif now >= MODR["wifi_at"]: tl = 1 | (1 << 4)
    else: tl = 0
    pl += struct.pack("<BHBB", min(255, USBP["resets"]), age, back, tl)
    return b"SM3D" + bytes([6, len(pl)]) + pl


def ota_frame():
    """1.9.2 "SM3U": firmware update state."""
    fl = (1 if OTA["progress"] else 0) | 2
    pl = struct.pack("<BhIIBBBB", OTA["state"], OTA["code"], OTA["done"], OTA["total"], fl, *WIFI_FW)
    pl += FW["ver"].encode()[:8].ljust(8, b"\0")
    return b"SM3U" + bytes([1, len(pl)]) + pl


def ota_set(**kw):
    OTA.update(kw)
    OTA["seq"] += 1


def ota_fail(code):
    ota_set(state=6, code=code, progress=False, blocked=False)


def lzss_decode_stream(data):
    """The WiFi module's LZSSDecoder (EI 11, EJ 4), all at once."""
    N, F = 2048, 17
    buf = bytearray(b" " * (N - F) + bytes(N + F))
    r, st, bb, bs, i0 = N - F, 0, 0, 0, 0
    out = bytearray()
    need = {0: 1, 1: 8, 2: 11, 3: 4}
    for byte in data:
        bb = (bb << 8) | byte; bs += 8
        while bs >= need[st]:
            n = need[st]; c = bb >> (bs - n); bb &= (1 << (bs - n)) - 1; bs -= n
            if st == 0: st = 1 if c else 2
            elif st == 1:
                out.append(c); buf[r] = c; r = (r + 1) & (N - 1); st = 0
            elif st == 2: i0 = c; st = 3
            else:
                for k in range(c + 2):
                    v = buf[(i0 + k) & (N - 1)]; out.append(v); buf[r] = v; r = (r + 1) & (N - 1)
                st = 0
    return bytes(out)


def ota_run():
    """[uGO]: what the firmware and its WiFi module do, in a thread."""
    time.sleep(0.3)                           # the brakes
    ota_set(state=2)
    blocking = WIFI_FW < (0, 5, 0)
    try:
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        resp = opener.open(OTA["url"], timeout=10)
    except urllib.error.HTTPError:
        ota_fail(-14); return
    except OSError:
        ota_fail(-6); return
    total = resp.headers.get("Content-Length")
    if total is None:
        ota_fail(-7); return
    total = int(total)
    ota_set(state=3, total=total, done=0, progress=not blocking, blocked=blocking)
    data = bytearray()
    while len(data) < total:
        chunk = resp.read(min(2048, total - len(data)))
        if not chunk:
            ota_fail(-12); return
        data += chunk
        if len(data) >= 12 and int.from_bytes(data[8:12], "little") != 0x23411002:
            ota_fail(-11); return
        if not blocking:
            OTA["done"] = len(data)
        time.sleep(0.04)                      # ~50 kB/s, so the progress shows
    OTA["done"] = len(data)
    if args.ota_fail == "crc":
        data[100] ^= 0x55
    ota_set(state=4, blocked=False)
    time.sleep(0.3)
    if (zlib.crc32(bytes(data[8:])) & 0xFFFFFFFF) != int.from_bytes(data[4:8], "little"):
        ota_fail(-10); return
    binary = lzss_decode_stream(bytes(data[20:]))
    if time.time() - usb["last"] < 3:         # SimHub sending over USB: not while programming
        ota_fail(-100); return
    ota_set(state=5)
    time.sleep(0.45)
    if args.ota_fail == "flash" or time.time() - usb["last"] < 3:
        ota_fail(-104 if args.ota_fail == "flash" else -100); return
    m = re.search(rb"SMC3_R4 v(\d+\.\d+(?:\.\d+)?(?:b\d+)?)", binary)
    new = m.group(1).decode() if m else "?"
    print(f"simboard: programming firmware {new} ({len(binary)} bytes)", flush=True)
    OFFLINE_UNTIL[0] = time.time() + 4.0      # programming; the board restarts
    with lock:
        for cn in list(clients):
            try: cn.close()
            except OSError: pass
        clients.clear()
    time.sleep(1.0)
    with lock:
        FW["ver"] = new
        OTA.update(state=0, code=0, done=0, total=0, progress=False, blocked=False,
                   placeholder=b"YourNetworkName" in binary)
        OTA["seq"] += 1
        for i, c in enumerate(C):             # the seat sank a little while the motors were off
            START[i] = P[potmap[i]].pot_x
        boot(cold=False)
        samples.clear()


def extras_frame():
    """1.9 "SM3X": the sensor's acceleration and gyro, after every telemetry burst once the page asked ([xe1])."""
    now = time.time()
    fresh = 3 if (SEAT.all and SEAT.out is not None and now - SEAT.acc_t < 0.5) else 0
    pl = struct.pack("<3h3hhHBB", *SEAT.acc, *SEAT.gyro, 2950, min(65000, SEAT.peak), fresh, min(255, SEAT.acc_n))
    SEAT.peak = 0; SEAT.acc_n = 0
    return b"SM3X" + bytes([1, len(pl)]) + pl


def sensor_state(now):
    v = board["sflags"] & 15
    if sensor_fresh(now): v |= 0x10
    if LINK.get("last_valid") and now - LINK["last_valid"] < 3: v |= 0x20
    if LINK.get("q"): v |= 0x40
    if args.fw >= 19 and SEAT.all and sensor_fresh(now): v |= 0x80
    return v


def handle_cmd(c, a, b, out, cl=None):
    global last_target_t, fshift, frate
    w = a * 256 + b
    with lock:
        usb["tcp"] += 1
        if c in "ABC":
            ch = C["ABC".index(c)]
            ch.set_target(w)
            if bp_fw(): bp_saw(ch.i, cl is None)   # (cl None: from SimHub's side of the USB port)
            if args.fw >= 14: last_target_t = time.time()
            board["last_pos"] = time.time()
        elif c == "w" and args.fw >= 19:
            VREG[0] = w - 65536 if w >= 32768 else w
        elif c == "~" and 1 <= a <= 40 and 1 <= b <= 40:
            FREQ[0], FREQ[1] = a, b
        elif c == "n" and args.fw221:                # 2.2.1: quiet hold on / off, level (0 = keep)
            QUIET[0] = 1 if a else 0
            if 1 <= b <= 3: QUIET[1] = b
        elif c == "k" and a == ord("O") and native_fw() and cl is not None:   # 2.0: who gets the USB connector
            n = b - ord("0") if ord("0") <= b <= ord("2") else b
            if n in (0, 1, 2):
                was_native = USBO["native"]
                USBO["native"] = (n == 1)
                if n < 2: USBO["saved"] = (n == 1)
                print(f"simboard [kO {n}]: USB connector -> {'main chip' if n == 1 else 'WiFi chip'}" + (" until reset" if n == 2 else ""), flush=True)
                USBP["on"] = False; USB_CL["extras"] = False   # (under handle_cmd's lock: not usb_page_end())
                if was_native != USBO["native"] and args.usb:
                    USBP["replug"] = time.time() + 0.3    # another port on the PC: the old one goes away, a new one appears
        elif c == "k" and a == ord("v") and fan_fw():  # 2.2.0b3: the Motion Shield's fan (the page only)
            if cl is not None and b < 32:
                fan_setting(b, VREG[0])
        elif c == "k" and a == ord("b") and bp_fw():   # 2.2.0b2: park on the board (the page only)
            if cl is not None:
                if b == ord("P"): bp_park(BPW_PAGE)
                elif b == ord("U"): bp_unpark(BPW_PAGE)
                elif b == ord("S"): bp_stop_here()
                elif b < 16: bp_setting(b, VREG[0])
        elif c == "k" and a == ord("G") and b != ord("=") and servo_fw() and cl is not None:   # 2.2 servo: home again
            if b in (1, ord("1")):
                servo_rehome()
        elif c == "k" and a == ord("D") and b != ord("=") and drv_fw() and not servo_fw() and cl is not None:   # 2.1.2b1: driver type
            n = b - ord("0") if b in (ord("0"), ord("1")) else b
            simhub = usb["last_tgt"] and time.time() - usb["last_tgt"] < 10.0
            if n in (0, 1) and not simhub and not (1 <= OTA["state"] <= 5) and all(ch.disabled for ch in C):
                DRV["type"] = n; eeprom[110], eeprom[111] = 0xD2, n
                print(f"simboard [kD {n}]: driver type {'PWM + direction' if n else 'IBT-2'}", flush=True)
        elif c == "k" and a == ord("Z") and reboot_fw() and cl is not None:   # 2.0: the page's reboot
            simhub = usb["last_tgt"] and time.time() - usb["last_tgt"] < 10.0
            if b == ord("R") and not simhub and not (1 <= OTA["state"] <= 5):
                REBOOT["at"] = time.time() + 0.15
                print("simboard [kZ R]: restarting", flush=True)
        elif c == "k" and a == ord("E") and args.fw >= 19:
            if _vt(FW["ver"]) >= (1, 9, 7) and b in (1, ord("1")) and (cl is not None) and not (native_fw() and USBO["native"]):   # 1.9.7: the page only; 2.0: not on the native port
                module_restart(cl is USB_CL)
        elif c == "k" and args.fw >= 19:
            v = VREG[0]
            if b == ord("="):
                if 64 <= a < 68:
                    if 0 <= v <= 900: TILT4[a - 64] = v
                elif a in (80, 81):
                    if -9000 <= v <= 9000:
                        board["lv_r" if a == 80 else "lv_p"] = v; save_board()
                elif a in (83, 84, 86) and servo_fw():
                    servo_setting(a, v)
                elif a == 82 and soft_fw():
                    if 0 <= v <= 1000:
                        SOFT["rate"] = v; eeprom[105] = 0xB5; eeprom[106:108] = struct.pack(">h", v)
                elif (a >> 4) < 3:
                    ch, k = C[a >> 4], a & 15
                    if k == 0 and -300 <= v <= 300: ch.trim = v
                    elif k == 1 and 0 <= v <= 1023: ch.tlo = v
                    elif k == 2 and 0 <= v <= 1023: ch.thi = v
                    elif k == 3 and 0 <= v <= 1023: ch.elo = v
                    elif k == 4 and 0 <= v <= 1023: ch.ehi = v
                    lo, hi = ch.window(); ch.target = max(lo, min(hi, ch.target))
            elif (a, b) == (ord("S"), ord("V")): save_seat()
            elif (a, b) == (ord("R"), ord("L")): load_seat()
            elif (a, b) == (ord("C"), ord("L")): clear_seat()
            elif a == ord("H"): HOLD[0] = time.time() + b * 0.1
            elif a == ord("P") and park_fw(): park_set(b & 7)
        elif c == "x" and a == ord("e") and args.fw >= 19 and cl is not None:
            cl["extras"] = b in (1, ord("1"))
            EXTRAS_ANY[0] = cl["extras"]
        elif c == "l" and args.fw >= 18:
            if a <= 2: board["view"], board["lflags"] = a, b; save_board()
        elif c == "i" and args.fw >= 18:
            now = time.time()
            if a < 16:
                board["sflags"] = a
                if b != 255 or args.fw < 19:
                    board["tilt"] = min(b, 60)
                    if args.fw >= 19:
                        TILT4[:] = [board["tilt"] * 10] * 4
                        if eeprom[66] == 0xB9: save_seat()
                save_board()
            elif a == ord("L") and sensor_fresh(now):
                board["lv_r"], board["lv_p"] = int(SEAT.out[0] * 100), int(SEAT.out[1] * 100); save_board()
            elif a == ord("C"):
                board["lv_r"] = board["lv_p"] = 0; save_board()
            elif a == ord("S") and args.imu:
                L = LINK
                if L.get("q"):
                    pass
                elif imu_fix() and not L.get("locked_since"):
                    L["setup_state"] = 2               # 2.1.1: only to a sensor the board is receiving
                else:                                  # sent at the board's rate now; heard only at the sensor's
                    code = ((b & 0x0F) or 9) if b else 9
                    rsw = 0x0E if (b & 0x40) else 0x08 # [iS 0] (1.8): angles only
                    q = [(0x69, 0xB588), (0x02, rsw), (0x03, code), (0x00, 0), (0x69, 0xB588), (0x04, 6), (0x00, 0)]
                    sw = len(q)
                    q += ([(0x69, 0xB588), (0x02, rsw), (0x03, code), (0x00, 0)] if imu_fix() else [(0x69, 0xB588), (0x00, 0)])
                    L.update(q=q, pos=0, switch_at=sw, cmd_last=now, setup_state=1)
            elif a == ord("R"):
                board["scan_until"] = now + 30.0
        elif c in "DEF": C["DEF".index(c)].kp = w
        elif c in "GHI": ch = C["GHI".index(c)]; ch.ki = w; ch.update_ilim()
        elif c in "JKL": C["JKL".index(c)].kd = w
        elif c in "MNO": C["MNO".index(c)].ks = max(1, w)
        elif c in "PQR": ch = C["PQR".index(c)]; ch.pwmmin, ch.pwmmax = a, b
        elif c in "STU":
            ch = C["STU".index(c)]; ch.cut, ch.clip = a, b
            lo, hi = ch.window(); ch.target = max(lo, min(hi, ch.target))
        elif c in "VWX": ch = C["VWX".index(c)]; ch.dz, ch.pwmrev = a, b
        elif c == "d" and a == ord("i") and args.fw >= 15:
            if b == ord("s"):
                for ch in C: ch.disabled, ch.reason = True, 2
                if servo_fw(): SERVO["want"] = 0; SERVO["v"][:] = [0, 0, 0]
            elif ord("1") <= b <= ord("3"):
                C[b - ord("1")].disabled, C[b - ord("1")].reason = True, 2
                if servo_fw(): SERVO["want"] &= ~(1 << (b - ord("1"))); SERVO["v"][b - ord("1")] = 0
        elif c == "f" and args.fw >= 16:
            fshift, frate = min(a, 8), b * 100
        elif c == "u" and ota_fw() and cl is not None and not cl.get("usb"):   # 1.9.2: firmware update (WiFi only)
            v = VREG[0] & 0xFFFF
            if b == ord("="):
                if a == ord("P"): OTA["port"] = v
                elif a == ord("T"): OTA["token"] = v
                elif a == ord("I"): OTA["ip"][0] = v
                elif a == ord("J"): OTA["ip"][1] = v
            elif (a, b) == (ord("O"), ord("K")) and not (1 <= OTA["state"] <= 5):
                ota_set(state=0, code=0, done=0, total=0)
            elif (a, b) == (ord("G"), ord("O")) and not (1 <= OTA["state"] <= 5):
                OTA.update(code=0, done=0, total=0, progress=False)
                hi, lo = OTA["ip"]
                ip = f"{hi >> 8}.{hi & 255}.{lo >> 8}.{lo & 255}" if (hi or lo) else cl.get("peer", "")
                if not OTA["port"] or not ip:
                    ota_fail(-102)
                elif time.time() - usb["last"] < 3:
                    ota_fail(-100)
                elif WIFI_FW < (0, 4, 0):
                    ota_fail(-101)
                else:
                    OTA["url"] = f"http://{ip}:{OTA['port']}/ota/{OTA['token']:04x}.ota"
                    for ch in C: ch.disabled, ch.reason = True, 5
                    ota_set(state=1)
                    threading.Thread(target=ota_run, daemon=True).start()
        elif c == "z" and a == ord("e"):          # simulator only: [ze 1] press / [ze 0] release the emergency stop
            SERVO["estop_in"] = b in (1, ord("1"))
        elif c == "z" and a == ord("s"):          # simulator only: fake SimHub on/off ([zs2]: a still position)
            SIMHUB[0] = (b == ord("1")) or (b == ord("2"))
            SIMHUB_STILL[0] = (b == ord("2"))
        elif c == "z" and a == ord("b"):          # simulator only: [zb 1] press / [zb 0] release the park button (D8)
            BP["pin_low"] = b in (1, ord("1"))
        elif c == "z" and a == ord("v"):          # simulator only: [zv n] the air around the board, [zv 200+n] the board
            if b >= 200: FAN["t_board"] = float(b - 200)
            else: FAN["ambient"] = float(b)
        elif c == "z" and a == ord("n"):          # simulator only: [zn n] the temperature sensor 0 fine, 1 open, 2 shorted
            FAN["ntc"] = b if b < 3 else b - ord("0")
        elif c == "z" and a == ord("f"):          # simulator only: [zf n] the fan 0 PWM, 1 stuck, 2 3-pin, 3 2-pin
            FAN["kind"] = b if b < 4 else b - ord("0")
        elif c == "z" and a == ord("t"):          # simulator only: [zt b] motor b>>4 (1-3), (b & 15) - 8 teeth of its pot belt
            mi, n = (b >> 4) - 1, (b & 15) - 8
            if 0 <= mi < 3:
                POT_OFF[mi] += n * args.tooth
                print(f"simboard [zt]: motor {mi + 1} pot belt {n:+d} tooth/teeth -> offset {POT_OFF[mi]:+.0f}", flush=True)
        elif c == "s" and a == ord("a") and b == ord("v"):
            save_eeprom()
            if args.fw >= 19: save_seat()
        elif c == "e" and a == ord("n") and 1 <= OTA["state"] <= 5:
            pass                                  # 1.9.2: not during a firmware update
        elif c == "e" and a == ord("n") and bp_fw() and BP["state"] == BP_PARKED and (b == ord("a") or ord("1") <= b <= ord("3")):
            bp_unpark(BPW_ENABLE)                 # 2.2.0b2: parked by the board - rise evenly
        elif c == "e" and a == ord("n") and bp_fw() and BP["state"] != BP_RUN:
            pass                                  # on the way down / up: the board finishes first
        elif c == "e" and a == ord("n"):
            if b == ord("a"):
                for ch in C: enable(ch)
            elif ord("1") <= b <= ord("3"): enable(C[b - ord("1")])
            board["grace"] = time.time() + 1.5
        elif c == "r" and a == ord("d"):
            k = chr(b)
            if k in "DEF": out.append(replyw(k, C["DEF".index(k)].kp))
            elif k in "GHI": out.append(replyw(k, C["GHI".index(k)].ki))
            elif k in "JKL": out.append(replyw(k, C["JKL".index(k)].kd))
            elif k in "MNO": out.append(replyw(k, C["MNO".index(k)].ks))
            elif k in "PQR": ch = C["PQR".index(k)]; out.append(reply2(k, ch.pwmmin, ch.pwmmax))
            elif k in "STU": ch = C["STU".index(k)]; out.append(reply2(k, ch.cut, ch.clip))
            elif k in "VWX": ch = C["VWX".index(k)]; out.append(reply2(k, ch.dz, ch.pwmrev))
            elif k == "Y": out.append(reply2("Y", 16 + sum((1 << i) for i, ch in enumerate(C) if ch.disabled), 0))
            elif k == "~": out.append(reply2("~", FREQ[0], FREQ[1]))
            elif k == "n" and args.fw221: out.append(reply2("n", 0 if servo_fw() else QUIET[0], QUIET[1]))
            elif k == "q" and servo_fw(): out.append(reply2("q", servo_state_byte(), SERVO["fault"] | (SERVO["want"] << 3)))
            elif k == "p" and servo_fw(): out.append(replyw("p", SERVO["travel"]))
            elif k == "g" and servo_fw(): out.append(replyw("g", SERVO["accel"]))
            elif k == "h" and servo_fw(): out.append(reply2("h", SERVO["flags"], servo_inputs()))
            elif k == "$": out.append(replyw("$", 70))
            elif k == "!" and args.fw >= 14:
                out.append(reply2("!", build_flags(), fwnum()))
            elif k == "l" and args.fw >= 18: out.append(reply2("l", board["view"], board["lflags"]))
            elif k == "i" and args.fw >= 18: out.append(reply2("i", sensor_state(time.time()), tilt_deg()))
            elif k == "f" and args.fw >= 16: out.append(reply2("f", fshift, frate // 100))
            elif k == "d" and args.fw >= 17: out.append(diag_frame())
            elif k == "j" and imu_fix() and cl is not None: out.append(imu_info_frame())   # 2.1.1 (the page only)
            elif k == "u" and ota_fw(): out.append(ota_frame())
            elif k == "k" and bp_fw() and cl is not None: out.append(bp_frame())   # 2.2.0b2 (the page only)
            elif k == "v" and fan_fw() and cl is not None: out.append(fan_frame())  # 2.2.0b3 (the page only)


def client(conn):
    if time.time() < OFFLINE_UNTIL[0]:        # being programmed: nobody answers
        conn.close()
        return
    try:
        peer = conn.getpeername()[0]
    except OSError:
        peer = ""
    conn.setblocking(False)
    if first_client[0] is None:
        first_client[0] = time.time()
    with lock:
        clients.append(conn)
    buf = b""; last_send = time.time()
    cl = {"extras": False, "peer": peer}
    ota_seq, ota_last = OTA["seq"], 0.0
    while True:
        time.sleep(0.02)
        if conn not in clients:
            return
        if time.time() < STALL["until"]:          # --stalls: the loop is blocked - nothing read, nothing sent
            continue
        if USBP["on"]:                            # 1.9.5 USB page mode: no WiFi calls at all
            continue
        try:
            d = conn.recv(4096)
            if d == b"": return
            buf += d
        except BlockingIOError:
            pass
        except OSError:
            return
        out = []
        while len(buf) >= 5:
            if buf[0:1] == b"[" and buf[4:5] == b"]":
                handle_cmd(chr(buf[1]), buf[2], buf[3], out, cl); buf = buf[5:]
            else:
                buf = buf[1:]
        if OTA["blocked"]:                        # WiFi module 0.4.x: the board's loop waits for the download
            out = []
            time.sleep(0.05)
            continue
        if ota_fw() and (OTA["seq"] != ota_seq or (1 <= OTA["state"] <= 5 and time.time() - ota_last >= 0.25)):
            ota_seq, ota_last = OTA["seq"], time.time()
            out.append(ota_frame())
        if time.time() - last_send >= 0.05:
            last_send = time.time()
            with lock:
                batch = samples[-5:]; samples.clear()
            if batch:
                out.append(b"SM3T" + bytes([1, len(batch)]) + b"".join(batch))
                if cl["extras"]:
                    with lock:
                        out.append(extras_frame())
        try:
            for o in out: conn.sendall(o)
        except OSError:
            return


USB_CL = {"extras": False, "peer": "", "usb": True}


def usb_write(data):
    fd = USBP["fd"]
    if fd is None or not data or args.usb_mute or USBP["stalled"]:
        return
    view = memoryview(data)
    end = time.time() + 0.5
    while view and time.time() < end:
        try:
            n = os.write(fd, view)
            view = view[n:]
        except BlockingIOError:
            select.select([], [fd], [], 0.02)
        except OSError:
            return


def usb_cmd(c, a, b, out):
    """One SMC3 command over the USB port: SimHub's, or (1.9.5, after [kU1]) the page's."""
    global last_target_t
    now = time.time()
    if c == "k" and a == ord("U"):
        if args.usb_lose_ku and b not in (0, ord("0")):
            with lock:
                usb["bad"] += 5                   # --usb-lose-ku: it arrived damaged, as 1.9.5 could lose bytes
            return
        if not usbpage_fw():
            with lock:
                usb["ok"] += 1; usb["last"] = now; last_target_t = now
            return                                # 1.9.4: an unknown seat command - nothing happens
        if b in (0, ord("0")):
            if USBP["on"]:
                usb_page_end()
            return
        if 1 <= OTA["state"] <= 5:
            return                                # not during a firmware update
        USBP["ka"] = now
        if not USBP["on"]:
            with lock:
                USBP["on"] = True
                USBP["starts"] += 1
                USB_CL["extras"] = False
                for cn in list(clients):          # the page left WiFi for the cable
                    try: cn.close()
                    except OSError: pass
                clients.clear()
        return
    if USBP["on"]:                                # the page's command, as over WiFi
        if c == "r" and a == ord("d") and b == ord("u") and USBP.get("rdu_dropped", 0) < args.usb_drop_rdu:
            USBP["rdu_dropped"] = USBP.get("rdu_dropped", 0) + 1
            return                                # --usb-drop-rdu: this answer gets lost
        handle_cmd(c, a, b, out, USB_CL)
        return
    with lock:                                    # SimHub / SMC3Utils
        usb["ok"] += 1; usb["last"] = now
        last_target_t = now                       # any USB command keeps full power
        if c in "ABC":
            usb["tgt"] += 1; usb["last_tgt"] = now
            board["last_pos"] = now
            if args.fw >= 19 and now < HOLD[0]:
                usb["held"] = usb.get("held", 0) + 1
                return
            C["ABC".index(c)].set_target(a * 256 + b)
            if bp_fw(): bp_saw("ABC".index(c), True)
            return
    if c == "r" and a == ord("d") and b in (ord("d"), ord("u")):
        return                                    # the diagnostics and update frames are the page's only
    if c in "xu":
        return
    handle_cmd(c, a, b, out, None)
    with lock:
        usb["tcp"] -= 1                           # (handle_cmd counted it as the page's)


MODR = {"at": 0.0, "usb": False, "chip_back": 0.0, "wifi_at": 0.0}   # 1.9.8: how the last chip restart goes


def module_restart(via_usb):
    """[kE1]: the USB/WiFi chip restarts - WiFi clients drop, the USB port goes away and comes back 2 s later (as after
    a replug), which also clears a --usb-stall. At most once per 15 s.
    1.9.7: nobody answers on WiFi for 4 s (--fw197-stuck: never again, and the cable stays silent too).
    1.9.8: the chip answers the board again 5 s later; WiFi rejoins 2 s after that when the request came over WiFi,
    and when it came over the cable only once the page has left the cable again (or 25 s later) - the board
    reports all this in its [rdd] frame."""
    if USBP["resets"] and time.time() - USBP.get("reset_at", 0) < 15:
        return
    USBP["resets"] += 1
    USBP["reset_at"] = time.time()
    now = time.time()
    print("simboard [kE1]: USB/WiFi chip restarting" + (" (asked over USB)" if via_usb else ""), flush=True)
    if args.fw197_stuck:
        OFFLINE_UNTIL[0] = now + 1e9
        USBP["stuck"] = True
    elif _vt(FW["ver"]) >= (1, 9, 8):
        MODR.update(at=now, usb=via_usb, chip_back=now + 5.0, wifi_at=(now + 27.0) if via_usb else (now + 7.0))
        OFFLINE_UNTIL[0] = MODR["wifi_at"]
    else:
        OFFLINE_UNTIL[0] = now + 4.0
    for cn in list(clients):
        try: cn.close()
        except OSError: pass
    clients.clear()
    USBP["replug"] = time.time() + 0.3            # the USB loop re-enumerates the port


def usb_page_end():
    with lock:
        was_on = USBP["on"]
        USBP["on"] = False
        USB_CL["extras"] = False
        if was_on and MODR["at"] and MODR["usb"] and time.time() < MODR["wifi_at"]:   # 1.9.8: the page left the cable - rejoin now
            MODR["wifi_at"] = max(time.time() + 2.5, MODR["chip_back"] + 2.0)
            MODR["usb"] = False
            OFFLINE_UNTIL[0] = MODR["wifi_at"]


def usb_plug():
    """The board's USB port appears (a new pseudo-terminal, linked at --usb)."""
    import tty
    master, slave = os.openpty()
    tty.setraw(slave)                             # no echo, no line editing - as a real serial port
    os.set_blocking(master, False)
    USBP["fd"] = master
    name = os.ttyname(slave)
    try:
        os.unlink(args.usb)
    except OSError:
        pass
    os.symlink(name, args.usb)
    print("simboard USB port", args.usb, "->", name, flush=True)
    return master, slave


def usb_port():
    """--usb: the board's USB serial port (a pseudo-terminal)."""
    master, slave = usb_plug()
    unplug = [float(x) for x in args.usb_unplug.split(",")] if args.usb_unplug else None
    first_on = None
    stall_from = 0                                # --usb-stall arms once page mode starts (again, after a restart)
    buf = b""
    last_send = time.time()
    booting_until = None
    while True:
        if unplug and USBP["starts"] and first_on is None:
            first_on = time.time()
        if unplug and first_on is not None and time.time() - first_on >= unplug[0]:
            print("simboard USB cable pulled", flush=True)   # --usb-unplug: the port goes away (reads on it fail)
            USBP["fd"] = None
            usb_page_end()
            for fd in (master, slave):
                try: os.close(fd)
                except OSError: pass
            try: os.unlink(args.usb)
            except OSError: pass
            time.sleep(unplug[1])
            unplug = None
            buf = b""
            master, slave = usb_plug()
            print("simboard USB cable back", flush=True)
            continue
        if args.usb_stall and USBP["starts"] > stall_from and first_on is None:
            first_on = time.time()
        if native_fw() and USBO["native"]:
            USBP["stalled"] = False                 # 2.0: the main chip's own port doesn't stall
        elif args.usb_stall_now and not USBP["stalled"] and not USBP.get("stalled_once"):
            USBP["stalled"] = True; USBP["stalled_once"] = True   # --usb-stall-now: stalled from the start (once)
            print("simboard USB output stalled (from the start)", flush=True)
        if args.usb_stall and first_on is not None and not USBP["stalled"] and time.time() - first_on >= args.usb_stall and not (native_fw() and USBO["native"]):
            USBP["stalled"] = True                # --usb-stall: from now on nothing the board sends reaches the PC
            print("simboard USB output stalled", flush=True)
        if USBP["replug"] and time.time() >= USBP["replug"]:
            USBP["replug"] = 0.0                  # [kE1]: the port goes away for 2 s and comes back, stall cleared
            USBP["fd"] = None
            with lock:                            # (page mode ends with the restart - not "the page left the cable")
                USBP["on"] = False
                USB_CL["extras"] = False
            for fd in (master, slave):
                try: os.close(fd)
                except OSError: pass
            try: os.unlink(args.usb)
            except OSError: pass
            time.sleep(2.0)
            buf = b""
            USBP["stalled"] = bool(USBP.get("stuck"))   # (--fw197-stuck: the board stays silent on the cable too)
            first_on = None
            stall_from = USBP["starts"]           # (the next page mode gets its --usb-stall seconds again)
            master, slave = usb_plug()
            print("simboard USB port back after the chip restart (or on the other chip)", flush=True)
            continue
        r, _, _ = select.select([master], [], [], 0.01)
        if r:
            try:
                d = os.read(master, 4096)
            except (BlockingIOError, OSError):
                d = b""
            if d and args.usb_reset and booting_until is None:   # --usb-reset: the port opening restarts the board
                booting_until = time.time() + args.usb_reset
                with lock:
                    boot(cold=False)
                    samples.clear()
                    for cn in list(clients):
                        try: cn.close()
                        except OSError: pass
                    clients.clear()
                usb_write(b"SMC3_R4 v" + FW["ver"].encode() + b" WiFi connected, IP 127.0.0.1 SMC3CAPS:ota1\r\n")
            if booting_until and time.time() < booting_until:
                continue                          # still in setup(): nothing is read
            buf += d
        out = []
        while len(buf) >= 5:
            if buf[0:1] == b"[" and buf[4:5] == b"]":
                usb_cmd(chr(buf[1]), buf[2], buf[3], out); buf = buf[5:]
            else:
                with lock:
                    usb["bad"] += 1
                buf = buf[1:]
        now = time.time()
        if USBP["on"] and now - USBP["ka"] > 5.0:  # no [kU1] for 5 s: page mode ends
            usb_page_end()
        if USBP["on"] and now - last_send >= 0.05:
            last_send = now
            with lock:
                batch = samples[-5:]; samples.clear()
            if batch:
                out.append(b"SM3T" + bytes([1, len(batch)]) + b"".join(batch))
                if USB_CL["extras"]:
                    with lock:
                        out.append(extras_frame())
        for o in out:
            usb_write(o)


boot(cold=True)
threading.Thread(target=sim_loop, daemon=True).start()
if args.usb:
    threading.Thread(target=usb_port, daemon=True).start()
threading.Thread(target=fake_simhub, daemon=True).start()
threading.Thread(target=stall_maker, daemon=True).start()
srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind((args.bind, args.port)); srv.listen(4)
print("simboard on", args.bind, args.port, vars(args), flush=True)
while True:
    cn, _ = srv.accept()
    threading.Thread(target=client, args=(cn,), daemon=True).start()
