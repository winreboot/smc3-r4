# Firmware

## SMC3_R4: Arduino UNO R4 WiFi

`SMC3_R4/SMC3_R4.ino` is a port and extension of SMC3 v0.70 (RufusDufus, xsimulator.net). It keeps the same
protocol, EEPROM layout and pins, so SimHub, SimTools, FlyPT Mover and SMC3Utils see an ordinary SMC3. `[ver]`
still answers 70.

What the R4 hardware adds:

- **4 kHz PID loop in a timer interrupt**, so it keeps running while WiFi or USB is busy.
- **14-bit pot readings**. Positions carry 4 extra fractional bits on the usual 0–1023 scale, so every SMC3Utils
  number keeps its meaning.
- **25 kHz PWM at full timer resolution** (about 1900 steps instead of 256). It's quiet and gives fine control
  near zero.
- **Target smoothing and max speed**: a low-pass filter and an optional speed limit on SimHub's steps. Both are
  settings since 1.6.
- **A fixed PID**: a real integrator with anti-windup, and a filtered derivative taken on the measured position.
- **LED matrix**: the IP address at power-up, then live motor bars (or a seat horizon with the motion sensor), an
  oscilloscope trace or (2.1) a little game while idle, and problems scrolled in words: `ERROR E3 MOTOR 3 CUTOFF`.
- **Motion sensor (optional)**: a WitMotion WT901C on Serial1 gives the seat's real angles, tilt limits for each
  direction, gyro and acceleration for the page's 3D view, and the seat's own movement for auto-tune and
  diagnostics. It is switched on and set up from the page, with no recompiling.
- **Seat set-up** (1.9, made by the page's Seat setup): a level trim per motor, so SimHub's centre is the level seat
  (and the seat goes level at power-up), travel limits and end stops for each motor and each direction, and the
  tilt limits. Saved on the board, so they work whatever drives it.
- **Soft start** (1.9.1): at power-up and after Enable Motors each motor creeps from wherever it is to its
  position (60 counts/s by default, set in the page) instead of jumping there - a seat that rode down while the rig
  was off comes back gently.
- **Firmware update over WiFi** (1.9.2): the page serves the new firmware and the board's WiFi module downloads,
  checks and installs it - the same route as a USB upload. The motors are switched off first; the new firmware
  starts with the soft start.
- **WiFi memory** (1.9.2): the board remembers the WiFi name and password it last joined with, so a build with the
  placeholders (or an old password) still connects.
- **WiFi telemetry** at 100 samples a second to `smc3_scope`, plus live tuning and diagnostics. See
  [docs/PROTOCOL.md](../docs/PROTOCOL.md).
- **Its own USB port** (2.0): the board's USB switch gives the connector to the main chip, so SimHub and the page talk
  to it directly - no WiFi chip in between, so none of its USB stall and no lost bytes. It is a new COM port on the PC,
  once. The page's Settings, USB cable can give the connector back to the WiFi chip, for good or
  until the next reset.
- **Park mode** (2.1.1): while the page parks the seat it may take the motors past their travel limits, Clip window
  and end stops - anywhere inside the SMC3 cutoff - and switch them off there. It lasts only while the page keeps
  refreshing it.
- **Back from wherever a motor rests** (2.1.1): a motor that rests past its end stop with the motors off creeps back
  when switched on (also with the soft start off), with up to PWMrev's drive while it lags - a heavy corner gets back
  up. The board also keeps the motion sensor all the time while it is switched on, and reports its link to the page's
  Motion sensor check.
- **Park on the board** (2.2.0): the board parks the seat itself - every motor gliding to its park position, all
  arriving together, then the motors off - when SimHub sends no motion for a time you choose (off unless set), from a
  **park button** on D8 (to GND; press again to rise) with its light on D12, or when the page asks. It rises evenly
  as soon as SimHub moves again. Set up in the page's Park position card; the settings live on the board.
- **Coming back from the end stops with a noisy pot** (2.2.0): a motor switched on at, past or just inside (24 counts)
  its end stop creeps back with the end stop held off until it has stayed 16 counts inside for 0.25 s.
- **The motor driver type is a setting** (2.2.0): IBT-2 / BTS7960 or PWM + direction, chosen in the page's Settings,
  Motor drivers - no rebuilding with `MODE1`.
- **The servo build** (2.2.0): `SMC3_R4_Servo/SMC3_R4_Servo.ino` is the same sketch with `SERVO_STEPDIR 1`, for
  ball-screw actuators with AC servo drives (pulse + direction, three per board): homing at the bottom or on
  switches, an emergency-stop contact on A3, no pots or PID. Set up in the page's Settings, Servo actuators. It
  hasn't run on servo actuators yet - first runs with the actuators off the rig.
- **Fan control for the Motion Shield** (2.2.0), a controller board in the works: the shield's 4-pin fan run from
  the board's temperature (modes and the curve set in the page's Settings, Fan). A board without the shield never
  talks on A4 / A5.
- **Quiet hold** (2.2.1): DC motors that ring and scrape while the seat stands still. Once a motor's target has
  stood still for 0.2 s the hold gets a two-edge dead zone, PWMmin fades in and the drive is smoothed; when the
  target moves, the motor drives as always. On (Medium) as it comes; the page's Settings, Quiet hold: Off / Soft /
  Medium / Strong.

### Flashing

1. In the Arduino IDE, use Boards Manager to install **Arduino UNO R4 Boards**, then select **Arduino UNO R4 WiFi**.
2. Open `SMC3_R4/SMC3_R4.ino` (servo actuators: `SMC3_R4_Servo/SMC3_R4_Servo.ino`) and set **`WIFI_SSID`** and
   **`WIFI_PASS`** (2.4 GHz only).
3. Upload. The address scrolls across the matrix at power-up.

**Uploading again once 2.0 runs.** 2.0 has the USB connector on the main chip, and the IDE uploads through the WiFi
chip. Before an upload: in the page, Settings, USB cable, press **WiFi chip until the next reset** - or press the
board's RESET twice, about a second apart (slower than the bootloader's own double-tap). The board's first COM port
comes back; upload on it as always, and the new firmware takes its own port again. Updates from the page (below) need
none of this. To keep the connector on the WiFi chip for good, press **WiFi chip (classic)** on the same card, or
build with `#define USB_OWNER 0` (a saved setting wins).

### Updating from the page (1.9.2 and later)

Once the board runs 1.9.3 or later (1.9.2 didn't compile in the Arduino IDE), later firmware can be installed over WiFi:

1. Open the new sketch and choose **Sketch, Export Compiled Binary**. `WIFI_SSID` / `WIFI_PASS` may stay as
   placeholders - the board uses the details it remembers.
2. In the page, Settings, **Firmware update**: choose the `.bin` from the sketch's `build/arduino.renesas_uno.unor4wifi`
   folder and press Install, with the seat empty and SimHub's motion output paused.

The page converts the `.bin` into the UNO R4 WiFi's `.ota` format and serves it. The board switches the motors off;
its WiFi module downloads the file into its own storage, checks it (magic number, CRC) and programs the board through
its bootloader. The board restarts with the new firmware and the page checks the version.

- It needs the WiFi module's own firmware **0.4.0 or newer**; 0.5.0 or newer also reports progress. Update it once
  with the Arduino IDE, Tools, Firmware Updater.
- It is refused while anything is sent over USB in the last 3 s (SimHub, SMC3Utils): the WiFi module programs the
  board over that same serial link (2.0: SimHub uses the main chip's own port, but the rule stays - nothing may drive
  the rig while it updates).
- If the download or the check fails, the old firmware keeps running and the matrix scrolls
  `ERROR E7 UPDATE FAILED` until the page clears it. If programming itself fails half-way, the board waits in its
  bootloader (its LED pulses): press reset, or upload over USB.
- The sketch includes `OTAUpdate.h`, which comes with the UNO R4 boards package (1.0.5 or newer; 1.3.0 or newer for
  the progress). Nothing to install.

### Options (top of the sketch)

| Option | Default | What it does |
|---|---|---|
| `MODE2` / `MODE1` | `MODE2` | `MODE2` = IBT-2 / BTS7960 bridges. `MODE1` = a bridge with PWM and two direction inputs. Since 2.2.0 only the starting value: the page's Settings, Motor drivers changes it. |
| `SERVO_STEPDIR` | 0 | 2.2.0: 1 = the servo build (pulse + direction for servo drives); `SMC3_R4_Servo.ino` is the sketch with it set. |
| `FAN_CTRL` | 1 | 2.2.0: run the Motion Shield's fan when the shield is there (found at power-up). 0 leaves A4 / A5 alone always. |
| `REVERSE_MOTOR1` | off | Mirrors motor 1, as in the original. |
| `DEFAULT_TIMER1_KHZ`, `DEFAULT_TIMER2_KHZ` | 25 | PWM frequency for motors 1+2 and for motor 3. SMC3Utils and the page can change it. |
| `TARGET_SMOOTH_SHIFT` | 6 (16 ms) | Default target smoothing: 4 = 4 ms … 8 = 64 ms, 0 = off. It's a setting since 1.6. |
| `TARGET_MAX_RATE` | 0 (off) | Default max speed in counts per second. It's a setting since 1.6. |
| `D_FILTER_SHIFT` | 3 | Low-pass filter on the derivative term. |
| `POT_FILTER`, `POT_HOLD_MS` | 1, 10 | 1.9.4: a pot reading more than 16 counts from the last good one is a glitch; the last good one stands in for up to 10 ms (40 readings at 4 kHz, fewer with SMC3Utils' PID divider). 0 = off, as 1.9.3. The glitch counter counts raw readings either way. |
| `LED_MATRIX`, `LED_FPS` | 1, 20 | Use the matrix; refresh rate. |
| `LED_DEFAULT_VIEW`, `LED_DEFAULT_FLAGS` | 0, 3 | What a board that was never set shows: motor bars, idle trace on, address every minute. The page's Settings change it. |
| `LED_IDLE_AFTER_MS`, `LED_HORIZON_DEG` | 20000, 10 | When the idle trace starts; how many degrees move the seat horizon to the edge. |
| `IMU_PORT` | 1 | Listen for a WT901C on Serial1 (D0 RX, D1 TX). 0 leaves D0/D1 free. |
| `ENABLE_WIFI` | 1 | 0 = no networking: a plain, faster SMC3. |
| `WIFI_SSID`, `WIFI_PASS`, `WIFI_HOSTNAME` | placeholders, `smc3-r4` | Your network. |
| `TELEMETRY_PORT` | 4210 | TCP port the page connects to. |
| `USB_OWNER` | 1 | 2.0: who has the USB connector on a board that has never been told (EEPROM 108-109 unset): 1 = the main chip's own port, 0 = the WiFi chip, as before 2.0. The page's Settings, USB cable sets it on the board. |
| `WIFI_STATIC_IP` + `WIFI_IP`… | 0 | Use a fixed address instead of DHCP. |

### LED matrix

One thing at a time, readable from across the room. The previews are rendered from the firmware's own drawing
code.

| | |
|---|---|
| <img src="../docs/img/matrix-boot.gif" width="250" alt="Boot"> | **Power-up:** "R4" while WiFi connects, then the IP address scrolls. It repeats every minute while the page isn't connected (Settings can turn that off). |
| <img src="../docs/img/matrix-bars.gif" width="250" alt="Motor bars"> | **Motor bars** (default): each motor's position, live. The two columns of a bar differ by half a pixel between steps. A dot **blinks where a motor should be** when it falls well behind - here motor 2 gets stuck for a moment. |
| <img src="../docs/img/matrix-horizon.gif" width="250" alt="Seat horizon"> | **Seat horizon** (motion sensor): the edge moves up with the seat's front and tilts with its roll. Without sensor data it shows the motor bars. |
| <img src="../docs/img/matrix-idle.gif" width="250" alt="Idle trace"> | **Idle:** after 20 s without position commands, the motor-bars view becomes a slow oscilloscope trace. |
| <img src="../docs/img/matrix-snake_v2.1.gif" width="250" alt="Snake"> | **Or a game while idle** (2.1): ping pong, brick breaker, missile defense, snake or meteor dodge - or a different one each time, 45 s each. They play themselves, one step per matrix frame, and stop the moment a position arrives. Chosen in the page (Settings, LED matrix, While idle), saved in LedFlags bits 2-4. |
| <img src="../docs/img/matrix-motor-off.gif" width="250" alt="Motor off"> | **A motor switched off on purpose** (Disable Motors, or not in use) is a dash at the bottom - not an error. |
| <img src="../docs/img/matrix-error-cutoff.gif" width="250" alt="Cutoff error"> | **Problems scroll in words**, again and again while they last, with a moment of the view in between. A motor stopped by its cutoff blinks full height. |
| <img src="../docs/img/matrix-error-tilt.gif" width="250" alt="Tilt limit"> | **Tilt limit** (motion sensor): the seat pitched past the limit, every motor stopped, `ERROR E4 TILT LIMIT`. |
| <img src="../docs/img/matrix-error-wifi.gif" width="250" alt="No WiFi"> | **No WiFi**: `ERROR E9 NO WIFI` every few seconds; the motor bars carry on in between, because SimHub over USB still works. |

| Code | Scrolls | Meaning |
|---|---|---|
| E1, E2, E3 | `ERROR E1 MOTOR 1 CUTOFF` | That motor's pot went past its safety cutoff or one of its end stops (1.9); the motor is off until Enable Motors. |
| E4 | `ERROR E4 TILT LIMIT` | The motion sensor saw the seat tilt past a tilt limit; every motor stopped. |
| E5 | `ERROR E5 NO SENSOR` | The sensor is switched on, but nothing arrives from it. |
| E9 | `ERROR E9 NO WIFI` | Can't join the network, or WiFi dropped (retries every 30 s while SimHub is idle). |
| E8 | `ERROR E8 NO IP ADDRESS` | Joined, but the router hasn't given an address yet. |
| E0 | `ERROR E0 WIFI MODULE` | The WiFi chip doesn't answer. |

The page's Help section says what to do for each. E0, E8 and E9 only affect the page: SimHub over USB keeps working.

### Motion sensor (WT901C)

<img src="../docs/img/sensor-wiring.png" width="900" alt="Sensor wiring: WT901C-232, DB9 plug with screw terminals, MAX3232 module, UNO R4 WiFi">

The **-232** version of the WT901C talks at RS-232 levels (its TX idles at about −5 to −9 V): it goes through a
MAX3232 module, never straight to D0/D1. Sensor TX (yellow) → the module's RS-232 RX, its TTL TX → **D0**; **D1** →
the module's TTL RX, its RS-232 TX → sensor RX (green); sensor and module from **5V** / **GND**. With a DB9 module,
a DB9 plug with screw terminals takes the sensor's wires: yellow to pin 3, green to pin 2, black to pin 5. D0/D1 are
not the USB port on the R4, so SimHub and uploading are unaffected.

The board tries the usual baud rates until the sensor answers, levels and turns the angles the way the page's
settings say, and sends them with every telemetry sample. With **Use the sensor** ticked in the page, a silent
sensor scrolls `ERROR E5 NO SENSOR`, and the **tilt limits** work: three readings in a row past one stop every
motor. The check pauses for 1.5 s after Enable Motors, so the seat can come back first.

**Set up the sensor** in the page sends the WitMotion set-up through D1: unlock, output angles + gyro +
acceleration (1.9; angles only with 1.8), 100 Hz, 115200 baud, save. It leaves the factory at 10 Hz, 9600 baud. If
SimHub also reads the sensor, wire only TX and GND to the MAX3232 and set it up in WitMotion's PC software instead.

The sensor and matrix settings live on the board (EEPROM 56-65) and are saved as soon as they change, separately
from the SMC3 tuning. The seat set-up (EEPROM 66-104) is saved by Seat setup, and by `[sav]`.

### Seat set-up (1.9)

Made by the page's **Seat setup** and stored on the board:

- **Level trim** per motor: added to every position command, so SimHub's 512 is the level seat. At power-up the
  seat goes there when the motors are enabled - creeping, with the soft start (1.9.1).
- **Travel limits** per motor, low and high separately: no position command goes past them (with the SMC3 Clip,
  the tighter wins).
- **End stops** per motor: the motor switches off (E1-E3) if its pot gets past one anyway (with the SMC3 Max limit,
  the tighter wins).
- **Tilt limits** per direction (motion sensor): roll right, roll left, front up, front down.

While Seat setup moves the seat, the board ignores SimHub's position commands (`[kH n]`, refreshed by the page; it
lapses by itself after 3 s if the page goes away). The commands are in [docs/PROTOCOL.md](../docs/PROTOCOL.md).

### Versions

| Version | Change |
|---|---|
| 2.2.2 | **WiFi after a reset**: on a warm start (RESET button, upload, Restart) with the USB connector on the main chip, the board restarts its WiFi chip before joining, so it starts clean as at power-up; the address scrolls 10 to 15 s after the reset. |
| 2.2.1 | **Quiet hold** (`[n on level]`, `[rdn]`, EEPROM 212-214): while a motor's target stands still (within 2 counts for 0.2 s) a two-edge dead zone, PWMmin fading in and a smoothed drive take the ringing out of the hold; gone within one control tick when the target moves. On, medium, by default; off = 2.2.0's hold. Not in the servo build. |
| 2.2.0 | The release of 2.2.0b1-b4. **Park on the board** (`[kb n]`, `[kbP]` `[kbU]` `[kbS]`, `[rdk]` "SM3K", EEPROM 230-243): on its own when SimHub sends no motion (10 s - 60 min, off unless set; with it on the board starts parked at power-up), from a park button on D8 and its light on D12, or from the page; it rises evenly when SimHub moves; diagnostics reason 9 for a motor the board parked. **Coming back from the end stops**: the creep-back exemption also for a motor switched on less than 24 counts inside an end stop, and it ends after 0.25 s 16 counts inside (not at the first such reading). **The motor driver type as a setting** (`[kD n]`, EEPROM 110-111). **The servo build** (`SERVO_STEPDIR 1`: pulses from a 40 kHz interrupt, homing, `[kG1]`, `[rdq]` `[rdp]` `[rdg]` `[rdh]`, EEPROM 220-225). **The Motion Shield's fan** (EMC2301 and the board's NTC on I2C, `[kv n]`, `[rdv]` "SM3V", EEPROM 250-265). `FW_CAPS` `drvsel1`, `boardpark1`, `fan1` (servo build `servo1`). Protocol for SimHub and SMC3Utils unchanged. |
| 2.1.1 | Park mode (`[kP m]`): the page may take motors past their travel limits, Clip and end stops to park the seat. A motor resting past its end stop creeps back when switched on (also with the soft start off), with up to PWMrev's drive while it lags. The board keeps the motion sensor while Use the sensor is ticked and reports its link (`[rdj]`, "SM3I"). |
| 2.1 | Games on the LED matrix while idle (ping pong, brick breaker, missile defense, snake, meteor dodge). |
| 2.0 | **The USB connector is the main chip's** (tested as 2.0b1): the board's USB switch is set at boot and the core's own USB serial port (TinyUSB CDC, `SerialUSB`) is used, so SimHub and the page no longer go through the WiFi chip's bridge - its USB stall, the lost bytes and the chip restarts are out of the path. A new COM port ("UNO R4 WiFi"); the baud rate is ignored. USB writes never block when nothing reads the port. `[kO n]` (the page only): 0 WiFi chip (saved), 1 main chip (saved), 2 WiFi chip until the next reset; two RESET presses within 3 s do the same as 2. EEPROM 108-109; build flags bit 6 (main chip now) and bit 7 (saved). **`[kZ R]`** (tested as 2.0b2): the page's Restart button - motors off, then a reset as with the RESET button. `[kE1]` and `[kZ R]` are refused while SimHub sends positions (the last one less than 10 s ago); `[kE1]` also on the main chip's port. Includes 1.9.7 and 1.9.8. `FW_CAPS` `nativeusb1`, `reboot1`. Protocol for SimHub and SMC3Utils and every saved setting unchanged. |
| 1.9.8 | Test build, in 2.0: the WiFi chip restart of 1.9.7 left the board off WiFi until RESET - the main chip kept its old link to the chip and the WiFiS3 library's "begun" state, so it never redid the start-up handshake and every `WiFi.begin()` blocked for 15 s and failed. Now the link is closed and the handshake redone before WiFi; after a request over USB WiFi waits up to 25 s for the cable. `[rdd]` frame version 6 reports how the last restart went. `FW_CAPS` `modreset2`. |
| 1.9.7 | Test build, in 2.0: `[kE1]` (the page only) restarts the board's WiFi/USB chip, which clears its USB stall (the output dies after minutes of streaming; only re-enumerating clears it). At most once per 15 s. `FW_CAPS` `modreset1`. |
| 1.9.6 | No more lost bytes on the USB port. The RA4M1's USB serial port (SCI9) and the motion sensor's (SCI2) have no receive FIFO: one byte waits while the next comes in (20 µs at 500000 baud), and the 4 kHz PID interrupt (priority 6, up to ~100 µs with its three `analogRead()`s) kept the core's receive interrupt (priority 12) waiting longer - now and then one of SimHub's position frames was lost, and the page's commands over the USB cable often enough that page mode dropped out. Their receive and receive-error interrupts now have priority 4. Nothing else changed. |
| 1.9.5 | USB page mode, for calibration with SimHub closed: `[kU1]` over USB (repeated every second by the page; `[kU0]` or 5 s without it ends it) sends the telemetry, `[rdd]` and `[rdu]` over USB instead of WiFi, treats USB position commands as the page's (never held by `[kH]`, not counted as SimHub's) and makes no WiFi call at all meanwhile - the WiFi module's round-trips are what held the loop up now and then. Diagnostics flags bit 4; `FW_CAPS` `usbpage1`. SimHub on USB is unchanged; protocol, EEPROM and settings otherwise as in 1.9.4. `loop()` reads the clock again after parsing USB commands (a command stamped a millisecond after the loop's start made the comms timeout wrap for one pass). |
| 1.9.4 | Pot glitch filter: a reading more than 16 counts from the last good one (no motor moves that far in 1/4 ms) is held back for up to 10 ms, so the PID no longer kicks the motor at every glitch. A change that lasts longer goes through, so a broken pot still trips the cutoff, at most 10 ms later. Diagnostics still counts every raw glitch; build flag bit 5 (`[rd!]`, diagnostics frame) says the filter is in. Protocol, EEPROM and settings as in 1.9.3. For the hardware side see the README's Pot noise filter. |
| 1.9.3 | Compiles in the Arduino IDE: 1.9.2 stopped with "sorry, unimplemented: string literal in function template signature" (the boards package's GCC 7). Same features. |
| 1.9.2 | Firmware update over WiFi from the page (`[u..]`, `[rdu]`, "SM3U"; uses the board's WiFi module and `OTAUpdate.h` from the boards package). The board remembers the WiFi name and password it last joined with (EEPROM 112-210). `[rdd]` frame version 5. Matrix: `ERROR E7 UPDATE FAILED`. |
| 1.9.1 | Soft start: after power-up and Enable Motors each motor creeps to its position instead of jumping (`[k 82 '=']` sets the speed, EEPROM 105-107); a seat that rode down past an end stop may come back, PWMrev stays off and the tilt limit waits meanwhile. `[rdd]` frame version 4. |
| 1.9 | Seat set-up: level trim, travel limits and end stops per motor and direction, tilt limits per direction (`[w..]`, `[k..]`, EEPROM 66-104). The page can hold SimHub off while it moves the seat (`[kH n]`). The sensor's gyro and acceleration are read and sent to the page (`[xe1]`, "SM3X"); `[iS..]` can ask for them. `[rdd]` frame version 3. |
| 1.8.1 | Compiles in the Arduino IDE (1.8 didn't). Same features. |
| 1.8 | LED matrix redone (motor bars, seat horizon, idle trace, problems in words). WT901C sensor at run time: `[i..]` on/off, mounting, level, tilt limit, set to 100 Hz; `[l..]` matrix view. `[rdd]` frame version 2 adds the sensor and matrix state. |
| 1.7 | `[rdd]` diagnostics frame (reset cause, USB counters, glitch counts, why motors are off, EEPROM copy). `[rd!]` reports the build options. |
| 1.6 | Smoothing and max speed are settings (`[f a b]`, `[rdf]`) saved to EEPROM. |
| 1.5 | `[dis]` and `[di1]`–`[di3]` software stop. |
| 1.4 | Position commands over WiFi count as "alive", so tests from the page run at full power. `[rd!]` reports the version. |
| 1.3 | First R4 release. |

## SMC3_smooth: Arduino UNO R3

`SMC3_smooth/SMC3_smooth.ino` is the original SMC3 v0.70 for the UNO R3 with:

- target smoothing;
- a working I and D term;
- a few bug fixes.

It's for anyone staying on an R3, and doesn't talk to the page. The changes are listed at the top of the file.
