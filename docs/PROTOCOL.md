# Protocol

## Commands (USB and WiFi)

Every command is 5 bytes, `[`, three bytes, `]`, the same as SMC3 v0.70. `xx` is a 16-bit big-endian value; `xy`
are two separate bytes. The same commands work over USB (SimHub, SMC3Utils) and over the WiFi TCP connection
(smc3_scope).

| Command | Meaning |
|---|---|
| `[Axx]` `[Bxx]` `[Cxx]` | Target position of motor 1/2/3 (0–1023) |
| `[Dxx]` `[Exx]` `[Fxx]` | Kp ×100 for motor 1/2/3 |
| `[Gxx]` `[Hxx]` `[Ixx]` | Ki ×100 |
| `[Jxx]` `[Kxx]` `[Lxx]` | Kd ×100 |
| `[Mxx]` `[Nxx]` `[Oxx]` | Ks (derivative sample spacing) |
| `[Pxy]` `[Qxy]` `[Rxy]` | PWMmin x, PWMmax y (0–255) |
| `[Sxy]` `[Txy]` `[Uxy]` | Cutoff limit x and input clip y (the max side is 1023 − value) |
| `[Vxy]` `[Wxy]` `[Xxy]` | Dead zone x and PWM reverse duty y |
| `[Zx?]` | PID loop divider (Fpid/x) |
| `[~xy]` | PWM kHz for motors 1+2 (x) and motor 3 (y) |
| `[rdx]` | Read a value: `A`–`C` position, `a`–`c` status + PWM, `D`–`X` parameters, `Y` status, `Z` loop count, `~` PWM frequencies |
| `[mo0]`–`[mo3]` | Monitor mode (SMC3Utils) |
| `[ena]` `[en1]`–`[en3]` | Enable motors |
| `[sav]` | Save to EEPROM |
| `[ver]` | Version (answers 70) |

### Added by SMC3_R4

| Command | Since | Meaning |
|---|---|---|
| `[rd$]` | 1.3 | Worst control-interrupt time in µs since the last read |
| `[rd!]` | 1.4 | Build flags (bit0 REVERSE_MOTOR1; since 1.7 also bit1 MODE2, bit2 IMU, bit3 LED matrix, bit4 static IP; since 1.9.4 bit5 pot glitch filter; since 2.0 bit6 the main chip has the USB connector now, bit7 that is the saved setting) and firmware number (17 = 1.7, 20 = 2.0, 21 = 2.1) |
| `[dis]` `[di1]`–`[di3]` | 1.5 | Disable all motors or one (brake, stay off until enabled) |
| `[fab]` / `[rdf]` | 1.6 | Smoothing shift a (0–8, time constant 2^a / 4 ms at Fpid/1) and max speed b × 100 counts/s (0 = off) / read them |
| `[rdd]` | 1.7 | Diagnostics frame (below). WiFi only. Version 2 since 1.8. |
| `[lvf]` / `[rdl]` | 1.8 | LED matrix view v (0 motor bars, 1 seat horizon, 2 quiet) and flags f (bit0 idle view on, bit1 address every minute; 2.1: bits 2-4 what plays while idle - 0 the trace, 1 ping pong, 2 brick breaker, 3 missile defense, 4 snake, 5 meteor dodge, 6 a different one each time) / read them. Saved at once. 2.1: `[lvf]` with bit0 set shows the chosen one at once, for 15 s or until a position command comes (not while SimHub sends positions). Older firmware keeps bits 2-4 and shows the trace. |
| `[ift]` / `[rdi]` | 1.8 | Motion sensor flags f (bit0 on, bit1 swap roll/pitch, bit2 invert roll, bit3 invert pitch) and tilt limit t degrees (0 = off), saved at once / read: state (bits 0-3 as set, bit4 angles arriving, bit5 sensor found, bit6 setting up) and tilt limit. |
| `[iL?]` `[iC?]` | 1.8 | Level now (the current angles count as 0°/0°) / clear the level. |
| `[iSr]` | 1.8 | Set the sensor up through D1: angles only, rate code r (0 = 100 Hz), 115200 baud, saved in the sensor. 1.9: r = WitMotion rate code in bits 0-3 (0x09 = 100 Hz), bit6 set = angles + gyro + acceleration (0x49). |
| `[iR?]` | 1.8 | Look for the sensor again (try the baud rates for 30 s). |
| `[ift]` | 1.9 | As in 1.8, but t = 255 leaves the tilt limits alone (t ≤ 60 sets all four directions to t). `[rdi]` answers the tightest of the four, whole degrees; state bit7 = gyro + acceleration arriving. |
| `[whl]` | 1.9 | Value register = h × 256 + l, signed, for the next `[k f =]`. |
| `[kf=]` | 1.9 | Seat set-up field f = value register. f = 16 × motor (0-2) + 0 level trim (counts, −300…300), 1 travel low, 2 travel high, 3 end stop low, 4 end stop high (pot counts 0-1023); f = 64 + d: tilt limit × 10 for d = 0 roll + (right side down), 1 roll −, 2 pitch + (front up), 3 pitch − (0 = none); f = 80 / 81: the sensor's level roll / pitch (raw × 100, saved at once); f = 82 (1.9.1): soft-start speed in counts/s, 0 = off (saved at once in EEPROM 105-107). |
| `[kSV]` `[kRL]` `[kCL]` | 1.9 | Save the seat set-up (EEPROM 66-104; `[sav]` saves it too) / reload the saved one / clear it (no trim, no travel limits or end stops; tilt limits stay) until saved or restarted. |
| `[kHn]` | 1.9 | The page holds the seat for n × 100 ms: position commands from USB (SimHub) are counted but ignored meanwhile. n = 0 gives the seat back at once. Seat setup refreshes it every second, and so does page 2.4 while you move the motors from the page (a motor card's knob, Return to center). |
| `[kU1]` `[kU0]` | 1.9.5 | USB only: USB page mode on for the next 5 s (the page repeats it twice a second since 2.8.3, every second before) / off now - see [USB page mode](#usb-page-mode-firmware-195). Any non-zero byte (1 or '1') switches it on. Ignored during a firmware update. |
| `[xe1]` `[xe0]` | 1.9 | The page only (WiFi, or USB in page mode): send an "SM3X" frame (the sensor's acceleration and gyro) after every telemetry burst / stop. Off for every new connection. |
| `[uP=]` `[uT=]` `[uI=]` `[uJ=]` | 1.9.2 | WiFi only. Firmware update: the value register is the page's web port / the file's number / the page's address bytes 1-2 / 3-4 (0 = the address the page connects from). The board fetches `http://<address>:<port>/ota/<number as 4 hex digits>.ota`. |
| `[uGO]` `[uOK]` | 1.9.2 | WiFi only. Start the firmware update (below) / clear a finished or failed one. |
| `[rdu]` | 1.9.2 | The page only (WiFi; 1.9.5 also USB in page mode). One "SM3U" frame (below): the update's state and this firmware's version text. |
| `[kE1]` | 1.9.7 | The page only (WiFi, or USB in page mode): restart the board's WiFi/USB chip (the ESP32-S3), which clears its USB stall - see [The board's own USB port](#the-boards-own-usb-port-firmware-20). At most once per 15 s. 2.0: refused while SimHub is sending positions (the last one less than 10 s ago) and on the main chip's own USB port. Any of 1 or '1'. |
| `[kOn]` | 2.0 | The page only: who has the USB connector. n = 0 the WiFi chip (saved), 1 the main chip (saved), 2 the WiFi chip until the next reset (for an Arduino IDE upload). Bytes 0-2 or '0'-'2'. USB page mode ends at once; the PC sees the port go away and another one come. |
| `[kZR]` | 2.0 | The page only: restart the board, as its RESET button does - the motors are switched off first and the page's connection closed. Refused while SimHub is sending positions (the last one less than 10 s ago) and during a firmware update. |
| `[kPm]` | 2.1.1 | Park mode for the motors in m (bits 0-2; 0 = off) for the next 3 s - the page repeats it every second while it parks the seat or sets the park position, and it lapses 3 s after the last one. Those motors' limits become the SMC3 cutoff, 8 counts in from it: they may go past their Clip window, travel limits and end stops. SMC3's PWMrev push back into the Clip window is left out for them and the tilt limits wait (1.5 s after it ends). The diagnostics frame's seat flags say when it is on (bit 5). |
| `[rdj]` | 2.1.1 | The page only (WiFi, or USB in page mode): one "SM3I" frame (below) - the motion sensor link as the board sees it. |
| `[n a b]` | 2.2.1 | Quiet hold, saved at once (EEPROM 212-214): a = 0 off, 1 on; b = level 1 soft, 2 medium, 3 strong (0 = keep the level). It calms the hold only while a motor's target has stood still (within 2 counts) for 0.2 s: a two-edge dead zone (in at the dead zone or 1 count, out b counts further, on the position averaged over 4 ms), PWMmin fading in over 2b counts, the drive low-passed (640 / 210 / 90 Hz). The servo build stores it and does nothing with it. |
| `[rdn]` | 2.2.1 | Read quiet hold: `[n a b]` - on (the servo build: 0), level. |
| `[kDn]` | 2.2.0 | The page only, with all three motors switched off, not while SimHub sends positions or during an update: the motor driver type. n = 0 IBT-2 / BTS7960 (RPWM on D2 / D4 / D6, LPWM on D9 / D10 / D11, R_EN + L_EN on D3 / D5 / D7 - what `MODE2` builds), 1 PWM + direction (DIR or INA on D2 / D4 / D6, PWM on D9 / D10 / D11, INB on D3 / D5 / D7 - what `MODE1` builds). Saved at once (EEPROM 110-111); a board never told runs what it was built for. `[rd!]` bit1 says which type runs. |
| `[kf=]` f = 83, 84, 86 | 2.2.0 (servo build) | Servo settings, saved at once: 83 = pulses for the full 0-1023 travel, 84 = acceleration in 1000 pulses/s², 86 = flags (bit0 home switches on A0-A2, bit1 servo-on active LOW, bits 2-4 reverse motor 1-3, bit5 emergency-stop contact on A3). |
| `[kG1]` | 2.2.0 (servo build) | The page only, with every motor off and SimHub quiet: release the servos and home again. |
| `[rdq]` `[rdp]` `[rdg]` `[rdh]` | 2.2.0 (servo build) | Read the homing state (bit7 = emergency stop pressed) / the travel in pulses / the acceleration / the flags and inputs (bits 0-2 home switches open, bit3 emergency-stop input open). |
| `[w v][kbn]` | 2.2.0 | The page only: a park-on-the-board setting, saved at once (EEPROM 230-243). n = 0-2 park position of motor 1-3 (pot counts), 3 speed (counts/s, 10-300), 4 park on its own after v seconds without motion (0 = off, up to 3600), 5 flags (bit0 park button on D8, bit1 its light on D12), 6 motors in use (bits 0-2). |
| `[kbP]` `[kbU]` `[kbS]` | 2.2.0 | The page only: park now (every motor in use glides to its park position, all arriving together, then off), unpark (on where it is, then up evenly to SimHub's position or the centre), stop on the way (off where the seat is). Park and unpark run in park mode (as `[kPm]`). |
| `[rdk]` | 2.2.0 | The page only: one "SM3K" frame (below) - what the board's park is doing. |
| `[w v][kvn]` | 2.2.0 | The page only: a fan setting for the Motion Shield, saved at once (EEPROM 250-265). n = 0 mode (0 Quiet, 1 Smart, 2 My curve, 3 Fixed, 4 Full), 1 fixed %, 2 lowest running %, 3 hot limit (°C), 4 Smart's speed at full motor work (%), 5-9 curve temperatures (°C), 10-14 curve speeds (%); 16 try speed v % for 8 s (not saved), 17 look for the fan chip again. |
| `[rdv]` | 2.2.0 | The page only: one "SM3V" frame (below) - the Motion Shield's fan. |

### Seat set-up (firmware 1.9)

* **Level trim:** every position command (`[A]` `[B]` `[C]`, from USB or WiFi) gets the motor's trim added before
  anything else, so SimHub's centre (512) is the level seat. At power-up the target is 512 + trim, so the seat goes
  level when the motors are enabled. The trim moves where the target lands, not the SMC3 scale: SMC3Utils, the
  cutoff and the clip still work in pot counts.
* **Travel limits** (per motor, low and high separately): position commands are clipped to them, together with the
  SMC3 Clip (the tighter wins). PWMrev still works at the SMC3 Clip only.
* **End stops** (per motor, low and high): the motor switches off (reason "safety cutoff", E1-E3 on the matrix) if
  its pot gets past one - together with the SMC3 Max limit, the tighter wins.
* **Tilt limits** (per direction): every motor stops (E4) if the seat tilts further.

A value that makes no sense (a window narrower than 8 counts) falls back to SMC3's own. The telemetry's target is
the target in force (after trim and limits), in pot counts.

Over WiFi, position commands count as "host alive" (since 1.4), so tests from the page run at full power. Reading
telemetry alone doesn't.

### USB page mode (firmware 1.9.5)

Firmware 1.9.6: the USB port's receive interrupt comes before the PID interrupt - 1.9.5 lost bytes in a burst now and then (the port has no receive FIFO), often enough that page mode could drop out. Same protocol.

For calibration with SimHub closed the page can talk to the board over the USB cable instead of WiFi - the WiFi
module's round-trips block the board's loop now and then (a second or more), which delays the page's commands and
its telemetry. `[kU1]` over USB switches the USB port to page mode for 5 s; the page repeats it twice a second (2.8.3; every second before), and
`[kU0]` (or 5 s without `[kU1]`) ends it. While it is on:

* the telemetry ("SM3T", and "SM3X" after `[xe1]`) goes out over USB instead of WiFi, at the same rate, and `[rdd]`
  and `[rdu]` answer over USB;
* USB position commands are the page's: never held back by `[kH]`, not counted as SimHub's in the diagnostics frame,
  and - as over WiFi - only position commands keep the rig at full power (`[kU1]` alone doesn't);
* the board makes **no WiFi call at all**: it doesn't serve the TCP port, doesn't check the link, and the diagnostics
  frame repeats the last RSSI it read. A WiFi connection that was open is closed when page mode starts. Firmware
  updates (`[u…]`) stay WiFi only, and `[kU1]` is ignored while one runs.

Without `[kU1]` nothing changes: SimHub and SMC3Utils on USB work as before. The diagnostics frame's flags (version 3
block) get bit4 = page mode on; `FW_CAPS` in the .bin says `usbpage1`. The USB port runs at 500000 baud (as SimHub
opens it).

### The board's own USB port (firmware 2.0)

On the UNO R4 WiFi the USB connector normally goes to the WiFi chip (ESP32-S3), which bridges it to the main chip's
UART at the host's baud rate. The board has a USB switch that the main chip controls (the core sets it for its HID
libraries). Firmware 2.0 takes the connector at boot (`__USBStart()`, the core's TinyUSB CDC port `SerialUSB`): a
new COM port on the PC, product "UNO R4 WiFi", the same vendor id. The baud rate is ignored. The protocol on it is
the same as on the WiFi chip's port: SMC3 for SimHub and SMC3Utils, `[kU1]` page mode for the page.

- Every USB write goes through one function that never blocks when nobody reads the port: it writes what fits,
  waits at most 10 ms for room, and doesn't wait again until room has been seen.
- **The owner** is saved in EEPROM 108-109 (below); `[kO n]` changes it. Without the block the main chip has it.
- **Two RESET presses within 3 s** (slower than the bootloader's own double-tap) give the WiFi chip the connector
  until the next reset, as `[kO 2]` does: a mark in the battery-backed registers (VBTBKR) survives a reset but not a
  power-up. The mark is cleared 3 s after boot, and by `[kZR]` before it restarts the board.
- `[rd!]` and the diagnostics frame's build flags: bit6 = the main chip has the connector now, bit7 = the saved
  setting says so.
- On the main chip's port there is no WiFi chip in the USB path, so `[kE1]` is refused there.

On the WiFi chip's port (`[kO 0]`, or firmware 1.9.7 and 1.9.8), `[kE1]` restarts the WiFi chip: it sends `+RESET`
over the module link, closes its side of the link and clears the WiFiS3 library's "begun" state; after 5 s it redoes
the start-up handshake (`+SOFTRESETWIFI`, 1.5 s at most, every 2 s until the chip answers) and only then calls
`WiFi.begin()`. When the request came over USB, WiFi waits up to 25 s so the cable link can come back first (page
mode makes no WiFi calls). The diagnostics frame (version 6) reports how the last restart went.

### The USB bridge (page 2.8)

The page usually runs somewhere else (a NAS), so a small bridge on the PC with the cable links the two. It opens the
board's COM port at 500000 baud and connects **out** to the page's web port:

```
POST /usb/link HTTP/1.1
X-SMC3: 1
X-SMC3-Bridge: <random id for this run>
X-SMC3-Computer: <PC name>      X-SMC3-Port: COM5      X-SMC3-Bridge-Version: ps-2.8 | py-2.8
Content-Length: 0
```

The page answers `200` and from then on the connection carries the board's bytes both ways, unchanged (TCP_NODELAY on
both ends). The page sends `[kU1]` over it twice a second (every second before 2.8.3). Other answers, as plain text with the reason: `409` wait and
try again (auto-tune, the full check, Seat setup or a firmware update is running, or another bridge is linked), `403`
the page is set to WiFi only (2.8.1: the bridge then waits), `410` the page won't take this bridge again (the board
can't do page mode - older than 1.9.5 - or didn't answer; 2.8 also after Back to WiFi). When the link ends the bridge sends `[kU0]` to the board
and links again after 3 s (so a page restart doesn't end it); the page goes back to WiFi by itself. As the page sends
`[kU1]` at least every second, a bridge that hears nothing from it for 10 s (6 s before 2.8.2) takes the link for dead and links again.

Page 2.8.2:
- **The bridge checks the board first.** Right after it opens the port the bridge sends `[rd!]` and sends the result
  with the link request: `X-SMC3-Probe: ok <firmware number> | bytes <n> | none`.
- **A pulled cable.** When the cable comes out mid-link, the bridge closes the network link and the port. It then
  tries to open the port again every 2 s and asks the page meanwhile, so it lets go when the switch goes back to WiFi.
- **The page out of reach.** While the bridge holds the port without a link (the page unreachable, or `409`) it asks
  the page too, and it lets go after a minute without an answer.
- **A link that ends because the bridge went quiet.** The bridge is cut off, with no close: the page keeps `want` for
  70 s instead of 6 s, so the bridge links again when it can reach the page.

Page 2.8.1: when a link ends the bridge asks the page `POST /usb/standby` (same headers, JSON body `{"msg": "why the port
can't be opened, or empty"}`), answer `{"want": bool, "allowed": bool, "stop": null | "reason"}`. While `want` is false
it closes the port and asks again every second; when the header's switch asks for the cable (`POST /usb/want
{"on": true}`, which answers `need_bridge` when no bridge has asked in the last 4 s) it opens the port and links. `stop`
ends the bridge with that reason. A bridge started by hand links at once; with `standby` it starts waiting.

The Windows bridge is a PowerShell script the page serves at `/usb-bridge.ps1` with its own address filled in
(`?dl=1` to download it); the page file itself is the bridge on any OS with `--usb-bridge PORT --page URL`.

### The browser's own link (page 2.9)

In browsers with Web Serial the page opens the port itself and pumps its bytes to the page server over a WebSocket,
which takes it as a bridge:

```
GET /usb/browser?id=<random id>&port=<label>&computer=<name>&probe=ok 20 | bytes <n> | none
Upgrade: websocket     Origin: <the page itself>
```

Binary frames carry the board's bytes both ways, unchanged; either side ends the link by closing, and the server's
close reason says why. The same rules as for `POST /usb/link` decide whether it may link (`POST /usb/browser/check`
asks first, with the same fields as JSON). The page's own requests also have `POST /usb/chip-restart` (the browser's
probe got nothing back: the board restarts its WiFi chip, `[kE1]`, when it can), `POST /usb/owner {"mode": 0 | 1 | 2}`
(`[kO n]`) and `POST /board/reboot` (`[kZR]`; refused while auto-tune, Seat setup or the full check runs, or SimHub
drives). Browsers allow Web Serial only on a secure page (https or localhost).

## Telemetry (WiFi, TCP port 4210 - or USB in page mode, firmware 1.9.5)

The board pushes frames to the connected client. Everything is little-endian.

```
'S' 'M' '3' 'T'  uint8 version (1)  uint8 sampleCount   then sampleCount × 38-byte samples:
  uint32 millis
  3 × { int16 target (0-1023), int16 goal (Q4 = 1/16 count), int16 feedback (Q4), int16 pid (Q4, signed, before PWMmin) }
  uint8 status (Fpid divider × 16 + bit per disabled motor)   uint8 powerScale (7 normal, 9 low power)
  int16 roll×100  int16 pitch×100  int16 yaw×100   uint16 worst ISR µs
```

Roll and pitch are the seat's angles from the motion sensor, levelled and turned the way the sensor is mounted
(firmware 1.8). -32768 means no sensor data; firmware 1.7 and older send 0.

After `[xe1]` (firmware 1.9) every burst is followed, in the same write, by:

```
'S' 'M' '3' 'X'  uint8 version (1)  uint8 length (18)
  int16 acceleration x, y, z (raw: / 32768 × 16 g)   int16 gyro x, y, z (raw: / 32768 × 2000 °/s)
  int16 temperature ×100   uint16 biggest |acceleration| − 1 g since the last burst (milli-g)
  uint8 flags (bit0 acceleration fresh, bit1 gyro fresh)   uint8 acceleration packets since the last burst
```

Samples are taken every 10 ms and sent in bursts of five every 50 ms. Replies to `[rd?]` come back on the same
connection as ordinary 5-byte SMC3 replies.

Firmware 1.9.2 sends, after `[rdu]`, whenever the update's state changes and four times a second while it runs:

```
'S' 'M' '3' 'U'  uint8 version (1)  uint8 length (23)
  uint8 state (0 idle, 1 stopping the motors, 2 starting, 3 downloading, 4 checking, 5 installing, 6 failed)
  int16 code (0, or why it stopped: -100 SimHub is sending over USB, -101 WiFi module firmware older than 0.4.0,
              -102 no address for the file, -103 the download stopped, -104 programming failed;
              otherwise the WiFi module's own code: -6 can't connect, -10 CRC, -11 wrong board, -12 download broke off ...)
  uint32 bytes downloaded   uint32 file size
  uint8 flags (bit0 the download reports progress, bit1 WiFi details remembered)
  uint8 WiFi module firmware major, minor, patch   char[8] this firmware's version ("1.9.2", zero-padded)
```

Firmware 2.1.1 answers `[rdj]` with the motion sensor link, for the page's Motion sensor check:

```
'S' 'M' '3' 'I'  uint8 version (1)  uint8 length (42)
  uint8 sensor state (as [rdi])   uint8 index of the baud rate being tried   uint32 that baud rate
  uint8 index it last found the sensor at (255 none)   uint8 number of baud rates it tries
  uint8 why it may look (bit0 the sensor is switched on, bit1 the first minute after power-up, bit2 the page asked)
  uint8 set-up (0 never, 1 sending, 2 refused - the sensor isn't received, 3 sent)
  uint16 angles/s   uint16 acceleration/s   uint16 gyro/s   uint32 good packets   uint16 bad checksums
  uint32 bytes received at any rate   uint16 times it lost the sensor   uint16 baud changes while looking
  uint16 packet types since the last [rdj] (bit n = type 0x50 + n)
  uint16 ms since the last good packet   uint16 ms since the last angles (65535 none)
  uint16 s since it found the sensor (65535 not found now)   uint32 uptime ms
```

## Diagnostics frame (`[rdd]`, firmware 1.7; over USB in page mode since 1.9.5)

```
'S' 'M' '3' 'D'  uint8 version (1)  uint8 payloadLength   payload:
  uint32 millis
  uint8 RSTSR0, RSTSR1, RSTSR2        reset-status registers as found at boot
  uint8 flags                          bit0: cold/warm-start flag usable; bits1-2: SMC3Utils monitor mode
  uint32 USB commands ok, USB position commands, USB bytes thrown away, WiFi commands ok
  uint16 ms since the last USB command, ms since the last USB position command   (65535 = longer/never)
  uint32 longest loop() pass in µs since the last [rdd]
  int8   WiFi RSSI dBm
  uint8  build flags, uint8 firmware number
  3 × { uint8 why off (0 on, 1 safety cutoff, 2 command, 3 not enabled since boot),
        uint16 cutoff trips, int16 pot at the last trip (-1 none),
        uint16 pot glitches (> 16 counts in one 1/4 ms cycle),
        uint16 biggest one-cycle pot change (Q4) since the last [rdd],
        uint16 lowest and highest pot reading (Q4) since the last [rdd] }
  uint8 n, then EEPROM bytes 0..n-1 (SMC3 layout, + 53-55 smoothing, + 56-65 sensor/matrix in 1.8; n = 72)
  version 2 (1.8) continues:
  uint8 sensor state ([rdi] byte 1)   uint8 tilt limit °   uint8 baud index   uint32 baud
  uint16 angle packets in the last second   uint32 good packets   uint16 bad checksums
  uint16 ms since the last angle packet (65535 = never/long)
  int16 raw roll, raw pitch, yaw (×100)   int16 level roll, level pitch (×100)   uint16 tilt-limit trips
  uint8 matrix view   uint8 matrix flags   uint8 error on the matrix (0-9, 255 = none)
  version 3 (1.9) continues:
  3 × { int16 level trim, travel low, travel high, end stop low, end stop high }
  int16 tilt limits ×10 (roll +, roll −, pitch +, pitch −)
  uint8 flags: bit0 the seat set-up running is the saved one, bit1 one is saved, bit2 "SM3X" frames on, bit3 the page holds the seat,
        bit4 USB page mode on (1.9.5), bit5 park mode on (2.1.1)
  uint32 SimHub position commands ignored while held   uint16 acceleration packets, gyro packets in the last second
  int16 raw acceleration x, y, z   int16 raw gyro x, y, z   int16 temperature ×100
  version 4 (1.9.1) continues:
  uint16 soft-start speed (counts/s, 0 = off)   uint8 motors still creeping to their position (bit n = motor n+1)
  version 5 (1.9.2) continues:
  uint8 WiFi module firmware major, minor, patch (0.0.0 = unknown)
  uint8 WiFi flags: bit0 a WiFi name/password is remembered, bit1 joined with the remembered ones, bit2 this build has
        the placeholders   uint8 update state (as in "SM3U")   int16 update code
  version 6 (1.9.8) continues:
  uint8 WiFi chip restarts ([kE1]) since boot   uint16 seconds since the last one (65535 = never)
  uint8 tenths of a second after it when the chip answered the handshake again (0 = not yet)
  uint8 WiFi tries since it (low nibble) and the last result (high nibble: 0 none yet, 1 joined, 2 failed,
        3 no module, 4 the chip doesn't answer)
```

The payload is 255 bytes from version 6 on - the frame's limit.

Why off: 4 = tilt limit (1.8), 5 = switched off for a firmware update (1.9.2).

### EEPROM 56-65 (firmware 1.8)

| Address | Content |
|---|---|
| 56 | 0xA6 = this block is valid |
| 57, 58 | Matrix view, matrix flags (2.1: bits 2-4 the idle animation) |
| 59, 60 | Sensor flags, tilt limit (degrees) |
| 61-62, 63-64 | Level offsets for roll and pitch, int16 ×100, big-endian |
| 65 | Baud-rate index that last worked (9600, 115200, 230400, 57600, 38400, 19200, 4800) |

They are written when the setting changes, not by `[sav]`, so the SMC3 tuning stays untouched.

### EEPROM 66-104 (firmware 1.9): seat set-up

| Address | Content |
|---|---|
| 66 | 0xB9 = this block is valid |
| 67 + 10 × motor | int16 level trim, travel low, travel high, end stop low, end stop high (big-endian) |
| 97-104 | int16 tilt limits ×10: roll +, roll −, pitch +, pitch − |

Written by `[kSV]` and `[sav]`. Without the block, the tilt limits come from 1.8's single limit (byte 60).

### EEPROM 105-107 (firmware 1.9.1): soft start

| Address | Content |
|---|---|
| 105 | 0xB5 = valid (otherwise the default, 60 counts/s) |
| 106-107 | int16 soft-start speed in counts/s, big-endian (0 = off) |

Written as soon as `[k 82 '=']` changes it.

### EEPROM 108-109 (firmware 2.0): the USB connector's owner

| Address | Content |
|---|---|
| 108 | 0xC4 = valid (otherwise the main chip has the connector) |
| 109 | 0 = the WiFi chip, 1 = the main chip |

Written by `[kO 0]` and `[kO 1]`; `[kO 2]` and the double RESET don't change it.

### EEPROM 110-111 (firmware 2.2.0): the motor driver type

| Address | Content |
|---|---|
| 110 | 0xD2 = valid (otherwise the type the sketch was built with) |
| 111 | 0 = IBT-2 / BTS7960, 1 = PWM + direction |

Written by `[kD n]`.

### EEPROM 112-210 (firmware 1.9.2): WiFi memory

| Address | Content |
|---|---|
| 112 | 0xC7 = valid |
| 113 | Length of the network name (1-32) |
| 114-145 | Network name |
| 146 | Length of the password (0-64) |
| 147-210 | Password |

Written after the board has joined the network with the name and password compiled into the sketch, if they differ
from what is stored. A build that has the placeholders (`YourNetworkName`), or whose details don't work, joins with
the stored ones. The diagnostics frame copies EEPROM 0-71 only, so the password never leaves the board.

### EEPROM 212-214 (firmware 2.2.1): quiet hold

| Address | Content |
|---|---|
| 212 | 0x9C = valid (otherwise on, medium) |
| 213 | 0 = off, 1 = on |
| 214 | Level: 1 soft, 2 medium, 3 strong |

Written by `[n a b]`.

### EEPROM 220-225 (servo build 2.2.0): servo settings

| Address | Content |
|---|---|
| 220 | 0xE5 = valid |
| 221-222 | Pulses for the full 0-1023 travel |
| 223-224 | Acceleration, 1000 pulses/s² |
| 225 | Flags (as `[k 86 =]`) |

### EEPROM 230-243 (firmware 2.2.0): park on the board

| Address | Content |
|---|---|
| 230 | 0xBA = valid |
| 231-236 | Park position of motor 1-3 (int16, pot counts) |
| 237-238 | Speed (counts/s) |
| 239-240 | Park on its own after this many seconds without motion (0 = off) |
| 241 | Flags: bit0 park button on D8, bit1 its light on D12 |
| 242 | Motors in use (bits 0-2) |
| 243 | Park positions set (bits 0-2) |

Written by `[kb n]`. With park on its own on, the board starts parked at power-up (DC build) and rises when SimHub
moves.

### EEPROM 250-265 (firmware 2.2.0): the Motion Shield's fan

| Address | Content |
|---|---|
| 250 | 0xF5 = valid |
| 251 | Mode |
| 252 | Fixed speed, % |
| 253 | Lowest running speed, % |
| 254 | Hot limit, °C |
| 255 | Smart's speed at full motor work, % |
| 256-260 | Curve temperatures, °C |
| 261-265 | Curve speeds, % |

Written by `[kv n]`. A board without the shield never talks on A4 / A5: it looks for the shield's pull-ups on SDA /
SCL once at power-up.

### Park frame "SM3K" (`[rdk]`, firmware 2.2.0)

Little-endian: `'S' 'M' '3' 'K'`, uint8 version (1), uint8 length (37), then: uint8 state (0 running, 1 parking,
2 parked, 3 unparking) | uint8 why (1 the game stopped, 2 the button, 3 the page, 4 Enable Motors, 5 power-up,
6 stopped on the way) | uint8 fault (bit0 a motor switched off on the way, bit1 one stopped short, bit2 one couldn't
get back up) | uint8 motors it moves | uint8 settings valid (bit0) + park positions set (bits 1-3) | uint8 motors in
use | uint8 flags (bit0 button, bit1 light) | uint8 button (bit0 pressed now, bit1 seen released, bit2 counted as
held) | uint8 last refusal (0 none, 1 no park position, 2 update / not homed, 3 no motor on, 4 busy) | int16 park
position x3 | uint16 speed | uint16 seconds (0 off) | uint16 s since the last motion (65535 more) | uint16 s until it
parks on its own (65535 not counting) | uint16 parks | uint16 unparks | uint16 button presses | uint16 ms in this
state / 100 (65535 more) | int16 where each motor goes x3 (this ramp).

### Fan frame "SM3V" (`[rdv]`, firmware 2.2.0)

Little-endian: `'S' 'M' '3' 'V'`, uint8 version (1), uint8 length (43), then: uint8 present (bit0 fan chip, bit1
temperature converter, bit2 SDA/SCL pull-ups seen, bit3 looked) | uint8 mode | uint8 drive % now | uint8 speed %
(ramped) | uint8 target % | uint8 why (0 the mode, 1 hot limit, 2 no temperature, 3 starting, 4 trying a speed) |
uint8 faults (bit0 doesn't turn, bit1 no temperature, bit2 hot, bit3 keeps turning at 0 %, bit4 watchdog went off,
bit5 chip stopped answering) | uint8 motor work % | uint8 settings saved | uint8 chip id | int16 temperature x10 °C
(-32768 none) | int16 the curve's temperature x10 | uint16 rpm | uint16 speed count | int16 converter reading |
uint16 top rpm seen | uint8 fixed % | uint8 lowest running % | uint8 hot limit °C | uint8 Smart's top % | uint8 curve
temperatures x5 | uint8 curve speeds x5 | uint16 times it didn't turn | uint16 watchdog times | uint16 I2C errors |
uint8 s left trying a speed.

### Firmware update (firmware 1.9.2)

1. The page converts the `.bin` exported by the Arduino IDE into the UNO R4 WiFi's `.ota` format: uint32 length,
   uint32 CRC-32 (both little-endian, over the rest), uint32 magic 0x23411002, 8 version bytes (`00 … 00 40` =
   compressed), then the `.bin` compressed with LZSS (Okumura, EI 11, EJ 4) - as Arduino's `lzss.py` + `bin2ota.py`.
   It serves it with a Content-Length, in one write (the WiFi module reads the 20-byte header from the first piece).
2. `[uP=]`, `[uT=]` (and optionally `[uI=]` `[uJ=]`), then `[uGO]`. The board refuses (state 6) when the page gave
   no port, when anything came over USB in the last 3 s, or when its WiFi module runs firmware older than 0.4.0.
3. The board switches every motor off (why off: 5), waits 300 ms, then asks its WiFi module (`OTAUpdate`):
   `begin("/update.bin")`, `startDownload(url, "/update.bin")` and `downloadProgress()` every 200 ms (WiFi module
   0.5.0+, boards package 1.3.0+), or the blocking `download(url, "/update.bin")` otherwise. No progress for 20 s =
   -103.
4. `verify()` checks the magic number and the CRC. If USB is still quiet, state 5 for 400 ms, then
   `update("/update.bin")`: the WiFi module resets the board into its bootloader, programs it (as with a USB upload)
   and starts the new firmware. That call only comes back if programming couldn't start (-104).
5. The new firmware starts with the soft start. The page waits for the connection to come back and reads the version
   from `[rdu]`.

`[ena]` is ignored from state 1 to 5. While it runs, the matrix shows `UP` and a progress bar (blinking while the
WiFi module checks and installs); after a failure it scrolls `ERROR E7 UPDATE FAILED` until `[uOK]` or the next
update.

### Soft start (firmware 1.9.1)

When a motor is switched on - at power-up, and by `[ena]` / `[enN]` after it was off - its smoothed goal starts
exactly at the pot reading and moves to the target at no more than the soft-start speed, easing in over 0.6 s and out
over the last ~15 counts. Position commands still set the target meanwhile; the goal follows them at that speed until
it has caught up (within 2 counts), then everything is normal. It gives up after 40 s. While a motor creeps:
PWMrev (the original's full-duty drive back from past the Clip window) is not used; a motor that starts past one of
its 1.9 end stops may come back (it is switched off only if it goes 16 counts further out than it has been, or past
the SMC3 cutoff, until it is 16 counts inside); the tilt limit waits until no motor creeps any more, plus 1.5 s; the
board keeps full power without position commands.

Firmware 2.1.1 brings a motor back from wherever it rests:

- A motor switched on from past one of its end stops creeps back also with the soft start off (at 60 counts/s). The
  end-stop exemption is kept apart from the creep: it lasts until the motor is 16 counts back inside, or 40 s. Until
  then the motor is switched off only if it gets 24 counts further out than where it started, or past the SMC3
  cutoff, for 25 ms - a pot glitch is shorter, a broken pot or a motor running the wrong way is not.
- While a motor comes back - creeping, not back from past an end stop yet, or in park mode - and lags its goal by more
  than 16 counts, its drive may go up to PWMrev instead of PWMmax (when PWMrev is the larger). PWMrev also pushes it in
  from outside the Clip window once its goal is 16 counts inside. A motor that keeps up never gets more than PWMmax.

RSTSR2 bit0 (CWSF) reads 0 after a real power-on, or after a supply dip deep enough to restart the chip. The
firmware sets it to 1 at boot, so a later reset by the button, an upload or the WiFi/USB chip reads 1. The first
start after flashing 1.7 always reads as a cold start.
