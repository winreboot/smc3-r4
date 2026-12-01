"""
Smoke test: start simulated rigs and the page, run diagnostics, check the results. Standard library only.

    python3 tools/smoke_test.py

1. A healthy rig: quick and full check must find no problems.
2. A rig with motor 2 wired backwards: the full check must say so and leave motor 2 switched off.
3. A rig with a WT901C at its factory 10 Hz: the page finds it, switches it on, sets it to 100 Hz with gyro and
   acceleration, and the quick check is clean.
4. Seat setup (firmware 1.9) on a traction-loss rig (motors 1 and 2 lift the front, motor 3 slides the rear) whose
   seat isn't level: motors 1 and 2 level it, motor 1 stops at the tilt allowed, motor 3 at the traction loss
   allowed (the seat's turn), it saves; the board then has the level trim, travel limits and end stops, and the seat
   reads level.
5. The same on a three-lift rig: all three motors level the seat, and motor 3 stops at the tilt allowed.
6. Soft start (firmware 1.9.1): a seat that rode down while the rig was off creeps back to its centre at power-up,
   no faster than the soft-start speed, and the speed can be changed.
7. Firmware update over WiFi (firmware 1.9.2): a .bin that isn't SMC3_R4 is refused; an SMC3_R4 one is converted to
   the UNO R4 WiFi's .ota format, the simulated board fetches it from the page, checks it, "installs" it and comes
   back with the new version.
8. Moving the motors from the page (page 2.4): with a fake SimHub sending, Return to center brings every motor to
   its centre and keeps it there; Resume SimHub gives the seat back.
9. Auto-tune on a noisy pot (page 2.4): a motor whose pot reads +-2.3 counts at rest gets through the minimum-drive
   search instead of being called "wired backwards".
10. Glitchy pots (page 2.4.1): pots whose wipers lose contact now and then (single readings 16-40 counts off, sometimes
   a few in a row): the full check finds no crossed wiring and no wrong direction, and a motor dragged from the page is
   never switched off.
11. Auto-tune's test moves are gradual (page 2.5): during the Kp sweep the target moves in small steps (a ramp), never
   jumps across the travel; the gauges' data names both directions. Check tests the current values both ways, says
   what it found and changes nothing.
12. Auto-tune moves out and back from the start position (page 2.6): during the Kp sweep the seat first goes up from
   where it started, back, then down, and never further than the test travel from the start.
14. WiFi stalls (page 2.7.2): with the simulated board's loop blocking for 0.6-2.5 s now and then, auto-tune of the
   rear slide repeats the test moves the stalls spoiled and finishes - no false "something else is moving it" or
   "couldn't see the move" stop.
13. Updates from GitHub (page 2.7), against a stand-in for GitHub's API: the check finds the newer page and firmware,
   the header knows, Update downloads, checks and restarts into the new page (kept in <data>/updates), a restart of
   the started file hands over to it, and Go back to built-in returns to the started file and stays there.
15. The USB cable (page 2.8, firmware 1.9.5): the simulated board's USB port is a pseudo-terminal; the page's own
   bridge (--usb-bridge) links it to the page, which takes over from WiFi: telemetry over USB, the quick check runs
   there and the report says so, firmware updates are refused on the cable, Back to WiFi puts the page on WiFi while the
   bridge waits with the port closed, and the header's switch (2.8.1) has it link again. With firmware 1.9.4 the page notices the board can't stream over USB and
   the bridge stops, saying 1.9.5 is needed. (POSIX only.)
Case 10 also checks firmware 1.9.4's pot glitch filter (simulated): the board counts the glitches, the live data stays
clean, so the finding is a warning that names the filter, and the report shows the board's own version (1.9.8).
"""
import hashlib, json, os, subprocess, sys, tempfile, threading, time, urllib.request as u
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, "simboard.py")
SCOPE = os.path.join(HERE, "..", "scope", "smc3_scope.py")


def get(base, p):
    return json.loads(u.urlopen(base + p, timeout=15).read())


def post(base, p, o=None):
    return json.loads(u.urlopen(u.Request(base + p, data=json.dumps(o or {}).encode(), method="POST",
                                          headers={"X-SMC3": "1"}), timeout=60).read())


def start(port, web, *sim_args, bind=None, env=None):
    data = tempfile.mkdtemp(prefix="smc3-smoke-")
    sim = subprocess.Popen([sys.executable, SIM, str(port), "--tuned", *sim_args], stdout=subprocess.DEVNULL)
    time.sleep(0.5)
    log = open(os.path.join(data, "scope.log"), "w")
    scope = subprocess.Popen([sys.executable, SCOPE, "--host", "127.0.0.1", "--port", str(port), "--web", str(web),
                              "--data", data] + (["--bind", bind] if bind else []), stdout=log, stderr=subprocess.STDOUT,
                             env=env)
    scope.data = data
    scope.log_path = log.name
    base = f"http://127.0.0.1:{web}"
    for _ in range(60):
        try:
            if get(base, "/data?since=0")["connected"] and get(base, "/data?since=0")["fwnum"]:
                break
        except OSError:
            pass
        time.sleep(0.5)
    time.sleep(2)
    return sim, scope, base


def run_check(base, kind):
    r = post(base, "/diag/start", {"kind": kind, "ask": False, "problem": "smoke test"})
    assert r["ok"], r
    t0 = time.time()
    while time.time() - t0 < 300:
        s = get(base, "/diag/status")
        if s["state"] not in ("running", "waiting"):
            return s
        time.sleep(0.5)
    raise AssertionError("check did not finish")


def problems(s):
    return [f["title"] for f in s["result"]["findings"] if f["level"] == "fail"]


failed = 0


def check(cond, label):
    global failed
    print(("PASS " if cond else "FAIL ") + label, flush=True)
    failed += 0 if cond else 1


procs = []
try:
    sim, scope, base = start(4710, 8710)
    procs += [sim, scope]
    page = u.urlopen(base + "/").read().decode()
    check("SMC3" in page and "Diagnostics" in page, "page is served")
    s = run_check(base, "quick")
    check(s["state"] == "done" and not problems(s), f"healthy rig, quick check: no problems {problems(s)}")
    s = run_check(base, "full")
    check(s["state"] == "done" and not problems(s), f"healthy rig, full check: no problems {problems(s)}")
    rep = json.loads(u.urlopen(base + "/diag/file?name=" + s["result"]["name"]).read())
    check(list(rep)[:6] == ["about", "made", "kind", "problem", "summary", "findings"] and len(rep["check"]) == 3,
          "diagnostics file is complete")
    sim2, scope2, base2 = start(4711, 8711, "--reverse", "2")
    procs += [sim2, scope2]
    s = run_check(base2, "full")
    check(any("WRONG way" in t for t in problems(s)), f"reversed motor 2 found: {problems(s)}")
    time.sleep(1)
    check(get(base2, "/data?since=0")["samples"][-1]["dis"] == [False, True, False], "motor 2 left off, 1 and 3 back on")
    sim3, scope3, base3 = start(4712, 8712, "--imu", "10")
    procs += [sim3, scope3]
    bs = get(base3, "/board/settings")
    check(bs["ok"] and bs["sensor"]["receiving"] and bs["sensor"]["angles_per_s"] == 10, "sensor found at 10 Hz")
    r = post(base3, "/board/sensor", {"on": True, "tilt": 12})
    check(r["sensor"]["switched_on"] and r["sensor"]["tilt_limit_deg"] == 12, "sensor switched on, tilt limit 12")
    r = post(base3, "/board/sensor/action", {"action": "setup"})
    time.sleep(2)
    check(get(base3, "/board/settings")["sensor"]["angles_per_s"] == 100, "sensor set to 100 Hz")
    check(get(base3, "/data?since=0")["samples"][-1]["roll"] is not None, "seat angles in the telemetry")
    check(get(base3, "/board/settings")["sensor"]["accel_gyro"], "gyro and acceleration arriving")
    time.sleep(1)
    check(get(base3, "/data?since=0")["imu"] is not None, "acceleration and gyro reach the page")
    s = run_check(base3, "quick")
    check(s["state"] == "done" and not problems(s), f"rig with sensor, quick check: no problems {problems(s)}")
    sim4, scope4, base4 = start(4713, 8713, "--imu", "100", "--sensor-on", "--seat-tilt", "1.5:-2.0")
    procs += [sim4, scope4]

    def seat_wait():
        t0 = time.time()
        while time.time() - t0 < 120:
            st = get(base4, "/seat/status")
            if st["action"] is None:
                return st
            time.sleep(0.5)
        raise AssertionError("seat setup did not finish")
    check(post(base4, "/seat/start")["ok"], "seat setup opens")
    post(base4, "/seat/level")
    st = seat_wait()
    check(st["error"] is None and abs(st["live"]["roll_abs"]) < 0.2 and abs(st["live"]["pitch_abs"]) < 0.2,
          f"seat levels itself with motors 1 and 2 (roll {st['live']['roll_abs']:+.2f}, pitch {st['live']['pitch_abs']:+.2f})")
    check(st["tl"] == 2 and st["J"][0][2] == 0 and st["J"][1][2] == 0, "motor 3 slides the rear: not used to level")
    r = post(base4, "/seat/accept")
    check(r["ok"], "level accepted")
    lv = r["status"]["level_pos"]
    post(base4, "/seat/options", {"want": {"roll_right": 5, "roll_left": 5, "front_up": 5, "front_down": 5,
                                           "traction": 4}, "keep_inside": False})   # only some ends are explored here
    post(base4, "/seat/explore", {"motor": 0, "way": 1})
    st = seat_wait()
    e1 = st["ends"][0][1]
    check(e1 and e1["why"] == "angle" and max(e1["roll"], e1["pitch"]) >= 4.8, f"motor 1 stops at the tilt allowed ({e1})")
    post(base4, "/seat/explore", {"motor": 2, "way": 1})
    st = seat_wait()
    e3 = st["ends"][2][1]
    check(e3 and e3["why"] == "yaw" and e3["yaw"] >= 3.8, f"motor 3 stops at the traction loss allowed ({e3})")
    check(st["yaw_k"] and abs(abs(st["yaw_k"]) - 0.02) < 0.003, f"it measured how far the seat turns ({st['yaw_k']})")
    check(post(base4, "/seat/save")["ok"], "save starts")
    st = seat_wait()
    b = get(base4, "/board/settings")["seat"]
    check(st["step"] == "done" and b["saved"] and b["trim"] == [p - 512 for p in lv] and
          b["travel"][0][1] == e1["pot"] - 20 and b["travel"][2][1] == e3["pot"] - 20,
          f"board has the set-up (trim {b['trim']}, travel {b['travel']})")
    time.sleep(1)
    s = get(base4, "/data?since=0")["samples"][-1]
    check(abs(s["roll"]) < 0.2 and abs(s["pitch"]) < 0.2, "the level seat reads 0° / 0°")
    g = get(base4, "/seat/geometry")
    check(g["layout"] == "tl" and g["tl"] == 2 and abs(g["yaw_per_count"] - 0.02) < 0.003, "the 3D view gets the rear slide")

    # 5. three lifts
    sim5, scope5, base5 = start(4714, 8714, "--imu", "100", "--sensor-on", "--layout", "lifts", "--seat-tilt", "1.5:-2.0")
    procs += [sim5, scope5]
    post(base5, "/config", {"layout": "lifts"})
    check(post(base5, "/seat/start")["ok"], "three lifts: seat setup opens")
    post(base5, "/seat/level")
    t0 = time.time()
    while time.time() - t0 < 120 and get(base5, "/seat/status")["action"]:
        time.sleep(0.5)
    st = get(base5, "/seat/status")
    check(st["error"] is None and st["tl"] is None and abs(st["live"]["roll_abs"]) < 0.2 and abs(st["live"]["pitch_abs"]) < 0.2
          and abs(st["J"][1][2]) > 0.01, f"three lifts: all three level the seat (J {st['J']})")
    post(base5, "/seat/accept")
    post(base5, "/seat/options", {"want": {"roll_right": 6, "roll_left": 6, "front_up": 5, "front_down": 5}})
    post(base5, "/seat/explore", {"motor": 2, "way": 1})
    t0 = time.time()
    while time.time() - t0 < 120 and get(base5, "/seat/status")["action"]:
        time.sleep(0.5)
    e = get(base5, "/seat/status")["ends"][2][1]
    check(e and e["why"] == "angle" and abs(e["pitch"]) >= 4.8, f"three lifts: motor 3 stops at the tilt allowed ({e})")
    post(base5, "/seat/cancel")

    # 6. soft start: motor 1 at 300 at power-up, its centre (level trim 18) at 530
    sim6, scope6, base6 = start(4715, 8715, "--seat-setup", "--start", "1:300")
    procs += [sim6, scope6]
    seq, got, t0 = 0, [], time.time()
    while time.time() - t0 < 9:
        d = get(base6, f"/data?since={seq}")
        if d["samples"]:
            got += d["samples"]; seq = d["samples"][-1]["seq"]
        time.sleep(0.25)
    gs = [(x["ms"], x["m"][0]["g"]) for x in got]
    fastest = max((abs(gs[i + 10][1] - gs[i][1]) * 1000.0 / max(1, gs[i + 10][0] - gs[i][0]) for i in range(0, len(gs) - 10, 10)),
                  default=0)
    last = got[-1]["m"][0] if got else {"g": 0, "f": 0}
    check(bool(got) and fastest < 70 and abs(last["g"] - 530) <= 3 and abs(last["f"] - 530) <= 8 and
          not any(x["dis"][0] for x in got), f"soft start: crept to 530 (now {last['f']:.0f}), fastest {fastest:.0f} counts/s")
    r = post(base6, "/board/soft", {"rate": 120})
    check(r.get("ok") and r["soft_start"]["rate"] == 120, f"soft start speed set to 120 ({r.get('soft_start')})")

    # 7. firmware update over WiFi (the page must listen beyond localhost so the board can fetch the file)
    sim7, scope7, base7 = start(4716, 8716, bind="0.0.0.0")
    procs += [sim7, scope7]

    def firmware(version, marker=b"SMC3_R4 v"):
        body = bytearray((0x20007F00).to_bytes(4, "little") + (0x4000 + 0x1F5).to_bytes(4, "little"))
        body += bytes(range(256)) * 200 + marker + version.encode() + b" WiFi connected, IP \0"
        body += b" SMC3CAPS:ota1,wifimem1\r\n\0HomeNet\0"
        return bytes(body)

    def upload(base, raw, name):
        req = u.Request(base + "/fw/upload?name=" + name, data=raw, method="POST",
                        headers={"Content-Type": "application/octet-stream"})
        return json.loads(u.urlopen(req, timeout=30).read())

    r = upload(base7, firmware("1.9.9", marker=b"Blinky  v"), "blink.ino.bin")
    check(not r["ok"] and "not SMC3_R4" in r["error"], f"update: another sketch refused ({r.get('error', '')[:50]})")
    r = upload(base7, firmware("1.9.9"), "SMC3_R4_v1.9.9.ino.bin")
    check(r["ok"] and r["file"]["version"] == "1.9.9", f"update: SMC3_R4 1.9.9 ready ({r.get('file')})")
    r = post(base7, "/fw/install")
    check(r.get("ok"), f"update: started ({r.get('error')})")
    t0 = time.time()
    st = get(base7, "/fw/status")
    while time.time() - t0 < 90 and st["state"] == "running":
        time.sleep(0.5)
        st = get(base7, "/fw/status")
    time.sleep(1.0)
    check(st["state"] == "done" and get(base7, "/data?since=0")["fw"] == "1.9.9",
          f"update: the board came back with 1.9.9 ({st['state']}: {st.get('msg')})")

    # 8. moving the motors from the page while SimHub sends
    sim8, scope8, base8 = start(4717, 8717, "--simhub", "--seat-setup")
    procs += [sim8, scope8]
    r = post(base8, "/manual/center")
    check(r.get("ok"), f"Return to center ({r.get('error')})")
    time.sleep(7)
    d = get(base8, "/data?since=0")
    t1 = [d["samples"][-1]["m"][k]["t"] for k in range(3)]
    time.sleep(1)
    t2 = [get(base8, "/data?since=0")["samples"][-1]["m"][k]["t"] for k in range(3)]
    check(d["manual"]["active"] and t1 == d["manual"]["centre"] and t1 == t2,
          f"every motor at its centre {d['manual']['centre']} and held there although SimHub sends ({t1}, {t2})")
    post(base8, "/manual/release")
    time.sleep(1)
    t3 = get(base8, "/data?since=0")["samples"][-1]["m"][1]["t"]
    time.sleep(0.7)
    t4 = get(base8, "/data?since=0")["samples"][-1]["m"][1]["t"]
    check(not get(base8, "/data?since=0")["manual"]["active"] and t3 != t4, "Resume SimHub: SimHub moves the seat again")

    # 9. auto-tune on a noisy pot gets through the minimum-drive search
    sim9, scope9, base9 = start(4718, 8718, "--pot-noise", "2:2.34")
    procs += [sim9, scope9]
    r = post(base9, "/tune/start", {"motor": 1, "amp": 100, "style": "gentle", "friction": True, "ki": True, "kd": True})
    t0 = time.time()
    st = get(base9, "/tune/status")
    while time.time() - t0 < 120 and st["state"] == "running" and st["progress"] < 31:
        time.sleep(0.5)
        st = get(base9, "/tune/status")
    post(base9, "/tune/abort")
    check(st["progress"] >= 31 and not any("wrong way" in l for l in st["log"]),
          f"noisy pot: auto-tune got past the minimum drive ({st['state']}, {st['progress']}%"
          f"{', ' + st['log'][-1][9:90] if st['log'] else ''})")

    # 10. glitchy pots: no false wiring or direction findings, no false stop when moved from the page
    sim10, scope10, base10 = start(4719, 8719, "--pot-glitches", "2:80", "--pot-glitches", "1:20")
    procs += [sim10, scope10]
    s = run_check(base10, "full")
    bad = [f["title"] for f in s["result"]["findings"] if f["level"] == "fail" and
           ("mixed up" in f["title"] or "WRONG" in f["title"])]
    check(s["state"] == "done" and not bad, f"glitchy pots, full check: no false wiring or direction finding {bad}")
    gl = [f for f in s["result"]["findings"] if f.get("code") == "glitch" and f.get("motor") == 2]
    check(gl and gl[0]["level"] == "warn" and "glitch filter holds each" in gl[0]["detail"]
          and "Pot noise filter" in gl[0]["fix"],
          f"glitchy pot on firmware 1.9.4+: a warning that names both filters "
          f"({[(f['level'], f['detail'][-90:]) for f in gl]})")
    fwtxt = (get(base10, "/diag/file?name=" + s["result"]["name"]).get("board") or {}).get("firmware")
    check(fwtxt == "1.9.8", f"the report shows the board's own firmware version ({fwtxt})")
    time.sleep(2)
    t = get(base10, "/data?since=0")["samples"][-1]["m"][1]["t"]
    for k in range(4):
        post(base10, "/manual/move", {"motor": 1, "pos": t + (120 if k % 2 == 0 else -120)})
        time.sleep(2.5)
    d = get(base10, "/data?since=0")
    check(not d["samples"][-1]["dis"][1] and not d["manual"]["msg"],
          f"glitchy pot, motor 2 dragged 4 times: stays on ({d['manual']['msg'][:60] or 'no stop'})")
    post(base10, "/manual/release")

    # 11. gradual test moves, both directions; Check changes nothing
    sim11, scope11, base11 = start(4720, 8720)
    procs += [sim11, scope11]
    before = post(base11, "/read")
    r = post(base11, "/tune/start", {"motor": 0, "amp": 100, "style": "normal", "mode": "check", "rider": "empty"})
    t0 = time.time()
    st = get(base11, "/tune/status")
    while time.time() - t0 < 120 and st["state"] == "running":
        time.sleep(0.5)
        st = get(base11, "/tune/status")
    res = st.get("result") or {}
    dirs = res.get("dirs") or {}
    check(st["state"] == "done" and res.get("check") and dirs.get("p", {}).get("lag_ms") is not None
          and dirs.get("m", {}).get("lag_ms") is not None,
          f"Check: both directions measured ({st['state']}, {'fine' if res.get('ok') else res.get('issues')})")
    after = post(base11, "/read")
    check(all(before[k] == after[k] for k in ("Kp1", "Ki1", "Kd1", "PWM1", "DZ1")), "Check changed nothing")
    live = st.get("live") or {}
    check((live.get("dirs") or {}).get("p", {}).get("name") == "up" and live.get("phases"),
          f"gauges: directions named ({(live.get('dirs') or {}).get('p')})")
    r = post(base11, "/tune/start", {"motor": 0, "amp": 100, "style": "normal", "friction": False, "ki": True,
                                     "kd": True})
    t0 = time.time()
    st = get(base11, "/tune/status")
    while time.time() - t0 < 120 and (st.get("live") or {}).get("phase") != "kp" and st["state"] == "running":
        time.sleep(0.3)
        st = get(base11, "/tune/status")
    time.sleep(0.5)
    seq = get(base11, "/data?since=0")["samples"][-1]["seq"]
    time.sleep(6)
    got = get(base11, f"/data?since={seq}")["samples"]
    seq2 = get(base11, "/data?since=0")["samples"][-1]["seq"]
    time.sleep(7)
    more = get(base11, f"/data?since={seq2}")["samples"]
    post(base11, "/tune/abort")
    ts = [x["m"][0]["t"] for x in got]
    jumps = [abs(b - a) for a, b in zip(ts, ts[1:])]
    check(len(set(ts)) > 20 and max(jumps or [999]) <= 40,
          f"auto-tune test moves are gradual: {len(set(ts))} target values, largest jump {max(jumps or [0])} counts")

    # 12. out and back from the start position, up first (page 2.6)
    ts = [x["m"][0]["t"] for x in got + more]
    c0 = ts[0]
    first_off = next((t for t in ts if abs(t - c0) > 5), c0)
    check(first_off > c0 and max(ts) - c0 <= 102 and c0 - min(ts) <= 102 and max(ts) - c0 >= 60 and c0 - min(ts) >= 60,
          f"auto-tune goes up first and stays within the test travel of the start "
          f"(start {c0}, first move to {first_off}, range {min(ts)}-{max(ts)})")

    # 14. WiFi stalls (page 2.7.2): auto-tune repeats the test moves a stall spoiled instead of stopping
    sim14, scope14, base14 = start(4724, 8724, "--stalls", "15")
    procs += [sim14, scope14]
    post(base14, "/tune/start", {"motor": 2, "amp": 100, "style": "normal", "friction": False, "ki": False,
                                 "kd": False})
    t0 = time.time()
    st = get(base14, "/tune/status")
    while time.time() - t0 < 420 and st["state"] == "running":
        time.sleep(1)
        st = get(base14, "/tune/status")
    lines = st.get("log") or []
    text14 = "\n".join(lines)
    check(st["state"] == "done", f"auto-tune with WiFi stalls finishes ({st['state']}: {(lines or [''])[-1][-120:]}; "
          f"{text14.count('WiFi hiccup')} moves repeated)")
    check("Something else" not in text14 and "Couldn't see the move" not in text14,
          "... and no false 'something else is moving it' / 'couldn't see the move' stop")

    # 15. the USB cable (page 2.8, firmware 1.9.5) - POSIX only (the simulator's USB port is a pseudo-terminal)
    if os.name == "posix":
        def usb_wait(b, kind, t=15):
            t0 = time.time()
            while time.time() - t0 < t:
                d = get(b, "/data?since=0")
                if d["connected"] and d["link"]["kind"] == kind and (kind == "wifi" or d["link"]["streaming"]):
                    return d
                time.sleep(0.3)
            return None

        for tag, port, web, extra in (("new", 4725, 8725, []), ("old", 4726, 8726, ["--fw194"])):
            tty = os.path.join(tempfile.mkdtemp(prefix="smc3-usb-"), "ttyUSB")
            sim15, scope15, base15 = start(port, web, "--usb", tty, *extra)
            procs += [sim15, scope15]
            blog = os.path.join(scope15.data, "bridge.log")
            br = subprocess.Popen([sys.executable, SCOPE, "--usb-bridge", tty, "--page", base15],
                                  stdout=open(blog, "w"), stderr=subprocess.STDOUT)
            procs.append(br)
            if tag == "old":
                br.wait(40)
                check(br.returncode == 2 and "1.9.5" in open(blog).read() and usb_wait(base15, "wifi"),
                      "firmware 1.9.4: the bridge stops, saying 1.9.5 is needed; the page stays on WiFi")
                continue
            d = usb_wait(base15, "usb")
            check(d is not None and d["link"]["bridge"].startswith("py-"), "the bridge links the page over the USB cable")
            n0 = get(base15, "/data?since=0")["samples"][-1]["seq"]
            time.sleep(2)
            n1 = get(base15, "/data?since=0")["samples"][-1]["seq"]
            check(170 <= n1 - n0 <= 230, f"telemetry over USB: {n1 - n0} samples in 2 s")
            s = run_check(base15, "quick")
            rep = json.loads(u.urlopen(base15 + "/diag/file?name=" + s["result"]["name"]).read())
            check(s["state"] == "done" and not problems(s) and rep["board"]["link"]["kind"] == "usb",
                  f"quick check over the cable: no problems {problems(s)}")
            fwb = get(base15, "/fw/status")["board"]
            check(not fwb["capable"] and "USB cable" in (fwb["problem"] or ""), "firmware update refused on the cable")
            r = post(base15, "/usb/drop")
            check(r["ok"] and usb_wait(base15, "wifi") is not None and br.poll() is None,
                  "Back to WiFi: the page is on WiFi again, the bridge waits with the port closed")
            time.sleep(2.5)
            r = post(base15, "/usb/want", {"on": True})
            check(r["ok"] and usb_wait(base15, "usb") is not None,
                  "the header's switch to USB: the waiting bridge links again (page 2.8.1)")
            check(get(base15, "/data?since=0")["fw"] == "1.9.8", "the firmware version stays 1.9.8 across the switches")
            br.terminate()

    # 16. quiet hold (page 2.9.9, firmware 2.2.1)
    sim16, scope16, base16 = start(4741, 8741, "--fw224", "--fw221")
    procs += [sim16, scope16]
    q = get(base16, "/board/quiet")
    check(q["supported"] and q["known"] and q["on"] and q["level"] == 2, f"firmware 2.2.1: quiet hold is on, medium, as it comes {q}")
    r = post(base16, "/board/quiet", {"level": 3})
    q = get(base16, "/board/quiet")
    check(r["ok"] and r["what"] == "strong" and q["on"] and q["level"] == 3, "Strong: the board confirms it")
    r = post(base16, "/board/quiet", {"level": 0})
    q = get(base16, "/board/quiet")
    check(r["ok"] and r["what"] == "off" and q["known"] and not q["on"], "Off: the board confirms it")
    r = post(base16, "/board/quiet", {"level": 1})
    check(r["ok"] and get(base16, "/board/quiet")["level"] == 1, "Soft: on again")
    sim17, scope17, base17 = start(4742, 8742, "--fw224", "--fw2200")
    procs += [sim17, scope17]
    q = get(base17, "/board/quiet")
    r = post(base17, "/board/quiet", {"level": 2})
    check(not q["supported"] and not q["known"] and not r["ok"] and "2.2.1" in r["error"], "firmware 2.2.0: the card says 2.2.1 is needed")
    for p in (sim16, scope16, sim17, scope17):
        p.terminate()

    # 13. updates from GitHub (page 2.7), against a stand-in for GitHub's API
    for p in procs:
        p.terminate()
    src = open(SCOPE).read()
    old_v = src.split('VERSION = "', 1)[1].split('"', 1)[0]
    new_page = src.replace(f'VERSION = "{old_v}"', 'VERSION = "99.0"', 1).encode()

    class FakeGitHub(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path == "/repos/winreboot/smc3-r4/releases/latest":
                body = json.dumps({"tag_name": "v99.0", "name": "v99.0", "html_url": "https://github.com/", "body": "test",
                                   "assets": [{"name": "smc3_scope_v99.0.py", "browser_download_url": f"http://127.0.0.1:4799/p",
                                               "digest": "sha256:" + hashlib.sha256(new_page).hexdigest()},
                                              {"name": "SMC3_R4_v9.9.ino", "browser_download_url": "http://127.0.0.1:4799/f"}]}).encode()
            elif self.path == "/p":
                body = new_page
            else:
                self.send_response(404)
                self.end_headers()
                return
            self.send_response(200)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
    fake = ThreadingHTTPServer(("127.0.0.1", 4799), FakeGitHub)
    threading.Thread(target=fake.serve_forever, daemon=True).start()
    env = dict(os.environ, SMC3_GITHUB_API="http://127.0.0.1:4799")
    sim, scope, base = start(4713, 8713, env=env)
    procs += [sim, scope]
    st = post(base, "/update/check")
    check(st["page"]["latest"] == "99.0" and st["page"]["newer"] and st["fw"]["latest"] == "9.9" and st["fw"]["newer"]
          and st["fw"]["download"].endswith("/f"), "update check finds page 99.0 and firmware 9.9 (download only)")
    check(get(base, "/data?since=0")["upd"] == {"page": "99.0", "fw": "9.9"}, "the header knows")
    r = post(base, "/update/install")
    t0, now = time.time(), None
    while time.time() - t0 < 30 and now != "99.0":
        time.sleep(0.5)
        try:
            now = get(base, "/update/status")["page"]["running"]
        except OSError:
            pass
    check(r["ok"] and now == "99.0" and os.path.isfile(os.path.join(scope.data, "updates", "smc3_scope_v99.0.py")),
          "Update downloads the page, keeps it in <data>/updates and restarts into it")
    scope.terminate()
    scope.wait(10)
    time.sleep(0.5)
    scope2 = subprocess.Popen([sys.executable, SCOPE, "--host", "127.0.0.1", "--port", "4713", "--web", "8713",
                               "--data", scope.data], stdout=open(scope.log_path, "a"), stderr=subprocess.STDOUT, env=env)
    scope2.log_path = scope.log_path
    procs.append(scope2)
    t0, st = time.time(), None
    while time.time() - t0 < 30:
        try:
            st = get(base, "/update/status")
            break
        except OSError:
            time.sleep(0.5)
    check(st and st["page"]["running"] == "99.0" and st["page"]["from_update"] and st["page"]["builtin"] == old_v,
          "a restart of the started file hands over to the update")
    r = post(base, "/update/rollback")
    t0, now = time.time(), None
    while time.time() - t0 < 30 and now != old_v:
        time.sleep(0.5)
        try:
            now = get(base, "/update/status")["page"]["running"]
        except OSError:
            pass
    check(r["ok"] and now == old_v, f"Go back to built-in returns to v{old_v}")
    fake.shutdown()
finally:
    for p in procs:
        p.terminate()
    for p in procs:
        try:
            p.wait(timeout=5)
        except Exception:
            p.kill()
        path = getattr(p, "log_path", None)
        out = open(path).read() if path else ""
        if "Traceback" in out:
            print(out)
            failed += 1
print("FAILED" if failed else "ALL PASSED")
sys.exit(1 if failed else 0)
