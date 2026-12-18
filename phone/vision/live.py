# Live demo: camera -> (only when an obstacle is close) detection -> steer command -> web page.
# --follow NAME: selfie camera -> detection 10/s -> follow.py -> (speed, turn) to drive to a COCO object.
# Served on 127.0.0.1 and the Tailscale IP only, never on Wi-Fi.
# Follow mode connects to the rover's brain board over Wi-Fi (phone/rover.py, copied to the phone's
# home folder) and starts in view-only mode: the page's Follow button starts driving, View only (or Esc) stops it.
# --drive starts in driving mode straight away.
# Usage: python3 live.py [--video all|local|none] [--follow bottle [--width 0.08] [--drive [--max-duty 0.8]] [--secs N]]
import argparse, io, json, math, os, re, signal, subprocess, sys, threading, time, traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse
import numpy as np
from PIL import Image
import camstream, follow, vision

def _tailscale_ip():
    """The phone's Tailscale address (PIXEL_TS_IP, or the 100.x address on any interface), so the page is reachable
    from the laptop; never the Wi-Fi address."""
    ip = os.environ.get("PIXEL_TS_IP", "")
    if not ip:
        try:
            out = subprocess.run(["ip", "-4", "addr"], capture_output=True, text=True, timeout=5).stdout
            m = re.search(r"inet (100\.\d+\.\d+\.\d+)/", out)
            ip = m.group(1) if m else ""
        except (OSError, subprocess.SubprocessError):
            ip = ""
    return ip


HOSTS = tuple(h for h in ("127.0.0.1", _tailscale_ip()) if h)
PORT = 8080
CAUTION_CM, VISION_ON_CM, VISION_OFF_CM = 20, 10, 12
FAST_CPUS, SLOW_CPUS = {0, 1, 2, 3}, {4, 5, 6, 7}
FOLLOW_HZ = 10  # the rate the sim follower was tuned at; also keeps the phone cooler
RESULTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
# Follower command -> track power for the rover's L298N board, tuned live from the page's Calibrate card (/set?cal_KEY=)
# and kept in calibration.json. Its tracks need about 0.6-0.7 power just to turn in the air, hence fwd_min.
CAL_DEFAULT = {
    "spin_power": 0.80,   # turning on the spot (search, centring): both tracks at this power, opposite ways
    "spin_on_ms": 300,    # turning on the spot comes in bursts this long...
    "spin_off_ms": 0,     # ...with this pause between them, so the camera gets sharp frames (0 = no pauses)
    "fwd_min": 0.70,      # forward power at the follower's slowest speed
    "fwd_max": 0.85,      # forward power at its top speed
    "steer": 0.45,        # steering while moving: share of the forward range a full turn takes from the inner track
    "centre_deg": 12.0,   # after arriving, leave the object alone while it is within this many degrees of the middle
}
CAL_RANGE = {"spin_power": (0.4, 1.0), "spin_on_ms": (50, 2000), "spin_off_ms": (0, 2000), "fwd_min": (0.4, 1.0),
             "fwd_max": (0.4, 1.0), "steer": (0.0, 1.0), "centre_deg": (0.0, 40.0)}
CAL_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibration.json")
TESTS = {"spin": 2.0, "forward": 1.0}  # the Calibrate card's test buttons, seconds


def load_cal():
    cal = dict(CAL_DEFAULT)
    try:
        cal.update({k: float(v) for k, v in json.load(open(CAL_FILE)).items() if k in CAL_DEFAULT})
    except (OSError, ValueError):
        pass
    return cal

S = {
    "direction": "forward",
    "model": "ssd",
    "gate": "on",  # the phone's proximity sensor only sees things touching the screen, so no distance gating
    "source": "proximity",
    "slider_cm": 50.0,
    "prox_cm": 100.0,
    "vision": False, "zone": "CRUISE", "cmd": "FORWARD", "reason": "",
    "follow": None, "others": 0, "drive": [0.0, 0.0], "duty": [0.0, 0.0], "duty_t": 0.0, "link": "", "driving": False, "rover_ok": False,
    "spin": False, "cal": load_cal(), "test": None, "test_until": 0.0, "state": "", "bearing_deg": None, "distance_m": None,
    "dets": [], "zones": [0.0, 0.0, 0.0], "det_ms": 0.0, "det_fps": 0.0, "cam_fps": 0.0, "cpu": 0.0, "mem_mb": 0, "temp_c": None, "battery": None,
}
lock = threading.Lock()
cam = None
detectors = {}
jpeg = {"id": -1, "data": b""}
viewers = 0
video = "all"
new_jpeg = threading.Condition()
pilot = None
rover = None      # the brain board, when it was found at start (follow mode)
max_duty = 1.0


def detector(name):
    if name not in detectors:
        if name == "ssd":
            detectors[name] = vision.SSDMobileNet()
        else:
            f = os.path.join(vision.HERE, name + (".tflite" if name.endswith("int8") else ".onnx"))
            detectors[name] = vision.YOLO(f)
    return detectors[name]


def start_camera():
    global cam
    if cam:
        cam.close()
        time.sleep(0.5)
    if S["follow"]:
        cam = camstream.CameraStream(1, w=300, h=400)  # small frames: cheaper decode, near-free resize for SSD's 300x300
    else:
        cam = camstream.CameraStream(0 if S["direction"] == "forward" else 1)


def distance():
    return S["slider_cm"] if S["source"] == "slider" else S["prox_cm"]


def sensor_loop():
    """Phone proximity sensor: reports 0 when covered, its max (5) when clear. Clear is shown as 100 cm."""
    p = subprocess.Popen(["termux-sensor", "-s", "stk3x1x alsprx", "-d", "100"], stdout=subprocess.PIPE, text=True)
    buf = ""
    for line in p.stdout:
        buf += line
        if buf.count("{") and buf.count("{") == buf.count("}"):
            try:
                v = list(json.loads(buf).values())[0]["values"][0]
                S["prox_cm"] = 0.0 if v < 4.9 else 100.0
            except (ValueError, KeyError, IndexError):
                pass
            buf = ""


def gate_loop():
    while S["follow"]:
        time.sleep(1)
    while True:
        d = distance()
        with lock:
            S["zone"] = "AVOID" if d <= VISION_ON_CM else "CAUTION" if d <= CAUTION_CM else "CRUISE"
            if S["gate"] == "on":
                S["vision"] = True
            elif S["gate"] == "off":
                S["vision"] = False
            elif d <= VISION_ON_CM:
                S["vision"] = True
            elif d > VISION_OFF_CM:
                S["vision"] = False
            if not S["vision"]:
                S["dets"] = []
                S["cmd"], S["reason"] = ("FORWARD", "path clear") if S["zone"] == "CRUISE" else ("SLOW", "obstacle 10-20 cm")
        time.sleep(0.05)


def detect_loop():
    os.sched_setaffinity(0, FAST_CPUS)  # this thread, and the model threads it creates
    detector(S["model"])
    if S["follow"]:
        return follow_loop()
    t_last = time.time()
    while True:
        if not S["vision"] or cam is None or cam.frame is None:
            time.sleep(0.05)
            continue
        img = Image.fromarray(cam.frame)
        t = time.perf_counter()
        dets = detector(S["model"]).detect(img)
        ms = (time.perf_counter() - t) * 1000
        cmd, zones = vision.steer(dets)
        reason = f"zones L/C/R {zones[0]:.2f}/{zones[1]:.2f}/{zones[2]:.2f}"
        if not dets and distance() <= VISION_ON_CM:
            cmd, reason = "REVERSE", "close obstacle the model doesn't recognise (wall?)"
        now = time.time()
        with lock:
            if S["vision"]:
                S.update(dets=dets, zones=list(zones), det_ms=ms, cmd=cmd, reason=reason,
                         det_fps=0.7 * S["det_fps"] + 0.3 / max(now - t_last, 1e-3))
        t_last = now


def to_duties(speed, turn, bearing_deg=None, state=""):
    """(speed m/s, turn rad/s left positive) -> ([left, right] track power, turning on the spot?), using S["cal"]."""
    c, k = pilot.cfg, S["cal"]
    if abs(speed) < 0.02 and abs(turn) > 0.02:  # on the spot: left track back, right forward for a left (positive) turn
        if state == "arrived" and bearing_deg is not None and abs(bearing_deg) < k["centre_deg"]:
            return [0.0, 0.0], False
        p = min(max_duty, k["spin_power"])
        return [-math.copysign(p, turn), math.copysign(p, turn)], True
    s, t = speed / c.max_speed, turn / c.max_turn * k["steer"]
    out = []
    for x in (s - t, s + t):
        if speed > 0.02:
            x = max(0.0, x)  # moving forward: the inner track slows down to a stop, it never reverses
        elif speed < -0.02:
            x = min(0.0, x)
        p = k["fwd_min"] + (k["fwd_max"] - k["fwd_min"]) * min(1.0, abs(x))
        out.append(0.0 if abs(x) < 0.03 else math.copysign(min(max_duty, p), x))
    return out, False


def test_duties(now):
    """The Calibrate card's test buttons: a turn on the spot to the left (in bursts, like the search) or forward."""
    k = S["cal"]
    if S["test"] == "spin":
        p = min(max_duty, k["spin_power"])
        return [-p, p], True
    return [min(max_duty, k["fwd_min"])] * 2, False


def drive_loop():
    """While driving: sends the latest track power to the brain board 10 times a second, and stop when the follower
    goes quiet. Switched to view only: sends stop three times, then nothing (so other tools can use the board).
    The board stops by itself, too, when no order has come for 0.4 s."""
    was = False
    while True:
        time.sleep(0.05)
        now = time.time()
        with lock:
            if S["test"] and now > S["test_until"]:
                S["test"] = None
            test = S["test"]
            driving, (left, right), age, spin = S["driving"], S["duty"], now - S["duty_t"], S["spin"]
            if test:
                (left, right), spin = test_duties(now)
                driving, age = True, 0.0
            on, off = S["cal"]["spin_on_ms"], S["cal"]["spin_off_ms"]
        if spin and off > 0 and (now * 1000) % (on + off) >= on:  # the pause between two bursts of turning
            left = right = 0.0
        if not driving:
            if was:
                for _ in range(3):
                    rover.stop()
                with lock:
                    S["link"] = "tracks stopped: view only"
            was = False
            continue
        was = True
        if age > 0.5:
            left = right = 0.0
        try:
            a = rover.drive(left, right) if (left or right) else rover.stop()
        except OSError as e:
            a = None
            print("drive:", e, flush=True)
        with lock:
            S["link"] = ((f"TEST {test}: " if test else "") +
                         (f"board {a['rtt_ms']:.0f} ms, applied {a['left']:+.2f} {a['right']:+.2f}" if a else "board did not answer"))


def follow_loop():
    """Detection at FOLLOW_HZ -> follower -> drive command; every frame logged to results/follow-*.jsonl."""
    os.makedirs(RESULTS, exist_ok=True)
    log = open(os.path.join(RESULTS, time.strftime("follow-%Y%m%d-%H%M%S.jsonl")), "a", buffering=1)
    pilot.seek()
    last = nxt = time.time()
    while True:
        time.sleep(max(0.0, nxt - time.time()))
        nxt = max(nxt + 1 / FOLLOW_HZ, time.time())
        if cam is None or cam.frame is None:
            continue
        try:
            last = follow_step(log, last)
        except Exception:  # one bad frame must not stop the robot's eyes
            traceback.print_exc()
            pilot.update(None, 1 / FOLLOW_HZ)


def follow_step(log, last):
    frame_t, img = cam.frame_time, Image.fromarray(cam.frame)
    t = time.perf_counter()
    dets = [(lb, float(sc), tuple(float(v) for v in b)) for lb, sc, b in detector(S["model"]).detect(img)]
    ms = (time.perf_counter() - t) * 1000
    now = time.time()
    found = pilot.pick([follow.Detection((x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1, sc, lb)
                        for lb, sc, (x1, y1, x2, y2) in dets])
    mine = [x for x in dets if follow.coco(x[0]) == pilot.cfg.target and x[1] >= pilot.cfg.min_score]
    speed, turn = pilot.update(found, now - last)
    seen = pilot.locate(found) if found else None
    duty, spin = to_duties(speed, turn, math.degrees(seen[0]) if seen else None, pilot.state)
    with lock:
        S.update(dets=mine, others=len(dets) - len(mine), det_ms=ms, drive=[round(speed, 3), round(turn, 3)], state=pilot.state,
                 duty=duty, duty_t=time.time(), spin=spin,
                 bearing_deg=round(math.degrees(seen[0]), 1) if seen else None,
                 distance_m=round(seen[1], 2) if seen else None,
                 cmd=f"{pilot.state.upper()} {speed:+.2f} m/s {turn:+.2f} rad/s  tracks L {duty[0]:+.2f} R {duty[1]:+.2f} "
                     + ("SENT" if S["driving"] else "(view only, not sent)"),
                 reason=(f"{S['follow']} {seen[1]:.2f} m at {math.degrees(seen[0]):+.0f} deg" if seen
                         else f"no {S['follow']} in view"),
                 det_fps=0.7 * S["det_fps"] + 0.3 / max(now - last, 1e-3))
    log.write(json.dumps(dict(t=round(now, 3), age_ms=round((now - frame_t) * 1000), det_ms=round(ms),
                              state=pilot.state, speed=round(speed, 3), turn=round(turn, 3),
                              duty=[round(v, 2) for v in duty], drive=S["driving"],
                              seen=[round(v, 3) for v in seen] if seen else None,
                              dets=[[lb, round(sc, 2), [round(v, 3) for v in b]] for lb, sc, b in dets])) + "\n")
    return now


def read(path):
    try:
        with open(path) as f:
            return f.read()
    except OSError:
        return None


def stats_loop():
    clk = os.sysconf("SC_CLK_TCK")
    last_cpu, last_t, last_frames = None, time.time(), 0
    while True:
        time.sleep(1)
        st = read(f"/proc/{os.getpid()}/stat").rsplit(")", 1)[1].split()
        cpu = (int(st[11]) + int(st[12])) / clk
        now = time.time()
        if last_cpu is not None:
            S["cpu"] = (cpu - last_cpu) / (now - last_t) * 100
        if cam:
            S["cam_fps"] = (cam.frame_no - last_frames) / (now - last_t)
            last_frames = cam.frame_no
        last_cpu, last_t = cpu, now
        mi = read("/proc/meminfo") or ""
        for l in mi.splitlines():
            if l.startswith("MemAvailable"):
                S["mem_mb"] = int(l.split()[1]) // 1024
        t = read("/sys/class/thermal/thermal_zone9/temp")
        S["temp_c"] = int(t) / 1000 if t else None
        b = read("/sys/class/power_supply/battery/capacity")
        S["battery"] = int(b) if b else None
        if not S["vision"]:
            S["det_fps"] = 0.0


def render_loop():
    """Draws boxes + status onto the newest frame, ~10 times a second, only while someone watches."""
    n = 0
    while True:
        time.sleep(0.1)
        if not viewers or cam is None or cam.frame is None:
            continue
        img = Image.fromarray(cam.frame)
        with lock:
            dets, cmd, vis, zones = list(S["dets"]), S["cmd"], S["vision"], np.array(S["zones"])
        info = (f"{S['zone']}  dist {distance():.0f} cm  vision {'ON ' + S['model'] if vis else 'OFF'}  "
                f"cam {'back' if S['direction'] == 'forward' else 'front'}")
        if S["follow"]:
            info = f"following {S['follow']}  {S['reason']}  {S['model']} front camera"
        if S["follow"]:
            img = vision.annotate(img, dets, cmd, None, info + f"  (+{S['others']} other boxes)")
        else:
            img = vision.annotate(img, dets if vis else [], cmd, zones if vis else np.zeros(3), info)
        out = io.BytesIO()
        img.save(out, "JPEG", quality=70)
        n += 1
        with new_jpeg:
            jpeg.update(id=n, data=out.getvalue())
            new_jpeg.notify_all()


PAGE = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "live.html"), "rb").read()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        global viewers
        u = urlparse(self.path)
        if u.path == "/":
            self._send(200, "text/html", PAGE)
        elif u.path == "/status":
            with lock:
                s = {k: v for k, v in S.items() if k != "dets"}
                s["dets"] = [[l, round(sc, 2)] for l, sc, _ in S["dets"]]
                s["distance"] = distance()
            self._send(200, "application/json", json.dumps(s).encode())
        elif u.path == "/set":
            q = {k: v[0] for k, v in parse_qs(u.query).items()}
            restart = "direction" in q and q["direction"] != S["direction"]
            with lock:
                if "target" in q and S["follow"]:
                    try:
                        pilot.cfg = follow.FollowConfig(q["target"], object_w=float(q["width"]) if q.get("width") else None,
                                                        stop_m=pilot.cfg.stop_m)
                    except ValueError as e:
                        return self._send(400, "text/plain", str(e).encode())
                    pilot.seek()
                    S["follow"] = pilot.cfg.target
                if "stop" in q and S["follow"]:
                    pilot.cfg.stop_m = float(q["stop"])
                if "driving" in q and S["follow"]:  # the page's Follow / View only buttons
                    on = q["driving"] == "1" and rover is not None
                    if on and not S["driving"]:
                        pilot.seek()  # start fresh: look for the object first
                    S["driving"] = on
                    if not on:
                        S["test"] = None
                if q.get("test") in TESTS and rover is not None:  # Calibrate card: a short drive, follower or not
                    S["test"], S["test_until"] = q["test"], time.time() + TESTS[q["test"]]
                cal = {k[4:]: q[k] for k in q if k.startswith("cal_") and k[4:] in CAL_DEFAULT}
                if cal:
                    for k, v in cal.items():
                        lo, hi = CAL_RANGE[k]
                        S["cal"][k] = min(hi, max(lo, float(v)))
                    with open(CAL_FILE, "w") as f:
                        json.dump(S["cal"], f, indent=1)
                for k in ("direction", "model", "gate", "source"):
                    if k in q:
                        S[k] = q[k]
                if "slider_cm" in q:
                    S["slider_cm"] = float(q["slider_cm"])
            if restart:
                threading.Thread(target=start_camera, daemon=True).start()
            self._send(200, "text/plain", b"ok")
        elif u.path == "/stream.mjpg":
            if video == "none" or (video == "local" and self.server.server_address[0] != "127.0.0.1"):
                return self._send(404, "text/plain", b"video is off")
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last = -1
            with lock:
                viewers += 1
            try:
                while True:
                    with new_jpeg:
                        new_jpeg.wait_for(lambda: jpeg["id"] != last, timeout=5)
                        last, data = jpeg["id"], jpeg["data"]
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(data))
                    self.wfile.write(data + b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                with lock:
                    viewers -= 1
        else:
            self._send(404, "text/plain", b"not found")

    def _send(self, code, ctype, body):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", choices=("all", "local", "none"), default="all")
    ap.add_argument("--follow", metavar="NAME", help="drive to this COCO object, e.g. bottle, cup, sports_ball")
    ap.add_argument("--width", type=float, help="its real width in m, if follow.WIDTHS_M doesn't know it")
    ap.add_argument("--stop", type=float, help="stop this far from it (m, camera to its centre; default 0.3)")
    ap.add_argument("--drive", action="store_true", help="start driving at once (default: view only until the page's Follow button)")
    ap.add_argument("--max-duty", type=float, default=1.0, help="cap on each track's power, 0..1 (default 1.0)")
    ap.add_argument("--secs", type=float, help="stop the rover and quit after this many seconds")
    a = ap.parse_args()
    max_duty = min(1.0, max(0.4, a.max_duty))
    video = a.video
    if a.follow:
        pilot = follow.Follower(follow.FollowConfig(a.follow, object_w=a.width))
        if a.stop:
            pilot.cfg.stop_m = a.stop
        # YOLOv8n 8-bit: found a see-through bottle at 1.4 m in 74 of 74 frames, SSD in 24 % (2026-12-10)
        S.update(follow=pilot.cfg.target, gate="on", vision=True, model="yolov8n_int8")
        sys.path.append(os.path.expanduser("~"))
        try:
            from rover import Rover
            rover = Rover(timeout=0.15)  # finds the brain board on the Wi-Fi (about 2 s)
        except Exception as e:
            print(f"no rover board ({e}): the page can only watch", flush=True)
        S.update(rover_ok=rover is not None, driving=bool(a.drive and rover))
        if rover:
            print(f"rover board at {rover.ip}, track power capped at {max_duty:.2f}, "
                  + ("driving now" if S["driving"] else "view only until Follow is pressed"), flush=True)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))  # `timeout` / kill: still run the finally below
    if a.secs:
        threading.Timer(a.secs, lambda: os.kill(os.getpid(), signal.SIGTERM)).start()
    os.sched_setaffinity(0, SLOW_CPUS)  # camera, decode, drawing, http: keep them off the model's cores
    start_camera()
    for f in ((gate_loop, detect_loop, stats_loop, render_loop) + ((drive_loop,) if rover else ())) if a.follow else (gate_loop, detect_loop, stats_loop, render_loop):
        threading.Thread(target=f, daemon=True).start()
    servers = []
    for h in HOSTS:
        try:
            servers.append(ThreadingHTTPServer((h, PORT), Handler))
            print(f"live page: http://{h}:{PORT}", flush=True)
        except OSError as e:
            print(f"not serving on {h}: {e}", flush=True)
    for srv in servers[1:]:
        threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        servers[0].serve_forever()
    finally:
        if rover:
            for _ in range(3):
                rover.stop()
            print("rover stopped", flush=True)
        cam.close()
