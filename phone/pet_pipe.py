"""pet_pipe.py: the rover's body for a mind on the Mac. One JSON order per line on stdin, one JSON answer per line out.

    ssh phone 'python ~/body/pet_pipe.py'

Orders (every one is bounded in time, then the tracks stop):
    {"drive": [L, R], "secs": 0.8}       track power -1..1 for at most 2 s
    {"go": [L, R]}                       continuous driving: set the track power now; no answer line. Send it again
                                         at least every 0.35 s or the tracks stop (the Mac sends about 10 a second)
    {"turn": 45}                         turn on the spot by the phone's orientation sensor (left positive)
    {"gesture": "wiggle"}                wiggle | nod | spin | shy | peek   (body language with the tracks)
    {"face": {"mood": "happy", "say": "hi", "aim": 0.3}}    passed to the face server (body.py, POST /show)
    {"sound": "BASE64 WAV"}              played on the phone's speaker
    {"stop": true}
    {"heading": true}                    just answer (every answer carries "heading": degrees turned since start,
                                         left positive, from the orientation sensor; missing when it is silent)
The tracks also stop when the pipe closes. Power is capped at --max.
"""
import argparse, base64, json, os, subprocess, sys, threading, time, urllib.request

sys.path.insert(0, "/data/data/com.termux/files/home")
sys.path.insert(0, "/data/data/com.termux/files/home/body")
from rover import Rover
import turn as T    # its orientation-sensor reader

HOME = "/data/data/com.termux/files/home"
SPIN, FWD = 0.92, 0.7
# Turning on the spot, measured 2026-12-18 on the tiled floor with the orientation sensor: the tracks stick below
# about 0.88 power (0.80: 7 deg/s, 0.72: 2 deg/s) and spin at 54 deg/s at 0.92; bursts shorter than about 0.35 s
# do not move them at all. So a slow turn is made of bursts with pauses: about half the old speed on average, and
# the camera gets a still, sharp picture in every pause.
BURST_ON, BURST_OFF = 0.55, 0.40            # s


def face(kw):
    try:
        req = urllib.request.Request("http://127.0.0.1:8090/show", json.dumps(kw).encode(), {"Content-Type": "application/json"})
        urllib.request.urlopen(req, timeout=1).read()
    except OSError:
        pass


ORIENT = HOME + "/body/orient"      # native reader of the orientation sensor (orient.c), run as root


def kill_orient():
    """Stops the root orientation reader: killing its `su` wrapper leaves the reader itself running."""
    subprocess.run(["su", "-c", "pkill -f '^%s '" % ORIENT], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def sensors_ready():
    """Before reading the orientation sensor. What went wrong on 2026-12-18 and why it is done this way:
    - Android gave Termux's apps no sensor readings while it counted them as idle (the Termux app not running);
      termux-wake-lock keeps Termux's service running.
    - The helper app behind termux-sensor (com.termux.api) was killed every few seconds by the low-memory killer
      while the camera, microphone and face ran; Android ignores a changed importance for it.
    So the sensor is read by orient.c, run as root: root programs are never counted idle and are not on the
    memory killer's list. termux-sensor is only the fallback when that program is missing."""
    quiet = dict(stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.run(["termux-wake-lock"], **quiet)
    kill_orient()                       # a reader left over from an earlier run
    if not os.path.exists(ORIENT):
        subprocess.run(["termux-sensor", "-c"], **quiet)
        subprocess.run(["pkill", "-f", "libexec/termux-ap[i] Sensor"], **quiet)
        time.sleep(2.0)     # the clean-up finishes in the background: a reader started at once was switched off by it


class Body:
    def __init__(self, cap):
        self.cap = cap
        self.rover = Rover(timeout=0.1)
        self.lock = threading.Lock()              # one talker to the board at a time
        self.go_cmd = (0.0, 0.0, 0.0)             # left, right, good until
        threading.Thread(target=self._goer, daemon=True).start()
        self.sensor, self.closing, self.by = None, False, ""
        threading.Thread(target=self._sensor_keeper, daemon=True).start()

    def _sensor_keeper(self):
        """Keeps the orientation sensor stream alive: it has been seen to end by itself, and without it a turn
        cannot be measured. Starts it again whenever it stops."""
        while not self.closing:
            cmd = ["su", "-c", ORIENT + " 20"] if os.path.exists(ORIENT) else ["termux-sensor", "-s", T.SENSOR, "-d", "20"]
            self.sensor = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            T.listen(self.sensor)                 # returns when the stream ends
            self.sensor.kill()
            kill_orient()
            time.sleep(0.5)

    def sensing(self, wait=0.0):
        """True when a fresh orientation reading is there (waits up to `wait` s for one)."""
        end = time.time() + wait
        while True:
            if time.time() - T.turned.get("t", 0) < 0.5:
                return True
            if time.time() >= end:
                return False
            time.sleep(0.05)

    def go(self, left, right):
        left, right = (max(-self.cap, min(self.cap, float(v))) for v in (left, right))
        self.go_cmd = (left, right, time.time() + 0.35)

    def _goer(self):
        """Keeps the board fed with the newest "go" power while it is fresh; stops the tracks when it goes stale."""
        was = False
        while True:
            time.sleep(0.05)
            left, right, until = self.go_cmd
            if time.time() < until:
                with self.lock:
                    self.rover.drive(left, right) if (left or right) else self.rover.stop()
                was = True
            elif was:
                with self.lock:
                    self.rover.stop()
                was = False

    def drive(self, left, right, secs):
        self.go_cmd = (0.0, 0.0, 0.0)
        left, right = (max(-self.cap, min(self.cap, float(v))) for v in (left, right))
        end = time.time() + max(0.0, min(2.0, float(secs)))
        while time.time() < end:
            with self.lock:
                self.rover.drive(left, right)
            time.sleep(0.04)
        self.stop()

    def stop(self):
        self.go_cmd = (0.0, 0.0, 0.0)
        for _ in range(2):
            with self.lock:
                self.rover.stop()

    def turn(self, deg):
        """Spin until the sensor says the angle is reached. Returns the angle really turned."""
        deg = max(-360.0, min(360.0, float(deg)))
        self.by = "sensor"
        if not self.sensing(wait=3.0):
            # no orientation readings: turn by the clock at the measured spin rate (about 60 degrees a second),
            # which is rough but far better than not turning at all
            self.by = "timer"
            if self.sensor is not None:
                self.sensor.kill()                # a silent stream: the keeper starts a fresh one
                kill_orient()
            sign = 1 if deg > 0 else -1
            end = time.time() + 0.15 + abs(deg) / 60.0
            while time.time() < end:
                with self.lock:
                    self.rover.drive(-sign * SPIN, sign * SPIN)
                time.sleep(0.04)
            self.stop()
            return deg
        if not T.turned["upright"]:
            self.by = "not turned: the phone is not standing upright"
            return 0.0
        self.go_cmd = (0.0, 0.0, 0.0)
        start, sign, t0 = T.turned["deg"], (1 if deg > 0 else -1), time.time()
        lead = min(4.0, abs(deg) * 0.15)          # bursts stop it quickly: only a small early-stop margin
        last_moved, last_deg = t0, 0.0
        on = BURST_ON                             # this burst's length; grows while bursts do not move it
        cycle_t, cycle_deg = t0, 0.0
        while sign * (T.turned["deg"] - start) < abs(deg) - lead:
            now = time.time()
            done = sign * (T.turned["deg"] - start)
            if done > last_deg + 2:
                last_moved, last_deg = now, done
            if now - t0 > 6 + abs(deg) / 8 or now - last_moved > 4.0:
                break                             # time limit, or no progress for 4 s: stuck against something
            if now - cycle_t >= on + BURST_OFF:   # a burst and its pause are over: how far did it get?
                moved = done - cycle_deg
                on = min(1.4, on + 0.25) if moved < 4 else max(BURST_ON, on - 0.1) if moved > 20 else on
                cycle_t, cycle_deg = now, done
            with self.lock:
                if now - cycle_t < on:
                    self.rover.drive(-sign * SPIN, sign * SPIN)
                else:
                    self.rover.stop()             # the pause: tracks still, the camera sees clearly
            time.sleep(0.03)
        self.stop()
        time.sleep(0.35)
        return T.turned["deg"] - start

    def gesture(self, name):
        if name == "wiggle":                      # happy: a quick shake left-right
            face({"turn": 1}); self.turn(14); face({"turn": -1}); self.turn(-28)
            face({"turn": 1}); self.turn(28); face({"turn": 0}); self.turn(-14)
        elif name == "nod":                       # yes / hello: a small bow forward and back
            self.drive(FWD, FWD, 0.25); time.sleep(0.1); self.drive(-FWD, -FWD, 0.25)
        elif name == "spin":                      # excited: once around
            self.turn(350)
        elif name == "shy":                       # back off a little and look away
            self.drive(-FWD, -FWD, 0.4); self.turn(35)
        elif name == "peek":                      # look left, look right, come back
            face({"turn": -1}); self.turn(30); time.sleep(0.5); face({"turn": 1}); self.turn(-60)
            time.sleep(0.5); face({"turn": 0}); self.turn(30)

    def close(self):
        self.stop()
        self.closing = True
        if self.sensor is not None:
            self.sensor.kill()
        kill_orient()
        subprocess.run(["termux-wake-unlock"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        subprocess.run(["termux-sensor", "-c"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--max", type=float, default=1.0)
    a = ap.parse_args()
    sensors_ready()
    try:
        body = Body(max(0.0, min(1.0, a.max)))
    except RuntimeError as e:
        print(json.dumps({"error": str(e)}), flush=True)
        return
    quiet = dict(stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if subprocess.run(["pulseaudio", "--check"], **quiet).returncode != 0:     # the sound service paplay talks to
        subprocess.run(["pulseaudio", "--start", "--exit-idle-time=-1"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print(json.dumps({"ready": body.rover.ip}), flush=True)
    try:
        for line in sys.stdin:
            try:
                o = json.loads(line)
            except ValueError:
                continue
            if "go" in o:                         # continuous driving: no answer line
                body.go(o["go"][0], o["go"][1])
                continue
            out = {"done": [k for k in o if k != "sound"]}
            if "face" in o:
                face(o["face"])
            if "sound" in o:
                open(HOME + "/body/say.wav", "wb").write(base64.b64decode(o["sound"]))
                # paplay starts in about 0.04 s; termux-media-player took 2.5 s to start (measured 2026-12-13)
                subprocess.Popen(["paplay", HOME + "/body/say.wav"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            if "stop" in o:
                body.stop()
            if "drive" in o:
                body.drive(o["drive"][0], o["drive"][1], o.get("secs", 0.5))
            if body.cap <= 0 and ("turn" in o or "gesture" in o):     # --max 0: the tracks are off for good
                out["refused"] = "tracks off (--max 0)"
                o.pop("turn", None), o.pop("gesture", None)
            if "turn" in o:
                out["turned"] = round(body.turn(o["turn"]), 1)
                out["by"] = body.by
            if "gesture" in o:
                body.gesture(str(o["gesture"]))
            if body.sensing():
                out["heading"] = round(T.turned["deg"], 1)
            print(json.dumps(out), flush=True)
    except (BrokenPipeError, KeyboardInterrupt):
        pass
    finally:
        body.close()


if __name__ == "__main__":
    main()
