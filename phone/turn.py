"""turn.py: turn the rover on the spot by an angle, measured by the phone's own orientation sensor.

    python ~/body/turn.py 90        # a quarter turn to the left
    python ~/body/turn.py -90       # to the right
    python ~/body/turn.py 180       # U-turn

The tracks spin (one forward, one back, at the calibrated spin power) until the phone has really turned that far,
so the result does not depend on the floor or the battery. The phone must stand upright in its holder.
It stops early, and says so, if the rover is not turning (stuck) or the time limit runs out.
Prints one line: the angle asked for, the angle turned, and the time it took.
"""
import json, math, os, subprocess, sys, threading, time

sys.path.insert(0, "/data/data/com.termux/files/home")
from rover import Rover

SENSOR = "Game Rotation Vector"   # the phone's orientation from its gyroscope and accelerometer (no compass)
CAL = "/data/data/com.termux/files/home/vision/calibration.json"
LEAD_DEG = 9.0                    # stop this much early: the rover coasts a little and the sensor lags a little
turned = {"deg": 0.0, "n": 0, "upright": True}


def heading(q):
    """Which way the screen faces, as an angle about the vertical (rad). q = (x, y, z, w) from the sensor."""
    x, y, z, w = q[:4]
    vx, vy, vz = 2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)
    turned["upright"] = abs(vz) < 0.8
    return math.atan2(vy, vx)


def listen(proc):
    """Adds up the change in heading, sample by sample."""
    dec, buf, last = json.JSONDecoder(), "", None
    while True:
        data = proc.stdout.read1(4096)
        if not data:
            return
        buf += data.decode(errors="replace")
        while True:
            s = buf.lstrip()
            try:
                obj, end = dec.raw_decode(s)
            except ValueError:
                break
            buf = s[end:]
            q = (obj.get(SENSOR) or {}).get("values")
            if not q or len(q) < 4 or (q[0] == 0 and q[1] == 0 and q[2] == 0):
                continue                       # empty, or the sensor's placeholder before its first real reading
            h = heading(q)
            if last is not None:
                d = h - last
                turned["deg"] += math.degrees((d + math.pi) % (2 * math.pi) - math.pi)
            last = h
            turned["n"] += 1
            turned["t"] = time.time()             # when the newest reading came in


def main():
    try:
        target = float(sys.argv[1])
    except (IndexError, ValueError):
        sys.exit("usage: python turn.py DEGREES   (left is positive; 180 = U-turn)")
    target = max(-360.0, min(360.0, target))
    try:
        power = float(json.load(open(CAL)).get("spin_power", 0.92))
    except (OSError, ValueError):
        power = 0.92
    orient = "/data/data/com.termux/files/home/body/orient"     # native reader, run as root (see pet_pipe.py)
    cmd = ["su", "-c", orient + " 20"] if os.path.exists(orient) else ["termux-sensor", "-s", SENSOR, "-d", "20"]
    sensor = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    threading.Thread(target=listen, args=(sensor,), daemon=True).start()
    rover, why = None, "done"
    try:
        t = time.time()
        while turned["n"] < 5:                 # the sensor needs about a second to start
            if time.time() - t > 5:
                sys.exit("the orientation sensor gave no readings")
            time.sleep(0.05)
        if not turned["upright"]:
            sys.exit("the phone is not standing upright: not turning")
        rover = Rover(timeout=0.1)
        turned["deg"] = 0.0
        sign = 1 if target > 0 else -1
        limit = 4 + abs(target) / 10           # s: generous, the slowest turn seen was about 16 degrees a second
        t0 = time.time()
        while sign * turned["deg"] < abs(target) - LEAD_DEG:
            now = time.time() - t0
            if now > limit:
                why = "time limit"
                break
            if now > 2.5 and sign * turned["deg"] < 3:
                why = "not turning (stuck?)"
                break
            rover.drive(-sign * power, sign * power)   # left turn: left track back, right track forward
            time.sleep(0.04)
        took = time.time() - t0
        for _ in range(3):
            rover.stop()
        time.sleep(0.6)                        # let it settle, to report where it really ended
        print("asked %+.0f, turned %+.1f degrees in %.1f s (%s)" % (target, turned["deg"], took, why))
    finally:
        if rover is not None:
            rover.stop()
        sensor.kill()
        subprocess.run(["su", "-c", "pkill -f '^/data/data/com.termux/files/home/body/orient '"],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


if __name__ == "__main__":
    main()
