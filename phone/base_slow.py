"""python ~/body/base_slow.py DEGREES   turn the arm's base by this many degrees, measured by its angle sensor.
Steady drive at the lowest power that moves it, reading the angle about 30 times a second, stopping early by the speed
it is doing; then up to two short corrections. Stops if the angle stops advancing (blocked) or the sensor goes quiet."""
import sys, time
from rover import Rover

goal = float(sys.argv[1])
r = Rover("10.52.48.250", timeout=0.15)
r.raw("enc")


def read(order="b 0"):
    a = r.raw(order)
    w = a.split() if a else []
    return float(w[2]) if len(w) == 3 and w[0] == "b" and float(w[2]) >= 0 else None


def angle():
    for _ in range(6):
        a = read()
        if a is not None:
            return a
        time.sleep(0.05)
    return None


def stop():
    for _ in range(3):
        r.raw("b 0")
        time.sleep(0.02)


def leg(want, duty):
    """Drive until `want` degrees (signed) are done, less the stopping distance. Returns (degrees done, duty used, note)."""
    sign = 1 if want > 0 else -1
    prev = angle()
    if prev is None:
        return 0.0, duty, "sensor quiet"
    moved, speed, t0, tp, t_prog, misses, note = 0.0, 0.0, time.time(), time.time(), time.time(), 0, ""
    while True:
        now = read(f"b {sign * duty:.2f}")
        t = time.time()
        if now is None:
            misses += 1
            if misses >= 6:
                note = "sensor quiet"
                break
            continue
        misses = 0
        step = (now - prev + 180) % 360 - 180
        prev = now
        moved += step
        if t > tp:
            speed = 0.6 * speed + 0.4 * abs(step) / (t - tp)
        tp = t
        if abs(step) > 0.3:
            t_prog = t
        elif t - t_prog > 0.35:
            if abs(moved) < 1.5 and duty < 0.6:
                duty = min(0.6, duty + 0.04)       # not started yet: a little more power
                t_prog = t
            else:
                note = "stopped advancing" if abs(moved) >= 1.5 else "does not start even at full allowed power"
                break
        if abs(want) - abs(moved) <= speed * 0.13 + 0.5 or t - t0 > 8:
            break
        time.sleep(0.01)
    stop()
    time.sleep(0.5)
    end = angle()
    if end is not None:
        moved += (end - prev + 180) % 360 - 180
    return moved, duty, note


start = angle()
if start is None:
    sys.exit("the angle sensor does not answer: not turning")
print(f"start at {start:.1f} degrees, turning {goal:+.0f}")
done, duty = 0.0, 0.34
for k in range(1):   # one steady gentle leg, no trim pushes
    left = goal - done
    if abs(left) < 2.5:
        break
    m, duty, note = leg(left, duty)
    done += m
    print(f"  leg {k + 1}: asked {left:+.1f}, went {m:+.1f} at power {duty:.2f}" + (f"  ({note})" if note else ""))
    if note:
        break
end = angle()
print(f"end at {end if end is None else round(end, 1)} degrees: turned {done:+.1f} of {goal:+.0f}")
