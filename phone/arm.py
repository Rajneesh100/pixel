"""arm.py: the right arm's model, a safety gate, and tasks given as GOALS (where the claws should be), never as fixed
lists of servo pulses. No camera: the model knows where the hand is from the board's own servo numbers (the board
walks each servo slowly to its number and holds it there, so the number is the position).

On the phone (talks to the ESP32 over the phone's hotspot):
    python ~/body/arm.py where             where each joint and the claws are; moves nothing
    python ~/body/arm.py wave              stand up, wave, claws open and shut, park
    python ~/body/arm.py reach OUT UP      the LEARNED model (arm_policy.json) brings the claws' middle to OUT mm out,
                                           UP mm above the floor, step by step from where the joints really are
    python ~/body/arm.py pick --width 14   pick a thing 14 mm thick from the marked spot, lift it, put it back, park
                                           (refuses until BASE_OUT below is set: the base's turning way is unchecked)
    python ~/body/arm.py park              from wherever it is: a clear way to standing, then the resting pose, then
                                           the board saves "parked" (the next start-up knows where every joint is)
    add --dry to see the steps and the gate's verdict without moving anything (works on the Mac too)
On the Mac:  python phone/arm.py draw [picture.png]

THE GATE. Every step, whoever asks for it (a task here, the learned model, a mind on the Mac), is checked against the
board's real current numbers before it is sent: each joint inside its safe range and the board's own limits, and the
board's whole slow walk there (every joint at 5 degrees a second on its own) simulated and clear of the rover and the
floor. A refused step is not sent; the arm stays held where it is. The board itself refuses any joint whose place it
does not know (since the firmware of 2026-12-19), so nothing is ever yanked at full speed.

THE MODEL. Everything is in the arm's own plane, in mm:
    out   across, from the base's turning axis toward the side the shoulder's BIGGER numbers lean to (the resting side)
    up    height above the floor
Angles are from straight up, positive toward +out: a1 the lower piece, a2 the forearm, a3 the hand (the claws point
along it). Where the numbers come from:
    48, 40 mm      shoulder to elbow axis, elbow to wrist axis: hardware/cad/rover/cad/mini_arm.py L1, L2
    63, 80 mm      wrist axis to the middle of the claw pads, to the claw tips: the claw part of that model (47 to 80)
    137 mm         shoulder axis above the floor: base disc top 104.3 (cad/arm_gearbox.py) + 32.8 to the axis
    pulses         the right arm's calibration of 2026-12-13: shoulder upright 1070 (seen in the user's video), elbow
                   and wrist straight 1500, 11.1 microseconds a degree; resting pose 2040 / 2400 / 2400 (saved on the
                   board); gripper closed 620, open limit 1674 (saved on the board)
"""
import argparse, json, math, os, signal, sys, time

HOME = "/data/data/com.termux/files/home"
HERE = os.path.dirname(os.path.abspath(__file__))
L1, L2, GRIP_MID, TIP = 48.0, 40.0, 63.0, 80.0
SHOULDER_UP = 137.0
US_DEG = 11.1
SPEED = 55.0                     # the board's servo speed, microseconds a second (its maximum: 5 degrees a second)
STEP_US = 55.0                   # the learned model moves each joint at most this much per decision (1 s of travel)
# name: (servo number, pulse at 0 degrees, +1 if a bigger pulse turns it toward +out)
JOINTS = {"shoulder": (1, 1070, +1), "elbow": (2, 1500, -1), "wrist": (3, 1500, -1)}
GRIP_SHUT, GRIP_OPEN = 620, 1674
MM_PER_US = 2 * 16.5 / 158 / US_DEG   # gap between the claws per microsecond: each claw 16.5 mm per 158 degrees
# 10 degrees inside the servos' real ends (a new MG90S snapped at 2500 on 2026-12-13); shoulder: not past its rest
SAFE = {"shoulder": (600, 2040), "elbow": (600, 2400), "wrist": (600, 2400), "gripper": (GRIP_SHUT, GRIP_OPEN)}
REST = {"shoulder": 2040, "elbow": 2400, "wrist": 2400}      # the board's saved resting places ("sv rest" goes there)
NUM = {"shoulder": 1, "elbow": 2, "wrist": 3, "gripper": 4}

# The base. At rest the arm lies along the rover: +out points to the rover's back end (away from the phone), over the
# base's own motor. A pick happens with +out pointing straight out to the right of the rover, 90 degrees round.
# BASE_OUT is the number to give ~/base_slow.py for that quarter turn; its sign is not known yet (which way the
# sensor counts was never checked with someone watching), so pick refuses while it is None.
BASE_OUT = None

# What the arm could touch, as boxes in its plane (out from, out to, up from, up to), from the as-printed rover model
# (hardware/cad/rover/cad: arm_concept.robot_parts, arm_gearbox). "rest": the plane along the rover (x = 84 mm);
# "out": the plane across it (y = -30 mm). Links are 30 mm thick, so a link's middle line keeps 15 mm from a box.
WORLD = {
    "rest": {"track": (-58, 118, 0, 77), "base box": (-24, 60, 73, 98), "base motor": (23, 61, 98, 120),
             "second motor": (60, 82, 97, 118)},
    "out": {"track": (-66, 11, 0, 77), "base box": (-64, 23, 73, 98), "deck": (-131, -34, 92, 165),
            "phone": (-119, -49, 95, 234), "phone clamp": (-48, -23, 130, 140)},
}
LINK_R, FLOOR_GAP = 15.0, 3.0


# ---------------------------------------------------------------- the model
def angles(p):
    """Pulses -> (a1, a2, a3), each from straight up, positive toward +out."""
    q = {n: s * (p[n] - zero) / US_DEG for n, (_, zero, s) in JOINTS.items()}
    a1 = q["shoulder"]
    a2 = a1 + q["elbow"]
    return a1, a2, a2 + q["wrist"]


def points(p):
    """Pulses -> where the shoulder, elbow, wrist, the middle of the claw pads and the claw tips are, (out, up) mm."""
    a1, a2, a3 = (math.radians(a) for a in angles(p))
    sh = (0.0, SHOULDER_UP)
    el = (sh[0] + L1 * math.sin(a1), sh[1] + L1 * math.cos(a1))
    wr = (el[0] + L2 * math.sin(a2), el[1] + L2 * math.cos(a2))
    mid = (wr[0] + GRIP_MID * math.sin(a3), wr[1] + GRIP_MID * math.cos(a3))
    tip = (wr[0] + TIP * math.sin(a3), wr[1] + TIP * math.cos(a3))
    return {"shoulder": sh, "elbow": el, "wrist": wr, "claws": mid, "tips": tip}


def pulses(a1, a2, a3):
    """(a1, a2, a3) in degrees -> pulses, or None if a joint would leave its safe range."""
    q = {"shoulder": a1, "elbow": a2 - a1, "wrist": a3 - a2}
    p = {n: int(round(zero + s * q[n] * US_DEG)) for n, (_, zero, s) in JOINTS.items()}
    return p if all(SAFE[n][0] <= p[n] <= SAFE[n][1] for n in p) else None


STAND = pulses(0, 0, 0)


def reach(out, up, hand=180.0):
    """Exact solution: pulses that put the claws' middle at (out, up), the claws pointing `hand` degrees from straight
    up (180 = straight down). The elbow can bend either way; the one nearer to standing is taken. None: out of reach."""
    h = math.radians(hand)
    wx, wz = out - GRIP_MID * math.sin(h), up - GRIP_MID * math.cos(h)
    dx, dz = wx, wz - SHOULDER_UP
    d = math.hypot(dx, dz)
    if not abs(L1 - L2) <= d <= L1 + L2:
        return None
    phi = math.degrees(math.atan2(dx, dz))
    alpha = math.degrees(math.acos((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d)))
    best = None
    for a1 in (phi - alpha, phi + alpha):
        ex, ez = L1 * math.sin(math.radians(a1)), SHOULDER_UP + L1 * math.cos(math.radians(a1))
        a2 = math.degrees(math.atan2(wx - ex, wz - ez))
        p = pulses(a1, a2, hand)
        if p and (best is None or sum(abs(p[n] - STAND[n]) for n in p) < sum(abs(best[n] - STAND[n]) for n in best)):
            best = p
    return best


def line(out, up0, up1, step=6.0):
    """Poses that take the claws straight up or down from up0 to up1 in small steps, so that the joints, each moving
    at its own pace, cannot swing the claws sideways into the thing (one big step swings them about 12 mm out)."""
    n = max(1, int(math.ceil(abs(up1 - up0) / step)))
    return [reach(out, up0 + (up1 - up0) * k / n) for k in range(1, n + 1)]


def gap(g):
    """Gripper pulse for a gap of g mm between the claws (0 = shut)."""
    return int(round(min(GRIP_OPEN, max(GRIP_SHUT, GRIP_SHUT + g / MM_PER_US))))


def touches(p, plane, allow_floor=False):
    """What a pose touches in that plane: the names of the boxes, and "floor"."""
    pt = points(p)
    segs = [(pt["shoulder"], pt["elbow"]), (pt["elbow"], pt["wrist"]), (pt["wrist"], pt["tips"])]
    hit = set()
    for (x0, z0), (x1, z1) in segs:
        for k in range(21):
            x, z = x0 + (x1 - x0) * k / 20, z0 + (z1 - z0) * k / 20
            for name, (b0, b1, c0, c1) in WORLD[plane].items():
                if b0 - LINK_R < x < b1 + LINK_R and c0 - LINK_R < z < c1 + LINK_R:
                    hit.add(name)
    low = min(z for (_, z0), (_, z1) in segs for z in (z0, z1))
    if not allow_floor and low < FLOOR_GAP:
        hit.add("floor")
    return sorted(hit)


def walk(p0, goal, dt=0.25):
    """The board's path from p0 to goal: every joint at SPEED on its own. Poses every dt seconds, and the seconds."""
    p, out, t = dict(p0), [dict(p0)], 0.0
    while any(abs(goal[n] - p[n]) > 0.5 for n in goal if n in p):
        for n in goal:
            if n in p:
                p[n] += max(-SPEED * dt, min(SPEED * dt, goal[n] - p[n]))
        out.append(dict(p))
        t += dt
    return out, t


def gate(now, goal, plane, limits=None, allow_floor=False):
    """None if the step from `now` (real numbers) to `goal` is safe, else why not."""
    for n, v in goal.items():
        lo, hi = SAFE[n]
        if limits and n in limits:
            lo, hi = max(lo, limits[n][0]), min(hi, limits[n][1])
        if not lo <= v <= hi:
            return f"{n} {v} is outside {lo}..{hi}"
    arm = {n: now[n] for n in JOINTS}
    path, _ = walk(arm, {n: v for n, v in goal.items() if n in JOINTS})
    for q in path:
        hit = touches(q, plane, allow_floor)
        if hit:
            return "on the way it would touch " + ", ".join(hit) + " at " + " ".join(f"{n} {int(q[n])}" for n in JOINTS)
    return None


# ---------------------------------------------------------------- the learned model
def observe(p, goal, plane):
    """What the learned model sees: where the joints are, where the claws are and point, where they should be.
    goal = (out, up, hand degrees). The same function is used in training (host/arm_learn.py) and on the arm."""
    a1, a2, a3 = angles(p)
    c = points(p)["claws"]
    h = math.radians(a3)
    g = math.radians(goal[2])
    return [(p["shoulder"] - 1500) / 1000, (p["elbow"] - 1500) / 1000, (p["wrist"] - 1500) / 1000,
            c[0] / 150, (c[1] - SHOULDER_UP) / 150, math.sin(h), math.cos(h),
            goal[0] / 150, (goal[1] - SHOULDER_UP) / 150, math.sin(g), math.cos(g),
            max(-1.0, min(1.0, (goal[0] - c[0]) / 60)), max(-1.0, min(1.0, (goal[1] - c[1]) / 60)),
            1.0 if plane == "out" else -1.0]


def apply_action(p, act):
    """The model's answer (-1..1 for each joint) -> the next target pulses, inside the safe ranges."""
    out = {}
    for k, n in enumerate(JOINTS):
        v = p[n] + max(-1.0, min(1.0, act[k])) * STEP_US
        out[n] = int(round(max(SAFE[n][0], min(SAFE[n][1], v))))
    return out


def miss(p, goal):
    """(mm from the goal, degrees off the goal's hand direction)."""
    c = points(p)["claws"]
    return math.hypot(goal[0] - c[0], goal[1] - c[1]), abs((angles(p)[2] - goal[2] + 180) % 360 - 180)


class Policy:
    """The trained network (arm_policy.json, written by host/arm_learn.py), run in plain Python: two layers of 64
    with tanh, then the action. Small enough for the phone without numpy."""
    def __init__(self, path=os.path.join(HERE, "arm_policy.json")):
        with open(path) as f:
            self.layers = json.load(f)["layers"]

    def __call__(self, obs):
        x = obs
        for k, (w, b) in enumerate(self.layers):
            x = [sum(wi * xi for wi, xi in zip(row, x)) + bi for row, bi in zip(w, b)]
            if k < len(self.layers) - 1:
                x = [math.tanh(v) for v in x]
        return x


# ---------------------------------------------------------------- tasks, as goals
# A goal is ("angles", a1, a2, a3) or ("claws", out, up, hand) or ("gripper", gap mm) or ("base", "out"|"back") or
# ("wait", seconds, text). They become pulses only at the moment they are sent, from the arm's real numbers.
def wave_goals():
    """Stand up, sway (the two poses of ~/wiggle.py's snake wave, which ran clean on 2026-12-13), claws, stand."""
    a, b = ("angles", 10, -10, 10), ("angles", 0, 20, 0)
    return [("angles", 0, 0, 0), a, b, a, b, ("angles", 0, 0, 0), ("gripper", 8), ("gripper", 0)]


# The marked spot, in the "out" plane: the claw pads' middle 46 mm above the floor, hand straight down, 68 mm out from
# the base's turning axis: about 57 mm outside the right track's outer edge, level with a point 25 mm behind the
# phone's face. The claws can get 9 mm lower, but only with the shoulder and elbow at the very ends of their travel;
# here each keeps 5 degrees or more in hand. The claw tips stop 29 mm above the floor, so the thing must stand at
# least 5 cm tall and be under 2 cm thick where it is held (a marker pen or a glue stick stood upright).
PICK_OUT, PICK_UP = 68.0, 46.0


def pick_goals(width, wait=0):
    down = [("claws", PICK_OUT, PICK_UP + 50 - 50 * k / 8, 180) for k in range(1, 9)]
    up = [("claws", PICK_OUT, PICK_UP + 50 * k / 8, 180) for k in range(1, 9)]
    return ([("angles", 0, 0, 0), ("gripper", 20), ("base", "out"), ("claws", PICK_OUT, PICK_UP + 50, 180)] + down
            + ([("wait", wait, "put the thing between the open claws")] if wait else [])
            + [("gripper", max(0.0, width - 2))] + up + down + [("gripper", 20)] + up
            + [("angles", 0, 0, 0), ("gripper", 0), ("base", "back")])


def to_pulses(goal):
    kind = goal[0]
    if kind == "angles":
        return pulses(*goal[1:])
    if kind == "claws":
        return reach(*goal[1:])
    if kind == "gripper":
        return {"gripper": gap(goal[1])}
    return None


def floor_ok(goal):
    return goal[0] == "claws" and goal[2] <= PICK_UP + 1


def plan(goals, start, plane="rest"):
    """Dry run of a goal list from `start`: [(goal, pulses or None, gate verdict)], seconds, the plane at the end."""
    p, rows, total = dict(start), [], 0.0
    for g in goals:
        if g[0] == "base":
            plane = "out" if g[1] == "out" else "rest"
            why = "unchecked turning way (BASE_OUT)" if BASE_OUT is None else None
            rows.append((g, None, why))
            total += 15
            continue
        if g[0] == "wait":
            rows.append((g, None, None))
            total += g[1]
            continue
        t = to_pulses(g)
        why = "out of reach or outside a safe range" if t is None else gate(p, t, plane, allow_floor=floor_ok(g))
        rows.append((g, t, why))
        if t and not why:
            arm_t = {n: v for n, v in t.items() if n in JOINTS}
            if arm_t:
                path, secs = walk({n: p[n] for n in JOINTS}, arm_t)
                total += secs + 0.5
                p.update(path[-1])
            else:
                total += 8
    return rows, total, plane


# ---------------------------------------------------------------- the board
class Board:
    def __init__(self):
        sys.path.insert(0, HOME)
        from rover import Rover
        self.r = Rover("10.52.48.250", timeout=0.25)

    def ask(self, order):
        for _ in range(5):
            a = self.r.raw(order)
            if a:
                return a
            time.sleep(0.1)
        return None

    def state(self):
        """({"shoulder": (now, goal, "held"|"off"|"moving"|"unknown"), ...}, the raw answer)."""
        a = self.ask("sv")
        if not a:
            raise SystemExit("no answer from the brain board (is the phone's hotspot on and the board powered?)")
        names = {str(i): name for name, i in NUM.items()}
        out = {}
        for w in a.split()[1:]:
            if ":" not in w:
                continue
            k, v = w.split(":", 1)
            n = names.get(k)
            if v == "off":
                out[n] = (None, None, "unknown")
            elif v.startswith("off@"):
                out[n] = (int(v[4:]), int(v[4:]), "off")
            elif ">" in v:
                x, y = v.split(">")
                out[n] = (int(x), int(y), "moving")
            else:
                out[n] = (int(v), int(v), "held")
        return out, a

    def now(self):
        st, _ = self.state()
        return {n: st[n][0] for n in st}

    def limits(self):
        a = self.ask("sv lim") or ""
        out = {}
        for w in a.split()[2:]:
            k, v = w.split(":")
            lo, hi = v.split("-")
            out[{str(i): name for name, i in NUM.items()}[k]] = (int(lo), int(hi))
        return out

    def go(self, target, timeout_extra=15):
        """Send a checked target and wait until every joint in it has arrived. Returns the board's answer."""
        p = self.now()
        for n, v in target.items():
            a = self.ask(f"sv {NUM[n]} {v}")
            if a and "refused" in a:
                raise SystemExit("the board refused: " + a)
        far = max(abs(v - (p.get(n) if p.get(n) is not None else v)) for n, v in target.items())
        end = time.time() + far / SPEED + timeout_extra
        a = None
        while time.time() < end:
            st, a = self.state()
            if all(st[n][2] != "moving" for n in target):
                return a
            time.sleep(0.25)
        return a

    def rest(self):
        self.ask("sv rest")
        end = time.time() + 60
        a = ""
        while time.time() < end:
            a = self.ask("sv") or ""
            if "resting" not in a and ">" not in a:
                break
            time.sleep(0.3)
        return a


def say_face(text, mood="curious"):
    try:
        import urllib.request
        req = urllib.request.Request("http://127.0.0.1:8090/show", json.dumps({"mood": mood, "say": text}).encode(),
                                     {"Content-Type": "application/json"})
        urllib.request.urlopen(req, timeout=1).read()
    except Exception:
        pass


def near(p, pose, tol=40):
    return all(p.get(n) is not None and abs(p[n] - pose[n]) <= tol for n in pose)


def preflight(board):
    st, raw = board.state()
    print("board:", raw, "|", board.ask("sv lim"), "|", board.ask("sv speed"), flush=True)
    unknown = [n for n in JOINTS if st[n][2] == "unknown"]
    if unknown:
        raise SystemExit("the board does not know where these are: " + ", ".join(unknown) + ". If the arm lies in its"
                         " resting pose, tell it: sv at 1 2040, sv at 2 2400, sv at 3 2400")
    if any(s[2] == "moving" for s in st.values()):
        raise SystemExit("a joint is still moving: wait, then run again")
    sp = board.ask("sv speed") or ""
    if not sp.startswith("sv speed") or int(sp.split()[2]) > 55:
        raise SystemExit("servo speed is not at or under 55 (5 degrees a second): " + sp)
    return st, board.limits()


def hold_on_stop(board):
    def freeze(*_):
        st2, _ = board.state()
        for n, (x, y, s) in st2.items():
            if s == "moving":
                board.ask(f"sv {NUM[n]} {x}")
        board.ask("b 0")
        print("stopped part-way: every joint frozen where it is, still held |", board.ask("sv"), flush=True)
        sys.exit(1)
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, freeze)


def watch_now():
    print("watch now: the arm moves in 5 seconds", flush=True)
    say_face("watch now")
    time.sleep(5)


def take_hold(board, p):
    """Power every arm joint where it lies, by a 1-degree nudge toward standing (an order for the very place it is
    already at sends no pulses), so that nothing hangs loose while another joint moves."""
    t = {n: p[n] + (10 if STAND[n] > p[n] else -10) for n in JOINTS if p[n] is not None}
    why = gate(p, t, "rest")
    if why:
        raise SystemExit("cannot take hold: " + why)
    print("take hold:", board.go(t), flush=True)


def run_goals(board, goals, plane="rest"):
    st, lim = preflight(board)
    hold_on_stop(board)
    watch_now()
    p = {n: st[n][0] for n in st}
    if any(s[2] == "off" for n, s in st.items() if n in JOINTS):
        take_hold(board, p)
    for g in goals:
        if g[0] == "wait":
            print(g[2], flush=True)
            say_face("put it between my claws", "happy")
            time.sleep(g[1])
            continue
        if g[0] == "base":
            deg = BASE_OUT if g[1] == "out" else -BASE_OUT
            import subprocess
            r = subprocess.run([sys.executable, os.path.join(HOME, "base_slow.py"), str(deg)],
                               capture_output=True, text=True, timeout=60, cwd=HOME)
            print("base", g[1], "->", (r.stdout.strip().splitlines() or ["no answer"])[-1], flush=True)
            plane = "out" if g[1] == "out" else "rest"
            continue
        p = board.now()                       # always from the real numbers, never from the plan
        t = to_pulses(g)
        why = "out of reach or outside a safe range" if t is None else gate(p, t, plane, lim, floor_ok(g))
        if why:
            print(f"REFUSED {g}: {why}. The arm stays held where it is.", flush=True)
            return False
        print(f"{g} -> {t}: {board.go(t)}", flush=True)
        time.sleep(0.3)
    return True


def park(board, dry=False):
    """From wherever it is (known numbers): a clear way to standing, then "sv rest" to the resting pose, after which
    the board saves every place ("parked")."""
    st, lim = preflight(board) if not dry else ({n: (v, v, "off") for n, v in REST.items()}, {})
    p = {n: st[n][0] for n in JOINTS}
    if near(p, REST, 15):
        routes = [[]]
    else:
        straight = {"elbow": STAND["elbow"], "wrist": STAND["wrist"]}
        routes = [[STAND], [{"wrist": STAND["wrist"]}, STAND], [straight, STAND]]
    for route in routes:
        q, why = dict(p), None
        for t in route + [REST]:
            why = gate(q, t, "rest", lim)
            if why:
                break
            q.update(t)
        if not why:
            break
    else:
        raise SystemExit("no clear way to the resting pose from here: " + why)
    print("park route:", route + ["sv rest"], flush=True)
    if dry:
        return
    hold_on_stop(board)
    watch_now()
    if any(st[n][2] == "off" for n in JOINTS) and route:
        take_hold(board, p)
    for t in route:
        print(board.go(t), flush=True)
    print("end:", board.rest(), flush=True)
    say_face("resting", "sleepy")


def reach_learned(board, goal, plane="rest", dry=False, start=None, verbose=True):
    """The learned model drives: each second it reads the real joint numbers, proposes the next small step, the gate
    checks it, the board walks it. Stops when the claws are within 6 mm and 12 degrees, or after 60 steps."""
    pol = Policy()
    if dry:
        p = dict(start or STAND)
        lim = {}
    else:
        st, lim = preflight(board)
        hold_on_stop(board)
        watch_now()
        p = {n: st[n][0] for n in st}
        if any(st[n][2] == "off" for n in JOINTS):
            take_hold(board, p)
    for k in range(60):
        if not dry:
            p = board.now()
        d, a = miss(p, goal)
        if d < 6 and a < 12:
            if verbose:
                print(f"arrived in {k} steps: {d:.0f} mm, {a:.0f} degrees off", flush=True)
            return True, k, p
        t = apply_action(p, pol(observe(p, goal, plane)))
        why = gate(p, t, plane, lim, allow_floor=goal[1] <= PICK_UP + 1)
        if why:
            half = {n: int(round((p[n] + t[n]) / 2)) for n in JOINTS}
            if gate(p, half, plane, lim, allow_floor=goal[1] <= PICK_UP + 1):
                if verbose:
                    print(f"step {k}: the model asked for {t}; refused ({why}). Held where it is.", flush=True)
                return False, k, p
            t = half
        if dry:
            p.update(t)
        else:
            board.go(t, timeout_extra=3)
        if verbose:
            c = points(p if dry else board.now())["claws"]
            print(f"step {k}: {t}  claws at {c[0]:.0f}, {c[1]:.0f}", flush=True)
    return False, 60, p


# ---------------------------------------------------------------- pictures (Mac)
def draw(path):
    from PIL import Image, ImageDraw
    S, W, H = 1.6, 560, 560

    def panel(title, plane, poses, extra=None):
        im = Image.new("RGB", (W, H), "white")
        d = ImageDraw.Draw(im)
        ox, oy = W * 0.5, H - 40
        P = lambda x, z: (ox + x * S, oy - z * S)
        d.line([P(-170, 0), P(170, 0)], fill="#888", width=2)
        d.text((10, 8), title, fill="black")
        d.text((10, H - 22), "floor" + ("        <- phone end      rover's back end ->" if plane == "rest"
                                        else "        <- rover middle      outside, right of the rover ->"), fill="#666")
        for name, (b0, b1, c0, c1) in WORLD[plane].items():
            d.rectangle([P(b0, c1), P(b1, c0)], outline="#9a9a9a", fill="#eeeeee")
            d.text(P(b0 + 2, c1 - 2), name, fill="#777")
        if extra:
            extra(d, P)
        for p, colour, w in poses:
            pt = points(p)
            chain = [pt["shoulder"], pt["elbow"], pt["wrist"], pt["tips"]]
            d.line([P(*c) for c in chain], fill=colour, width=w)
            for c in chain[:3]:
                x, y = P(*c)
                d.ellipse([x - 4, y - 4, x + 4, y + 4], outline=colour, width=2)
        return im

    a, b = to_pulses(("angles", 10, -10, 10)), to_pulses(("angles", 0, 20, 0))
    p1 = panel("1. resting pose now (2040 / 2400 / 2400)", "rest", [(REST, "#1f5fbf", 6)])
    p2 = panel("2. wave: stand up, then sway between the two pale poses", "rest",
               [(REST, "#c8d6ee", 3), (a, "#f0a868", 4), (b, "#f0a868", 4), (STAND, "#d9480f", 6)])
    above, at = reach(PICK_OUT, PICK_UP + 50), reach(PICK_OUT, PICK_UP)

    def thing(d, P):
        d.rectangle([P(PICK_OUT - 7, 110), P(PICK_OUT + 7, 0)], outline="#2b8a3e", fill="#b2f2bb")
        d.text(P(PICK_OUT + 10, 60), "marker pen stood up\n14 mm thick", fill="#2b8a3e")

    p3 = panel("3. pick, base turned to point out: over it, down, close", "out",
               [(STAND, "#c8d6ee", 3), (above, "#f0a868", 4), (at, "#2b8a3e", 6)], thing)
    im = Image.new("RGB", (W * 3, H), "white")
    for k, p in enumerate((p1, p2, p3)):
        im.paste(p, (k * W, 0))
    im.save(path)
    return path


# ---------------------------------------------------------------- command line
def describe(p):
    a1, a2, a3 = angles(p)
    pt = points(p)
    return (f"lower piece {a1:+.0f}, forearm {a2:+.0f}, hand {a3:+.0f} degrees from upright; claws' middle "
            f"{pt['claws'][0]:+.0f} mm out, {pt['claws'][1]:.0f} mm up; tips {pt['tips'][1]:.0f} mm above the floor")


def show_plan(goals, start=REST):
    rows, secs, _ = plan(goals, start)
    for g, t, why in rows:
        print(f"  {str(g):44s} {'' if t is None else ' '.join(f'{n} {v}' for n, v in t.items()):40s}"
              f" {'REFUSED: ' + why if why else 'ok'}")
    bad = [r for r in rows if r[2]]
    print(f"about {secs:.0f} s, then park; " + ("every step passes the gate" if not bad else f"{len(bad)} refused"))
    return not bad


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("what", choices=["where", "wave", "pick", "park", "reach", "draw"])
    ap.add_argument("args", nargs="*")
    ap.add_argument("--width", type=float, default=14.0, help="pick: the thing's thickness where the claws hold it, mm")
    ap.add_argument("--wait", type=int, default=0,
                    help="pick: wait this many seconds with the claws open at the spot, for a hand to put the thing in")
    ap.add_argument("--hand", type=float, default=None, help="reach: claws' direction, degrees from upright")
    ap.add_argument("--plane", default="rest", choices=["rest", "out"], help="reach: which way the base points")
    ap.add_argument("--dry", action="store_true", help="show the steps and the gate's verdict, move nothing")
    a = ap.parse_args()
    if a.what == "draw":
        print(draw(a.args[0] if a.args else "arm_moves.png"))
        return
    if a.what == "where":
        b = Board()
        st, raw = b.state()
        print(raw)
        p = {n: st[n][0] for n in JOINTS}
        if None in p.values():
            print("not every joint's place is known to the board")
        else:
            print(describe(p))
            print("resting pose" if near(p, REST) else "standing" if near(p, STAND) else "somewhere between")
        return
    if a.what == "park":
        park(None if a.dry else Board(), a.dry)
        return
    if a.what == "reach":
        out, up = float(a.args[0]), float(a.args[1])
        hand = a.hand if a.hand is not None else (180.0 if up < SHOULDER_UP else 0.0)
        ok, k, _ = reach_learned(None if a.dry else Board(), (out, up, hand), a.plane, a.dry, start=REST)
        if not a.dry:
            park(Board())
        return
    goals = wave_goals() if a.what == "wave" else pick_goals(a.width, a.wait)
    ok = show_plan(goals)
    if a.dry:
        return
    if a.what == "pick" and BASE_OUT is None:
        raise SystemExit("pick: the base's turning way has not been checked yet (BASE_OUT in arm.py)")
    if not ok:
        raise SystemExit("not run: a step is refused by the gate")
    b = Board()
    run_goals(b, goals)
    park(b)


if __name__ == "__main__":
    main()
