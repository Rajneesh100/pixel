"""body.py: the rover's face and small talk, all on the phone.

    python body.py            # face page on http://127.0.0.1:8090 (and the phone's Tailscale address)
    python body.py --dry      # same, but the tracks never move

Started by body_start.sh, which also starts the chat model and opens the face on the phone's screen.
A sentence comes in on POST /hear {"text": ...} (the face page's box, or curl from the Mac over Tailscale):
  - stop / halt / ruko / freeze: tracks stop at once.
  - a driving sentence (turn left a bit, go forward one meter then turn right, follow the bottle, come here, be happy):
    understood by the word matcher below, instantly, no model.
  - anything else: Gemma 3 270M (llama-server on 127.0.0.1:8092) writes a one-line reply.
The face page polls GET /state for the mood, the turn (eyes swing into it), "thinking" and the line to show.
While the follow program (vision/live.py, its page on port 8080) runs, its camera drives the face: the eyes look
at the object it follows, lean into the rover's turns, and the mouth says what it is doing.
"""
import json, re, socket, subprocess, sys, threading, time, urllib.request
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler

HOME = "/data/data/com.termux/files/home"
sys.path.insert(0, HOME)
HERE = __file__.rsplit("/", 1)[0] if "/" in __file__ else "."
CHAT_URL = "http://127.0.0.1:8092/v1/chat/completions"
BOARD_IP = "10.52.48.250"
PORT = 8090
DRY = "--dry" in sys.argv

# Rough motion numbers, not measured yet: tune by watching.
FWD_POWER, CM_PER_S = 0.8, 20.0
SPIN_POWER, DEG_PER_S = 0.92, 90.0
MAX_SECS = 4.0

CHAT_SYSTEM = ("You are Rusty, a small friendly robot on tank tracks with an old phone for a face. "
               "Answer in one short, cheerful sentence.")
COCO = {"ball": "sports_ball", "football": "sports_ball", "bottle": "bottle", "cup": "cup", "person": "person",
        "chair": "chair", "dog": "dog", "cat": "cat", "phone": "cell_phone", "book": "book"}
MOODS = ("happy", "sad", "sleepy", "curious", "neutral")

state = {"mood": "neutral", "turn": 0, "thinking": False, "say": "", "seq": 0, "aim": None, "aim_y": 0.0, "flip": False}
lock = threading.Lock()
busy = threading.Lock()
stop_now = threading.Event()
history = []


def show(**kw):
    with lock:
        if "say" in kw:
            state["seq"] += 1
        state.update(kw)


# ---------- the word matcher: driving sentences into commands ----------
NUM = {"one": 1, "two": 2, "three": 3, "a": 1, "an": 1, "half a": 0.5, "half": 0.5, "quarter": 0.25}
STOP = re.compile(r"\b(stop|halt|ruko|freeze)\b")


def amount(clause, unit_words, little, lot, default):
    m = re.search(r"(\d+(?:\.\d+)?|half a|half|one|two|three|an|a)\s*(%s)\b" % unit_words, clause)
    if m:
        n = float(m.group(1)) if m.group(1)[0].isdigit() else NUM[m.group(1)]
        return n, m.group(2)
    if re.search(r"\b(a (little )?bit|a little|slightly|little)\b", clause):
        return little, None
    if re.search(r"\b(a lot|far|much)\b", clause):
        return lot, None
    return default, None


def parse(text):
    """Commands in a sentence, as (name, value) pairs, or [] when it is not a driving sentence."""
    t = text.lower()
    cmds = []
    for clause in re.split(r"\b(?:and then|then|and|after that)\b|,", t):
        c = clause.strip()
        if not c:
            continue
        m = re.search(r"\b(follow|chase|find|go to|get) (?:the |that |a |my )?(\w+)", c)
        if m and m.group(2) in COCO:
            cmds.append(("follow", COCO[m.group(2)]))
            continue
        if re.search(r"\bcome (here|to me|back)\b", c):
            cmds.append(("follow", "person"))
            continue
        m = re.search(r"\b(be|look|feel|make a|get)\s+(\w+)", c)
        if m and m.group(2) in MOODS:
            cmds.append(("mood", m.group(2)))
            continue
        if re.search(r"\b(turn|spin|rotate)\b.*\baround\b|\bturn back\b", c):
            cmds.append(("turn", 180))
            continue
        m = re.search(r"\b(left|right)\b", c)
        if m and (re.search(r"\b(turn|spin|rotate|go|look|move|steer)\b", c) or
                  re.fullmatch(r"\s*(left|right)( a (little )?bit| \d+ degrees?)?[.!]?\s*", t)):
            deg, _ = amount(c, "degrees?|deg", 30, 135, 90)
            cmds.append(("turn", -deg if m.group(1) == "left" else deg))
            continue
        m = re.search(r"\b(forward|forwards|ahead|straight|back|backward|backwards|reverse)\b", c)
        if m and not (re.search(r"\b(go|move|drive|reverse|roll)\b", c) or c.startswith(m.group(1))):
            m = None
        if m or re.fullmatch(r"(let's |lets )?go!?", c):
            n, unit = amount(c, "centimet(?:er|re)s?|cm|met(?:er|re)s?|m", 20, 100, 30)
            cm = n * 100 if unit and unit.startswith("m") and not unit.startswith("cm") else n
            back = m and m.group(1) in ("back", "backward", "backwards", "reverse")
            cmds.append(("move", -cm if back else cm))
            continue
    return cmds


# ---------- doing them ----------
rover = None


def tracks(left, right, secs, turn=0):
    global rover
    secs = max(0.0, min(MAX_SECS, secs))
    show(turn=turn)
    if not DRY and rover is None:
        from rover import Rover
        rover = Rover(ip=BOARD_IP)
    end = time.time() + secs
    while time.time() < end and not stop_now.is_set():
        if not DRY:
            rover.drive(left, right)
        time.sleep(0.05)
    if not DRY:
        rover.stop()
    show(turn=0)


def mem_free_mb():
    for line in open("/proc/meminfo"):
        if line.startswith("MemAvailable"):
            return int(line.split()[1]) // 1024
    return 0


def do(name, v):
    if name == "move":
        show(say=("Going forward!" if v > 0 else "Backing up!"))
        tracks(FWD_POWER if v > 0 else -FWD_POWER, FWD_POWER if v > 0 else -FWD_POWER, abs(v) / CM_PER_S)
    elif name == "turn":
        show(say=("Turning around!" if abs(v) >= 180 else "Turning %s!" % ("left" if v < 0 else "right")))
        s = 1 if v > 0 else -1
        tracks(s * SPIN_POWER, -s * SPIN_POWER, abs(v) / DEG_PER_S, turn=s)
    elif name == "mood":
        show(mood=v, say={"happy": "Yay!", "sad": "Oh no...", "sleepy": "Yaaawn...", "curious": "Hmm?"}.get(v, "Okay."))
    elif name == "follow":
        if live_running():
            live("/set?target=%s&driving=%d" % (v, 0 if DRY else 1))
            show(say="Coming!" if v == "person" else "Following the %s!" % v.replace("_", " "))
            return
        if mem_free_mb() < 350:
            show(say="Not enough memory to use my camera right now.")
            return
        show(say="Coming!" if v == "person" else "Following the %s!" % v.replace("_", " "))
        if not DRY:
            subprocess.Popen(["python3", "-W", "ignore", "live.py", "--video", "local", "--follow", v, "--drive",
                              "--secs", "30"], cwd=HOME + "/vision", stdout=open(HOME + "/vision/live.log", "w"),
                             stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)


def chat(text):
    history.append({"role": "user", "content": text})
    msgs = [{"role": "system", "content": CHAT_SYSTEM}] + history[-7:]
    body = {"messages": msgs, "temperature": 0.7, "max_tokens": 48, "cache_prompt": True}
    req = urllib.request.Request(CHAT_URL, json.dumps(body).encode(), {"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=30) as r:
            reply = " ".join(json.load(r)["choices"][0]["message"]["content"].split())[:160]
    except Exception:
        reply = "My chat brain is asleep, but I can follow things!"
    history.append({"role": "assistant", "content": reply})
    return reply


def hear(text):
    t = time.time()
    if STOP.search(text.lower()):
        stop_now.set()
        if live_running():
            live("/set?driving=0")
        if not DRY:
            from rover import Rover
            Rover(ip=BOARD_IP).stop()
        show(say="Stopped.", turn=0)
        log(text, "stop", t)
        return
    if not busy.acquire(blocking=False):
        show(say="One thing at a time!")
        return
    try:
        stop_now.clear()
        cmds = parse(text)
        if cmds:
            log(text, cmds, t)
            for name, v in cmds:
                if stop_now.is_set():
                    break
                do(name, v)
        else:
            show(thinking=True)
            reply = chat(text)
            show(thinking=False, say=reply)
            log(text, "says: " + reply, t)
    finally:
        busy.release()


def log(text, what, t):
    print("%s  %-40s -> %s  (%.2f s)" % (time.strftime("%H:%M:%S"), text[:40], what, time.time() - t), flush=True)


# ---------- the follow program's camera drives the face ----------
LIVE = "http://127.0.0.1:8080"
HALF_FOV_DEG = 53.7 / 2   # the follower's camera field of view across the image, halved
LINES = {"tracking": "I see the %s!", "arrived": "Got it!", "searching": "Where did it go?", "idle": "Lost it.",
         "unsticking": "Oops, stuck!"}


def live(path):
    with urllib.request.urlopen(LIVE + path, timeout=1.0) as r:
        return r.read()


def watch_vision():
    """5 times a second: where the followed object is, what the follower does -> eyes, lean, mood, a line."""
    said, cand, cand_t, said_t, up = None, None, 0.0, 0.0, False
    while True:
        time.sleep(0.2)
        try:
            st = json.loads(live("/status"))
        except Exception:
            if up:
                show(aim=None, turn=0, say="Camera off.")
                up, said = False, None
            continue
        up = True
        if not st.get("follow"):
            continue
        b, dist, fs = st.get("bearing_deg"), st.get("distance_m"), st.get("state") or "idle"
        drive_turn = (st.get("drive") or [0, 0])[1]          # rad/s, left positive
        # object on the rover's right (bearing > 0) is on the viewer's left: eyes to the screen's left
        aim = None if b is None else max(-1.0, min(1.0, -b / HALF_FOV_DEG))
        # lean only while the tracks really turn (view only: the follower's wish moves nothing)
        turn = 0 if not st.get("driving") else -1 if drive_turn > 0.3 else 1 if drive_turn < -0.3 else 0
        mood = {"arrived": "happy", "tracking": "curious", "holding": "curious"}.get(fs, "neutral")
        kw = dict(aim=aim, aim_y=0.4 if dist is not None and dist < 0.7 else 0.0, turn=turn, mood=mood)
        now = time.time()
        if fs != cand:
            cand, cand_t = fs, now
        # a line only for a state that has held a second, and not more often than every 2 s
        if cand != said and cand in LINES and now - cand_t >= 1.0 and now - said_t >= 2.0:
            line = LINES[cand]
            kw["say"] = line % st["follow"].replace("_", " ") if "%s" in line else line
            said, said_t = cand, now
        show(**kw)


def live_running():
    try:
        live("/status")
        return True
    except Exception:
        return False


# ---------- the web side ----------
class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, code, body, ctype):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split("?")[0]
        if path in ("/", "/index.html"):
            self.send(200, open(HERE + "/face.html", "rb").read(), "text/html; charset=utf-8")
        elif path == "/state":
            with lock:
                self.send(200, json.dumps(state).encode(), "application/json")
        else:
            self.send(404, b"not found", "text/plain")

    def do_POST(self):
        if self.path == "/show":   # an outside mind sets the face directly: mood, eyes, lean, the line shown
            try:
                kw = json.loads(self.rfile.read(int(self.headers.get("Content-Length") or 0)) or b"{}")
            except ValueError:
                return self.send(400, b'{"error":"bad json"}', "application/json")
            ok = {}
            if kw.get("mood") in MOODS:
                ok["mood"] = kw["mood"]
            if kw.get("turn") in (-1, 0, 1):
                ok["turn"] = kw["turn"]
            if "aim" in kw and (kw["aim"] is None or isinstance(kw["aim"], (int, float))):
                ok["aim"] = None if kw["aim"] is None else max(-1.0, min(1.0, float(kw["aim"])))
            if isinstance(kw.get("aim_y"), (int, float)):
                ok["aim_y"] = max(-1.0, min(1.0, float(kw["aim_y"])))
            if isinstance(kw.get("thinking"), bool):
                ok["thinking"] = kw["thinking"]
            if isinstance(kw.get("flip"), bool):   # the phone stands upside down: the page turns the face over
                ok["flip"] = kw["flip"]
            if isinstance(kw.get("say"), str) and kw["say"].strip():
                ok["say"] = kw["say"].strip()[:120]
            show(**ok)
            return self.send(200, b'{"ok":true}', "application/json")
        if self.path != "/hear":
            return self.send(404, b"not found", "text/plain")
        n = int(self.headers.get("Content-Length") or 0)
        try:
            text = str(json.loads(self.rfile.read(n) or b"{}").get("text", "")).strip()[:300]
        except ValueError:
            text = ""
        if not text:
            return self.send(400, b'{"error":"no text"}', "application/json")
        threading.Thread(target=hear, args=(text,), daemon=True).start()
        self.send(200, b'{"ok":true}', "application/json")


def tailscale_ip():
    out = subprocess.run(["ip", "-4", "addr"], capture_output=True, text=True).stdout
    m = re.search(r"inet (100\.\d+\.\d+\.\d+)/", out)
    return m.group(1) if m else None


def main():
    if "--parse" in sys.argv:
        for s in sys.argv[sys.argv.index("--parse") + 1:]:
            print("%-45s %s" % (s, parse(s) or "chat"))
        return
    addrs = ["127.0.0.1"] + [a for a in [tailscale_ip()] if a]
    for a in addrs:
        srv = ThreadingHTTPServer((a, PORT), Handler)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
    threading.Thread(target=watch_vision, daemon=True).start()
    print("face on " + ", ".join("http://%s:%d" % (a, PORT) for a in addrs) + (" (dry: tracks never move)" if DRY else ""),
          flush=True)
    while True:
        time.sleep(3600)


if __name__ == "__main__":
    main()
