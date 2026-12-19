"""pet.py: Pixel's main program, on the laptop. It runs the robot through the phone over ssh: the phone's camera,
microphone, speaker, face and IMU, and the ESP32 that drives the tracks (through ../phone/pet_pipe.py).

    python pet.py                     # explore for 5 minutes; control page with STOP on http://localhost:8096
    python pet.py --calm --mins 30    # stays put, looks and listens, moves only when told
    python pet.py --voice-only        # the tracks never move: talking, face and eyes only

Set PIXEL_PHONE to the phone's ssh name (default "phone": a Host entry in ~/.ssh/config, see docs/5-phone.md).
Models, all on this machine: Qwen3-VL 4B through MLX (needs an Apple Silicon Mac) looks and points; Depth Anything V2
keeps it in open space; Whisper hears; Kokoro speaks; the talking mind (mind.py) is Dolphin 3 in Ollama, here or on
another machine over Tailscale (PIXEL_OLLAMA).

Safety: every move is short and bounded, turns are closed on the phone's IMU, and the depth model stops it in front
of obstacles. STOP on the page or Ctrl-C ends it; it ends by itself after --mins. The models can be wrong: keep it
away from stairs and table edges.
"""
import argparse, base64, io, json, os, queue, random, re, subprocess, tempfile, threading, time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
from PIL import Image

PHONE = os.environ.get("PIXEL_PHONE", "phone")
MODEL = "mlx-community/Qwen3-VL-4B-Instruct-4bit"
VOICE = "Junior"
ACTIONS = ("forward", "left", "right", "back", "turn_around", "wiggle", "nod", "peek", "spin", "shy", "stay")
# spoken to, it can also "push" (ram the thing in front) or do nothing with its body ("stay_put")
MOODS = ("happy", "curious", "sleepy", "sad", "neutral")
PROMPT = """You are Pixel, a small curious pet robot on tank tracks, 25 cm tall. This picture is what your front camera sees right now, from near the floor.
Decide your next small move, like a playful pet exploring the house.
Answer with only one JSON object, no other text:
{{"see": "<what you see, max 6 words>", "ahead": "clear" or "blocked", "look_x": <0-1000, where the most interesting thing is across the picture>, "action": "<one of: forward, left, right, back, turn_around, wiggle, nod, peek, spin, shy, stay>", "mood": "<happy, curious, sleepy, sad or neutral>", "say": "<2 to 4 cute words, or empty>"}}
Rules:
- "ahead" is "clear" only if open floor continues straight ahead for at least half a metre. A wall, furniture leg, box, bed or person close in front means "blocked".
- If blocked, do not pick forward: pick left, right or turn_around.
- If you see a person: be happy, and wiggle or nod to greet them, then come closer or peek.
- If nothing interesting: explore. Mix moves; gestures (wiggle, nod, peek, spin, shy) only now and then.
- Your last moves were: {last}. Do not repeat the same move more than twice in a row."""

PERSON = re.compile(r"\b(person|man|woman|boy|girl|human|someone|face|feet|foot|leg|legs|hand|arm)\b", re.I)
GESTURES = ("wiggle", "nod", "peek", "spin", "shy")
HELLO = ("hi hi!", "hello!", "oh, it's you!", "yay, human!", "play with me!")
MUSING = ("ooh!", "what's that?", "hmm hmm", "la la la", "so much floor!", "wheee!")
BLOCKED = ("uh oh", "hmm, wall", "not that way", "oopsie")


def pet_like(d, last, mem):
    """The model picks where to go; this adds the pet on top: greet people, change mood, gesture now and then,
    make little remarks. The 4B model on its own stayed 'curious' and almost never gestured."""
    now = time.time()
    d["say"] = re.sub(r"[^\x20-\x7e]", "", d["say"]).strip()       # the model sometimes answers in another script
    if DANGER_SEEN.search(d.get("see", "")):
        d.update(action="turn_around", ahead="blocked", mood="sad", say=random.choice(("uh oh, not that way!", "careful!", "too risky!")),
                 danger=True)
        return d
    person = bool(PERSON.search(d.get("see", "")))
    since_gesture = next((i for i, a in enumerate(reversed(last)) if a in GESTURES), 99)
    if person:
        d["mood"] = "happy"
        if now - mem.get("greet", 0) > 45:           # greet, but not every time it looks at you
            mem["greet"], mem["stare"] = now, 0
            d["action"], d["say"] = random.choice(("wiggle", "nod", "wiggle")), random.choice(HELLO)
            d["listen"] = 8                           # then hold still and listen to them
        elif mem.get("stare", 0) < 2:                # still with them: wait quietly, ears open
            mem["stare"] = mem.get("stare", 0) + 1
            d["action"], d["say"], d["listen"] = "stay", "", 7
        else:                                        # nobody spoke: wander off for a while
            mem["stare"] = 0
            d["action"], d["say"] = random.choice(("left", "right")), random.choice(("okay, exploring!", "be right back!"))
    elif d.get("ahead") == "blocked":
        d["mood"] = random.choice(("curious", "sad", "curious"))
        if not d["say"] and random.random() < 0.4:
            d["say"] = random.choice(BLOCKED)
    else:
        d["mood"] = random.choice(("curious", "happy", "curious", "neutral"))
        if since_gesture >= 5 and random.random() < 0.3:     # body language now and then while exploring
            d["action"] = random.choice(("peek", "wiggle", "spin", "peek"))
        if not d["say"] and random.random() < 0.25:
            d["say"] = random.choice(MUSING)
    if d["say"].lower().strip("!. ") in ("hello", "hello there", "hi there") and not person:
        d["say"] = random.choice(MUSING)             # it says hello to walls otherwise
    return d


S = {"running": True, "see": "", "ahead": "", "action": "", "mood": "neutral", "say": "", "think_s": 0.0, "cam": "starting",
     "body": "starting", "left_s": 0, "n": 0, "note": "", "ears": "off", "heard": ""}
heard = queue.Queue()
typed = set()            # orders typed on the page: always meant for it, no wake word needed
ear = {"busy": False, "deaf_until": 0.0, "hearing": False, "floor": 300.0}
TALK = """You are Pixel, a small playful pet robot on tank tracks. The picture is what your camera sees right now.
Your human just said to you: "{text}"
Answer with only one JSON object, no other text:
{{"say": "<your short cute reply, max 8 words>", "action": "<one of: forward, left, right, back, turn_around, wiggle, nod, peek, spin, shy, stay>", "mood": "<happy, curious, sleepy, sad or neutral>"}}
Pick the action that does what they asked: come / come here = forward; go back = back; turn left = left; turn right = right; turn around = turn_around; stop, stay, wait or sit = stay; dance or spin = spin; a greeting or praise = wiggle; a question = nod, and answer it in "say". If they did not ask you to move, use nod, wiggle or stay, never forward. Use plain words only, no emoji."""
PHANTOM = re.compile(r"^(thank you( very much| so much)?|thanks for watching.*|happy new year|i'?m sorry.*|sorry|"
                     r"dont be afraid.*|please subscribe.*|see you (next time|later).*|bye bye|you|oh|and thats all.*|"
                     r"thats all.*|im going to.*|ill see you.*|what are you talking about|oh thats a real thing)$")
NOISE_WORDS = {"", "you", "thank you", "thanks", "thanks for watching", "bye", "okay", "ok", "so", "the", "i", "oh", "uh", "hmm"}
latest = {"img": None, "t": 0.0}
lock = threading.Lock()
stopping = threading.Event()
procs = {}
VIEW = {"flipped": False}     # --flipped: the phone stands upside down (camera at its bottom edge, face turned)
# What the page shows as "activity": what it heard, what went into the mind and came out, what it did. Newest last.
LOG, LOG_N = [], [0]


def log(kind, text):
    LOG_N[0] += 1
    LOG.append({"n": LOG_N[0], "t": time.strftime("%H:%M:%S"), "k": kind, "x": str(text)[:500]})
    del LOG[:-400]


def grid_overlay(img):
    """The user's grid on a picture: floor lines across at 20/30/50/100/200 cm, lines along the floor every 10 cm
    left and right, and a height ruler (10/20/30 cm) standing at each distance; from the camera's height in use."""
    from PIL import ImageDraw
    import mapper as M
    im = img.copy()
    d = ImageDraw.Draw(im)
    H, F, CU, CV = M.CAM_H, M.F_PX, M.CU, M.CV
    uv = lambda x, dd, h=0.0: (CU + F * x / dd, CV + F * (H - h) / dd)
    near = F * H / (639 - CV)
    for k in range(-6, 7):
        d.line([uv(k / 10, dd / 100) for dd in range(int(near * 100) + 1, 301, 5)],
               fill=(255, 255, 255) if k == 0 else (0, 200, 255), width=1)
    for dd in (0.2, 0.3, 0.5, 1.0, 2.0):
        if dd < near:
            continue
        _, v = uv(0, dd)
        d.line([(0, v), (480, v)], fill=(255, 220, 0), width=1)
        d.text((3, v - 12), "%d cm" % round(dd * 100), fill=(255, 220, 0))
        u0, _ = uv(0.05, dd)
        _, vt = uv(0, dd, 0.30)
        d.line([(u0, max(0, vt)), (u0, v)], fill=(255, 120, 200), width=1)
        for hc in (10, 20, 30):
            _, vh = uv(0, dd, hc / 100)
            if 0 <= vh < 640:
                d.line([(u0 - 3, vh), (u0 + 3, vh)], fill=(255, 120, 200), width=1)
                d.text((u0 + 5, vh - 6), str(hc), fill=(255, 120, 200))
    d.line([(0, CV), (480, CV)], fill=(80, 160, 255), width=1)
    return im


def camera(fps):
    """The phone's camera over ssh (cam_pipe.py), newest picture kept."""
    import av
    while not stopping.is_set():
        p = procs["cam"] = subprocess.Popen(["ssh", PHONE, "python ~/body/cam_pipe.py --camera 1 --fps %d" % fps],
                                            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        try:
            dec = av.CodecContext.create("h264", "r")
            dec.thread_type = "SLICE"
            dec.flags |= av.codec.context.Flags.low_delay
            fd = p.stdout.fileno()
            while not stopping.is_set() and (data := os.read(fd, 65536)):
                for packet in dec.parse(data):
                    for f in dec.decode(packet):
                        img = Image.fromarray(np.rot90(f.to_ndarray(format="rgb24"), -1 if VIEW["flipped"] else 1))
                        with lock:
                            latest.update(img=img, t=time.time())
                        S["cam"] = "live"
        except Exception as e:
            S["cam"] = "camera error: %s" % e
        p.kill()
        if not stopping.is_set():
            S["cam"] = "no camera, trying again: " + p.stderr.read().decode(errors="replace").strip()[-120:]
            stopping.wait(4)


def ears():
    """The phone's microphone over ssh -> speech -> text in the `heard` queue. Deaf while the rover moves or
    speaks (motor noise and its own voice); a phrase ends after 0.8 s of quiet."""
    from faster_whisper import WhisperModel
    try:      # small.en on the graphics chip: 0.32 s a phrase (0.94 s on the processor; base.en misheard too much)
        wm = WhisperModel("small.en", device="mps", compute_type="float16")
        wm.transcribe(np.zeros(8000, np.float32), language="en", beam_size=1)
    except Exception:
        wm = WhisperModel("base.en", device="cpu", compute_type="int8")
    FRAME = 19200                                 # 0.1 s of 48 kHz stereo 16-bit
    while not stopping.is_set():
        p = procs["mic"] = subprocess.Popen(["ssh", PHONE, "python ~/body/mic_pipe.py"], stdin=subprocess.DEVNULL,
                                            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        S["ears"] = "listening"
        utter, before, quiet, loud = [], deque(maxlen=3), 0, 0
        while not stopping.is_set():
            b = p.stdout.read(FRAME)
            if len(b) < FRAME:
                break
            x = np.frombuffer(b, np.int16).astype(np.float32).reshape(-1, 2).mean(1).reshape(-1, 3).mean(1)   # mono 16 kHz
            rms = float(np.sqrt((x * x).mean()))
            if ear["busy"] or time.time() < ear["deaf_until"]:
                utter, quiet, loud = [], 0, 0
                before.clear()
                ear["hearing"] = False
                continue
            limit = max(3.0 * ear["floor"], 600.0)
            if rms > limit:
                loud, quiet = loud + 1, 0
            else:
                quiet += 1
                if not utter:
                    ear["floor"] = 0.95 * ear["floor"] + 0.05 * rms
            if not utter and rms <= limit:
                before.append(x)
                continue
            if not utter:
                utter = list(before)
            utter.append(x)
            ear["hearing"] = loud >= 2
            if loud < 2 and quiet >= 3:           # a click, not speech
                utter, quiet, loud = [], 0, 0
                ear["hearing"] = False
            elif quiet >= 5 or len(utter) >= 90:  # the phrase is over: 0.5 s of quiet (or 9 s long)
                sound_in = np.concatenate(utter) / 32768.0
                ear["t_end"] = time.time() - 0.5      # when they stopped talking
                utter, quiet, was_loud, loud = [], 0, loud, 0
                if was_loud >= 4:
                    S["ears"] = "understanding"
                    segs, _ = wm.transcribe(sound_in, language="en", beam_size=1, condition_on_previous_text=False,
                                            initial_prompt="Talking to my robot, Pixel.")
                    # wind and room noise make this recogniser invent phrases: keep only parts it is sure are speech,
                    # drop its well-known inventions and anything that just repeats itself
                    good = [g for g in segs if g.no_speech_prob < 0.45 and g.avg_logprob > -0.9 and g.compression_ratio < 2.2]
                    text = " ".join(g.text.strip() for g in good).strip()
                    plain = re.sub(r"[^a-z ]", "", text.lower()).strip()
                    halves = plain.split()
                    repeats = len(halves) >= 4 and len(set(halves)) <= len(halves) / 2
                    if plain not in NOISE_WORDS and not PHANTOM.search(plain) and not repeats and len(text) > 2:
                        S["heard"] = text
                        heard.put(text)
                    S["ears"] = "listening"
                ear["hearing"] = False
        p.kill()
        S["ears"] = "no microphone, trying again"
        stopping.wait(4)


import mapper
MAP = mapper.Map()


class Body:
    """The order pipe to the phone: one JSON line out, one answer back. Every answer carries the phone's heading,
    and every timed drive is added to the map (MAP) by the measured speed, unless the caller measures it itself."""

    def __init__(self, cap):
        self.p = procs["body"] = subprocess.Popen(["ssh", PHONE, "python ~/body/pet_pipe.py --max %.2f" % cap],
                                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        self.ok, first = False, ""
        for _ in range(20):                       # skip any stray lines before the script's own first answer
            first = self.p.stdout.readline().decode(errors="replace").strip()
            if not first:
                break
            try:
                self.ok = "ready" in json.loads(first)
                break
            except ValueError:
                continue
        S["body"] = first

    lock = threading.Lock()

    def go(self, left, right):
        """Continuous driving: set the track power now. No answer; the phone stops by itself if these stop coming."""
        if NO_TRACKS["on"]:
            return
        if self.ok and self.p.poll() is None:
            with self.lock:
                try:
                    self.p.stdin.write(b'{"go": [%.3f, %.3f]}\n' % (left, right))
                    self.p.stdin.flush()
                except OSError:
                    pass

    def do(self, **order):
        if not self.ok or self.p.poll() is not None:
            return {}
        with self.lock:
            return self._do(order)

    def _do(self, order):
        measured = order.pop("_measured", False)          # the caller works the distance out from the floor
        answer = self._send(order)
        if "heading" in answer:
            MAP.set_heading(answer["heading"])
        if "drive" in order and not measured and answer:
            MAP.drove(order["drive"][0], order["drive"][1], float(order.get("secs", 0.5)))
        return answer

    def _send(self, order):
        moving = any(k in order for k in ("drive", "turn", "gesture"))
        if moving and NO_TRACKS["on"]:
            log("body", "dropped (tracks off): " + json.dumps({k: v for k, v in order.items() if k != "face"}))
            order = {k: v for k, v in order.items() if k not in ("drive", "turn", "gesture")}
            moving = False
            if not order:
                return {}
        if moving or "stop" in order:
            log("body", json.dumps({k: v for k, v in order.items() if k != "face"}))
        if moving:
            ear["busy"] = True
        try:
            if "face" in order:                   # every face order says which way up the screen is
                order = dict(order, face=dict(order["face"], flip=VIEW["flipped"]))
            self.p.stdin.write(json.dumps(order).encode() + b"\n")
            self.p.stdin.flush()
            for _ in range(5):                    # the answer is the next JSON line
                line = self.p.stdout.readline()
                if not line:
                    return {}
                try:
                    return json.loads(line)
                except ValueError:
                    continue
            return {}
        except OSError:
            return {}
        finally:
            if moving:
                ear["deaf_until"] = max(ear["deaf_until"], time.time() + 0.3)
                ear["busy"] = cruise["on"].is_set()

    def close(self):
        try:
            self.p.stdin.write(b'{"stop": true}\n')
            self.p.stdin.flush()
            self.p.stdin.close()
            self.p.wait(timeout=5)
        except (OSError, subprocess.TimeoutExpired):
            self.p.kill()


# ---------------------------------------------------------------- cruising: the fast driving model steers
cruise = {"on": threading.Event(), "task": "move forward", "stuck": False, "why": "stuck", "since": 0.0, "ready": False}
FWD_MIN = 0.63               # the least track power that moves the rover (the follow page's calibration)


def tracks_for(speed, turn, cap):
    """The driving model's (m/s, rad/s left positive) -> (left, right) track power. As in drive.py."""
    if speed < 0.02:
        return 0.0, 0.0
    s, t = speed / 0.3, turn / 0.3 * 0.6
    out = []
    for x in (s - t, s + t):
        x = max(0.0, min(1.0, x))
        out.append(0.0 if x < 0.05 else FWD_MIN + (max(cap, FWD_MIN) - FWD_MIN) * x)
    return out[0], out[1]


DEPTH_ID = "depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf"      # 25 million weights, 99 MB
DEPTH_REV = "8078d68a9c75a972131914f6afd0c1723be0da7f"
STOP_M, EASE_M, CLEAR_M = 0.50, 0.75, 0.70      # centre distance: turn on the spot below STOP, curve away below EASE


def cruiser_depth(body, cap):
    """While cruising: a small depth model looks at every picture (about 25 ms) and the tracks follow open space.

    How far things are comes from the model's depth map, scaled by a spot whose distance is known: the floor at
    the bottom of the picture is 0.42 m ahead (camera 226 mm up, level; with the phone upside down the camera is
    103 mm up and that floor sits higher in the picture). Three sectors (left, centre, right) of the rows around the horizon give the nearest thing in each
    direction; anything close there is an obstacle, because open floor in those rows is over a metre away. The rows
    and the drop test are worked out from the camera's height, so both ways up they mean the same distances.
      centre under 0.50 m (or a side under 0.33 m): turn on the spot toward the more open side until it clears
      centre under 0.85 m: curve toward the more open side
      else: straight ahead
    It also stops for a drop: floor that should be about 0.64 m ahead reading several times farther.
    Measured on saved pictures 2026-12-16: printer, person and chair leg at about half a metre read 0.44-0.51 m;
    open floor reads 1.4 m. Small low things (a matchbox) are below what this can see."""
    import torch
    from transformers import AutoImageProcessor, AutoModelForDepthEstimation
    # Rows of the 640-row picture, from the camera's height. The distances are the ones measured upright on
    # 2026-12-16 (the floor 0.42 m ahead as the scale, the floor 0.64 m ahead for drops); only the rows they sit at
    # move. The obstacle band ends where open floor reads over a metre: 1.05 m ahead upright (66 %), 1.5 m with the
    # phone upside down (55 %), where the depth model reads the floor short (a flipped picture, 2026-12-19: floor
    # 0.2 / 0.3 / 0.5 / 0.8 m read 0.22 / 0.28 / 0.46 / 0.61 m; at 1.5 m it reads 1.1-1.2 m).
    H, F, CV = mapper.CAM_H, mapper.F_PX, mapper.CV
    row = lambda m: (CV + F * H / m) / 640                             # picture row (0..1) of the floor m metres ahead
    REF_ROWS, FLOOR_REF_M = (row(0.45), row(0.39)), 0.42
    BAND_LOW = row(1.05 if H > 0.15 else 1.5)
    DROP_ROWS, DROP_RATIO = (row(0.64) - 25 / 640, row(0.64) + 25 / 640), 3.2
    proc = AutoImageProcessor.from_pretrained(DEPTH_ID, revision=DEPTH_REV)
    net = AutoModelForDepthEstimation.from_pretrained(DEPTH_ID, revision=DEPTH_REV).to("mps").eval()
    cruise["ready"] = True
    ema, spin, spin_t0, ref = None, 0, 0.0, None
    sent, sent_t, asked_t = (0.0, 0.0), 0.0, 0.0      # the last track power sent and when: for the map
    while not stopping.is_set():
        if not cruise["on"].is_set():
            ema, spin, ref, sent_t = None, 0, None, 0.0
            time.sleep(0.03)
            continue
        t0 = time.time()
        img, t = frame()
        if img is None or t0 - t > 0.6:           # no fresh picture: send nothing, the phone stops the tracks
            sent_t = 0.0
            time.sleep(0.02)
            continue
        x = proc(images=img.resize((294, 392)), return_tensors="pt", do_resize=False)["pixel_values"].to("mps")
        with torch.no_grad():
            d = net(pixel_values=x).predicted_depth[0].float().cpu().numpy()
        h, w = d.shape
        floor = max(float(np.median(d[int(h * REF_ROWS[0]):int(h * REF_ROWS[1]), int(w * .4):int(w * .6)])), 1e-3)
        band = d[int(h * .40):int(h * BAND_LOW)]
        now = np.array([np.percentile(band[:, int(w * a):int(w * b)], 10) for a, b in ((0, .33), (.33, .67), (.67, 1))]) * (FLOOR_REF_M / floor)
        ema = now if ema is None else 0.5 * ema + 0.5 * now
        left_m, centre_m, right_m = (float(v) for v in ema)
        drop = float(np.median(d[int(h * DROP_ROWS[0]):int(h * DROP_ROWS[1]), int(w * .4):int(w * .6)])) / floor > DROP_RATIO
        S["distances"] = "left %.1f  centre %.1f  right %.1f m%s" % (left_m, centre_m, right_m, "  DROP?" if drop else "")
        if drop:
            cruise["why"], cruise["stuck"] = "drop", True
            left = right = 0.0
        elif spin or centre_m < STOP_M or min(left_m, right_m) < 0.33:
            if not spin:
                spin, spin_t0 = (1 if left_m >= right_m else -1), t0          # toward the more open side
            if centre_m > CLEAR_M and min(left_m, right_m) > 0.45:
                spin = 0                                                      # clear again: carry on
                left = right = cap
            elif t0 - spin_t0 > 8.0:
                cruise["why"], cruise["stuck"] = "boxed in", True            # turning did not find a way out
                left = right = 0.0
            elif (t0 - spin_t0) % 0.95 < 0.55:   # turning in bursts with pauses (see phone/pet_pipe.py): sharp pictures
                left, right = -0.92 * spin, 0.92 * spin
            else:
                left = right = 0.0
        elif centre_m < EASE_M:
            left, right = (0.0, cap) if left_m >= right_m else (cap, 0.0)     # curve toward the open side
        else:
            left = right = cap
        if sent_t:
            MAP.drove(sent[0], sent[1], min(0.3, t0 - sent_t))
        if cruise["on"].is_set():
            body.go(left, right)
            sent, sent_t = (left, right), t0
        else:
            sent_t = 0.0
        if not spin:
            MAP.saw(left_m, centre_m, right_m)
        if t0 - asked_t > 0.5:                     # where it is facing now
            asked_t = t0
            body.do(heading=True)
        S["tracks"] = "%.2f / %.2f" % (left, right)
        if ref is None or t0 - ref[0] > 1.5:      # driving forward but the picture is not changing: stuck
            if ref is not None and left > 0 and right > 0 and changed(ref[1], img) < 1.5:
                cruise["why"], cruise["stuck"] = "stuck", True
            ref = (t0, img)
        time.sleep(max(0.0, 0.08 - (time.time() - t0)))


def cruise_start():
    if cruise["ready"] and not cruise["on"].is_set() and not NO_TRACKS["on"]:
        cruise["stuck"], cruise["why"] = False, "stuck"
        cruise["since"] = time.time()
        ear["busy"] = True                        # motor noise: deaf while it drives
        cruise["on"].set()


def cruise_stop(body):
    if cruise["on"].is_set():
        cruise["on"].clear()
        time.sleep(0.12)                          # let the driving thread finish its current answer
        body.do(stop=True)
        ear["deaf_until"] = time.time() + 0.35
        ear["busy"] = False
        S["tracks"] = "0 / 0"


sounds = {}
HERE = os.path.dirname(os.path.abspath(__file__))
KOKORO_VOICE = "af_heart"      # a warm, natural female voice
voice = {"kokoro": None, "tried": False}


def sound(text):
    """A few words as a small WAV for the phone's speaker: (base64, seconds). Uses the neural voice (Kokoro,
    fetched by get-voice.sh) when it is there, the Mac's built-in voice otherwise."""
    if text in sounds:
        return sounds[text]
    if not voice["tried"]:
        voice["tried"] = True
        try:
            from kokoro_onnx import Kokoro
            voice["kokoro"] = Kokoro(os.path.join(HERE, "models", "kokoro-v1.0.onnx"), os.path.join(HERE, "models", "voices-v1.0.bin"))
        except Exception as e:
            print("neural voice not available (%s): using the Mac's own voice" % e, flush=True)
    if voice["kokoro"] is not None:
        import wave
        samples, rate = voice["kokoro"].create(text, voice=KOKORO_VOICE, speed=1.05, lang="en-us")
        pcm = (np.clip(samples, -1, 1) * 32767 * 0.95).astype(np.int16)
        b = io.BytesIO()
        with wave.open(b, "wb") as w:
            w.setnchannels(1); w.setsampwidth(2); w.setframerate(rate); w.writeframes(pcm.tobytes())
        out = (base64.b64encode(b.getvalue()).decode(), len(pcm) / rate)
    else:
        d = tempfile.mkdtemp()
        subprocess.run(["say", "-v", VOICE, "-r", "190", "--file-format=WAVE", "--data-format=LEI16@22050",
                        "-o", d + "/s.wav", text], check=True)
        raw = open(d + "/s.wav", "rb").read()
        out = (base64.b64encode(raw).decode(), len(raw) / 44100)
    if len(sounds) < 200:
        sounds[text] = out
    return out


said_by_me = deque(maxlen=8)        # its own recent lines: the microphone hears them too


def own_voice(text):
    """True when what the microphone heard is (nearly) one of its own recent lines."""
    import difflib
    a = re.sub(r"[^a-z ]", "", text.lower()).strip()
    return bool(a) and any(difflib.SequenceMatcher(None, a, re.sub(r"[^a-z ]", "", b.lower()).strip()).ratio() > 0.7
                           or (len(a) > 3 and a in b.lower()) for b in said_by_me)


def speak(body, text):
    said_by_me.append(text)
    b64, secs = sound(text)
    ear["deaf_until"] = time.time() + secs + 0.5      # its own voice: deaf for as long as the sound lasts
    body.do(sound=b64)


def frame():
    with lock:
        return latest["img"], latest["t"]


def said():
    """Everything said since the last look, joined in order, and whether any of it was typed on the page.
    A pause in the middle of talking ends a phrase, so this keeps collecting while the person carries on:
    it returns once 0.9 s have passed since they last made a sound."""
    parts, t_part, t0 = [], 0.0, time.time()
    while time.time() - t0 < 15:
        while not heard.empty():
            parts.append(heard.get())
            t_part = time.time()
        if not parts:
            return None, False
        if ear["hearing"] or S["ears"] == "understanding":
            t_part = time.time()                  # still talking, or the last bit is being worked out
        elif time.time() - t_part > 0.15 and time.time() - ear.get("t_end", 0) > 0.9:
            break
        time.sleep(0.03)
    was_typed = any(x in typed for x in parts)
    for x in parts:
        typed.discard(x)
    return " ".join(parts), was_typed


def changed(a, b):
    """How different two pictures are (0 = the same): mean brightness change on a small grey copy."""
    x, y = (np.asarray(i.convert("L").resize((48, 64)), np.float32) for i in (a, b))
    return float(np.abs(x - y).mean())


def decide(model, processor, img, last, tmp):
    from mlx_vlm import generate
    from mlx_vlm.prompt_utils import apply_chat_template
    img.save(tmp, "JPEG", quality=85)
    prompt = apply_chat_template(processor, model.config, PROMPT.format(last=", ".join(last[-4:]) or "none"), num_images=1)
    res = generate(model, processor, prompt, image=[tmp], max_tokens=90, temperature=0.4, verbose=False)
    text = res.text if hasattr(res, "text") else str(res)
    m = re.search(r"\{.*?\}", text, re.S)
    try:
        d = json.loads(m.group(0)) if m else {}
    except ValueError:
        d = {}
    if d.get("action") not in ACTIONS:
        d["action"] = "peek"
    if d.get("mood") not in MOODS:
        d["mood"] = "curious"
    d["say"] = str(d.get("say") or "")[:40]
    return d


ORDERS = [  # first match wins: stopping first, then hitting, then the rest
    (r"\b(stop|stay|wait|sit|freeze|ruko|don'?t move|do not move|hold on)\b", "stay"),
    (r"\b(arm|hand)s? (down|rest)\b|\b(fold|put down|lower|rest) (your )?(arm|hand)\b", "arm_rest"),
    (r"\b(wave|waving|bye.?bye)\b", "arm_wave"),
    (r"\b(raise|lift|put up|hold up)\b.*\b(arm|hand)\b|\b(hands? up|arm up|high five)\b", "arm_up"),
    (r"\b(point|show me your (arm|hand))\b", "arm_point"),
    (r"\btouch\w*\b", "arm_touch"),
    (r"\b(let (it )?go|give (it|that|this) back|release|drop it|open (your )?(claws?|hand))\b", "arm_release"),
    (r"\b(take (this|it|that)|here you go|here,? take|grab|catch|hold (this|it|that))\b", "arm_grab"),
    (r"\b(hit|push|smash|ram|charge|bump|attack|kick|knock|head.?on|move (it|this|that))\b", "push"),
    (r"\b(pick|grab|lift|carry|fetch|bring|take)\b", "push"),          # the arm cannot pick yet: the nearest it can do
    (r"\b(turn around|u.?turn)\b", "turn_around"),
    (r"\b(turn|go|look|move|rotate)\b.*\bleft\b|^\W*left\W*$", "left"),
    (r"\b(turn|go|look|move|rotate)\b.*\bright\b|^\W*right\W*$", "right"),
    (r"\b(go back\w*|backwards?|back up|back off|move back|get back|step back|reverse|go away|shoo)\b", "back"),
    (r"\b(come|closer|follow me)\b", "come"),
    (r"\b(explor\w*|navigat\w*|wander\w*|roam\w*|go around|look around|go on|keep going|carry on|go ahead|forward)\b", "explore"),
    (r"\b(do not|don'?t|stop) (turn\w*|spin\w*|mov\w*|driv\w*)\b", "stay"),
    (r"\b(spin|dance|twirl)\b", "spin"),
    (r"\b(good (boy|girl|job|robot)|well done|love you|cute|hi|hello|hey)\b", "wiggle")]
LOOKING = re.compile(r"\b(see|seeing|sight|look|looking|view|what is (this|that|it)|what's (this|that|it)|who|where|"
                     r"colou?r|in front|show|object|thing|around you|camera|describe|notice|find)\b", re.I)
SAY = ('You are Pixel, a cheerful, curious little pet robot who lives in this house with your human. '
       'Your body: tank tracks, a camera, a phone for a face, and one slow arm that can wave, raise its hand and '
       'point. You can drive, turn, spin, and push or bump things with your body. Your arm cannot pick up, grab or '
       'carry anything yet: if asked to, say so and push the thing instead. When they ask for something physical, '
       'do it with your body, do not only talk. '
       'When they ask a question, answer it. '
       '{seen}{before}Now your human says: "{text}".\n'
       'First choose what your body does, one word from this list:\n'
       'push (drive straight into the thing in front, to hit, bump, smash or move it), come (go to your human), '
       'explore (drive around on your own), '
       'back, left, right, turn_around, spin (dance), wiggle (happy greeting), nod (yes), stay (stop and wait), '
       'arm_wave (wave your arm), arm_up (raise your hand), arm_point (point forward with your arm), '
       'arm_rest (put your arm down), arm_touch (drive up to the thing and touch it with your claws), '
       'none (only talk).\n'
       'Then what you say out loud to your human: one short, natural sentence, at most 12 words. Talk to them; do not '
       'narrate or describe your tracks. Say something new each time. No brackets, no emoji.\n'
       'Answer on one line, the body word, a colon, then the sentence. Examples:\n'
       'push: Okay, here I come, watch this!\n'
       'none: I am doing great, thanks for asking!\n'
       'left: Sure, turning left.')
SPOKEN = ("push", "come", "explore", "forward", "back", "left", "right", "turn_around", "spin", "wiggle", "nod", "stay", "none",
          "arm_wave", "arm_up", "arm_point", "arm_rest", "arm_touch", "arm_grab", "arm_release")
WAKE = re.compile(r"\b(pi+x+e*l+s?|pickle|robot|buddy|hi|hello|hey|good (morning|evening|night))\b", re.I)
ALWAYS = re.compile(r"\b(stop|stay|freeze|ruko)\b", re.I)      # obeyed even when it was not being talked to
FRESH = ("Hmm, tell me more!", "Okay!", "Oh, really?", "I'm listening!", "Say that again?")
talk = []          # the last few things said, for context


def answer(model, processor, img, text, tmp):
    """What Rover says and does when spoken to. Built for speed: the order (if any) is matched by words at once,
    and the model only writes the spoken sentence, without the picture unless the question is about seeing."""
    from mlx_vlm import generate
    from mlx_vlm.prompt_utils import apply_chat_template
    low = text.lower()
    if DANGER_SAID.search(low) and not ALWAYS.search(low):
        say = random.choice(NO_WAY)
        talk.append((text[:80], say))
        return {"say": say, "action": "stay_put", "mood": "sad", "ahead": "blocked", "see": "REFUSED (danger): " + text}
    keyword = next((a for pat, a in ORDERS if re.search(pat, low)), None)
    look = bool(LOOKING.search(low))
    if look:
        img.save(tmp, "JPEG", quality=85)

    def one(history, heat):
        pr = SAY.format(text=text.replace('"', "'"), seen="The picture is what your camera sees right now. " if look else "",
                        before="".join('Earlier they said "%s" and you answered "%s". ' % t for t in talk[-2:]) if history else "")
        pr = apply_chat_template(processor, model.config, pr, num_images=1 if look else 0)
        res = generate(model, processor, pr, image=[tmp] if look else None, max_tokens=32, temperature=heat, verbose=False)
        raw = (res.text if hasattr(res, "text") else str(res)).replace("\u2019", "'").replace("\u2018", "'").replace("\u2014", ", ")
        out = re.sub(r"[^\x20-\x7e]", "", raw).strip().split("\n")[0]
        # the model writes "push: sentence", "push sentence" or even "stayI'm here": take a leading action word off
        out = re.sub(r"^\W*action\s*:\s*", "", out, flags=re.I)
        act_word, words, low_out = None, out, out.lower().lstrip(" \"'*")
        for w in sorted(SPOKEN + ("turn_left", "turn_right", "turn left", "turn right", "turn around"), key=len, reverse=True):
            if low_out.startswith(w):
                act_word = {"turn_left": "left", "turn right": "right", "turn_right": "right", "turn left": "left",
                            "turn around": "turn_around"}.get(w, w)
                words = out.lstrip(" \"'*")[len(w):].lstrip(" :-")
                break
        words = words.strip().strip('"')
        return act_word, re.sub(r"\s*[\(\[\*][^\)\]\*]*[\)\]\*]\s*", " ", words).strip()[:90] or "Hmm?"

    def stale(x):     # the same as, or nearly the same as, one of its last few replies
        import difflib
        return any(difflib.SequenceMatcher(None, x.lower(), old.lower()).ratio() > 0.75 for _, old in talk[-4:])

    chosen, say = one(True, 0.6)
    if stale(say):    # this small model copies its own earlier lines: ask again without them, then give up politely
        chosen2, say = one(False, 0.9)
        chosen = chosen or chosen2
        if stale(say):
            say = random.choice([f for f in FRESH if not stale(f)] or FRESH)
    # the body: "stop" words always win; else what the model chose; else the word list; else just a nod
    question = bool(re.match(r"\W*(what|who|where|why|how|when|which|is|are|do|does|did|can you tell|tell me)\b", low))
    if keyword:
        action = keyword                      # a clear order: the word list is surer than this small model
    elif question:
        action = "stay_put"                   # a question: answer it, do not drive off
    else:
        action = chosen or "nod"
    if action == "forward":
        action = "explore"
    deg = 90
    m = re.search(r"\b(\d{1,3})\s*(degrees?|deg)?\b", low)
    if m and 5 <= int(m.group(1)) <= 360:
        deg = int(m.group(1))
    elif re.search(r"\b(little|bit|slightly|slight|small)\b", low):
        deg = 30
    if action == "none" or (action == "stay" and keyword != "stay"):
        action = "stay_put"       # only talking; a real "stop / stay" order is the keyword case above
    talk.append((text[:80], say))
    return {"say": say, "action": action, "mood": "happy", "ahead": "clear", "see": "heard: " + text, "deg": deg}


NO_TRACKS = {"on": False}
# Never, whatever it is told or however clear the model thinks the way is: stairs, edges, drops, water, fire.
DANGER_SAID = re.compile(r"\b(stairs?|staircase|steps?|downstairs|upstairs|jump|fall|edge|ledge|cliff|drop|roof|balcony|"
                         r"railing|off the|water|pool|pond|drain|fire|stove|road|street|traffic)\b", re.I)
DANGER_SEEN = re.compile(r"\b(stairs?|staircase|steps?|stairwell|edge|ledge|cliff|drop|drop-off|hole|pit|balcony|railing|"
                         r"water|pool|pond|drain|fire|flame|stove|road|street)\b", re.I)
NO_WAY = ("No way, that's dangerous for me!", "Nope, I could fall and break!", "I'm staying away from that, it's not safe.")
POINT = ('Point to the {t} in the image. If it is not in the image answer {{"point_2d": null}}. '
         'Answer with only JSON: {{"point_2d": [x, y]}}')     # the wording that scored 14 of 14 in the pointing test
FILLER = (r"\b(the|that|this|those|these|a|an|it|up|over|down|please|pixel|in front|of|you|your|now|there|just|and|"
          r"head on|hard|again|with|me|for|go|ahead|can|will|to|right|into|at|towards?)\b")


def target_of(text):
    """The thing named in an order like 'ram that yellow box': the words after the verb, without the small words."""
    t = re.sub(r"[^a-z0-9 ]", " ", text.lower())
    m = re.search(r"\b(hit|ram|smash|push|bump|kick|knock|move|attack|charge|pick|grab|lift|carry|take|bring|fetch|get)\b(.*)", t)
    rest = " ".join(re.sub(FILLER, " ", m.group(2) if m else t).split())
    return rest if len(rest) >= 3 and rest not in ("thing", "object", "stuff") else "nearest object on the floor"


def point_at(model, processor, img, text, tmp, target=None):
    """Where in the picture the thing they mean is: (x, y) from 0 to 1, or None."""
    from mlx_vlm import generate
    from mlx_vlm.prompt_utils import apply_chat_template
    img.save(tmp, "JPEG", quality=85)
    pr = apply_chat_template(processor, model.config, POINT.format(t=target or target_of(text)), num_images=1)
    res = generate(model, processor, pr, image=[tmp], max_tokens=24, temperature=0.0, verbose=False)
    m = re.search(r"\[([^\]]*)\]", res.text if hasattr(res, "text") else str(res))
    nums = [float(n) for n in re.findall(r"-?\d+(?:\.\d+)?", m.group(1))] if m else []
    if len(nums) >= 4:
        return (nums[0] + nums[2]) / 2000, (nums[1] + nums[3]) / 2000
    return (nums[0] / 1000, nums[1] / 1000) if len(nums) >= 2 else None


def go_hit(body, model, processor, text, tmp, fwd, ram=True, target=None):
    """Told to hit or push something: find it in the picture, turn to face it, drive up to it, ram it.
    Looks again after every step; a spoken "stop" between steps ends it.
    ram=False is "come to me": the same, toward the person, stopping when close or when a step changes nothing."""
    import math
    if NO_TRACKS["on"]:
        return "voice only: tracks off (would have gone to hit it)"
    seen, looked = False, 0
    want = target or (None if ram else "person")      # None: work the thing out from the words
    name = want or target_of(text)
    for step in range(16):
        if any(ALWAYS.search(t) for t in list(heard.queue)):
            return "stopped on the way"
        time.sleep(0.45)                           # a still, sharp picture after the last move
        img, _ = frame()
        pt = point_at(model, processor, img, text, tmp, target=want) if img is not None else None
        if pt is None:
            if not seen and looked < 7:            # not found yet: turn 50 degrees and look again, all the way round
                looked += 1
                S["note"] = "looking for the %s (%d of 7)" % (name, looked)
                print("   " + S["note"], flush=True); log("note", S["note"])
                if looked == 1:
                    speak_cb("Hmm, where's the %s?" % name)
                body.do(face={"aim": None, "mood": "curious"})
                body.do(turn=50)
                continue
            if not seen:
                body.do(face={"aim": None, "mood": "sad"})
                return "looked all the way round but could not see the %s" % name
            break                                  # it slipped under the camera: right in front now
        if not seen:
            speak_cb(random.choice(("Found it!", "There you are!", "Gotcha!")))
        seen = True
        x, y = pt
        bearing = math.degrees(math.atan((x - 0.5) * 480 / 474))      # to the right is positive
        S["note"] = "target %+.0f deg, %s" % (bearing, "close" if y > 0.72 else "ahead")
        print("   " + S["note"], flush=True); log("note", S["note"])
        body.do(face={"aim": max(-1.0, min(1.0, -(x - 0.5) * 2)), "mood": "curious"})
        if abs(bearing) > 22:
            body.do(turn=-bearing)                 # far off to one side: turn on the spot (its smallest turn is ~13 deg)
            continue                               # look again after turning
        if y > (0.72 if ram else 0.8) and abs(bearing) < 12:
            break                                  # low in the picture and in front: right ahead of the tracks
        # nearly lined up: drive on and steer, the track on the far side a little faster (right of centre: left faster)
        k = max(-0.15, min(0.15, bearing / 22.0 * 0.15))
        body.do(drive=[min(1.0, fwd + k), min(1.0, fwd - k)], secs=0.8 if y > 0.6 else 1.0)
        time.sleep(0.25)
        after, _ = frame()
        if not ram and after is not None and changed(img, after) < 2.0:
            break                                  # the step changed nothing: it has arrived (or is against something)
    if not ram:
        body.do(face={"aim": None, "mood": "happy"})
        return ("reached the %s" % want) if seen else ("looked around but could not see the %s" % want)
    body.do(face={"mood": "happy", "turn": 0})
    body.do(drive=[0.95, 0.95], secs=1.8)          # the ram
    time.sleep(0.2)
    body.do(drive=[-fwd, -fwd], secs=0.4)
    body.do(face={"aim": None, "mood": "happy"})
    return "rammed the %s" % name


speak_cb = lambda text: None      # main() sets this: say a few words while busy (find the bottle, found it)

BOX = ('Find the {t} in the image. If it is not in the image answer {{"bbox_2d": null}}. '
       'Answer with only JSON: {{"bbox_2d": [x1, y1, x2, y2]}}')


def box_of(model, processor, img, tmp, target):
    """The thing's box in the picture, (left, top, right, bottom) each from 0 to 1, or None."""
    from mlx_vlm import generate
    from mlx_vlm.prompt_utils import apply_chat_template
    img.save(tmp, "JPEG", quality=85)
    pr = apply_chat_template(processor, model.config, BOX.format(t=target), num_images=1)
    res = generate(model, processor, pr, image=[tmp], max_tokens=40, temperature=0.0, verbose=False)
    m = re.search(r"\[([^\]]*)\]", res.text if hasattr(res, "text") else str(res))
    nums = [float(n) for n in re.findall(r"-?\d+(?:\.\d+)?", m.group(1))] if m else []
    if len(nums) < 4:
        return None
    x1, y1, x2, y2 = (v / 1000 for v in nums[:4])
    return min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2)


def where_box(box):
    """A box -> (m ahead of the camera to the thing's near foot, m right of the camera's line to its middle, its height
    and width in m), from the floor under it (the user's grid: rows give distance, columns sideways, the top height).
    None when its foot is not on the floor the camera sees (cut off at the bottom: closer than about 15 cm)."""
    H, F, CV = mapper.CAM_H, mapper.F_PX, mapper.CV
    foot = box[3] * 640
    if box[3] > 0.985 or foot < CV + 6:
        return None
    d = F * H / (foot - CV)
    x = ((box[0] + box[2]) / 2 * 480 - 240) * d / F
    w = (box[2] - box[0]) * 480 * d / F
    h = H + (CV - box[1] * 640) * d / F
    return d, x, h, w


# Where the claws touch, worked out with body/phone/arm.py (the base 23.7 degrees in, the claws creeping forward at
# 12-15 cm up along a line through 4 cm right of the camera's line, 7.5 cm in front of the phone): the thing's near
# side must end up there, its middle about 2.4 cm right of the camera's line.
TOUCH_AHEAD, TOUCH_RIGHT, TOUCH_YAW = 0.0725, 0.024, 63.0   # yaw 63 / 15 cm / 8-13 cm out touched the vase (2026-12-19)


def touch_thing(body, model, processor, text, tmp, fwd, target):
    """Drive up to a named thing and touch it with the claws: find its box, turn until it sits a little right of the
    camera's line, drive (measured) until its near side is 7.5 cm in front of the phone, then the arm creeps forward
    into it at the height that suits it. The last ~8 cm are driven blind: closer than 15 cm its foot leaves the
    picture."""
    import math
    if not VIEW["flipped"]:
        return "touch needs the phone upside down (--flipped): upright, the camera cannot see the floor close enough"
    last, looked = None, 0
    for step in range(14):
        if any(ALWAYS.search(t) for t in list(heard.queue)):
            return "stopped on the way"
        time.sleep(0.45)
        img, _ = frame()
        box = box_of(model, processor, img, tmp, target) if img is not None else None
        if box is None:
            if last is not None:
                break                                   # it slipped under the camera: as close as seeing allows
            looked += 1
            if looked > 7:
                return "looked all the way round but could not see the %s" % target
            S["note"] = "looking for the %s (%d of 7)" % (target, looked)
            body.do(face={"aim": None, "mood": "curious"})
            body.do(turn=45)
            continue
        w = where_box(box)
        if w is None:
            if last is None:                            # already right in front, too close to judge by the floor
                xm = (box[0] + box[2]) / 2
                if abs(xm - 0.55) > 0.2:                # well off to one side: turn toward it and look again
                    if NO_TRACKS["on"]:
                        return "the %s is off to one side and the tracks are off: put it right in front of me" % target
                    body.do(turn=-math.degrees(math.atan((xm - 0.5) * 480 / 474)))
                    continue
                print("   the %s is right in front: reaching from here" % target, flush=True)
                log("note", "the %s is right in front: reaching from here, no driving" % target)
                top = box[1] * 640                      # high in the picture: a tall thing, touch it at 15 cm
                ok, last_line = arm_run("touch %.1f %d 80 130" % (TOUCH_YAW, 150 if top < 250 else 125), 240)
                body.do(face={"mood": "happy" if ok else "sad", "aim": None})
                return "touch: %s" % last_line
            break                                       # its foot is under the camera: use the last good look
        d, x, h, wide = last = w
        if NO_TRACKS["on"]:
            return ("the %s is %.0f cm away and the tracks are off: I can only reach things right in front of me, "
                    "about 10 cm from my face" % (target, d * 100))
        S["note"] = "%s: %.0f cm ahead, %+.0f cm sideways, %.0f cm tall, %.0f cm wide" % (target, d * 100, x * 100, h * 100, wide * 100)
        print("   " + S["note"], flush=True); log("note", S["note"])
        body.do(face={"aim": max(-1.0, min(1.0, -x / max(d, 0.1) * 2)), "mood": "curious"})
        off = math.degrees(math.atan2(x - TOUCH_RIGHT, d + wide / 2))
        if abs(off) > 5:
            body.do(turn=-off)                          # right of where it should be: turn right (negative)
            continue
        go = d - TOUCH_AHEAD
        if go > 0.18:
            drive_measured(body, min(go - 0.10, 0.35), fwd)
            continue
        break
    if last is None:
        return "could not see the %s" % target
    d, x, h, wide = last
    go = d - TOUCH_AHEAD
    if go > 0.02:
        moved, note = drive_measured(body, go, fwd)
        print("   last bit, blind: %.0f of %.0f cm%s" % (moved * 100, go * 100, "; " + note if note else ""), flush=True)
    z = int(max(120, min(150, h * 1000 * 0.8)))
    S["note"] = "touching the %s at %d mm up" % (target, z)
    print("   " + S["note"], flush=True); log("note", S["note"])
    speak_cb("Let me touch it.")
    body.do(face={"mood": "curious", "aim": 0.4})
    ok, last_line = arm_run("touch %.1f %d 80 130" % (TOUCH_YAW, z), 240)
    body.do(face={"mood": "happy" if ok else "sad", "aim": None})
    return "touch: %s" % last_line


def describe(model, processor, img, tmp, question=""):
    """A fresh, fuller description of the camera view in words, for when they ask what it sees. Made by the
    local model, so the picture itself never leaves the Mac."""
    from mlx_vlm import generate
    from mlx_vlm.prompt_utils import apply_chat_template
    img.save(tmp, "JPEG", quality=85)
    pr = apply_chat_template(processor, model.config,
                             "Describe what this camera picture shows, in two plain sentences: the main objects and people, "
                             "their colours, and where they are (left, right, near, far). Only what is really visible."
                             + (' Then, in one more sentence, answer this from the picture: "%s"' % question.replace('"', "'")
                                if question else ""),
                             num_images=1)
    res = generate(model, processor, pr, image=[tmp], max_tokens=110, temperature=0.0, verbose=False)
    return re.sub(r"\s+", " ", res.text if hasattr(res, "text") else str(res)).strip()[:600]


def drive_measured(body, metres, fwd):
    """Drives this far (negative: backwards) in chunks of up to 1.5 s, measuring each chunk from the floor
    (mapper.floor_moved) when it can and from the speed model when it cannot. Stops early if a chunk changes
    nothing in the picture (pushing against something). Returns (metres really moved, note)."""
    sign, done = (1 if metres >= 0 else -1), 0.0
    speed = max(0.05, mapper.track_speed(fwd))
    for _ in range(15):
        left_m = abs(metres) - abs(done)
        if left_m < 0.05:
            break
        secs = min(1.5, left_m / speed)
        pic0, _ = frame()
        body.do(drive=[sign * fwd, sign * fwd], secs=secs, _measured=True)
        time.sleep(0.25)
        pic1, _ = frame()
        got = mapper.floor_moved(pic0, pic1) if pic0 is not None and pic1 is not None else None
        if got and (got[0] > 0) == (sign > 0):
            MAP.move(got[0], got[1])
            done += got[0]
        else:
            MAP.drove(sign * fwd, sign * fwd, secs)
            done += sign * speed * secs
        if pic0 is not None and pic1 is not None and changed(pic0, pic1) < 2.0:
            return done, "stopped: something is in the way"
    return done, ""


def drive_to(body, x, y, fwd, why=""):
    """Turns toward the point and drives to it, correcting the direction on the way. Refuses to drive when the
    phone's direction sensor is not answering: without it the map cannot know which way it is facing, and on
    2026-12-18 that sent it back and forth across the room. Never drives more than the first distance plus 30 cm."""
    budget = MAP.route_to(x, y)[1] + 0.3
    for _ in range(6):
        turn, dist = MAP.route_to(x, y)
        if dist < 0.12:
            return "arrived%s" % why
        if budget <= 0.05:
            return "stopped: drove as far as the place should be, about %.1f m short by the map" % dist
        r = body.do(turn=turn) if abs(turn) > 10 else body.do(heading=True)
        if "heading" not in r or r.get("by", "sensor") != "sensor":
            return "did not go: the direction sensor is not answering, so I would not know where I am"
        moved, note = drive_measured(body, min(dist, 1.0, budget), fwd)
        budget -= abs(moved)
        if note:
            return note
        if any(ALWAYS.search(t) for t in list(heard.queue)):
            return "stopped when told to"
    return "got about %.1f m from it%s" % (MAP.route_to(x, y)[1], why)


# The arm: each task runs on the phone as ~/body/arm.py (its safety gate checks every step from the board's real
# numbers, 5 degrees a second, and it parks at the end). One task at a time, in the background, so talking goes on.
ARM = {"busy": False, "task": ""}
ARM_TASKS = {"arm_wave": ("wave", 95), "arm_up": ("up", 60), "arm_point": ("point", 70), "arm_rest": ("park", 40)}
TRACK_MOVES = ("push", "come", "go_to", "go_place", "go_back", "left", "right", "turn_around", "forward", "back",
               "spin", "wiggle", "nod", "peek", "shy")


def arm_task(what):
    """Starts an arm task in the background, or queues it (two at most) behind the one running."""
    task, secs = ARM_TASKS[what]
    if ARM["busy"]:
        q = ARM.setdefault("queue", [])
        if len(q) >= 2 or (q and q[-1] == what) or ARM["task"] == task:
            return "arm busy (%s): %s not added" % (ARM["task"], task)
        q.append(what)
        return "arm: %s queued after %s" % (task, ARM["task"])
    ARM.update(busy=True, task=task)
    threading.Thread(target=_arm_worker, args=(what,), daemon=True).start()
    return "arm: %s started (about %d s)" % (task, secs)


def _arm_worker(what):
    while what:
        task, secs = ARM_TASKS[what]
        ARM["task"] = task
        S["arm"] = "%s: starting" % task
        last = ""
        try:
            p = subprocess.Popen(["ssh", "-o", "ConnectTimeout=10", PHONE, "python ~/body/arm.py %s" % task],
                                 stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            procs["arm"] = p
            for line in p.stdout:
                last = line.strip()[:160] or last
                S["arm"] = "%s: %s" % (task, last)
                if line.strip():
                    log("arm", "%s: %s" % (task, line.strip()))
            p.wait(timeout=secs + 120)
            ok = p.returncode == 0
            S["arm"] = "%s %s: %s" % (task, "done" if ok else "STOPPED", last)
        except Exception as e:
            ok = False
            S["arm"] = "%s: error %s" % (task, e)
        print("   arm: " + S["arm"], flush=True)
        q = ARM.setdefault("queue", [])
        what = q.pop(0) if (ok and q) else None
        if not ok:
            q.clear()                       # a stopped or refused task cancels what was waiting behind it
    ARM.update(busy=False, task="")


def arm_run(args, secs):
    """Runs ~/body/arm.py ARGS on the phone and waits for it: (finished cleanly, its last line)."""
    if ARM["busy"]:
        return False, "arm busy (%s)" % ARM["task"]
    ARM.update(busy=True, task=args.split()[0])
    last = ""
    try:
        p = subprocess.Popen(["ssh", "-o", "ConnectTimeout=10", PHONE, "python ~/body/arm.py %s" % args],
                             stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        procs["arm"] = p
        for line in p.stdout:
            last = line.strip()[:160] or last
            S["arm"] = "%s: %s" % (args.split()[0], last)
            if line.strip():
                log("arm", "%s: %s" % (args.split()[0], line.strip()))
        p.wait(timeout=secs + 60)
        return p.returncode == 0, last
    except Exception as e:
        return False, "error %s" % e
    finally:
        ARM.update(busy=False, task="")


OFFER = ('Is a human hand visible in the image, holding an object out toward the camera as if handing it over? '
         'The yellow claws and the yellow arm in the image belong to the camera itself: they are not an object being '
         'handed over. If a hand is offering something, answer {"offer": "<short name of the object>"}; otherwise '
         'answer {"offer": null}. Answer with only JSON.')
BETWEEN = ('Look at the two yellow claws close to the camera. Is the {t} between them, close enough to be gripped? '
           'Answer with only yes or no.')


def ask_vlm(model, processor, img, tmp, prompt, tokens=24):
    from mlx_vlm import generate
    from mlx_vlm.prompt_utils import apply_chat_template
    img.save(tmp, "JPEG", quality=85)
    pr = apply_chat_template(processor, model.config, prompt, num_images=1)
    res = generate(model, processor, pr, image=[tmp], max_tokens=tokens, temperature=0.0, verbose=False)
    return (res.text if hasattr(res, "text") else str(res)).strip()


def offered(model, processor, img, tmp):
    """The name of what someone is holding out to it, or None."""
    m = re.search(r'"offer"\s*:\s*"([^"]{1,30})"', ask_vlm(model, processor, img, tmp, OFFER))
    name = m.group(1).strip().lower() if m else None
    return None if not name or re.search(r"claw|yellow (arm|object|thing)|robot", name) else name


def grab_thing(body, model, processor, text, tmp, target):
    """Take a thing that is held out: the arm reaches out in front of the camera with the claws open; when the picture
    shows the thing between the claws (asked twice in a row), they close to its width. It then holds it, still able
    to talk, until it is told to let go ("arm_release"). Gives up and parks after 40 s without the thing."""
    if ARM.get("holding"):
        return "already holding the %s" % ARM["holding"]
    ok, line = arm_run("ready", 150)
    if not ok:
        return "could not reach out: " + line
    speak_cb("Put it between my claws.")
    body.do(face={"mood": "curious", "aim": 0.5})
    yes, t0, width = 0, time.time(), 12.0
    while time.time() - t0 < 40:
        if any(ALWAYS.search(t) for t in list(heard.queue)):
            arm_run("close 0", 30)
            arm_run("park", 120)
            return "stopped before taking it"
        img, _ = frame()
        if img is None:
            time.sleep(0.5)
            continue
        ans = ask_vlm(model, processor, img, tmp, BETWEEN.format(t=target), tokens=4).lower()
        yes = yes + 1 if ans.startswith("yes") else 0
        S["note"] = "waiting for the %s between my claws (%s)" % (target, "yes" if yes else "not yet")
        if yes >= 2:
            box = box_of(model, processor, img, tmp, target)
            if box:                               # its width at the claws' distance (about 8 cm from the lens)
                width = (box[2] - box[0]) * 480 * 0.08 / mapper.F_PX * 1000
            break
        time.sleep(0.3)
    else:
        arm_run("close 0", 30)
        arm_run("park", 120)
        return "nobody put the %s in my claws" % target
    mm = max(0.0, min(18.0, width - 2.0))
    ok, line = arm_run("close %.0f" % mm, 30)
    ARM["holding"] = target if ok else None
    body.do(face={"mood": "happy", "aim": None})
    return ("holding the %s (claws closed to %.0f mm)" % (target, mm)) if ok else ("could not close: " + line)


def release_thing(body):
    """Let go of what it holds: open the claws, a moment for the hand to take it, then fold the arm to rest."""
    if not ARM.get("holding"):
        return "not holding anything"
    what = ARM["holding"]
    arm_run("open", 30)
    speak_cb("Here you go!")
    time.sleep(3)
    arm_run("close 0", 30)
    arm_run("park", 120)
    ARM["holding"] = None
    return "gave back the %s" % what


def arm_stop():
    """A spoken stop: the arm program on the phone freezes every joint where it is, still held (nothing drops)."""
    if ARM["busy"]:
        ARM.setdefault("queue", []).clear()
        subprocess.run(["ssh", "-o", "ConnectTimeout=10", PHONE, "pkill -TERM -f '[b]ody/arm.py'"],
                       stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=20)
        return "arm frozen where it is (held); 'arm down' folds it to rest"
    return ""


def run_steps(body, model, processor, d, text, tmp, fwd):
    """Carries out the body steps the talking mind planned, in order. A spoken "stop" between steps ends them, and a step
    toward anything dangerous is skipped here whatever the plan says. Returns (note, what changes afterwards)."""
    notes, after = [], {"stay": False, "explore": False, "moved": False}
    for st in d["steps"]:
        if any(ALWAYS.search(t) for t in list(heard.queue)):
            after["stay"] = True
            notes.append("stopped when told to")
            break
        what, target = st["action"], str(st.get("target") or "").strip()[:40]
        deg = min(360, abs(int(st.get("degrees") or 0)))
        log("step", "%s%s%s" % (what, " " + target if target else "", " %d" % deg if deg else ""))
        if what == "explore":
            after["explore"] = True
        elif what == "remember":
            name = MAP.remember(target or "here", seen=S.get("see", ""))
            notes.append("remembered this spot as '%s'" % name)
        elif what == "stay":
            after["stay"] = True
        elif what in ARM_TASKS and ARM.get("holding"):      # holding something: "arm down" hands it back first
            notes.append(release_thing(body) if what == "arm_rest" else
                         "holding the %s: not moving the arm until told to let go" % ARM["holding"])
        elif what in ARM_TASKS:
            notes.append(arm_task(what))
        elif what == "arm_grab":
            notes.append(grab_thing(body, model, processor, text, tmp, target or target_of(text) or "thing"))
        elif what == "arm_release":
            notes.append(release_thing(body))
        elif what == "arm_touch":
            if DANGER_SAID.search(target):
                notes.append("refused: not going near the %s" % target)
            else:
                notes.append(touch_thing(body, model, processor, text, tmp, fwd, target or target_of(text)))
                after["moved"] = True
        elif ARM["busy"] and what in TRACK_MOVES:
            notes.append("not driving while the arm moves (%s)" % ARM["task"])
        elif NO_TRACKS["on"]:
            notes.append("tracks off: would %s" % what)
        elif what in ("push", "go_to") and DANGER_SAID.search(target):
            notes.append("refused: not going near the %s" % target)
        elif after.update(moved=True):
            pass
        elif what == "go_place":
            found = MAP.find(target or "home")
            if not found:
                notes.append("no remembered place called '%s'" % target)
            else:
                notes.append("%s: %s" % (found[0], drive_to(body, found[1]["x"], found[1]["y"], fwd)))
        elif what == "go_back":
            note = "back home"
            for px, py in MAP.way_back():
                note = drive_to(body, px, py, fwd)
                if not note.startswith("arrived"):
                    break
            notes.append("retraced the path: %s" % note)
        elif what == "come":
            notes.append(go_hit(body, model, processor, text, tmp, fwd, ram=False, target="person"))
        elif what == "go_to":
            notes.append(go_hit(body, model, processor, text, tmp, fwd, ram=False, target=target or "nearest object"))
        elif what == "push":
            notes.append(go_hit(body, model, processor, text, tmp, fwd, ram=True, target=target or "nearest object on the floor"))
        elif what in ("left", "right", "turn_around"):
            sign = -1 if what == "right" else 1
            deg = 180 if what == "turn_around" else (deg or 90)
            body.do(face={"turn": sign})
            r = body.do(turn=sign * deg)
            got = r.get("turned")
            body.do(face={"turn": 0})
            notes.append("turned %s of %d degrees %s (%s)" % ("?" if got is None else "%.0f" % abs(got), deg,
                                                              "right" if sign < 0 else "left", r.get("by", "?")))
        elif what in ("forward", "back"):
            cm = max(10, min(100 if what == "forward" else 60, deg or (30 if what == "forward" else 20)))
            moved, note = drive_measured(body, cm / 100.0 * (1 if what == "forward" else -1), fwd)
            notes.append("%s %d of %d cm%s" % ("drove forward" if what == "forward" else "backed up",
                                               abs(round(moved * 100)), cm, "; " + note if note else ""))
        elif what in GESTURES:
            body.do(gesture=what)
            notes.append(what)
    if notes:
        log("note", "; ".join(notes))
    return "; ".join(notes), after


def act(body, d, still, fwd):
    """Carries out one decision. Returns a note when a guard changed it."""
    a, note = d["action"], ""
    if a not in ("stay_put", "cruise", "stay"):
        log("step", a)
    if a in ARM_TASKS:
        return arm_task(a)
    if ARM["busy"] and a in TRACK_MOVES:
        return "not driving while the arm moves (%s)" % ARM["task"]
    if NO_TRACKS["on"]:
        return "voice only: tracks off (would have done: %s)" % a
    if d.get("danger"):           # stairs or an edge in view: back off first, then turn away
        body.do(drive=[-fwd, -fwd], secs=0.6)
        body.do(turn=170)
        return "DANGER seen (%s): backed off and turned away" % d.get("see", "")[:40]
    if a == "forward" and d.get("ahead") != "clear":
        a, note = "left", "forward refused: not clear ahead"
    if still and a in ("forward", "back", "shy", "nod"):
        a, note = "peek", "--still: no driving"
    if a == "forward":
        before, _ = frame()
        body.do(drive=[fwd, fwd], secs=1.1)
        time.sleep(0.25)
        after, _ = frame()
        if before is not None and after is not None and changed(before, after) < 2.0:
            note = "picture did not change: bumped? backing off"
            body.do(face={"mood": "sad", "say": "oops!"})
            body.do(drive=[-fwd, -fwd], secs=0.5)
            body.do(turn=70)
    elif a == "push":             # asked to hit or move the thing in front: straight in, hard, then a step back
        body.do(drive=[0.95, 0.95], secs=1.8)
        time.sleep(0.2)
        body.do(drive=[-fwd, -fwd], secs=0.4)
    elif a == "back":
        body.do(drive=[-fwd, -fwd], secs=0.5)
    elif a == "left":
        body.do(face={"turn": 1})
        got = body.do(turn=d.get("deg", 40)).get("turned")
        body.do(face={"turn": 0})
        note = "turned %s of %d degrees left" % ("?" if got is None else "%.0f" % abs(got), d.get("deg", 40))
    elif a == "right":
        body.do(face={"turn": -1})
        got = body.do(turn=-d.get("deg", 40)).get("turned")
        body.do(face={"turn": 0})
        note = "turned %s of %d degrees right" % ("?" if got is None else "%.0f" % abs(got), d.get("deg", 40))
    elif a == "turn_around":
        body.do(turn=170)
    elif a in ("wiggle", "nod", "peek", "spin", "shy"):
        body.do(gesture=a)
    return note


class Page(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def out(self, body, kind):
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.startswith("/pic"):
            img, _ = frame()
            img = img or Image.new("RGB", (480, 640))
            if "grid=1" in self.path:
                img = grid_overlay(img)
            b = io.BytesIO()
            img.save(b, "JPEG", quality=75)
            self.out(b.getvalue(), "image/jpeg")
        elif self.path.startswith("/log"):
            try:
                after = int(self.path.split("after=")[1]) if "after=" in self.path else 0
            except ValueError:
                after = 0
            self.out(json.dumps([e for e in LOG if e["n"] > after]).encode(), "application/json")
        elif self.path.startswith("/map.png"):
            self.out(MAP.png(), "image/png")
        elif self.path == "/state":
            self.out(json.dumps(S).encode(), "application/json")
        else:
            self.out(b"""<!doctype html><meta charset=utf-8><title>Pixel</title>
<style>body{font:15px system-ui;background:#111;color:#eee;display:flex;gap:20px;padding:16px;flex-wrap:wrap}
img{width:360px;border-radius:8px} td{padding:3px 14px 3px 0} td:first-child{color:#aaa}
button{font:700 18px system-ui;padding:12px 26px;border-radius:8px;border:0;background:#d33;color:#fff;cursor:pointer}</style>
<div><img id=p><br><label style="color:#aaa"><input type=checkbox id=g checked> grid (floor distance, sideways, height in cm)</label></div>
<img id=m style="width:360px;height:360px;border-radius:8px"><div><h2 style="margin:0 0 10px">Pixel</h2><button onclick="fetch('/stop',{method:'POST'})">STOP (Esc)</button>
<form id=f style="margin-top:14px"><input id=q placeholder="type an order: ram the bottle, come here, turn left..." autocomplete=off
style="font:15px system-ui;width:330px;padding:8px;border-radius:6px;border:1px solid #555;background:#222;color:#fff"></form>
<table style="margin-top:14px" id=t></table></div>
<div style="flex:1;min-width:420px"><h3 style="margin:0 0 8px">Activity <small style="color:#888">heard, mind in/out, what it does (newest on top)</small></h3>
<div id=log style="height:640px;overflow:auto;font:12px ui-monospace,monospace;background:#1a1a1a;padding:8px;border-radius:8px;white-space:pre-wrap"></div></div>
<script>addEventListener('keydown',e=>{if(e.key=='Escape')fetch('/stop',{method:'POST'})});
document.getElementById('f').onsubmit=e=>{e.preventDefault();const q=document.getElementById('q');
fetch('/say',{method:'POST',body:JSON.stringify({text:q.value})});q.value=''};
let ln=0;const C={heard:'#7fd1ff','mind in':'#c9a0ff','mind out':'#ffd27f',step:'#8fe38f',body:'#aaa',arm:'#ff9fd0',look:'#777',note:'#ddd',offer:'#ffb347','local mind':'#ffd27f'};
setInterval(async()=>{const L=await(await fetch('/log?after='+ln)).json();const box=document.getElementById('log');
for(const e of L){ln=e.n;const d=document.createElement('div');d.style.color=C[e.k]||'#ccc';d.style.marginBottom='3px';
d.textContent=e.t+'  '+e.k.toUpperCase()+'  '+e.x;box.prepend(d)}while(box.children.length>300)box.lastChild.remove()},800);
setInterval(async()=>{document.getElementById('p').src='/pic?'+(document.getElementById('g').checked?'grid=1&':'')+Date.now();document.getElementById('m').src='/map.png?'+Date.now();const s=await(await fetch('/state')).json();
document.getElementById('t').innerHTML=[['running',s.running?s.left_s+' s left':'stopped'],['sees',s.see],['ahead',s.ahead],['does',s.action],
['where',s.where||''],['tracks',s.tracks||''],['distances',s.distances||''],['talking mind',s.mind||''],['mood',s.mood],['says',s.say],['ears',s.ears],['heard',s.heard],['thinking took',s.think_s+' s'],['note',s.note],['camera',s.cam],['body',s.body],['moves so far',s.n]]
.map(r=>'<tr><td>'+r[0]+'</td><td>'+r[1]+'</td></tr>').join('')},700)</script>""", "text/html; charset=utf-8")

    def do_POST(self):
        if self.path == "/stop":
            S["running"] = False
        elif self.path == "/say":                 # an order typed on the page: treated as if spoken to it
            try:
                text = str(json.loads(self.rfile.read(int(self.headers.get("Content-Length") or 0))).get("text", "")).strip()[:200]
            except ValueError:
                text = ""
            if text:
                S["heard"] = text
                typed.add(text)
                heard.put(text)
        self.out(b"{}", "application/json")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mins", type=float, default=5)
    ap.add_argument("--max", type=float, default=0.8, help="cap on track power in the single moves")
    ap.add_argument("--steps", action="store_true", help="the old way of exploring: look, one short move, look again")
    ap.add_argument("--cruise-max", type=float, default=0.85, help="cap on track power while cruising")
    ap.add_argument("--driver", choices=("depth",), default="depth",
                    help="what steers while cruising: 'depth' (a depth model keeps it in open space)")
    ap.add_argument("--listen-every", type=float, default=12, help="while cruising, pause this often (s) to listen")
    ap.add_argument("--still", action="store_true", help="never drive forward or back: face, voice, turns and gestures only")
    ap.add_argument("--quiet", action="store_true", help="no voice")
    ap.add_argument("--deaf", action="store_true", help="no microphone")
    ap.add_argument("--local-talk", action="store_true",
                    help="answer with the small local vision model only (the old replies; no character)")
    ap.add_argument("--mind-model", default=os.environ.get("PIXEL_MIND_MODEL", "dolphin3:8b"),
                    help="the talking mind's model in Ollama (mind.py; the character is in persona.txt)")
    ap.add_argument("--always-answer", action="store_true",
                    help="answer everything it hears (default: only after a greeting or its name, Pixel, for 20 s at a time)")
    ap.add_argument("--calm", action="store_true",
                    help="no wandering: it stays where it is, looks and listens, and moves only when told to "
                         "(good for a demo in a small space)")
    ap.add_argument("--voice-only", action="store_true",
                    help="the tracks never move: talking, face and eyes only; it looks around only every 8 s")
    ap.add_argument("--no-tracks", action="store_true",
                    help="the tracks never move (for arm testing): the phone caps track power at 0 and refuses turns "
                         "and gestures, and every track order is dropped here too; arm, face, voice and mind all work")
    ap.add_argument("--flipped", action="store_true",
                    help="the phone stands upside down in its holder: the camera is at its bottom edge, 10.3 cm up, and "
                         "sees the floor from 15 cm ahead (34 cm upright). The picture is turned the right way up, floor "
                         "distances use that height, and the face on the screen is turned so it looks right")
    ap.add_argument("--port", type=int, default=8096)
    a = ap.parse_args()
    VIEW["flipped"] = a.flipped
    mapper.set_flipped(a.flipped)
    from mlx_vlm import load
    model, processor = load(MODEL)
    print("mind loaded: %s" % MODEL, flush=True)
    threading.Thread(target=camera, args=(15,), daemon=True).start()
    if not a.deaf:
        threading.Thread(target=ears, daemon=True).start()
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), Page)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    NO_TRACKS["on"] = a.voice_only or a.no_tracks
    # put the face on the phone's screen (starts the face server if needed, wakes the screen, opens it full screen);
    # in the background, as it takes a few seconds
    threading.Thread(target=subprocess.run, args=(["ssh", "-o", "ConnectTimeout=10", PHONE, "sh ~/face_only.sh"],),
                     kwargs=dict(stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=60),
                     daemon=True).start()
    body = Body(0.0 if a.no_tracks else 1.0)
    print("body: %s   page: http://localhost:%d" % (S["body"], a.port), flush=True)
    body.do(face={})                              # the face's way up, at once (it rides on every face order too)
    if not body.ok:
        stopping.set()
        raise SystemExit("the rover's body did not start (is the brain board on the phone's hotspot?): " + S["body"])
    explore = not (a.steps or a.still or a.voice_only or a.calm or a.no_tracks)
    if explore:
        threading.Thread(target=cruiser_depth,
                         args=(body, max(FWD_MIN, min(1.0, a.cruise_max))), daemon=True).start()
    cloud, S["mind"] = None, "local model"
    global speak_cb
    speak_cb = (lambda text: None) if a.quiet else (lambda text: (body.do(face={"say": text}), speak(body, text)))
    if not a.local_talk:
        import mind as mind_mod
        mind_mod.WHERE = lambda: "\nWhere you are: " + MAP.summary()
        cloud, name = mind_mod.pick(a.mind_model)
        S["mind"] = name if cloud else "local model (%s)" % name[:100]
    print("talking mind: %s" % S["mind"], flush=True)
    tmp = os.path.join(tempfile.mkdtemp(), "view.jpg")
    last, mem, end, said_t, rest_until, attend_until, last_said = [], {}, time.time() + a.mins * 60, 0.0, 0.0, 0.0, ""
    talk_until = 0.0
    try:
        body.do(face={"mood": "happy", "say": "hi!"})
        if not a.quiet:
            speak(body, "Hi! I'm awake.")
        saved_t = time.time()
        while S["running"] and time.time() < end:
            S["left_s"] = int(end - time.time())
            S["where"] = "x %.1f m, y %.1f m, facing %.0f deg; places: %s" % (
                MAP.x, MAP.y, MAP.heading, ", ".join(MAP.places) or "none")
            if time.time() - saved_t > 30:
                MAP.save()
                saved_t = time.time()
            img, t = frame()
            if img is None or time.time() - t > 2:
                time.sleep(0.2)
                continue
            if cruise["on"].is_set() and cruise["stuck"]:           # stuck, boxed in, or a drop ahead
                why = cruise["why"]
                cruise_stop(body)
                body.do(face={"mood": "sad", "say": {"drop": "whoa, an edge!", "boxed in": "hmm, no way through"}.get(why, "oops, stuck!")})
                body.do(drive=[-a.max, -a.max], secs=0.6)
                body.do(turn=random.choice((150, -150)) if why != "stuck" else random.choice((70, -70, 110, -110)))
                S["note"] = "%s: backed off and turned (%s)" % (why, S.get("distances", ""))
                print("   " + S["note"], flush=True); log("note", S["note"])
            if cruise["on"].is_set() and time.time() - cruise["since"] > a.listen_every:
                cruise_stop(body)                                   # ears up for a moment
                attend_until = time.time() + 2.5
            t_wait = time.time()
            while ear["hearing"] and time.time() - t_wait < 10:     # someone is talking: hold still and listen
                body.do(face={"mood": "curious", "aim": None, "turn": 0}) if time.time() - t_wait < 0.2 else None
                time.sleep(0.1)
            t_wait = time.time()
            while S["ears"] == "understanding" and time.time() - t_wait < 3:
                time.sleep(0.02)
            text, was_typed = said()
            if not text and mem.get("offer"):                       # something held out to it: the mind decides
                text, was_typed = "(You see your human holding out a %s to you, close in front of your camera.)" % mem.pop("offer"), True
            if text and (re.sub(r"\W", "", text.lower()) == re.sub(r"\W", "", last_said.lower()) or own_voice(text)):
                S["note"] = "ignored its own voice: " + text[:50]
                text = None                                         # that was its own voice coming back
            # an order ("go back", "come here", "turn left") is always for it; only small talk needs its name first
            is_order = bool(text) and any(re.search(pat, text.lower()) for pat, _ in ORDERS)
            if text and not was_typed and not a.always_answer and not (is_order or WAKE.search(text) or ALWAYS.search(text) or time.time() < talk_until):
                S["note"] = "heard, but not said to me: " + text[:60]
                print("   " + S["note"], flush=True); log("note", S["note"])
                text = None
            t0 = time.time()
            if text:
                log("heard", ("(typed) " if was_typed else "") + text)
                cruise_stop(body)
                if ALWAYS.search(text) and arm_stop():
                    S["note"] = "arm frozen where it is"
                d = None
                quick_stop = ALWAYS.search(text) and len(text.split()) <= 4        # "stop!": no waiting on a network
                if cloud and cloud.ok and not quick_stop:
                    if LOOKING.search(text):                        # asked about what it sees: look properly first
                        sees = describe(model, processor, img, tmp, question=text)
                    else:
                        sees = "%s (way ahead: %s)" % (S["see"], S["ahead"]) if S["see"] else ""
                    doing = S["action"] + ("; you are holding a %s in your claws" % ARM["holding"] if ARM.get("holding") else "")
                    log("mind in", 'heard: "%s" | camera: %s | doing: %s' % (text, sees, doing))
                    r = cloud.reply(text, sees=sees, doing=doing)
                    log("mind out", ('say: "%s" | mood %s | steps: %s | %d ms' % (r["say"], r["mood"], ", ".join(
                        "%s%s%s" % (x["action"], " " + x["target"] if x["target"] else "", " %d" % x["degrees"] if x["degrees"] else "")
                        for x in r["steps"]) or "none", r.get("ms", 0))) if r else "no answer: %s" % cloud.why)
                    if r:
                        first = r["steps"][0]["action"] if r["steps"] else "stay_put"
                        d = {"say": r["say"].strip()[:220], "mood": r["mood"], "steps": r["steps"], "ahead": "clear",
                             "action": "stay" if first == "stay" else "explore" if first == "explore" else "stay_put",
                             "plan": ", ".join(x["action"] for x in r["steps"]) or "talk",
                             "see": "heard: " + text, "deg": 90}
                    else:
                        S["mind"] = "local model (%s)" % cloud.why[:80]
                        print("   talking mind not used: " + cloud.why, flush=True)
                if d is None:
                    d = answer(model, processor, img, text, tmp)
                    log("local mind", 'action %s | say: "%s"' % (d.get("action"), d.get("say", "")))
                if d["action"] == "stay":
                    rest_until = time.time() + 20
                elif d["action"] in ("push", "come", "explore", "back", "left", "right", "turn_around", "spin"):
                    rest_until = 0.0                                # a new order ends an earlier "stay"
                said_t = 0.0                                        # always say the reply
                talk_until = time.time() + 30                       # the conversation stays open for 30 s more
                d["listen"] = 12                                    # and wait for what they say next
                if d["action"] == "explore":                        # told to get going: no waiting around
                    d["listen"], attend_until = 0.01, 0.0
            elif time.time() < max(rest_until, attend_until):       # attending or told to stay: still, ears open
                S.update(action="listening", note="still for %d s more" % (max(rest_until, attend_until) - time.time()))
                time.sleep(0.1)
                continue
            elif (a.voice_only or a.calm) and time.time() - mem.get("looked", 0) < 8:
                time.sleep(0.05)                                    # voice only: mostly just listen
                continue
            else:
                mem["looked"] = time.time()
                if explore:
                    cruise_start()                                  # keep moving while the big model looks
                d = pet_like(decide(model, processor, img, last, tmp), last, mem)
                log("look", "%s | ahead %s | %s%s" % (d.get("see", ""), d.get("ahead", ""), d.get("action", ""),
                                                     (' | says "%s"' % d["say"]) if d.get("say") else ""))
                if (not ARM["busy"] and not ARM.get("holding") and img is not None
                        and re.search(r"hand|hold|person|man|woman|someone|people|boy|girl", d.get("see", ""), re.I)):
                    name = offered(model, processor, img, tmp)
                    if name:
                        again, _ = frame()
                        if again is not None and offered(model, processor, again, tmp):
                            mem["offer"] = name                     # held out to it, seen twice: tell the mind
                            log("offer", "a hand holds out a %s (seen twice)" % name)
                            S["note"] = "sees a %s held out to it" % name
                            print("   " + S["note"], flush=True); log("note", S["note"])
                if explore and cruise["ready"]:
                    # the big model supervises the cruise: it interrupts only for a reason
                    if d.get("danger") or d.get("listen"):
                        cruise_stop(body)                           # stairs or an edge; or a person to greet
                    elif d.get("ahead") == "blocked" and a.driver != "depth":       # the depth reflex handles obstacles itself
                        cruise_stop(body)
                        d["action"] = d["action"] if d["action"] in ("left", "right", "turn_around") else random.choice(("left", "right"))
                    elif d["action"] in GESTURES and time.time() - mem.get("gesture", 0) > 40:
                        mem["gesture"] = time.time()
                        cruise_stop(body)                           # a bit of body language, not too often
                    else:
                        d["action"] = "cruise"                      # all clear: just keep driving
                if a.voice_only or a.calm:
                    d["say"] = d["say"] if d["action"] in ("wiggle", "nod") and PERSON.search(d.get("see", "")) else ""
                if a.calm and d["action"] not in ("wiggle", "nod"):
                    d["action"] = "stay_put"                        # calm: only a greeting wiggle or nod of its own
                if ear["hearing"] or not heard.empty() or S["ears"] == "understanding":
                    continue                                        # someone started talking: drop the move, listen
            S.update(see=d.get("see", ""), ahead=d.get("ahead", ""), action=d["action"], mood=d["mood"], say=d["say"],
                     think_s=round(time.time() - t0, 1), n=S["n"] + 1)
            show = {"mood": d["mood"]}
            try:
                show["aim"] = -(float(d["look_x"]) - 500) / 500
            except (KeyError, TypeError, ValueError):
                show["aim"] = None
            if d["say"] and time.time() - said_t > 6:
                show["say"] = last_said = d["say"]
                said_t = time.time()
                if not a.quiet:
                    speak(body, d["say"])
                if text:
                    S["note"] = "replied %.1f s after they stopped talking" % (time.time() - ear.get("t_end", time.time()))
                    print("   " + S["note"], flush=True); log("note", S["note"])
            body.do(face=show)
            try:                                                # one failed move must not end the whole session
                if text and "steps" in d:
                    note, after = run_steps(body, model, processor, d, text, tmp, min(a.max, 1.0))
                    S["note"] = "%s | %s" % (d["plan"], note) if note else d["plan"]
                    asked_to_stay = bool(re.search(r"\b(stop|stay|wait|sit|freeze|ruko|still|hold on|don'?t move|do not move)\b", text.lower()))
                    if after["stay"] and asked_to_stay:                 # only when they really said so
                        rest_until = time.time() + 600                  # stays put until told otherwise (10 min at most)
                    elif after["explore"]:
                        rest_until, attend_until, d["listen"] = 0.0, 0.0, 0
                    elif after["moved"]:
                        rest_until = 0.0                                # a new order ends an earlier "stay"
                elif text and d["action"] == "push":
                    S["note"] = go_hit(body, model, processor, text, tmp, min(a.max, 1.0))
                elif text and d["action"] == "arm_grab":
                    S["note"] = grab_thing(body, model, processor, text, tmp, target_of(text) or "thing")
                elif text and d["action"] == "arm_release":
                    S["note"] = release_thing(body)
                elif text and d["action"] == "arm_touch":
                    S["note"] = touch_thing(body, model, processor, text, tmp, min(a.max, 1.0), target_of(text))
                elif text and d["action"] == "come":
                    S["note"] = go_hit(body, model, processor, text, tmp, min(a.max, 1.0), ram=False)
                elif text:
                    S["note"] = act(body, d, a.still, min(a.max, 1.0)) or S["note"]
                elif d["action"] == "cruise":
                    S["note"] = "%s | tracks %s" % (S.get("distances", ""), S.get("tracks", ""))
                else:
                    S["note"] = act(body, d, a.still, min(a.max, 1.0))
            except Exception as e:
                import traceback
                traceback.print_exc()
                cruise_stop(body)
                body.do(stop=True)
                S["note"] = "that move failed (%s): stopped and carried on" % str(e)[:80]
                print("   " + S["note"], flush=True); log("note", S["note"])
            last.append(d["action"])
            if d.get("listen"):
                attend_until = time.time() + d["listen"]
            elif d["action"] != "cruise":
                time.sleep(0.7)                                     # a short pause between moves, ears open
            print("%-11s %-8s %-8s %-28s say: %-18s (%.1f s) %s" % (d["action"], d.get("ahead", ""), d["mood"],
                  d.get("see", "")[:28], d["say"], S["think_s"], S["note"]), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        S["running"] = False
        cruise["on"].clear()
        stopping.set()
        MAP.save()
        if "mic" in procs:
            procs["mic"].kill()
            subprocess.run(["ssh", "-o", "ConnectTimeout=8", PHONE, "python ~/body/mic_pipe.py --stop"],
                           stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=20)
        body.do(face={"mood": "sleepy", "say": "nap time...", "aim": None, "turn": 0})
        if ARM.get("holding") and not ARM["busy"]:     # never leave the arm out gripping something
            try:
                ARM["busy"] = False
                arm_run("open", 30)
                time.sleep(3)
                arm_run("close 0", 30)
                arm_run("park", 120)
            except Exception:
                pass
        body.close()
        if cloud is not None and hasattr(cloud, "close"):
            cloud.close()
        if "cam" in procs:
            procs["cam"].kill()
        subprocess.run(["ssh", "-o", "ConnectTimeout=8", PHONE, "python ~/body/cam_pipe.py --stop"],
                       stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=20)
        print("stopped: tracks still, camera and microphone off", flush=True)


if __name__ == "__main__":
    main()
