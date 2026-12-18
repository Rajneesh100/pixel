"""watch.py: the driver model looking through the rover's camera. WATCH ONLY.

This program cannot move the rover: it has no motor code and sends the phone nothing but "start the camera" and
"stop the camera". It shows what the model would do: the path it wants, drawn on the camera picture.

    .venv/bin/python watch.py                      # phone camera over ssh; page on http://localhost:8095
    .venv/bin/python watch.py --source photo.jpg   # a still picture instead of the phone
    .venv/bin/python watch.py --task "go to the bottle"

On the page: type the task in words, switch what part of the picture the model gets, read its speed.
Ctrl-C stops the page and the phone's camera.
"""
import argparse, io, json, math, os, signal, subprocess, sys, threading, time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
from PIL import Image, ImageDraw

import driver

PHONE = os.environ.get("PIXEL_PHONE", "phone")   # ssh name of the phone (see docs/5-phone.md)
CAM_HEIGHT_M = 0.226         # selfie camera above the floor (docs/2-print.md)
HFOV_DEG = 53.7              # its view across the upright picture (vision/follow.py)
W, H = 480, 640              # the upright picture
CROP_H = 360                 # "crop" view: a 4:3 window, the shape of the model's training pictures
CROP_TOP = 200               # its top row: the horizon (row 320) lands a third of the way down

S = {"task": "", "view": "crop", "speed": 0.0, "turn": 0.0, "model_ms": 0.0, "answers_per_s": 0.0,
     "cam_fps": 0.0, "cam": "starting", "path": [], "source": ""}
frame_lock = threading.Lock()
latest = {"img": None, "no": 0, "t": 0.0}     # newest camera picture (upright PIL)
shown = {"jpg": None, "no": 0}                # newest annotated picture
new_shown = threading.Condition()
stopping = threading.Event()
cam_proc = None
# drive.py fills these in to add driving to the same page; watch.py itself leaves them empty
hooks = {"on_path": None, "post": {}, "html": "", "banner": lambda: "WATCH ONLY", "stop": None}


# ---------------------------------------------------------------- camera

def phone_camera(fps):
    """Reads the phone's camera video over ssh and keeps the newest picture. Restarts if the stream ends."""
    global cam_proc
    import av
    while not stopping.is_set():
        if not S["cam"].startswith("no camera"):
            S["cam"] = "connecting"
        cam_proc = subprocess.Popen(["ssh", PHONE, "python ~/body/cam_pipe.py --camera 1 --fps %d" % fps],
                                    stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        err = None
        try:
            # The decoder is fed the bytes as they arrive: no container, so nothing is held back for probing.
            dec = av.CodecContext.create("h264", "r")
            dec.thread_type = "SLICE"                    # frame threads would hold pictures back
            dec.flags |= av.codec.context.Flags.low_delay
            fd = cam_proc.stdout.fileno()
            while not stopping.is_set() and (data := os.read(fd, 65536)):
                for packet in dec.parse(data):
                    for f in dec.decode(packet):
                        img = Image.fromarray(np.rot90(f.to_ndarray(format="rgb24"), 1))  # the sensor lies on its side
                        with frame_lock:
                            latest.update(img=img, no=latest["no"] + 1, t=time.time())
                        S["cam"] = "live"
        except Exception as e:   # a broken stream
            err = e
        cam_proc.kill()
        msg = cam_proc.stderr.read().decode(errors="replace").strip()[-200:]
        if not stopping.is_set():
            S["cam"] = "no camera, trying again: " + (msg or str(err or "the stream ended"))
            print(S["cam"], flush=True)
            stopping.wait(5)


def still(path):
    img = Image.open(path).convert("RGB")
    if img.width > img.height:   # a landscape photo: use its middle, upright
        x = (img.width - img.height * W // H) // 2
        img = img.crop((x, 0, x + img.height * W // H, img.height))
    img = img.resize((W, H))
    S["cam"] = "still picture"
    while not stopping.is_set():
        with frame_lock:
            latest.update(img=img, no=latest["no"] + 1, t=time.time())
        stopping.wait(1 / 15)


def stop_camera():
    stopping.set()
    if cam_proc is not None:
        cam_proc.kill()
        # the phone side stops by itself when the pipe closes; this makes sure
        subprocess.run(["ssh", "-o", "ConnectTimeout=8", PHONE, "python ~/body/cam_pipe.py --stop"],
                       stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=20)


# ---------------------------------------------------------------- model + drawing

def model_view(img):
    """The part of the upright picture the model gets."""
    return img.crop((0, CROP_TOP, W, CROP_TOP + CROP_H)) if S["view"] == "crop" else img


def floor_px(x, y):
    """A floor point (m: x ahead, y left) in the upright picture, for a level camera at CAM_HEIGHT_M."""
    f = (W / 2) / math.tan(math.radians(HFOV_DEG) / 2)
    return W / 2 - f * y / x, H / 2 + f * CAM_HEIGHT_M / x


def annotate(img, path):
    img = img.copy()
    d = ImageDraw.Draw(img, "RGBA")
    if S["view"] == "crop":      # dim what the model does not see
        d.rectangle((0, 0, W, CROP_TOP), fill=(0, 0, 0, 110))
        d.rectangle((0, CROP_TOP + CROP_H, W, H), fill=(0, 0, 0, 110))
    if path is not None:
        # the path on the floor, as far as the points fall inside the picture
        # (the camera sees the floor only from about 0.34 m ahead; nearer parts of the path are below the picture)
        fine = np.concatenate([np.linspace(a, b, 12, endpoint=False) for a, b in
                               zip(np.vstack([[0, 0], path.xy[:-1]]), path.xy)] + [path.xy[-1:]])
        pts = [floor_px(x, y) for x, y in fine if x > 0.05]
        pts = [(u, v) for u, v in pts if v <= H]
        if len(pts) > 1:
            d.line(pts, fill=(60, 255, 120, 230), width=5, joint="curve")
        for u, v in (floor_px(x, y) for x, y in path.xy if x > 0.05):
            if v <= H:
                d.ellipse((u - 5, v - 5, u + 5, v + 5), fill=(255, 255, 255, 240))
        # the same path seen from above: 1 m ahead, 0.5 m to each side
        bx, by, bw, bh = W - 132, 8, 124, 124
        d.rectangle((bx, by, bx + bw, by + bh), fill=(0, 0, 0, 150), outline=(255, 255, 255, 160))
        top = [(bx + bw / 2, by + bh - 6)] + [(bx + bw / 2 - y * bw, by + bh - 6 - x * (bh - 12)) for x, y in path.xy]
        d.line(top, fill=(60, 255, 120, 255), width=3)
        d.text((bx + 4, by + 2), "from above, 1 m", fill=(255, 255, 255, 200))
        # steering arrow: length = speed, lean = turn
        ax, ay = W / 2, H - 24
        ln = 30 + 200 * path.speed
        a = max(-1.2, min(1.2, path.turn * 2.5))
        d.line((ax, ay, ax - ln * math.sin(a), ay - ln * math.cos(a)), fill=(255, 210, 0, 255), width=7)
        d.ellipse((ax - 8, ay - 8, ax + 8, ay + 8), fill=(255, 210, 0, 255))
    d.rectangle((0, 0, W - 140, 22), fill=(0, 0, 0, 150))
    banner = hooks["banner"]()
    d.text((6, 5), banner + "  |  task: " + S["task"], fill=(255, 255, 255, 255) if banner == "WATCH ONLY" else (255, 90, 90, 255))
    out = io.BytesIO()
    img.save(out, "JPEG", quality=80)
    return out.getvalue()


def think(drv, max_hz):
    """Runs the model on the newest picture, about max_hz times a second, and draws the answer."""
    history = deque()            # (time, picture as the model sees it), 2 s worth
    last_no, last_t, last_answer, path = 0, time.time(), time.time(), None
    while not stopping.is_set():
        t0 = time.time()
        with frame_lock:
            img, no, t = latest["img"], latest["no"], latest["t"]
        if img is None or no == last_no:
            if img is not None and path is not None and time.time() - t > 1.5:
                # the camera stopped: never keep showing a path for a picture that is not coming any more
                path = None
                if hooks["on_path"]:
                    hooks["on_path"](None)
                S.update(speed=0.0, turn=0.0, path=[], cam_fps=0.0, answers_per_s=0.0)
                history.clear()
                with new_shown:
                    shown.update(jpg=annotate(img.point(lambda p: p // 3), None), no=shown["no"] + 1)
                    new_shown.notify_all()
            time.sleep(0.01)
            continue
        S["cam_fps"] = round(0.7 * S["cam_fps"] + 0.3 * (no - last_no) / max(t0 - last_t, 1e-3), 1)
        last_no, last_t = no, t0
        history.append((t, model_view(img)))
        while history[0][0] < t - 2.0:
            history.popleft()
        # the model was trained on pictures 1/3 s apart: pick the stored ones nearest to those moments
        frames = [min(history, key=lambda h: abs(h[0] - (t - k * driver.FRAME_GAP_S)))[1]
                  for k in range(driver.CONTEXT, -1, -1)]
        drv.set_task(S["task"])
        path = drv.step(frames)
        if hooks["on_path"]:
            hooks["on_path"](path)
        S.update(speed=round(path.speed, 3), turn=round(path.turn, 3), model_ms=round(path.ms, 1),
                 path=np.round(path.xy, 3).tolist(),
                 answers_per_s=round(0.8 * S["answers_per_s"] + 0.2 / max(time.time() - last_answer, 1e-3), 1))
        last_answer = time.time()
        jpg = annotate(img, path)
        with new_shown:
            shown.update(jpg=jpg, no=shown["no"] + 1)
            new_shown.notify_all()
        time.sleep(max(0.0, 1 / max_hz - (time.time() - t0)))


# ---------------------------------------------------------------- page

PAGE = """<!doctype html><meta charset=utf-8><title>Driver model: watch only</title>
<meta name=viewport content="width=device-width,initial-scale=1">
<style>
body{font:15px system-ui,sans-serif;background:#111;color:#eee;margin:0;display:flex;gap:20px;padding:16px;flex-wrap:wrap}
img{width:480px;max-width:100%;border-radius:8px;background:#000}
.side{max-width:340px} h1{font-size:18px;margin:0 0 4px} p{color:#aaa;margin:6px 0 14px;line-height:1.4}
input{font:inherit;width:100%;box-sizing:border-box;padding:8px;border-radius:6px;border:1px solid #555;background:#222;color:#fff}
button{font:inherit;padding:6px 10px;margin:6px 6px 0 0;border-radius:6px;border:1px solid #555;background:#222;color:#eee;cursor:pointer}
button.on{background:#2a6;border-color:#2a6;color:#000}
table{border-collapse:collapse;margin-top:14px} td{padding:3px 14px 3px 0} td:first-child{color:#aaa}
.badge{display:inline-block;background:#a60;color:#000;font-weight:600;padding:2px 8px;border-radius:4px}
</style>
<img src=/stream>
<div class=side>
<h1>Driver model <span class=badge id=badge>watch only</span></h1>
<p>The green line is the path the model wants on the floor; the yellow arrow is its steering
(longer = faster). Path distances are approximate.</p>
<form id=f><input id=task placeholder="task in words, then Enter" autocomplete=off></form>
<p style="margin:6px 0 0">It was trained on names of things to drive to ("blue trash bin"), not on orders like "turn left".</p>
<div id=quick></div>
<p style="margin-top:16px">What the model gets:<br>
<button id=crop>middle strip (4:3)</button><button id=whole>whole picture, squeezed</button></p>
<!--EXTRA-->
<table>
<tr><td>camera</td><td id=cam></td></tr>
<tr><td>pictures a second</td><td id=fps></td></tr>
<tr><td>model, one answer</td><td id=ms></td></tr>
<tr><td>answers a second</td><td id=hz></td></tr>
<tr><td>speed it wants</td><td id=v></td></tr>
<tr><td>turn it wants</td><td id=w></td></tr>
</table></div>
<script>
const $=id=>document.getElementById(id), post=(p,b)=>fetch(p,{method:'POST',body:JSON.stringify(b)});
for(const t of ['move forward','bottle','chair','door','person','shoes','bed'])
 {const b=document.createElement('button');b.textContent=t;b.onclick=()=>post('/task',{text:t});$('quick').append(b)}
$('f').onsubmit=e=>{e.preventDefault();post('/task',{text:$('task').value});$('task').value=''};
$('crop').onclick=()=>post('/view',{view:'crop'});$('whole').onclick=()=>post('/view',{view:'whole'});
setInterval(async()=>{const s=await(await fetch('/state')).json();
 $('cam').textContent=s.cam;$('fps').textContent=s.cam_fps;$('ms').textContent=s.model_ms+' ms';
 $('hz').textContent=s.answers_per_s;$('v').textContent=s.speed.toFixed(2)+' m/s';
 $('w').textContent=(s.turn>0.02?'left ':s.turn<-0.02?'right ':'')+Math.abs(s.turn).toFixed(2)+' rad/s';
 $('task').placeholder='task: '+s.task;$('crop').className=s.view=='crop'?'on':'';$('whole').className=s.view=='whole'?'on':''},400);
</script>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, body, kind):
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/":
            self.send(PAGE.replace("<!--EXTRA-->", hooks["html"]).encode(), "text/html; charset=utf-8")
        elif self.path == "/state":
            self.send(json.dumps(S).encode(), "application/json")
        elif self.path == "/snap.jpg":
            self.send(shown["jpg"] or b"", "image/jpeg")
        elif self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
            self.end_headers()
            no = 0
            try:
                while not stopping.is_set():
                    with new_shown:
                        new_shown.wait_for(lambda: shown["no"] != no, timeout=1)
                        jpg, no = shown["jpg"], shown["no"]
                    if jpg:
                        self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg) + jpg + b"\r\n")
            except OSError:
                pass
        else:
            self.send_error(404)

    def do_POST(self):
        try:
            body = json.loads(self.rfile.read(int(self.headers.get("Content-Length") or 0)) or b"{}")
        except ValueError:
            return self.send_error(400)
        if self.path == "/task" and str(body.get("text", "")).strip():
            S["task"] = " ".join(str(body["text"]).split())[:120]
        elif self.path == "/view" and body.get("view") in ("crop", "whole"):
            S["view"] = body["view"]
        elif self.path in hooks["post"]:
            hooks["post"][self.path](body)
        else:
            return self.send_error(400)
        self.send(b"{}", "application/json")


def main(more_args=None, start=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", default="phone", help="'phone' or the path of a picture")
    ap.add_argument("--task", default="move forward")
    ap.add_argument("--fps", type=int, default=30, help="camera pictures a second asked from the phone")
    ap.add_argument("--hz", type=float, default=10, help="most model answers a second")
    ap.add_argument("--port", type=int, default=8095)
    ap.add_argument("--mins", type=float, default=20, help="stop by itself after this long (the phone's camera too)")
    if more_args:
        more_args(ap)
    a = ap.parse_args()
    S.update(task=a.task, source=a.source)
    drv = driver.Driver()
    print("model on %s" % drv.device, flush=True)
    signal.signal(signal.SIGTERM, lambda *_: threading.Thread(target=srv.shutdown).start())
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), Handler)   # this Mac only
    srv.daemon_threads = True
    cam = (lambda: phone_camera(a.fps)) if a.source == "phone" else (lambda: still(a.source))
    threading.Thread(target=cam, daemon=True).start()
    threading.Thread(target=think, args=(drv, a.hz), daemon=True).start()
    if start:
        start(a)
    threading.Timer(a.mins * 60, srv.shutdown).start()
    print("watch page: http://localhost:%d  (Ctrl-C stops it and the phone's camera; stops by itself after %g min)"
          % (a.port, a.mins), flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    if hooks["stop"]:
        hooks["stop"]()
    stop_camera()
    os._exit(0)   # the timer and page threads would keep the program alive


if __name__ == "__main__":
    main()
