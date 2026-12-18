"""drive.py: the driver model DRIVES the rover. The watch page plus a Drive button.

    .venv/bin/python drive.py                  # page on http://localhost:8095; the tracks stay still until Drive is pressed
    .venv/bin/python drive.py --max 0.8        # cap on track power (default 0.8)

Safety:
  - It drives only in runs with a time limit (the page's buttons: 5 or 15 s; never more than 30 s a press).
  - Stop: the red button, the Esc key, or Ctrl-C here.
  - The tracks stop when the camera picture stops coming, when the Mac or the Wi-Fi drops (the phone stops passing
    orders after 0.3 s of silence), and the board stops by itself 0.4 s after its last order.
  - The model does not know table or bed edges and never chooses to stop: keep it on the floor, with room.

Orders go Mac -> phone (ssh, Tailscale) -> brain board (the phone's hotspot): ../phone/drive_pipe.py.
"""
import json, subprocess, threading, time

import watch
from watch import S, hooks

MODEL_TOP_SPEED, MODEL_TOP_TURN = 0.3, 0.3   # m/s and rad/s: the limits in the model authors' controller
STEER = 0.6          # how much of the forward range a full turn takes from the inner track and adds to the outer
MAX_RUN_S = 30.0
D = {"until": 0.0, "cmd": (0.0, 0.0), "cmd_t": 0.0, "max": 0.8, "proc": None,
     "cal": {"fwd_min": 0.63, "spin_power": 0.92, "spin_on_ms": 310, "spin_off_ms": 250}}
S.update(driving=False, left_s=0.0, tracks=[0.0, 0.0], link="starting")


def to_tracks(speed, turn):
    """(m/s, rad/s left positive) from the model -> (left, right) track power, with the phone's saved calibration.
    The tracks do not move below fwd_min, so forward power runs from fwd_min to the cap."""
    k = D["cal"]
    if speed < 0.02:
        if abs(turn) < 0.05:
            return 0.0, 0.0
        # turning on the spot, in bursts with pauses so the camera gets sharp pictures
        on, off = k["spin_on_ms"], k["spin_off_ms"]
        if off > 0 and (time.time() * 1000) % (on + off) >= on:
            return 0.0, 0.0
        p = k["spin_power"] if turn > 0 else -k["spin_power"]
        return -p, p
    s, t = speed / MODEL_TOP_SPEED, turn / MODEL_TOP_TURN * STEER
    out = []
    for x in (s - t, s + t):
        x = max(0.0, min(1.0, x))     # driving forward: the inner track slows to a stop, it never reverses
        out.append(0.0 if x < 0.05 else k["fwd_min"] + (max(D["max"], k["fwd_min"]) - k["fwd_min"]) * x)
    return out[0], out[1]


def on_path(path):
    D["cmd"] = to_tracks(path.speed, path.turn) if path is not None else (0.0, 0.0)
    D["cmd_t"] = time.time()


def link():
    """Keeps the order pipe to the phone open and sends the newest order 20 times a second while a run lasts."""
    while not watch.stopping.is_set():
        S["link"] = "connecting"
        p = D["proc"] = subprocess.Popen(["ssh", watch.PHONE, "python ~/body/drive_pipe.py --max %.2f" % D["max"]],
                                         stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)

        def listen():
            for line in p.stdout:
                S["link"] = line.decode(errors="replace").strip()
        threading.Thread(target=listen, daemon=True).start()
        was = False
        try:
            while not watch.stopping.is_set() and p.poll() is None:
                time.sleep(0.05)
                now = time.time()
                left = max(0.0, D["until"] - now)
                ready = S["link"].startswith(("ready", "link", "orders"))
                l, r = D["cmd"] if now - D["cmd_t"] < 0.3 else (0.0, 0.0)   # no fresh answer from the model: stand still
                if left > 0 and ready:
                    p.stdin.write(b"%.3f %.3f\n" % (l, r))
                    p.stdin.flush()
                    was = True
                    S.update(driving=True, left_s=round(left, 1), tracks=[round(l, 2), round(r, 2)])
                elif was or S["driving"]:
                    for _ in range(3):
                        p.stdin.write(b"stop\n")
                        p.stdin.flush()
                    was = False
                    D["until"] = 0.0
                    S.update(driving=False, left_s=0.0, tracks=[0.0, 0.0])
        except OSError:
            pass
        D["until"] = 0.0
        S.update(driving=False, left_s=0.0, tracks=[0.0, 0.0])
        p.kill()
        if not watch.stopping.is_set():
            S["link"] = "no link to the phone, trying again"
            watch.stopping.wait(3)


def post_drive(body):
    try:
        secs = float(body.get("secs", 5))
    except (TypeError, ValueError):
        secs = 5.0
    D["until"] = time.time() + max(0.0, min(MAX_RUN_S, secs))


def post_stop(body):
    D["until"] = 0.0


def stop():
    D["until"] = 0.0
    p = D["proc"]
    if p is not None and p.poll() is None:
        try:
            p.stdin.write(b"stop\nstop\n")
            p.stdin.flush()
            p.stdin.close()       # the phone script stops the tracks again when the pipe closes
            p.wait(timeout=5)
        except (OSError, subprocess.TimeoutExpired):
            p.kill()


HTML = """<p style="margin-top:16px">
<button id=go5 style="background:#2a6;color:#000;border-color:#2a6;font-weight:600">Drive 5 s</button>
<button id=go15>Drive 15 s</button>
<button id=halt style="background:#d33;color:#fff;border-color:#d33;font-weight:700">STOP (Esc)</button></p>
<table><tr><td>driving</td><td id=drv></td></tr><tr><td>tracks</td><td id=trk></td></tr><tr><td>link</td><td id=lnk></td></tr></table>
<script>
addEventListener('load',()=>{
 $('go5').onclick=()=>post('/drive',{secs:5});$('go15').onclick=()=>post('/drive',{secs:15});$('halt').onclick=()=>post('/stop',{});
 addEventListener('keydown',e=>{if(e.key=='Escape')post('/stop',{})});
 setInterval(async()=>{const s=await(await fetch('/state')).json();
  $('badge').textContent=s.driving?'DRIVING':'tracks still';$('badge').style.background=s.driving?'#d33':'#a60';
  $('drv').textContent=s.driving?s.left_s+' s left':'no';
  $('trk').textContent='left '+s.tracks[0].toFixed(2)+'   right '+s.tracks[1].toFixed(2);$('lnk').textContent=s.link},300)});
</script>"""


def more_args(ap):
    ap.add_argument("--max", type=float, default=0.8, help="cap on each track's power (0.63 is the least that moves)")


def start(a):
    D["max"] = max(0.0, min(1.0, a.max))
    try:   # the calibration tuned on the follow page
        out = subprocess.run(["ssh", "-o", "ConnectTimeout=8", watch.PHONE, "cat ~/vision/calibration.json"],
                             stdin=subprocess.DEVNULL, capture_output=True, timeout=20).stdout
        D["cal"].update({k: float(v) for k, v in json.loads(out).items() if k in D["cal"]})
    except (ValueError, OSError, subprocess.TimeoutExpired):
        print("could not read the phone's calibration: using the saved copy in drive.py", flush=True)
    print("track power: least %.2f, cap %.2f" % (D["cal"]["fwd_min"], D["max"]), flush=True)
    threading.Thread(target=link, daemon=True).start()


if __name__ == "__main__":
    hooks.update(on_path=on_path, post={"/drive": post_drive, "/stop": post_stop}, html=HTML, stop=stop,
                 banner=lambda: "DRIVING %.0f s" % S["left_s"] if S["driving"] else "tracks still")
    watch.main(more_args, start)
