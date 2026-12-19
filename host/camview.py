"""camview.py: the rover's camera, live, in a browser: http://localhost:8097 (and /snap.jpg for one picture).

    .venv/bin/python camview.py [--upright] [--mins 20]

Only the camera: the tracks, the arm and the face are not touched. The picture is turned the right way up for the
phone standing upside down in its holder (--upright: the phone the right way up). Stops by itself after --mins.
"""
import argparse, io, os, subprocess, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import av
import numpy as np
from PIL import Image

PHONE = "phone"
latest = {"jpg": None, "t": 0.0}
lock = threading.Lock()
stop = threading.Event()


def camera(k):
    while not stop.is_set():
        p = subprocess.Popen(["ssh", PHONE, "python ~/body/cam_pipe.py --camera 1 --fps 15"],
                             stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        dec = av.CodecContext.create("h264", "r")
        try:
            while not stop.is_set() and (data := os.read(p.stdout.fileno(), 65536)):
                for packet in dec.parse(data):
                    for f in dec.decode(packet):
                        buf = io.BytesIO()
                        Image.fromarray(np.rot90(f.to_ndarray(format="rgb24"), k)).save(buf, "JPEG", quality=80)
                        with lock:
                            latest.update(jpg=buf.getvalue(), t=time.time())
        except Exception:
            pass
        p.kill()
        time.sleep(1)


PAGE = b"""<!doctype html><html><head><meta name=viewport content="width=device-width"><title>Rover camera</title>
<style>body{margin:0;background:#111;color:#ccc;font:14px system-ui;text-align:center}img{max-height:92vh;max-width:100%}</style>
</head><body><img src="/stream"><div>rover camera, live</div></body></html>"""


class Page(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path == "/":
            self.send_response(200); self.send_header("Content-Type", "text/html"); self.end_headers()
            self.wfile.write(PAGE)
        elif self.path.startswith("/snap.jpg"):
            with lock:
                jpg = latest["jpg"]
            if not jpg:
                self.send_response(503); self.end_headers(); return
            self.send_response(200); self.send_header("Content-Type", "image/jpeg"); self.end_headers()
            self.wfile.write(jpg)
        elif self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
            self.end_headers()
            last = 0.0
            try:
                while not stop.is_set():
                    with lock:
                        jpg, t = latest["jpg"], latest["t"]
                    if jpg and t != last:
                        last = t
                        self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                    time.sleep(0.05)
            except OSError:
                pass
        else:
            self.send_response(404); self.end_headers()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--upright", action="store_true")
    ap.add_argument("--mins", type=float, default=20)
    ap.add_argument("--port", type=int, default=8097)
    a = ap.parse_args()
    threading.Thread(target=camera, args=(1 if a.upright else -1,), daemon=True).start()
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), Page)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print("camera page: http://localhost:%d" % a.port, flush=True)
    try:
        time.sleep(a.mins * 60)
    except KeyboardInterrupt:
        pass
    stop.set()
    subprocess.run(["ssh", PHONE, "python ~/body/cam_pipe.py --stop"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


if __name__ == "__main__":
    main()
