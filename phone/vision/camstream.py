# Live camera frames via the scrcpy server (root) + ffmpeg.
import os, socket, subprocess, threading, time
import numpy as np

MASTER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "scrcpy-server.jar")  # the server deletes its jar,
JAR = "/data/local/tmp/scrcpy-vs.jar"  # so copy it here before each start
VERSION = "5.0.1"


class CameraStream:
    """Streams one camera as H.264 from scrcpy-server and decodes it to RGB frames (portrait W x H)."""

    def __init__(self, camera_id=0, w=480, h=640, fps=15, scid="5afe0001"):
        self.camera_id, self.w, self.h, self.scid = camera_id, w, h, scid
        self.frame, self.frame_no, self.frame_time = None, 0, 0.0
        self.running = True
        args = (f"cp {MASTER} {JAR} && CLASSPATH={JAR} app_process / com.genymobile.scrcpy.Server {VERSION} scid={scid} "
                f"log_level=warn tunnel_forward=true audio=false control=false cleanup=false raw_stream=true "
                f"video_source=camera camera_id={camera_id} camera_size=640x480 max_fps={fps} "
                f"video_codec=h264 video_bit_rate=2000000")
        self.server = subprocess.Popen(["su", "-c", args], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        self.sock = self._connect()
        turn = "transpose=1" if camera_id == 0 else "transpose=2"
        self.ffmpeg = subprocess.Popen(
            ["ffmpeg", "-loglevel", "error", "-threads", "1", "-probesize", "32",
             "-analyzeduration", "0", "-f", "h264", "-i", "pipe:0",
             "-vf", f"{turn},scale={w}:{h}", "-pix_fmt", "rgb24", "-f", "rawvideo", "pipe:1"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        threading.Thread(target=self._pump, daemon=True).start()
        threading.Thread(target=self._read, daemon=True).start()

    def _connect(self):
        for _ in range(50):
            s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            try:
                s.connect(f"\0scrcpy_{self.scid}")
                return s
            except OSError:
                s.close()
                if self.server.poll() is not None:
                    raise RuntimeError("scrcpy server exited: " + self.server.stderr.read().decode()[-500:])
                time.sleep(0.1)
        raise RuntimeError("could not connect to scrcpy server")

    def _pump(self):
        try:
            while self.running and (data := self.sock.recv(65536)):
                self.ffmpeg.stdin.write(data)
                self.ffmpeg.stdin.flush()
        except (OSError, ValueError):
            pass

    def _read(self):
        size = self.w * self.h * 3
        while self.running:
            buf = self.ffmpeg.stdout.read(size)
            if len(buf) < size:
                break
            self.frame = np.frombuffer(buf, np.uint8).reshape(self.h, self.w, 3)
            self.frame_no += 1
            self.frame_time = time.time()

    def close(self):
        self.running = False
        for f in (self.sock.close, self.ffmpeg.kill):
            try:
                f()
            except OSError:
                pass
        # "[c]om" keeps pkill from matching this su command itself.
        subprocess.run(["su", "-c", f"pkill -f '[c]om.genymobile.scrcpy.Server .*scid={self.scid}'"], stderr=subprocess.DEVNULL)


if __name__ == "__main__":
    from PIL import Image
    for cam in (0, 1):
        cs = CameraStream(cam)
        t0 = time.time()
        while cs.frame_no < 1 and time.time() - t0 < 10:
            time.sleep(0.05)
        first = time.time() - t0
        n0 = cs.frame_no
        time.sleep(3)
        print(f"camera {cam}: first frame after {first:.1f}s, {(cs.frame_no - n0) / 3:.1f} FPS decoded")
        if cs.frame is not None:
            Image.fromarray(cs.frame).save(f"stream-cam{cam}.jpg")
        cs.close()
        time.sleep(1)
