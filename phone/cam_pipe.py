"""cam_pipe.py: the phone's camera as raw H.264 video on stdout, for the Mac to read over ssh.

    ssh phone 'python ~/body/cam_pipe.py'          # front camera, 640x480, 30 frames a second
    ssh phone 'python ~/body/cam_pipe.py --stop'   # stop a stream that was left running

Nothing is decoded on the phone: the camera's own encoder makes the video and this only passes the bytes on.
The camera stops when the reader goes away (ssh closed), on Ctrl-C, or after --secs, so it cannot be left
running by accident. It refuses to start while the follow page holds the camera.
"""
import argparse, os, socket, subprocess, sys, time

HOME = "/data/data/com.termux/files/home"
MASTER = HOME + "/vision/scrcpy-server.jar"  # the server deletes its jar, so it is copied before each start
JAR = "/data/local/tmp/scrcpy-pipe.jar"
VERSION = "5.0.1"
SCID = "5afe0002"                            # the follow page (camstream.py) uses 5afe0001


def su(cmd, **kw):
    return subprocess.run(["su", "-c", cmd], **kw)


def stop():
    # "[c]om" keeps pkill from matching this su command itself.
    su("pkill -f '[c]om.genymobile.scrcpy.Server .*scid=%s'" % SCID, stderr=subprocess.DEVNULL)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=1, help="1 = selfie camera (the rover's view ahead), 0 = back")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--kbit", type=int, default=2000)
    ap.add_argument("--secs", type=float, default=900, help="stop by itself after this long")
    ap.add_argument("--stop", action="store_true")
    a = ap.parse_args()
    if a.stop:
        stop()
        return
    busy = su("pgrep -f '[c]om.genymobile.scrcpy.Server .*video_source=camera'", stdout=subprocess.PIPE).stdout.strip()
    if busy:
        sys.exit("camera busy: another camera stream is running (the follow page?). Stop it first.")

    args = ("cp %s %s && CLASSPATH=%s app_process / com.genymobile.scrcpy.Server %s scid=%s log_level=warn "
            "tunnel_forward=true audio=false control=false cleanup=false raw_stream=true video_source=camera "
            "camera_id=%d camera_size=640x480 max_fps=%d video_codec=h264 video_bit_rate=%d"
            % (MASTER, JAR, JAR, VERSION, SCID, a.camera, a.fps, a.kbit * 1000))
    server = subprocess.Popen(["su", "-c", args], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    out = sys.stdout.buffer
    try:
        sock = None
        for _ in range(200):          # up to 20 s: the server starts slowly when the phone is busy
            s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            try:
                s.connect("\0scrcpy_" + SCID)
                sock = s
                break
            except OSError:
                s.close()
                if server.poll() is not None:
                    sys.exit("camera server exited: " + server.stderr.read().decode()[-400:])
                time.sleep(0.1)
        if sock is None:
            sys.exit("could not connect to the camera server")
        end = time.time() + a.secs
        while time.time() < end:
            data = sock.recv(65536)
            if not data:
                break
            out.write(data)   # raises BrokenPipeError when the Mac stops reading
            out.flush()
    except (BrokenPipeError, KeyboardInterrupt):
        pass
    finally:
        stop()
        try:
            os.close(1)       # so Python's exit does not complain about the closed pipe
        except OSError:
            pass


if __name__ == "__main__":
    main()
