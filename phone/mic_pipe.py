"""mic_pipe.py: the phone's microphone as raw sound on stdout, for the Mac to read over ssh.

    ssh phone 'python ~/body/mic_pipe.py'          # 48 kHz, stereo, 16-bit samples, nothing else
    ssh phone 'python ~/body/mic_pipe.py --stop'

Nothing is recognised on the phone: it only passes the samples on. The microphone stops when the reader goes away
(ssh closed), on Ctrl-C, or after --secs. It can run next to the camera stream (cam_pipe.py).
"""
import argparse, os, socket, subprocess, sys, time

HOME = "/data/data/com.termux/files/home"
MASTER = HOME + "/vision/scrcpy-server.jar"
JAR = "/data/local/tmp/scrcpy-mic.jar"
VERSION = "5.0.1"
SCID = "5afe0003"                            # camera stream: 5afe0002, follow page: 5afe0001


def stop():
    subprocess.run(["su", "-c", "pkill -f '[c]om.genymobile.scrcpy.Server .*scid=%s'" % SCID], stderr=subprocess.DEVNULL)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--secs", type=float, default=900)
    ap.add_argument("--stop", action="store_true")
    a = ap.parse_args()
    stop()                                   # a stream left over from an earlier run
    if a.stop:
        return
    args = ("cp %s %s && CLASSPATH=%s app_process / com.genymobile.scrcpy.Server %s scid=%s log_level=warn "
            "tunnel_forward=true video=false audio=true audio_source=mic audio_codec=raw control=false cleanup=false "
            "raw_stream=true" % (MASTER, JAR, JAR, VERSION, SCID))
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
                    sys.exit("microphone server exited: " + server.stderr.read().decode()[-400:])
                time.sleep(0.1)
        if sock is None:
            sys.exit("could not connect to the microphone server")
        end = time.time() + a.secs
        while time.time() < end:
            data = sock.recv(16384)
            if not data:
                break
            out.write(data)
            out.flush()
    except (BrokenPipeError, KeyboardInterrupt):
        pass
    finally:
        stop()
        try:
            os.close(1)
        except OSError:
            pass


if __name__ == "__main__":
    main()
