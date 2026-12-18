# Per-thread CPU (100% = one core) of the demo's processes over 5 s. Run as root.
import os, time
WATCH = ("python3", "ffmpeg", "app_process", "surfaceflinger", "system_server")
def ticks():
    out = {}
    for pid in filter(str.isdigit, os.listdir("/proc")):
        try:
            cmd = open(f"/proc/{pid}/cmdline").read().split("\0")
            comm = "live.py" if "live.py" in cmd else os.path.basename(cmd[0])
            if not comm.startswith(WATCH + ("live.py",)):
                continue
            for tid in os.listdir(f"/proc/{pid}/task"):
                st = open(f"/proc/{pid}/task/{tid}/stat").read().rsplit(")", 1)[1].split()
                out[(comm, open(f"/proc/{pid}/task/{tid}/comm").read().strip(), tid)] = int(st[11]) + int(st[12])
        except OSError:
            pass
    return out
a = ticks(); time.sleep(5); b = ticks()
per = {}
for k, v in sorted(b.items(), key=lambda kv: kv[1] - a.get(kv[0], kv[1]), reverse=True):
    d = (v - a.get(k, v)) / 5
    per[k[0]] = per.get(k[0], 0) + d
    if d >= 8:
        print(f"  {k[0]:14s} {k[1]:16s} {d:5.0f}%")
print("per process:", {k: round(v) for k, v in per.items()})
