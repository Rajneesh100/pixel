"""drive_pipe.py: track orders from the Mac, read from stdin and passed to the brain board.

    ssh phone 'python ~/body/drive_pipe.py'      # then one line per order:  LEFT RIGHT   (power -1..1)   or   stop

The Mac sends an order about 20 times a second while it drives. The tracks stop when:
  - a "stop" line arrives, or the Mac closes the pipe (ssh ended);
  - no order has arrived for 0.3 s (this script stops sending, and the board stops by itself 0.4 s after its last order).
Power is capped at --max. Prints "ready IP" once the board is found, then a line a second about the link.
"""
import argparse, select, sys, time

sys.path.insert(0, "/data/data/com.termux/files/home")
from rover import Rover

QUIET_S = 0.3


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--max", type=float, default=1.0, help="cap on each track's power, 0..1")
    ap.add_argument("--ip", default=None)
    a = ap.parse_args()
    cap = max(0.0, min(1.0, a.max))
    try:
        rover = Rover(ip=a.ip, timeout=0.1)
    except RuntimeError as e:
        print("no board: %s" % e, flush=True)
        return
    print("ready %s" % rover.ip, flush=True)
    last_order, last_say, moving, sent, lost, buf = 0.0, time.time(), False, 0, 0, b""
    try:
        while True:
            ready, _, _ = select.select([sys.stdin], [], [], 0.05)
            now = time.time()
            if ready:
                data = sys.stdin.buffer.read1(4096)
                if not data:
                    break                      # the Mac closed the pipe
                buf += data
                *lines, buf = buf.split(b"\n")
                if lines:
                    w = lines[-1].split()      # only the newest order matters
                    try:
                        left, right = (0.0, 0.0) if w[:1] == [b"stop"] else (float(w[0]), float(w[1]))
                    except (ValueError, IndexError):
                        left = right = 0.0
                    left, right = (max(-cap, min(cap, v)) for v in (left, right))
                    if left or right:
                        ans = rover.drive(left, right)
                        moving, last_order = True, now
                    else:
                        ans = rover.stop()
                        moving = False
                    sent += 1
                    lost += ans is None
            elif moving and now - last_order > QUIET_S:
                rover.stop()
                moving = False
                print("orders stopped arriving: tracks stopped", flush=True)
            if now - last_say > 1.0:
                if sent:
                    print("link %d orders, %d unanswered" % (sent, lost), flush=True)
                last_say, sent, lost = now, 0, 0
    except (BrokenPipeError, KeyboardInterrupt):
        pass
    finally:
        for _ in range(3):
            rover.stop()


if __name__ == "__main__":
    main()
