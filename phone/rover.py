"""Talk to the rover's brain board over Wi-Fi. Runs on the phone (or any computer on the same Wi-Fi).

    python rover.py find                    # wait for the brain board to announce itself; prints its address
    python rover.py status                  # battery volts, track duties, Wi-Fi signal, round-trip time
    python rover.py drive LEFT RIGHT        # run the tracks for 1 s, then stop. Duties are -1..1 (the board caps at 1.0)
    python rover.py drive 0.25 0.25 --secs 2
    python rover.py stop
    python rover.py ping                    # 50 round trips: how fast and how reliable the link is
    python rover.py cal                     # the board's motor settings
    python rover.py flip L                  # turn the left track's direction round (flip R: the right); remembered
    python rover.py swap                    # exchange left and right; remembered
    python rover.py sv                      # arm servos: each one's pulse while it moves, off@1500 = no signal, left at 1500
    python rover.py sv 2 1500               # servo 2 to a 1500 pulse (500..2500, 1500 = middle); waits till it is there.
                                            # The board stops the servo's signal by itself once it has arrived.
                                            # The servo holds where it arrived; "sv rest" lets go slowly.
    python rover.py sv 2 off                # servo 2's signal off at once   (sv off: all four)
    python rover.py sv rest                 # let go without a drop: joints with a resting place go there slowly, then
                                            # every signal stops. (A servo now HOLDS after arriving; the board rests
                                            # by itself after 10 minutes without an order.)  sv rest 3 2400 sets one.
    python rover.py sv speed 55             # how fast servos travel (pulse units a second; 55 = about 5 degrees a
                                            # second, the default and the most the board allows). "sv speed" shows it.
    python rover.py sv at 1 500             # tell the board servo 1 is sitting at 500 (no signal sent), so its next
                                            # move is slow. Use after a board restart or after re-clipping a joint.
    python rover.py sv lim                  # each servo's travel limits (orders beyond them stop there);  sv lim 4 500 1674 sets and saves one
    python rover.py svpins                  # each servo pin: the pulse measured on it, or what an idle pin reads
    python rover.py base 0.3 --secs 1       # the arm base's motor for 1 s, then stop. Duty -1..1 (the board caps at 0.6)
    python rover.py why                     # why the board last restarted (brownout = the 5 V dipped) and how often
    python rover.py enc                     # the arm base's angle sensor: angle in degrees, magnet ok/weak/strong/none
    python rover.py probe 4 5 6             # what is on unused pins: f nothing, H held high, L held low, x not to touch
                                            # servos: 1 shoulder (pin 9), 2 elbow (10), 3 wrist (11), 4 gripper (12)

Add --ip <the board's address> to skip the search. The firmware is firmware/rover/main.cpp; the orders are listed there.
The board stops both tracks by itself when no order has arrived for 0.4 s, so `drive` keeps sending.

From other code:
    from rover import Rover
    r = Rover()            # finds the board
    r.drive(0.2, 0.2)      # call this again at least every 0.4 s
    r.stop()
"""
import socket
import sys
import time

CMD_PORT, BEACON_PORT = 4210, 4211


def find(timeout=6.0):
    """The brain board's address, from the 'rover IP VBAT' it broadcasts every 2 s. None if nothing is heard."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("", BEACON_PORT))
    s.settimeout(timeout)
    try:
        while True:
            data, (ip, _port) = s.recvfrom(128)
            words = data.decode(errors="replace").split()
            if words and words[0] == "rover":
                return ip
    except socket.timeout:
        return None
    finally:
        s.close()


class Rover:
    def __init__(self, ip=None, timeout=0.25):
        self.ip = ip or find()
        if not self.ip:
            raise RuntimeError("no rover heard on this Wi-Fi: is the brain board powered and joined?")
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(timeout)

    def raw(self, text):
        """Send one line; returns the board's answer as text, or None when none came back in time."""
        self.sock.sendto(text.encode(), (self.ip, CMD_PORT))
        try:
            return self.sock.recvfrom(128)[0].decode(errors="replace")
        except socket.timeout:
            return None

    def send(self, text):
        """Send one order; returns the board's answer as a dict, or None when no answer came back in time."""
        t0 = time.time()
        answer = self.raw(text)
        if answer is None:
            return None
        w = answer.split()
        if len(w) != 6 or w[0] != "s":
            return None
        return dict(vbat=float(w[1]), left=float(w[2]), right=float(w[3]), age_ms=int(w[4]), rssi=int(w[5]),
                    rtt_ms=(time.time() - t0) * 1000)

    def drive(self, left, right):
        return self.send(f"d {left:.3f} {right:.3f}")

    def stop(self):
        return self.send("stop")

    def status(self):
        return self.send("?")


def show(a):
    if a is None:
        return "no answer"
    return (f"battery {a['vbat']:.2f} V   left {a['left']:+.2f}  right {a['right']:+.2f}   signal {a['rssi']} dBm   "
            f"round trip {a['rtt_ms']:.1f} ms")


def main(argv):
    args = list(argv)
    ip, secs = None, 1.0
    for flag in ("--ip", "--secs"):
        if flag in args:
            k = args.index(flag)
            value = args[k + 1]
            del args[k:k + 2]
            if flag == "--ip":
                ip = value
            else:
                secs = float(value)
    if not args:
        print(__doc__)
        return 1
    what = args[0]
    if what == "find":
        found = find(8.0)
        print(found or "no rover heard")
        return 0 if found else 1
    r = Rover(ip)
    print("rover at", r.ip)
    if what == "status":
        print(show(r.status()))
    elif what == "stop":
        print(show(r.stop()))
    elif what == "drive":
        left, right = float(args[1]), float(args[2])
        end, lost = time.time() + secs, 0
        try:
            while time.time() < end:
                a = r.drive(left, right)
                lost += a is None
                time.sleep(0.1)
        finally:
            for _ in range(3):
                a = r.stop()
        print(show(a), f"  ({lost} orders unanswered)")
    elif what == "base":
        duty, end, a, first = float(args[1]), time.time() + secs, None, None
        r.raw("enc")                                   # starts the angle sensor's bus, so each answer carries the angle
        try:
            while time.time() < end:
                a = r.raw(f"b {duty:.3f}") or a
                first = first or a
                time.sleep(0.1)
        finally:
            for _ in range(3):
                r.raw("b 0")
        time.sleep(0.6)
        print("at the start:", first, "  running:", a, "  stopped:", r.raw("b 0"), "  (b DUTY ANGLE)")
    elif what in ("probe", "enc", "encdbg", "why"):
        print(r.raw(" ".join(args)) or "no answer")
    elif what in ("cal", "swap", "flip"):
        print(r.raw(" ".join(args[:2] if what == "flip" else args[:1])) or "no answer")
    elif what in ("sv", "svpins"):
        # a servo travels at about 5 degrees a second (sv speed, the most allowed); the board stops its signal 0.6 s after it has arrived
        answer = r.raw(" ".join(args))
        end = time.time() + 45.0   # half a turn at 5 degrees a second takes 36 s
        while answer and (">" in answer or "resting" in answer) and time.time() < end:
            time.sleep(0.2)
            answer = r.raw("sv") or answer
        print(answer or "no answer")
    elif what == "ping":
        times = []
        for _ in range(50):
            a = r.status()
            if a:
                times.append(a["rtt_ms"])
            time.sleep(0.02)
        if times:
            times.sort()
            print(f"{len(times)}/50 answered; round trip: middle {times[len(times) // 2]:.1f} ms, worst {times[-1]:.1f} ms")
        else:
            print("0/50 answered")
    else:
        print(__doc__)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
