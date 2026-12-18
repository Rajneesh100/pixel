"""Object follower: detection box in the camera image -> (speed m/s, turn rad/s). No sim imports, so the phone runs it as is."""
import math
from dataclasses import dataclass


@dataclass
class Detection:
    cx: float           # box centre, 0 = left edge, 1 = right edge
    cy: float           # 0 = top, 1 = bottom
    w: float            # box size as a fraction of the image
    h: float
    score: float = 1.0
    label: str = ""


# Typical real widths (m) of COCO objects worth following. Distance comes from the box width, so a new
# object needs its width here or passed as object_w.
WIDTHS_M = {
    "bottle": 0.08, "cup": 0.08, "wine glass": 0.08, "cell phone": 0.075, "book": 0.15, "bowl": 0.15,
    "sports ball": 0.22, "teddy bear": 0.25, "potted plant": 0.25, "backpack": 0.3, "laptop": 0.33,
    "cat": 0.15, "dog": 0.25, "chair": 0.45, "person": 0.45,
}


def coco(name):
    """COCO names as both detectors spell them: 'sports_ball' (YOLO) and 'sports ball' (SSD) are the same."""
    return name.strip().lower().replace("_", " ")


@dataclass
class FollowConfig:
    target: str = "bottle"      # COCO name of what to follow
    object_w: float = None      # m, its real width; None = look it up in WIDTHS_M
    hfov_deg: float = 53.7      # camera field of view across the image: Redmi 4 selfie camera, phone upright
    stop_m: float = 0.3         # m, camera to object centre; leaves ~10 cm between the robot's front and a bottle
    slow_m: float = 1.3         # full speed while farther than this, then ease off toward stop_m
    max_speed: float = 0.35     # m/s, inside the policy's +-0.4 training range
    min_speed: float = 0.12     # m/s, the slowest approach; slower commands stall on an uphill
    max_turn: float = 1.0       # rad/s
    k_turn: float = 2.0         # rad/s per rad of bearing
    aim_cone_deg: float = 16.0  # bearing at which forward speed drops to zero, so it turns first when far off
    smooth_s: float = 0.15      # time constant of the box filter
    hold_s: float = 0.6         # keep the last command this long after losing the object
    search_turn: float = 0.9    # rad/s, turn toward where it was last seen
    search_s: float = 14.0      # give up after about two turns
    stuck_s: float = 3.0        # driving forward this long without getting closer = stuck on something
    stuck_closer: float = 1.04  # the distance must shrink by this factor within stuck_s
    back_s: float = 1.5         # then reverse this long while turning, and try again
    back_speed: float = -0.15
    back_turn: float = 0.6
    near_m: float = 0.15        # stalled this close to stop_m (a bump in front) counts as arrived; arrived holds out to here
    arrive_band_m: float = 0.1  # after arriving, back off if it comes this much closer than stop_m
    min_score: float = 0.4

    def __post_init__(self):
        self.target = coco(self.target)
        if self.object_w is None:
            if self.target not in WIDTHS_M:
                raise ValueError(f"no width known for {self.target!r}: pass object_w (m)")
            self.object_w = WIDTHS_M[self.target]


class Follower:
    def __init__(self, cfg: FollowConfig = None):
        self.cfg = cfg or FollowConfig()
        self.reset()

    def reset(self):
        self.seen, self.lost_s, self.side, self.state = None, math.inf, 1.0, "idle"
        self.cmd = (0.0, 0.0)
        self.push_s, self.push_d, self.back_left = 0.0, 0.0, 0.0

    def seek(self):
        """Start by looking around for the object."""
        self.reset()
        self.lost_s, self.state = self.cfg.hold_s, "searching"

    def pick(self, dets):
        """The detection of the target among all of a frame's detections (the surest one), or None."""
        mine = [d for d in dets if coco(d.label) == self.cfg.target and d.score >= self.cfg.min_score]
        return max(mine, key=lambda d: d.score, default=None)

    def locate(self, det: Detection):
        """(bearing rad, right positive; distance m) of a detection."""
        t = math.tan(math.radians(self.cfg.hfov_deg) / 2)
        return math.atan((2 * det.cx - 1) * t), self.cfg.object_w / (2 * t * max(det.w, 1e-3))

    @property
    def distance(self):
        return self.seen[1] if self.seen else None

    def update(self, det: Detection, dt: float):
        """Call once per camera frame, with det=None when nothing was seen. Returns (speed, turn)."""
        c = self.cfg
        if self.back_left > 0:
            self.back_left -= dt
            if det is not None:
                self.seen, self.lost_s = self.locate(det), 0.0
            self.state, self.cmd = "unsticking", (c.back_speed, self.side * c.back_turn)
            return self.cmd
        if det is not None:
            b, dist = self.locate(det)
            a = 1.0 if self.seen is None or self.lost_s > c.hold_s else 1 - math.exp(-dt / c.smooth_s)
            prev = self.seen or (b, dist)
            self.seen = (prev[0] + a * (b - prev[0]), prev[1] + a * (dist - prev[1]))
            self.lost_s = 0.0
        else:
            self.lost_s += dt
        if det is None and (self.state == "arrived" or (self.seen is not None and self.seen[1] <= c.slow_m)):
            self.cmd = (0.0, 0.0)
            if self.state != "arrived" and self.lost_s > c.hold_s:
                self.state = "searching"
            elif self.state != "arrived":
                self.state = "holding"
            if self.state != "searching":
                return self.cmd
        if self.seen is not None and self.lost_s <= c.hold_s:
            bearing, dist = self.seen
            self.side = -1.0 if bearing > 0 else 1.0
            turn = max(-c.max_turn, min(c.max_turn, -c.k_turn * bearing))
            ease = min(1.0, max(0.0, (dist - c.stop_m) / (c.slow_m - c.stop_m)))
            aim = max(0.0, 1 - abs(bearing) / math.radians(c.aim_cone_deg))
            speed = max(c.min_speed, c.max_speed * ease) * aim
            if dist <= c.stop_m or (self.state == "arrived" and dist <= c.stop_m + c.near_m):
                self.state = "arrived"
                speed = -c.min_speed if dist < c.stop_m - c.arrive_band_m else 0.0
            else:
                self.state = "tracking" if det is not None else "holding"
            self._watch_progress(speed, dist, dt)
            if self.state == "arrived":
                speed = min(speed, 0.0)
            self.cmd = (speed, turn)
        elif self.lost_s <= c.hold_s + c.search_s:
            self.state, self.cmd = "searching", (0.0, self.side * c.search_turn)
        else:
            self.state, self.cmd = "idle", (0.0, 0.0)
        return self.cmd

    def _watch_progress(self, speed, dist, dt):
        c = self.cfg
        if speed < c.min_speed * 0.5 or self.state != "tracking":
            self.push_s = 0.0
            return
        if self.push_s == 0.0 or dist * c.stuck_closer < self.push_d:
            self.push_s, self.push_d = dt, dist
            return
        self.push_s += dt
        if self.push_s >= c.stuck_s:
            self.push_s = 0.0
            if dist <= c.stop_m + c.near_m:
                self.state = "arrived"
                return
            self.back_left = c.back_s
            self.side = -self.side


@dataclass
class PlayConfig:
    kick_m: float = 0.5         # m, camera to object centre: close enough to charge
    aim_deg: float = 10.0       # and this well centred
    kick_s: float = 0.7         # charge at full speed this long (by then it is too close for the camera to see)
    recoil_s: float = 0.8       # then back up this long, straight
    recoil_speed: float = -0.2  # m/s


class Player(Follower):
    """Play with the object like a ball: drive at it, charge through it at full speed, back off, find it again
    (it has usually rolled away), and go again. The approach, the search and getting unstuck are the follower's."""

    def __init__(self, cfg: FollowConfig = None, play: PlayConfig = None):
        self.play = play or PlayConfig()
        super().__init__(cfg)
        self.cfg.stop_m = self.play.kick_m
        self.cfg.slow_m = self.play.kick_m + 0.05   # no easing off on the way in: full speed until the charge

    def reset(self):
        super().reset()
        self.phase, self.phase_left, self.kicks = "", 0.0, 0

    def update(self, det: Detection, dt: float):
        p = self.play
        if self.phase_left > 0:
            self.phase_left -= dt
            if self.phase == "kick":
                self.state, self.cmd = "kicking", (self.cfg.max_speed, 0.0)
                if self.phase_left <= 0:
                    self.phase, self.phase_left = "recoil", p.recoil_s
            else:
                self.state, self.cmd = "recoiling", (p.recoil_speed, 0.0)
                if self.phase_left <= 0:
                    # look again from scratch: where it was before the charge says nothing about where it went
                    self.phase, self.seen, self.lost_s, self.state = "", None, self.cfg.hold_s, "searching"
            return self.cmd
        cmd = super().update(det, dt)
        if self.state == "arrived" and self.seen and abs(self.seen[0]) <= math.radians(p.aim_deg):
            self.kicks += 1
            self.phase, self.phase_left = "kick", p.kick_s
            self.state, self.cmd = "kicking", (self.cfg.max_speed, 0.0)
        return self.cmd
