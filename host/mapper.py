"""mapper.py: where the rover is, where it has been, and the places it was told to remember.

Position is worked out from what the rover can sense, with no extra hardware:
  direction  the phone's orientation sensor (reported by phone/pet_pipe.py with every answer), degrees,
             left turns positive, 0 = the way it faced when the run started
  distance   from track power and time, with speeds measured on the tiled floor 2026-12-18 by matching floor
             patterns before and after a drive (floor_moved() below): 24.5 cm/s at power 0.85, 14 cm/s at 0.75,
             so about (power - 0.61) x 100 cm/s per track. It also drifts about 4 cm right per 25 cm forward.
             Short drives with a picture before and after are measured from the floor itself instead.

Coordinates: metres, x = straight ahead at the start, y = to the left. The start of every run is "home"
(0, 0, facing 0): start the rover from the same spot each time and the remembered places line up. Without
markers on the walls the position drifts a little with every turn and metre; it is a sketch, not a survey.

Saved in memory/map.json (git-ignored): the places, and the obstacle map of the latest run.
"""
import io, json, math, os, threading, time

import numpy as np
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
FILE = os.path.join(HERE, "memory", "map.json")
CELL = 0.10                                     # metres per map square

# camera: level, 0.226 m above the floor, 53.7 degrees across the 480-pixel-wide upright picture
F_PX, CAM_H, CU, CV = 474.0, 0.226, 240.0, 320.0
# The phone can stand upside down in its holder (pet.py --flipped): the selfie camera is then at the bottom edge, about
# 0.103 m above the floor (phone's lower edge 95 mm up + 8 mm to the lens), and sees the floor from 0.15 m ahead
# instead of 0.34 m. Checked on 2026-12-19 with lines drawn at 20/30/50/100 cm on a flipped picture.
CAM_H_UPRIGHT, CAM_H_FLIPPED = 0.226, 0.103


def set_flipped(on):
    global CAM_H
    CAM_H = CAM_H_FLIPPED if on else CAM_H_UPRIGHT


def track_speed(power):
    """Metres a second for one track at this power (sign kept)."""
    return math.copysign(max(0.0, abs(power) - 0.61), power)


def floor_moved(a, b, top=380):
    """How far the camera moved over the floor between picture a and picture b (upright RGB arrays, 480 x 640):
    (forward m, left m, number of floor patterns that agreed), or None. Matches patterns on the floor in the lower
    part of the picture; a floor point at row v is CAM_H * F_PX / (v - CV) metres ahead."""
    import cv2
    g1, g2 = (cv2.cvtColor(np.asarray(i), cv2.COLOR_RGB2GRAY) for i in (a, b))
    mask = np.zeros(g1.shape, np.uint8)
    mask[top:, :] = 255
    orb = cv2.ORB_create(3000, fastThreshold=7)
    k1, d1 = orb.detectAndCompute(g1, mask)
    k2, d2 = orb.detectAndCompute(g2, None)
    if d1 is None or d2 is None:
        return None
    pts = []
    for m in cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(d1, d2):
        (u1, v1), (u2, v2) = k1[m.queryIdx].pt, k2[m.trainIdx].pt
        if v1 > top and v2 > CV + 8 and abs(u2 - u1) < 120:
            x1, x2 = F_PX * CAM_H / (v1 - CV), F_PX * CAM_H / (v2 - CV)
            pts.append((x1 - x2, (u2 - CU) * x2 / F_PX - (u1 - CU) * x1 / F_PX))
    if len(pts) < 8:
        return None
    p = np.array(pts)
    good = p[np.hypot(*(p - np.median(p, axis=0)).T) < 0.05]
    if len(good) < 6:
        return None
    f, l = good.mean(axis=0)
    return float(f), float(-l), len(good)


class Map:
    def __init__(self):
        self.lock = threading.Lock()
        self.x = self.y = 0.0
        self.heading = 0.0                     # degrees, left positive, as the phone reports it
        self.trail = [(0.0, 0.0)]
        self.places = {}                       # name -> {"x", "y", "heading", "seen", "when"}
        self.hits, self.free = {}, {}          # map squares: times seen as obstacle / as open floor
        try:
            with open(FILE) as f:
                self.places = json.load(f).get("places", {})
        except (OSError, ValueError):
            pass

    # ------------------------------------------------------------------ position
    def set_heading(self, deg):
        if deg is not None:
            with self.lock:
                self.heading = float(deg)

    def move(self, forward_m, left_m=0.0):
        """The rover moved this far in its own frame (forward, to its left)."""
        if abs(forward_m) < 1e-4 and abs(left_m) < 1e-4:
            return
        with self.lock:
            h = math.radians(self.heading)
            self.x += forward_m * math.cos(h) - left_m * math.sin(h)
            self.y += forward_m * math.sin(h) + left_m * math.cos(h)
            lx, ly = self.trail[-1]
            if math.hypot(self.x - lx, self.y - ly) > 0.08:
                self.trail.append((round(self.x, 3), round(self.y, 3)))

    def drove(self, left_power, right_power, secs):
        """Moved by track power for this long: the measured speed model."""
        v = (track_speed(left_power) + track_speed(right_power)) / 2.0
        if (left_power >= 0) == (right_power >= 0):    # not turning on the spot
            self.move(v * secs)

    # ------------------------------------------------------------------ what it saw
    def saw(self, left_m, centre_m, right_m):
        """Distances to the nearest thing to the left (about 18 degrees), straight ahead and to the right."""
        with self.lock:
            for bearing, dist in ((18.0, left_m), (0.0, centre_m), (-18.0, right_m)):
                if not dist or dist <= 0:
                    continue
                a = math.radians(self.heading + bearing)
                reach = min(dist, 1.5)
                for k in range(1, int(reach / CELL)):
                    c = self._cell(self.x + k * CELL * math.cos(a), self.y + k * CELL * math.sin(a))
                    self.free[c] = self.free.get(c, 0) + 1
                if dist < 1.5:                  # farther readings are too rough to mark a wall
                    c = self._cell(self.x + dist * math.cos(a), self.y + dist * math.sin(a))
                    self.hits[c] = self.hits.get(c, 0) + 1

    @staticmethod
    def _cell(x, y):
        return (int(math.floor(x / CELL)), int(math.floor(y / CELL)))

    # ------------------------------------------------------------------ places
    def remember(self, name, seen=""):
        name = " ".join(str(name).lower().split())[:40] or "here"
        with self.lock:
            self.places[name] = {"x": round(self.x, 3), "y": round(self.y, 3), "heading": round(self.heading, 1),
                                 "seen": str(seen)[:200], "when": time.strftime("%Y-%m-%d %H:%M")}
        self.save()
        return name

    def find(self, name):
        """The remembered place whose name best matches (whole name, then any word of it), or None."""
        name = " ".join(str(name).lower().split())
        if name in ("home", "start", "where i started", "where you started"):
            return "home", {"x": 0.0, "y": 0.0, "heading": 0.0}
        if name in self.places:
            return name, self.places[name]
        for k, v in self.places.items():
            if name and (name in k or k in name or set(name.split()) & set(k.split())):
                return k, v
        return None

    def route_to(self, x, y):
        """(degrees to turn, left positive; metres to drive) to get from here to (x, y) in a straight line."""
        with self.lock:
            dx, dy = x - self.x, y - self.y
            dist = math.hypot(dx, dy)
            turn = (math.degrees(math.atan2(dy, dx)) - self.heading + 180) % 360 - 180
        return turn, dist

    def way_back(self, spacing=0.4):
        """Points of the trail back to the start, newest first, about `spacing` metres apart."""
        with self.lock:
            pts, out = list(reversed(self.trail[:-1])), []
            lx, ly = self.x, self.y
        for px, py in pts:
            if math.hypot(px - lx, py - ly) >= spacing:
                out.append((px, py))
                lx, ly = px, py
        if not out or out[-1] != (0.0, 0.0):
            out.append((0.0, 0.0))
        return out

    def save(self):
        try:
            os.makedirs(os.path.dirname(FILE), exist_ok=True)
            with self.lock:
                data = {"places": self.places,
                        "last_run": {"trail": self.trail[-2000:],
                                     "walls": [list(c) for c, n in self.hits.items() if n >= 2 and n > self.free.get(c, 0)]}}
            with open(FILE + ".tmp", "w") as f:
                json.dump(data, f)
            os.replace(FILE + ".tmp", FILE)
        except OSError:
            pass

    def summary(self):
        with self.lock:
            here = "x %.2f m, y %.2f m, facing %.0f degrees (0 = the way it faced at the start, left positive)" % (
                self.x, self.y, self.heading)
            places = "; ".join("%s at x %.1f, y %.1f" % (k, v["x"], v["y"]) for k, v in self.places.items()) or "none yet"
        return "You are at %s. Places you remember: %s. Home is where this run started (x 0, y 0)." % (here, places)

    # ------------------------------------------------------------------ picture for the page
    def png(self, size=360):
        with self.lock:
            xs = [p[0] for p in self.trail] + [v["x"] for v in self.places.values()] + [self.x, 0.0]
            ys = [p[1] for p in self.trail] + [v["y"] for v in self.places.values()] + [self.y, 0.0]
            span = max(2.0, max(xs) - min(xs) + 1.0, max(ys) - min(ys) + 1.0)
            cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
            scale = size / span

            def px(x, y):                       # up the picture = x (ahead at the start), left = y
                return size / 2 - (y - cy) * scale, size / 2 - (x - cx) * scale
            im = Image.new("RGB", (size, size), (20, 20, 24))
            d = ImageDraw.Draw(im)
            for (i, j), n in self.free.items():
                if n >= 2:
                    u, v = px((i + .5) * CELL, (j + .5) * CELL)
                    d.rectangle((u - scale * CELL / 2, v - scale * CELL / 2, u + scale * CELL / 2, v + scale * CELL / 2), fill=(38, 44, 52))
            for (i, j), n in self.hits.items():
                if n >= 2 and n > self.free.get((i, j), 0):
                    u, v = px((i + .5) * CELL, (j + .5) * CELL)
                    d.rectangle((u - scale * CELL / 2, v - scale * CELL / 2, u + scale * CELL / 2, v + scale * CELL / 2), fill=(200, 90, 60))
            if len(self.trail) > 1:
                d.line([px(*p) for p in self.trail] + [px(self.x, self.y)], fill=(90, 170, 255), width=2)
            hu, hv = px(0, 0)
            d.rectangle((hu - 5, hv - 5, hu + 5, hv + 5), outline=(255, 255, 255))
            d.text((hu + 7, hv - 6), "home", fill=(255, 255, 255))
            for k, v in self.places.items():
                u, w = px(v["x"], v["y"])
                d.ellipse((u - 4, w - 4, u + 4, w + 4), fill=(255, 210, 0))
                d.text((u + 6, w - 6), k, fill=(255, 210, 0))
            u, v = px(self.x, self.y)
            h = math.radians(self.heading)
            tip = px(self.x + 0.25 * math.cos(h), self.y + 0.25 * math.sin(h))
            d.line((u, v, tip[0], tip[1]), fill=(60, 255, 120), width=3)
            d.ellipse((u - 6, v - 6, u + 6, v + 6), fill=(60, 255, 120))
            d.text((6, size - 16), "1 square = 10 cm   blue: path   red: obstacles", fill=(150, 150, 150))
        b = io.BytesIO()
        im.save(b, "PNG")
        return b.getvalue()
