"""Places every printed part and bought block at a leg pose, and checks collisions and bed fit."""
import math
from collections import namedtuple
from typing import Callable

from build123d import Location, Part, Plane, Pos, Rot, mirror

import bought
from layout import leg_pose
from params import Robot

Placed = namedtuple("Placed", "name part side motion")
REGISTRY: list = []
_cache: dict = {}


def register(name: str, builder: Callable[[Robot], Part], side: str, motion: str = "static"):
    """side: "C" centre or "R" right (mirrored to make the left). motion: static, upper_link, lower_link, foot."""
    REGISTRY[:] = [e for e in REGISTRY if e[0] != name]
    REGISTRY.append((name, builder, side, motion))


def motion(R: Robot, c: float, kind: str) -> Location:
    if kind == "static" or c == 0:
        return Location()
    rest, now = leg_pose(0, R), leg_pose(c, R)
    if kind == "foot":
        return Pos(0, now.foot_u[0] - rest.foot_u[0], now.foot_u[1] - rest.foot_u[1])
    hip = rest.hip_u if kind == "upper_link" else rest.hip_l
    a0 = math.atan2(rest.foot_u[1] - rest.hip_u[1], rest.foot_u[0] - rest.hip_u[0])
    a1 = math.atan2(now.foot_u[1] - now.hip_u[1], now.foot_u[0] - now.hip_u[0])
    return Pos(0, *hip) * Rot(math.degrees(a1 - a0), 0, 0) * Pos(0, -hip[0], -hip[1])


def build(R: Robot, name: str, builder) -> Part:
    key = (name, repr(R))
    if key not in _cache:
        _cache[key] = builder(R)
    return _cache[key]


def place(R: Robot, comp=(0.0, 0.0), only_bought: bool = False) -> list:
    """comp = (left, right) wheel travel, + = up."""
    entries = [] if only_bought else list(REGISTRY)
    blocks = bought.blocks(R)
    for n in blocks:
        side = "R" if n in bought.FOOT_PARTS else "C"
        entries.append((n, lambda R_, n=n: bought.blocks(R_)[n], side, "foot" if side == "R" else "static"))
    out = []
    for name, builder, side, kind in entries:
        part = build(R, name, builder)
        if side == "C":
            out.append(Placed(name, part, "C", kind))
            continue
        if kind == "static":
            out.append(Placed(name, part, "R", kind))
            out.append(Placed(name, build(R, name + " (left)", lambda R_: mirror(part, Plane.YZ)), "L", kind))
            continue
        out.append(Placed(name, motion(R, comp[1], kind) * part, "R", kind))
        out.append(Placed(name, mirror(motion(R, comp[0], kind) * part, Plane.YZ), "L", kind))
    return out


_boxes: dict = {}


def _bbox(p: Part):
    hit = _boxes.get(id(p))
    if hit is None or hit[0] is not p:
        hit = _boxes[id(p)] = (p, p.bounding_box())
    return hit[1]


def _overlap(a: Part, b: Part) -> float:
    ba, bb = _bbox(a), _bbox(b)
    if (ba.max.X < bb.min.X or bb.max.X < ba.min.X or ba.max.Y < bb.min.Y or bb.max.Y < ba.min.Y
            or ba.max.Z < bb.min.Z or bb.max.Z < ba.min.Z):
        return 0.0
    inter = a & b
    return inter.volume if inter is not None else 0.0


_static_overlaps: dict = {}


def collisions(placed: list, allowed: set, tol_mm3: float = 1.0) -> list:
    """Static parts are cached by build(), so a static pair is only intersected once per process."""
    hits = []
    for i, a in enumerate(placed):
        for b in placed[i + 1:]:
            if a.name == b.name or frozenset((a.name, b.name)) in allowed:
                continue
            if a.motion == "static" and b.motion == "static":
                key = (id(a.part), id(b.part))
                if key not in _static_overlaps:
                    _static_overlaps[key] = _overlap(a.part, b.part)
                v = _static_overlaps[key]
            else:
                v = _overlap(a.part, b.part)
            if v > tol_mm3:
                hits.append((f"{a.name}_{a.side}", f"{b.name}_{b.side}", v))
    return hits


def bed_fit(part: Part, orientation: Location) -> tuple:
    bb = (orientation * part).bounding_box()
    return tuple(sorted((bb.size.X, bb.size.Y, bb.size.Z)))
