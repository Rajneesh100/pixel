"""Fastener features shared by every printed part. Every insert and screw used is recorded for the budget check."""
from collections import Counter

from build123d import Align, Cylinder, Part, Plane, Vector

from params import DEFAULT

F = DEFAULT.fasteners
TALLY: Counter = Counter()
EPS = 0.2


def use(kind: str, n: int = 1):
    TALLY[kind] += n


def _cyl(at, direction, d, depth, extra=EPS):
    top = Vector(at) + Vector(direction).normalized() * extra
    return Plane(origin=top, z_dir=Vector(direction)) * Cylinder(
        d / 2, depth + extra, align=(Align.CENTER, Align.CENTER, Align.MAX))


def pivot_reach(R) -> float:
    """How far past the insert mouth an M3x20 reaches through a link, plus 1 mm."""
    return 20 - R.layout.link_t - 0.5 + 1


def insert_hole(part: Part, at, direction, registry: list, name: str = "insert", reach: float = 0.0) -> Part:
    """Hole for a heat-set insert entering at `at`, going into the part against `direction` (the outward normal).
    `reach` continues a clearance hole that deep for a screw longer than the insert."""
    registry.append((name, Vector(at), Vector(direction).normalized()))
    part -= _cyl(at, direction, F.insert_d, F.insert_depth)
    return part - _cyl(at, direction, F.clear_d, reach) if reach > F.insert_depth else part


def clearance_hole(part: Part, at, direction, depth: float) -> Part:
    return part - _cyl(at, direction, F.clear_d, depth)


def counterbore(part: Part, at, direction, depth: float) -> Part:
    return part - _cyl(at, direction, F.head_d, F.head_h) - _cyl(at, direction, F.clear_d, depth)


def boss(at, direction, length: float, d: float = None) -> Part:
    """Solid cylinder (default insert-boss diameter) from `at` back along -direction for `length`."""
    return Plane(origin=Vector(at), z_dir=Vector(direction)) * Cylinder(
        (d or F.boss_d) / 2, length, align=(Align.CENTER, Align.CENTER, Align.MAX))
