"""Leg link: one part, used four times (upper and lower on each side)."""
import math

from build123d import Box, Cylinder, Part, Pos, Rot, Vector

from layout import leg_pose, link_angle, link_length, link_point
from params import Robot
from parts.features import clearance_hole, insert_hole

FASTENERS = {"insert": 2, "m3x20": 6}


def make_link(R: Robot, registry: list = None) -> Part:
    """Upper link at rest. The lower link is this part moved down by pivot_gap."""
    reg = [] if registry is None else registry
    L = R.layout
    rest = leg_pose(0, R)
    (y1, z1), (y2, z2) = rest.hip_u, rest.foot_u
    length = link_length(R)
    ang = math.degrees(math.atan2(z2 - z1, y2 - y1))
    x = L.link_x
    part = Pos(x, (y1 + y2) / 2, (z1 + z2) / 2) * Rot(ang, 0, 0) * Box(L.link_t, length, L.link_w)
    for y, z in ((y1, z1), (y2, z2)):
        part += Pos(x, y, z) * Rot(0, 90, 0) * Cylinder(L.link_w / 2, L.link_t)
    face = x + L.link_t / 2
    for y, z in ((y1, z1), (y2, z2)):
        part = clearance_hole(part, Vector(face, y, z), Vector(1, 0, 0), L.link_t + 1)
    a = link_angle(0, R)
    hip_l_equiv = (y1, z1)
    sy, sz = link_point(hip_l_equiv, a, L.strut_r)
    part = clearance_hole(part, Vector(face, sy, sz), Vector(1, 0, 0), L.link_t + 1)
    by, bz = link_point(hip_l_equiv, a, L.band_r)
    part = insert_hole(part, Vector(face, by, bz), Vector(1, 0, 0), reg, "band post (lower links only)")
    return part
