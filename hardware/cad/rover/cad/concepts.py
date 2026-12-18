"""Character concepts, each adapted to our parts: the phone is the face, two printed tracks, two motors.
Looks only (solid shapes, no insides), to pick a character before designing one properly.

    uv run python cad/concepts.py       # writes out/concepts/concepts_3q.png and concepts_side.png

1 WALL-E:   cube body on triangle tracks, binocular head; the phone lies sideways behind both eyes.
2 Johnny 5: tall triangle treads, slim spine, wide visor head; the phone is the visor.
3 Vector:   low tracked body with lift arms, a screen-face head; the phone lies sideways as the face.
4 B-bot:    egg body on a tracked base; the phone stands upright as the full face.
"""
import math
import sys
from pathlib import Path

from build123d import Axis, Box, Cylinder, Part, Pos, RectangleRounded, Rot, Sphere, extrude, fillet, scale

import design as D

OUT = Path(__file__).resolve().parent.parent / "out" / "concepts"
PHONE = (139.2, 70.0)                            # screen side: long, short


def rbox(w, d, h, r, at=(0, 0, 0)) -> Part:
    """Box with all edges rounded, bottom centre at `at`."""
    b = Box(w, d, h)
    b = fillet(b.edges(), min(r, min(w, d, h) / 2 - 0.01))
    return Pos(at[0], at[1], at[2] + h / 2) * b


def face(w, h, y, zc, x=0.0, eyes=2, eye_r=None, landscape=True) -> dict:
    """A dark screen just in front of the face plane y (facing +Y), with cartoon eyes on it."""
    y += 1.0
    out = {"screen": Pos(x, y - 0.3, zc) * Rot(90, 0, 0) * extrude(RectangleRounded(w, h, 5.0), 0.6)}
    er = eye_r or min(w, h) * (0.22 if landscape else 0.17)
    gap = w * (0.26 if landscape else 0.24)
    for k, sx in enumerate((-1, 1)[:eyes]):
        ex = x + sx * gap
        ez = zc + (0 if landscape else h * 0.12)
        out[f"eye {k}"] = Pos(ex, y + 0.2, ez) * Rot(90, 0, 0) * Cylinder(er, 0.6)
        out[f"pupil {k}"] = Pos(ex + er * 0.25, y + 0.9, ez - er * 0.15) * Rot(90, 0, 0) * Cylinder(er * 0.45, 0.6)
    return out


def tracks(base_w, drive_z, links) -> dict:
    """Both tracks with their wheels, for a body this wide."""
    R = D.Rover(body=D.Body(w=base_w), track=D.Track(drive_z=drive_z, links=links))
    out = {}
    rear, front, drive = D.centres(R)
    pins = D.path_points(R, links)
    link, wheel = D.make_link(R), D.make_idler(R)
    for sx in (-1, 1):
        for n, c in (("drive", drive), ("rear", rear), ("front", front)):
            out[f"wheel {n} {sx}"] = Pos(sx * D.wheel_out(R), *c) * Rot(0, -90 * sx, 0) * wheel
        for k in range(links):
            out[f"link {sx} {k}"] = D.link_frame(R, pins[k], pins[(k + 1) % links], sx) * link
    return out, R


def walle() -> dict:
    out, R = tracks(150, 60, 36)
    zb = 16.0
    out["body"] = rbox(150, 128, 128, 6, (0, 0, zb))
    # chest details: door outline and the three-bar meter
    out["trim door"] = Pos(0, 64.6, 70) * Rot(90, 0, 0) * extrude(RectangleRounded(96, 74, 4)
                                                                 - RectangleRounded(90, 68, 3), 1.2)
    for k in range(3):
        out[f"trim bar {k}"] = Pos(-42, 64.6, 122 - k * 6) * Rot(90, 0, 0) * extrude(RectangleRounded(36, 3.5, 1), 1.2)
    zt = zb + 128
    out["neck"] = Pos(0, 34, zt + 30) * Rot(-14, 0, 0) * Cylinder(8, 64)
    hz = zt + 62
    # binocular head: two rounded eye pods joined in the middle, phone sideways behind both
    pod_w, pod_h, pod_d = 78, 80, 40
    head = rbox(pod_w, pod_d, pod_h, 14, (-37, 40, hz)) + rbox(pod_w, pod_d, pod_h, 14, (37, 40, hz))
    head += Pos(0, 40, hz + pod_h / 2) * Rot(0, 90, 0) * Cylinder(7, 20)
    yf = 40 + pod_d / 2
    for sx in (-1, 1):
        head -= Pos(sx * 35, yf + 1, hz + pod_h / 2) * Rot(90, 0, 0) * Cylinder(27, 8)
    out["head"] = head
    for sx in (-1, 1):                                       # eyes on the phone, seen through the two windows
        floor = yf + 1 - 4                                  # bottom of the 8 mm eye recess
        out[f"screen {sx}"] = Pos(sx * 35, floor + 0.4, hz + pod_h / 2) * Rot(90, 0, 0) * Cylinder(26.5, 0.6)
        out[f"eye {sx}"] = Pos(sx * 33, floor + 1.1, hz + pod_h / 2) * Rot(90, 0, 0) * Cylinder(16, 0.6)
        out[f"pupil {sx}"] = Pos(sx * 30, floor + 1.8, hz + pod_h / 2 - 3) * Rot(90, 0, 0) * Cylinder(7, 0.6)
    return out


def johnny() -> dict:
    out, R = tracks(96, 92, 46)
    out["body"] = rbox(96, 110, 46, 8, (0, 0, 22))
    out["spine"] = rbox(34, 28, 120, 6, (0, -6, 66))
    out["shoulders"] = rbox(130, 30, 24, 10, (0, -6, 160))
    for sx in (-1, 1):
        out[f"shoulder {sx}"] = Pos(sx * 66, -6, 172) * Rot(0, 90, 0) * Cylinder(15, 10)
    out["neck"] = rbox(18, 18, 26, 4, (0, -4, 184))
    hz, w, h = 206, PHONE[0] + 14, PHONE[1] + 18
    out["head"] = rbox(w, 34, h, 10, (0, 4, hz))
    for sx in (-1, 1):                                       # brow plates
        out[f"brow {sx}"] = Pos(sx * 38, 22, hz + h + 4) * Rot(-15, 0, sx * 8) * rbox(56, 10, 6, 2.5)
    out.update(face(PHONE[0] - 6, PHONE[1] - 6, 21.0, hz + h / 2))
    return out


def vector() -> dict:
    out, R = tracks(124, 40, 30)
    body = rbox(124, 150, 52, 14, (0, 0, 14))
    out["body"] = body
    hz, w, h = 60, PHONE[0] + 16, PHONE[1] + 16
    out["head"] = Pos(0, -8, hz) * Rot(-10, 0, 0) * rbox(w, 46, h, 12)
    # the face, tilted back with the head
    f = face(PHONE[0] - 4, PHONE[1] - 4, 0, 0)
    for n, p in f.items():
        out[n] = Pos(0, -8, hz) * Rot(-10, 0, 0) * Pos(0, 23.0, h / 2) * p
    for sx in (-1, 1):                                       # lift arms from the body sides to a bar in front
        out[f"arm {sx}"] = Pos(sx * 66, 30, 48) * Rot(-28, 0, 0) * rbox(8, 90, 10, 3)
        out[f"arm hub {sx}"] = Pos(sx * 66, -8, 52) * Rot(0, 90, 0) * Cylinder(10, 9)
    out["arm bar"] = Pos(0, 78, 18) * rbox(140, 12, 10, 4)
    return out


def bbot() -> dict:
    out, R = tracks(104, 46, 32)
    out["base"] = rbox(104, 130, 32, 10, (0, 0, 16))
    zc = 160.0
    egg = Pos(0, 0, zc) * scale(Sphere(1.0), (66, 60, 112))
    egg &= Pos(0, -50 + 54, zc) * Box(200, 100, 260)         # flat where the face is
    out["body"] = egg
    out["collar"] = Pos(0, 0, 50) * Cylinder(30, 8)
    out.update(face(PHONE[1] - 2, PHONE[0] - 10, 54.0, zc + 6, landscape=False))
    return out


CONCEPTS = [("1  WALL-E", walle), ("2  Johnny 5", johnny), ("3  Vector", vector), ("4  B-bot", bbot)]
COL = dict(body="#e9a82b", head="#9aa3ad", neck="#7d858e", spine="#9aa3ad", shoulders="#9aa3ad",
           shoulder="#7d858e", brow="#7d858e", base="#4a5560", collar="#7d858e", trim="#c88d1e", screen="#0f1720",
           eye="#bfe9ff", pupil="#0b1118", link="#2e2e2e", wheel="#6b6b6b", arm="#d9dde2")
COL_BY = {"3  Vector": dict(body="#3b3f45", head="#2c3035", arm="#e9a82b"),
          "4  B-bot": dict(body="#f2f2f2", base="#e9663b"),
          "2  Johnny 5": dict(body="#9aa3ad", head="#e9a82b")}


def tessellate(p):
    import numpy as np
    verts, tris = p.tessellate(0.15, 0.25)
    t = np.array([(v.X, v.Y, v.Z) for v in verts])[np.array(tris)]
    for _ in range(6):
        big = np.max(np.linalg.norm(t - np.roll(t, 1, axis=1), axis=2), axis=1) > 8
        if not big.any():
            break
        a, b, c = t[big, 0], t[big, 1], t[big, 2]
        ab, bc, ca = (a + b) / 2, (b + c) / 2, (c + a) / 2
        t = np.concatenate([t[~big], np.stack([a, ab, ca], 1), np.stack([ab, b, bc], 1), np.stack([ca, bc, c], 1),
                            np.stack([ab, bc, ca], 1)])
    return t


def draw(ax, meshes, eye, colours):
    import matplotlib
    import numpy as np
    from matplotlib.collections import PolyCollection
    v = -np.asarray(eye, float) / np.linalg.norm(eye)
    right = np.cross(v, (0, 0, 1))
    right /= np.linalg.norm(right)
    up = np.cross(right, v)
    key = -v * 0.6 + np.array([-0.4, 0.2, 0.9])
    key /= np.linalg.norm(key)
    polys, cols, depth = [], [], []
    for n, t in meshes.items():
        nrm = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-9
        keep = nrm @ v < 0
        tt, nn = t[keep], nrm[keep]
        base = np.array(matplotlib.colors.to_rgb(colours.get(n.split()[0], "#e67e22")))
        diff = np.clip(nn @ key, 0, 1)
        rim = np.clip(1 + nn @ v, 0, 1) ** 3 * 0.15            # a little edge light
        shade = 0.38 + 0.62 * diff
        if n.split()[0] in ("screen", "eye", "pupil"):
            shade = np.ones_like(diff)                           # screens glow
        c = np.clip(base * shade[:, None] + rim[:, None], 0, 1)
        polys += list(np.stack([tt @ right, tt @ up], axis=-1))
        cols += list(c)
        bias = {"screen": 6.0, "eye": 7.0, "pupil": 8.0, "lid": 3.0}.get(n.split()[0], 0.0)    # overlays draw on top of their face
        depth += list((tt @ v).mean(axis=1) - bias)
    order = np.argsort(depth)[::-1]
    ax.add_collection(PolyCollection([polys[i] for i in order], facecolors=[cols[i] for i in order],
                                     edgecolors=[cols[i] for i in order], linewidths=0.35))
    ax.autoscale()
    ax.set_aspect("equal")
    ax.set_axis_off()


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    OUT.mkdir(parents=True, exist_ok=True)
    built = []
    for name, fn in CONCEPTS:
        parts = fn()
        meshes = {n: tessellate(p) for n, p in parts.items()}
        lo = min(p.bounding_box().min.Z for p in parts.values())
        hi = max(p.bounding_box().max.Z for p in parts.values())
        wx = max(p.bounding_box().max.X for p in parts.values()) * 2
        ly = max(p.bounding_box().max.Y for p in parts.values()) - min(p.bounding_box().min.Y for p in parts.values())
        print(f"{name}: {wx:.0f} wide, {ly:.0f} long, {hi - lo:.0f} tall")
        built.append((name, meshes, dict(COL, **COL_BY.get(name, {}))))
    for fname, eye in (("concepts_3q.png", (-0.9, 1.5, 0.5)), ("concepts_side.png", (-1.0, 0.25, 0.12))):
        fig, axes = plt.subplots(2, 2, figsize=(14, 14), facecolor="#f4f1ea")
        for ax, (name, meshes, cols) in zip(axes.flat, built):
            draw(ax, meshes, eye, cols)
            ax.set_title(name, fontsize=16)
        fig.tight_layout()
        for k in range(10):
            target = OUT / (fname if k == 0 else fname.replace(".png", f"_{k}.png"))
            try:
                fig.savefig(target, dpi=90, facecolor=fig.get_facecolor())
                break
            except OSError:
                continue
        print("picture:", target)


if __name__ == "__main__":
    sys.exit(main())
