"""Overhang check for every printed part, as it lies on the bed: the STLs in final/stl (the parts on the robot), or in the folder given.
The battery box and its floor come from the balancer's CAD, which has its own checks; they are skipped here.

A face overhangs when it points down at more than 45 deg from vertical and is not on the bed. Flat ceilings no more
than BRIDGE mm across (over small holes and pockets) are listed as bridges: any slicer prints those.

    uv run python cad/overhangs.py                  # final/stl
    uv run python cad/overhangs.py out/sample/stl   # any other folder of STLs
"""
import math
import struct
import sys
from pathlib import Path

STL = Path(__file__).resolve().parent.parent.parent.parent / "stl" / "rover"   # hardware/stl/rover
SKIP = ("battery_box", "battery_box_floor")
LIMIT = math.sin(math.radians(46))      # normal z below -this: more than 45 deg from vertical (45 deg itself passes)
BED = 0.5                               # faces this close to the bed are the first layers
BRIDGE = 4.5                            # a flat ceiling (or ledge) this narrow is a bridge


def tris(path):
    d = path.read_bytes()
    n = struct.unpack("<I", d[80:84])[0]
    for i in range(n):
        f = struct.unpack("<12f", d[84 + i * 50:84 + i * 50 + 48])
        yield f[3:6], f[6:9], f[9:12]


def _clusters(faces):
    """Group down-facing triangles that touch (share a vertex, near enough) at about the same height."""
    groups = []
    for tri in faces:
        pts = [tuple(round(c, 2) for c in p) for p in tri]
        hit = [g for g in groups if any(p in g["pts"] for p in pts)]
        if hit:
            g = hit[0]
            for other in hit[1:]:
                g["pts"] |= other["pts"]
                g["tris"] += other["tris"]
                groups.remove(other)
        else:
            g = {"pts": set(), "tris": []}
            groups.append(g)
        g["pts"] |= set(pts)
        g["tris"].append(tri)
    return groups


def check(path):
    faces = []
    for a, b, c in tris(path):
        u = [b[k] - a[k] for k in range(3)]
        v = [c[k] - a[k] for k in range(3)]
        n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
        ln = math.sqrt(sum(x * x for x in n))
        if ln and n[2] / ln < -LIMIT and min(a[2], b[2], c[2]) > BED:
            faces.append((a, b, c, ln / 2))
    over, bridges = [], []
    for g in _clusters([f[:3] for f in faces]):
        xs = [p[0] for p in g["pts"]]
        ys = [p[1] for p in g["pts"]]
        zs = [p[2] for p in g["pts"]]
        area = sum(f[3] for f in faces if f[:3] in g["tris"])
        span = max(max(xs) - min(xs), max(ys) - min(ys))
        w = min(max(xs) - min(xs), max(ys) - min(ys), area / span if span else 0.0)   # a thin strip is narrow
        info = (area, w, min(zs), (min(xs), max(xs), min(ys), max(ys)))
        (bridges if w <= BRIDGE else over).append(info)
    return over, bridges


def main():
    folder = Path(sys.argv[1]) if len(sys.argv) > 1 else STL
    bad = 0
    for p in sorted(folder.glob("*.stl")):
        if p.stem in SKIP:
            continue
        over, bridges = check(p)
        note = f"  ({len(bridges)} small bridges)" if bridges else ""
        if over:
            bad += 1
            print(f"OVERHANG  {p.stem}{note}")
            for area, w, z, bb in sorted(over, key=lambda o: -o[0])[:6]:
                print(f"    {area:6.1f} mm2, {w:4.1f} wide, at z {z:5.1f}, x {bb[0]:6.1f}..{bb[1]:6.1f} y {bb[2]:6.1f}..{bb[3]:6.1f}")
        else:
            print(f"OK        {p.stem}{note}")
    print("all parts print without supports" if not bad else f"{bad} parts have overhangs")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
