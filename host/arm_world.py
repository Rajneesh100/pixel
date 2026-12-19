"""arm_world.py: the rover's shape for the arm's safety check, from the CAD model, as a table of distances.

    hardware/cad/rover/.venv/bin/python host/arm_world.py     # writes phone/arm_world.npz (about 170 kB)

Every part of the as-printed rover (hardware/cad/rover/cad: arm_concept.robot_parts, both arm bases from arm_gearbox,
the phone) is cut into small triangles; points are scattered over their surfaces; and for every 4 mm cube of space
around the right arm the table holds how far it is to the nearest part, in mm (255 = far). The arm's own base parts
that turn with it, and the disc it stands on, are left out, as in cad/mini_arm_on_rover.py. The phone (arm.py) then
checks a pose by looking up points along the arm's links: closer than a link's half thickness is a touch.
Frame (mm): x to the rover's right, y toward its back end (the phone's face is at y = -54.5 and looks to -y),
z up from the floor. The right arm's base turns about the line x = 84, y = -30.
"""
import os, sys, time
import numpy as np
from scipy import ndimage

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.join(HERE, "..", "hardware", "cad", "rover", "cad")
sys.path.insert(0, CAD)
os.chdir(os.path.join(CAD, ".."))
import mini_arm_on_rover as R  # noqa: E402

OUT = os.path.join(HERE, "..", "phone", "arm_world.npz")
STEP = 4.0
LO = np.array([-60.0, -280.0, 0.0])          # the space around the right arm it can ever reach
HI = np.array([260.0, 200.0, 340.0])


def surface_points(solid, spacing=1.5):
    v, t = solid.tessellate(0.4, 0.3)
    v = np.array([(q.X, q.Y, q.Z) for q in v], float)
    t = np.array(t, int)
    pts = [v]
    a, b, c = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    n = np.maximum(1, (area / spacing ** 2).astype(int))
    for k in np.unique(n):
        sel = n == k
        r1, r2 = np.random.rand(sel.sum(), k, 1), np.random.rand(sel.sum(), k, 1)
        s = np.sqrt(r1)
        p = (1 - s) * a[sel, None] + s * (1 - r2) * b[sel, None] + s * r2 * c[sel, None]
        pts.append(p.reshape(-1, 3))
    return np.concatenate(pts)


def main():
    t0 = time.time()
    obs, _ = R.obstacles()
    dims = np.ceil((HI - LO) / STEP).astype(int)
    occ = np.zeros(dims, bool)
    names = []
    for name, solid, _ in obs:
        p = surface_points(solid)
        idx = np.floor((p - LO) / STEP).astype(int)
        ok = np.all((idx >= 0) & (idx < dims), axis=1)
        occ[tuple(idx[ok].T)] = True
        names.append(name)
    dist = ndimage.distance_transform_edt(~occ) * STEP           # mm from each cube to the nearest part's surface
    np.savez_compressed(OUT, dist=np.clip(np.round(dist), 0, 255).astype(np.uint8), lo=LO, step=STEP,
                        parts=np.array(sorted(set(names))))
    print(f"{len(names)} parts, grid {dims.tolist()} of {STEP} mm, {occ.sum()} cubes touch a part; "
          f"wrote {OUT} ({os.path.getsize(OUT) // 1024} kB) in {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
