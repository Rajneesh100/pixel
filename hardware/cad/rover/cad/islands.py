"""Floating-region check for a part as it lies on the bed: slice it into layers and find any area of a layer that has
nothing under it (what Bambu Studio calls "floating regions"). The overhang check (overhangs.py) looks at down-facing
faces only and passes narrow ones as bridges; this catches what that misses: a bar or island that starts in mid air.

A region is floating when no cell of it sits over plastic in the layer below. Bridges are fine: their ends rest on
plastic, so the region they belong to is supported.

    uv run python cad/islands.py out/<folder>/stl          # every STL in the folder
"""
import struct
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage

CELL, LAYER = 0.2, 0.2          # grid in x, y and the layer height (mm)


def read_stl(path):
    d = Path(path).read_bytes()
    n = struct.unpack("<I", d[80:84])[0]
    a = np.frombuffer(d[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return a["v"].reshape(-1, 3, 3).astype(float)


def voxels(t):
    """Occupancy grid [layer, x, y] by casting a vertical ray through each cell's centre (even-odd rule)."""
    lo, hi = t.reshape(-1, 3).min(0), t.reshape(-1, 3).max(0)
    nx, ny = int(np.ceil((hi[0] - lo[0]) / CELL)) + 1, int(np.ceil((hi[1] - lo[1]) / CELL)) + 1
    nz = int(np.ceil((hi[2] - lo[2]) / LAYER)) + 1
    grid = np.zeros((nz, nx, ny), bool)
    xs = lo[0] + (np.arange(nx) + 0.5) * CELL
    ys = lo[1] + (np.arange(ny) + 0.5) * CELL
    zc = lo[2] + (np.arange(nz) + 0.5) * LAYER
    a, b, c = t[:, 0], t[:, 1], t[:, 2]
    hits = [[] for _ in range(nx * ny)]
    for i in range(len(t)):
        x0, x1 = min(a[i, 0], b[i, 0], c[i, 0]), max(a[i, 0], b[i, 0], c[i, 0])
        y0, y1 = min(a[i, 1], b[i, 1], c[i, 1]), max(a[i, 1], b[i, 1], c[i, 1])
        ix = np.nonzero((xs >= x0) & (xs <= x1))[0]
        iy = np.nonzero((ys >= y0) & (ys <= y1))[0]
        if not len(ix) or not len(iy):
            continue
        px, py = np.meshgrid(xs[ix], ys[iy], indexing="ij")
        d = (b[i, 1] - c[i, 1]) * (a[i, 0] - c[i, 0]) + (c[i, 0] - b[i, 0]) * (a[i, 1] - c[i, 1])
        if abs(d) < 1e-12:
            continue
        l1 = ((b[i, 1] - c[i, 1]) * (px - c[i, 0]) + (c[i, 0] - b[i, 0]) * (py - c[i, 1])) / d
        l2 = ((c[i, 1] - a[i, 1]) * (px - c[i, 0]) + (a[i, 0] - c[i, 0]) * (py - c[i, 1])) / d
        l3 = 1 - l1 - l2
        inside = (l1 >= 0) & (l2 >= 0) & (l3 >= 0)
        z = l1 * a[i, 2] + l2 * b[i, 2] + l3 * c[i, 2]
        for (u, v) in zip(*np.nonzero(inside)):
            hits[ix[u] * ny + iy[v]].append(z[u, v])
    for k, zs in enumerate(hits):
        if len(zs) < 2:
            continue
        zs = np.sort(np.round(zs, 4))
        zs = zs[np.concatenate(([True], np.diff(zs) > 1e-3))]          # one hit per surface crossing
        ix, iy = divmod(k, ny)
        for j in range(0, len(zs) - 1, 2):
            grid[(zc > zs[j]) & (zc < zs[j + 1]), ix, iy] = True
    return grid, lo


def floating(path, min_cells=4):
    """Regions (layer, area mm2, x, y) with no plastic under any of their cells."""
    t = read_stl(path)
    grid, lo = voxels(t)
    out = []
    for k in range(1, grid.shape[0]):
        lab, n = ndimage.label(grid[k])
        if not n:
            continue
        below = ndimage.binary_dilation(grid[k - 1], iterations=1)         # a cell's neighbour below also holds it
        sup = ndimage.sum(below, lab, index=np.arange(1, n + 1))
        size = ndimage.sum(np.ones_like(lab), lab, index=np.arange(1, n + 1))
        for r in np.nonzero((sup == 0) & (size >= min_cells))[0]:
            cx, cy = ndimage.center_of_mass(grid[k], lab, r + 1)
            out.append((k * LAYER, size[r] * CELL * CELL, lo[0] + cx * CELL, lo[1] + cy * CELL))
    return out


def main():
    folder = Path(sys.argv[1])
    bad = 0
    for p in sorted(folder.glob("*.stl")):
        f = floating(p)
        if f:
            bad += 1
            print(f"FLOATING  {p.stem}: " + "; ".join(f"{a:.1f} mm2 at {z:.1f} mm up (x {x:.1f}, y {y:.1f})" for z, a, x, y in f[:4]))
        else:
            print(f"OK        {p.stem}")
    print("nothing starts in mid air" if not bad else f"{bad} parts have floating regions")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
