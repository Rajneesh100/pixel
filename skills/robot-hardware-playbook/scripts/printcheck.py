#!/usr/bin/env python3
"""printcheck: will this STL print on an FDM printer with no supports, as it lies in the file?

It looks at each part the way a slicer does: z up, lowest point on the bed, sliced into layers.

  floating    part of a layer with nothing under it and nothing beside it to hang from     FAIL
  ledge       an overhang held on one side only, reaching past --ledge mm                  FAIL (WARN above half)
  bridge      a flat span held at both ends: ok up to --bridge-ok, WARN up to --bridge-max, FAIL beyond
  steep       a down-facing slope steeper than --angle from vertical, wider than --bridge-ok   FAIL
  neck        a thin cross-section between thicker parts: where it snaps if loaded across the layers   WARN
  bed         bigger than the bed (FAIL); no real flat face on the bed, or tall and thin on a small foot (WARN)
  mesh        open or non-manifold edges: every other result is unreliable                 WARN
  pieces      more than one separate body (fine for a plate of parts, a bug for one part)  info

Usage:
  python printcheck.py part.stl [more.stl | folder ...] [--bed 180x180x180] [--angle 45] [--json]
  uv run --with numpy --with scipy python printcheck.py out/stl/

Exit code 1 when any part FAILs. Orient each STL as it will print before checking: slicers keep the
file's orientation unless someone rotates it. The defaults are the conservative rules that gave clean
prints on a Bambu A1 mini in PLA at 0.2 mm layers; loosen them with the flags for a tuned printer.
"""
import argparse
import json
import math
import re
import struct
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

EIGHT = np.ones((3, 3), bool)
JX, JY = 0.01371, 0.00829  # sample points sit off the grid, by different amounts in x and y, so rays never run
                           # exactly through CAD edges and corners (equal offsets put them on 45 degree lines)


# ----------------------------------------------------------------------------------------------- loading

def load_stl(path):
    """Triangles as an (n, 3, 3) float array; binary or ASCII STL."""
    data = Path(path).read_bytes()
    if len(data) >= 84:
        n = struct.unpack("<I", data[80:84])[0]
        if len(data) == 84 + 50 * n:
            rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
            return rec["v"].reshape(-1, 3, 3).astype(float)
    nums = re.findall(rb"vertex\s+(\S+)\s+(\S+)\s+(\S+)", data)
    if not nums:
        raise ValueError("not an STL file")
    return np.array(nums, dtype=float).reshape(-1, 3, 3)


def turn(t, spec):
    """Rotate about the global axes in order, e.g. "x180" or "y90,z45"."""
    for step in filter(None, (p.strip().lower() for p in spec.split(","))):
        ax, deg = step[0], math.radians(float(step[1:]))
        c, s = math.cos(deg), math.sin(deg)
        R = {"x": [[1, 0, 0], [0, c, -s], [0, s, c]], "y": [[c, 0, s], [0, 1, 0], [-s, 0, c]],
             "z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[ax]
        t = t @ np.array(R).T
    return t


def open_edges(t):
    """Edges not shared by exactly two triangles (0 for a clean, closed mesh)."""
    v, inv = np.unique(np.round(t.reshape(-1, 3), 4), axis=0, return_inverse=True)
    f = inv.reshape(-1, 3)
    e = np.sort(np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), axis=1)
    e = e[e[:, 0] != e[:, 1]]
    _, counts = np.unique(e, axis=0, return_counts=True)
    return int((counts != 2).sum())


# ----------------------------------------------------------------------------------------------- faces

def face_checks(t, args):
    """Steep down-facing patches (not near-flat, not on the bed), and the flat contact on the bed."""
    u, w = t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]
    n = np.cross(u, w)
    area2 = np.linalg.norm(n, axis=1)
    ok = area2 > 1e-12
    nz = np.zeros(len(t))
    nz[ok] = n[ok, 2] / area2[ok]
    area = area2 / 2
    zmin = t[:, :, 2].min(1)
    zmax = t[:, :, 2].max(1)

    on_bed = (zmax < 0.02) & (nz < -0.999)              # truly flat on the bed
    bed_area = float(area[on_bed].sum())
    if on_bed.any():
        pts = t[on_bed].reshape(-1, 3)
        foot = (pts[:, 0].min(), pts[:, 0].max(), pts[:, 1].min(), pts[:, 1].max())
    else:
        foot = None

    # Down-facing faces steeper than the limit, above the first layers, grouped into connected patches. Flat
    # ceilings alone are left to the layer check (bridge / ledge / floating); a patch with real slope in it (a
    # curved hole top, a sloped underside) is judged by its width: narrow ones are small-hole tops, wide ones fail.
    limit = math.sin(math.radians(args.angle + 1))       # more than --angle from vertical (the angle itself passes)
    flat = math.cos(math.radians(12))                   # within 12 deg of flat counts as a flat ceiling
    down = (nz < -limit) & (zmax > 0.5)
    patches = []
    idx = np.nonzero(down)[0]
    if len(idx):
        _, inv = np.unique(np.round(t[idx].reshape(-1, 3), 3), axis=0, return_inverse=True)
        vid = inv.reshape(-1, 3)
        rows = np.repeat(np.arange(len(idx)), 3)
        m = coo_matrix((np.ones(len(rows)), (rows, vid.ravel())), shape=(len(idx), vid.max() + 1)).tocsr()
        ncomp, lab = connected_components(m @ m.T, directed=False)
        for c in range(ncomp):
            sel = idx[lab == c]
            sloped = float(area[sel][nz[sel] > -flat].sum())
            if sloped < 1.0:
                continue
            pts = t[sel].reshape(-1, 3)
            a = float(area[sel].sum())
            dx, dy = np.ptp(pts[:, 0]), np.ptp(pts[:, 1])
            span = max(dx, dy)
            width = min(dx, dy, a / span if span else 0.0)
            patches.append(dict(area=a, width=float(width), z=float(pts[:, 2].min()),
                                x=float(pts[:, 0].mean()), y=float(pts[:, 1].mean())))
    return bed_area, foot, patches


# ----------------------------------------------------------------------------------------------- layers

def ray_hits(t, x0, y0, s, nx, ny):
    """Where vertical rays through each cell centre cross the surface: (column, z, face points up)."""
    a, b, c = t[:, 0], t[:, 1], t[:, 2]
    d = (b[:, 1] - c[:, 1]) * (a[:, 0] - c[:, 0]) + (c[:, 0] - b[:, 0]) * (a[:, 1] - c[:, 1])
    xs, ys = t[:, :, 0], t[:, :, 1]
    i0 = np.ceil((xs.min(1) - x0 - JX) / s - 0.5).astype(int)
    i1 = np.floor((xs.max(1) - x0 - JX) / s - 0.5).astype(int)
    j0 = np.ceil((ys.min(1) - y0 - JY) / s - 0.5).astype(int)
    j1 = np.floor((ys.max(1) - y0 - JY) / s - 0.5).astype(int)
    i0, j0 = np.maximum(i0, 0), np.maximum(j0, 0)
    i1, j1 = np.minimum(i1, nx - 1), np.minimum(j1, ny - 1)
    live = (np.abs(d) > 1e-12) & (i1 >= i0) & (j1 >= j0)
    out_c, out_z, out_u = [], [], []

    def test(tri, ii, jj):
        px = x0 + (ii + 0.5) * s + JX
        py = y0 + (jj + 0.5) * s + JY
        A, B, C, D = a[tri], b[tri], c[tri], d[tri]
        l1 = ((B[..., 1] - C[..., 1]) * (px - C[..., 0]) + (C[..., 0] - B[..., 0]) * (py - C[..., 1])) / D
        l2 = ((C[..., 1] - A[..., 1]) * (px - C[..., 0]) + (A[..., 0] - C[..., 0]) * (py - C[..., 1])) / D
        l3 = 1 - l1 - l2
        inside = (l1 >= -1e-9) & (l2 >= -1e-9) & (l3 >= -1e-9)      # on a shared edge both count; deduped later
        z = l1 * A[..., 2] + l2 * B[..., 2] + l3 * C[..., 2]
        out_c.append((ii * ny + jj)[inside])
        out_z.append(z[inside])
        out_u.append((D > 0)[inside])

    ni, nj = i1 - i0 + 1, j1 - j0 + 1
    small = live & (ni <= 4) & (nj <= 4)                 # most triangles: test all at once on a 4 x 4 patch
    tri = np.nonzero(small)[0]
    if len(tri):
        di, dj = np.meshgrid(np.arange(4), np.arange(4), indexing="ij")
        di, dj = di.ravel()[None, :], dj.ravel()[None, :]
        ii, jj = i0[tri, None] + di, j0[tri, None] + dj
        keep = (ii <= i1[tri, None]) & (jj <= j1[tri, None])
        T = np.broadcast_to(tri[:, None], ii.shape)
        test(T[keep], ii[keep], jj[keep])
    for k in np.nonzero(live & ~small)[0]:               # the big ones one by one
        ii, jj = np.meshgrid(np.arange(i0[k], i1[k] + 1), np.arange(j0[k], j1[k] + 1), indexing="ij")
        test(np.full(ii.size, k), ii.ravel(), jj.ravel())
    if not out_c:
        return np.zeros(0, int), np.zeros(0), np.zeros(0, bool)
    return np.concatenate(out_c), np.concatenate(out_z), np.concatenate(out_u)


def clean_hits(col, z, up):
    """Drop a repeat hit where a ray passes exactly through a shared edge; drop the last hit of any column
    with an odd count (a hole in the mesh), so the inside/outside parity stays sane. Returns hits sorted by z."""
    o = np.lexsort((z, col))
    col, z, up = col[o], z[o], up[o]
    if len(col) > 1:
        rep = np.concatenate(([False], (col[1:] == col[:-1]) & (np.abs(np.diff(z)) < 1e-6) & (up[1:] == up[:-1])))
        col, z, up = col[~rep], z[~rep], up[~rep]
    counts = np.bincount(col) if len(col) else np.zeros(0, int)
    odd = np.nonzero(counts % 2)[0]
    if len(odd):
        last = np.searchsorted(col, odd, side="right") - 1
        keep = np.ones(len(col), bool)
        keep[last] = False
        col, z = col[keep], z[keep]
    o = np.argsort(z, kind="stable")
    return col[o], z[o], len(odd)


def march(U, solid, ui, uj, di, dj, maxsteps):
    """From each unsupported cell, walk in one direction until leaving the unsupported region.
    Returns the step count at the exit and whether the exit cell is supported plastic (an anchor)."""
    nx, ny = U.shape
    L = np.full(len(ui), np.inf)
    anchor = np.zeros(len(ui), bool)
    active = np.arange(len(ui))
    for step in range(1, maxsteps + 1):
        if not len(active):
            break
        ni, nj = ui[active] + di * step, uj[active] + dj * step
        inb = (ni >= 0) & (ni < nx) & (nj >= 0) & (nj < ny)
        stay = np.zeros(len(active), bool)
        stay[inb] = U[ni[inb], nj[inb]]
        ex = ~stay
        hit = np.zeros(len(active), bool)
        hit[inb] = solid[ni[inb], nj[inb]]
        L[active[ex]] = step
        anchor[active[ex]] = hit[ex]
        active = active[stay]
    return L, anchor


DIRS = [((1, 0), (-1, 0)), ((0, 1), (0, -1)), ((1, 1), (-1, -1)), ((1, -1), (-1, 1))]


def layer_checks(t, args):
    lo, hi = t.reshape(-1, 3).min(0), t.reshape(-1, 3).max(0)
    s, h = args.cell, args.layer
    nx = int(math.ceil((hi[0] - lo[0]) / s)) + 2
    ny = int(math.ceil((hi[1] - lo[1]) / s)) + 2
    x0, y0 = lo[0] - s, lo[1] - s
    nz = max(1, int(math.ceil(hi[2] / h)))
    col, z, up = ray_hits(t, x0, y0, s, nx, ny)
    col, z, bad_cols = clean_hits(col, z, up)

    reach = int(round(h * math.tan(math.radians(args.angle)) / s))
    maxsteps = int(math.ceil(2 * args.bridge_max / s)) + 2
    parity = np.zeros(nx * ny, np.uint8)
    ptr = 0
    prev = None
    prev_lab = None
    regions = []          # per layer: areas (cells), centroids
    links = []            # per layer k>0: (prev_label, label) pairs that overlap
    issues = []
    first_area = 0

    def xy(i, j):
        return float(x0 + (i + 0.5) * s + JX), float(y0 + (j + 0.5) * s + JY)

    for k in range(nz):
        zc = (k + 0.5) * h
        end = np.searchsorted(z, zc)
        if end > ptr:
            np.bitwise_xor.at(parity, col[ptr:end], 1)
            ptr = end
        solid = parity.reshape(nx, ny).astype(bool)
        lab, n = ndimage.label(solid, structure=EIGHT)
        areas = np.bincount(lab.ravel(), minlength=n + 1)[1:]
        cents = ndimage.center_of_mass(solid, lab, np.arange(1, n + 1)) if n else []
        regions.append((areas, cents))
        if k == 0:
            first_area = int(solid.sum())
        else:
            both = (lab > 0) & (prev_lab > 0)
            pairs = np.unique(np.stack([prev_lab[both], lab[both]], 1), axis=0) if both.any() else np.zeros((0, 2), int)
            links.append(pairs)
            sup = ndimage.binary_dilation(prev, structure=EIGHT, iterations=reach) if reach else prev
            U = solid & ~sup
            if U.any() and k * h >= args.first_layers:       # lower down it just droops onto the bed
                issues += unsupported(U, solid, k, s, h, maxsteps, xy, args)
        prev, prev_lab = solid, lab

    necks = find_necks(regions, links, s, h, x0, y0, args)
    pieces = count_pieces(regions, links, s, h)
    return issues, necks, pieces, bad_cols, first_area * s * s


def unsupported(U, solid, k, s, h, maxsteps, xy, args):
    """Classify the unsupported regions of one layer: floating, ledge (held on one side), or bridge."""
    out = []
    anchors = solid & ~U
    ulab, un = ndimage.label(U, structure=EIGHT)
    near = ndimage.binary_dilation(anchors, structure=EIGHT)
    held = np.asarray(ndimage.maximum(near, ulab, np.arange(1, un + 1)), bool).reshape(-1)
    sizes = np.bincount(ulab.ravel(), minlength=un + 1)[1:]
    for r in np.nonzero(~held & (sizes >= 1))[0]:
        i, j = ndimage.center_of_mass(U, ulab, r + 1)
        x, y = xy(i, j)
        out.append(dict(kind="floating", z=k * h, x=x, y=y, area=float(sizes[r] * s * s),
                        value=float(sizes[r] * s * s)))
    dist = ndimage.distance_transform_edt(~anchors) * s
    # a cell this close to plastic it can hang from prints as a slight overhang, however it is held
    mask = U & np.isin(ulab, np.nonzero(held)[0] + 1) & (dist > args.ledge / 2)
    if not mask.any():
        return out
    ui, uj = np.nonzero(mask)
    span = np.full(len(ui), np.inf)
    for (a, b) in DIRS:
        La, Aa = march(U, solid, ui, uj, a[0], a[1], maxsteps)
        Lb, Ab = march(U, solid, ui, uj, b[0], b[1], maxsteps)
        step = s * (math.sqrt(2) if a[0] and a[1] else 1)
        sp = np.where(Aa & Ab, (La + Lb - 1) * step, np.inf)
        span = np.minimum(span, sp)
    reach = dist[ui, uj]
    comp = ulab[ui, uj]
    for r in np.unique(comp):
        sel = comp == r
        cant = sel & ~np.isfinite(span)
        if cant.any():
            m = np.argmax(np.where(cant, reach, -1))
            if reach[m] > args.ledge / 2:
                x, y = xy(ui[m], uj[m])
                out.append(dict(kind="ledge", z=k * h, x=x, y=y, value=float(reach[m]),
                                area=float(sel.sum() * s * s)))
        br = sel & np.isfinite(span)
        if br.any():
            m = np.argmax(np.where(br, span, -1))
            x, y = xy(ui[m], uj[m])
            out.append(dict(kind="bridge", z=k * h, x=x, y=y, value=float(span[m]), area=float(br.sum() * s * s)))
    return out


def find_necks(regions, links, s, h, x0, y0, args):
    """A region much thinner than what it joins within a few layers above and below: a weak spot across layers."""
    m = max(2, int(round(args.neck_reach / h)))
    nz = len(regions)
    up = [np.zeros(len(a), float) for a, _ in regions]
    down = [np.zeros(len(a), float) for a, _ in regions]
    has_up = [np.zeros(len(a), bool) for a, _ in regions]
    has_down = [np.zeros(len(a), bool) for a, _ in regions]
    # depth-limited max area reachable upward / downward through overlapping regions
    upd = [[np.zeros(len(a)) for a, _ in regions] for _ in range(m + 1)]
    for d in range(1, m + 1):
        for k in range(nz - 1):
            p = links[k]
            if not len(p):
                continue
            nxt = regions[k + 1][0][p[:, 1] - 1].astype(float)
            val = np.maximum(nxt, upd[d - 1][k + 1][p[:, 1] - 1])
            np.maximum.at(upd[d][k], p[:, 0] - 1, val)
    dnd = [[np.zeros(len(a)) for a, _ in regions] for _ in range(m + 1)]
    for d in range(1, m + 1):
        for k in range(1, nz):
            p = links[k - 1]
            if not len(p):
                continue
            prv = regions[k - 1][0][p[:, 0] - 1].astype(float)
            val = np.maximum(prv, dnd[d - 1][k - 1][p[:, 0] - 1])
            np.maximum.at(dnd[d][k], p[:, 1] - 1, val)
    for k in range(nz - 1):
        if len(links[k]):
            has_up[k][links[k][:, 0] - 1] = True
            has_down[k + 1][links[k][:, 1] - 1] = True
    out = []
    lim = args.neck_area / (s * s)
    for k in range(1, nz - 1):
        areas, cents = regions[k]
        up_k, dn_k = upd[m][k], dnd[m][k]
        for r in range(len(areas)):
            if not (has_up[k][r] and has_down[k][r]):
                continue
            a = areas[r]
            if a <= lim and a < args.neck_ratio * min(up_k[r], dn_k[r]):
                i, j = cents[r]
                out.append(dict(kind="neck", z=k * h, x=float(x0 + (i + 0.5) * s), y=float(y0 + (j + 0.5) * s),
                                value=float(a * s * s), below=float(dn_k[r] * s * s), above=float(up_k[r] * s * s)))
    # keep the thinnest layer of each neck (a neck spans several layers at about the same place)
    out.sort(key=lambda o: o["value"])
    kept = []
    for o in out:
        if all(abs(o["x"] - q["x"]) > 2 or abs(o["y"] - q["y"]) > 2 or abs(o["z"] - q["z"]) > args.neck_reach for q in kept):
            kept.append(o)
    return kept


def count_pieces(regions, links, s, h):
    """Separate bodies: regions joined across layers by overlap. Returns their volumes (mm3), biggest first."""
    offs = np.cumsum([0] + [len(a) for a, _ in regions])
    total = int(offs[-1])
    if total == 0:
        return []
    rows, cols = [], []
    for k, p in enumerate(links):
        if len(p):
            rows.append(offs[k] + p[:, 0] - 1)
            cols.append(offs[k + 1] + p[:, 1] - 1)
    if rows:
        r, c = np.concatenate(rows), np.concatenate(cols)
        g = coo_matrix((np.ones(len(r)), (r, c)), shape=(total, total))
    else:
        g = coo_matrix((total, total))
    n, lab = connected_components(g, directed=False)
    vol = np.zeros(n)
    allareas = np.concatenate([a for a, _ in regions]).astype(float)
    np.add.at(vol, lab, allareas * s * s * h)
    return sorted(vol.tolist(), reverse=True)


# ----------------------------------------------------------------------------------------------- report

def check(path, args):
    t = turn(load_stl(path), args.turn)
    t = t - np.array([0, 0, t[:, :, 2].min()])
    lo, hi = t.reshape(-1, 3).min(0), t.reshape(-1, 3).max(0)
    size = hi - lo
    res = dict(part=Path(path).name, size=[round(float(v), 1) for v in size], fail=[], warn=[], info=[])

    bx, by, bz = args.bed
    fits_xy = (size[0] <= bx and size[1] <= by) or (size[0] <= by and size[1] <= bx)     # may be turned on the bed
    if not fits_xy or size[2] > bz:
        res["fail"].append(f"bed: {size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f} mm does not fit "
                           f"{args.bed[0]:.0f} x {args.bed[1]:.0f} x {args.bed[2]:.0f}")
    oe = open_edges(t)
    if oe:
        res["warn"].append(f"mesh: {oe} open or non-manifold edges; repair it (slicer 'fix model') before trusting this check")

    bed_area, foot, patches = face_checks(t, args)
    long_side = max(foot[1] - foot[0], foot[3] - foot[2]) if foot else 0.0
    contact_w = bed_area / long_side if long_side else 0.0
    if bed_area < 20 or contact_w < 1.5:
        res["warn"].append(f"bed: only {bed_area:.1f} mm2 of flat face on the bed ({contact_w:.1f} mm wide): it stands "
                           "on an edge, a curve or a point; lay it on a real flat face or give it a brim")
    w = min(foot[1] - foot[0], foot[3] - foot[2]) if foot else min(size[0], size[1])
    if size[2] > 20 and size[2] > 4 * max(w, 0.1):
        res["warn"].append(f"bed: {size[2]:.0f} mm tall on a {w:.1f} mm wide foot: the nozzle can knock it over and "
                           "the layers are weak across it; lay it down or add a brim")
    for p in sorted(patches, key=lambda p: -p["area"]):
        if p["width"] > args.bridge_ok:
            res["fail"].append(f"steep: {p['area']:.0f} mm2 underside (slope or curved ceiling) steeper than "
                               f"{args.angle:.0f} deg from vertical, {p['width']:.1f} mm wide, from z {p['z']:.1f} "
                               f"(x {p['x']:.1f}, y {p['y']:.1f}); reorient, chamfer it to {args.angle:.0f} deg, "
                               "or make a round hole a teardrop")
    small = [p for p in patches if p["width"] <= args.bridge_ok]
    if small:
        res["info"].append(f"steep: {len(small)} narrow steep patches (tops of small horizontal holes and the like), "
                           f"widest {max(p['width'] for p in small):.1f} mm")

    issues, necks, pieces, bad_cols, _ = layer_checks(t, args)
    if bad_cols > 20 or (bad_cols and oe):
        res["warn"].append(f"mesh: {bad_cols} sample columns crossed the surface an odd number of times "
                           "(holes or self-intersections in the mesh)")
    fl = sorted([i for i in issues if i["kind"] == "floating" and i["area"] >= args.min_float], key=lambda i: -i["area"])
    for i in fl[:6]:
        res["fail"].append(f"floating: {i['area']:.1f} mm2 starts in mid-air at z {i['z']:.1f} (x {i['x']:.1f}, y {i['y']:.1f})")
    if len(fl) > 6:
        res["fail"].append(f"floating: {len(fl) - 6} more")
    specks = [i for i in issues if i["kind"] == "floating" and i["area"] < args.min_float]
    if specks:
        res["info"].append(f"floating: {len(specks)} specks under {args.min_float} mm2 (often where two solids touch "
                           "along an edge); look if the mesh warning points at the same place")
    led = sorted([i for i in issues if i["kind"] == "ledge"], key=lambda i: -i["value"])
    for i in led[:6]:
        msg = (f"ledge: reaches {i['value']:.1f} mm past its support, held on one side only, at z {i['z']:.1f} "
               f"(x {i['x']:.1f}, y {i['y']:.1f})")
        (res["fail"] if i["value"] > args.ledge else res["warn"]).append(msg)
    if len(led) > 6:
        res["warn"].append(f"ledge: {len(led) - 6} more")
    br = sorted([i for i in issues if i["kind"] == "bridge"], key=lambda i: -i["value"])
    for i in br:
        if i["value"] > args.bridge_ok:
            msg = f"bridge: {i['value']:.1f} mm span at z {i['z']:.1f} (x {i['x']:.1f}, y {i['y']:.1f})"
            (res["fail"] if i["value"] > args.bridge_max else res["warn"]).append(msg)
    okb = [i for i in br if i["value"] <= args.bridge_ok]
    if okb:
        res["info"].append(f"bridge: {len(okb)} short bridges, longest {okb[0]['value']:.1f} mm (fine)")
    for nk in necks[:5]:
        res["warn"].append(f"neck: {nk['value']:.1f} mm2 cross-section at z {nk['z']:.1f} (x {nk['x']:.1f}, y {nk['y']:.1f}) "
                           f"between {nk['below']:.0f} mm2 below and {nk['above']:.0f} mm2 above: "
                           "it breaks here first if loaded across the layers")
    real = [v for v in pieces if v >= 1.0]
    if len(real) > 1:
        res["info"].append(f"pieces: {len(real)} separate bodies ({', '.join(f'{v:.0f}' for v in real[:8])} mm3): "
                           "fine for a plate, a bug if this is one part")
    res["result"] = "FAIL" if res["fail"] else ("WARN" if res["warn"] else "PASS")
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("paths", nargs="+", help="STL files or folders of them")
    ap.add_argument("--bed", default="180x180x180", help="printer build volume in mm, XxYxZ (default 180x180x180)")
    ap.add_argument("--angle", type=float, default=45, help="steepest allowed overhang, degrees from vertical (45)")
    ap.add_argument("--bridge-ok", type=float, default=5.0, help="bridges up to this span are fine (5 mm)")
    ap.add_argument("--bridge-max", type=float, default=12.0, help="bridges beyond this span FAIL (12 mm)")
    ap.add_argument("--ledge", type=float, default=1.0, help="one-sided overhangs beyond this reach FAIL (1 mm)")
    ap.add_argument("--neck-area", type=float, default=12.0, help="cross-sections at or under this are necks (12 mm2)")
    ap.add_argument("--neck-ratio", type=float, default=0.35, help="... when this much thinner than both sides (0.35)")
    ap.add_argument("--neck-reach", type=float, default=3.0, help="look this far up and down for the sides (3 mm)")
    ap.add_argument("--layer", type=float, default=0.2, help="layer height (0.2 mm)")
    ap.add_argument("--cell", type=float, default=0.2, help="grid size across the bed (0.2 mm)")
    ap.add_argument("--min-float", type=float, default=0.5, help="floating regions under this are specks, not FAIL (0.5 mm2)")
    ap.add_argument("--first-layers", type=float, default=0.5,
                    help="overhangs that start below this height droop onto the bed and print (0.5 mm)")
    ap.add_argument("--turn", default="", help="turn the part before checking, e.g. x180 (upside down) or y90,z45")
    ap.add_argument("--json", action="store_true", help="print the results as JSON")
    args = ap.parse_args()
    args.bed = [float(v) for v in args.bed.lower().split("x")]

    files = []
    for p in map(Path, args.paths):
        files += sorted(p.glob("*.stl")) + sorted(p.glob("*.STL")) if p.is_dir() else [p]
    results = []
    for f in files:
        try:
            results.append(check(f, args))
        except Exception as e:                                        # one bad file should not hide the others
            results.append(dict(part=f.name, result="ERROR", fail=[str(e)], warn=[], info=[], size=[]))
    if args.json:
        print(json.dumps(results, indent=1))
    else:
        for r in results:
            dims = " x ".join(f"{v:.1f}" for v in r["size"])
            print(f"{r['result']:5}  {r['part']}  ({dims} mm)")
            for tag in ("fail", "warn", "info"):
                for line in r[tag]:
                    print(f"         {tag.upper():4}  {line}")
        bad = [r for r in results if r["result"] in ("FAIL", "ERROR")]
        print(f"\n{len(results)} parts: {len(bad)} fail, "
              f"{sum(r['result'] == 'WARN' for r in results)} warn, {sum(r['result'] == 'PASS' for r in results)} pass")
    return 1 if any(r["result"] in ("FAIL", "ERROR") for r in results) else 0


if __name__ == "__main__":
    sys.exit(main())
