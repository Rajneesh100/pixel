"""The mini arm on the whole rover, for clearance: writes out/mini_arm/rover_3d.html and rover_view.png.

    uv run python cad/mini_arm_on_rover.py        # then open out/mini_arm/rover_3d.html (needs internet for three.js)

The rover is the as-printed model (arm_concept.robot_parts) with both rotating bases (arm_gearbox). An arm stands on
each base's disc. The right arm is checked against every rover part, both bases and the middle of the rover (where
it would meet the left arm doing the same) over a grid of poses; the page shows, for the pose the sliders are at,
what it touches, and paints those parts red. The left arm always mirrors the right one.
"""
import json
import math
import sys
import time

import numpy as np
from build123d import Plane, Pos, Rot, mirror

import arm_concept as A
import arm_gearbox as G
import mini_arm as M
import mini_arm_view3d as V

OX, OY, OZ = A.O[0], A.O[1], G.DISC_TOP           # the right base's turning axis and the top of its disc
YAWS, Q1S, Q2S, Q3S = range(0, 360, 30), range(M.Q1_MIN, M.Q1_MAX + 1, 30), range(-90, 91, 45), (-90, 0, 90)
INSIDE = ("disc", "gear output", "pinion", "gear double", "mount", "magnet", "sens board", "sens chip",
          "sens pins -1", "sens pins +1", "bo shaft", "bo nub")      # parts of a base the arm cannot reach


def plain(name):
    w = name.split()[0]
    return {"link": "track", "sprocket": "track wheel", "rear": "track wheel", "front": "track wheel",
            "pin": "track wheel pin"}.get(w, name)


def obstacles():
    """(name, solid, bounding box) for everything the arm could touch."""
    out = [(plain(n), p) for n, p in A.robot_parts().items() if n != "usb drop"]
    gb = {**G.assembly(), **G.bought()}
    for n, p in gb.items():
        if n in INSIDE:
            continue
        out.append((f"right base: {n}", p))
        out.append((f"left base: {n}", mirror(p, about=Plane.YZ)))
    return [(n, p, p.bounding_box()) for n, p in out], gb


def at_base(yaw):
    return Pos(OX, OY, OZ) * M.arm_to_world(yaw)


def touching(parts, obs):
    names = set()
    for s in parts:
        b = s.bounding_box()
        if b.min.X < 0:
            names.add("the middle of the rover (the other arm's side)")
        for n, p, o in obs:
            if (b.max.X < o.min.X or o.max.X < b.min.X or b.max.Y < o.min.Y or o.max.Y < b.min.Y
                    or b.max.Z < o.min.Z or o.max.Z < b.min.Z):
                continue
            if n not in names and M.clash(s, p) > 0.05:
                names.add(n)
    return names


def sweep(P, obs):
    """What the right arm touches at every pose of the grid. Each link is tested once per position it can take."""
    T = [P["turret_body"], P["turret_ear"]]
    U = [P["upper_body"], P["upper_lid"]]
    F = [P["forearm_body"], P["forearm_lid"]]
    H = [P["hand_body"], P["hand_lid"], Pos(0, 0, M.TRAVEL) * P["jaw"], Pos(0, 0, -M.TRAVEL) * M.lower(P["jaw"])]
    hits, t0 = {}, time.time()
    for yaw in YAWS:
        B = at_base(yaw)
        ht = touching([B * x for x in T], obs)
        for q1 in Q1S:
            up, _, _ = M.joints(q1, 0, 0)
            hu = ht | touching([B * up * x for x in U], obs)
            for q2 in Q2S:
                _, fo, _ = M.joints(q1, q2, 0)
                hf = hu | touching([B * fo * x for x in F], obs)
                for q3 in Q3S:
                    _, _, ha = M.joints(q1, q2, q3)
                    h = hf | touching([B * ha * x for x in H], obs)
                    if h:
                        hits[f"{yaw},{q1},{q2},{q3}"] = sorted(h)
        print(f"  base turn {yaw:3d} done, {time.time() - t0:.0f} s", flush=True)
    return hits


def ground(P, obs):
    """For each base turn: the lowest the closed claws get above the ground (z = 0) in a pose that touches nothing."""
    U = [P["upper_body"], P["upper_lid"]]
    F = [P["forearm_body"], P["forearm_lid"]]
    Hc = [P["hand_body"], P["hand_lid"], P["jaw"], M.lower(P["jaw"])]
    out = {}
    for yaw in YAWS:
        B = at_base(yaw)
        cand = []
        for q1 in (M.Q1_MAX - 20, M.Q1_MAX - 10, M.Q1_MAX):
            for q2 in range(20, 91, 10):
                for q3 in range(-60, 61, 10):
                    _, _, ha = M.joints(q1, q2, q3)
                    tip = min((B * ha * x).bounding_box().min.Z for x in Hc[2:])
                    if -1.0 < tip < 6.0:
                        cand.append((round(max(tip, 0.0)), abs(q3), q1, q2, q3, tip))
        best = None
        for _, _, q1, q2, q3, tip in sorted(cand)[:90]:
            up, fo, ha = M.joints(q1, q2, q3)
            h = touching([B * up * x for x in U] + [B * fo * x for x in F] + [B * ha * x for x in Hc], obs)
            if not h:
                best = (tip, q1, q2, q3)
                break
        out[yaw] = best
        print(f"  base turn {yaw:3d}: " + ("no clear pose near the ground" if best is None else
              f"claw tips {max(best[0], 0):4.1f} mm above the ground at shoulder {best[1]}, elbow {best[2]}, wrist {best[3]}"),
              flush=True)
    return out


def gaps(P, obs):
    """Closest the turret (the part that turns with the base) comes to anything, over a full turn."""
    worst = {}
    for yaw in range(0, 360, 15):
        B = at_base(yaw)
        for s in (B * P["turret_body"], B * P["turret_ear"]):
            b = s.bounding_box()
            for n, p, o in obs:
                if (b.min.X - 8 > o.max.X or o.min.X - 8 > b.max.X or b.min.Y - 8 > o.max.Y or o.min.Y - 8 > b.max.Y
                        or b.min.Z - 8 > o.max.Z or o.min.Z - 8 > b.max.Z):
                    continue
                d = s.distance_to(p)
                if d < worst.get(n, (99, 0))[0]:
                    worst[n] = (d, yaw)
    return sorted(worst.items(), key=lambda kv: kv[1][0])


def mesh(p, tol=0.3):
    v, t = p.tessellate(tol, 0.4)
    return np.array([(q.X, q.Y, q.Z) for q in v], float), np.array(t, int)


def rover_entries(obs, gb):
    out, merged = [], {}
    for n, p, _ in obs:
        merged.setdefault(n, []).append(p)
    for n, ps in merged.items():
        vs, ts, off = [], [], 0
        for p in ps:
            v, t = mesh(p)
            vs.append(v)
            ts.append(t + off)
            off += len(v)
        v, t = np.concatenate(vs), np.concatenate(ts)
        base = n.split(": ")[-1]
        colour = "#2aa39a" if "base:" in n else A.robot_colour(base if n != "track" else "link R 0")
        out.append(dict(n=n, c=colour, v=np.round(v, 1).flatten().tolist(), t=t.flatten().tolist()))
    for side, sx in (("right", 1), ("left", -1)):                  # the two discs, not obstacles: the arms stand on them
        d = gb["disc"] if sx > 0 else mirror(gb["disc"], about=Plane.YZ)
        v, t = mesh(d)
        out.append(dict(n=f"{side} base: disc", c="#e8a33d", v=np.round(v, 1).flatten().tolist(), t=t.flatten().tolist()))
    return out


HTML = """<!doctype html><html><head><meta charset="utf-8"><title>Mini arms on the rover: clearance</title>
<style>
html,body{margin:0;height:100%;font:13px/1.35 system-ui,sans-serif;background:#ece8e0;color:#222}
#view{position:fixed;left:0;top:0;right:380px;bottom:0}
#side{position:fixed;right:0;top:0;width:380px;bottom:0;overflow:auto;background:#fbfaf7;border-left:1px solid #ccc;
padding:10px 12px;box-sizing:border-box}
h2{font-size:15px;margin:14px 0 6px}table{border-collapse:collapse;width:100%}
td{padding:2px 4px;border-bottom:1px solid #eee;vertical-align:top}td.n{white-space:nowrap;text-align:right}
tr.grp td{font-weight:600;background:#f1eee8}
#state{border-radius:6px;padding:8px 10px;font-size:14px;margin:8px 0}
#state.ok{background:#dff3e2;border:1px solid #8fca9b}#state.hit{background:#fde1df;border:1px solid #e39a94}
#note{background:#fff3cf;border:1px solid #e6c860;border-radius:6px;padding:6px 9px}
.row{display:grid;grid-template-columns:86px 1fr 50px;align-items:center;gap:6px;margin:3px 0}
.row input{width:100%}.row span{text-align:right;font-variant-numeric:tabular-nums}
.chk label{margin-right:12px;white-space:nowrap}button{font:inherit;padding:3px 9px;margin:4px 6px 0 0}
small{color:#666}ul{margin:4px 0 0 18px;padding:0}
</style></head><body><div id="view"></div>
<div id="side"><div id="note"><b>Clearance view.</b> The arms are drawn from catalogue servo sizes; the rover is the
as-printed model. Parts the right arm touches at this pose turn red.</div>
<div id="state" class="ok"></div>
<h2>Move the arms <small>(the left arm mirrors the right)</small></h2>
<div class="row"><label>base turn</label><input id="yaw" type="range" min="0" max="330" step="30" value="270"><span id="yawv"></span></div>
<div class="row"><label>shoulder</label><input id="q1" type="range" min="-68" max="112" step="30" value="22"><span id="q1v"></span></div>
<div class="row"><label>elbow</label><input id="q2" type="range" min="-90" max="90" step="45" value="45"><span id="q2v"></span></div>
<div class="row"><label>wrist</label><input id="q3" type="range" min="-90" max="90" step="90" value="0"><span id="q3v"></span></div>
<div id="gbtn"></div>
<small>Base turn 0&deg; points the arm straight out to the side, 90&deg; towards the end away from the phone,
270&deg; towards the phone end. The sliders move in the same steps the check was run at, so every position you can
set has been checked. Claws are checked fully open.</small>
<div class="chk" style="margin-top:8px"><label><input id="left" type="checkbox" checked> left arm</label>
<label><input id="rov" type="checkbox" checked> rover</label>
<label><input id="phone" type="checkbox" checked> phone</label></div>
<h2>Reaching the ground <small>(claws closed, lowest pose that touches nothing)</small></h2><table id="ground"></table>
<h2>How close the turret comes, over a full base turn</h2><table id="gaps"></table>
<h2>Summary of the check</h2><table id="keys"></table></div>
<script type="importmap">{"imports":{"three":"https://unpkg.com/three@0.160.0/build/three.module.js",
"three/addons/":"https://unpkg.com/three@0.160.0/examples/jsm/"}}</script>
<script type="module">
import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
const DATA = __DATA__, K = DATA.k;
const view = document.getElementById('view');
const r = new THREE.WebGLRenderer({antialias:true}); r.setPixelRatio(devicePixelRatio);
view.appendChild(r.domElement);
const scene = new THREE.Scene(); scene.background = new THREE.Color(0xece8e0);
const cam = new THREE.PerspectiveCamera(32, 1, 1, 8000); cam.up.set(0, 0, 1);
scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8a8a, 2.2));
const sun = new THREE.DirectionalLight(0xffffff, 1.4); sun.position.set(300, -400, 500); scene.add(sun);
const grid = new THREE.GridHelper(600, 30, 0xbdb6a8, 0xd9d3c7); grid.rotation.x = Math.PI / 2; scene.add(grid);
const ctl = new OrbitControls(cam, r.domElement);
const geo = p => { const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(p.v, 3)); g.setIndex(p.t); g.computeVertexNormals(); return g; };
const mat = c => new THREE.MeshStandardMaterial({color: c, roughness: 0.85, metalness: 0, side: THREE.DoubleSide, flatShading: true});
const rover = new THREE.Group(); scene.add(rover); const byName = {};
for (const p of DATA.rover) { const m = new THREE.Mesh(geo(p), mat(p.c)); m.userData = p; rover.add(m); byName[p.n] = m; }
const armGeo = DATA.arm.map(p => geo(p));
function makeArm(sx) {
  const top = new THREE.Group(); scene.add(top); top.position.set(sx * K.OX, K.OY, K.OZ);
  const basis = new THREE.Group(); basis.matrixAutoUpdate = false;
  basis.matrix.makeBasis(new THREE.Vector3(0, 0, 1), new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 1, 0));
  top.add(basis);
  const G = {}; const mk = (name, parent) => { const g = new THREE.Group(); parent.add(g); G[name] = g; return g; };
  mk('turret', basis).position.set(-K.XTB, 0, -K.ZC);
  mk('upper', G.turret); mk('fore', G.upper).position.set(K.L1, 0, 0); mk('hand', G.fore).position.set(K.L2, 0, 0);
  mk('jawA', G.hand).position.set(0, 0, K.TRAVEL); mk('jawB', G.hand).position.set(0, 0, -K.TRAVEL);
  mk('pinion', G.hand).position.set(K.PINX, 0, K.ZG);
  DATA.arm.forEach((p, i) => G[p.g].add(new THREE.Mesh(armGeo[i], mat(p.c))));
  return {top, G, sx};
}
const arms = [makeArm(1), makeArm(-1)];
const st = {yaw: 270, q1: 22, q2: 45, q3: 0};
const rad = d => d * Math.PI / 180;
function place() {
  for (const a of arms) {
    a.top.rotation.z = a.sx > 0 ? rad(st.yaw) : Math.PI - rad(st.yaw);
    a.G.upper.rotation.z = rad(st.q1); a.G.fore.rotation.z = rad(st.q2); a.G.hand.rotation.z = rad(st.q3); }
  for (const id of ['yaw', 'q1', 'q2', 'q3']) document.getElementById(id + 'v').textContent = st[id] + '\\u00b0';
  const hit = DATA.hits[`${st.yaw},${st.q1},${st.q2},${st.q3}`] || [];
  for (const m of rover.children) m.material.emissive.setHex(hit.includes(m.userData.n) ? 0xaa1100 : 0);
  const box = document.getElementById('state');
  box.className = hit.length ? 'hit' : 'ok';
  box.innerHTML = hit.length ? '<b>Touches:</b><ul>' + hit.map(h => `<li>${h}</li>`).join('') + '</ul>'
    : '<b>Clear</b> at this pose: the right arm touches nothing.';
}
for (const id of ['yaw', 'q1', 'q2', 'q3']) document.getElementById(id).oninput = e => { st[id] = +e.target.value; place(); };
document.getElementById('left').onchange = e => { arms[1].top.visible = e.target.checked; };
document.getElementById('rov').onchange = e => { rover.visible = e.target.checked; };
document.getElementById('phone').onchange = e => { for (const m of rover.children)
  if (m.userData.n.startsWith('phone') || m.userData.n.startsWith('clamp')) m.visible = e.target.checked; };
const gt = document.getElementById('ground'), gb = document.getElementById('gbtn');
for (const [yaw, g] of DATA.ground) {
  gt.insertAdjacentHTML('beforeend', `<tr><td>base turn ${yaw}\u00b0</td><td class="n">${g ? g[0] + ' mm above the ground' : 'not reached'}</td></tr>`);
  if (g && g[0] <= 3) { const b = document.createElement('button'); b.textContent = 'ground, base turn ' + yaw + '\u00b0';
    b.onclick = () => { Object.assign(st, {yaw: +yaw, q1: g[1], q2: g[2], q3: g[3]});
      for (const id of ['yaw', 'q1', 'q2', 'q3']) document.getElementById(id).value = st[id]; place(); };
    gb.appendChild(b); } }
const gaps = document.getElementById('gaps');
for (const [n, d, yaw] of DATA.gaps) gaps.insertAdjacentHTML('beforeend',
  `<tr><td>${n}</td><td class="n">${d} mm <small>at ${yaw}\\u00b0</small></td></tr>`);
const keys = document.getElementById('keys');
for (const [a, b] of DATA.keys) keys.insertAdjacentHTML('beforeend', b === '' ?
  `<tr class="grp"><td colspan="2">${a}</td></tr>` : `<tr><td>${a}</td><td class="n">${b}</td></tr>`);
function size(){const w = view.clientWidth, h = view.clientHeight; r.setSize(w, h); cam.aspect = w / h;
  cam.updateProjectionMatrix();}
for (const [k, v] of new URLSearchParams(location.hash.slice(1)))
  if (['yaw', 'q1', 'q2', 'q3'].includes(k)) { st[k] = +v || 0; document.getElementById(k).value = st[k]; }
addEventListener('resize', size); size(); place();
scene.updateMatrixWorld(true);
const bb = new THREE.Box3().setFromObject(rover); arms.forEach(a => bb.expandByObject(a.top));
const c = bb.getCenter(new THREE.Vector3()), d = bb.getSize(new THREE.Vector3()).length();
ctl.target.copy(c); cam.position.set(c.x + 1.2 * d, c.y - 1.5 * d, c.z + 0.8 * d); ctl.update();
(function loop(){requestAnimationFrame(loop); r.render(scene, cam);})();
window.__rover = {st, place};
</script></body></html>"""


def summary(hits):
    n = len(YAWS) * len(Q1S) * len(Q2S) * len(Q3S)
    count = {}
    for names in hits.values():
        for x in names:
            count[x] = count.get(x, 0) + 1
    rows = [("Right arm, claws open", ""), ("poses checked", f"{n}"), ("poses that touch something", f"{len(hits)}"),
            ("poses that are clear", f"{n - len(hits)}"), ("What gets touched, in how many poses", "")]
    rows += [(k, str(v)) for k, v in sorted(count.items(), key=lambda kv: -kv[1])]
    return rows, count


def main():
    P = M.printed()
    obs, gb = obstacles()
    print(f"{len(obs)} rover and base parts; disc top at z {OZ:.2f}, axis at x {OX:.0f}, y {OY:.0f}")
    g = gaps(P, obs)
    print("\nTURRET CLEARANCE over a full base turn (closest first)")
    for n, (d, yaw) in g[:8]:
        print(f"  {n:34s} {d:5.1f} mm at base turn {yaw}")
    print("\nREACHING THE GROUND")
    gr = ground(P, obs)
    print("\nSWEEP of the right arm")
    hits = sweep(P, obs)
    rows, count = summary(hits)
    for a, b in rows:
        print(f"  {a:60s} {b}")
    arm = [e for e in V.parts()[0] if e["role"] != "cable" and "disc" not in e["n"]]
    for e in arm:
        e.pop("ex", None)
    k = dict(XTB=M.XTB, ZC=M.ZC, L1=M.L1, L2=M.L2, TRAVEL=M.TRAVEL, PINX=M.XS0 + 0.2, ZG=M.ZG, OX=OX, OY=OY, OZ=OZ)
    data = json.dumps(dict(rover=rover_entries(obs, gb), arm=arm, hits=hits, k=k, keys=rows,
                           ground=[(y, None if b is None else (f"{max(b[0], 0):.1f}", b[1], b[2], b[3])) for y, b in gr.items()],
                           gaps=[(n, f"{d:.1f}", yaw) for n, (d, yaw) in g[:8]]), separators=(",", ":"))
    path = M.OUT / "rover_3d.html"
    path.write_text(HTML.replace("__DATA__", data), encoding="utf-8")
    print("\n3D page:", path, f"({path.stat().st_size / 1e6:.1f} MB)")
    side = gr.get(0)
    POSE_PIC = (side[1], side[2], side[3], 0) if side else (22, 45, 0, 270)
    if "--no-picture" not in sys.argv:
        items = [(p, tuple(int(A.robot_colour(n.split(": ")[-1] if n != "track" else "link R 0")[i:i + 2], 16) / 255
                           for i in (1, 3, 5)) if "base:" not in n else (0.16, 0.64, 0.60)) for n, p, _ in obs]
        for sx in (1, -1):
            sc = M.scene(P, *POSE_PIC, 1.0, servos=False)
            for name, kind, s in sc:
                if name == "disc":
                    continue
                s = Pos(OX, OY, OZ) * s
                items.append((s if sx > 0 else mirror(s, about=Plane.YZ), M.COL["print"]))
        print("picture", M.render(items, -60, 24, M.OUT / "rover_view.png", size=(1500, 1100), ss=1,
                                  title="Both arms on the rover, reaching the ground beside the tracks" if side else "Both arms on the rover"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
