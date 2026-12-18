"""The LOOK-ONLY clean concept as a 3D page you can spin: writes out/clean/clean_robot_3d.html.

    uv run python cad/clean_view3d.py     # then open out/clean/clean_robot_3d.html (needs internet for three.js)

The page shows the clean concept, today's robot, or both side by side; a slider pulls the parts apart; a switch swaps
a 70 mm phone for an 84 mm one in the sliding jaws. Click a part (or its row) for its size. Nothing here is printable.
"""
import json
import sys

import numpy as np
from build123d import Pos, Rot

import clean_concept as K

A, G, R, S, D = K.A, K.G, K.R, K.S, K.D

PLAIN = {"chassis": "chassis (one print)", "deck": "top deck with both motor caps", "holder": "phone holder",
         "jaw R": "phone jaw, right", "jaw L": "phone jaw, left", "motor R": "drive motor, right",
         "motor L": "drive motor, left", "usb plug": "phone's USB plug", "ESP32 (guess)": "brain board (size guessed)",
         "L298N board (guess)": "motor driver, red board (size guessed)",
         "L298N heat sink (guess)": "motor driver's heat sink (size guessed)",
         "1681309 (guess)": "5 V converter, bag 1681309 (size guessed)",
         "R175193 (guess)": "small board, bag R175193 (size guessed)",
         "core": "battery box (from the balancer)", "floor": "battery box floor", "frame R": "track frame, right",
         "frame L": "track frame, left", "bridge": "motor bridge", "top deck": "top deck with the phone holder",
         "block": "base block", "tub": "gear tub", "lid": "lid", "gear output": "output gear", "disc": "arm disc",
         "pinion": "motor pinion", "gear double": "double gear", "strap": "motor strap", "mount": "magnet mount",
         "bo motor": "yellow gear motor", "bo shaft": "yellow motor's shaft", "bo nub": "yellow motor's nub",
         "can motor": "yellow motor's can", "sens board": "angle sensor board", "sens chip": "angle sensor chip",
         "magnet": "magnet", "clamp pad": "phone clamp pad", "clamp screw": "phone clamp screw",
         "sprocket R": "sprocket, 10 teeth, right", "sprocket L": "sprocket, 10 teeth, left",
         "rear idler R": "idler, phone end, right", "rear idler L": "idler, phone end, left",
         "front idler R": "idler, far end, right", "front idler L": "idler, far end, left",
         "pin R 0": "idler pin, right, 1", "pin R 1": "idler pin, right, 2", "pin L 0": "idler pin, left, 1",
         "pin L 1": "idler pin, left, 2", "battery": "battery", "phone": "phone (Redmi)"}
BOUGHT = ("phone", "usb", "motor", "battery", "ESP32", "L298N", "1681309", "R175193", "bo", "can", "sens", "magnet",
          "screw")
ORDER = ["new body prints", "new track prints", "today's printed parts", "arm gearboxes (kept as printed)",
         "bought parts"]


def mesh(p, tol=0.2):
    verts, tris = p.tessellate(tol, 0.3)
    return np.array([(q.X, q.Y, q.Z) for q in verts]), np.array(tris)


def flip(m):
    """Mirror image for the left side."""
    v, t = m
    return v * np.array((-1.0, 1.0, 1.0)), t[:, ::-1]


def merge(ms):
    vs, ts, off = [], [], 0
    for v, t in ms:
        vs.append(v)
        ts.append(t + off)
        off += len(v)
    return np.concatenate(vs), np.concatenate(ts)


def entry(name, group, which, colour, m, ph=None, gear=False):
    v, t = m
    size = v.max(axis=0) - v.min(axis=0)
    return dict(n=name, g=group, set=which, c=K.COL.get(colour, K.COL["old"]), ph=ph, gb=gear,
                s=f"{size[1]:.1f} x {size[0]:.1f} x {size[2]:.1f}",
                v=np.round(v, 2).flatten().tolist(), t=t.flatten().tolist())


def new_entries(new):
    out = []
    for n, p in new.items():
        first = n.split()[0]
        if first in ("jaw", "phone"):
            continue
        out.append(entry(PLAIN.get(n, n), "bought parts" if first in BOUGHT else "new body prints", "new", first, mesh(p)))
    for w, h, tag, what in ((S.PH.w, S.PH.h, "70", "Redmi"), (84.0, 164.0, "84", "84 mm phone")):
        out.append(entry(f"phone ({what})", "bought parts", "new", "phone", mesh(K.phone(w, h)), ph=tag))
        for sx, side in ((1, "right"), (-1, "left")):
            out.append(entry(f"phone jaw, {side}", "new body prints", "new", "jaw", mesh(K.make_jaw(sx, w)), ph=tag))
    # track
    link = mesh(K.make_link(), 0.3)
    spr = mesh(K.sprocket_placed())
    f = K.FLANGE
    x_out, x_in = K.CX + K.W / 2 + f["gap"] + f["t"], K.CX - K.W / 2 - f["gap"] - f["t"]
    ends = (("phone end", (K.YA, K.ZA)), ("far end", (K.YB, K.ZA)))
    rollers = {}
    for where, c in ends:
        rollers[f"roller, {where}, outer"] = ("roller", mesh(Pos(x_out, *c) * Rot(0, -90, 0) * K.make_roller()))
        rollers[f"roller, {where}, inner"] = ("roller", mesh(Pos(x_in, *c) * Rot(0, 90, 0) * K.make_roller()))
        rollers[f"roller pin, {where}"] = ("pin", mesh(D.rod_x(1.45, x_in - 1.0, x_out, *c) + D.rod_x(2.7, x_out, x_out + 1.2, *c)))
    for sx, side in ((1, "right"), (-1, "left")):
        chain = []
        for o, yv, zv in K.chain_frames(sx):
            chain.append((link[0] @ np.array([(1.0, 0.0, 0.0), yv, zv]) + np.array(o), link[1]))
        g = "new track prints"
        out.append(entry(f"chain, {side} ({K.LINKS} links)", g, "new", "link", merge(chain)))
        out.append(entry(f"sprocket, {K.TEETH} teeth, {side}", g, "new", "sprocket", spr if sx > 0 else flip(spr)))
        for n, (col, m) in rollers.items():
            out.append(entry(f"{n}, {side}", g, "new", col, m if sx > 0 else flip(m)))
    return out


def old_entries(old):
    out, chains = [], {}
    for n, p in old.items():
        first = n.split()[0]
        if first == "link":
            chains.setdefault(n.split()[1], []).append(mesh(p, 0.3))
            continue
        group = "bought parts" if first in BOUGHT or "screw" in n else "today's printed parts"
        out.append(entry(PLAIN.get(n, n), group, "old", K.old_key(n).split()[0], mesh(p)))
    for side, ms in chains.items():
        out.append(entry(f"chain, {'right' if side == 'R' else 'left'} ({len(ms)} links)", "today's printed parts",
                         "old", "link", merge(ms)))
    return out


def gear_entries():
    out = []
    printed, bought = G.assembly(), G.bought()
    for n, p in {**printed, **bought}.items():
        first = n.split()[0]
        key = first if first in ("bo", "can", "sens", "magnet") else "gearbox"
        m = mesh(p)
        group = "bought parts" if n in bought else "arm gearboxes (kept as printed)"
        for side, mm in (("right", m), ("left", flip(m))):
            out.append(entry(f"{PLAIN.get(n, n)}, {side} arm", group, "both", key, mm, gear=True))
    return out


def key_numbers(new, old):
    link = K.make_link()
    link_g, old_link_g = link.volume * 1.24 / 1000, D.make_link(S.RT).volume * 1.24 / 1000
    g = {n: R.printed_g(new[n]) for n in ("chassis", "deck", "holder")}
    jaws = 2 * R.printed_g(new["jaw R"])
    links_g, spr_g, roll_g = 2 * K.LINKS * link_g, 2 * R.printed_g(K.make_sprocket()), 8 * R.printed_g(K.make_roller())
    total = sum(g.values()) + jaws + links_g + spr_g + roll_g
    t_new, c_new = K.weigh(K.mass_items(new, link_g, (K.CX, 0.0, 22.0), K.LINKS))
    t_old, c_old = K.weigh(K.mass_items(old, old_link_g, (S.TX, 0.0, 22.0), S.RT.track.links))
    a_new = K.tip(c_new, K.CX + K.W / 2, K.YA, K.YB)
    a_old = K.tip(c_old, S.TRACK_OUT, R.REAR[0], R.FRONT[0])
    bb = new["chassis"].bounding_box()
    wide = 2 * (K.CX + K.W / 2 + K.FLANGE["gap"] + K.FLANGE["t"])
    return [
        ("Whole robot (my estimates from the model)", "", ""),
        ("width over the tracks", "189 mm", f"{wide:.0f} mm"),
        ("top of the Redmi", "234 mm", f"{K.PZ + S.PH.h:.0f} mm"),
        ("weight with phone and both arm gearboxes", f"{t_old:.0f} g", f"{t_new:.0f} g"),
        ("centre of mass above the ground", f"{c_old[2]:.0f} mm", f"{c_new[2]:.0f} mm"),
        ("tips over sideways at", f"{a_old[0]:.0f}°", f"{a_new[0]:.0f}°"),
        ("tips towards the phone end at", f"{a_old[1]:.0f}°", f"{a_new[1]:.0f}°"),
        ("tips towards the other end at", f"{a_old[2]:.0f}°", f"{a_new[2]:.0f}°"),
        ("Track", "", ""),
        ("chain width", f"{S.RT.track.width:.0f} mm", f"{K.W:.0f} mm"),
        ("links per side", f"{S.RT.track.links}", f"{K.LINKS}"),
        ("sprocket teeth", "10", f"{K.TEETH}"),
        ("tooth depth inside each link", "0.3 mm", f"{K.PAD + 0.7:.1f} mm"),
        ("teeth in the chain at once", "1.1", f"{K.WRAP / 360 * K.TEETH:.1f}"),
        ("wheels at each end", "1 toothed idler", "2 flanged rollers"),
        ("Phone holder", "", ""),
        ("phone widths taken", "71.8 mm only", f"{K.PHONE['w'][0]:.0f} to {K.PHONE['w'][1]:.0f} mm"),
        ("phone thickness taken", "10 mm", f"up to {K.PHONE['t']:.0f} mm"),
        ("phone's bottom edge above the ground", "95 mm", f"{K.PZ:.0f} mm"),
        ("New filament (rough grams, not sliced)", "", ""),
        (f"chassis, {bb.size.X:.0f} x {bb.size.Y:.0f} mm on the bed", "", f"{g['chassis']:.0f} g"),
        ("top deck", "", f"{g['deck']:.0f} g"),
        ("phone holder + 2 jaws", "", f"{g['holder'] + jaws:.0f} g"),
        (f"{2 * K.LINKS} links, 2 sprockets, 8 rollers", "", f"{links_g + spr_g + roll_g:.0f} g"),
        ("all new prints", "", f"{total:.0f} g"),
        ("Not measured yet (drawn from assumed sizes)", "", ""),
        ("battery", "", f"{K.BAT[0]:.0f} x {K.BAT[1]:.0f} x {K.BAT[2]:.0f} mm"),
        ("boards on the deck", "", "boxes of guessed size"),
    ]


HTML = """<!doctype html><html><head><meta charset="utf-8"><title>Rover, cleaned up: look-only concept</title>
<style>
html,body{margin:0;height:100%;font:13px/1.35 system-ui,sans-serif;background:#ece8e0;color:#222}
#view{position:fixed;left:0;top:0;right:400px;bottom:0}
#side{position:fixed;right:0;top:0;width:400px;bottom:0;overflow:auto;background:#fbfaf7;border-left:1px solid #ccc;
padding:10px 12px;box-sizing:border-box}
h2{font-size:15px;margin:12px 0 6px}table{border-collapse:collapse;width:100%}
td,th{padding:2px 4px;border-bottom:1px solid #eee;vertical-align:top;text-align:left}
td.n,th.n{white-space:nowrap;text-align:right}th{font-weight:600;color:#666}
tr.grp td{font-weight:600;background:#f1eee8}tr.part{cursor:pointer}tr.part:hover{background:#fff3cf}
tr.sel{background:#ffe08a!important}
#note{background:#fff3cf;border:1px solid #e6c860;border-radius:6px;padding:6px 9px;margin-bottom:4px}
#info{position:fixed;left:12px;top:10px;line-height:2;background:#fffd;padding:6px 10px;border-radius:6px;
font-size:14px;max-width:calc(100% - 440px)}#info label{margin-right:12px;white-space:nowrap}
i.sw{display:inline-block;width:10px;height:10px;border-radius:2px;margin-right:6px;border:1px solid #0003}
</style></head><body><div id="view"></div><div id="info"><span id="msg">drag: turn &middot; wheel: zoom &middot;
right-drag: move &middot; click a part for its size</span><br>
<label><input type="radio" name="mode" value="new" checked> clean concept</label>
<label><input type="radio" name="mode" value="old"> today's robot</label>
<label><input type="radio" name="mode" value="both"> both side by side (today's is the grey one)</label><br>
<label>pull apart <input id="ex" type="range" min="0" max="100" value="0" style="width:200px;vertical-align:middle"></label>
<label><input id="bo" type="checkbox" checked> bought parts</label>
<label><input id="gb" type="checkbox" checked> arm gearboxes</label>
<label>phone in the clean one <select id="ph"><option value="70">Redmi, 70 mm wide</option>
<option value="84">a big phone, 84 mm wide</option></select></label></div>
<div id="side"><div id="note"><b>Look-only concept.</b> Nothing here is ready to print: sizes, fits and the boards'
places are not final.</div>
<h2>Today and the clean concept</h2><table id="keys"></table>
<h2>Parts shown (length along the robot x width x height, mm)</h2><table id="parts"></table></div>
<script type="importmap">{"imports":{"three":"https://unpkg.com/three@0.160.0/build/three.module.js",
"three/addons/":"https://unpkg.com/three@0.160.0/examples/jsm/"}}</script>
<script type="module">
import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
const DATA = __DATA__;
const SHIFT = 260;
const view = document.getElementById('view');
const r = new THREE.WebGLRenderer({antialias:true}); r.setPixelRatio(devicePixelRatio);
view.appendChild(r.domElement);
const scene = new THREE.Scene(); scene.background = new THREE.Color(0xece8e0);
const cam = new THREE.PerspectiveCamera(35, 1, 1, 8000); cam.up.set(0, 0, 1);
scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8a8a, 2.2));
const sun = new THREE.DirectionalLight(0xffffff, 1.4); sun.position.set(300, -400, 500); scene.add(sun);
const grid = new THREE.GridHelper(900, 45, 0xbdb6a8, 0xd9d3c7); grid.rotation.x = Math.PI / 2; scene.add(grid);
const ctl = new OrbitControls(cam, r.domElement);
const objs = [];
function add(p, set) {
  const m = new THREE.Mesh(p.geo, new THREE.MeshStandardMaterial({color: p.c, roughness: 0.85, metalness: 0,
    side: THREE.DoubleSide, flatShading: true}));
  m.userData = {p, set, row: null, dir: new THREE.Vector3()}; scene.add(m); objs.push(m);
}
for (const p of DATA.parts) {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(p.v, 3)); g.setIndex(p.t);
  g.computeVertexNormals(); g.computeBoundingBox(); p.geo = g;
  if (p.set === 'both') { add(p, 'new'); add(p, 'old'); } else add(p, p.set);
}
for (const set of ['new', 'old']) {
  const mine = objs.filter(o => o.userData.set === set), box = new THREE.Box3();
  mine.forEach(o => box.union(o.userData.p.geo.boundingBox));
  const c = box.getCenter(new THREE.Vector3());
  mine.forEach(o => o.userData.dir = o.userData.p.geo.boundingBox.getCenter(new THREE.Vector3()).sub(c));
}
const st = {mode: 'new', k: 0, bought: true, gear: true, ph: '70'};
function place() {
  for (const o of objs) { const u = o.userData;
    o.position.copy(u.dir).multiplyScalar(st.k);
    if (st.mode === 'both' && u.set === 'old') o.position.x -= SHIFT; }
  grid.visible = st.k === 0;                 // pulled apart, parts drop below the ground
}
function fit() {
  scene.updateMatrixWorld(true);
  const box = new THREE.Box3(); objs.forEach(o => { if (o.visible) box.expandByObject(o); });
  const c = box.getCenter(new THREE.Vector3()), d = box.getSize(new THREE.Vector3()).length();
  ctl.target.copy(c); cam.position.set(c.x + 0.8 * d, c.y - 1.2 * d, c.z + 0.62 * d); ctl.update();
}
const parts = document.getElementById('parts'); let sel = null;
function pick(o) {
  if (sel) { sel.material.emissive.setHex(0); if (sel.userData.row) sel.userData.row.classList.remove('sel'); }
  sel = o;
  if (!o) { document.getElementById('msg').innerHTML =
    'drag: turn &middot; wheel: zoom &middot; right-drag: move &middot; click a part for its size'; return; }
  o.material.emissive.setHex(0x664400); o.userData.row.classList.add('sel');
  o.userData.row.scrollIntoView({block: 'nearest'});
  document.getElementById('msg').textContent = o.userData.p.n + ': ' + o.userData.p.s + ' mm';
}
function refresh(refit) {
  for (const o of objs) { const u = o.userData, p = u.p;
    o.visible = (st.mode === 'both' || u.set === st.mode) && (st.bought || p.g !== 'bought parts') &&
      (st.gear || !p.gb) && (!p.ph || u.set !== 'new' || p.ph === st.ph); }
  if (sel && !sel.visible) pick(null);
  parts.innerHTML = ''; let group = '';
  for (const o of objs) { const u = o.userData, p = u.p; u.row = null; if (!o.visible) continue;
    const g = st.mode === 'both' ? (u.set === 'new' ? 'Clean concept: ' : "Today's robot: ") + p.g : p.g;
    if (g !== group) { group = g; parts.insertAdjacentHTML('beforeend', `<tr class="grp"><td colspan="2">${g}</td></tr>`); }
    const tr = document.createElement('tr'); tr.className = 'part' + (o === sel ? ' sel' : '');
    tr.innerHTML = `<td><i class="sw" style="background:${p.c}"></i>${p.n}</td><td class="n">${p.s}</td>`;
    tr.onclick = () => pick(o); parts.appendChild(tr); u.row = tr; }
  place(); if (refit) fit();
}
objs.sort((a, b) => (a.userData.set === b.userData.set ? 0 : a.userData.set === 'new' ? -1 : 1));
document.getElementById('ex').oninput = e => { st.k = e.target.value / 100 * 1.2; place(); };
document.getElementById('bo').onchange = e => { st.bought = e.target.checked; refresh(false); };
document.getElementById('gb').onchange = e => { st.gear = e.target.checked; refresh(false); };
document.getElementById('ph').onchange = e => { st.ph = e.target.value; refresh(false); };
for (const el of document.querySelectorAll('input[name=mode]'))
  el.onchange = e => { st.mode = e.target.value; refresh(true); };
function size(){const w = view.clientWidth, h = view.clientHeight; r.setSize(w, h); cam.aspect = w / h;
  cam.updateProjectionMatrix();}
// the page can be opened in a given state: #mode=both&ph=84&ex=40
for (const [k, v] of new URLSearchParams(location.hash.slice(1))) {
  if (k === 'mode' && ['new', 'old', 'both'].includes(v)) { st.mode = v;
    document.querySelector(`input[name=mode][value=${v}]`).checked = true; }
  if (k === 'ph' && ['70', '84'].includes(v)) { st.ph = v; document.getElementById('ph').value = v; }
  if (k === 'ex') { document.getElementById('ex').value = v; st.k = Math.min(100, Math.max(0, +v || 0)) / 100 * 1.2; }
}
addEventListener('resize', size); size(); refresh(true);
(function loop(){requestAnimationFrame(loop); r.render(scene, cam);})();
const keys = document.getElementById('keys');
keys.insertAdjacentHTML('beforeend', '<tr><th></th><th class="n">today</th><th class="n">clean</th></tr>');
for (const [a, b, c] of DATA.keys) keys.insertAdjacentHTML('beforeend', b === '' && c === '' ?
  `<tr class="grp"><td colspan="3">${a}</td></tr>` : `<tr><td>${a}</td><td class="n">${b}</td><td class="n">${c}</td></tr>`);
const ray = new THREE.Raycaster(), mouse = new THREE.Vector2(); let down = null;
r.domElement.addEventListener('pointerdown', e => down = [e.clientX, e.clientY]);
r.domElement.addEventListener('pointerup', e => {
  if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4) return;
  const b = r.domElement.getBoundingClientRect();
  mouse.set((e.clientX - b.left) / b.width * 2 - 1, -(e.clientY - b.top) / b.height * 2 + 1);
  ray.setFromCamera(mouse, cam); const hit = ray.intersectObjects(objs.filter(o => o.visible))[0];
  pick(hit ? hit.object : null); });
</script></body></html>"""


def main():
    new = K.new_robot()
    old = A.robot_parts()
    old.pop("usb drop", None)
    parts = new_entries(new) + old_entries(old) + gear_entries()
    parts.sort(key=lambda p: ORDER.index(p["g"]))
    data = json.dumps(dict(parts=parts, keys=key_numbers(new, old)), separators=(",", ":"))
    K.OUT.mkdir(parents=True, exist_ok=True)
    path = K.OUT / "clean_robot_3d.html"
    path.write_text(HTML.replace("__DATA__", data), encoding="utf-8")
    print("old parts:", ", ".join(n for n in old if not n.startswith("link")))
    print("3D page:", path, f"({path.stat().st_size / 1e6:.1f} MB), {len(parts)} parts")
    return 0


if __name__ == "__main__":
    sys.exit(main())
