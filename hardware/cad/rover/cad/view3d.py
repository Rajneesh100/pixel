"""Assembled robot as a 3D page you can spin, with every part's size: writes out/sample/robot_3d.html.

    uv run python cad/view3d.py         # then open out/sample/robot_3d.html in a browser (needs internet for three.js)

Click a part (or its row in the list) to highlight it and see its size.
"""
import json
import sys

import design as D
import sample_build as S

COL = {"phone": "#1b2430", "link": "#3a3a3a", "track": "#3a3a3a", "sprocket": "#9a9a9a", "rear": "#9a9a9a", "front": "#9a9a9a",
       "motor": "#c9c9c9", "battery": "#2f7de1", "ESP32": "#2aa35f", "TB6612": "#d24a3a", "buck": "#2aa35f",
       "charger": "#36a46a", "AS5600": "#f0f0f0", "usb": "#333333"}
PRINTED = "#9aa0a8"
BOUGHT = ("phone", "usb", "ESP32", "TB6612", "buck", "battery", "charger", "motor", "AS5600")


def mesh(p, tol=0.25):
    verts, tris = p.tessellate(tol, 0.3)
    v = [round(c, 1) for vv in verts for c in (vv.X, vv.Y, vv.Z)]
    t = [i for tr in tris for i in tr]
    return v, t


def merge(meshes):
    v, t = [], []
    for mv, mt in meshes:
        off = len(v) // 3
        v += mv
        t += [i + off for i in mt]
    return v, t


def key_sizes():
    """The numbers worth checking against the real parts."""
    bx = S.bat_bay()
    pb = S.phone_box()
    c = S.charger_box()
    rows = [
        ("Whole robot", ""),
        ("width (over the encoder sliders)", "214 mm"),
        ("length", "187 mm"),
        ("height", f"{S.HTOP:.0f} mm"),
        ("Motor (TGA25-370)", ""),
        ("collar bore (holds the gearbox)", f"{D.collar_bore(S.RT):.1f} mm, {S.BA.collar_len:.0f} mm long"),
        ("room behind the collar, per motor", f"{S.M.length:.0f} + {S.M.tail:.0f} mm (body + tabs)"),
        ("gap between the two motor tails", f"{2 * (S.SO - S.M.length - S.M.tail):.0f} mm"),
        ("shaft hole in the sprocket (D)", f"{S.M.shaft_d + 2 * S.RT.fit.shaft:.1f} round, "
                                           f"{S.M.shaft_flat + 2 * S.RT.fit.shaft:.1f} across the flat"),
        ("motor axis height / from centre", f"{S.DRIVE[1]:.1f} mm up, {S.DRIVE[0]:.0f} mm back"),
        ("Battery bay (balancer core size)", ""),
        ("inside", f"{bx[1] - bx[0]:.0f} x {bx[3] - bx[2]:.0f} x {bx[5] - bx[4]:.0f} mm"),
        ("battery assumed", "58 x 68 x 20 mm (MEASURE)"),
        ("Charger bay", ""),
        ("board assumed", f"{c[1] - c[0]:.0f} x {c[3] - c[2]:.0f} x {c[5] - c[4]:.0f} mm (MEASURE)"),
        ("Phone (Redmi 4X 139.24 x 70.05 x 8.65)", ""),
        ("channel", f"{2 * S.RAIL_X:.2f} wide, {S.PH.t + S.PH.play:.2f} deep"),
        ("straight drop under the phone", f"{S.CB.drop:.0f} mm"),
        ("Tracks", ""),
        ("link width / pitch", f"{S.RT.track.width:.0f} mm / {S.RT.track.pitch:.0f} mm"),
        ("links per side", f"{S.RT.track.links} (print {S.RT.track.links + 1})"),
        ("filament pin length", f"{S.RT.track.width:.0f} mm"),
        ("wheel: teeth / tip diameter", f"10 / {2 * (D.r_pitch(S.RT) * 0.951 + D.pin_h(S.RT) - 0.9):.1f} mm"),
        ("idler hole (turns on a 2.7 mm pin)", f"{S.RT.track.idler_bore:.1f} mm"),
        ("Encoder (AS5600)", ""),
        ("board assumed", "23 x 23 mm, holes +-8.5 mm (MEASURE)"),
        ("magnet pocket", "2 x 3.9 dia, 2.2 deep"),
        ("slider adjustment", "+-5 mm"),
    ]
    return rows


HTML = """<!doctype html><html><head><meta charset="utf-8"><title>Rover, 3D</title>
<style>
html,body{margin:0;height:100%;font:13px/1.35 system-ui,sans-serif;background:#ece8e0;color:#222}
#view{position:fixed;left:0;top:0;right:380px;bottom:0}
#side{position:fixed;right:0;top:0;width:380px;bottom:0;overflow:auto;background:#fbfaf7;border-left:1px solid #ccc;
padding:10px 12px;box-sizing:border-box}
h2{font-size:15px;margin:10px 0 6px}table{border-collapse:collapse;width:100%}
td{padding:2px 4px;border-bottom:1px solid #eee;vertical-align:top}td.n{white-space:nowrap;text-align:right}
tr.grp td{font-weight:600;background:#f1eee8}tr.part{cursor:pointer}tr.part:hover{background:#fff3cf}
tr.sel{background:#ffe08a!important}#info{position:fixed;left:12px;top:10px;line-height:1.9;background:#fffd;padding:6px 10px;
border-radius:6px;font-size:14px}
</style></head><body><div id="view"></div><div id="info"><span id="msg">drag: turn &middot; wheel: zoom &middot; right-drag: move
&middot; click a part for its size</span><br><label>pull apart <input id="ex" type="range" min="0" max="100" value="0"
style="width:220px;vertical-align:middle"></label> &nbsp; <label><input id="bo" type="checkbox" checked> bought parts
</label></div><div id="side"><h2>Check these against the real parts</h2>
<table id="keys"></table><h2>Every part (length along the robot x width x height, mm)</h2><table id="parts"></table>
</div>
<script type="importmap">{"imports":{"three":"https://unpkg.com/three@0.160.0/build/three.module.js",
"three/addons/":"https://unpkg.com/three@0.160.0/examples/jsm/"}}</script>
<script type="module">
import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
const DATA = __DATA__;
const view = document.getElementById('view');
const r = new THREE.WebGLRenderer({antialias:true}); r.setPixelRatio(devicePixelRatio);
view.appendChild(r.domElement);
const scene = new THREE.Scene(); scene.background = new THREE.Color(0xece8e0);
const cam = new THREE.PerspectiveCamera(35, 1, 1, 5000); cam.up.set(0, 0, 1);
scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8a8a, 2.2));
const sun = new THREE.DirectionalLight(0xffffff, 1.4); sun.position.set(-300, 400, 500); scene.add(sun);
const ctl = new OrbitControls(cam, r.domElement);
const objs = [];
for (const p of DATA.parts) {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(p.v, 3)); g.setIndex(p.t);
  g.computeVertexNormals();
  const m = new THREE.Mesh(g, new THREE.MeshStandardMaterial({color: p.c, roughness: 0.85, metalness: 0,
    side: THREE.DoubleSide, flatShading: true}));
  m.userData = p; scene.add(m); objs.push(m);
}
const box = new THREE.Box3(); objs.forEach(o => box.expandByObject(o));
const c = box.getCenter(new THREE.Vector3()), d = box.getSize(new THREE.Vector3()).length();
for (const o of objs) { o.geometry.computeBoundingBox();
  o.userData.dir = o.geometry.boundingBox.getCenter(new THREE.Vector3()).sub(c); }
document.getElementById('ex').oninput = e => { const k = e.target.value / 100 * 1.2;
  for (const o of objs) o.position.copy(o.userData.dir).multiplyScalar(k); };
document.getElementById('bo').onchange = e => { for (const o of objs)
  if (o.userData.g === 'bought parts') o.visible = e.target.checked; };
ctl.target.copy(c); cam.position.set(c.x - 0.75 * d, c.y + 1.0 * d, c.z + 0.55 * d); ctl.update();
function size(){const w = view.clientWidth, h = view.clientHeight; r.setSize(w, h); cam.aspect = w / h;
  cam.updateProjectionMatrix();}
addEventListener('resize', size); size();
(function loop(){requestAnimationFrame(loop); r.render(scene, cam);})();
// side panel
const keys = document.getElementById('keys');
for (const [a, b] of DATA.keys) keys.insertAdjacentHTML('beforeend', b === '' ?
  `<tr class="grp"><td colspan="2">${a}</td></tr>` : `<tr><td>${a}</td><td class="n">${b}</td></tr>`);
const parts = document.getElementById('parts'); let group = '';
for (const o of objs) { const p = o.userData;
  if (p.g !== group) { group = p.g; parts.insertAdjacentHTML('beforeend', `<tr class="grp"><td colspan="2">${group}</td></tr>`); }
  const tr = document.createElement('tr'); tr.className = 'part';
  tr.innerHTML = `<td>${p.n}</td><td class="n">${p.s}</td>`; tr.onclick = () => pick(o); parts.appendChild(tr); p.row = tr; }
let sel = null;
function pick(o){ if (sel) { sel.material.emissive.setHex(0); sel.userData.row.classList.remove('sel'); }
  sel = o; if (!o) return; o.material.emissive.setHex(0x664400); o.userData.row.classList.add('sel');
  o.userData.row.scrollIntoView({block: 'nearest'});
  document.getElementById('msg').textContent = o.userData.n + ': ' + o.userData.s + ' mm'; }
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
    parts = S.place()
    groups = {}
    for name, p in parts.items():
        if name == "usb drop":
            continue
        if name.startswith("link"):
            key = f"track links {name.split()[1]} ({S.RT.track.links})"
        else:
            key = name
        groups.setdefault(key, []).append(p)
    out = []
    for name, ps in groups.items():
        v, t = merge([mesh(p, 0.4 if name.startswith("track") else 0.25) for p in ps])
        bb = ps[0].bounding_box() if len(ps) == 1 else None
        if bb is None:
            xs, ys, zs = v[0::3], v[1::3], v[2::3]
            sx, sy, sz = max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs)
        else:
            sx, sy, sz = bb.size.X, bb.size.Y, bb.size.Z
        first = name.split()[0]
        bought = first in BOUGHT
        out.append(dict(n=name, g="bought parts" if bought else "printed parts", c=COL.get(first, PRINTED),
                        s=f"{sy:.1f} x {sx:.1f} x {sz:.1f}", v=v, t=t))
    out.sort(key=lambda p: (p["g"] != "printed parts", p["n"]))
    data = json.dumps(dict(parts=out, keys=key_sizes()), separators=(",", ":"))
    S.OUT.mkdir(parents=True, exist_ok=True)
    path = S.OUT / "robot_3d.html"
    path.write_text(HTML.replace("__DATA__", data), encoding="utf-8")
    print("3D page:", path, f"({path.stat().st_size / 1e6:.1f} MB)")


if __name__ == "__main__":
    sys.exit(main())
