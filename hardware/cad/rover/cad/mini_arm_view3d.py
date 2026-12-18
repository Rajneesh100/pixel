"""The mini arm as a 3D page you can spin, pose and pull apart: writes out/mini_arm/arm_3d.html.

    uv run python cad/mini_arm_view3d.py      # then open out/mini_arm/arm_3d.html (needs internet for three.js)
    uv run python cad/mini_arm_view3d.py hand # only the hand, gear and claws: out/mini_arm/hand_3d.html

Sliders move the base turn, shoulder, elbow, wrist and gripper; "pull apart" slides every lid, servo and horn out of
its link and separates the links. Click a part (or its row) for its size.
"""
import json
import sys

import numpy as np
from build123d import Pos, Rot

import mini_arm as M

PRINT, SERVO, HORN, BASE, CABLE = "#e6e3dc", "#383d4a", "#f7f7f7", "#8c9eb3", "#ee7319"


def mesh(p, tol=0.15):
    v, t = p.tessellate(tol, 0.3)
    return np.array([(q.X, q.Y, q.Z) for q in v], float), np.array(t, int)


def entry(name, kind, group, solid, colour, ex=(0, 0, 0), role=None, note=""):
    """solid is drawn in its group's own frame; ex = how far it moves in that frame when pulled apart (mm)."""
    v, t = mesh(solid)
    size = v.max(axis=0) - v.min(axis=0)
    return dict(n=name, k=kind, g=group, c=colour, ex=list(ex), role=role, note=note,
                s=" x ".join(f"{d:.1f}" for d in sorted(size, reverse=True)),
                v=np.round(v, 2).flatten().tolist(), t=t.flatten().tolist())


def parts():
    P = M.printed()
    S, H = M.servo(wire=True), M.horn()
    pr, bought = "printed parts", "bought parts"
    out = [
        entry("Rotating base's disc (already printed)", "the base you have", "turret", M.disc_standin(), BASE,
              (-22, 0, 0), note="with its centre screw and the three M3x6 that hold the turret"),
        entry("Turret: round drum + fixed ear", pr, "turret", P["turret_body"], PRINT,
              note="round, starts at the disc's size; 3 M3x6 into the disc"),
        entry("Turret: loose ear", pr, "turret", P["turret_ear"], PRINT, (16, 0, -34), role="lid",
              note="same thickness as the fixed ear; goes on with the arm, down a dovetail, pinned by 1 M3x20"),
        entry("Servo horn, shoulder", bought, "turret", H, HORN, (0, 0, 22), role="servo"),
        entry("Upper arm body", pr, "upper", P["upper_body"], PRINT),
        entry("Upper arm lid", pr, "upper", P["upper_lid"], PRINT, (0, 0, -62), role="lid", note="1 M3x6 in the middle"),
        entry("Shoulder servo", bought, "upper", M.at(0, 1) * S, SERVO, (0, 0, -38), role="servo", note="2 tab screws"),
        entry("Elbow servo", bought, "upper", M.at(M.L1, -1) * S, SERVO, (0, 0, -38), role="servo", note="2 tab screws"),
        entry("Forearm body", pr, "fore", P["forearm_body"], PRINT),
        entry("Forearm lid", pr, "fore", P["forearm_lid"], PRINT, (0, 0, -62), role="lid", note="1 servo-bag screw at the back"),
        entry("Wrist servo", bought, "fore", M.WRIST * S, SERVO, (0, 0, -38), role="servo", note="2 tab screws"),
        entry("Servo horn, elbow", bought, "fore", H, HORN, (0, 0, 22), role="servo"),
        entry("Hand body", pr, "hand", P["hand_body"], PRINT),
        entry("Hand lid", pr, "hand", P["hand_lid"], PRINT, (0, 0, -62), role="lid", note="lip at the front + 2 M3x6 at opposite corners"),
        entry("Gripper servo", bought, "hand", M.GRIP * S, SERVO, (0, 0, -38), role="servo",
              note="held by grooves and the lid"),
        entry("Servo horn, wrist", bought, "hand", Pos(0, 0, M.FD) * H, HORN, (0, 0, 22), role="servo"),
        entry("Jaw, upper", pr, "jawA", P["jaw"], PRINT, (14, 0, 34)),
        entry("Jaw, lower", pr, "jawB", M.lower(P["jaw"]), PRINT, (14, 0, -34)),
        entry("Gripper gear", pr, "pinion", Rot(0, 90, 0) * Rot(0, 0, 90) * P["pinion"], PRINT, (30, 0, 0),
              note="pulled onto the gripper servo's shaft by its own screw; goes on before the claws"),
    ]
    # cables, drawn for the straight pose only (arm frame)
    for name, c in zip(("gripper", "wrist", "elbow", "shoulder"), M.cables()):
        out.append(entry(f"Cable, {name} servo", "cables (straight pose only)", "turret",
                         M.arm_to_world(0).inverse() * c, CABLE, role="cable"))
    return out, P


HTML = """<!doctype html><html><head><meta charset="utf-8"><title>Mini arm, 4 x MG90S</title>
<style>
html,body{margin:0;height:100%;font:13px/1.35 system-ui,sans-serif;background:#ece8e0;color:#222}
#view{position:fixed;left:0;top:0;right:380px;bottom:0}
#side{position:fixed;right:0;top:0;width:380px;bottom:0;overflow:auto;background:#fbfaf7;border-left:1px solid #ccc;
padding:10px 12px;box-sizing:border-box}
h2{font-size:15px;margin:14px 0 6px}table{border-collapse:collapse;width:100%}
td{padding:2px 4px;border-bottom:1px solid #eee;vertical-align:top}td.n{white-space:nowrap;text-align:right}
tr.grp td{font-weight:600;background:#f1eee8}tr.part{cursor:pointer}tr.part:hover{background:#fff3cf}
tr.sel{background:#ffe08a!important}tr.off{opacity:.35}
#note{background:#fff3cf;border:1px solid #e6c860;border-radius:6px;padding:6px 9px}
#msg{position:fixed;left:12px;top:10px;background:#fffd;padding:6px 10px;border-radius:6px;font-size:14px;
max-width:calc(100% - 420px)}
.row{display:grid;grid-template-columns:86px 1fr 44px;align-items:center;gap:6px;margin:3px 0}
.row input{width:100%}.row span{text-align:right;font-variant-numeric:tabular-nums}
.chk label{margin-right:12px;white-space:nowrap}button{font:inherit;padding:3px 9px;margin:4px 6px 0 0}
i.sw{display:inline-block;width:10px;height:10px;border-radius:2px;margin-right:6px;border:1px solid #0003}
small{color:#666}
</style></head><body><div id="view"></div>
<div id="msg">drag: turn &middot; wheel: zoom &middot; right-drag: move &middot; click a part for its size</div>
<div id="side"><div id="note"><b>Not ready to print.</b> Servo and horn sizes are catalogue numbers until they are
checked with calipers.</div>
<h2>Move it</h2>
<div class="row"><label>pull apart</label><input id="ex" type="range" min="0" max="100" value="0"><span id="exv">0%</span></div>
<div class="row"><label>base turn</label><input id="yaw" type="range" min="-180" max="180" value="0"><span id="yawv"></span></div>
<div class="row"><label>shoulder</label><input id="q1" type="range" min="-68" max="112" value="0"><span id="q1v"></span></div>
<div class="row"><label>elbow</label><input id="q2" type="range" min="-90" max="90" value="0"><span id="q2v"></span></div>
<div class="row"><label>wrist</label><input id="q3" type="range" min="-90" max="90" value="0"><span id="q3v"></span></div>
<div class="row"><label>gripper</label><input id="gr" type="range" min="0" max="100" value="0"><span id="grv"></span></div>
<button id="straight">straight up</button><button id="reach">reaching</button><button id="down">reaching down</button><button id="apart">pulled apart</button>
<div class="chk" style="margin-top:8px"><label><input id="lids" type="checkbox" checked> lids and covers</label>
<label><input id="servos" type="checkbox" checked> servos</label>
<label><input id="cab" type="checkbox"> cables</label><br><small>Cables are drawn for the straight pose with the
parts together: ticking the box puts the arm there and takes the lids off.</small></div>
<h2>Numbers</h2><table id="keys"></table>
<h2>Parts <small>(longest x middle x shortest side, mm)</small></h2><table id="parts"></table></div>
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
const ctl = new OrbitControls(cam, r.domElement);
// world: Z up. arm frame (x along the link, z along the servo shafts) -> world (y, z, x)
const yawG = new THREE.Group(); scene.add(yawG);
const basis = new THREE.Group(); basis.matrixAutoUpdate = false;
basis.matrix.makeBasis(new THREE.Vector3(0, 0, 1), new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 1, 0));
yawG.add(basis);
const G = {}; const mk = (name, parent) => { const g = new THREE.Group(); parent.add(g); G[name] = g; return g; };
mk('turret', basis).position.set(-K.XTB, 0, -K.ZC);
mk('upper', G.turret); mk('fore', G.upper); mk('hand', G.fore);
mk('jawA', G.hand); mk('jawB', G.hand); mk('pinion', G.hand);
const objs = [];
for (const p of DATA.parts) {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(p.v, 3)); g.setIndex(p.t);
  g.computeVertexNormals();
  const m = new THREE.Mesh(g, new THREE.MeshStandardMaterial({color: p.c, roughness: 0.85, metalness: 0,
    side: THREE.DoubleSide, flatShading: true}));
  m.userData = {p, row: null}; G[p.g].add(m); objs.push(m);
}
const st = {k: 0, yaw: 0, q1: 0, q2: 0, q3: 0, gr: 0, lids: true, servos: true, cab: false};
const rad = d => d * Math.PI / 180;
function place() {
  const k = st.k;
  yawG.rotation.z = rad(st.yaw);
  G.upper.position.set(22 * k, 0, 0); G.upper.rotation.z = rad(st.q1);
  G.fore.position.set(K.L1 + 34 * k, 0, 0); G.fore.rotation.z = rad(st.q2);
  G.hand.position.set(K.L2 + 34 * k, 0, 0); G.hand.rotation.z = rad(st.q3);
  const dz = st.gr / 100 * K.TRAVEL;
  G.jawA.position.set(0, 0, dz); G.jawB.position.set(0, 0, -dz);
  G.pinion.position.set(K.PINX, 0, K.ZG); G.pinion.rotation.x = dz / K.PR;
  for (const o of objs) { const p = o.userData.p;
    o.position.set(p.ex[0] * k, p.ex[1] * k, p.ex[2] * k);
    o.visible = !(p.role === 'lid' && !st.lids) && !(p.role === 'servo' && !st.servos) &&
      !(p.role === 'cable' && !st.cab);
    if (o.userData.row) o.userData.row.classList.toggle('off', !o.visible); }
  for (const id of ['yaw', 'q1', 'q2', 'q3']) document.getElementById(id + 'v').textContent = st[id] + '\\u00b0';
  document.getElementById('grv').textContent = (2 * dz).toFixed(0) + ' mm';
  document.getElementById('exv').textContent = Math.round(k * 100) + '%';
  if (sel && !sel.visible) pick(null);
}
function fit() {
  scene.updateMatrixWorld(true);
  const box = new THREE.Box3(); objs.forEach(o => { if (o.visible) box.expandByObject(o); });
  const c = box.getCenter(new THREE.Vector3()), d = box.getSize(new THREE.Vector3()).length();
  ctl.target.copy(c); cam.position.set(c.x + 0.95 * d, c.y - 1.8 * d, c.z + 0.55 * d); ctl.update();
}
let sel = null;
function pick(o) {
  if (sel) { sel.material.emissive.setHex(0); if (sel.userData.row) sel.userData.row.classList.remove('sel'); }
  sel = o;
  const msg = document.getElementById('msg');
  if (!o) { msg.innerHTML = 'drag: turn &middot; wheel: zoom &middot; right-drag: move &middot; click a part for its size'; return; }
  o.material.emissive.setHex(0x664400); o.userData.row.classList.add('sel');
  o.userData.row.scrollIntoView({block: 'nearest'});
  const p = o.userData.p; msg.textContent = p.n + ': ' + p.s + ' mm' + (p.note ? ' \\u2014 ' + p.note : '');
}
const parts = document.getElementById('parts'); let group = '';
for (const o of objs) { const p = o.userData.p;
  if (p.k !== group) { group = p.k; parts.insertAdjacentHTML('beforeend', `<tr class="grp"><td colspan="2">${group}</td></tr>`); }
  const tr = document.createElement('tr'); tr.className = 'part';
  tr.innerHTML = `<td><i class="sw" style="background:${p.c}"></i>${p.n}</td><td class="n">${p.s}</td>`;
  tr.onclick = () => { if (o.visible) pick(o); }; parts.appendChild(tr); o.userData.row = tr; }
const keys = document.getElementById('keys');
for (const [a, b] of DATA.keys) keys.insertAdjacentHTML('beforeend', b === '' ?
  `<tr class="grp"><td colspan="2">${a}</td></tr>` : `<tr><td>${a}</td><td class="n">${b}</td></tr>`);
const el = id => document.getElementById(id);
function sync() { el('ex').value = st.k * 100; for (const id of ['yaw', 'q1', 'q2', 'q3', 'gr']) el(id).value = st[id];
  el('lids').checked = st.lids; el('servos').checked = st.servos; el('cab').checked = st.cab; place(); }
function moved() { if (st.cab) { st.cab = false; el('cab').checked = false; } }
el('ex').oninput = e => { st.k = e.target.value / 100; moved(); place(); };
for (const id of ['q1', 'q2', 'q3']) el(id).oninput = e => { st[id] = +e.target.value; moved(); place(); };
el('yaw').oninput = e => { st.yaw = +e.target.value; place(); };
el('gr').oninput = e => { st.gr = +e.target.value; place(); };
el('lids').onchange = e => { st.lids = e.target.checked; if (st.lids) moved(); place(); };
el('servos').onchange = e => { st.servos = e.target.checked; place(); };
el('cab').onchange = e => { st.cab = e.target.checked;
  if (st.cab) Object.assign(st, {k: 0, q1: 0, q2: 0, q3: 0, lids: false}); sync(); fit(); };
el('straight').onclick = () => { Object.assign(st, {k: 0, q1: 0, q2: 0, q3: 0, gr: 0, lids: true, servos: true, cab: false}); sync(); fit(); };
el('reach').onclick = () => { Object.assign(st, {k: 0, q1: 35, q2: 50, q3: 30, gr: 70, lids: true, servos: true, cab: false}); sync(); fit(); };
el('down').onclick = () => { Object.assign(st, {k: 0, q1: 112, q2: 68, q3: 0, gr: 70, lids: true, servos: true, cab: false}); sync(); fit(); };
el('apart').onclick = () => { Object.assign(st, {k: 1, q1: 0, q2: 0, q3: 0, gr: 0, lids: true, servos: true, cab: false}); sync(); fit(); };
function size(){const w = view.clientWidth, h = view.clientHeight; r.setSize(w, h); cam.aspect = w / h;
  cam.updateProjectionMatrix();}
// the page can be opened in a given state: #ex=100 or #q1=35&q2=50&q3=30&gr=70 or #cab=1
for (const [k, v] of new URLSearchParams(location.hash.slice(1))) {
  if (k === 'ex') st.k = Math.min(100, Math.max(0, +v || 0)) / 100;
  if (['yaw', 'q1', 'q2', 'q3', 'gr'].includes(k)) st[k] = +v || 0;
  if (k === 'cab' && v === '1') Object.assign(st, {cab: true, lids: false});
}
addEventListener('resize', size); size(); sync(); fit();
(function loop(){requestAnimationFrame(loop); r.render(scene, cam);})();
const ray = new THREE.Raycaster(), mouse = new THREE.Vector2(); let down = null;
r.domElement.addEventListener('pointerdown', e => down = [e.clientX, e.clientY]);
r.domElement.addEventListener('pointerup', e => {
  if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4) return;
  const b = r.domElement.getBoundingClientRect();
  mouse.set((e.clientX - b.left) / b.width * 2 - 1, -(e.clientY - b.top) / b.height * 2 + 1);
  ray.setFromCamera(mouse, cam); const hit = ray.intersectObjects(objs.filter(o => o.visible))[0];
  pick(hit ? hit.object : null); });
window.__arm = {st, sync, fit, objs};
</script></body></html>"""


def key_numbers(P):
    t = M.check_torque(P)
    pc = lambda j: f"{100 * t[j] / M.STALL:.0f}% at 4.8 V, {100 * t[j] / 2.2:.0f}% at 6.6 V"
    grams = sum(P[n].volume for n in P if n != "jaw") * M.PLA + 2 * P["jaw"].volume * M.PLA
    return [
        ("Size", ""),
        ("shoulder axis above the disc", f"{-M.XTB:.0f} mm"),
        ("turret base", f"{2 * M.DISC_R:.0f} mm at the disc, widening to {2 * M.RD:.0f} mm"),
        ("shoulder travel", f"{M.Q1_MIN} to +{M.Q1_MAX} degrees from straight up"),
        ("shoulder to elbow", f"{M.L1:.0f} mm"),
        ("elbow to wrist", f"{M.L2:.0f} mm"),
        ("shoulder to the middle of the grip", f"{t['reach']:.0f} mm"),
        ("claws open", f"0 to {2 * M.TRAVEL:.0f} mm"),
        ("gripper servo travel for that", f"{M.math.degrees(M.TRAVEL / M.PR):.0f} degrees; no end stop, the gear keeps the claws in"),
        ("arm width at the shoulder, elbow, hand", f"{M.ZO_P1 - M.ZO_M0:.0f}, {M.ZO_P1 - M.ZO_M0:.0f}, {M.HP1 - M.HM0:.0f} mm"),
        ("How hard each servo works, arm level and straight, empty", ""),
        ("shoulder", pc("shoulder")),
        ("elbow", pc("elbow")),
        ("wrist", pc("wrist")),
        ("each 10 g in the gripper adds, at the shoulder", f"{100 * t['reach'] / 1000 / M.STALL:.0f}%"),
        ("Weight (printed parts counted solid)", ""),
        ("everything the shoulder lifts", f"{t['grams']:.0f} g"),
        ("all printed parts of one arm", f"{grams:.0f} g"),
        ("Screws for one arm", ""),
        ("servo-bag screws (6 for the servo tabs, 1 for the forearm lid)", "7"),
        ("M3x6: 3 into the disc, 1 upper arm lid, 2 hand lid", "6"),
        ("M3x20 pinning the turret's loose ear", "1"),
    ]


def main():
    ps, P = parts()
    k = dict(XTB=M.XTB, ZC=M.ZC, L1=M.L1, L2=M.L2, TRAVEL=M.TRAVEL, PR=M.PR, PINX=M.XS0, ZG=M.ZG)
    html, name = HTML, "arm_3d.html"
    if "hand" in sys.argv:          # only the hand: body, lid, its servo, the gear and the two claws, each in its own colour
        ps = [q for q in ps if q["g"] in ("hand", "jawA", "jawB", "pinion")]
        for q in ps:
            q["c"] = {"jawA": "#6f9bd8", "jawB": "#7fbf7f", "pinion": "#f28c26"}.get(q["g"], q["c"])
            if q["n"] == "Hand lid":
                q["c"] = "#cfc9bb"
        html, name = HTML.replace("<title>Mini arm, 4 x MG90S</title>", "<title>Hand only</title>"), "hand_3d.html"
    data = json.dumps(dict(parts=ps, keys=key_numbers(P), k=k), separators=(",", ":"))
    M.OUT.mkdir(parents=True, exist_ok=True)
    path = M.OUT / name
    path.write_text(html.replace("__DATA__", data), encoding="utf-8")
    print("3D page:", path, f"({path.stat().st_size / 1e6:.1f} MB), {len(ps)} parts")
    return 0


if __name__ == "__main__":
    sys.exit(main())
