// QuantArm viewer: live control (served by `qarm serve`) and standalone demo (docs/demo.html).
import * as THREE from "three";
import { OrbitControls } from "./vendor/OrbitControls.js";
import { TransformControls } from "./vendor/TransformControls.js";
import { RoomEnvironment } from "./vendor/RoomEnvironment.js";

const $ = (s) => document.querySelector(s), $$ = (s) => [...document.querySelectorAll(s)];
const DEMO = globalThis.QARM_DEMO || null;           // embedded data in the standalone page
document.body.classList.add(DEMO ? "is-demo" : "is-live");
const el = (t, c, x) => { const e = document.createElement(t); if (c) e.className = c; if (x != null) e.textContent = x; return e; };

// ---- scene ------------------------------------------------------------------------
const canvas = $("#view");
const gl = new THREE.WebGLRenderer({ canvas, antialias: true });
gl.setPixelRatio(Math.min(devicePixelRatio, 2));
gl.shadowMap.enabled = true; gl.shadowMap.type = THREE.PCFShadowMap;
gl.toneMapping = THREE.ACESFilmicToneMapping; gl.toneMappingExposure = 1.05;
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x141920); scene.fog = new THREE.Fog(0x141920, 1.8, 4.2);
scene.environment = new THREE.PMREMGenerator(gl).fromScene(new RoomEnvironment(), 0.04).texture;
scene.environmentIntensity = 0.55;
const cam = new THREE.PerspectiveCamera(36, 1, 0.01, 20);
cam.up.set(0, 0, 1); cam.position.set(1.05, -0.85, 0.72);
const orbit = new OrbitControls(cam, canvas);
orbit.target.set(0.13, 0, 0.2); orbit.enableDamping = true; orbit.maxPolarAngle = 1.62; orbit.minDistance = 0.15; orbit.maxDistance = 3;
const sun = new THREE.DirectionalLight(0xfff1e0, 2.6);
sun.position.set(0.5, -0.7, 1.3); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048); sun.shadow.bias = -0.0004; sun.shadow.normalBias = 0.002;
Object.assign(sun.shadow.camera, { left: -0.8, right: 0.8, top: 0.8, bottom: -0.8, near: 0.1, far: 3 });
scene.add(sun);
const table = new THREE.Mesh(new THREE.BoxGeometry(1.5, 1.2, 0.03), new THREE.MeshStandardMaterial({ color: 0x8b8f94, roughness: 0.85 }));
table.position.set(0.15, 0, -0.0152); table.receiveShadow = true; scene.add(table);
const grid = new THREE.GridHelper(1.2, 24, 0x5f676f, 0x757c84); grid.rotation.x = Math.PI / 2; grid.position.set(0.15, 0, 0.0004); scene.add(grid);

const MAT = {
  body: { color: 0x0f5e4c, roughness: 0.62 }, dark: { color: 0x17181b, roughness: 0.6 }, gear: { color: 0x26282c, roughness: 0.5 },
  rubber: { color: 0x0b0b0c, roughness: 0.95 }, accent: { color: 0xe06a1b, roughness: 0.45 }, metal: { color: 0xc3c7cc, roughness: 0.28, metalness: 0.9 },
  servo: { color: 0x1b1c20, roughness: 0.42 }, screw: { color: 0x7d8288, roughness: 0.35, metalness: 0.85 },
};
for (const k in MAT) MAT[k] = new THREE.MeshStandardMaterial(MAT[k]);

// ---- geometry pack ------------------------------------------------------------------
async function loadPack() {
  let buf;
  if (DEMO) buf = Uint8Array.from(atob(DEMO.pack), (c) => c.charCodeAt(0));
  else buf = new Uint8Array(await (await fetch("assets/arm.pack")).arrayBuffer());
  const raw = await new Response(new Blob([buf]).stream().pipeThrough(new DecompressionStream("gzip"))).arrayBuffer();
  const n = new DataView(raw).getUint32(0, true);
  const head = JSON.parse(new TextDecoder().decode(new Uint8Array(raw, 4, n)));
  const base = 4 + n;
  for (const it of head.items) {
    const q = new Uint16Array(raw, base + it.at, it.nv * 3), o = head.origin[it.link];
    const v = new Float32Array(it.nv * 3);
    for (let i = 0; i < v.length; i++) { const a = i % 3; v[i] = (q[i] / 65535 * (it.hi[a] - it.lo[a]) + it.lo[a] - o[a]) / 1000; }
    const at = base + it.at + it.nv * 6;
    const f = it.wide ? new Uint32Array(raw.slice(at, at + it.nf * 12)) : new Uint16Array(raw.slice(at, at + it.nf * 6));
    it.geo = creased(v, f);
  }
  return head;
}
// flat-ish shading: split normals where faces meet at more than ~35 degrees
function creased(v, f) {
  const nt = f.length / 3, fn = new Float32Array(f.length), adj = new Map(), key = (i) => f[i];
  for (let t = 0; t < nt; t++) {
    const [a, b, c] = [f[3 * t] * 3, f[3 * t + 1] * 3, f[3 * t + 2] * 3];
    const ux = v[b] - v[a], uy = v[b + 1] - v[a + 1], uz = v[b + 2] - v[a + 2], wx = v[c] - v[a], wy = v[c + 1] - v[a + 1], wz = v[c + 2] - v[a + 2];
    fn[3 * t] = uy * wz - uz * wy; fn[3 * t + 1] = uz * wx - ux * wz; fn[3 * t + 2] = ux * wy - uy * wx;
    for (let k = 0; k < 3; k++) { const i = key(3 * t + k); let l = adj.get(i); if (!l) adj.set(i, l = []); l.push(t); }
  }
  const len = (t) => Math.hypot(fn[3 * t], fn[3 * t + 1], fn[3 * t + 2]) || 1e-12;
  const P = new Float32Array(f.length * 3), N = new Float32Array(f.length * 3);
  for (let i = 0; i < f.length; i++) {
    const t = (i / 3) | 0, lt = len(t); let x = 0, y = 0, z = 0;
    for (const s of adj.get(f[i])) {
      const ls = len(s), d = (fn[3 * t] * fn[3 * s] + fn[3 * t + 1] * fn[3 * s + 1] + fn[3 * t + 2] * fn[3 * s + 2]) / (lt * ls);
      if (d > 0.82) { x += fn[3 * s]; y += fn[3 * s + 1]; z += fn[3 * s + 2]; }
    }
    const l = Math.hypot(x, y, z) || 1;
    N.set([x / l, y / l, z / l], 3 * i); P.set([v[3 * f[i]], v[3 * f[i] + 1], v[3 * f[i] + 2]], 3 * i);
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.BufferAttribute(P, 3)); g.setAttribute("normal", new THREE.BufferAttribute(N, 3));
  return g;
}

// ---- arm model ------------------------------------------------------------------------
const PARENT = { turret: "base", upper: "turret", fore: "upper", yoke: "fore", wrist: "yoke", tool: "wrist", jaw_a: "tool", jaw_b: "tool" };
const AXIS = { turret: "z", upper: "y", fore: "y", yoke: "z", wrist: "y", tool: "z" };
const CHAIN = ["turret", "upper", "fore", "yoke", "wrist", "tool"];
const RATIO = [39 / 34, 47 / 20, 38 / 20];
let GEO, LIM;
class ArmView {
  constructor(head, pos = [0, 0, 0], yaw = 0) {
    this.links = {}; this.meshes = {}; this.q = [0, 0, 0, 0, 0, 0]; this.g = 0;
    const O = head.origin;
    this.root = this.links.base = new THREE.Group(); this.root.position.set(...pos); this.root.rotation.z = yaw * Math.PI / 180;
    const place = (name, parent) => {
      const g = this.links[name] = new THREE.Group(); g.userData.rest = O[name].map((v, i) => (v - O[parent][i]) / 1000);
      g.position.set(...g.userData.rest); this.links[parent].add(g);
    };
    for (const [l, p] of Object.entries(PARENT)) place(l, p);
    // the drawn parts can move away from their link for the exploded and build views
    for (const it of head.items) {
      const pin = head.pin_parent[it.link];
      let g = this.links[it.link];
      if (!g) { // pinion: group centred on its own shaft
        place(it.link, pin); g = this.links[it.link]; g.userData.pin = true;
      }
      const m = new THREE.Mesh(it.geo, MAT[it.colour]); m.castShadow = m.receiveShadow = true; m.userData = { it, arm: this };
      g.add(m); this.meshes[it.key] = m;
    }
    for (const [l, p] of Object.entries(head.pin_parent)) { // move the pivot to the shaft
      const ms = this.links[l].children, box = new THREE.Box3();
      ms.forEach((m) => { if (m.userData.it.key.includes("pinion")) { m.geometry.computeBoundingBox(); box.copy(m.geometry.boundingBox); } });
      const c = box.getCenter(new THREE.Vector3()), ax = p === "base" || p === "tool" ? "z" : "y";
      c[ax] = 0; this.links[l].userData.ax = ax; this.links[l].position.add(c); this.links[l].userData.off = c;
      ms.forEach((m) => { m.position.sub(c); m.userData.rest = m.position.clone(); });
    }
    Object.values(this.meshes).forEach((m) => { m.userData.rest ||= m.position.clone(); });
    scene.add(this.root);
  }
  set(q, grip) {
    this.q = q; this.g = grip;
    CHAIN.forEach((l, i) => { this.links[l].rotation[AXIS[l]] = q[i]; });
    this.links.jaw_a.position.y = grip / 2; this.links.jaw_b.position.y = -grip / 2;
    ["pin1", "pin2", "pin3", "pin4", "pin5", "pin6"].forEach((p, i) => { const j = i >> 1, L = this.links[p]; L.rotation[L.userData.ax] = -q[j] * RATIO[j]; });
    this.links.pin10.rotation.z = grip / 2 / 0.012;
  }
  tcp(out = new THREE.Matrix4()) { this.root.updateMatrixWorld(true); return out.multiplyMatrices(this.links.tool.matrixWorld, new THREE.Matrix4().makeTranslation(0, 0, 0.104)); }
}

// numeric IK (damped least squares) for dragging the gripper
function solveIK(arm, target, q0) {
  const q = [...q0], keep = arm.q, T = new THREE.Matrix4(), p = new THREE.Vector3(), t = new THREE.Vector3().setFromMatrixPosition(target);
  const Rt = new THREE.Quaternion().setFromRotationMatrix(target), Rc = new THREE.Quaternion();
  for (let k = 0; k < 24; k++) {
    arm.set(q, arm.g); arm.tcp(T); p.setFromMatrixPosition(T); Rc.setFromRotationMatrix(T);
    const d = Rt.clone().multiply(Rc.invert()); if (d.w < 0) { d.x *= -1; d.y *= -1; d.z *= -1; }
    const e = [t.x - p.x, t.y - p.y, t.z - p.z, d.x * 0.3, d.y * 0.3, d.z * 0.3];
    if (Math.hypot(...e) < 2e-4) break;
    const J = CHAIN.map((l) => {
      const L = arm.links[l], o = new THREE.Vector3().setFromMatrixPosition(L.matrixWorld);
      const a = new THREE.Vector3(+(AXIS[l] === "x"), +(AXIS[l] === "y"), +(AXIS[l] === "z")).transformDirection(L.matrixWorld);
      const c = a.clone().cross(p.clone().sub(o)); return [c.x, c.y, c.z, a.x * 0.15, a.y * 0.15, a.z * 0.15];
    });
    const A = [...Array(6)].map((_, i) => [...Array(6)].map((_, j) => J.reduce((s, c) => s + c[i] * c[j], 0) + (i === j ? 4e-5 : 0)));
    const y = gauss(A, e); if (!y) break;
    J.forEach((c, i) => { q[i] = Math.min(LIM[i][1], Math.max(LIM[i][0], q[i] + Math.max(-0.2, Math.min(0.2, c.reduce((s, v, j) => s + v * y[j], 0))))); });
  }
  arm.set(keep, arm.g); return q;
}
function gauss(A, b) {
  const n = b.length, M = A.map((r, i) => [...r, b[i]]);
  for (let i = 0; i < n; i++) {
    let p = i; for (let r = i + 1; r < n; r++) if (Math.abs(M[r][i]) > Math.abs(M[p][i])) p = r;
    if (Math.abs(M[p][i]) < 1e-14) return null; [M[i], M[p]] = [M[p], M[i]];
    for (let r = 0; r < n; r++) if (r !== i) { const f = M[r][i] / M[i][i]; for (let c = i; c <= n; c++) M[r][c] -= f * M[i][c]; }
  }
  return M.map((r, i) => r[n] / r[i]);
}

// ---- objects on the table ------------------------------------------------------------------
const props = {};
const rgba = (s) => { const [r, g, b] = (Array.isArray(s) ? s : s.split(" ").map(Number)); return new THREE.Color().setRGB(r, g, b, THREE.SRGBColorSpace); };
function setProps(list) {
  for (const k in props) { scene.remove(props[k]); delete props[k]; }
  for (const p of list) {
    const g = new THREE.Group(), s = p.size, mat = new THREE.MeshStandardMaterial({ color: rgba(p.rgba), roughness: 0.55 });
    const add = (geo, m = mat, x = 0, y = 0, z = 0) => { const o = new THREE.Mesh(geo, m); o.position.set(x, y, z); o.castShadow = o.receiveShadow = true; g.add(o); return o; };
    const cyl = (r, h, r2 = r) => new THREE.CylinderGeometry(r, r2, h, 40).rotateX(Math.PI / 2);
    if (p.kind === "box" || p.kind === "pcb") {
      add(new THREE.BoxGeometry(s[0] * 2, s[1] * 2, s[2] * 2));
      if (p.kind === "pcb") { add(new THREE.BoxGeometry(0.012, 0.012, 0.003), MAT.dark, 0, 0, s[2] + 0.0015); add(new THREE.BoxGeometry(0.008, 0.007, 0.0032), MAT.metal, s[0] - 0.004, 0, s[2] + 0.0016); }
    } else if (p.kind === "cylinder") add(cyl(s[0], s[1] * 2));
    else if (p.kind === "sphere") add(new THREE.SphereGeometry(s[0], 40, 24));
    else if (p.kind === "tray") {
      const [x, y, z] = s, w = 0.003; add(new THREE.BoxGeometry(2 * x, 2 * y, 0.004), mat, 0, 0, -z + 0.002);
      for (const sx of [1, -1]) add(new THREE.BoxGeometry(w, 2 * y, 2 * z), mat, sx * x, 0, 0);
      for (const sy of [1, -1]) add(new THREE.BoxGeometry(2 * x, w, 2 * z), mat, 0, sy * y, 0);
    } else if (p.kind === "pot") {
      const [r, h] = s; add(cyl(r, 2 * h)); add(cyl(r * 0.9, 0.002), new THREE.MeshStandardMaterial({ color: 0x2b1b10, roughness: 1 }), 0, 0, h);
      const green = new THREE.MeshStandardMaterial({ color: 0x3f9b3a, roughness: 0.6 }); add(cyl(0.0014, 0.05), green, 0, 0, h + 0.022);
      for (let k = 0; k < 7; k++) { const a = k * 2.4, l = add(new THREE.SphereGeometry(1, 16, 10), green, 0.012 * Math.cos(a), 0.012 * Math.sin(a), h + 0.02 + 0.005 * k); l.scale.set(0.015, 0.008, 0.0016); l.rotation.set(0, -0.4, a, "ZYX"); }
    }
    else if (p.kind === "button") { add(new THREE.BoxGeometry(2 * s[0], 2 * s[1], 2 * s[2] - 0.006), mat, 0, 0, -0.003); add(cyl(0.011, 0.006), new THREE.MeshStandardMaterial({ color: 0xf2591a, roughness: 0.4 }), 0, 0, s[2] - 0.003); }
    else kitchen(p, add, cyl, mat);
    if (p.pose) setPose(g, p.pose); scene.add(g); props[p.name] = g; g.userData.name = p.label || p.name.replaceAll("_", " ");
  }
}
// bread station: the same shapes as qarm/mjcf.py
function kitchen(p, add, cyl, mat) {
  const s = p.size, grip = new THREE.MeshStandardMaterial({ color: 0xe8792e, roughness: 0.55 }), W = 0.003;
  const bx = (x, y, z, m, px, py, pz) => add(new THREE.BoxGeometry(2 * x, 2 * y, 2 * z), m, px, py, pz);
  const cup = (r, h, m) => {
    const pts = [[0, -h], [r + W, -h], [r + W, h], [r, h], [r, -h + W], [0, -h + W]].map(([x, y]) => new THREE.Vector2(x, y));
    return add(new THREE.LatheGeometry(pts, 72).rotateX(Math.PI / 2), m);
  };
  const block = (x, z, dir) => {
    bx(0.011, 0.009, 0.024, grip, x, 0, z); if (!dir) return;
    for (const sy of [1, -1]) for (const sz of [1, -1]) {
      const t = dir * 12 * Math.PI / 180, o = bx(0.015, 0.0065, 0.0035, grip, 0, 0, 0), c = dir > 0 ? -0.004 : 0.004, q = sz * 0.0108;
      o.rotation.y = t; o.position.set(x + c * Math.cos(t) + q * Math.sin(t), sy * 0.0155, z - c * Math.sin(t) + q * Math.cos(t));
    }
  };
  if (p.kind === "jar") {
    const glass = new THREE.MeshPhysicalMaterial({ color: 0xdfeef5, roughness: 0.05, transparent: true, opacity: 0.26, side: THREE.DoubleSide, depthWrite: false });
    cup(s[0], s[1], glass).castShadow = false; block(s[0] + W + 0.027, 0, s[0] > 0.03 ? -1 : 0);
    for (const z of [-0.02, 0.02]) bx(0.010, 0.009, 0.004, grip, s[0] + W + 0.009, 0, z);
  } else if (p.kind === "bowl") { const m = MAT.metal.clone(); m.side = THREE.DoubleSide; cup(s[0], s[1], m); }
  else if (p.kind === "spoon") {
    const h = s[2]; block(0, h - 0.024, 1); bx(0.014, 0.017, 0.002, grip, -0.002, 0, h - 0.046); add(cyl(0.004, 2 * h - 0.066), mat, 0, 0, -0.015);
    add(new THREE.SphereGeometry(1, 28, 18), mat, 0, 0, -h + 0.018).scale.set(0.016, 0.016, 0.018);
  } else if (p.kind === "lid") { add(cyl(s[0], 2 * s[1])); bx(0.009, 0.009, 0.024, grip, 0, 0, s[1] + 0.023); }
  else if (p.kind === "rack") {
    const [x, y, z] = s; bx(x, y, 0.005, mat, 0, 0, -z + 0.005); bx(0.006, 0.02, z, mat, x - 0.006, 0, 0);
    for (const k of [1, -1]) bx(x - 0.01, 0.003, 0.004, mat, -0.002, k * 0.014, z - 0.004);
  } else if (p.kind === "scale") {
    const [x, y, z] = s; bx(x * 0.8, y * 0.8, z - 0.008, MAT.dark, 0, 0, -0.008); bx(x, y, 0.006, mat, 0, 0, z - 0.006);
    for (const a of [45, 135, 225, 315]) add(cyl(0.003, 0.014), mat, 0.1075 * Math.cos(a * Math.PI / 180), 0.1075 * Math.sin(a * Math.PI / 180), z + 0.005);
  }
}
// flour, water and dough: thousands of beads in one draw call
let beads = null;
const FLOUR = new THREE.Color(0xf3e8cf), DOUGH = new THREE.Color(0xd8b67e), WET = new THREE.Color(0x6fb7dd), SALT = new THREE.Color(0xffffff);
function setBeads(info) {
  if (beads) { scene.remove(beads); beads.geometry.dispose(); beads.material.dispose(); beads = null; }
  if (!info) return;
  beads = new THREE.InstancedMesh(new THREE.IcosahedronGeometry(1, 1), new THREE.MeshStandardMaterial({ roughness: 0.75 }), info.r.length);
  beads.castShadow = beads.receiveShadow = true; beads.frustumCulled = false; beads.userData = info; scene.add(beads);
}
const beadM = new THREE.Matrix4(), beadC = new THREE.Color();
function moveBeads(at, wet) {  // at(i, axis) in metres, wet(i) 0..1
  const { r, kind } = beads.userData;
  for (let i = 0; i < r.length; i++) {
    beadM.makeScale(r[i] * 1.12, r[i] * 1.12, r[i] * 1.12).setPosition(at(i, 0), at(i, 1), at(i, 2)); beads.setMatrixAt(i, beadM);
    const w = wet(i); if (kind[i] === 3) beadC.set(0x8a5526); else if (kind[i] === 2 && w < 0.05) beadC.copy(SALT); else if (w < 0.35) beadC.copy(FLOUR).lerp(DOUGH, w / 0.35); else beadC.copy(DOUGH).lerp(WET, Math.max(0, (w - 0.55) / 0.45));
    beads.setColorAt(i, beadC);
  }
  beads.instanceMatrix.needsUpdate = beads.instanceColor.needsUpdate = true;
}
const b64 = (s) => Uint8Array.from(atob(s), (c) => c.charCodeAt(0));
const setPose = (g, v) => { g.position.set(v[0], v[1], v[2]); g.quaternion.set(v[4], v[5], v[6], v[3]); };

// ---- state -----------------------------------------------------------------------------------
let arms = {}, cur = null, busy = false, dragging = false, tab = null, target = null;
const HOME = [0, -35, 120, 0, 95, 0].map((d) => d * Math.PI / 180);
const gizmo = new TransformControls(cam, canvas), handle = new THREE.Object3D();
scene.add(handle); gizmo.attach(handle); gizmo.setSize(0.7); gizmo.enabled = false; const giz = gizmo.getHelper(); giz.visible = false; scene.add(giz);
gizmo.addEventListener("dragging-changed", (e) => { orbit.enabled = !e.value; dragging = e.value; });
gizmo.addEventListener("objectChange", () => {
  const a = arms[cur]; if (!a) return; handle.updateMatrixWorld(true);
  target = solveIK(a, handle.matrixWorld, target || a.q); command(target);
});
function command(q, grip) {
  if (DEMO) { stopClip(); arms[cur].set(q, grip ?? arms[cur].g); }
  else send({ cmd: "stream", arm: cur, q, grip });
}
function status(t, bad) { $("#status").textContent = t; $("#status").classList.toggle("bad", !!bad); }

function buildSliders() {
  $("#joints").replaceChildren(...LIM.map(([lo, hi], i) => {
    const l = el("label", "slide"), r = el("input"); r.type = "range"; r.min = Math.round(lo * 57.2958); r.max = Math.round(hi * 57.2958); r.step = 1;
    r.oninput = () => { const q = [...(target || arms[cur].q)]; q[i] = r.value / 57.2958; target = q; command(q); };
    l.append(el("span", "", ["Base", "Shoulder", "Elbow", "Roll", "Pitch", "Twist"][i]), r, el("output")); return l;
  }));
  $("#grip").oninput = (e) => { const g = e.target.value / 1000; if (DEMO) { stopClip(); arms[cur].set(arms[cur].q, g); } else send({ cmd: "grip", arm: cur, open: g }); };
}
function syncSliders() {
  const a = arms[cur]; if (!a) return;
  $$("#joints .slide").forEach((l, i) => { const r = l.children[1], d = a.q[i] * 57.2958; if (document.activeElement !== r || !r.matches(":active")) r.value = d; l.children[2].value = d.toFixed(1) + "°"; });
  const g = $("#grip"); if (!g.matches(":active")) g.value = a.g * 1000; g.nextElementSibling.value = (a.g * 1000).toFixed(0) + " mm";
  $("#speed").nextElementSibling.value = $("#speed").value + " %";
  if (!dragging && giz.visible) { const m = a.tcp(); m.decompose(handle.position, handle.quaternion, handle.scale); }
}

// ---- live connection ---------------------------------------------------------------------------
let ws, bot = null, latest = null;
const send = (m) => ws?.readyState === 1 && ws.send(JSON.stringify(m));
function connect() {
  ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws`);
  ws.onopen = () => status("connected");
  ws.onclose = (e) => { status(e.code === 4401 ? "not signed in: open the link printed by qarm serve" : "connection lost, retrying", true); if (e.code !== 4401) setTimeout(connect, 1200); };
  ws.onmessage = (e) => {
    const m = JSON.parse(e.data);
    if (m.type === "hello") hello(m);
    else if (m.type === "state") latest = m;
    else event(m);
  };
}
function hello(m) {
  for (const k in arms) scene.remove(arms[k].root);
  arms = {}; for (const a of m.arms) arms[a.name] = new ArmView(GEO, a.pos, a.yaw);
  cur = m.arms[0].name; target = null; setProps(m.props); setBeads(m.beads);
  $("#armpick").replaceChildren(...(m.arms.length > 1 ? m.arms.map((a) => { const b = el("button", "", a.name + " arm"); b.onclick = () => { cur = a.name; target = null; }; return b; }) : []));
  $("#scenes").replaceChildren(...(m.scenes || []).map((s) => { const b = el("button", "", s); b.onclick = () => send({ cmd: "scene", name: s }); return b; }));
  $("#hints").replaceChildren(...(m.hints || []).map((h) => { const b = el("button", "", h); b.onclick = () => { $("#say").value = h; $("#ask").requestSubmit(); }; return b; }));
}
function showStatus(m) {
  busy = m.busy; const a = m.arms[cur]; if (a) status(a.fault ? "stopped: " + a.fault : busy ? m.doing || "working" : m.source, a.fault);
}
function applyState(m) {
  for (const k in m.arms) arms[k]?.set(m.arms[k].q, m.arms[k].grip);
  for (const k in m.props) if (props[k]) setPose(props[k], m.props[k]);
  if (m.beads && beads) { const x = new Int16Array(b64(m.beads.x).buffer), w = b64(m.beads.w); moveBeads((i, k) => x[3 * i + k] / 4000, (i) => w[i] / 255); }
  const a = m.arms[cur]; if (!a) return;
  if (!busy && a.mode === "hold") target = null;
  const G = $("#guide"), on = a.mode === "float"; if (G.getAttribute("aria-pressed") !== String(on)) { G.setAttribute("aria-pressed", on); G.textContent = on ? "Hold still" : "Move by hand"; }
  if (tab === "move") tele({ Load: a.load.map((x) => Math.round(x * 100)).join(" ") + " %", Hottest: a.temp.toFixed(0) + " °C", Supply: a.volt.toFixed(1) + " V", "Tip x y z": a.tcp.map((x) => (x * 100).toFixed(1)).join("  ") + " cm", "Loop jitter": m.jitter.toFixed(1) + " ms", ...(a.held ? { Holding: a.held } : {}) });
}
function tele(o) { $("#tele").replaceChildren(...Object.entries(o).flatMap(([k, v]) => [el("dt", "", k), el("dd", "", v)])); }
const log = (n) => { const L = $("#log"), at = L.scrollHeight - L.scrollTop - L.clientHeight < 60; L.append(n); if (at) L.scrollTop = L.scrollHeight; return n; };
function event(m) {
  if (m.type === "token") { bot ||= log(el("div", "bot")); bot.textContent += m.text; $("#log").scrollTop = 1e9; }
  else if (m.type === "check") { bot?.remove(); bot = null; log(el("div", "act ok", "checking the result")); }
  else if (m.type === "call") { bot = null; const a = Object.entries(m.args || {}).map(([k, v]) => `${k}=${v}`).join(" "); event.last = log(el("div", "act", `${m.name} ${a}`)); }
  else if (m.type === "result") { if (event.last) { event.last.classList.add(m.ok ? "ok" : "no"); if (!m.ok) event.last.textContent += ": " + m.msg; } }
  else if (m.type === "done") { if (!bot && m.text) log(el("div", "bot", m.text)); bot = null; }
  else if (m.type === "note") log(el("div", "act " + (m.ok === false ? "no" : "ok"), m.msg));
}

// ---- demo clips -----------------------------------------------------------------------------------
let clip = null, clipT = 0;
const stopClip = () => { clip = null; $$("#clips button").forEach((b) => b.classList.remove("on")); };
function playClip(c, btn) {
  for (const k in arms) scene.remove(arms[k].root);
  arms = {}; for (const a of c.arms) arms[a.name] = new ArmView(GEO, a.pos, a.yaw);
  cur = c.arms[0].name; setProps(c.props); setBeads(c.beads || (c.crumbs && { r: c.crumbs.map((k) => k[2]), kind: c.crumbs.map(() => 3), crumbs: c.crumbs })); if (c.beads && !c.beads.x) unpackBeads(c.beads); clip = c; clipT = 0; resetBuild();
  $$("#clips button").forEach((b) => b.classList.toggle("on", b === btn));
}
async function unpackBeads(b) {  // gzip of frame-to-frame differences
  const raw = new Uint8Array(await new Response(new Blob([b64(b.pack)]).stream().pipeThrough(new DecompressionStream("gzip"))).arrayBuffer());
  const n = b.r.length, x = new Int16Array(raw.buffer, 0, b.frames * n * 3), w = new Uint8Array(raw.buffer, b.frames * n * 6);
  for (let i = 3 * n; i < x.length; i++) x[i] += x[i - 3 * n];
  for (let i = n; i < w.length; i++) w[i] += w[i - n];
  b.w = w; b.x = x;
}
function tickClip(dt) {
  clipT = (clipT + dt) % (c_len(clip) + 1.5);
  const f = Math.min(clipT * clip.fps, clip.n - 1), i = Math.floor(f), j = Math.min(i + 1, clip.n - 1), u = f - i;
  const lerp = (A, k) => (A.length < 2 ? A[0][k] : A[i][k] + (A[j][k] - A[i][k]) * u);
  for (const a of clip.arms) { const A = clip.tracks[a.name]; arms[a.name].set([0, 1, 2, 3, 4, 5].map((k) => lerp(A, k) / 1e4), lerp(A, 6) / 1e5); }
  for (const p of clip.props) { const A = clip.tracks["prop:" + p.name]; if (A) setPose(props[p.name], [0, 1, 2, 3, 4, 5, 6].map((k) => (k < 3 ? lerp(A, k) : A[A.length < 2 ? 0 : i][k]) / 1e4)); }
  const B = clip.beads;
  if (B?.x && beads?.userData === B) {
    const n = B.r.length, g = Math.min(f / B.every, B.frames - 1), a = Math.floor(g), b = Math.min(a + 1, B.frames - 1), v = g - a;
    moveBeads((k, d) => (B.x[(a * n + k) * 3 + d] * (1 - v) + B.x[(b * n + k) * 3 + d] * v) / 4000, (k) => B.w[a * n + k] / 255);
  }
  if (clip.crumbs && beads?.userData.crumbs === clip.crumbs) moveBeads((k, d) => { const q = clip.crumbs[k]; return d === 2 ? (f < q[3] ? q[2] * 0.6 : -1) : q[d]; }, () => 1);
  const cap = clip.captions.filter((c) => c[0] <= clipT).pop(); $("#caption").textContent = cap ? cap[1] : "";
}
const c_len = (c) => c.n / c.fps;

// ---- build guide ------------------------------------------------------------------------------------
let STEPS, LEADS, step = 0, apart = false, stepT = 0, auto = false, building = false, PATHS = [];
const V = (a) => new THREE.Vector3(...a).multiplyScalar(0.001);
function resetBuild() { drawLeads(); if (beads && clip === null && DEMO) setBeads(null); building = false; scene.fog.near = 1.8; for (const k in arms) for (const m of Object.values(arms[k].meshes)) { m.visible = true; m.position.copy(m.userData.rest); m.rotation.set(0, 0, 0); m.material = MAT[m.userData.it.colour]; } }
const hot = {}; for (const k in MAT) { hot[k] = MAT[k].clone(); hot[k].emissive = new THREE.Color(0x5eead4); hot[k].emissiveIntensity = 0.16; }
// servo leads: new ones shine through the plastic, so that you see where they run
const LEAD = { fresh: new THREE.MeshBasicMaterial({ color: 0xffa726, depthTest: false, transparent: true, opacity: 0.92 }), old: new THREE.MeshStandardMaterial({ color: 0x9a6a2f, roughness: 0.7 }) };
let leadMeshes = [];
function drawLeads(old = [], fresh = []) {
  leadMeshes.forEach((m) => { m.removeFromParent(); m.geometry.dispose(); }); leadMeshes = [];
  for (const [list, mat] of [[old, LEAD.old], [fresh, LEAD.fresh]]) for (const [x, y] of list) {
    const l = LEADS.find((c) => c.a === x && c.b === y), c = new THREE.CatmullRomCurve3(l.path.map(V));
    const m = new THREE.Mesh(new THREE.TubeGeometry(c, l.path.length * 5, 0.0017, 8), mat);
    if (mat === LEAD.fresh) m.renderOrder = 9;
    arms[cur].root.add(m); leadMeshes.push(m);
  }
}
function showStep(i, play = true) {
  const a = arms[cur]; if (!a) return; stopClip(); building = true; step = Math.max(0, Math.min(STEPS.length - 1, i));
  const s = STEPS[step]; a.set([0, 0, 0, 0, 0, 0], 0); target = null;
  for (const k in props) props[k].visible = false; setBeads(null);
  // a sub-assembly under construction is shown alone; finished work of its own family stays visible
  const have = new Set(), subs = {}, wires = {};
  for (let k = 0; k <= step; k++) {
    const t = STEPS[k], c = subs[t.sub] ||= new Set();
    if (t.join) { t.join.keys.forEach((x) => c.add(x)); for (const n in subs) if (n !== t.sub && [...subs[n]].some((x) => t.join.keys.includes(x))) { delete subs[n]; (wires[t.sub] ||= []).push(...(wires[n] || [])); delete wires[n]; } }
    if (k < step) (wires[t.sub] ||= []).push(...t.leads);
    t.parts.forEach((p) => p.keys.forEach((x) => c.add(x))); t.screws.forEach((x) => c.add(x));
  }
  subs[s.sub].forEach((x) => have.add(x));
  PATHS = []; let t0 = 0;
  const path = (keys, pts, dur, twist = 0) => { PATHS.push({ keys, pts: [...pts, [0, 0, 0]].map(V), t0, dur, twist }); t0 += dur * 0.75; };
  if (s.join) path(s.join.keys.length ? s.join.keys : [], s.join.path, 1.6, s.join.twist);
  s.parts.forEach((p) => path(p.keys, p.path, p.path.length > 1 ? 1.5 : 1.1));
  t0 += 0.25;
  s.screws.forEach((k) => { const it = a.meshes[k].userData.it; PATHS.push({ keys: [k], pts: [it.dir.map((d) => -d * 45), [0, 0, 0]].map(V), t0, dur: 0.55, screw: true }); t0 += 0.07; });
  drawLeads(wires[s.sub], s.leads);
  const fresh = new Set(PATHS.flatMap((p) => p.keys));
  const box = new THREE.Box3();
  for (const k in a.meshes) { const m = a.meshes[k]; m.visible = have.has(k); m.position.copy(m.userData.rest); m.rotation.set(0, 0, 0); m.material = (fresh.has(k) ? hot : MAT)[m.userData.it.colour]; if (fresh.has(k)) box.expandByObject(m); }
  stepT = play ? 0 : 1e9; PATHS.end = Math.max(...PATHS.map((p) => p.t0 + p.dur), 0);
  const c = box.getCenter(new THREE.Vector3()), r = Math.max(box.getSize(new THREE.Vector3()).length() * 1.15, 0.16);
  const [around, up] = s.view.map((x) => x * Math.PI / 180);
  goal = { c, d: r * (apart ? 2.35 : 1.9), dir: new THREE.Vector3(Math.cos(up) * Math.cos(around), Math.cos(up) * Math.sin(around), Math.sin(up)) };
  if (apart) c.addScaledVector(fly(0, 0.5), 0.6);
  $("#stepno").value = `${step + 1} / ${STEPS.length}`; $("#steptitle").textContent = s.title; $("#steptext").textContent = s.text; $("#stepcheck").textContent = s.check ? "Check: " + s.check : "";
  $("#stepneed").replaceChildren(...Object.entries({ ...(s.tools ? { Tools: s.tools } : {}), ...(Object.keys(s.fasteners).length ? { Screws: Object.entries(s.fasteners).map(([k, n]) => `${n} × ${k.replace("x", "×")}`).join(", ") } : {}) }).flatMap(([k, v]) => [el("dt", "", k), el("dd", "", v)]));
  $("#prev").disabled = step === 0; $("#next").disabled = step === STEPS.length - 1;
}
let goal = null;
function glide(dt) {
  const t = 1 - Math.exp(-dt * 4), d = cam.position.clone().sub(orbit.target); orbit.target.lerp(goal.c, t);
  const len = d.length() + (goal.d - d.length()) * t;
  if (goal.dir) { // turn around the vertical axis, never through the part
    const to = goal.dir, az = Math.atan2(d.y, d.x), el = Math.asin(d.z / d.length()), turn = Math.atan2(Math.sin(Math.atan2(to.y, to.x) - az), Math.cos(Math.atan2(to.y, to.x) - az));
    const A = az + turn * t, E = el + (Math.asin(to.z) - el) * t; d.set(Math.cos(E) * Math.cos(A), Math.cos(E) * Math.sin(A), Math.sin(E));
  }
  cam.position.copy(orbit.target).add(d.setLength(len)); return len;
}
// where new parts wait in the "how it goes in" pictures: parts one above the other, screws outermost
function fly(k, f) { const p = PATHS[k], d = p.pts[0].clone(); return d.setLength(p.screw ? 0.075 : Math.min(d.length(), 0.10) * f); }
function tickBuild(dt) {
  stepT += dt; const a = arms[cur];
  if (apart) {
    const n = PATHS.filter((p) => !p.screw).length;
    PATHS.forEach((p, i) => { const o = fly(i, n > 1 ? 0.35 + 0.6 * i / (n - 1) : 0.5); for (const k of p.keys) a.meshes[k].position.copy(a.meshes[k].userData.rest).add(o); });
  }
  else for (const p of PATHS) {
    const u = Math.min(1, Math.max(0, (stepT - p.t0) / p.dur)), e = u * u * (3 - 2 * u), n = p.pts.length - 1, x = Math.min(e * n, n - 1e-6), i = Math.floor(x);
    const o = p.pts[i].clone().lerp(p.pts[i + 1], x - i);
    for (const k of p.keys) {
      const m = a.meshes[k]; m.position.copy(m.userData.rest).add(o);
      if (p.screw) m.visible = u > 0;
      if (p.twist) { const w = (1 - Math.max(0, (u - 0.75) / 0.25)) * p.twist * Math.PI / 180, L = m.parent.userData.off || { x: 0, y: 0 }; m.rotation.z = w; const c = Math.cos(w), s = Math.sin(w), X = m.userData.rest.x + L.x, Y = m.userData.rest.y + L.y; m.position.x = X * c - Y * s - L.x + o.x; m.position.y = X * s + Y * c - L.y + o.y; }
    }
  }
  if (goal) { glide(dt); if (stepT > 1.6) goal = null; }
  if (auto && stepT > PATHS.end + 1.4) { if (step < STEPS.length - 1) showStep(step + 1); else auto = false; }
}

// ---- parts and explosion ----------------------------------------------------------------------------
const nice = (k) => { const n = k.split("/")[1].replace(/#\d+/, ""); return n.startsWith("servo_") ? `Servo ${n.slice(6)}` : n.replace("bearing_", "Bearing ").replace("horns_", "Horns of servo ").replaceAll("_", " "); };
let solo = null;
function explode(f) {
  const a = arms[cur]; if (!a) return; if (building || clip) { stopClip(); resetBuild(); }
  if (f > 0) a.set([0, 0, 0, 0, 0, 0], a.g);
  for (const k in props) props[k].visible = f === 0;
  goal = { c: new THREE.Vector3(0.05 * (1 - f), 0, 0.2 + 0.33 * f), d: 1.45 + 1.0 * f };
  const dir = {}, order = {}; let n = 0;
  for (const s of STEPS) { for (const p of s.parts) for (const k of p.keys) { dir[k] = p.path[0]; order[k] = n++; } }
  const lift = { base: 0, turret: 90, upper: 210, fore: 400, yoke: 560, wrist: 640, tool: 760, jaw_a: 830, jaw_b: 830 };
  for (const k in a.meshes) {
    const m = a.meshes[k], it = m.userData.it; let link = it.link; const pin = GEO.pin_parent[link]; if (pin) link = pin;
    let d = dir[k] || [0, 0, 0]; const L = Math.hypot(...d) || 1; let amt = 40 + (order[k] % 5) * 12;
    if (it.dir) { d = it.dir.map((x) => -x); amt = 75; const v = new THREE.Vector3(...d).multiplyScalar(amt * f / 1000); m.position.copy(m.userData.rest).add(v); }
    else m.position.copy(m.userData.rest).add(new THREE.Vector3(d[0] / L, d[1] / L, d[2] / L * 0.6).multiplyScalar((k.includes("_body") || k === "turret/turret" ? 0 : amt) * f / 1000));
    if (!["base"].includes(link)) m.position.z += lift[link] * f * 0.00045;
  }
}
function listParts() {
  const g = {}; for (const it of GEO.items) { const k = it.kind ? `${it.kind}×${it.length} screw` : nice(it.key).replace(/^(Servo|Horns of servo) \d+/, "$1"); (g[k] ||= []).push(it); }
  $("#partlist").replaceChildren(...Object.entries(g).map(([k, v]) => { const b = el("button", "", k); b.append(el("small", "", `${v.length} × ${v[0].g} g`)); b.onclick = () => isolate(v.map((i) => i.key)); return b; }));
}
function isolate(keys) {
  const a = arms[cur], same = solo && solo.join() === keys.join(); solo = same ? null : keys;
  for (const k in a.meshes) { const m = a.meshes[k]; m.material = !solo || solo.includes(k) ? (solo ? hot : MAT)[m.userData.it.colour] : ghost; }
}
const ghost = new THREE.MeshStandardMaterial({ color: 0x8894a5, transparent: true, opacity: 0.09, depthWrite: false });
const ray = new THREE.Raycaster(), mouse = new THREE.Vector2(); let hover = null;
canvas.addEventListener("pointermove", (e) => {
  if (e.buttons || (tab !== "parts" && tab !== "build")) { $("#tip").hidden = true; return; }
  mouse.set(e.clientX / innerWidth * 2 - 1, 1 - e.clientY / innerHeight * 2); applyOffset(); ray.setFromCamera(mouse, cam);
  const h = arms[cur] && ray.intersectObject(arms[cur].root, true).find((x) => x.object.visible && x.object.material !== ghost), t = $("#tip"); hover = h?.object.userData.it;
  t.hidden = !hover; if (hover) { t.textContent = hover.kind ? `${hover.kind}×${hover.length} ${hover.note}` : `${nice(hover.key)}  ${hover.g} g`; t.style.left = e.clientX + 14 + "px"; t.style.top = e.clientY + 14 + "px"; }
});
let down = null; canvas.addEventListener("pointerdown", (e) => { down = [e.clientX, e.clientY]; });
canvas.addEventListener("click", (e) => { if (tab === "parts" && hover && down && Math.hypot(e.clientX - down[0], e.clientY - down[1]) < 4) isolate([hover.key]); });

// ---- interface -----------------------------------------------------------------------------------------
function show(t) {
  if (tab === "build" && t !== "build") { resetBuild(); for (const k in props) props[k].visible = true; arms[cur]?.set(HOME, 0); goal = { c: new THREE.Vector3(0.13, 0, 0.2), d: 1.45 }; }
  if (tab === "parts" && t !== "parts") { $("#explode").value = 0; solo = null; explode(0); resetBuild(); if (DEMO) arms[cur]?.set(HOME, 0); }
  tab = t; $$(".tabs button").forEach((b) => b.setAttribute("aria-selected", b.dataset.tab === t)); $$("section").forEach((s) => s.classList.toggle("on", s.id === t));
  auto = false; $("#tip").hidden = true; giz.visible = gizmo.enabled = t === "move" && $("#drag").checked; if (t === "build") showStep(step);
}
$$(".tabs button").forEach((b) => (b.onclick = () => show(b.dataset.tab)));
$("#prev").onclick = () => showStep(step - 1); $("#next").onclick = () => showStep(step + 1); $("#replay").onclick = () => showStep(step); $("#playall").onclick = () => { auto = true; showStep(step); };
$("#explode").oninput = (e) => { e.target.nextElementSibling.value = e.target.value + " %"; explode(e.target.value / 100); };
$("#drag").onchange = (e) => { giz.visible = gizmo.enabled = e.target.checked; };
$("#speed").onchange = (e) => send({ cmd: "speed", v: e.target.value / 100 });
$$("[data-skill]").forEach((b) => (b.onclick = () => (DEMO ? (stopClip(), arms[cur].set(HOME, 0)) : send({ cmd: "skill", name: b.dataset.skill, args: JSON.parse(b.dataset.args || "{}") }))));
let guiding = false;
const skill = (name, args) => send({ cmd: "skill", name, args });
$("#guide").onclick = () => { guiding = arms[cur] && latest?.arms[cur]?.mode !== "float"; skill("guide", { on: guiding, ...(Object.keys(arms).length > 1 ? { arm: cur } : {}) }); };
$("#teach").onclick = () => { const n = $("#tname").value.trim(); if (!n) return $("#tname").focus(); skill("teach", { name: n, seconds: 10 }); };
$("#replaym").onclick = () => { const n = $("#tname").value.trim(); if (!n) return $("#tname").focus(); skill("replay", { name: n }); };
$("#reset").onclick = () => send({ cmd: "reset" }); $("#scan").onclick = () => send({ cmd: "look" });
$("#stop").onclick = () => { auto = false; if (DEMO) stopClip(); else send({ cmd: "stop" }); };
addEventListener("keydown", (e) => { if (e.key === "Escape" || (e.code === "Space" && !e.target.closest("input,button"))) { e.preventDefault(); $("#stop").click(); } });
$("#ask").onsubmit = (e) => { e.preventDefault(); const t = $("#say").value.trim(); if (!t) return; bot = null; log(el("div", "me", t)); $("#log").scrollTop = 1e9; send({ cmd: "ask", text: t }); $("#say").value = ""; };
let camOn = false; $("#camon").onclick = () => { camOn = !camOn; $("#cam").hidden = !camOn; if (camOn) pollCam(); };
function pollCam() { if (!camOn) return; const i = $("#cam img"), n = new Image(); n.onload = () => { i.src = n.src; setTimeout(pollCam, 250); }; n.onerror = () => setTimeout(pollCam, 1500); n.src = `api/camera/${cur}.jpg?${Date.now()}`; }

function applyOffset() { // keep the subject centred in the free area beside the panel
  const w = innerWidth, h = innerHeight; cam.aspect = w / h;
  if (w > 820) cam.setViewOffset(w, h, 190, 0, w, h); else cam.setViewOffset(w, h, 0, h * 0.2, w, h);
}
function size() { gl.setSize(innerWidth, innerHeight, false); applyOffset(); cam.updateProjectionMatrix(); }
addEventListener("resize", size); size();
let last = performance.now();
function frame(now) {
  const dt = Math.min((now - last) / 1000, 0.1); last = now;
  if (latest) showStatus(latest);
  if (latest && tab !== "build" && !(tab === "parts" && +$("#explode").value)) applyState(latest);
  if (clip) tickClip(dt); if (building) tickBuild(dt);
  else if (goal && Math.abs(glide(dt) - goal.d) < 0.01) goal = null;
  if (tab === "move") { syncSliders(); if (DEMO) { const p = new THREE.Vector3().setFromMatrixPosition(arms[cur].tcp()); tele({ "Tip x y z": p.toArray().map((x) => (x * 100).toFixed(1)).join("  ") + " cm" }); } }
  orbit.update(); gl.render(scene, cam); requestAnimationFrame(frame);
}

const asset = (n) => fetch(`assets/${n}.json`).then((r) => r.json());
[GEO, STEPS, LEADS] = await Promise.all([loadPack(), DEMO ? DEMO.steps : asset("steps"), DEMO ? DEMO.leads : asset("cables")]);
LIM = [[-150, 150], [-55, 90], [-15, 145], [-165, 165], [-95, 115], [-165, 165]].map((r) => r.map((d) => d / 57.29578));
buildSliders(); listParts();
globalThis.qarm = { show, showStep, explode, cam, orbit, get arms() { return arms; }, setT: (t) => { stepT = t; }, setApart: (v) => { apart = v; }, snap: () => { if (goal) glide(99); }, playClip, seek: (t) => { clipT = t; } };
if (DEMO) {
  status("simulation demo"); arms.a1 = new ArmView(GEO); cur = "a1"; arms.a1.set(HOME, 0.03);
  $("#clips").append(...DEMO.clips.map((c) => { const b = el("button", "", c.title); b.onclick = () => playClip(c, b); return b; }));
  show("watch"); if (DEMO.clips[0]) playClip(DEMO.clips[0], $("#clips button"));
} else { show("talk"); connect(); }
requestAnimationFrame(frame);
