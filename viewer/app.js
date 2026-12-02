// Hangar Scan — run playback viewer (three.js).
// URL parameters:  ?run=<prefix>&obj=<object.stl>&hangar=<hangar.stl>
//   <prefix>_replay.json, <prefix>_replay_points.bin, optional <prefix>_score.json
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { STLLoader } from "three/addons/loaders/STLLoader.js";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";

const Q = new URLSearchParams(location.search);
const RUN = Q.get("run") || "../out/full/b787";
const OBJ = Q.get("obj") || "../tests/objects/b787_10.stl";
const HANGAR = Q.get("hangar") || "../data/hangar.stl";
const MODELS = Q.get("models") || "models/";

const SENSOR_COLORS = { 1: 0x4fc3f7, 2: 0xf2b705, 3: 0xff7043, 4: 0x9ccc65 };
const SENSOR_NAMES = { 1: "BLK360 G2 (fixed)", 2: "XT32M2X crane trolley", 3: "XT32M2X hoisted head", 4: "XT32M2X on Husky" };
const WHEEL_R = 0.1651;

// ------------------------------------------------------------------ scene
const view = document.getElementById("view");
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.localClippingEnabled = true;
view.prepend(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0f1216);
const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 2000);
camera.up.set(0, 0, 1);
camera.position.set(-10, -95, 48);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0, 0, 4);
scene.add(new THREE.HemisphereLight(0xffffff, 0x334455, 1.1));
const sun = new THREE.DirectionalLight(0xffffff, 1.2); sun.position.set(-30, -50, 80); scene.add(sun);
function resize() {
  const w = view.clientWidth, h = view.clientHeight;
  renderer.setSize(w, h); camera.aspect = w / h; camera.updateProjectionMatrix();
}
addEventListener("resize", resize);

const groups = {};
for (const k of ["hangar", "object", "points", "robots", "fov", "paths", "fid"]) { groups[k] = new THREE.Group(); scene.add(groups[k]); }

// ------------------------------------------------------------------ helpers
const stl = new STLLoader(), gltf = new GLTFLoader();
const loadSTL = (u) => new Promise((res, rej) => stl.load(u, res, undefined, rej));
const loadGLB = (u) => new Promise((res, rej) => gltf.load(u, (g) => res(g.scene), undefined, rej));
const getJSON = async (u) => { const r = await fetch(u); if (!r.ok) throw new Error(u); return r.json(); };
const mat4 = (rows) => new THREE.Matrix4().set(...rows.flat());

function interp(ts, vals, t) {           // linear interpolation on arrays of numbers/arrays
  if (t <= ts[0]) return vals[0];
  const n = ts.length;
  if (t >= ts[n - 1]) return vals[n - 1];
  let lo = 0, hi = n - 1;
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (ts[m] <= t) lo = m; else hi = m; }
  const f = (t - ts[lo]) / (ts[hi] - ts[lo]);
  const a = vals[lo], b = vals[hi];
  if (Array.isArray(a)) return a.map((v, i) => v + f * (b[i] - v));
  return a + f * (b - a);
}
function lerpAngle(ts, xs, t) {
  const v = interp(ts, xs.map((s) => [Math.cos(s[2]), Math.sin(s[2])]), t);
  return Math.atan2(v[1], v[0]);
}
function idxAt(ts, t) { let i = 0; while (i < ts.length && ts[i] <= t) i++; return i; }

// XT32M2X field of view in the sensor frame (z = spin axis): the 0 deg scan
// plane as a translucent disc plus the two outer channel cones (-20.8 / +19.5 deg).
function xt32Fov(R, fan) {
  const g = new THREE.Group();
  const disc = new THREE.Mesh(new THREE.RingGeometry(0.15, R, 96, 1),
    new THREE.MeshBasicMaterial({ color: 0xf2b705, transparent: true, opacity: 0.10, side: THREE.DoubleSide, depthWrite: false }));
  g.add(disc);
  for (const e of [fan[0], 0, fan[1]]) {
    const pts = [];
    for (let a = 0; a <= 360; a += 3) {
      const ar = a * Math.PI / 180, er = e * Math.PI / 180;
      pts.push(new THREE.Vector3(R * Math.cos(er) * Math.cos(ar), R * Math.cos(er) * Math.sin(ar), R * Math.sin(er)));
    }
    g.add(new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(pts),
      new THREE.LineBasicMaterial({ color: 0xf2b705, transparent: true, opacity: e === 0 ? 0.7 : 0.35 })));
  }
  return g;
}
// BLK360 dome FOV (sensor frame z = scanner axis): elevation -45..90 deg, drawn at radius R.
function blkFov(R) {
  const g = new THREE.Group();
  const m = new THREE.LineBasicMaterial({ color: 0x4fc3f7, transparent: true, opacity: 0.5 });
  for (const e of [-45, 0, 45]) {
    const pts = []; const er = e * Math.PI / 180;
    for (let a = 0; a <= 360; a += 5) { const ar = a * Math.PI / 180; pts.push(new THREE.Vector3(R * Math.cos(er) * Math.cos(ar), R * Math.cos(er) * Math.sin(ar), R * Math.sin(er))); }
    g.add(new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(pts), m));
  }
  for (let a = 0; a < 360; a += 30) {
    const pts = []; const ar = a * Math.PI / 180;
    for (let e = -45; e <= 90; e += 5) { const er = e * Math.PI / 180; pts.push(new THREE.Vector3(R * Math.cos(er) * Math.cos(ar), R * Math.cos(er) * Math.sin(ar), R * Math.sin(er))); }
    g.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), m));
  }
  return g;
}
function checkerTexture() {
  const c = document.createElement("canvas"); c.width = c.height = 64; const x = c.getContext("2d");
  for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) { x.fillStyle = (i + j) % 2 ? "#111" : "#fff"; x.fillRect(i * 16, j * 16, 16, 16); }
  return new THREE.CanvasTexture(c);
}

// ------------------------------------------------------------------ main
let R, tMax = 1, tNow = 0, playing = false, pointsMat, crane = {}, huskies = [], blkFovs = [], paths = [], collMarkers = [];

async function main() {
  resize();
  R = await getJSON(RUN + "_replay.json");
  let score = null;
  try { score = await getJSON(RUN + "_score.json"); } catch (e) { /* optional */ }
  document.getElementById("runname").textContent = RUN.split("/").pop();

  // hangar with a cutaway (roof and south wall clipped)
  const hg = await loadSTL(HANGAR);
  const clip = [new THREE.Plane(new THREE.Vector3(0, 0, -1), 23.5), new THREE.Plane(new THREE.Vector3(0, 1, 0), 35.9)];
  const hm = new THREE.Mesh(hg, new THREE.MeshStandardMaterial({ color: 0x6b7480, roughness: 0.9, clippingPlanes: clip, side: THREE.DoubleSide }));
  groups.hangar.add(hm);
  // object (display only)
  try {
    const og = await loadSTL(OBJ);
    groups.object.add(new THREE.Mesh(og, new THREE.MeshStandardMaterial({ color: 0xc9d2dc, transparent: true, opacity: 0.22, depthWrite: false })));
  } catch (e) { console.warn("object STL not loaded", e); }

  // point cloud (time-stamped sample), revealed as the run plays
  const buf = await (await fetch(RUN + "_replay_points.bin")).arrayBuffer();
  const n = buf.byteLength / 20, f32 = new Float32Array(buf), u8 = new Uint8Array(buf);
  const pos = new Float32Array(n * 3), tt = new Float32Array(n), col = new Float32Array(n * 3), colH = new Float32Array(n * 3);
  const c = new THREE.Color();
  for (let i = 0; i < n; i++) {
    pos[3 * i] = f32[5 * i]; pos[3 * i + 1] = f32[5 * i + 1]; pos[3 * i + 2] = f32[5 * i + 2]; tt[i] = f32[5 * i + 3];
    c.setHex(SENSOR_COLORS[u8[20 * i + 16]] || 0xffffff); col.set([c.r, c.g, c.b], 3 * i);
    c.setHSL(0.66 - 0.66 * Math.min(1, pos[3 * i + 2] / 17), 0.8, 0.55); colH.set([c.r, c.g, c.b], 3 * i);
  }
  const pg = new THREE.BufferGeometry();
  pg.setAttribute("position", new THREE.BufferAttribute(pos, 3));
  pg.setAttribute("color", new THREE.BufferAttribute(col, 3));
  pg.setAttribute("t", new THREE.BufferAttribute(tt, 1));
  pg.userData = { col, colH };
  pointsMat = new THREE.ShaderMaterial({
    uniforms: { uTime: { value: 0 }, uSize: { value: 2.2 } },
    vertexShader: `attribute float t; varying vec3 vC; uniform float uTime; uniform float uSize;
      void main(){ vC = color; vec4 mv = modelViewMatrix * vec4(position,1.0);
        gl_Position = projectionMatrix * mv; gl_PointSize = (t <= uTime) ? uSize : 0.0; }`,
    fragmentShader: `varying vec3 vC; void main(){ gl_FragColor = vec4(vC,1.0); }`,
    vertexColors: true,
  });
  groups.points.add(new THREE.Points(pg, pointsMat));

  // models
  const [huskyGLB, xtGLB, blkGLB] = await Promise.all([loadGLB(MODELS + "husky_a300.glb"), loadGLB(MODELS + "hesai_xt32m2x.glb"), loadGLB(MODELS + "leica_blk360_g2.glb")]);
  const fanDeg = R.sensors.xt32m2x.fan_deg;
  const xtNode = (fovR) => {           // XT32M2X with its spin axis = local z, centred on the optical centre
    const g = new THREE.Group(); const m = xtGLB.clone(); m.position.z = -0.0375; g.add(m);
    const fov = xt32Fov(fovR, fanDeg); fov.userData.isFov = true; g.add(fov); return g;
  };

  // fixed scanners
  for (const f of R.fixed_scanners) {
    const g = new THREE.Group(); g.matrixAutoUpdate = false; g.matrix.copy(mat4(f.T));
    const m = blkGLB.clone(); m.position.z = -0.08; g.add(m);
    const fv = blkFov(2.5); blkFovs.push(fv); g.add(fv);
    groups.robots.add(g);
  }
  // survey targets (fiducials)
  const tex = checkerTexture();
  for (const p of R.survey_targets) {
    const plane = new THREE.Mesh(new THREE.PlaneGeometry(0.6, 0.6), new THREE.MeshBasicMaterial({ map: tex, side: THREE.DoubleSide }));
    plane.position.set(...p); plane.lookAt(0, 0, p[2]); groups.fid.add(plane);
  }

  // crane: bridge (double girder), trolley, rigid lidar, hoist cable, sensor head
  if (R.tracks.crane) {
    const steel = new THREE.MeshStandardMaterial({ color: 0xd9a400, roughness: 0.6 });
    const bridge = new THREE.Group();
    for (const dx of [-0.9, 0.9]) { const gd = new THREE.Mesh(new THREE.BoxGeometry(0.5, 72, 1.2), steel); gd.position.set(dx, 0, 21.5); bridge.add(gd); }
    for (const sy of [-35.6, 35.6]) { const et = new THREE.Mesh(new THREE.BoxGeometry(3.2, 0.6, 0.7), steel); et.position.set(0, sy, 21.2); bridge.add(et); }
    const trolley = new THREE.Mesh(new THREE.BoxGeometry(2.6, 2.2, 0.9), new THREE.MeshStandardMaterial({ color: 0x555b63 }));
    trolley.position.z = 20.6;
    const rigid = xtNode(7); rigid.rotation.y = Math.PI / 2;      // spin axis -> world x
    const head = new THREE.Group();
    const hb = new THREE.Mesh(new THREE.BoxGeometry(0.7, 0.7, 0.45), new THREE.MeshStandardMaterial({ color: 0x3a4048 }));
    hb.position.z = 0.25; head.add(hb);
    const hx = xtNode(4); hx.rotation.x = -Math.PI / 2; head.add(hx);   // spin axis -> world y
    const cable = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]), new THREE.LineBasicMaterial({ color: 0xcccccc }));
    groups.robots.add(bridge, trolley, rigid, head, cable);
    crane = { bridge, trolley, rigid, head, cable, tr: R.tracks.crane };
  }
  // Huskies
  for (const [id, tr] of Object.entries(R.tracks)) {
    if (id === "crane") continue;
    const g = new THREE.Group(); const body = huskyGLB.clone(); g.add(body);
    const wheels = []; body.traverse((o) => { if (o.name && o.name.startsWith("wheel_")) wheels.push(o); });
    wheels.forEach((w) => (w.userData.q0 = w.quaternion.clone()));
    const lid = xtNode(6); lid.position.set(0, 0, R.husky.sensor_height_m); lid.rotation.y = Math.PI / 2; g.add(lid);
    groups.robots.add(g);
    const pts = tr.xy_yaw.map((s) => new THREE.Vector3(s[0], s[1], 0.05));
    const pathAll = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineBasicMaterial({ color: 0x9ccc65, transparent: true, opacity: 0.25 }));
    const pathDone = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineBasicMaterial({ color: 0x9ccc65 }));
    groups.paths.add(pathAll, pathDone);
    huskies.push({ id, g, wheels, tr, pathDone });
  }
  if (crane.tr) {
    const pts = crane.tr.xyz.map((q) => new THREE.Vector3(q[0], q[1], crane.tr.rigid_z));
    const all = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineBasicMaterial({ color: 0xf2b705, transparent: true, opacity: 0.25 }));
    const done = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineBasicMaterial({ color: 0xf2b705 }));
    groups.paths.add(all, done); crane.pathDone = done;
  }
  // collisions
  const cl = document.getElementById("coll");
  if (!R.collisions.length) cl.innerHTML = `<span style="color:#9ccc65">0 collisions</span> <span class="muted">with the object, the hangar or another robot.</span>`;
  else cl.innerHTML = R.collisions.map((k) => `t=${k.t.toFixed(1)} s · ${k.robot} × ${k.with}`).join("<br>");
  for (const k of R.collisions) {
    if (!k.at) continue;
    const s = new THREE.Mesh(new THREE.SphereGeometry(0.6, 16, 12), new THREE.MeshBasicMaterial({ color: 0xff3030 }));
    s.position.set(...k.at); s.visible = false; s.userData.t = k.t; scene.add(s); collMarkers.push(s);
  }
  if (R.summary.min_clearance) {
    const mc = R.summary.min_clearance;
    cl.innerHTML += `<div class="muted" style="margin-top:4px">Minimum clearance to object: ${Object.entries(mc).filter(([k, v]) => v && v.object_m !== undefined).map(([k, v]) => `${k} ${v.object_m}${typeof v.object_m === "number" ? " m" : " m"}`).join(", ")}</div>`;
  }

  // side panel
  const S = R.summary;
  const kpis = [];
  if (score) kpis.push([score.coverage_100mm_pct + " %", "coverage @100 mm"], [score.rms_mm + " mm", "RMS error"]);
  const np_ = S.points_output >= 1e6 ? (S.points_output / 1e6).toFixed(2) + " M" : S.points_output >= 1e3 ? (S.points_output / 1e3).toFixed(1) + " k" : String(S.points_output);
  kpis.push([S.time_to_full_scan_min + " min", "time to full scan"], [np_, "points in .ply"]);
  kpis.push([String(S.collisions.length), "collisions"], [S.blocks_localized + "/" + S.blocks, "blocks map-localized"]);
  document.getElementById("kpi").innerHTML = kpis.map(([a, b]) => `<div><b>${a}</b><span>${b}</span></div>`).join("");
  document.getElementById("hw").innerHTML = [
    ["Leica BLK360 G2 (catwalk, fixed)", R.fixed_scanners.length],
    ["Hesai XT32M2X (crane trolley + head)", 2],
    ["Clearpath Husky A300 + XT32M2X", huskies.length],
  ].map(([a, b]) => `<tr><td>${a}</td><td>${b}</td></tr>`).join("");
  document.getElementById("legend").innerHTML = Object.entries(SENSOR_NAMES).map(([k, v]) => `<span><i style="background:#${SENSOR_COLORS[k].toString(16).padStart(6, "0")}"></i>${v}</span>`).join("");
  document.getElementById("events").innerHTML = R.events.map((e) => `<div>t=${e.t.toFixed(0)} s · ${e.msg}</div>`).join("");

  tMax = Math.max(S.time_to_full_scan_s || 1, ...Object.values(R.tracks).map((tr) => tr.t[tr.t.length - 1]));
  document.getElementById("loading").remove();
  setTime(0);
  setView("iso");
  renderer.setAnimationLoop(tick);
}

// ------------------------------------------------------------------ playback
function setTime(t) {
  tNow = Math.max(0, Math.min(tMax, t));
  pointsMat.uniforms.uTime.value = tNow;
  // crane
  if (crane.tr) {
    const q = interp(crane.tr.t, crane.tr.xyz, tNow);
    crane.bridge.position.x = q[0];
    crane.trolley.position.set(q[0], q[1], 20.6);
    crane.rigid.position.set(q[0], q[1], crane.tr.rigid_z);
    crane.head.position.set(q[0], q[1], q[2]);
    crane.cable.geometry.setFromPoints([new THREE.Vector3(q[0], q[1], 20.1), new THREE.Vector3(q[0], q[1], q[2] + 0.48)]);
    crane.pathDone.geometry.setDrawRange(0, idxAt(crane.tr.t, tNow));
  }
  // Huskies (pose + wheel joint rotation from distance travelled)
  for (const h of huskies) {
    const s = interp(h.tr.t, h.tr.xy_yaw, tNow);
    h.g.position.set(s[0], s[1], 0);
    h.g.rotation.z = lerpAngle(h.tr.t, h.tr.xy_yaw, tNow);
    const ang = interp(h.tr.t, h.tr.dist, tNow) / WHEEL_R;
    for (const w of h.wheels) {
      const sign = w.name.includes("right") ? -1 : 1;
      w.quaternion.copy(w.userData.q0).multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), sign * ang));
    }
    h.pathDone.geometry.setDrawRange(0, idxAt(h.tr.t, tNow));
  }
  // BLK360 FOV glows while the 30 s dome scan runs
  for (const f of blkFovs) f.children.forEach((l) => (l.material.opacity = tNow <= 30 ? 0.8 : 0.15));
  for (const s of collMarkers) s.visible = tNow >= s.userData.t;
  document.getElementById("time").textContent = `t = ${tNow.toFixed(1)} s (${(tNow / 60).toFixed(1)} min)`;
  document.getElementById("scrub").value = Math.round(1000 * tNow / tMax);
  let ev = ""; for (const e of R.events) { if (e.t <= tNow) ev = `t=${e.t.toFixed(0)} s · ${e.msg}`; else break; }
  document.getElementById("event").textContent = ev;
}
let last = performance.now();
function tick(now) {
  const dt = (now - last) / 1000; last = now;
  if (playing) { setTime(tNow + dt * Number(document.getElementById("speed").value)); if (tNow >= tMax) togglePlay(false); }
  if (follow && huskies[0]) { controls.target.copy(huskies[0].g.position); }
  controls.update();
  renderer.render(scene, camera);
}
function togglePlay(v) { playing = v ?? !playing; document.getElementById("play").textContent = playing ? "❚❚ Pause" : "▶ Play"; if (playing && tNow >= tMax) setTime(0); }
let follow = false;
function setView(v) {
  follow = v === "follow";
  const P = { iso: [[-10, -95, 48], [0, 0, 4]], top: [[0, -0.1, 120], [0, 0, 0]], below: [[-6, -18, 1.2], [0, 0, 3.5]], follow: [[-8, -12, 6], [0, 0, 1]] }[v];
  camera.position.set(...P[0]); controls.target.set(...P[1]);
  if (follow && huskies[0]) { const p = huskies[0].g.position; camera.position.set(p.x - 8, p.y - 12, 6); }
}

// ------------------------------------------------------------------ UI
document.getElementById("play").onclick = () => togglePlay();
document.getElementById("end").onclick = () => { togglePlay(false); setTime(tMax); };
document.getElementById("scrub").oninput = (e) => setTime(tMax * e.target.value / 1000);
addEventListener("keydown", (e) => { if (e.code === "Space") { e.preventDefault(); togglePlay(); } });
document.querySelectorAll("[data-view]").forEach((b) => (b.onclick = () => setView(b.dataset.view)));
for (const k of Object.keys(groups)) {
  const el = document.getElementById("lyr-" + k);
  if (el) el.onchange = () => {
    if (k === "fov") scene.traverse((o) => { if (o.userData.isFov) o.visible = el.checked; }), blkFovs.forEach((f) => (f.visible = el.checked));
    else groups[k].visible = el.checked;
  };
}
document.getElementById("colmode").onchange = (e) => {
  const pts = groups.points.children[0]; const ud = pts.geometry.userData;
  pts.geometry.setAttribute("color", new THREE.BufferAttribute(e.target.value === "height" ? ud.colH : ud.col, 3));
};
main().catch((e) => { document.getElementById("loading").textContent = "Could not load run: " + e.message; console.error(e); });
