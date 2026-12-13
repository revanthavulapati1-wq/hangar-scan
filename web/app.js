import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { buildHusky, buildCraneHead } from '/web/models.js';

const $ = (id) => document.getElementById(id);
const COL = { amr1: 0x3fa7ff, amr2: 0xff6ad5, crane: 0x57e39b };

// ---------------------------------------------------------------- scene
const view = $('view');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(2, devicePixelRatio));
renderer.localClippingEnabled = true;
view.appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0e0f12);
const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 1000);
camera.up.set(0, 0, 1);
const controls = new OrbitControls(camera, renderer.domElement);
scene.add(new THREE.HemisphereLight(0xffffff, 0x334455, 1.1));
const sun = new THREE.DirectionalLight(0xffffff, 1.2); sun.position.set(30, -40, 60); scene.add(sun);
const grid = new THREE.GridHelper(80, 40, 0x2a2f39, 0x1c2028); grid.rotation.x = Math.PI / 2; scene.add(grid);

function setView(kind) {
  if (kind === 'top') { camera.position.set(0, -0.01, 110); controls.target.set(0, 0, 0); }
  else if (kind === 'below') { camera.position.set(-6, -22, 1.6); controls.target.set(4, 0, 4); }
  else { camera.position.set(-70, -75, 55); controls.target.set(0, 0, 4); }
  controls.update();
}
setView('reset');
$('v_reset').onclick = () => setView('reset'); $('v_top').onclick = () => setView('top'); $('v_below').onclick = () => setView('below');

function resize() {
  const w = view.clientWidth, h = view.clientHeight;
  renderer.setSize(w, h); camera.aspect = w / h; camera.updateProjectionMatrix();
}
addEventListener('resize', resize); resize();

// ---------------------------------------------------------------- hangar (with movable crane)
const roofClip = new THREE.Plane(new THREE.Vector3(0, 0, -1), 23.6);
const hangarMat = new THREE.MeshStandardMaterial({ color: 0x8a93a3, metalness: 0.1, roughness: 0.9, side: THREE.DoubleSide,
  transparent: true, opacity: 0.55, clippingPlanes: [roofClip] });
const craneMat = new THREE.MeshStandardMaterial({ color: 0xd9a400, metalness: 0.3, roughness: 0.6 });
const bridge = new THREE.Group(), trolley = new THREE.Group();
scene.add(bridge); bridge.add(trolley);
const loader = new STLLoader();
loader.load('/assets/hangar.stl', (g) => {
  const p = g.attributes.position.array, keepS = [], keepB = [], keepT = [];
  for (let i = 0; i < p.length; i += 9) {
    const xs = [p[i], p[i + 3], p[i + 6]], ys = [p[i + 1], p[i + 4], p[i + 7]], zs = [p[i + 2], p[i + 5], p[i + 8]];
    const crane = Math.max(...xs.map(x => Math.abs(x + 12))) <= 2.6 && Math.min(...zs) >= 19.0;
    const tro = crane && Math.max(...ys.map(y => Math.abs(y - 6))) <= 2.5;
    const tri = Array.from(p.slice(i, i + 9));
    if (!crane) keepS.push(...tri);
    else if (tro) { for (let k = 0; k < 9; k += 3) keepT.push(tri[k] + 12, tri[k + 1] - 6, tri[k + 2]); }
    else { for (let k = 0; k < 9; k += 3) keepB.push(tri[k] + 12, tri[k + 1], tri[k + 2]); }
  }
  const mk = (arr, mat) => { const gg = new THREE.BufferGeometry(); gg.setAttribute('position', new THREE.Float32BufferAttribute(arr, 3)); gg.computeVertexNormals(); return new THREE.Mesh(gg, mat); };
  scene.add(mk(keepS, hangarMat)); bridge.add(mk(keepB, craneMat)); trolley.add(mk(keepT, craneMat));
  bridge.position.set(-12, 0, 0); trolley.position.set(0, 6, 0);
});
$('L_roof').onchange = (e) => { hangarMat.clippingPlanes = e.target.checked ? [] : [roofClip]; hangarMat.needsUpdate = true; };

// ---------------------------------------------------------------- run state
let RUN = null, objMesh = null, tMax = 0, tNow = 0, playing = false, jobId = null, lastFetch = 0;
const units = {};
const fovGroup = new THREE.Group(); scene.add(fovGroup);
const ptsGroup = new THREE.Group(); scene.add(ptsGroup);
const pathGroup = new THREE.Group(); scene.add(pathGroup);
const colGroup = new THREE.Group(); scene.add(colGroup);
const tgtGroup = new THREE.Group(); scene.add(tgtGroup);
let previewObjs = [];

function ensureUnits() {
  for (const name of ['amr1', 'amr2', 'crane']) {
    if (units[name]) continue;
    const m = name === 'crane' ? buildCraneHead(COL[name]) : buildHusky(COL[name]);
    scene.add(m.root); units[name] = m;
  }
}

function loadObject(url) {
  if (objMesh) { scene.remove(objMesh); objMesh = null; }
  loader.load(url, (g) => {
    g.computeVertexNormals();
    objMesh = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ color: 0xff8a2a, roughness: 0.7, transparent: true, opacity: 0.85 }));
    scene.add(objMesh); objMesh.visible = $('L_obj').checked;
  });
}

function setRun(run) {
  RUN = run; ensureUnits();
  for (const k in RUN.timeline) RUN.timeline[k].sort((a, b) => a.t - b.t);
  RUN.events.sort((a, b) => a.t - b.t);
  tMax = Math.max(0, ...Object.values(RUN.timeline).flat().map(k => k.t), ...RUN.events.map(e => e.t));
  // targets
  if (RUN.targets && tgtGroup.children.length === 0) {
    const g = new THREE.SphereGeometry(0.0725 * 3, 10, 8), m = new THREE.MeshBasicMaterial({ color: 0xf5c518 });
    for (const c of RUN.targets) { const s = new THREE.Mesh(g, m); s.position.set(...c); tgtGroup.add(s); }
  }
  // point previews
  for (const o of previewObjs) ptsGroup.remove(o.obj);
  previewObjs = [];
  for (const pv of RUN.preview || []) {
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(pv.pts.flat(), 3));
    const obj = new THREE.Points(g, new THREE.PointsMaterial({ color: COL[pv.unit], size: 0.05 }));
    ptsGroup.add(obj); previewObjs.push({ t: pv.t, obj });
  }
  // paths (full trajectory, faint)
  pathGroup.clear();
  for (const [name, keys] of Object.entries(RUN.timeline)) {
    const pts = keys.map(k => new THREE.Vector3(k.x, k.y, name === 'crane' ? k.z : 0.05));
    if (pts.length > 1) pathGroup.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts),
      new THREE.LineBasicMaterial({ color: COL[name], transparent: true, opacity: 0.8 })));
  }
  // collisions
  colGroup.clear();
  for (const e of RUN.events.filter(e => e.kind === 'collision')) {
    const s = new THREE.Mesh(new THREE.SphereGeometry(0.5, 16, 12), new THREE.MeshBasicMaterial({ color: 0xff3b3b, transparent: true, opacity: 0.7 }));
    s.position.set(...e.at); s.userData.t = e.t; colGroup.add(s);
  }
  renderLog();
}

function interp(keys, t) {
  if (!keys || !keys.length) return null;
  if (t <= keys[0].t) return keys[0];
  for (let i = 1; i < keys.length; i++) {
    if (keys[i].t >= t) {
      const a = keys[i - 1], b = keys[i], f = (t - a.t) / Math.max(1e-6, b.t - a.t);
      let dy = b.yaw - a.yaw; dy = Math.atan2(Math.sin(dy), Math.cos(dy));
      return { x: a.x + (b.x - a.x) * f, y: a.y + (b.y - a.y) * f, z: a.z + (b.z - a.z) * f, yaw: a.yaw + dy * f };
    }
  }
  return keys[keys.length - 1];
}

function fovWedge(ev, color) {
  // spherical sector shown while the scanner records: az sector x elevation -60..+90 deg (scanner frame)
  const r = 5, g = new THREE.BufferGeometry(), pos = [];
  const a0 = ev.sector[0], a1 = ev.sector[1], na = 24, ne = 10, e0 = -Math.PI / 3, e1 = Math.PI / 2;
  const P = (a, e) => [r * Math.cos(e) * Math.cos(a), r * Math.cos(e) * Math.sin(a), r * Math.sin(e)];
  for (let i = 0; i < na; i++) for (let j = 0; j < ne; j++) {
    const A = a0 + (a1 - a0) * i / na, B = a0 + (a1 - a0) * (i + 1) / na, E = e0 + (e1 - e0) * j / ne, F = e0 + (e1 - e0) * (j + 1) / ne;
    pos.push(...P(A, E), ...P(B, E), ...P(B, F), ...P(A, E), ...P(B, F), ...P(A, F));
  }
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  const m = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.12, side: THREE.DoubleSide, depthWrite: false }));
  const grp = new THREE.Group(); grp.add(m);
  const fan = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(r * 2, 0, 0)]),
    new THREE.LineBasicMaterial({ color }));
  grp.add(fan); grp.userData.fan = fan;
  grp.position.set(...ev.pose);
  grp.rotation.set(ev.inverted ? Math.PI : 0, 0, 0); grp.rotateOnWorldAxis(new THREE.Vector3(0, 0, 1), ev.yaw);
  return grp;
}

function update(t) {
  if (!RUN) return;
  for (const [name, u] of Object.entries(units)) {
    const s = interp(RUN.timeline[name], t);
    if (!s) continue;
    if (name === 'crane') {
      u.root.position.set(s.x, s.y, s.z); u.root.rotation.z = s.yaw; u.setCable(20.0 - s.z);
      bridge.position.x = s.x; trolley.position.y = s.y;
    } else { u.root.position.set(s.x, s.y, 0); u.root.rotation.z = s.yaw; }
  }
  // fields of view of scans in progress
  fovGroup.clear();
  if ($('L_fov').checked) for (const e of RUN.events) {
    if (e.kind === 'scan_start' && e.t <= t && t <= e.t + e.dur) {
      const w = fovWedge(e, COL[e.unit]);
      const f = (t - e.t) / e.dur; w.userData.fan.rotation.z = e.sector[0] + (e.sector[1] - e.sector[0]) * f;
      fovGroup.add(w);
    }
  }
  for (const p of previewObjs) p.obj.visible = $('L_pts').checked && p.t <= t;
  for (const c of colGroup.children) c.visible = c.userData.t <= t;
  pathGroup.visible = $('L_path').checked; tgtGroup.visible = $('L_tgt').checked;
  if (objMesh) objMesh.visible = $('L_obj').checked;
  const h = Math.floor(t / 3600), m = Math.floor(t / 60) % 60, s = Math.floor(t) % 60;
  $('clock').textContent = `${String(h).padStart(2, '0')}:${String(m).padStart(2, '0')}:${String(s).padStart(2, '0')}`;
  $('scrub').value = tMax ? Math.round(1000 * t / tMax) : 0;
}

function renderLog() {
  if (!RUN) return;
  $('log').innerHTML = RUN.events.map(e => {
    const mm = (e.t / 60).toFixed(1).padStart(6);
    return `<div class="${e.kind}">${mm} min  ${e.unit.padEnd(6)} ${e.msg}</div>`;
  }).join('');
}

// ---------------------------------------------------------------- playback
$('play').onclick = () => { playing = !playing; $('play').textContent = playing ? '❚❚' : '▶'; };
$('end').onclick = () => { tNow = tMax; update(tNow); };
$('scrub').oninput = (e) => { tNow = tMax * e.target.value / 1000; update(tNow); };
let last = performance.now();
function loop(now) {
  const dt = (now - last) / 1000; last = now;
  if (playing && RUN) { tNow = Math.min(tMax, tNow + dt * Number($('speed').value)); update(tNow); }
  controls.update(); renderer.render(scene, camera);
  requestAnimationFrame(loop);
}
requestAnimationFrame(loop);

// ---------------------------------------------------------------- jobs
async function poll() {
  if (!jobId) return;
  const st = await (await fetch(`/api/job/${jobId}`)).json();
  const pr = st.progress || {};
  const rows = [['state', st.state + (st.queue_position ? ` (queue #${st.queue_position})` : '')],
    ['sim time', pr.t ? (pr.t / 60).toFixed(1) + ' min' : '–'], ['scans', pr.scans ?? '–'],
    ['planner estimate done', pr.coverage != null ? (100 * pr.coverage).toFixed(1) + ' %' : '–']];
  if (st.report) rows.push(['time to full scan', st.report.time_to_full_scan_min + ' min'], ['points', st.report.n_points.toLocaleString()],
    ['collisions', st.report.collisions.length]);
  if (st.report && st.report.audit_truth) rows.push(['audit: covered ≤3 mm', st.report.audit_truth.cov_3mm.toFixed(1) + ' %'],
    ['audit: covered ≤100 mm', st.report.audit_truth.cov_100mm.toFixed(1) + ' %']);
  $('stats').innerHTML = rows.map(([k, v]) => `<span>${k}</span><b>${v}</b>`).join('');
  if (st.state === 'done') {
    $('dl').innerHTML = `<a href="/api/job/${jobId}/scan.ply"><button class="primary">Download PLY</button></a>
      <a href="/api/job/${jobId}/report" target="_blank"><button>Report</button></a>`;
  }
  const now = Date.now();
  if (st.state === 'running' && now - lastFetch > 6000 || (st.state === 'done' && (!RUN || RUN.partial))) {
    lastFetch = now;
    const r = await fetch(`/api/job/${jobId}/run.json`);
    if (r.ok) setRun(await r.json());
  }
  if (st.state === 'error') $('stats').innerHTML += `<span>error</span><b style="color:#ff5a5a">${st.error}</b>`;
  if (st.state !== 'done' && st.state !== 'error') setTimeout(poll, 2500);
}

$('go').onclick = async () => {
  const f = $('stl').files[0];
  if (!f) { alert('Choose an STL file first.'); return; }
  const mode = document.querySelector('input[name=mode]:checked').value;
  $('go').disabled = true;
  const r = await fetch(`/api/run?mode=${mode}&name=${encodeURIComponent(f.name)}`, { method: 'POST', body: f });
  const j = await r.json(); $('go').disabled = false;
  if (!j.job) { alert(j.error || 'upload failed'); return; }
  jobId = j.job; history.replaceState(null, '', `/?job=${jobId}`);
  const link = `${location.origin}/?job=${jobId}`;
  $('jobinfo').innerHTML = mode === 'background'
    ? `Job <b>${jobId}</b> runs in the background. Keep this link: <a href="${link}">${link}</a>. When it is done the report and the PLY are here: <a href="/api/job/${jobId}/report" target="_blank">report</a>.`
    : `Job <b>${jobId}</b>: live view below. Link: <a href="${link}">${link}</a>`;
  RUN = null; loadObject(URL.createObjectURL(f)); tNow = 0; playing = mode === 'live'; $('play').textContent = playing ? '❚❚' : '▶';
  poll();
};

// open an existing job (?job=...) or the precomputed 787 sample
const qp = new URLSearchParams(location.search);
if (qp.get('job')) { jobId = qp.get('job'); loadObject(`/api/job/${jobId}/object.stl`); poll(); }
else {
  fetch('/api/sample').then(r => r.ok ? r.json() : null).then(j => {
    if (j) { setRun(j); loadObject('/assets/sample_object.stl'); $('jobinfo').textContent = 'Showing the precomputed Boeing 787-10 run. Upload an STL to start a new run.'; }
  });
}
