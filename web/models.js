// Visual models of the real products, built from the links and joints in /urdf/*.urdf
// (dimensions from the manufacturers' datasheets). Joints that move in the run:
//   Husky: 4 wheel joints (continuous), scanner head pan (continuous) on top of the mast
//   Crane head: hoist cable length (prismatic), scanner head pan (continuous)
import * as THREE from 'three';

const mat = (c, o = {}) => new THREE.MeshStandardMaterial(Object.assign({ color: c, roughness: 0.6, metalness: 0.2 }, o));

function faroFocus(color, inverted = false) {
  // FARO Focus Premium: 230 x 183 x 103 mm body, two side housings, rotating mirror in the middle
  const g = new THREE.Group();
  const body = new THREE.Group();
  const grey = mat(0x3b3f46), blue = mat(0x1f63b5);
  const side1 = new THREE.Mesh(new THREE.BoxGeometry(0.103, 0.075, 0.23), grey); side1.position.set(0, 0.054, 0.115);
  const side2 = side1.clone(); side2.position.y = -0.054;
  const base = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.07, 0.04, 24), blue); base.rotation.x = Math.PI / 2; base.position.z = 0.02;
  const mirror = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.04, 0.03, 24), mat(0xcfd8e3, { metalness: 0.9, roughness: 0.1 }));
  mirror.position.z = 0.15; mirror.rotation.z = Math.PI / 2;
  const badge = new THREE.Mesh(new THREE.BoxGeometry(0.105, 0.02, 0.04), mat(color, { emissive: color, emissiveIntensity: 0.6 }));
  badge.position.set(0, 0, 0.21);
  body.add(side1, side2, base, mirror, badge);
  if (inverted) body.rotation.x = Math.PI;
  g.add(body); g.userData.mirror = mirror;
  return g;
}

export function buildHusky(color) {
  // Clearpath Husky UGV: 990 x 670 x 390 mm, 4 x 330 mm wheels, wheelbase 512 mm, track 555 mm
  const root = new THREE.Group();
  const yellow = mat(0xf2c200), black = mat(0x1b1b1b);
  const chassis = new THREE.Mesh(new THREE.BoxGeometry(0.99, 0.43, 0.26), yellow); chassis.position.z = 0.27;
  const top = new THREE.Mesh(new THREE.BoxGeometry(0.80, 0.42, 0.02), black); top.position.z = 0.41;
  const bumperF = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.62, 0.08), black); bumperF.position.set(0.5, 0, 0.2);
  const bumperR = bumperF.clone(); bumperR.position.x = -0.5;
  root.add(chassis, top, bumperF, bumperR);
  const wheels = [];
  for (const [x, y] of [[0.256, 0.2775], [0.256, -0.2775], [-0.256, 0.2775], [-0.256, -0.2775]]) {
    const w = new THREE.Mesh(new THREE.CylinderGeometry(0.165, 0.165, 0.115, 24), black);
    w.position.set(x, y, 0.165); root.add(w); wheels.push(w);
  }
  // scanner mast (aluminium extrusion, 1.4 m) and FARO on a pan joint at 1.8 m
  const mast = new THREE.Mesh(new THREE.BoxGeometry(0.045, 0.045, 1.38), mat(0xb8c0cc, { metalness: 0.7 })); mast.position.z = 0.42 + 0.69;
  const brace = new THREE.Mesh(new THREE.BoxGeometry(0.4, 0.03, 0.03), mat(0xb8c0cc)); brace.position.z = 0.5;
  const head = faroFocus(color); head.position.z = 1.8 - 0.15;
  const ring = new THREE.Mesh(new THREE.TorusGeometry(0.6, 0.02, 8, 48), mat(color, { emissive: color, emissiveIntensity: 0.8 }));
  ring.position.z = 0.02;
  root.add(mast, brace, head, ring);
  return { root, wheels, head };
}

export function buildCraneHead(color) {
  // Stabilised sensor head on four falls: aluminium frame + inverted FARO Focus Premium
  const root = new THREE.Group();
  const alu = mat(0xb8c0cc, { metalness: 0.7 });
  const frame = new THREE.Group();
  for (const [x, y] of [[0.3, 0.3], [0.3, -0.3], [-0.3, 0.3], [-0.3, -0.3]]) {
    const p = new THREE.Mesh(new THREE.BoxGeometry(0.04, 0.04, 0.35), alu); p.position.set(x, y, 0.3); frame.add(p);
  }
  const plate = new THREE.Mesh(new THREE.BoxGeometry(0.7, 0.7, 0.03), alu); plate.position.z = 0.48; frame.add(plate);
  const plate2 = plate.clone(); plate2.position.z = 0.12; frame.add(plate2);
  const head = faroFocus(color, true); head.position.z = 0.1;
  const ring = new THREE.Mesh(new THREE.TorusGeometry(0.55, 0.02, 8, 48), mat(color, { emissive: color, emissiveIntensity: 0.8 })); ring.position.z = 0.5;
  root.add(frame, head, ring);
  // four hoist falls (inverted pyramid), length set each frame
  const cables = [];
  const cmat = new THREE.LineBasicMaterial({ color: 0xdddddd });
  for (const [x, y] of [[0.3, 0.3], [0.3, -0.3], [-0.3, 0.3], [-0.3, -0.3]]) {
    const g = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(x, y, 0.5), new THREE.Vector3(x * 3, y * 3, 2)]);
    const l = new THREE.Line(g, cmat); root.add(l); cables.push({ l, x, y });
  }
  function setCable(len) {
    for (const c of cables) {
      const p = c.l.geometry.attributes.position.array;
      p[3] = c.x * 3; p[4] = c.y * 3; p[5] = 0.5 + Math.max(0.1, len);
      c.l.geometry.attributes.position.needsUpdate = true;
    }
  }
  return { root, head, setCable };
}
