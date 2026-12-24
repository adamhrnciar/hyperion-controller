// SPDX-License-Identifier: GPL-3.0-or-later
// The hardware on the desk: the real PCB (exported from KiCad), battery holder, motor and wires.
// Scene scale: 1 unit = 10 mm.
import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

const V = (x, y, z) => new THREE.Vector3(x, y, z);
const damp = THREE.MathUtils.damp;
// KiCad board coordinates (mm) to the board's local frame
const kx = (x) => (x - 117) / 10, kz = (y) => (y - 114) / 10;
const TOP = 0.08;

// Parts with a story. ref = main part, more = neighbours that move along in the exploded view.
export const PARTS = [
  { ref: 'U1', at: [126.4, 111], lift: 3.1, more: ['C13', 'C14', 'C15', 'C16', 'C17', 'C18', 'C19', 'C20', 'C21', 'C25', 'C26', 'C27', 'C24', 'L1', 'C22', 'C23'] },
  { ref: 'U6', at: [131.85, 121.45], lift: 2.3, more: ['C33', 'C34', 'C35'] },
  { ref: 'U3', at: [115.1, 121.5], lift: 2.6, more: ['C31', 'C32', 'R14'] },
  { ref: 'U2', at: [107.6, 121.5], lift: 1.5, more: ['C30', 'C1', 'C2', 'R13'] },
  { ref: 'L2', at: [108.5, 113.9], lift: 2.5, more: ['U4', 'C3', 'C4', 'C5', 'C6', 'C7', 'C9', 'R2', 'R3'] },
  { ref: 'Y1', at: [124.7, 120.4], lift: 1.7, more: ['C28', 'C29', 'R8'] },
  { ref: 'Q1', at: [106, 102], lift: 0.8, more: ['D1', 'D2', 'R1'] },
  { ref: 'D5', at: [130.65, 127], lift: 1.2, more: ['R12'] },
];

function label(lines, w = 256, h = 256, fg = '#b9b4ab', size = 40) {
  const c = document.createElement('canvas');
  c.width = w; c.height = h;
  const g = c.getContext('2d');
  g.fillStyle = '#141416'; g.fillRect(0, 0, w, h);
  g.fillStyle = fg; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.font = `600 ${size}px Sora, sans-serif`;
  lines.forEach((l, i) => g.fillText(l, w / 2, h / 2 + (i - (lines.length - 1) / 2) * size * 1.25));
  g.beginPath(); g.arc(w * 0.13, h * 0.13, w * 0.035, 0, 7); g.fill();
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 8;
  return t;
}

// Bodies missing from the KiCad model library.
function chip(w, d, h, lines, size) {
  const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), new THREE.MeshStandardMaterial({ color: '#17171a', roughness: 0.55 }));
  m.position.y = h / 2;
  m.castShadow = true;
  const top = new THREE.Mesh(new THREE.PlaneGeometry(w, d), new THREE.MeshStandardMaterial({ map: label(lines, 256, 256, '#b9b4ab', size), roughness: 0.5 }));
  top.rotation.x = -Math.PI / 2;
  top.position.y = h / 2 + 0.002;
  m.add(top);
  const g = new THREE.Group();
  g.add(m);
  return g;
}

function glowSprite(color) {
  const c = document.createElement('canvas');
  c.width = c.height = 128;
  const g = c.getContext('2d'), r = g.createRadialGradient(64, 64, 0, 64, 64, 64);
  r.addColorStop(0, 'rgba(255,255,255,1)'); r.addColorStop(0.18, 'rgba(255,255,255,.55)'); r.addColorStop(1, 'rgba(255,255,255,0)');
  g.fillStyle = r; g.fillRect(0, 0, 128, 128);
  return new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), color: new THREE.Color(color).multiplyScalar(2.2),
    blending: THREE.AdditiveBlending, depthWrite: false, transparent: true, opacity: 0 }));
}

// --- wire that bends live between two moving ends --------------------------------------------
class Wire {
  constructor(color, r = 0.065, glow = '#ffb066') {
    this.r = r; this.N = 40; this.K = 8;
    const n = (this.N + 1) * (this.K + 1);
    const geo = this.geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(n * 3), 3));
    geo.setAttribute('normal', new THREE.BufferAttribute(new Float32Array(n * 3), 3));
    const uv = new Float32Array(n * 2), idx = [];
    for (let i = 0; i <= this.N; i++) for (let k = 0; k <= this.K; k++) {
      const a = i * (this.K + 1) + k;
      uv[a * 2] = i / this.N; uv[a * 2 + 1] = k / this.K;
      if (i < this.N && k < this.K) idx.push(a, a + 1, a + this.K + 1, a + 1, a + this.K + 2, a + this.K + 1);
    }
    geo.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
    geo.setIndex(idx);
    this.u = { phase: { value: 0 }, power: { value: 0 }, tint: { value: new THREE.Color(glow) } };
    const mat = new THREE.MeshStandardMaterial({ color, roughness: 0.42, side: THREE.DoubleSide });
    mat.defines = { USE_UV: '' };
    mat.onBeforeCompile = (s) => {
      Object.assign(s.uniforms, this.u);
      s.fragmentShader = 'uniform float phase, power; uniform vec3 tint;\n' + s.fragmentShader.replace(
        '#include <emissivemap_fragment>',
        `#include <emissivemap_fragment>
         float f = .5 + .5 * cos((vUv.x * 5. - phase) * 6.2832); totalEmissiveRadiance += tint * power * pow(f, 9.) * 2.6;`);
    };
    this.mesh = new THREE.Mesh(geo, mat);
    this.mesh.frustumCulled = false;
    this.mesh.castShadow = true;
    this.p = [V(), V(), V(), V()];
    this.curve = new THREE.CubicBezierCurve3(...this.p);
    this.a = V(); this.t = V(); this.n = V(); this.b = V(); this.o = V();
  }
  // ends with outward directions da, db (unit); slack = how far the wire bulges out
  set(a, da, b, db, slack, sag = 0) {
    this.p[0].copy(a);
    this.p[1].copy(a).addScaledVector(da, slack); this.p[1].y -= sag;
    this.p[2].copy(b).addScaledVector(db, slack); this.p[2].y -= sag;
    this.p[3].copy(b);
    const P = this.geo.attributes.position, Nn = this.geo.attributes.normal;
    this.n.set(0.31, 0.9, 0.29);
    let v = 0;
    for (let i = 0; i <= this.N; i++) {
      this.curve.getPoint(i / this.N, this.a);
      this.curve.getTangent(i / this.N, this.t);
      this.b.crossVectors(this.t, this.n).normalize();      // carry the frame along the curve
      this.n.crossVectors(this.b, this.t).normalize();
      for (let k = 0; k <= this.K; k++, v++) {
        const w = k / this.K * 6.28319;
        this.o.copy(this.n).multiplyScalar(Math.cos(w)).addScaledVector(this.b, Math.sin(w));
        Nn.setXYZ(v, this.o.x, this.o.y, this.o.z);
        P.setXYZ(v, this.a.x + this.o.x * this.r, this.a.y + this.o.y * this.r, this.a.z + this.o.z * this.r);
      }
    }
    P.needsUpdate = Nn.needsUpdate = true;
  }
  flow(dt, current, dir = 1) {
    this.u.phase.value += dt * dir * (0.25 + Math.min(1.5, current / 300) * 1.6);
    this.u.power.value = damp(this.u.power.value, Math.min(1, current / 160), 6, dt);
  }
}

// --- motor --------------------------------------------------------------------------------------
function makeMotor() {
  const g = new THREE.Group();
  const steel = new THREE.MeshStandardMaterial({ color: '#c9c6c0', metalness: 1, roughness: 0.24 });
  const brass = new THREE.MeshStandardMaterial({ color: '#d9a648', metalness: 1, roughness: 0.3 });
  const plastic = new THREE.MeshStandardMaterial({ color: '#f2efe8', roughness: 0.45 });
  // Flat-sided can, axis along +z (shaft side)
  const can = new THREE.Shape();
  const rr = 1.0, fl = 0.75, a0 = Math.asin(fl / rr);
  can.absarc(0, 0, rr, -a0, a0, false);
  can.absarc(0, 0, rr, Math.PI - a0, Math.PI + a0, false);
  can.closePath();
  const ext = (depth, bevel) => new THREE.ExtrudeGeometry(can, { depth, bevelEnabled: true, bevelSize: bevel, bevelThickness: bevel, bevelSegments: 4, curveSegments: 40 });
  const body = new THREE.Mesh(ext(1.9, 0.07), steel); body.position.z = -1.0;
  const cap = new THREE.Mesh(ext(0.36, 0.05), plastic); cap.position.z = -1.52; cap.scale.set(0.97, 0.97, 1);
  const cyl = (r1, r2, h, z, m, s = 40) => { const c = new THREE.Mesh(new THREE.CylinderGeometry(r1, r2, h, s), m); c.rotation.x = Math.PI / 2; c.position.z = z; return c; };
  const boss = cyl(0.3, 0.34, 0.2, 1.05, brass), tail = cyl(0.26, 0.26, 0.16, -1.62, brass);
  const band = new THREE.Mesh(new THREE.ExtrudeGeometry(can, { depth: 0.5, bevelEnabled: false, curveSegments: 40 }),
    new THREE.MeshStandardMaterial({ color: '#fb6d00', roughness: 0.35 }));
  band.scale.set(1.078, 1.105, 1); band.position.z = -0.55;
  g.add(body, cap, boss, tail, band);

  const rotor = new THREE.Group();
  rotor.position.z = 1.55;
  rotor.add(cyl(0.09, 0.09, 1.1, -0.25, steel, 16), cyl(0.05, 0.27, 0.42, 0.24, plastic), cyl(0.27, 0.27, 0.24, -0.08, plastic));
  // Twisted blades
  const blade = new THREE.PlaneGeometry(1.75, 0.62, 18, 6);
  const P = blade.attributes.position;
  for (let i = 0; i < P.count; i++) {
    const x = P.getX(i) + 0.875, y = P.getY(i), k = x / 1.75;
    const wdt = 0.55 + 0.75 * Math.sin(Math.min(1, k * 1.12) * 2.5), tw = 0.95 - 0.62 * k;
    const yy = y * wdt * (k > 0.93 ? 0.8 : 1);
    P.setXYZ(i, x + 0.16, yy * Math.cos(tw), yy * Math.sin(tw) + 0.05 * Math.sin(k * 3));
  }
  blade.computeVertexNormals();
  const bladeMat = ['#fb6d00', '#fbe8cf', '#fbe8cf'].map((c) => new THREE.MeshStandardMaterial({ color: c, roughness: 0.32, side: THREE.DoubleSide, transparent: true }));
  for (let i = 0; i < 3; i++) {
    const h = new THREE.Group();
    const m = new THREE.Mesh(blade, bladeMat[i]);
    m.castShadow = true;
    h.rotation.z = i * 2.0944;
    h.add(m); rotor.add(h);
  }
  g.add(rotor);
  // Blur disc shown when the propeller is too fast to follow
  const disc = new THREE.Mesh(new THREE.CircleGeometry(1.95, 64), new THREE.ShaderMaterial({
    transparent: true, depthWrite: false, side: THREE.DoubleSide, uniforms: { k: { value: 0 }, a: { value: 0 } },
    vertexShader: 'varying vec2 u; void main(){u=uv*2.-1.;gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);}',
    fragmentShader: `varying vec2 u; uniform float k,a; void main(){ float r=length(u); float t=atan(u.y,u.x)+a;
      float s=pow(.5+.5*cos(t*3.+r*2.),3.); vec3 c=mix(vec3(1.,.80,.55),vec3(1.,.36,.02),smoothstep(.55,1.,r));
      gl_FragColor=vec4(c*(.55+.9*s),k*(.14+.30*s)*smoothstep(1.,.96,r)*smoothstep(.1,.2,r)); }`,
  }));
  disc.position.z = 1.58;
  g.add(disc);
  g.traverse((o) => { if (o.isMesh && o !== disc) { o.castShadow = true; o.receiveShadow = true; } });
  const term = [V(-0.42, 0.62, -1.62), V(0.42, 0.62, -1.62)];
  for (const t of term) {
    const lug = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.05, 0.32), brass);
    lug.position.copy(t); g.add(lug);
  }
  let speed = 0, ang = 0;
  return {
    group: g, term, termDir: V(0, 0.35, -1).normalize(), get speed() { return speed; },
    // duty -1..1. There is no speed sensor: the spin shown follows the applied power.
    tick(dt, duty) {
      speed = damp(speed, duty, 3.2, dt);
      if (Math.abs(speed) < 0.002) speed = 0;
      const w = speed * 34;
      ang += Math.sign(w) * Math.min(Math.abs(w), 21) * dt;
      rotor.rotation.z = -ang;
      const blur = THREE.MathUtils.smoothstep(Math.abs(speed), 0.2, 0.5);
      disc.material.uniforms.k.value = blur;
      disc.material.uniforms.a.value += dt * speed * 5;
      for (const m of bladeMat) m.opacity = 1 - 0.95 * blur;
      return w;
    },
  };
}

// --- battery holder: 4x AA ------------------------------------------------------------------------
function makeBattery() {
  const g = new THREE.Group();
  const black = new THREE.MeshStandardMaterial({ color: '#1c1b20', roughness: 0.6 });
  const box = (w, h, d, x, y, z) => { const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), black); m.position.set(x, y, z); g.add(m); };
  box(6.2, 0.16, 5.9, 0, -0.78, 0);
  for (const x of [-3.05, 3.05]) box(0.14, 0.95, 5.9, x, -0.35, 0);
  for (const z of [-2.88, 2.88]) box(6.2, 1.25, 0.16, 0, -0.2, z);
  const c = document.createElement('canvas');
  c.width = 1024; c.height = 512;
  const x = c.getContext('2d');
  x.fillStyle = '#26232e'; x.fillRect(0, 0, 1024, 512);
  x.fillStyle = '#fb6d00'; x.fillRect(720, 0, 304, 512);
  x.fillStyle = '#fbe8cf'; x.fillRect(700, 0, 20, 512);
  x.font = '800 150px Sora, sans-serif'; x.textBaseline = 'middle';
  for (const y of [128, 384]) {
    x.fillStyle = '#fbe8cf'; x.fillText('AA', 90, y);
    x.font = '600 74px Sora, sans-serif'; x.fillText('1,5 V', 380, y);
    x.fillStyle = '#26232e'; x.font = '800 170px Sora, sans-serif'; x.fillText('+', 830, y);
    x.font = '800 150px Sora, sans-serif';
  }
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace; tex.rotation = Math.PI / 2; tex.center.set(0.5, 0.5); tex.anisotropy = 8;
  const wrap = new THREE.MeshStandardMaterial({ map: tex, metalness: 0.35, roughness: 0.3 });
  const tin = new THREE.MeshStandardMaterial({ color: '#d8d3c8', metalness: 1, roughness: 0.28 });
  for (let i = 0; i < 4; i++) {
    const cell = new THREE.Group();
    const b = new THREE.Mesh(new THREE.CylinderGeometry(0.7, 0.7, 4.9, 40, 1), [wrap, tin, tin]);
    b.rotation.y = 1.9;
    const nub = new THREE.Mesh(new THREE.CylinderGeometry(0.26, 0.26, 0.2, 24), tin);
    nub.position.y = 2.53;
    cell.add(b, nub);
    cell.rotation.x = i % 2 ? Math.PI / 2 : -Math.PI / 2;
    if (i % 2) b.rotation.y += Math.PI;
    cell.position.set(-2.22 + i * 1.48, 0, 0);
    g.add(cell);
  }
  g.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
  return { group: g, out: [V(3.05, -0.1, 2.3), V(3.05, -0.1, 1.9)], dir: V(1, 0, 0) };
}

// --- everything together ------------------------------------------------------------------------
export async function makeRig(scene, onProgress) {
  const gltf = await new GLTFLoader().loadAsync('assets/board.glb', onProgress);
  const board = new THREE.Group();                 // follows the IMU
  const pcb = gltf.scene;

  const gold = new THREE.MeshStandardMaterial({ color: '#ffcf5e', metalness: 0.8, roughness: 0.3, emissive: '#8a5a08', emissiveIntensity: 0.45 });
  const copper = new THREE.MeshStandardMaterial({ color: '#c98b45', metalness: 1, roughness: 0.38 });
  const mask = new THREE.MeshStandardMaterial({ color: '#0b5a38', roughness: 0.34, transparent: true, opacity: 0.86 });
  const silk = new THREE.MeshStandardMaterial({ color: '#f6f2e9', roughness: 0.8 });
  const core = new THREE.MeshStandardMaterial({ color: '#6d6a3a', roughness: 0.8 });
  const byName = { mat_12: gold, mat_13: copper, mat_14: silk, mat_15: silk, mat_16: mask, mat_17: mask, mat_18: core };
  const tin = new Set(['mat_0', 'mat_2', 'mat_5', 'mat_9', 'mat_10']);

  // Bodies missing from the export, and how high every part flies in the exploded view.
  const extra = {
    U1: chip(0.7, 0.7, 0.09, ['RP2354A', '30 GPIO'], 38),
    U2: chip(0.2, 0.2, 0.075, ['8231A'], 60),
    U3: chip(0.2, 0.2, 0.075, ['8231A'], 60),
    Q1: chip(0.33, 0.33, 0.1, ['7403'], 64),
  };
  const lifts = [], liftOf = new Map();
  for (const p of PARTS) {
    if (extra[p.ref]) {
      extra[p.ref].position.set(kx(p.at[0]), TOP, kz(p.at[1]));
      board.add(extra[p.ref]);
      lifts.push({ obj: extra[p.ref], k: p.lift });
    }
    [p.ref, ...p.more].forEach((n, i) => liftOf.set(n, p.lift * (i ? 0.62 + 0.05 * (i % 4) : 1)));
  }

  // The export has about 200 small meshes. Merge them by material: a handful of draw calls,
  // with the lift stored per vertex and applied in the vertex shader.
  const uLift = { value: 0 }, groups = new Map();
  pcb.updateMatrixWorld(true);
  pcb.traverse((o) => {
    if (!o.isMesh) return;
    let mat = byName[o.material.name], key = mat?.uuid;
    if (!mat) {
      mat = o.material;
      const metal = tin.has(mat.name);
      mat.metalness = metal ? 0.9 : 0;
      mat.roughness = metal ? 0.3 : 0.5;
      key = mat.color.getHexString() + metal;
    }
    let k = 0;
    for (let a = o; a; a = a.parent) if (liftOf.has(a.name)) { k = liftOf.get(a.name); break; }
    const g = new THREE.BufferGeometry(), src = o.geometry;
    g.setAttribute('position', src.attributes.position.clone());
    g.setAttribute('normal', src.attributes.normal.clone());
    g.setIndex(src.index);
    g.applyMatrix4(o.matrixWorld);
    g.setAttribute('aLift', new THREE.BufferAttribute(new Float32Array(g.attributes.position.count).fill(k), 1));
    if (!groups.has(key)) groups.set(key, { mat, list: [] });
    groups.get(key).list.push(g);
  });
  const liftShader = (s) => {
    s.uniforms.uLift = uLift;
    s.vertexShader = 'attribute float aLift; uniform float uLift;\n' + s.vertexShader.replace(
      '#include <begin_vertex>', '#include <begin_vertex>\n transformed.y += aLift * uLift * .01;');
  };
  const depth = new THREE.MeshDepthMaterial({ depthPacking: THREE.RGBADepthPacking });
  depth.onBeforeCompile = liftShader;
  const merged = new THREE.Group();
  merged.scale.setScalar(100);
  merged.position.set(-11.7, -0.08, -11.4);
  for (const { mat, list } of groups.values()) {
    mat.onBeforeCompile = liftShader;
    const m = new THREE.Mesh(mergeGeometries(list), mat);
    m.frustumCulled = false;
    m.receiveShadow = true;
    m.castShadow = ![mask, silk, copper, gold].includes(mat);
    m.customDepthMaterial = depth;
    merged.add(m);
  }
  board.add(merged);

  const led = glowSprite('#3dff7a'), pwr = glowSprite('#ff3a24');
  led.scale.setScalar(0.95); pwr.scale.setScalar(0.4);
  board.add(led, pwr);
  scene.add(board);

  const motor = makeMotor(), battery = makeBattery();
  scene.add(motor.group, battery.group);

  const wires = {
    plus: new Wire('#d3261c'), minus: new Wire('#1a191d'),
    ma: new Wire('#e8731a'), mb: new Wire('#2f6fd0'),
    usb: new Wire('#26232c', 0.17, '#58c7ff'),
  };
  for (const w of Object.values(wires)) scene.add(w.mesh);

  const pads = {
    plus: V(kx(102), TOP, kz(102)), minus: V(kx(102), TOP, kz(105.8)),
    m: [[V(kx(105.7), TOP, kz(126.2)), V(kx(108.9), TOP, kz(126.2))], [V(kx(113.1), TOP, kz(126.2)), V(kx(116.3), TOP, kz(126.2))]],
    usb: V(kx(121.3), -0.1, kz(101.3)),
  };
  const dirs = { bat: V(-0.72, 0.7, 0).normalize(), m: V(0, 0.6, 0.8).normalize(), usb: V(0, -0.55, -0.85).normalize() };

  // Where the motor and battery float: beside the board, or bolted on as a small space ship.
  const pose = {
    desk: { m: V(3.3, -2.1, 2.1), mq: new THREE.Quaternion().setFromEuler(new THREE.Euler(-0.12, 0.62, 0.05)),
            b: V(-5.5, -3.0, -2.2), bq: new THREE.Quaternion().setFromEuler(new THREE.Euler(0.26, 0.5, 0.05)) },
    ship: { m: V(0, -0.5, 2.55), mq: new THREE.Quaternion(),
            b: V(0, -0.72, -0.1), bq: new THREE.Quaternion() },
  };
  let ship = 0, explode = 0, motorIdx = 1, spin = 0;
  const A = V(), B = V(), Da = V(), Db = V(), q1 = new THREE.Quaternion(), tmp = V();
  const world = (o, p, out) => out.copy(p).applyQuaternion(o.quaternion).multiply(o.scale).add(o.position);
  const dir = (o, d, out) => out.copy(d).applyQuaternion(o.quaternion);

  const rig = {
    board, motor, battery, wires,
    shipMode: false, exploded: false,
    set motorIndex(i) { motorIdx = i; },
    get explode() { return explode; },
    partPoint(p, out) {                             // world position of a part
      return world(board, tmp.set(kx(p.at[0]), TOP + 0.12 + p.lift * explode * 0.62, kz(p.at[1])), out);
    },
    tick(dt, t, tm) {
      ship = damp(ship, rig.shipMode ? 1 : 0, 3.4, dt);
      explode = damp(explode, rig.exploded ? 1 : 0, 3.6, dt);
      const e = explode * 0.62;
      uLift.value = e;
      for (const l of lifts) l.obj.position.y = TOP + e * l.k;
      led.position.set(kx(130.65), TOP + 0.12 + e * 1.2, kz(127));
      pwr.position.set(kx(120.15), TOP + 0.12, kz(121.8));
      led.material.opacity = damp(led.material.opacity, tm.flags & 64 ? 1 : 0, 26, dt);
      pwr.material.opacity = 0.55;

      // motor and battery
      const bob = (1 - ship) * 0.16;
      A.copy(pose.ship.m).applyQuaternion(board.quaternion).add(board.position);
      motor.group.position.copy(pose.desk.m).lerp(A, ship);
      motor.group.position.y += Math.sin(t * 0.9 + 1) * bob;
      q1.copy(board.quaternion).multiply(pose.ship.mq);
      motor.group.quaternion.copy(pose.desk.mq).slerp(q1, ship);
      A.copy(pose.ship.b).applyQuaternion(board.quaternion).add(board.position);
      battery.group.position.copy(pose.desk.b).lerp(A, ship);
      battery.group.position.y += Math.sin(t * 0.7) * bob;
      q1.copy(board.quaternion).multiply(pose.ship.bq);
      battery.group.quaternion.copy(pose.desk.bq).slerp(q1, ship);
      battery.group.scale.setScalar(0.8 - 0.36 * ship);
      motor.group.scale.setScalar(0.85 - 0.33 * ship);
      const duty = (motorIdx ? tm.db : tm.da) / 1000, mA = motorIdx ? tm.ib : tm.ia;
      spin = motor.tick(dt, duty);
      if (tm.flags & 16) motor.group.position.x += Math.sin(t * 190) * 0.012;   // singing

      // wires
      const slack = 2.3 - ship * 1.5;
      for (const [w, pad, out] of [['plus', pads.plus, 0], ['minus', pads.minus, 1]]) {
        wires[w].set(world(board, pad, A), dir(board, dirs.bat, Da), world(battery.group, battery.out[out], B), dir(battery.group, battery.dir, Db), slack * 0.8, 0.5 * (1 - ship));
        wires[w].flow(dt, 25 + tm.ia + tm.ib, w === 'plus' ? -1 : 1);
      }
      for (let i = 0; i < 2; i++) {
        const w = i ? wires.mb : wires.ma;
        w.set(world(board, pads.m[motorIdx][i], A), dir(board, dirs.m, Da), world(motor.group, motor.term[i], B), dir(motor.group, motor.termDir, Db), slack * 0.75, 0.3 * (1 - ship));
        w.flow(dt, mA, (duty >= 0) === (i === 0) ? 1 : -1);
      }
      // USB cable leaves towards the lower right; in flight the ship is unplugged on screen
      B.set(24, -30, -22);
      wires.usb.mesh.visible = ship < 0.5;
      if (ship < 0.5) {
        wires.usb.set(world(board, pads.usb, A), dir(board, dirs.usb, Da), B, Db.set(-0.7, 0.7, 0).normalize(), 7);
        wires.usb.flow(dt, rig.usbLive ? 230 : 0, -1);
      }
      return spin;
    },
  };
  return rig;
}
