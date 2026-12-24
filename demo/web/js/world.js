// SPDX-License-Identifier: GPL-3.0-or-later
// Surroundings: Saturn with rings, its moon Hyperion, stars and drifting ice.
import * as THREE from 'three';

const SUN = new THREE.Vector3(0.62, 0.42, 0.36).normalize();
const SATURN = new THREE.Vector3(-84, -62, -205);
const R = 50;
// Saturn is lit more from the side than the desk, so its night half stays dark.
const SUN_FAR = new THREE.Vector3(0.80, 0.36, 0.02).normalize();

const NOISE = /* glsl */`
float h1(float n){ return fract(sin(n)*43758.5453); }
float n1(float x){ float i=floor(x), f=fract(x); f=f*f*(3.-2.*f); return mix(h1(i),h1(i+1.),f); }
float h3(vec3 p){ return fract(sin(dot(p,vec3(127.1,311.7,74.7)))*43758.5453); }
float n3(vec3 p){ vec3 i=floor(p), f=fract(p); f=f*f*(3.-2.*f);
  return mix(mix(mix(h3(i),h3(i+vec3(1,0,0)),f.x),mix(h3(i+vec3(0,1,0)),h3(i+vec3(1,1,0)),f.x),f.y),
             mix(mix(h3(i+vec3(0,0,1)),h3(i+vec3(1,0,1)),f.x),mix(h3(i+vec3(0,1,1)),h3(i+vec3(1,1,1)),f.x),f.y),f.z); }
float ringDensity(float r){            // r in planet radii
  float d = smoothstep(1.24,1.30,r)*(1.-smoothstep(2.26,2.30,r));
  d *= mix(.28,1.,smoothstep(1.50,1.56,r));                       // C ring is faint
  d *= 1.-.93*smoothstep(1.945,1.955,r)*(1.-smoothstep(2.02,2.03,r)); // Cassini division
  d *= 1.-.8*smoothstep(2.205,2.21,r)*(1.-smoothstep(2.222,2.227,r)); // Encke gap
  d *= .52+.30*n1(r*46.)+.18*n1(r*210.);
  return d; }`;

function saturn() {
  const g = new THREE.Group();
  g.position.copy(SATURN);
  g.rotation.set(0.34, 0.2, -0.36);
  const inv = new THREE.Matrix4();
  const u = { sun: { value: new THREE.Vector3() }, time: { value: 0 } };

  const planet = new THREE.Mesh(new THREE.SphereGeometry(1, 128, 96), new THREE.ShaderMaterial({
    uniforms: u,
    vertexShader: `varying vec3 p; varying vec3 vN; varying vec3 vV; void main(){ p=position;
      vec4 mv=modelViewMatrix*vec4(position,1.); vN=normalize(normalMatrix*normal); vV=normalize(-mv.xyz);
      gl_Position=projectionMatrix*mv; }`,
    fragmentShader: `uniform vec3 sun; uniform float time; varying vec3 p; varying vec3 vN; varying vec3 vV; ${NOISE}
      void main(){ vec3 n=normalize(p);
        float a=atan(n.z,n.x);
        float w=n3(vec3(n.x*5.+time*.02,n.y*22.,n.z*5.))*.035+n3(n*14.+vec3(time*.03,0,0))*.012;
        float y=n.y*1.0+w;
        float b=n1(y*15.+3.)*.55+n1(y*41.)*.28+n1(y*120.)*.17;
        vec3 c=mix(vec3(.30,.145,.055),vec3(.80,.50,.22),b);
        c=mix(c,vec3(.90,.66,.36),smoothstep(.16,0.,abs(y-.04))*.7);
        c=mix(c,vec3(.26,.25,.27),smoothstep(.72,.98,abs(n.y))*.6);
        float d=dot(n,sun);
        float lit=smoothstep(-.10,.9,d);
        // shadow of the rings on the cloud tops
        float t=-n.y/sun.y; vec3 hit=n+sun*t; float rr=length(hit.xz);
        if(t>0.) lit*=1.-.82*ringDensity(rr);
        float rim=pow(1.-max(dot(vN,vV),0.),3.);
        vec3 col=c*lit*.95+vec3(1.,.50,.20)*rim*smoothstep(-.2,.6,d)*.5;
        col+=c*vec3(.07,.05,.09)*.5;
        gl_FragColor=vec4(col,1.); }`,
  }));
  planet.scale.set(R, R * 0.91, R);

  const ringGeo = new THREE.RingGeometry(1.2, 2.32, 256, 1);
  ringGeo.rotateX(-Math.PI / 2);
  const ring = new THREE.Mesh(ringGeo, new THREE.ShaderMaterial({
    uniforms: u, side: THREE.DoubleSide, transparent: true, depthWrite: false,
    vertexShader: `varying vec3 p; void main(){ p=position; gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.); }`,
    fragmentShader: `uniform vec3 sun; varying vec3 p; ${NOISE}
      void main(){ float r=length(p.xz); float d=ringDensity(r);
        float along=dot(p,sun); vec3 off=p-sun*along;           // planet shadow on the rings
        float sh=along<0.?smoothstep(.93,1.02,length(off)):1.;
        vec3 c=mix(vec3(.20,.125,.080),vec3(.62,.46,.30),n1(r*30.)*.75+.2);
        float spark=.92+.16*n1(atan(p.z,p.x)*900.+r*60.);
        gl_FragColor=vec4(c*spark*(.04+.96*sh),d*.94); }`,
  }));
  ring.scale.setScalar(R);
  g.add(planet, ring);
  g.updateMatrixWorld();
  u.sun.value.copy(SUN_FAR).transformDirection(inv.copy(g.matrixWorld).invert());
  return g;
}

// Icospheres come without shared vertices: average the normals of equal corners.
function smoothNormals(geo) {
  geo.computeVertexNormals();
  const p = geo.attributes.position, n = geo.attributes.normal, sum = new Map();
  const key = (i) => `${p.getX(i).toFixed(4)},${p.getY(i).toFixed(4)},${p.getZ(i).toFixed(4)}`;
  for (let i = 0; i < p.count; i++) {
    const k = key(i), s = sum.get(k) ?? new THREE.Vector3();
    s.x += n.getX(i); s.y += n.getY(i); s.z += n.getZ(i);
    sum.set(k, s);
  }
  for (const s of sum.values()) s.normalize();
  for (let i = 0; i < p.count; i++) { const s = sum.get(key(i)); n.setXYZ(i, s.x, s.y, s.z); }
}

// The real moon Hyperion is a lumpy, sponge-like rock. Craters are carved into an icosphere.
function hyperion() {
  const geo = new THREE.IcosahedronGeometry(1, 30);
  let seed = 7;
  const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
  const craters = Array.from({ length: 150 }, () => {
    const z = rnd() * 2 - 1, a = rnd() * 6.283, s = Math.sqrt(1 - z * z);
    const big = rnd();
    return { c: new THREE.Vector3(s * Math.cos(a), z, s * Math.sin(a)), r: 0.07 + 0.34 * big ** 5 + 0.09 * rnd() };
  });
  const pos = geo.attributes.position, col = new Float32Array(pos.count * 3), v = new THREE.Vector3();
  for (let i = 0; i < pos.count; i++) {
    v.fromBufferAttribute(pos, i).normalize();
    let h = 0.05 * Math.sin(v.x * 3.1 + 1) + 0.05 * Math.sin(v.y * 4.3) + 0.04 * Math.sin(v.z * 5.1 + v.x * 2);
    let dark = 0, dip = 0;
    for (const k of craters) {
      const d = v.distanceTo(k.c) / k.r;
      if (d < 1.3) {
        const bowl = d < 1 ? -(1 - d * d) : 0;
        dip = Math.min(dip, k.r * 0.46 * bowl);           // deepest crater wins, no spikes
        h += k.r * 0.035 * Math.exp(-(((d - 1) / 0.16) ** 2));
        dark = Math.max(dark, d < 0.6 ? 1 - d / 0.6 : 0);
      }
    }
    v.multiplyScalar(1 + h + dip);
    pos.setXYZ(i, v.x * 1.35, v.y * 0.92, v.z);
    const b = 1 - 0.62 * dark;
    col.set([0.72 * b, 0.56 * b, 0.43 * b], i * 3);
  }
  geo.setAttribute('color', new THREE.BufferAttribute(col, 3));
  smoothNormals(geo);
  const m = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 1, envMapIntensity: 0.15 }));
  m.scale.setScalar(6.2);
  m.position.set(17, -33, -90);
  return m;
}

function stars() {
  const n = 2600, p = new Float32Array(n * 3), s = new Float32Array(n), c = new Float32Array(n * 3);
  const v = new THREE.Vector3(), k = new THREE.Color();
  for (let i = 0; i < n; i++) {
    v.randomDirection().multiplyScalar(620).toArray(p, i * 3);
    s[i] = 1 + 3.2 * Math.random() ** 9 + Math.random() * 0.7;
    k.setHSL(Math.random() < 0.6 ? 0.08 : 0.62, 0.5, 0.72 + Math.random() * 0.25).toArray(c, i * 3);
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(p, 3));
  g.setAttribute('size', new THREE.BufferAttribute(s, 1));
  g.setAttribute('color', new THREE.BufferAttribute(c, 3));
  return new THREE.Points(g, new THREE.ShaderMaterial({
    depthWrite: false, transparent: true,
    vertexShader: `attribute float size; attribute vec3 color; varying vec3 vC; void main(){ vC=color;
      gl_PointSize=size*1.7; gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.); }`,
    fragmentShader: `varying vec3 vC; void main(){ float d=length(gl_PointCoord-.5); gl_FragColor=vec4(vC,smoothstep(.5,.1,d)*.85); }`,
  }));
}

function backdrop() {
  const m = new THREE.Mesh(new THREE.SphereGeometry(700, 32, 24), new THREE.ShaderMaterial({
    side: THREE.BackSide, depthWrite: false,
    vertexShader: `varying vec3 p; void main(){ p=normalize(position); gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.); }`,
    fragmentShader: `varying vec3 p; ${NOISE} void main(){
      float n=n3(p*3.)*.6+n3(p*7.)*.3+n3(p*17.)*.1;
      vec3 c=mix(vec3(.018,.015,.040),vec3(.060,.030,.075),smoothstep(-.5,.6,p.y+n*.5));
      float glow=pow(max(dot(p,normalize(vec3(.62,.42,.36))),0.),3.);
      c+=vec3(.20,.085,.03)*glow*(.6+.6*n);
      c+=vec3(.085,.040,.030)*smoothstep(.45,.85,n)*smoothstep(.6,-.3,abs(p.y));
      c+=(h3(p*900.)-.5)*.006;
      gl_FragColor=vec4(c,1.); }`,
  }));
  m.renderOrder = -1;
  return m;
}

// Ice crumbs that rush past in flight mode and drift otherwise.
function ice() {
  const n = 420, dummy = new THREE.Object3D();
  const mesh = new THREE.InstancedMesh(new THREE.IcosahedronGeometry(0.09, 0),
    new THREE.MeshStandardMaterial({ color: '#f3dfc2', roughness: 0.35, flatShading: true }), n);
  mesh.frustumCulled = false;
  const it = Array.from({ length: n }, () => {
    const a = Math.random() * 6.283, r = 7 + Math.random() ** 0.6 * 38;
    return { x: Math.cos(a) * r, y: Math.sin(a) * r * 0.7, z: -160 + Math.random() * 175,
             s: 0.4 + 2.6 * Math.random() ** 4, w: Math.random() * 2 };
  });
  let speed = 0.5;
  return {
    mesh,
    tick(dt, t, want) {
      speed += (want - speed) * Math.min(1, dt * 2);
      const stretch = 1 + speed * 0.09;
      for (let i = 0; i < n; i++) {
        const o = it[i];
        o.z += speed * dt * (0.7 + o.w * 0.3);
        if (o.z > 16) o.z -= 176;
        dummy.position.set(o.x, o.y, o.z);
        dummy.rotation.set(speed > 8 ? 0 : t * o.w * 0.3, speed > 8 ? 0 : t * 0.2 * o.w, 0);
        dummy.scale.set(o.s, o.s, o.s * stretch);
        dummy.updateMatrix();
        mesh.setMatrixAt(i, dummy.matrix);
      }
      mesh.instanceMatrix.needsUpdate = true;
    },
  };
}

// Small lit room rendered once into an environment map: gives metal something to reflect.
export function makeEnvironment(renderer) {
  const s = new THREE.Scene();
  const box = (color, power, w, h, d, x, y, z) => {
    const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, d),
      new THREE.MeshBasicMaterial({ color: new THREE.Color(color).multiplyScalar(power) }));
    m.position.set(x, y, z);
    s.add(m);
  };
  s.add(new THREE.Mesh(new THREE.SphereGeometry(30, 16, 12),
    new THREE.MeshBasicMaterial({ color: '#3a3346', side: THREE.BackSide })));
  box('#ffe0b8', 15, 9, 5, 0.3, 11, 11, 7);
  box('#fff1dc', 7, 14, 0.3, 5, -2, 15, 0);
  box('#7f8cff', 3.2, 0.3, 9, 16, -15, 3, 2);
  box('#ffeed8', 2.6, 30, 18, 0.3, 0, 11, -17);
  box('#b8aca0', 0.9, 30, 0.3, 30, 0, -9, 0);
  const pm = new THREE.PMREMGenerator(renderer);
  const tex = pm.fromScene(s, 0.03).texture;
  pm.dispose();
  return tex;
}

// The procedural planet is far too heavy to shade every frame on integrated graphics.
function paintSky(renderer) {
  const s = new THREE.Scene();
  s.add(backdrop(), saturn());
  const rt = new THREE.WebGLCubeRenderTarget(1536, { type: THREE.HalfFloatType });
  const tone = renderer.toneMapping;
  renderer.toneMapping = THREE.NoToneMapping;
  new THREE.CubeCamera(1, 1500, rt).update(renderer, s);
  renderer.toneMapping = tone;
  s.traverse((o) => { o.geometry?.dispose(); o.material?.dispose(); });
  return rt.texture;
}

export function makeWorld(scene, renderer) {
  scene.background = paintSky(renderer);
  const moon = hyperion(), dust = ice(), sky = new THREE.Group();
  sky.add(stars(), moon);
  scene.add(sky, dust.mesh);
  const sun = new THREE.DirectionalLight('#ffe2bd', 2.9);
  sun.position.copy(SUN).multiplyScalar(30);
  sun.castShadow = true;
  sun.shadow.mapSize.set(1024, 1024);
  Object.assign(sun.shadow.camera, { left: -9, right: 9, top: 9, bottom: -9, near: 5, far: 60 });
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.03;
  const back = new THREE.DirectionalLight('#8f86ff', 0.45);
  back.position.set(-10, -3, -8);
  scene.add(sun, back, new THREE.AmbientLight('#4a3f66', 0.5));
  return {
    sky,
    tick(dt, t, speed, cam) {
      sky.position.copy(cam);                         // infinitely far: no parallax
      moon.rotation.set(t * 0.031, t * 0.052, t * 0.017);
      dust.tick(dt, t, speed);
    },
  };
}
