// SPDX-License-Identifier: GPL-3.0-or-later
// Flight: tilt the real board to steer through the gates.
import * as THREE from 'three';

const LENGTH = 45;              // seconds
const BOUND = { x: 8, y: 4.4 };

export function makeGame(scene) {
  const group = new THREE.Group();
  scene.add(group);
  const geo = new THREE.TorusGeometry(1, 0.045, 12, 72);
  const gates = Array.from({ length: 9 }, () => {
    const mat = new THREE.MeshBasicMaterial({ transparent: true });
    const m = new THREE.Mesh(geo, mat);
    const halo = new THREE.Mesh(new THREE.TorusGeometry(1.13, 0.012, 6, 72), mat);
    m.add(halo);
    m.visible = false;
    group.add(m);
    return { m, mat, live: false, fade: 0 };
  });
  const SPARKS = 160;
  const sp = { pos: new Float32Array(SPARKS * 3).fill(999), vel: new Float32Array(SPARKS * 3), life: new Float32Array(SPARKS), i: 0 };
  const sg = new THREE.BufferGeometry();
  sg.setAttribute('position', new THREE.BufferAttribute(sp.pos, 3));
  const sparks = new THREE.Points(sg, new THREE.PointsMaterial({ color: new THREE.Color('#ffb35c').multiplyScalar(2.4), size: 0.13, transparent: true, blending: THREE.AdditiveBlending, depthWrite: false }));
  sparks.frustumCulled = false;
  scene.add(sparks);

  const ORANGE = new THREE.Color('#fb6d00').multiplyScalar(2.6), GOOD = new THREE.Color('#ffe9c4').multiplyScalar(3), MISS = new THREE.Color('#5a4d78');
  const g = {
    running: false, score: 0, combo: 0, best: 0, hits: 0, left: LENGTH, speed: 0, boost: 0,
    x: 0, y: 0, vx: 0, vy: 0, neutral: [0, 0], onGate: null, onEnd: null,
  };
  let next = 0, lane = [0, 0];

  function burst(x, y, r) {
    for (let k = 0; k < 40; k++) {
      const i = sp.i = (sp.i + 1) % SPARKS, a = Math.random() * 6.283;
      sp.pos.set([x + Math.cos(a) * r, y + Math.sin(a) * r, 0], i * 3);
      sp.vel.set([Math.cos(a) * (2 + Math.random() * 5), Math.sin(a) * (2 + Math.random() * 5), 8 + Math.random() * 14], i * 3);
      sp.life[i] = 0.7;
    }
  }

  g.start = (up) => {
    Object.assign(g, { running: true, score: 0, combo: 0, hits: 0, left: LENGTH, speed: 34, boost: 0, x: 0, y: 0, vx: 0, vy: 0 });
    g.neutral = [up[0], up[1]];             // however the board is held now is "straight ahead"
    gates.forEach((k) => { k.live = false; k.m.visible = false; });
    next = 0.2; lane = [0, 0];
  };
  g.stop = () => { g.running = false; gates.forEach((k) => { k.live = false; }); };

  // up = world up in the board frame. Returns the steering input for drawing the ship.
  g.tick = (dt, up) => {
    const sx = THREE.MathUtils.clamp(-(up[0] - g.neutral[0]) * 1.9, -1, 1);   // right edge down: right
    const sy = THREE.MathUtils.clamp((up[1] - g.neutral[1]) * 1.9, -1, 1);    // far edge down: dive
    if (g.running) {
      g.left -= dt;
      const p = 1 - g.left / LENGTH;
      g.boost = Math.max(0, g.boost - dt * 1.6);
      g.speed = 34 + 34 * p + g.boost * 16;
      g.vx = THREE.MathUtils.damp(g.vx, sx * 13, 5, dt);
      g.vy = THREE.MathUtils.damp(g.vy, sy * 10, 5, dt);
      g.x = THREE.MathUtils.clamp(g.x + g.vx * dt, -BOUND.x, BOUND.x);
      g.y = THREE.MathUtils.clamp(g.y + g.vy * dt, -BOUND.y, BOUND.y);
      next -= dt;
      const free = gates.find((k) => !k.live && k.fade <= 0);
      if (next <= 0 && free && g.left > 2.2) {
        next = 1.5 - 0.55 * p;
        const reach = 3.2 + 3.4 * p;
        lane = [THREE.MathUtils.clamp(lane[0] + (Math.random() * 2 - 1) * reach, -6.4, 6.4),
                THREE.MathUtils.clamp(lane[1] + (Math.random() * 2 - 1) * reach * 0.7, -3.4, 3.4)];
        const r = 3.0 - 0.8 * p;
        free.m.position.set(lane[0], lane[1], -130);
        free.m.scale.setScalar(r);
        free.r = r; free.live = true; free.fade = 1;
        free.mat.color.copy(ORANGE); free.m.visible = true;
      }
      if (g.left <= 0) {
        g.stop();
        const record = g.score > g.best;
        g.best = Math.max(g.best, g.score);
        g.onEnd?.(record);
      }
    } else {
      g.x = THREE.MathUtils.damp(g.x, 0, 2.5, dt);
      g.y = THREE.MathUtils.damp(g.y, 0, 2.5, dt);
      g.speed = THREE.MathUtils.damp(g.speed, 9, 1.5, dt);
    }
    for (const k of gates) {
      if (!k.m.visible) continue;
      const z0 = k.m.position.z;
      k.m.position.z += g.speed * dt;
      k.m.rotation.z += dt * 0.6;
      if (k.live && z0 < 0 && k.m.position.z >= 0) {
        k.live = false;
        const d = Math.hypot(k.m.position.x - g.x, k.m.position.y - g.y);
        const hit = d < k.r * 0.98, centre = d < k.r * 0.34;
        if (hit) {
          g.combo++; g.hits++;
          g.score += (centre ? 20 : 10) * Math.min(5, g.combo);
          g.boost = 1;
          k.mat.color.copy(GOOD);
          burst(k.m.position.x, k.m.position.y, k.r);
        } else { g.combo = 0; k.mat.color.copy(MISS); }
        g.onGate?.(hit, centre);
      }
      if (!k.live) k.fade -= dt * 2.4;
      const near = THREE.MathUtils.smoothstep(k.m.position.z, -130, -95);
      k.mat.opacity = near * Math.max(0, k.fade);
      if (k.fade <= 0) k.m.visible = false;
    }
    let any = false;
    for (let i = 0; i < SPARKS; i++) {
      if (sp.life[i] <= 0) continue;
      any = true;
      sp.life[i] -= dt;
      for (let a = 0; a < 3; a++) sp.pos[i * 3 + a] += sp.vel[i * 3 + a] * dt;
      if (sp.life[i] <= 0) sp.pos[i * 3] = 999;
    }
    if (any) sg.attributes.position.needsUpdate = true;
    return [sx, sy];
  };
  return g;
}
