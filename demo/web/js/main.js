// SPDX-License-Identifier: GPL-3.0-or-later
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { EffectComposer } from 'three/addons/postprocessing/EffectComposer.js';
import { RenderPass } from 'three/addons/postprocessing/RenderPass.js';
import { UnrealBloomPass } from 'three/addons/postprocessing/UnrealBloomPass.js';
import { OutputPass } from 'three/addons/postprocessing/OutputPass.js';
import { Link, FLAG } from './link.js';
import { makeWorld, makeEnvironment } from './world.js';
import { makeRig, PARTS } from './rig.js';
import { makeGame } from './game.js';
import { SONGS, WIN, parseSong, hz, beep, unlock } from './sound.js';

const $ = (id) => document.getElementById(id);
const num = (v, d = 1) => v.toFixed(d).replace('.', ',').replace(/^-(0(,0+)?)$/, '$1');
const clamp = THREE.MathUtils.clamp, damp = THREE.MathUtils.damp;
const store = { get(k) { try { return localStorage.getItem('hyperion.' + k); } catch { return null; } },
                set(k, v) { try { localStorage.setItem('hyperion.' + k, v); } catch { /* private mode */ } } };

const TEXT = {
  U1: ['Mozog', 'RP2354A', 'Procesor s dvoma jadrami a 150 miliónmi taktov za sekundu. Číta senzory, počíta náklon a rozhoduje, čo urobí motor.'],
  U6: ['Vnútorné ucho', 'LSM6DSV', 'Cíti náklon, otáčanie aj nárazy do 16 g, a to asi 960-krát za sekundu. Vďaka nemu sa model na obrazovke hýbe s doskou.'],
  U3: ['Sval pre M2', 'DRV8231A', 'Púšťa prúd do motora oboma smermi, najviac asi 1,5 A. Na tomto visí náš motor.'],
  U2: ['Sval pre M1', 'DRV8231A', 'Druhý rovnaký. Robot má dva, jeden pre ľavé a jeden pre pravé koleso.'],
  L2: ['Žalúdok', 'menič 5 V', 'Z napätia batérií vyrobí stabilných 5 voltov, ktoré strávi zvyšok dosky.'],
  Y1: ['Srdce', '12 MHz', 'Kryštál, ktorý kmitne 12 miliónov ráz za sekundu. Podľa neho doska meria čas.'],
  Q1: ['Strážca', 'AON7403', 'Keď niekto zapojí batérie naopak, neprepustí prúd a doska prežije.'],
  D5: ['Svetielko', 'zelená LED', 'Ukazuje, že doska žije. Ovládaš ho v časti Pohyb.'],
};

// --- renderer ------------------------------------------------------------------------------
const renderer = new THREE.WebGLRenderer({ canvas: $('view'), antialias: false, powerPreference: 'high-performance' });
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.05;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
const scene = new THREE.Scene();
scene.environment = makeEnvironment(renderer);
scene.environmentIntensity = 0.75;
const camera = new THREE.PerspectiveCamera(40, 1, 0.1, 1600);
const composer = new EffectComposer(renderer, new THREE.WebGLRenderTarget(4, 4, { type: THREE.HalfFloatType, samples: 2 }));
const bloom = new UnrealBloomPass(new THREE.Vector2(256, 256), 0.42, 0.55, 1.0);
composer.addPass(new RenderPass(scene, camera));
composer.addPass(bloom);
composer.addPass(new OutputPass());

const controls = new OrbitControls(camera, $('view'));
Object.assign(controls, { enablePan: false, enableDamping: true, dampingFactor: 0.07, minDistance: 3, maxDistance: 24, maxPolarAngle: 2.3 });

let quality = Math.min(devicePixelRatio, Math.sqrt(1.5e6 / (innerWidth * innerHeight))), W = 1, H = 1;
const shift = { x: 0, y: 0 };
function resize() {
  W = innerWidth; H = innerHeight;
  renderer.setPixelRatio(quality); renderer.setSize(W, H, false);
  composer.setPixelRatio(quality); composer.setSize(W, H);
  bloom.setSize(W * quality / 2, H * quality / 2);        // the glow is soft anyway
  camera.aspect = W / H;
  camera.fov = W > 860 ? 38 : 54;
  camera.updateProjectionMatrix();
  sizeScope();
}

const world = makeWorld(scene, renderer);
const game = makeGame(scene);
const link = new Link();
let rig, mode = 'twin', part = null, motorIdx = 1;

// --- camera --------------------------------------------------------------------------------
const VIEWS = {
  twin: [[1.5, 6.9, 10.4], [-0.45, -0.95, 0.3]],
  inside: [[0.7, 6.1, 6.6], [0.0, 0.62, 0]],
  motor: [[7.6, 1.5, 8.6], [2.5, -1.5, 1.0]],
  flight: [[0, 2.9, 14], [0, -0.9, -14]],
};
const move = { t: 1, p0: new THREE.Vector3(), q0: new THREE.Vector3(), p1: new THREE.Vector3(), q1: new THREE.Vector3() };
function flyTo(p, q, slow = 1) {
  move.t = 0; move.slow = slow;
  move.p0.copy(camera.position); move.q0.copy(controls.target);
  move.p1.set(...p); move.q1.set(...q);
  controls.enabled = false;
}
camera.position.set(-16, 9, 26);

// --- modes ---------------------------------------------------------------------------------
function setMode(m) {
  if (m === mode && rig.ready) return;
  stopAll();
  mode = m;
  document.body.dataset.mode = m;
  for (const b of document.querySelectorAll('nav [data-go]')) b.setAttribute('aria-pressed', b.dataset.go === m);
  for (const s of document.querySelectorAll('aside section')) s.hidden = s.id !== 'p-' + m;
  document.querySelector('aside').scrollTop = 0;
  rig.exploded = m === 'inside';
  rig.shipMode = m === 'flight';
  $('hud').hidden = true;
  selectPart(null, false);
  flyTo(...VIEWS[m]);
  if (m === 'twin') sizeScope();
}

function stopAll() {
  stopSong();
  link.stop();
  $('throttle').value = 0;
  $('tilt').checked = false;
  if (game.running) { game.stop(); document.body.classList.remove('playing'); $('hud').hidden = true; }
}
document.querySelector('nav').addEventListener('click', (e) => {
  unlock();
  if (e.target.id === 'stop') stopAll();
  else if (e.target.dataset.go) setMode(e.target.dataset.go);
});
addEventListener('visibilitychange', () => { if (document.hidden) stopAll(); });

// --- connection ------------------------------------------------------------------------------
let noteTimer;
function say(text, ms = 6000) {
  $('note').textContent = text; $('note').hidden = !text;
  clearTimeout(noteTimer);
  if (text && ms) noteTimer = setTimeout(() => { $('note').hidden = true; }, ms);
}
function showState() {
  const s = link.state, b = $('link');
  b.className = s === 'live' ? 'live' : s === 'sim' ? '' : 'wait';
  $('linkText').textContent = { sim: 'Pripojiť dosku', connecting: 'Pripájam…', live: 'Doska naživo', silent: 'Doska mlčí' }[s];
  if (rig) rig.usbLive = s === 'live';
  $('shake').hidden = s === 'live';
  $('edge').hidden = s !== 'live';
  $('twinText').textContent = s === 'live'
    ? 'Toto je presne tá doska, ktorú držíš v ruke. Nakloň ju, otoč ju, zatras ňou.'
    : 'Simulácia: doska nie je pripojená. Zatiaľ ju nakláňaš myšou alebo šípkami.';
  if (s === 'live') { say('Doska je pripojená. Vezmi ju do ruky.', 4000); link.led(link.ledMode); }
  if (s === 'silent') say('Port je otvorený, ale doska neposiela dáta. Je v nej firmvér hyperion_demo? Nahráš ho súborom demo\\flash.cmd.', 0);
  if (s === 'sim') { stopAll(); if (link.wasLive) say('Doska sa odpojila, pokračuje simulácia.'); }
  link.wasLive = s === 'live';
}
link.addEventListener('state', showState);
$('link').onclick = async () => {
  unlock();
  if (link.state === 'live') { say('Doska je pripojená. Stačí ňou hýbať.', 3000); return; }
  if (!link.supported) { say('Tento prehliadač nevie čítať USB. Otvor stránku v Edge alebo Chrome.', 0); return; }
  try { await link.connect(); } catch (e) {
    if (e.name === 'NotFoundError') say('Nevybrala sa žiadna doska. Ak v zozname chýba, skontroluj kábel a firmvér (demo\\flash.cmd).', 9000);
    else say('Port sa nedá otvoriť. Nie je doska otvorená v inom programe?', 9000);
  }
};

// --- motion panel ------------------------------------------------------------------------------
let gShow = 1, gRec = 1, jolt = 0;
const G_TEXT = [[1.25, 'pokoj'], [2.2, 'výťah'], [5, 'horská dráha'], [9, 'stíhačka'], [16, 'poriadna rana'], [99, 'zápas robotov']];
$('gReset').onclick = () => { gRec = 1; };
$('zero').onclick = () => { link.zeroHeading(); say('Smer je vynulovaný.', 1800); };
$('shake').onclick = () => { link.sim.shake = 1; };
$('edge').onclick = () => {
  say('Nakloň dosku pravou hranou (tou so senzorom, vpravo od nápisu M2) dole a drž…', 0);
  const t0 = performance.now(), iv = setInterval(() => {
    const age = performance.now() - t0;
    if (age > 2200 && link.calibrateEdge()) { clearInterval(iv); say('Hotovo, strany sedia.', 2500); }
    else if (age > 15000 || !link.live) { clearInterval(iv); say('Nezachytil som náklon, skús to znova.', 3000); }
  }, 100);
};
$('led').onchange = (e) => link.led(+e.target.value);

const AXES = [['doprava', '#e8690b'], ['dopredu', '#4a8ff0'], ['hore', '#d55181']];
const hist = { n: 360, i: 0, v: AXES.map(() => new Float32Array(360)), cd: 0, hover: -1 };
hist.v[2].fill(1);
$('legend').innerHTML = AXES.map(([n, c]) => `<li><i style="background:${c}"></i>${n} <b>0,0</b></li>`).join('');
const legendB = [...$('legend').querySelectorAll('b')];
function sizeScope() {
  const c = $('scope'), w = c.clientWidth;
  if (w) { c.width = w * devicePixelRatio; c.height = 120 * devicePixelRatio; }
}
$('scope').onpointermove = (e) => { hist.hover = clamp(e.offsetX / $('scope').clientWidth, 0, 1); };
$('scope').onpointerleave = () => { hist.hover = -1; };
function drawScope() {
  const c = $('scope'), g = c.getContext('2d'), w = c.width, h = c.height, k = devicePixelRatio;
  let m = 1.5;
  for (const a of hist.v) for (const x of a) m = Math.max(m, Math.abs(x) * 1.08);
  const y = (v) => h / 2 - v / m * (h / 2 - 4 * k);
  g.clearRect(0, 0, w, h);
  g.strokeStyle = '#ffffff2e'; g.lineWidth = k; g.beginPath(); g.moveTo(0, h / 2); g.lineTo(w, h / 2); g.stroke();
  g.fillStyle = '#c3b3ae'; g.font = `${13 * k}px Sora, sans-serif`;
  g.fillText(num(m), 0, 13 * k); g.fillText(num(-m), 0, h - 3 * k);
  g.lineWidth = 2 * k; g.lineJoin = 'round';
  hist.v.forEach((a, s) => {
    g.strokeStyle = AXES[s][1]; g.beginPath();
    for (let i = 0; i < hist.n; i++) g.lineTo(i / (hist.n - 1) * w, y(a[(hist.i + i) % hist.n]));
    g.stroke();
  });
  let at = hist.n - 1;
  if (hist.hover >= 0) {
    at = Math.round(hist.hover * (hist.n - 1));
    g.strokeStyle = '#fdf1e0'; g.lineWidth = k; g.beginPath(); g.moveTo(at / (hist.n - 1) * w, 0); g.lineTo(at / (hist.n - 1) * w, h); g.stroke();
  }
  hist.v.forEach((a, s) => { legendB[s].textContent = num(a[(hist.i + at) % hist.n]); });
}

// --- parts panel ---------------------------------------------------------------------------------
$('parts').innerHTML = PARTS.map((p) => `<button type="button" data-ref="${p.ref}" aria-pressed="false"><b>${TEXT[p.ref][0]}</b><em>${TEXT[p.ref][1]}</em><span>${TEXT[p.ref][2]}</span></button>`).join('');
$('labels').innerHTML = PARTS.map((p) => `<button type="button" data-ref="${p.ref}" tabindex="-1">${TEXT[p.ref][0]}</button>`).join('');
const tags = [...$('labels').children];
const v1 = new THREE.Vector3();
function selectPart(ref, fly = true) {
  part = ref;
  for (const b of [...$('parts').children, ...tags]) b.setAttribute('aria-pressed', b.dataset.ref === ref);
  if (!fly) return;
  const p = PARTS.find((x) => x.ref === ref);
  if (!p) { flyTo(...VIEWS.inside); return; }
  rig.partPoint(p, v1);
  flyTo([v1.x + 0.9, v1.y + 2.6, v1.z + 4.2], v1.toArray(), 0.8);
}
const pickPart = (e) => { const r = e.target.closest('[data-ref]')?.dataset.ref; if (r) selectPart(r === part ? null : r); };
$('parts').onclick = pickPart; $('labels').onclick = pickPart;
let down = null;
$('view').addEventListener('pointerdown', (e) => { down = [e.clientX, e.clientY]; });
$('view').addEventListener('pointerup', (e) => {
  if (mode !== 'inside' || !down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 6) { down = null; return; }
  down = null;
  let best = 70, ref = null;                              // nearest part within 70 px
  for (const p of PARTS) {
    rig.partPoint(p, v1).project(camera);
    const d = Math.hypot((v1.x + 1) / 2 * W - e.clientX, (1 - v1.y) / 2 * H - e.clientY);
    if (d < best) { best = d; ref = p.ref; }
  }
  if (ref) selectPart(ref);
});

// --- motor panel ----------------------------------------------------------------------------------
const drive = (permille) => link.setMotor(motorIdx ? 0 : permille, motorIdx ? permille : 0);
$('throttle').oninput = (e) => {
  stopSong(); $('tilt').checked = false;
  let v = +e.target.value;
  if (Math.abs(v) < 6) v = 0;                         // easy to find the middle
  drive(v * 10);
};
$('tilt').onchange = (e) => {
  stopSong();
  if (e.target.checked) say('Nakloň dosku doprava alebo doľava.', 3000);
  else { drive(0); $('throttle').value = 0; }
};
$('which').onchange = (e) => { stopAll(); motorIdx = +e.target.value; rig.motorIndex = motorIdx; };

const KEYS = ['C5', 'D5', 'E5', 'F5', 'G5', 'A5', 'B5', 'C6'], KEY_TEXT = ['C', 'D', 'E', 'F', 'G', 'A', 'H', 'C'];
$('piano').innerHTML = KEYS.map((k, i) => `<button type="button" data-key="${k}">${KEY_TEXT[i]}</button>`).join('');
let song = null;
function play(n, ms) {
  link.note(motorIdx, hz(n), ms);
  if (!link.live) beep(hz(n), ms);
  const b = document.querySelector(`#piano [data-key="${n}"]`);
  if (b) { b.classList.add('on'); setTimeout(() => b.classList.remove('on'), ms); }
}
function stopSong() { if (song) { clearTimeout(song.timer); song = null; paintSongs(); } }
function playSong(s, name) {
  stopSong();
  $('tilt').checked = false; $('throttle').value = 0;
  const notes = parseSong(s);
  song = { name, i: 0, at: performance.now() };
  const step = () => {
    if (!song) return;
    const n = notes[song.i++];
    if (!n) { song = null; paintSongs(); return; }
    if (n.n !== 'R') play(n.n, n.ms * 0.86);
    song.at += n.ms;                                    // absolute schedule: no drift
    song.timer = setTimeout(step, Math.max(0, song.at - performance.now()));
  };
  step(); paintSongs();
}
$('songs').innerHTML = SONGS.map((s, i) => `<button type="button" data-song="${i}">${s.name}</button>`).join('');
function paintSongs() {
  [...$('songs').children].forEach((b, i) => { b.textContent = song?.name === SONGS[i].name ? 'Stíšiť' : SONGS[i].name; });
}
$('songs').onclick = (e) => {
  const s = SONGS[e.target.dataset.song];
  if (!s) return;
  unlock();
  if (song?.name === s.name) { stopSong(); link.stop(); } else playSong(s, s.name);
};
const press = (e) => { const k = e.target.dataset?.key; if (k) { unlock(); stopSong(); $('tilt').checked = false; $('throttle').value = 0; play(k, 420); } };
$('piano').addEventListener('pointerdown', press);
$('piano').addEventListener('keydown', (e) => { if (e.key === 'Enter' && !e.repeat) press(e); });

// --- flight ------------------------------------------------------------------------------------------
game.best = +store.get('best') || 0;
$('best').textContent = game.best;
function flash(t) { const f = $('flash'); f.textContent = t; f.classList.remove('go'); void f.offsetWidth; f.classList.add('go'); }
let count = 0;
$('play').onclick = () => {
  unlock();
  document.body.classList.add('playing');
  const id = ++count, words = ['3', '2', '1', 'Leť!'];
  flash(words[0]); beep(440, 120);
  [1, 2, 3].forEach((i) => setTimeout(() => {
    if (mode !== 'flight' || id !== count || !document.body.classList.contains('playing')) return;
    flash(words[i]); beep(i === 3 ? 880 : 440, i === 3 ? 350 : 120);
    if (i === 3) { game.start(link.t.up); $('hud').hidden = false; }
  }, i * 750));
};
game.onGate = (hit, centre) => {
  if (hit) { if (centre) flash('Stred!'); beep(centre ? 880 : 660, 160, { type: 'triangle', gain: 0.12, to: centre ? 1760 : 1320 }); }
  else beep(170, 220, { type: 'sawtooth', gain: 0.05, to: 90 });
};
game.onEnd = (record) => {
  document.body.classList.remove('playing');
  $('hud').hidden = true;
  store.set('best', game.best);
  $('best').textContent = game.best;
  $('flightText').textContent = `${game.score} bodov, ${game.hits} brán. ${record ? 'Nový rekord!' : 'Skús to ešte raz.'}`;
  $('play').textContent = 'Ešte raz';
  flash(record ? 'Rekord!' : game.score + ' bodov');
  drive(0);
  setTimeout(() => { if (mode === 'flight' && !game.running) playSong(WIN, ''); }, 500);
};

// --- input for the simulation --------------------------------------------------------------------------
const keys = new Set();
addEventListener('pointermove', (e) => {
  if (e.buttons || e.target.id !== 'view') return;
  const cx = W > 860 ? (W - 396) / 2 : W / 2;
  link.sim.wantRoll = clamp((e.clientX - cx) / cx, -1, 1) * 0.75;
  link.sim.wantPitch = clamp((H / 2 - e.clientY) / (H / 2), -1, 1) * -0.6;
});
const ARROWS = { ArrowLeft: 1, ArrowRight: 1, ArrowUp: 1, ArrowDown: 1 };
addEventListener('keydown', (e) => {
  if (e.key === 'Escape' || (e.key === ' ' && e.target === document.body)) { stopAll(); e.preventDefault(); }
  if (ARROWS[e.key] && e.target.tagName !== 'INPUT') { keys.add(e.key); e.preventDefault(); }
});
addEventListener('keyup', (e) => {
  if (keys.delete(e.key) && !keys.size) link.sim.wantRoll = link.sim.wantPitch = 0;
});
addEventListener('blur', () => keys.clear());

// --- frame --------------------------------------------------------------------------------------------------
const qBoard = new THREE.Quaternion(), qWant = new THREE.Quaternion(), eu = new THREE.Euler();
const qShow = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.12, -0.22, 0));
let last = performance.now(), slowT = 0, slowN = 0, uiT = 0, peak = 1, warned = 0;
link.addEventListener('data', (e) => { peak = Math.max(peak, e.detail.peak); });

function frame(ms) {
  const real = Math.max(0, (ms - last) / 1000), dt = Math.min(0.05, real), t = ms / 1000;
  last = ms;
  if (keys.size) {
    link.sim.wantRoll = ((keys.has('ArrowRight') ? 1 : 0) - (keys.has('ArrowLeft') ? 1 : 0)) * 0.6;
    link.sim.wantPitch = ((keys.has('ArrowUp') ? 1 : 0) - (keys.has('ArrowDown') ? 1 : 0)) * -0.5;
  }
  link.tick(dt, t);
  const tm = link.t;

  // game and board attitude
  const [sx, sy] = game.tick(dt, tm.up);
  if (mode === 'flight') {
    qWant.setFromEuler(eu.set(sy * 0.55, -sx * 0.22, -sx * 0.75, 'YXZ'));
    rig.board.position.set(game.x, game.y, 0);
  } else {
    if (mode === 'inside') qWant.copy(qShow); else qWant.fromArray(tm.q);
    rig.board.position.set(damp(rig.board.position.x, 0, 4, dt), damp(rig.board.position.y, Math.sin(t * 0.8) * 0.12, 4, dt), 0);
  }
  qBoard.slerp(qWant, 1 - Math.exp(-dt * (mode === 'inside' ? 5 : mode === 'flight' ? 9 : 26)));
  rig.board.quaternion.copy(qBoard);

  // motor commands that follow the tilt or the flight
  if (mode === 'motor' && $('tilt').checked) {
    const k = clamp(-tm.up[0] / 0.75, -1, 1), a = Math.abs(k) < 0.12 ? 0 : (Math.abs(k) - 0.12) / 0.88;
    drive(Math.sign(k) * a * 1000);
    $('throttle').value = Math.sign(k) * a * 100;
  }
  if (game.running && $('engine').checked) drive(330 + (1 - game.left / 45) * 380 + game.boost * 290);
  if (game.running && !$('engine').checked) drive(0);
  rig.tick(dt, t, tm);

  // shake
  gShow = Math.max(peak, damp(gShow, peak, 5, dt));
  if (peak > gRec) gRec = peak;
  if (mode === 'twin') jolt = Math.max(jolt, clamp((peak - 1.8) / 10, 0, 1));
  peak = 0;
  jolt = damp(jolt, 0, 5, dt);

  // camera
  if (move.t < 1) {
    move.t = Math.min(1, move.t + dt / (1.5 * move.slow));
    const k = 1 - (1 - move.t) ** 4;
    camera.position.lerpVectors(move.p0, move.p1, k);
    controls.target.lerpVectors(move.q0, move.q1, k);
    if (move.t === 1 && mode !== 'flight') controls.enabled = true;
  } else if (mode === 'flight') {
    const [p, q] = VIEWS.flight;
    camera.position.x = damp(camera.position.x, p[0] + game.x * 0.78, 5, dt);
    camera.position.y = damp(camera.position.y, p[1] + game.y * 0.78, 5, dt);
    camera.position.z = damp(camera.position.z, p[2] + game.boost * 1.4, 5, dt);
    controls.target.set(q[0] + camera.position.x * 0.9, q[1] + (camera.position.y - p[1]) * 0.9, q[2]);
  }
  if (controls.enabled) controls.update(); else camera.lookAt(controls.target);
  if (mode === 'flight') camera.rotateZ(-sx * 0.05);
  const wide = W > 860;
  shift.x = damp(shift.x, wide && !game.running ? 198 : 0, 5, dt);
  shift.y = damp(shift.y, wide ? 0 : H * 0.17, 5, dt);
  camera.setViewOffset(W, H, shift.x + (Math.random() - 0.5) * jolt * 46, shift.y + (Math.random() - 0.5) * jolt * 46, W, H);
  camera.updateMatrixWorld();

  world.tick(dt, t, mode === 'flight' ? game.speed : 0.5 + jolt * 14, camera.position);
  composer.render(dt);

  // part labels
  const show = mode === 'inside' && rig.explode > 0.75;
  PARTS.forEach((p, i) => {
    tags[i].classList.toggle('on', show);
    if (!show) return;
    const far = rig.partPoint(p, v1).distanceTo(camera.position);
    v1.y += 0.03 * far;
    if (p.ref === 'Q1') v1.x += 0.08 * far;                     // next to its neighbour, not on it
    v1.project(camera);
    tags[i].style.transform = `translate(${((v1.x + 1) / 2 * W).toFixed(1)}px,${((1 - v1.y) / 2 * H).toFixed(1)}px) translate(-50%,-100%)`;
  });

  // charts and numbers
  hist.cd += dt;
  while (hist.cd > 1 / 60) {
    hist.cd -= 1 / 60;
    if (hist.hover >= 0) continue;                       // pointer on the chart: hold still to read it
    hist.v.forEach((a, s) => { a[hist.i] = tm.acc[s]; });
    hist.i = (hist.i + 1) % hist.n;
  }
  if (mode === 'twin') drawScope();
  uiT += dt;
  if (uiT > 0.08) { uiT = 0; paint(tm); }

  // keep it smooth on weak graphics: lower the resolution, then drop the glow
  slowT += real; slowN++;
  if (slowT > 1.6) {
    const fps = slowN / slowT;
    slowT = slowN = 0;
    if (fps < 38 && !document.hidden && t > 4) {
      if (quality > 0.6) { quality = Math.max(0.6, quality * 0.85); resize(); } else if (fps < 26) bloom.enabled = false;
    }
  }
}

function paint(tm) {
  const duty = (motorIdx ? tm.db : tm.da) / 10, note = tm.flags & FLAG.NOTE;
  $('vbat').textContent = num(tm.vbat / 1000);
  $('amps').textContent = Math.round(tm.ia + tm.ib);
  $('g').textContent = num(gShow);
  $('gText').textContent = G_TEXT.find(([v]) => gShow < v)[1];
  $('gBar').style.transform = `scaleX(${clamp(gShow / 16, 0, 1)})`;
  $('gMax').style.left = `calc(${clamp(gRec / 16, 0, 1) * 100}% - 3px)`;
  $('gRec').textContent = num(gRec);
  $('pwr').textContent = Math.abs(Math.round(duty));
  $('pwrText').textContent = note ? 'spieva' : duty > 0 ? 'dopredu' : duty < 0 ? 'dozadu' : 'stojí';
  document.body.classList.toggle('moving', Math.abs(duty) > 0 || !!note || !!song);
  if (game.running) {
    $('score').textContent = game.score;
    $('combo').textContent = '×' + Math.max(1, Math.min(5, game.combo));
    $('time').textContent = Math.ceil(game.left);
  }
  if (link.live && performance.now() - warned > 6000) {
    const w = tm.flags & FLAG.STALL ? 'Motor sa zasekol, doska ho vypla. Uvoľni ho a daj Stop.'
      : tm.flags & FLAG.LOW && (link.target[0] || link.target[1] || song) ? 'Batérie sú slabé alebo odpojené, motor preto stojí.'
      : !(tm.flags & FLAG.IMU) ? 'Doska nevidí senzor pohybu. Motor funguje, náklon nie.' : '';
    if (w) { warned = performance.now(); say(w, 5000); }
  }
}

// --- start ---------------------------------------------------------------------------------------------------------
try {
  await document.fonts.load('700 20px Sora', 'AAž');
  rig = await makeRig(scene, (e) => { if (e.total) $('loadBar').style.transform = `scaleX(${e.loaded / e.total})`; });
  resize();
  addEventListener('resize', resize);
  showState();
  setMode('twin');
  rig.ready = true;
  window.demo = { link, rig, game, setMode, selectPart };
  renderer.compile(scene, camera);
  renderer.setAnimationLoop(frame);
  $('load').classList.add('done');
} catch (e) {
  console.error(e);
  $('loadText').textContent = 'Nepodarilo sa načítať 3D model: ' + e.message;
}
