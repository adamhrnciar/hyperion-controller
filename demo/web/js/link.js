// SPDX-License-Identifier: GPL-3.0-or-later
// Connection to the board (Web Serial) with a built-in simulation when no board is attached.
// Protocol: firmware/src/demo.c.
//
// Board frame: x = towards the IMU edge, y = away from the motor pads, z = out of the top side.
// Quaternions handed out are [x, y, z, w] in the three.js frame (x right, y up, z towards viewer).

export const FLAG = { IMU: 1, CAL: 2, LOW: 4, STALL: 8, NOTE: 16, HOST: 32, LED: 64 };
const PICO_VID = 0x2e8a;

// --- pure helpers -------------------------------------------------------------------------

export function checksum(body) {
  let x = 0;
  for (let i = 0; i < body.length; i++) x ^= body.charCodeAt(i);
  return x;
}

export function parseLine(line) {
  const m = /^\$([^*]+)\*([0-9A-F]{2})\s*$/.exec(line);
  if (!m || checksum(m[1]) !== parseInt(m[2], 16)) return null;
  const f = m[1].split(',');
  if (f[0] === 'H') return { type: 'H', name: f[1], version: +f[2], who: f[3], rate: +f[4] };
  if (f[0] !== 'T' || f.length !== 21) return null;
  const n = f.slice(1).map(Number);
  if (n.some(Number.isNaN)) return null;
  return {
    type: 'T', ms: n[0], q: n.slice(1, 5), acc: n.slice(5, 8), gyro: n.slice(8, 11), peak: n[11],
    vbat: n[12], ia: n[13], ib: n[14], da: n[15], db: n[16], mcu: n[17], imu: n[18], flags: n[19],
  };
}

const qmul = (a, b) => [ // w, x, y, z
  a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
  a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
  a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
  a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
];
const rotZ = (a) => [Math.cos(a / 2), 0, 0, Math.sin(a / 2)];

// Turn a sensor vector into the board frame; k = quarter turns of the chip on the board.
export function toBoard(v, k) {
  const [x, y, z] = v;
  return [[x, y, z], [-y, x, z], [-x, -y, z], [y, -x, z]][k & 3];
}

// World "up" in body coordinates for a body-to-world quaternion (w, x, y, z).
export function upOf(q) {
  const [w, x, y, z] = q;
  return [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
}

// Heading of the board's far edge; NaN when it points almost straight up or down.
export function headingOf(q) {
  const [w, x, y, z] = q;
  const dx = 2 * (x * y - w * z), dy = 1 - 2 * (x * x + z * z);
  return Math.hypot(dx, dy) < 0.15 ? NaN : Math.atan2(-dx, dy);
}

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

// --- link ---------------------------------------------------------------------------------

export class Link extends EventTarget {
  constructor() {
    super();
    this.state = 'sim';           // sim | connecting | live | silent
    this.supported = typeof navigator !== 'undefined' && 'serial' in navigator;
    this.target = [0, 0];
    this.ledMode = 0;
    this.hello = null;
    this.quarter = 0;
    try { this.quarter = (+localStorage.getItem('hyperion.quarter') || 0) & 3; } catch { /* private mode */ }
    this.yawRef = 0;
    this.needZero = true;
    this.t = {
      q: [0, 0, 0, 1], up: [0, 0, 1], acc: [0, 0, 1], gyro: [0, 0, 0], peak: 1, vbat: 6000,
      ia: 0, ib: 0, da: 0, db: 0, mcu: 30, imu: 28, flags: FLAG.IMU | FLAG.CAL,
    };
    this.rawUp = [0, 0, 1];
    this.sim = { roll: 0, pitch: 0, yaw: 0, wr: 0, wp: 0, wantRoll: 0, wantPitch: 0, wantYaw: 0,
                 duty: [0, 0], i: [0, 0], shake: 0, note: 0 };
    this.lastRx = 0;
    // Timers in a hidden tab slow down to 1 Hz; the board then stops the motors by itself.
    if (typeof window !== 'undefined') setInterval(() => this.#heartbeat(), 100);
    if (this.supported) {
      navigator.serial.addEventListener('connect', () => this.#auto());
      this.#auto();
    }
  }

  get live() { return this.state === 'live'; }

  #set(state) {
    if (state === this.state) return;
    this.state = state;
    this.dispatchEvent(new CustomEvent('state', { detail: state }));
  }

  // Reopen a board the user has already allowed once.
  async #auto() {
    if (this.port) return;
    const port = (await navigator.serial.getPorts()).find((p) => p.getInfo().usbVendorId === PICO_VID);
    if (port) this.#open(port).catch(() => {});
  }

  async connect() {
    if (this.port) return;
    const port = await navigator.serial.requestPort({ filters: [{ usbVendorId: PICO_VID }] });
    await this.#open(port);
  }

  async #open(port) {
    if (this.port) return;
    this.port = port;
    this.#set('connecting');
    try {
      await port.open({ baudRate: 115200 });
      await port.setSignals({ dataTerminalReady: true });   // the firmware talks only to an open terminal
    } catch (e) {
      this.port = null;
      this.#set('sim');
      throw e;
    }
    this.writer = port.writable.getWriter();
    this.enc = new TextEncoder();
    this.needZero = true;
    this.hello = null;
    this.lastRx = performance.now();
    this.setMotor(0, 0);
    this.#read(port);
  }

  async #read(port) {
    const dec = new TextDecoder();
    let buf = '';
    try {
      this.reader = port.readable.getReader();
      for (;;) {
        const { value, done } = await this.reader.read();
        if (done) break;
        buf += dec.decode(value, { stream: true });
        const lines = buf.split('\n');
        buf = lines.pop().slice(-400);
        for (const l of lines) this.feed(l);
      }
    } catch { /* unplugged */ }
    try { this.reader.releaseLock(); this.writer.releaseLock(); await port.close(); } catch { /* gone */ }
    this.port = this.writer = null;
    this.target = [0, 0];
    this.needZero = true;
    this.#set('sim');
  }

  feed(line) {
    const m = parseLine(line);
    if (!m) return;
    this.lastRx = performance.now();
    if (m.type === 'H') { this.hello = m; return; }
    this.#set('live');
    this.rawUp = upOf(m.q);
    const q = qmul(m.q, rotZ(-this.quarter * Math.PI / 2));
    this.#publish({
      ...m, qb: q, acc: toBoard(m.acc, this.quarter).map((v) => v / 1000),
      gyro: toBoard(m.gyro, this.quarter), peak: m.peak / 1000,
    });
  }

  #publish(s) {
    if (this.needZero) {
      const h = headingOf(s.qb);
      if (!Number.isNaN(h) && (s.flags & FLAG.CAL || !this.live)) { this.yawRef = h; this.needZero = false; }
    }
    const [w, x, y, z] = qmul(rotZ(-this.yawRef), s.qb);
    this.t = { ...s, q: [x, z, -y, w], up: upOf(s.qb) };
    this.dispatchEvent(new CustomEvent('data', { detail: this.t }));
  }

  zeroHeading() { this.needZero = true; }

  // The user holds the IMU edge down: find how the chip axes sit on the board.
  // Returns false when the board is not tilted enough to tell.
  calibrateEdge() {
    const [x, y] = this.rawUp;
    if (!this.live || Math.hypot(x, y) < 0.5) return false;
    // With the right edge down, "up" in the board frame is (-1, 0).
    let best = 0, score = -2;
    for (let k = 0; k < 4; k++) {
      const s = -toBoard([x, y, 0], k)[0];
      if (s > score) { score = s; best = k; }
    }
    this.quarter = best;
    this.needZero = true;
    try { localStorage.setItem('hyperion.quarter', best); } catch { /* private mode */ }
    return true;
  }

  // --- commands ---------------------------------------------------------------------------

  #send(s) { this.writer?.write(this.enc.encode(s + '\n')).catch(() => {}); }

  // A change goes out at once; the heartbeat only repeats it.
  setMotor(a, b) {
    const old = this.target;
    this.target = [a, b].map((v) => Math.round(clamp(v, -1000, 1000)));
    if (this.target.some((v, i) => v !== old[i])) this.#sendMotor();
  }

  #sendMotor() { this.#send(`M,${this.target[0]},${this.target[1]}`); }

  stop() {
    this.setMotor(0, 0);
    this.sim.note = 0;
    this.#send('S');
    this.#send('M,0,0');
  }

  note(motor, hz, ms, amp = 260) {
    this.target = [0, 0];
    this.sim.note = performance.now() + ms;
    this.#send(`N,${motor},${Math.round(hz)},${amp},${Math.round(ms)}`);
  }

  led(mode) { this.ledMode = mode; this.#send(`L,${mode}`); }

  #heartbeat() {
    if (!this.port) return;
    this.#sendMotor();
    if (performance.now() - this.lastRx > 2500) this.#set('silent');
  }

  // --- simulation -------------------------------------------------------------------------

  tick(dt, now) {
    if (this.port) return;
    const s = this.sim;
    dt = Math.min(dt, 0.05);
    const ar = (s.wantRoll + Math.sin(now * 0.7) * 0.05 - s.roll) * 60 - s.wr * 11;
    const ap = (s.wantPitch + Math.cos(now * 0.53) * 0.04 - s.pitch) * 60 - s.wp * 11;
    s.wr += ar * dt; s.wp += ap * dt;
    s.roll += s.wr * dt; s.pitch += s.wp * dt;
    s.yaw += (s.wantYaw - s.yaw) * Math.min(1, dt * 6);
    s.shake = Math.max(0, s.shake - dt * 1.8);
    // roll > 0: right edge down; pitch > 0: far edge down
    const qr = [Math.cos(s.roll / 2), 0, Math.sin(s.roll / 2), 0];
    const qp = [Math.cos(s.pitch / 2), -Math.sin(s.pitch / 2), 0, 0];
    const qb = qmul(rotZ(s.yaw), qmul(qp, qr));
    const jolt = () => s.shake * (Math.random() - 0.5) * 9;
    const acc = upOf(qb).map((v) => v + jolt() + (Math.random() - 0.5) * 0.008);
    for (let i = 0; i < 2; i++) {
      const step = 3000 * dt;
      s.duty[i] = clamp(this.target[i], s.duty[i] - step, s.duty[i] + step);
      const d = Math.abs(s.duty[i]), want = d ? 45 + d * 0.21 + Math.abs(this.target[i] - s.duty[i]) * 0.5 : 0;
      s.i[i] += (want + (d ? (Math.random() - 0.5) * 14 : 0) - s.i[i]) * Math.min(1, dt * 14);
    }
    const ms = now * 1000;
    const led = [ms % 2000 < 120 || (ms % 2000 > 240 && ms % 2000 < 360), false, true, (ms / 100) % 2 < 1][this.ledMode];
    this.#publish({
      qb, acc, gyro: [s.wp * -57.3, s.wr * 57.3, 0], peak: Math.hypot(...acc),
      vbat: 6120 - (s.i[0] + s.i[1]) * 0.7, ia: Math.max(0, s.i[0]), ib: Math.max(0, s.i[1]),
      da: Math.round(s.duty[0]), db: Math.round(s.duty[1]), mcu: 31, imu: 28,
      flags: FLAG.IMU | FLAG.CAL | (led ? FLAG.LED : 0) | (performance.now() < s.note ? FLAG.NOTE : 0),
    });
  }
}
