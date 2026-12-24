// SPDX-License-Identifier: GPL-3.0-or-later
// Notes, tunes and small synth effects. On a real board the motor itself plays the notes.

const STEP = { C: 0, D: 2, E: 4, F: 5, G: 7, A: 9, B: 11 };
export function hz(name) {                      // "C5", "D#5"
  const m = /^([A-G])(#?)(\d)$/.exec(name);
  return 440 * 2 ** ((STEP[m[1]] + (m[2] ? 1 : 0) + (m[3] - 4) * 12 - 9) / 12);
}

// Traditional and long out of copyright. "note:beats", R = rest.
export const SONGS = [
  { name: 'Rolničky', bpm: 200, notes: 'E5:1 E5:1 E5:2 E5:1 E5:1 E5:2 E5:1 G5:1 C5:1.5 D5:.5 E5:4 F5:1 F5:1 F5:1.5 F5:.5 F5:1 E5:1 E5:1 E5:.5 E5:.5 E5:1 D5:1 D5:1 E5:1 D5:2 G5:2 E5:1 E5:1 E5:2 E5:1 E5:1 E5:2 E5:1 G5:1 C5:1.5 D5:.5 E5:4 F5:1 F5:1 F5:1.5 F5:.5 F5:1 E5:1 E5:1 E5:.5 E5:.5 G5:1 G5:1 F5:1 D5:1 C5:4' },
  { name: 'Óda na radosť', bpm: 150, notes: 'E5:1 E5:1 F5:1 G5:1 G5:1 F5:1 E5:1 D5:1 C5:1 C5:1 D5:1 E5:1 E5:1.5 D5:.5 D5:2 E5:1 E5:1 F5:1 G5:1 G5:1 F5:1 E5:1 D5:1 C5:1 C5:1 D5:1 E5:1 D5:1.5 C5:.5 C5:2' },
  { name: 'Pre Elišku', bpm: 210, notes: 'E6:1 D#6:1 E6:1 D#6:1 E6:1 B5:1 D6:1 C6:1 A5:2 R:1 C5:1 E5:1 A5:1 B5:2 R:1 E5:1 G#5:1 B5:1 C6:2 R:1 E5:1 E6:1 D#6:1 E6:1 D#6:1 E6:1 B5:1 D6:1 C6:1 A5:2 R:1 C5:1 E5:1 A5:1 B5:2 R:1 E5:1 C6:1 B5:1 A5:3' },
];
export const WIN = { bpm: 300, notes: 'C5:1 E5:1 G5:1 C6:3' };

export function parseSong(song) {
  const beat = 60000 / song.bpm;
  return song.notes.split(' ').map((s) => { const [n, b] = s.split(':'); return { n, ms: b * beat }; });
}

let ctx;
export function unlock() {
  ctx ??= new AudioContext();
  if (ctx.state === 'suspended') ctx.resume();
}

export function beep(freq, ms, { type = 'square', gain = 0.05, to = freq } = {}) {
  if (!ctx) return;
  const o = ctx.createOscillator(), g = ctx.createGain(), f = ctx.createBiquadFilter(), t = ctx.currentTime, e = t + ms / 1000;
  o.type = type; o.frequency.setValueAtTime(freq, t); o.frequency.exponentialRampToValueAtTime(to, e);
  f.type = 'lowpass'; f.frequency.value = 3200;
  g.gain.setValueAtTime(0, t); g.gain.linearRampToValueAtTime(gain, t + 0.008);
  g.gain.setValueAtTime(gain, Math.max(t + 0.01, e - 0.03)); g.gain.linearRampToValueAtTime(0, e);
  o.connect(f).connect(g).connect(ctx.destination);
  o.start(t); o.stop(e + 0.02);
}
