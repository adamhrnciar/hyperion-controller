// SPDX-License-Identifier: GPL-3.0-or-later
// node --test demo/test/link.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { Link, parseLine, toBoard, upOf, headingOf, checksum } from '../web/js/link.js';
import { SONGS, WIN, parseSong, hz } from '../web/js/sound.js';

const near = (a, b, e = 1e-3) => a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) < e, `${a} vs ${b}`));
const s = Math.SQRT1_2;
const telemetry = (q, flags = 3) => {
  const b = `T,1000,${q.join(',')},0,0,1000,0,0,0,1000,6000,0,120,0,500,30.0,28.0,${flags}`;
  return `$${b}*${checksum(b).toString(16).toUpperCase().padStart(2, '0')}`;
};
// rotate a three.js vector by [x, y, z, w]
const rot = ([x, y, z, w], [a, b, c]) => {
  const tx = 2 * (y * c - z * b), ty = 2 * (z * a - x * c), tz = 2 * (x * b - y * a);
  return [a + w * tx + y * tz - z * ty, b + w * ty + z * tx - x * tz, c + w * tz + x * ty - y * tx];
};

test('every line of the real firmware (run in the simulator) parses', () => {
  const lines = readFileSync(new URL('board-output.txt', import.meta.url), 'utf8').trim().split(/\r?\n/);
  const msgs = lines.map(parseLine);
  assert.ok(lines.length > 50 && msgs.every(Boolean));
  assert.ok(msgs.some((m) => m.type === 'H' && m.name === 'hyperion-demo' && m.who === '70'));
  assert.ok(msgs.some((m) => m.type === 'T' && m.db === 500 && m.vbat > 5900));
});

test('damaged lines are dropped', () => {
  const l = telemetry([1, 0, 0, 0]);
  assert.ok(parseLine(l));
  assert.equal(parseLine(l.replace('6000', '6001')), null);
  assert.equal(parseLine(l.slice(4)), null);
  assert.equal(parseLine('blink: green LED 1 Hz'), null);
});

test('board attitude on screen', () => {
  const k = new Link();
  k.feed(telemetry([1, 0, 0, 0]));
  assert.equal(k.state, 'live');
  // right edge down: rotation about the board y axis by +90 deg
  k.feed(telemetry([s, 0, s, 0]));
  near(rot(k.t.q, [1, 0, 0]), [0, -1, 0]);
  near(k.t.up, [-1, 0, 0]);
  // far edge down: rotation about x by -90 deg; the far edge is -z on screen
  k.feed(telemetry([s, -s, 0, 0]));
  near(rot(k.t.q, [0, 0, -1]), [0, -1, 0]);
});

test('heading is zeroed on the first calibrated sample', () => {
  const k = new Link();
  k.feed(telemetry([s, 0, 0, s]));
  near(rot(k.t.q, [0, 0, -1]), [0, 0, -1]);
  assert.ok(Number.isNaN(headingOf([s, s, 0, 0])));
});

test('edge calibration finds the chip rotation', () => {
  for (let q = 0; q < 4; q++) {
    const k = new Link();
    // What a chip turned by q quarter turns reads as "up" with the right board edge down.
    const up = [[-1, 0, 0], [0, 1, 0], [1, 0, 0], [0, -1, 0]][q];
    const quat = [[s, 0, s, 0], [s, s, 0, 0], [s, 0, -s, 0], [s, -s, 0, 0]][q];
    near(toBoard(up, q), [-1, 0, 0]);
    near(upOf(quat), up);
    k.feed(telemetry(quat));
    assert.equal(k.calibrateEdge(), true);
    assert.equal(k.quarter, q);
    k.feed(telemetry(quat));
    near(k.t.up, [-1, 0, 0]);
  }
});

test('simulation tilts in the same directions', () => {
  const k = new Link();
  k.sim.wantRoll = 0.6; k.sim.wantPitch = 0.4;
  k.setMotor(0, 5000);
  for (let i = 0; i < 200; i++) k.tick(0.016, i * 0.016);
  assert.ok(k.t.up[0] < -0.3 && k.t.up[1] < -0.2, String(k.t.up));
  assert.equal(k.t.db, 1000);
  k.stop();
  for (let i = 0; i < 60; i++) k.tick(0.016, 4 + i * 0.016);
  assert.equal(k.t.db, 0);
});

test('a changed motor command is sent at once, a repeated one is not', () => {
  const k = new Link(), sent = [];
  k.enc = new TextEncoder();
  k.writer = { write: async (b) => { sent.push(new TextDecoder().decode(b)); } };
  k.setMotor(0, 400);
  k.setMotor(0, 400);
  k.setMotor(0, 5000);
  assert.deepEqual(sent, ['M,0,400\n', 'M,0,1000\n']);
  k.stop();
  assert.ok(sent.includes('S\n') && sent.at(-1) === 'M,0,0\n');
});

test('songs use only notes the firmware accepts', () => {
  assert.ok(Math.abs(hz('A4') - 440) < 1e-9 && Math.abs(hz('C5') - 523.25) < 0.01);
  for (const x of [...SONGS, WIN]) for (const n of parseSong(x)) {
    assert.ok(n.ms > 0 && n.ms <= 2000);
    if (n.n !== 'R') assert.ok(hz(n.n) >= 100 && hz(n.n) <= 5000);
  }
});
