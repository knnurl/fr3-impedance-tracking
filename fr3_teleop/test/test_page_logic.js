#!/usr/bin/env node
// Copyright 2026 Kaan Ural
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// The page's pure logic (web/page_logic.js), in node: node test/test_page_logic.js
// Node 12 has no test runner, so this is a small one; exit code 0 only if
// every test passes. Whether the bridge accepts the frames is checked
// against the real parser in test_page_contract.py.

'use strict';
const assert = require('assert');
const path = require('path');
const P = require(path.join(__dirname, '..', 'web', 'page_logic.js'));

const tests = [];
const test = (name, fn) => tests.push([name, fn]);

const pose = {position: {x: 0.1, y: 1.2, z: -0.3}, orientation: {x: 0, y: 0, z: 0, w: 1}};
const base = {
  session: 7, seq: 3, t: 1000.5, space: 'local', resets: 0, visibility: 'visible',
  pose: pose, emulated: false, buttons: [{value: 0.25, pressed: false}, {value: 1, pressed: true}],
  axes: [0, 0, 0.5, -0.5], presses: 1, rttMs: null,
};

test('a frame carries every protocol field', () => {
  const f = P.buildFrame(base);
  assert.deepStrictEqual(Object.keys(f).sort(), ['axes', 'buttons', 'grip', 'presses', 'resets',
    'seq', 'session', 'space', 't', 'tracked', 'type', 'visibility']);
  assert.strictEqual(f.type, 'frame');
  assert.strictEqual(f.tracked, true);
  assert.deepStrictEqual(f.grip, {p: [0.1, 1.2, -0.3], q: [0, 0, 0, 1]});
  assert.deepStrictEqual(f.buttons, [{v: 0.25, p: false}, {v: 1, p: true}]);
  assert.deepStrictEqual(f.axes, [0, 0, 0.5, -0.5]);
});

test('rtt_ms is sent only when there is one', () => {
  assert.ok(!('rtt_ms' in P.buildFrame(base)));
  assert.strictEqual(P.buildFrame(Object.assign({}, base, {rttMs: 12.5})).rtt_ms, 12.5);
  assert.strictEqual(P.buildFrame(Object.assign({}, base, {rttMs: 0})).rtt_ms, 0);
});

test('no pose: grip null and not tracked', () => {
  const f = P.buildFrame(Object.assign({}, base, {pose: null}));
  assert.strictEqual(f.grip, null);
  assert.strictEqual(f.tracked, false);
});

test('an emulated pose is sent but not tracked', () => {
  const f = P.buildFrame(Object.assign({}, base, {emulated: true}));
  assert.notStrictEqual(f.grip, null);
  assert.strictEqual(f.tracked, false);
});

test('values rounded past their range are clamped, NaN is not hidden', () => {
  const f = P.buildFrame(Object.assign({}, base, {
    buttons: [{value: 1.0000001, pressed: true}, {value: -1e-9, pressed: false}],
    axes: [1.0000002, -1.0000002, NaN],
  }));
  assert.deepStrictEqual(f.buttons.map((b) => b.v), [1, 0]);
  assert.strictEqual(f.axes[0], 1);
  assert.strictEqual(f.axes[1], -1);
  assert.ok(Number.isNaN(f.axes[2]));
  // JSON sends NaN as null, which the bridge rejects (and counts).
  assert.strictEqual(JSON.parse(JSON.stringify(f)).axes[2], null);
});

test('buttons and axes are cut to the protocol limits', () => {
  const many = Array.from({length: 20}, () => ({value: 0, pressed: false}));
  const f = P.buildFrame(Object.assign({}, base, {buttons: many, axes: new Array(12).fill(0)}));
  assert.strictEqual(f.buttons.length, P.MAX_BUTTONS);
  assert.strictEqual(f.axes.length, P.MAX_AXES);
});

test('counters are sent as uint32', () => {
  const f = P.buildFrame(Object.assign({}, base, {seq: 4294967296 + 5, session: -1}));
  assert.strictEqual(f.seq, 5);
  assert.strictEqual(f.session, 4294967295);
});

test('press counter: hysteresis, one count per press', () => {
  const c = new P.PressCounter();
  const counts = [0, 0.5, 0.6, 0.9, 0.5, 0.31, 0.7, 0.3, 0.6, 0.2, 0.0].map((v) => c.update(v));
  // 0.6 presses; 0.5 and 0.31 stay pressed (no recount at 0.7); 0.3 releases; 0.6 presses again.
  assert.deepStrictEqual(counts, [0, 0, 1, 1, 1, 1, 1, 1, 2, 2, 2]);
});

test('press counter thresholds are the node defaults', () => {
  assert.strictEqual(P.SQUEEZE_ENGAGE, 0.6);
  assert.strictEqual(P.SQUEEZE_RELEASE, 0.3);
});

test('round trip: matched by seq, reported once', () => {
  const r = new P.RttTracker();
  r.sent(1, 100);
  r.sent(2, 114);
  assert.strictEqual(r.echoed(2, 130), 16);
  assert.strictEqual(r.echoed(2, 140), null);    // a repeat echo
  assert.strictEqual(r.echoed(99, 140), null);   // never sent
  assert.strictEqual(r.take(), 16);
  assert.strictEqual(r.take(), null);
  assert.strictEqual(r.last, 16);
});

test('the left controller goes in the frame when there is one', () => {
  assert.ok(!('left' in P.buildFrame(base)));
  assert.ok(!('left' in P.buildFrame(Object.assign({}, base, {left: null}))));
  const pressed = (p) => ({value: p ? 1 : 0, pressed: p});
  const f = P.buildFrame(Object.assign({}, base, {left: {axes: [0, 0, 0.5, -2],
    buttons: [pressed(false), pressed(false), pressed(false), pressed(false), pressed(true),
      pressed(false)]}}));
  // xr-standard: axes 2 and 3 the stick (clamped), buttons 1 = grip, 4 = X, 5 = Y.
  assert.deepStrictEqual(f.left, {stick: [0.5, -1], x: true, y: false, grip: 0});
  const held = (v) => P.buildFrame(Object.assign({}, base, {left: {axes: [0, 0, 0, 0],
    buttons: [pressed(false), {value: v, pressed: v > 0.5}]}})).left.grip;
  assert.strictEqual(held(0.8), 0.8);
  assert.strictEqual(held(1.7), 1);
  assert.strictEqual(held(undefined), 0);  // never NaN: the bridge would drop the frame
  assert.strictEqual(P.buildFrame(Object.assign({}, base, {left: {axes: [0, 0, 0, 0],
    buttons: []}})).left.grip, 0);
});

test('round trip: unanswered frames are forgotten', () => {
  const r = new P.RttTracker(2000);
  for (let i = 0; i < 1000; i++) {
    r.sent(i, i * 14);
  }
  assert.ok(r.sentAt.size <= 2000 / 14 + 2, 'kept ' + r.sentAt.size);
  assert.strictEqual(r.echoed(0, 14000), null);
});

test('rate over the last second', () => {
  const m = new P.RateMeter();
  for (let i = 0; i < 144; i++) {
    m.tick(i * 1000 / 72);
  }
  assert.ok(Math.abs(m.rate(2000) - 72) <= 1, String(m.rate(2000)));
  assert.strictEqual(m.rate(5000), 0);
});

test('backoff doubles to its cap and resets', () => {
  const b = new P.Backoff(250, 4000);
  assert.deepStrictEqual([1, 2, 3, 4, 5, 6].map(() => b.next()), [250, 500, 1000, 2000, 4000, 4000]);
  b.reset();
  assert.strictEqual(b.next(), 250);
});

test('bridge messages: the five kinds', () => {
  assert.deepStrictEqual(P.parseServerMessage('{"type":"hello","version":1}'),
    {type: 'hello', version: 1});
  assert.deepStrictEqual(P.parseServerMessage('{"type":"echo","seq":9}'), {type: 'echo', seq: 9});
  assert.deepStrictEqual(
    P.parseServerMessage('{"type":"feedback","event":7,"name":"FAULT","reason":"stale input"}'),
    {type: 'feedback', event: 7, name: 'FAULT', reason: 'stale input'});
  assert.deepStrictEqual(P.parseServerMessage('{"type":"bye","reason":"another page"}'),
    {type: 'bye', reason: 'another page'});
  assert.deepStrictEqual(P.parseServerMessage('{"type":"contact","level":0.4}'),
    {type: 'contact', level: 0.4});
  assert.deepStrictEqual(P.parseServerMessage('{"type":"contact","level":3}'),
    {type: 'contact', level: 1});   // kept in [0, 1]
});

test('bridge messages: anything else throws', () => {
  for (const bad of ['nope', '[]', 'null', '{"type":"echo"}', '{"type":"hello"}',
    '{"type":"feedback","event":1}', '{"type":"other"}', '{"type":"contact"}',
    '{"type":"contact","level":"0.5"}', '{"type":"contact","level":null}']) {
    assert.throws(() => P.parseServerMessage(bad), Error, bad);
  }
});

test('every feedback event has a pattern, a tone and a text', () => {
  const names = ['STARTED', 'DRAG_ACCEPTED', 'CALIBRATED', 'DRAG_REJECTED', 'ENGAGED', 'RELEASED',
    'FAULT', 'CLAMP_ON', 'CLAMP_OFF', 'STOPPED', 'ROTATION_LOCKED', 'ROTATION_UNLOCKED',
    'GRIPPER_CLOSED', 'GRIPPER_EMPTY', 'GRIPPER_OPENED', 'GRIPPER_FAILED', 'SPEED_CHANGED',
    'SPEED_LIMIT', 'FINE_ON', 'FINE_OFF', 'EPISODE_STARTED', 'EPISODE_STOPPED',
    'EPISODE_REFUSED', 'TRANSLATION_LOCKED', 'TRANSLATION_UNLOCKED'];
  assert.deepStrictEqual(Object.keys(P.HAPTICS).sort(), names.slice().sort());
  for (const n of names) {
    const d = P.describeEvent(n, '');
    assert.notStrictEqual(d.text, n, n + ' has no text');
    assert.notStrictEqual(d.tone, undefined);
  }
});

test('the patterns the operator must tell apart by feel differ', () => {
  const shape = (n) => JSON.stringify(P.HAPTICS[n].map((s) => [s[0] >= 0.9, s[1] >= 200]).concat(
    [P.HAPTICS[n].length]));
  const felt = ['STARTED', 'DRAG_ACCEPTED', 'CALIBRATED', 'DRAG_REJECTED', 'FAULT', 'STOPPED'];
  assert.strictEqual(new Set(felt.map(shape)).size, felt.length);
});

test('no two events feel the same', () => {
  const felt = Object.keys(P.HAPTICS).filter((n) => P.HAPTICS[n].length > 0);
  const patterns = felt.map((n) => JSON.stringify(P.HAPTICS[n]));
  assert.strictEqual(new Set(patterns).size, felt.length);
  // The Hand's failure is longer than a fault, so neither passes for the other.
  assert.ok(P.HAPTICS.GRIPPER_FAILED.length > P.HAPTICS.FAULT.length);
  // Lock and unlock are mirror images: tick-buzz and buzz-tick.
  assert.deepStrictEqual(P.HAPTICS.ROTATION_UNLOCKED.map((s) => s[1]),
    P.HAPTICS.ROTATION_LOCKED.map((s) => s[1]).reverse());
});

test('pattern schedule: pulses at their times, unknown is silent', () => {
  assert.deepStrictEqual(P.schedule('STARTED'), [
    {atMs: 0, intensity: 0.5, durationMs: 60}, {atMs: 150, intensity: 0.5, durationMs: 60}]);
  assert.deepStrictEqual(P.schedule('CLAMP_OFF'), []);
  assert.deepStrictEqual(P.schedule('NOT_AN_EVENT'), []);
  for (const n of Object.keys(P.HAPTICS)) {
    for (const p of P.schedule(n)) {
      assert.ok(p.intensity > 0 && p.intensity <= 1 && p.durationMs > 0, n);
    }
  }
});

test('contact: a steady buzz from a felt floor, silent at 0', () => {
  assert.strictEqual(P.contactPulse(0), null);
  assert.strictEqual(P.contactPulse(-1), null);
  assert.strictEqual(P.contactPulse(NaN), null);
  const light = P.contactPulse(0.01);
  const full = P.contactPulse(1);
  assert.ok(light.intensity >= 0.2 && light.intensity < 0.22, String(light.intensity));
  assert.strictEqual(full.intensity, 1);
  assert.ok(P.contactPulse(0.5).intensity > light.intensity);
  // Each pulse outlasts the bridge's 50 ms gap, so the buzz is continuous.
  assert.ok(full.durationMs > 50);
});

test('pattern length: the time contact waits for an event to finish', () => {
  assert.strictEqual(P.patternMs('STARTED'), 60 + 90 + 60);
  assert.strictEqual(P.patternMs('CLAMP_OFF'), 0);
  assert.strictEqual(P.patternMs('NOT_AN_EVENT'), 0);
});

test('an unknown event still shows its name', () => {
  assert.deepStrictEqual(P.describeEvent('NEW_THING', 'x'), {tone: 'idle', text: 'NEW_THING',
    reason: 'x'});
});

test('summary: the first problem wins', () => {
  const s = (o) => P.summarize(Object.assign({link: 'open', xr: 'ready', controller: false,
    pagePort: '8080'}, o));
  assert.strictEqual(s({xr: 'insecure', link: 'down'}).title, 'Open this page from localhost');
  assert.ok(s({xr: 'insecure'}).detail.includes('http://localhost:8080'));
  assert.ok(s({xr: 'insecure'}).detail.includes('tls_cert'));   // the Wi-Fi route
  assert.strictEqual(s({xr: 'none', link: 'down'}).title, 'No VR here');
  assert.strictEqual(s({xr: 'unsupported'}).title, 'No VR here');
  assert.strictEqual(s({link: 'mismatch'}).tone, 'bad');
  assert.strictEqual(s({link: 'replaced'}).title, 'Another page took over');
  assert.strictEqual(s({link: 'down', xr: 'running', controller: true}).title,
    'Bridge not reachable');
  assert.strictEqual(s({link: 'connecting'}).title, 'Bridge not reachable');
  assert.strictEqual(s({xr: 'running'}).title, 'Right controller not tracked');
  assert.strictEqual(s({xr: 'running', controller: true}).tone, 'live');
  assert.strictEqual(s({}).title, 'Ready');
  assert.strictEqual(s({xr: 'checking'}).tone, 'idle');
});

let failed = 0;
for (const [name, fn] of tests) {
  try {
    fn();
    console.log('PASS ' + name);
  } catch (err) {
    failed++;
    console.log('FAIL ' + name + '\n  ' + String(err.stack || err).split('\n').join('\n  '));
  }
}
console.log((tests.length - failed) + '/' + tests.length + ' tests passed');
process.exit(failed ? 1 : 0);
