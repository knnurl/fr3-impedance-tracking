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

// The page's pure parts: the frame it sends (the protocol is in
// fr3_teleop_bridge/protocol.py), the grip press count, the round trip, the
// reconnect delay, the bridge's messages, the vibration patterns and the
// status line. No DOM, no WebXR, no sockets, so node runs the same code in
// test/test_page_logic.js. A classic script, not a module: it loads from
// any server and in node 12 without flags.

(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) {
    module.exports = api;
  } else {
    root.TeleopPage = api;
  }
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  const PROTOCOL_VERSION = 1;
  const UINT32 = 4294967296;
  // xr-standard gamepad mapping, and the protocol's limits.
  const BUTTON_SQUEEZE = 1;
  const MAX_BUTTONS = 16;
  const MAX_AXES = 8;
  // The node's teleop_squeeze_engage / _release defaults (fr3_params.yaml).
  // The page counts a press with the same hysteresis, so a release and a
  // press that fall in a gap between frames still reach the node as one.
  const SQUEEZE_ENGAGE = 0.6;
  const SQUEEZE_RELEASE = 0.3;

  // Clamping keeps a float that rounds past its range (1.0000001) from
  // getting a whole frame rejected. NaN stays NaN: JSON sends it as null and
  // the bridge rejects the frame and counts it, which is the honest outcome.
  function clamp(v, lo, hi) {
    return Math.min(hi, Math.max(lo, v));
  }

  function buildFrame(s) {
    const tracked = !!s.pose && !s.emulated;
    let grip = null;
    if (s.pose) {
      const p = s.pose.position;
      const q = s.pose.orientation;
      grip = {p: [p.x, p.y, p.z], q: [q.x, q.y, q.z, q.w]};
    }
    const frame = {
      type: 'frame',
      session: s.session >>> 0,
      seq: s.seq >>> 0,
      t: s.t,
      space: s.space,
      resets: s.resets >>> 0,
      visibility: s.visibility,
      tracked: tracked,
      grip: grip,
      buttons: (s.buttons || []).slice(0, MAX_BUTTONS).map(function (b) {
        return {v: clamp(Number(b.value), 0, 1), p: !!b.pressed};
      }),
      axes: (s.axes || []).slice(0, MAX_AXES).map(function (a) {
        return clamp(Number(a), -1, 1);
      }),
      presses: s.presses >>> 0,
    };
    if (s.rttMs !== null && s.rttMs !== undefined) {
      frame.rtt_ms = s.rttMs;
    }
    // The left controller (xr-standard axes 2, 3; buttons 1 = grip, 4 = X,
    // 5 = Y): its stick nudges the tool, or with the grip held jogs the Hand;
    // Y starts or stops an EPISODE; X is sent, unused.
    if (s.left && s.left.axes && s.left.axes.length >= 4) {
      const b = s.left.buttons || [];
      frame.left = {
        stick: [clamp(Number(s.left.axes[2]), -1, 1), clamp(Number(s.left.axes[3]), -1, 1)],
        x: !!(b[4] && b[4].pressed),
        y: !!(b[5] && b[5].pressed),
        grip: b[1] && Number.isFinite(Number(b[1].value)) ? clamp(Number(b[1].value), 0, 1) : 0,
      };
    }
    return frame;
  }

  // Grip presses since the page loaded, judged once per XR frame.
  class PressCounter {
    constructor() {
      this.down = false;
      this.count = 0;
    }

    update(squeeze) {
      if (!this.down && squeeze >= SQUEEZE_ENGAGE) {
        this.down = true;
        this.count = (this.count + 1) % UINT32;
      } else if (this.down && squeeze <= SQUEEZE_RELEASE) {
        this.down = false;
      }
      return this.count;
    }
  }

  // Round trips from the bridge's echoes, on the page's own clock. Each is
  // reported once (take), so the bridge's percentiles count each once.
  class RttTracker {
    constructor(keepMs) {
      this.keepMs = keepMs || 2000;
      this.sentAt = new Map();
      this.last = null;      // the latest, for the screen
      this.pending = null;   // the latest not yet sent
    }

    take() {
      const v = this.pending;
      this.pending = null;
      return v;
    }

    sent(seq, nowMs) {
      this.sentAt.set(seq, nowMs);
      // Echoes that never come (a frame lost, a socket replaced) must not
      // pile up: forget anything older than keepMs. Map keeps insertion order.
      for (const [k, at] of this.sentAt) {
        if (nowMs - at <= this.keepMs) {
          break;
        }
        this.sentAt.delete(k);
      }
    }

    echoed(seq, nowMs) {
      const at = this.sentAt.get(seq);
      if (at === undefined) {
        return null;
      }
      this.sentAt.delete(seq);
      this.last = nowMs - at;
      this.pending = this.last;
      return this.last;
    }

    clear() {
      this.sentAt.clear();
      this.last = null;
      this.pending = null;
    }
  }

  // Frames per second over a sliding second, for the screen.
  class RateMeter {
    constructor() {
      this.times = [];
    }

    tick(nowMs) {
      this.times.push(nowMs);
      while (this.times.length && nowMs - this.times[0] > 1000) {
        this.times.shift();
      }
    }

    rate(nowMs) {
      while (this.times.length && nowMs - this.times[0] > 1000) {
        this.times.shift();
      }
      return this.times.length;
    }
  }

  // Reconnect delay: quick at first, then no more than maxMs apart.
  class Backoff {
    constructor(minMs, maxMs) {
      this.minMs = minMs || 250;
      this.maxMs = maxMs || 4000;
      this.nextMs = this.minMs;
    }

    next() {
      const d = this.nextMs;
      this.nextMs = Math.min(this.maxMs, this.nextMs * 2);
      return d;
    }

    reset() {
      this.nextMs = this.minMs;
    }
  }

  // One bridge message, checked. Throws on anything the page does not know.
  function parseServerMessage(text) {
    const m = JSON.parse(text);
    if (!m || typeof m !== 'object') {
      throw new Error('not an object');
    }
    switch (m.type) {
      case 'hello':
        if (!Number.isInteger(m.version)) {
          throw new Error('hello without a version');
        }
        return {type: 'hello', version: m.version};
      case 'echo':
        if (!Number.isInteger(m.seq)) {
          throw new Error('echo without a seq');
        }
        return {type: 'echo', seq: m.seq};
      case 'feedback':
        if (typeof m.name !== 'string') {
          throw new Error('feedback without a name');
        }
        return {type: 'feedback', event: m.event, name: m.name, reason: String(m.reason || '')};
      case 'contact':
        if (typeof m.level !== 'number' || !Number.isFinite(m.level)) {
          throw new Error('contact without a level');
        }
        return {type: 'contact', level: Math.min(1, Math.max(0, m.level))};
      case 'bye':
        return {type: 'bye', reason: String(m.reason || '')};
      default:
        throw new Error('unknown message type ' + JSON.stringify(m.type));
    }
  }

  // Vibration per feedback event: [intensity 0..1, on ms, off ms after].
  // The operator watches the arm, not a screen, so each must be told apart
  // by feel: one tick, two ticks, three ticks, a long buzz, a long double.
  const HAPTICS = {
    STARTED: [[0.5, 60, 90], [0.5, 60, 0]],                // two ticks: start the +X drag
    DRAG_ACCEPTED: [[0.6, 60, 0]],                         // one tick: now left and up
    CALIBRATED: [[0.4, 50, 70], [0.6, 50, 70], [0.8, 50, 0]],  // rising three: squeeze to drive
    DRAG_REJECTED: [[1.0, 350, 0]],                        // one long: do that drag again
    ENGAGED: [[0.3, 25, 0]],                               // a light click: the arm follows
    RELEASED: [[0.15, 20, 0]],                             // a fainter click: the arm holds
    FAULT: [[1.0, 250, 120], [1.0, 250, 0]],               // long double: held, let go of the grip
    CLAMP_ON: [[0.6, 150, 0]],                             // a buzz: the target is cut
    CLAMP_OFF: [],                                         // nothing: no news is good news
    STOPPED: [[0.7, 500, 0]],                              // one very long: TELEOP is over
    ROTATION_LOCKED: [[0.6, 40, 80], [0.6, 150, 0]],       // tick, then buzz: the tool keeps still
    ROTATION_UNLOCKED: [[0.6, 150, 80], [0.6, 40, 0]],     // buzz, then tick: it turns again
    GRIPPER_CLOSED: [[0.8, 120, 0]],                       // one firm pulse: it bit
    GRIPPER_EMPTY: [[0.8, 120, 100], [0.3, 40, 0]],        // firm, then faint: it bit on nothing
    GRIPPER_OPENED: [[0.5, 120, 0]],                       // one soft pulse: let go
    GRIPPER_FAILED: [[1.0, 250, 120], [1.0, 250, 120], [1.0, 250, 0]],  // long triple: the Hand failed
    SPEED_CHANGED: [[0.4, 30, 0]],                         // one short tick per step
    SPEED_LIMIT: [[0.7, 60, 60], [0.7, 60, 0]],            // two firm taps: no further that way
    FINE_ON: [[0.8, 250, 100], [0.8, 50, 0]],              // long, then short: fine
    FINE_OFF: [[0.6, 50, 0]],                              // one short: normal again
    EPISODE_STARTED: [[0.7, 80, 80], [0.7, 80, 0]],        // two firm: recording
    EPISODE_STOPPED: [[0.7, 400, 0]],                      // one long: stopped and saved
    EPISODE_REFUSED: [[1.0, 120, 60], [1.0, 120, 60], [1.0, 120, 0]],  // three hard: not done
    TRANSLATION_LOCKED: [[0.5, 40, 60], [0.5, 40, 0]],      // two quick ticks: turning only
    TRANSLATION_UNLOCKED: [[0.5, 40, 0]],                   // one tick: moving again
  };

  // A pattern as pulses at times from now, for setTimeout.
  function schedule(name) {
    const steps = HAPTICS[name] || [];
    const out = [];
    let at = 0;
    for (const [intensity, onMs, offMs] of steps) {
      out.push({atMs: at, intensity: intensity, durationMs: onMs});
      at += onMs + offMs;
    }
    return out;
  }

  // How long a pattern plays, ms: contact vibration waits until it is over.
  function patternMs(name) {
    const steps = HAPTICS[name] || [];
    return steps.reduce((ms, [, onMs, offMs]) => ms + onMs + offMs, 0);
  }

  // Contact: how hard the arm presses, 0 to 1, felt as a steady buzz. The
  // bridge sends it at 20 Hz, so each pulse outlasts the gap to the next and
  // the buzz is continuous; it fades within CONTACT_PULSE_MS of the last.
  // The lightest contact starts at CONTACT_FLOOR, so the onset is felt.
  const CONTACT_PULSE_MS = 70;
  const CONTACT_FLOOR = 0.2;
  function contactPulse(level) {
    if (!(level > 0)) {
      return null;
    }
    return {intensity: CONTACT_FLOOR + (1 - CONTACT_FLOOR) * Math.min(1, level),
      durationMs: CONTACT_PULSE_MS};
  }

  // How each event reads on the screen and in the headset's colour.
  const EVENT_TONE = {
    STARTED: 'info', DRAG_ACCEPTED: 'info', CALIBRATED: 'good', DRAG_REJECTED: 'warn',
    ENGAGED: 'live', RELEASED: 'good', FAULT: 'bad', CLAMP_ON: 'warn', CLAMP_OFF: 'live',
    STOPPED: 'idle', ROTATION_LOCKED: 'info', ROTATION_UNLOCKED: 'live', GRIPPER_CLOSED: 'good',
    GRIPPER_EMPTY: 'warn', GRIPPER_OPENED: 'good', GRIPPER_FAILED: 'bad',
    SPEED_CHANGED: 'info', SPEED_LIMIT: 'warn', FINE_ON: 'info', FINE_OFF: 'live',
    EPISODE_STARTED: 'live', EPISODE_STOPPED: 'good', EPISODE_REFUSED: 'bad',
    TRANSLATION_LOCKED: 'info', TRANSLATION_UNLOCKED: 'live',
  };
  const EVENT_TEXT = {
    STARTED: 'Calibrate: drag about 20 cm along the robot\'s +X',
    DRAG_ACCEPTED: 'Now drag about 20 cm to the robot\'s left and up',
    CALIBRATED: 'Calibrated: squeeze the grip to drive',
    DRAG_REJECTED: 'Drag rejected: do it again',
    ENGAGED: 'Driving: the arm follows the hand',
    RELEASED: 'Released: the arm holds',
    FAULT: 'Held: release the grip, then squeeze again',
    CLAMP_ON: 'Limited: the target is cut at a limit',
    CLAMP_OFF: 'Driving: no longer limited',
    STOPPED: 'TELEOP ended',
    ROTATION_LOCKED: 'Rotation locked: the tool keeps its orientation (A to unlock)',
    ROTATION_UNLOCKED: 'Rotation on: the tool turns with the hand',
    GRIPPER_CLOSED: 'Gripper closed on the part',
    GRIPPER_EMPTY: 'Gripper closed on nothing',
    GRIPPER_OPENED: 'Gripper open',
    GRIPPER_FAILED: 'Gripper failed: see why below',
    SPEED_CHANGED: 'Speed changed (stick up faster, down slower)',
    SPEED_LIMIT: 'Speed at its limit',
    FINE_ON: 'Fine mode: the arm moves a quarter as far (B to leave)',
    FINE_OFF: 'Normal scale again',
    EPISODE_STARTED: 'EPISODE recording (Y to stop)',
    EPISODE_STOPPED: 'EPISODE stopped and saved',
    EPISODE_REFUSED: 'EPISODE not done: see why below',
    TRANSLATION_LOCKED: 'Turning only, about the pivot (let go of A to move)',
    TRANSLATION_UNLOCKED: 'Moving again',
  };

  function describeEvent(name, reason) {
    return {
      tone: EVENT_TONE[name] || 'idle',
      text: EVENT_TEXT[name] || name,
      reason: reason || '',
    };
  }

  // The one line at the top of the page: what is wrong first, else what to do.
  // link: 'connecting' | 'open' | 'down' | 'replaced' | 'mismatch'
  // xr: 'checking' | 'none' | 'insecure' | 'unsupported' | 'ready' | 'running'
  function summarize(st) {
    if (st.xr === 'insecure') {
      return {tone: 'bad', title: 'Open this page from localhost',
        detail: 'WebXR needs a secure page. Run quest_usb.sh on the PC, then open ' +
          'http://localhost:' + st.pagePort + ' in the Quest Browser. Over Wi-Fi ' +
          '(no adb), start xr_bridge with tls_cert and tls_key and open the https ' +
          'address it prints.'};
    }
    if (st.xr === 'none' || st.xr === 'unsupported') {
      return {tone: 'bad', title: 'No VR here',
        detail: 'Open this page in the Quest Browser on the headset.'};
    }
    if (st.link === 'mismatch') {
      return {tone: 'bad', title: 'Page and bridge do not match',
        detail: 'Reload the page. If it persists, rebuild fr3_teleop.'};
    }
    if (st.link === 'replaced') {
      return {tone: 'warn', title: 'Another page took over',
        detail: 'Only one page drives at a time. Reconnect to take it back.'};
    }
    if (st.link !== 'open') {
      return {tone: 'bad', title: 'Bridge not reachable',
        detail: 'Start xr_bridge on the PC and run quest_usb.sh. Retrying.'};
    }
    if (st.xr === 'running') {
      if (!st.controller) {
        return {tone: 'warn', title: 'Right controller not tracked',
          detail: 'Wake it and keep it in view of the headset.'};
      }
      return {tone: 'live', title: 'Streaming',
        detail: 'Start TELEOP on the panel. Vibration tells you each step.'};
    }
    if (st.xr === 'ready') {
      return {tone: 'good', title: 'Ready',
        detail: 'Enter VR, then set the headset on its stand where it can see your right hand.'};
    }
    return {tone: 'idle', title: 'Checking for VR', detail: ''};
  }

  return {
    PROTOCOL_VERSION, BUTTON_SQUEEZE, MAX_BUTTONS, MAX_AXES, SQUEEZE_ENGAGE, SQUEEZE_RELEASE,
    HAPTICS, buildFrame, PressCounter, RttTracker, RateMeter, Backoff, parseServerMessage,
    schedule, patternMs, contactPulse, describeEvent, summarize,
  };
});
