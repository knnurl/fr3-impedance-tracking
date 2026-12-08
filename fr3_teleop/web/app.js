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

// The teleop page in the Quest Browser: one frame of the right controller
// per XR frame to xr_bridge, and the node's feedback back as vibration.
// The rules live in page_logic.js; this file wires them to the DOM, the
// WebSocket and WebXR.
//
// It never decides anything about motion. When it stops sending (page
// closed, headset asleep, socket down), teleop_node's heartbeat holds the arm.

(function () {
  'use strict';
  const P = window.TeleopPage;

  const query = new URLSearchParams(location.search);
  const WS_PORT = Number(query.get('ws')) || 8765;
  // A page served over https (Wi-Fi, no adb) may only open a wss socket.
  const WS_SCHEME = location.protocol === 'https:' ? 'wss://' : 'ws://';
  const WS_URL = WS_SCHEME + (location.hostname || 'localhost') + ':' + WS_PORT;
  const PAGE_PORT = location.port || '8080';
  // A frame is skipped, not queued, once this much is waiting in the socket:
  // a late frame is worse than a lost one, and the bridge counts lost ones.
  const SEND_QUEUE_MAX_BYTES = 8192;
  // Dim, so a headset that is worn shows the state without dazzling.
  const TONE_RGB = {
    idle: [0.06, 0.07, 0.09], info: [0.03, 0.07, 0.16], good: [0.03, 0.12, 0.07],
    live: [0.02, 0.16, 0.12], warn: [0.18, 0.11, 0.01], bad: [0.2, 0.03, 0.03],
  };

  const $ = (id) => document.getElementById(id);
  const ui = {
    hero: $('hero'), heroTitle: $('hero-title'), heroDetail: $('hero-detail'),
    actions: $('actions'), enterVr: $('enter-vr'), enterAr: $('enter-ar'),
    reconnect: $('reconnect'),
    where: $('where'),
    rows: {
      bridge: [$('row-bridge'), $('v-bridge')], headset: [$('row-headset'), $('v-headset')],
      controller: [$('row-controller'), $('v-controller')], link: [$('row-link'), $('v-link')],
      feedback: [$('row-feedback'), $('v-feedback')],
    },
    reason: $('v-reason'),
  };

  const state = {
    link: 'connecting', retryAt: 0, xr: 'checking', modes: {vr: false, ar: false},
    controller: false, squeeze: 0, haptics: null, event: null, note: '',
  };
  const rtt = new P.RttTracker();
  const rate = new P.RateMeter();
  const presses = new P.PressCounter();
  const backoff = new P.Backoff(250, 4000);
  let seq = 0;
  let ws = null;
  let retryTimer = null;
  let xr = null;            // the running session and what it needs
  let hapticTimers = [];
  let patternUntil = 0;   // performance.now() when the playing event pattern ends

  // ── the bridge ─────────────────────────────────────────────────────────

  function connect() {
    clearTimeout(retryTimer);
    if (ws) {
      ws.onclose = null;
      ws.close();
    }
    state.link = 'connecting';
    const sock = new WebSocket(WS_URL);
    ws = sock;
    sock.onmessage = (e) => onMessage(sock, e.data);
    // onerror carries no detail in browsers; onclose always follows it.
    sock.onclose = () => {
      if (ws !== sock) {
        return;
      }
      ws = null;
      rtt.clear();
      if (state.link === 'replaced' || state.link === 'mismatch') {
        render();
        return;   // retrying would only take the link back, or fail again
      }
      state.link = 'down';
      const delay = backoff.next();
      state.retryAt = performance.now() + delay;
      retryTimer = setTimeout(connect, delay);
      render();
    };
    render();
  }

  function onMessage(sock, text) {
    let m;
    try {
      m = P.parseServerMessage(text);
    } catch (err) {
      console.warn('ignored a message from the bridge: ' + err.message);
      return;
    }
    if (m.type === 'echo') {
      rtt.echoed(m.seq, performance.now());
      return;
    }
    if (m.type === 'hello') {
      if (m.version !== P.PROTOCOL_VERSION) {
        console.error('bridge speaks protocol ' + m.version + ', page ' + P.PROTOCOL_VERSION);
        state.link = 'mismatch';
        sock.close();
      } else {
        state.link = 'open';
        backoff.reset();
      }
    } else if (m.type === 'bye') {
      state.link = 'replaced';
      state.note = m.reason;
    } else if (m.type === 'feedback') {
      state.event = P.describeEvent(m.name, m.reason);
      vibrate(m.name);
    } else if (m.type === 'contact') {
      feel(m.level);
      return;   // 20 Hz: nothing on the screen changes
    }
    render();
  }

  function send(frame) {
    if (!ws || state.link !== 'open') {
      return;
    }
    if (ws.bufferedAmount > SEND_QUEUE_MAX_BYTES) {
      return;   // seq still moves on, so the bridge counts this frame as lost
    }
    const now = performance.now();
    ws.send(JSON.stringify(frame));
    rtt.sent(frame.seq, now);
    rate.tick(now);
  }

  // ── WebXR ──────────────────────────────────────────────────────────────

  async function supported(mode) {
    try {
      return await navigator.xr.isSessionSupported(mode);
    } catch (err) {
      console.warn(mode + ' not available: ' + err.message);
      return false;
    }
  }

  async function checkXr() {
    if (!window.isSecureContext) {
      state.xr = 'insecure';
    } else if (!navigator.xr) {
      state.xr = 'none';
    } else {
      state.modes = {vr: await supported('immersive-vr'), ar: await supported('immersive-ar')};
      state.xr = state.modes.vr || state.modes.ar ? 'ready' : 'unsupported';
    }
    render();
  }

  async function enter(mode) {
    state.note = '';
    let session;
    try {
      session = await navigator.xr.requestSession(mode, {requiredFeatures: ['local']});
    } catch (err) {
      state.note = 'The headset refused the session: ' + err.message;
      render();
      return;
    }
    try {
      // Frames only run with a layer to draw on; it shows the state's colour.
      const gl = document.createElement('canvas').getContext('webgl', {xrCompatible: true});
      if (!gl) {
        throw new Error('no WebGL');
      }
      session.updateRenderState({baseLayer: new XRWebGLLayer(session, gl)});
      const space = await session.requestReferenceSpace('local');
      const id = crypto.getRandomValues(new Uint32Array(1))[0];
      const run = {session, gl, space, id, resets: 0, source: null,
        passthrough: mode === 'immersive-ar'};
      xr = run;
      // A recentre moves the space under the hand: the node calibrates again.
      space.addEventListener('reset', () => {
        run.resets = (run.resets + 1) >>> 0;
      });
      session.addEventListener('end', () => {
        xr = null;
        state.xr = 'ready';
        state.controller = false;
        state.note = 'VR ended. Enter again to keep driving; the arm holds meanwhile.';
        render();
      });
      session.addEventListener('visibilitychange', render);
      session.requestAnimationFrame(onXrFrame);
      state.xr = 'running';
    } catch (err) {
      state.note = 'Could not start VR: ' + err.message;
      session.end();
    }
    render();
  }

  function rightController(session) {
    for (const s of session.inputSources) {
      if (s.handedness === 'right' && s.gamepad && s.gripSpace) {
        return s;
      }
    }
    return null;
  }

  // The left controller's gamepad (its stick nudges the tool; X and Y), or null.
  function leftPad(session) {
    for (const s of session.inputSources) {
      if (s.handedness === 'left' && s.gamepad) {
        return {axes: s.gamepad.axes, buttons: s.gamepad.buttons};
      }
    }
    return null;
  }

  function onXrFrame(t, frame) {
    const session = frame.session;
    session.requestAnimationFrame(onXrFrame);
    if (!xr || xr.session !== session) {
      return;
    }
    const source = rightController(session);
    xr.source = source;
    const pose = source ? frame.getPose(source.gripSpace, xr.space) : null;
    const pad = source ? source.gamepad : null;
    const grip = pad && pad.buttons[P.BUTTON_SQUEEZE];
    state.squeeze = grip ? grip.value : 0;
    state.controller = !!pose && !pose.emulatedPosition;
    send(P.buildFrame({
      session: xr.id, seq: seq, t: t, space: 'local', resets: xr.resets,
      visibility: session.visibilityState,
      pose: pose ? pose.transform : null, emulated: pose ? pose.emulatedPosition : false,
      buttons: pad ? pad.buttons : [], axes: pad ? pad.axes : [],
      presses: presses.update(state.squeeze), rttMs: rtt.take(),
      left: leftPad(session),
    }));
    seq = (seq + 1) >>> 0;
    paint(session);
  }

  function paint(session) {
    const gl = xr.gl;
    const layer = session.renderState.baseLayer;
    const rgb = TONE_RGB[headsetTone()];
    gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
    if (xr.passthrough) {
      gl.clearColor(0, 0, 0, 0);   // see the robot through the cameras
    } else {
      gl.clearColor(rgb[0], rgb[1], rgb[2], 1);
    }
    gl.clear(gl.COLOR_BUFFER_BIT);
  }

  function headsetTone() {
    if (state.link !== 'open' || !state.controller) {
      return 'bad';
    }
    return state.event ? state.event.tone : 'idle';
  }

  // ── vibration ──────────────────────────────────────────────────────────

  // The right controller's actuator, as one function of (intensity, ms); null if none.
  function actuator() {
    const pad = xr && xr.source && xr.source.gamepad;
    if (!pad) {
      return null;
    }
    const pulse = pad.hapticActuators && pad.hapticActuators[0] &&
      pad.hapticActuators[0].pulse ? pad.hapticActuators[0] : null;
    const rumble = !pulse && pad.vibrationActuator && pad.vibrationActuator.playEffect ?
      pad.vibrationActuator : null;
    state.haptics = !!(pulse || rumble);
    if (!state.haptics) {
      return null;
    }
    return (intensity, ms) => {
      const done = pulse ? pulse.pulse(intensity, ms) :
        rumble.playEffect('dual-rumble', {duration: ms,
          strongMagnitude: intensity, weakMagnitude: intensity});
      Promise.resolve(done).catch((err) => console.warn('vibration failed: ' + err.message));
    };
  }

  function vibrate(name) {
    hapticTimers.forEach(clearTimeout);   // a new event cuts the old pattern short
    hapticTimers = [];
    patternUntil = performance.now() + P.patternMs(name);
    const play = actuator();
    if (!play) {
      return;
    }
    for (const p of P.schedule(name)) {
      hapticTimers.push(setTimeout(() => play(p.intensity, p.durationMs), p.atMs));
    }
  }

  // Contact, between event patterns: an event is news, so it is never buzzed over.
  function feel(level) {
    const p = P.contactPulse(level);
    if (!p || performance.now() < patternUntil) {
      return;
    }
    const play = actuator();
    if (play) {
      play(p.intensity, p.durationMs);
    }
  }

  // ── the screen ─────────────────────────────────────────────────────────

  function setText(el, text) {
    if (el.textContent !== text) {
      el.textContent = text;
    }
  }

  function setRow(name, tone, text) {
    const [row, value] = ui.rows[name];
    row.dataset.tone = tone;
    setText(value, text);
  }

  function render() {
    const now = performance.now();
    const s = P.summarize({link: state.link, xr: state.xr, controller: state.controller,
      pagePort: PAGE_PORT});
    ui.hero.dataset.tone = s.tone;
    setText(ui.heroTitle, s.title);
    setText(ui.heroDetail, state.note || s.detail);

    const canEnter = state.xr === 'ready';
    const inVr = state.xr === 'running';
    ui.enterVr.disabled = !(canEnter && state.modes.vr);
    ui.enterVr.hidden = inVr || (state.modes.ar && !state.modes.vr);
    ui.enterAr.hidden = inVr || !state.modes.ar;
    ui.enterAr.disabled = !canEnter;
    ui.reconnect.hidden = !(state.link === 'replaced' || state.link === 'mismatch');
    ui.actions.hidden = ui.enterVr.hidden && ui.enterAr.hidden && ui.reconnect.hidden;

    const link = {
      open: ['good', 'Connected'],
      connecting: ['idle', 'Connecting'],
      down: ['bad', 'Not reachable, retrying in ' +
        Math.max(0, Math.ceil((state.retryAt - now) / 1000)) + ' s'],
      replaced: ['warn', 'Another page took over'],
      mismatch: ['bad', 'Protocol mismatch'],
    }[state.link];
    setRow('bridge', link[0], link[1]);

    const headset = {
      checking: ['idle', 'Checking'],
      insecure: ['bad', 'Not a secure page'],
      none: ['bad', 'No WebXR in this browser'],
      unsupported: ['bad', 'No headset found'],
      ready: ['good', state.modes.ar ? 'Ready (VR and passthrough)' : 'Ready'],
      running: ['live', xr && xr.passthrough ? 'In passthrough' : 'In VR'],
    }[state.xr];
    if (state.xr === 'running' && xr && xr.session.visibilityState !== 'visible') {
      headset[0] = 'warn';
      headset[1] = 'Paused (' + xr.session.visibilityState + ')';
    }
    setRow('headset', headset[0], headset[1]);

    if (state.xr !== 'running') {
      setRow('controller', 'idle', 'Shown in VR');
    } else if (!state.controller) {
      setRow('controller', 'bad', 'Right controller not tracked');
    } else {
      setRow('controller', 'good', 'Tracked, grip ' + state.squeeze.toFixed(2) +
        (state.haptics === false ? ', no vibration' : ''));
    }

    if (state.xr === 'running' && state.link === 'open') {
      const ms = rtt.last === null ? 'no echo yet' :
        rtt.last.toFixed(rtt.last < 10 ? 1 : 0) + ' ms round trip';
      setRow('link', 'good', rate.rate(now) + ' frames/s, ' + ms);
    } else {
      setRow('link', 'idle', 'Not streaming');
    }

    if (state.event) {
      setRow('feedback', state.event.tone, state.event.text);
      setText(ui.reason, state.event.reason);
    } else {
      setRow('feedback', 'idle', 'Nothing yet');
      setText(ui.reason, '');
    }
  }

  // ── start ──────────────────────────────────────────────────────────────

  ui.where.textContent = WS_URL.replace(WS_SCHEME, '');
  ui.enterVr.addEventListener('click', () => enter('immersive-vr'));
  ui.enterAr.addEventListener('click', () => enter('immersive-ar'));
  ui.reconnect.addEventListener('click', () => {
    state.note = '';
    backoff.reset();
    connect();
  });
  window.addEventListener('pagehide', () => {
    if (ws) {
      ws.onclose = null;
      ws.close();
    }
  });
  setInterval(render, 250);
  connect();
  checkXr();
})();
