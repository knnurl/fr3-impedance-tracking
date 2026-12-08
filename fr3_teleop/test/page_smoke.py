#!/usr/bin/env python3
# Copyright 2026 Kaan Ural
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""No-headset smoke test of the WebXR page: the real page, in headless
Chromium with a fake WebXR system, through the real xr_bridge.

    python3 fr3_teleop/test/page_smoke.py [--shots DIR]   # colcon test runs it

The fake headset (FAKE_XR below) stands in for the Quest: one right
controller whose pose, grip, tracking, visibility and recentres the test
sets, and a vibration motor that records every pulse. Everything else is
real: the page's files as xr_bridge serves them, its WebSocket, the bridge's
parser and the XrInput it publishes. It checks the page shows what is wrong
before VR, that frames arrive at 72 Hz with every field right, the press
count, the round trip, recentres, visibility, a lost controller, vibration
per feedback event, a second page taking over, a bridge restart, the end of
a session, and that the page fits a phone and a desktop with no console
errors. --shots saves screenshots for review by eye.

What it cannot check: a real Quest's WebXR (its gamepad mapping, its
vibration API, its frame timing). That waits for the headset (M1).

ISOLATED: ROS_DOMAIN_ID 90, loopback-only DDS, re-executing itself if
started anywhere else. Nothing here can reach a robot. Exit code 0 only if
every check passes.
"""

import argparse
import asyncio
import json
import math
import os
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time

DOMAIN = '90'
HERE = os.path.dirname(os.path.abspath(__file__))
WEB = os.path.normpath(os.path.join(HERE, '..', 'web'))
try:
    from ament_index_python.packages import get_package_prefix
    LIB = os.path.join(get_package_prefix('fr3_teleop'), 'lib', 'fr3_teleop')
except Exception:                                          # noqa: BLE001 - reported at start
    LIB = ''
LO_ONLY = """<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS xmlns="https://cdds.io/config"><Domain id="any">
  <General><Interfaces><NetworkInterface name="lo"/></Interfaces>
    <AllowMulticast>false</AllowMulticast></General>
  <Discovery><ParticipantIndex>auto</ParticipantIndex>
    <MaxAutoParticipantIndex>40</MaxAutoParticipantIndex>
    <Peers><Peer address="localhost"/></Peers></Discovery>
</Domain></CycloneDDS>
"""

if os.environ.get('ROS_DOMAIN_ID') != DOMAIN or not os.environ.get('_FR3_PAGE_SMOKE'):
    fd, xml = tempfile.mkstemp(suffix='.xml', prefix='fr3_page_smoke_dds_')
    with os.fdopen(fd, 'w') as f:
        f.write(LO_ONLY)
    os.environ.update(ROS_DOMAIN_ID=DOMAIN, ROS_LOCALHOST_ONLY='0', _FR3_PAGE_SMOKE='1',
                      RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
                      CYCLONEDDS_URI='file://' + xml)
    os.execv(sys.executable, [sys.executable] + sys.argv)

import rclpy  # noqa: E402  (after the re-exec, so rclpy sees the isolated env)
from diagnostic_msgs.msg import DiagnosticStatus  # noqa: E402
from fr3_teleop.msg import TeleopFeedback, XrInput  # noqa: E402
from playwright.sync_api import sync_playwright  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import Float64  # noqa: E402
import websockets  # noqa: E402

# A Quest with one right controller (and a left one the page must ignore).
# window.__xr is the test's handle: its state is read every frame.
FAKE_XR = r"""
(() => {
  const W = window.__xr = {pulses: [], ar: false, session: null, ref: null, state: {
    pos: [0.1, 1.2, -0.3], q: [0, 0, 0, 1], squeeze: 0, trigger: 0, emulated: false,
    controller: true, visibility: 'visible'}};
  window.XRWebGLLayer = class { constructor() { this.framebuffer = null; } };
  function makeSession(mode) {
    const listeners = {};
    let ended = false;
    const ref = {l: [], addEventListener(t, f) { if (t === 'reset') this.l.push(f); },
      reset() { this.l.forEach((f) => f({})); }};
    const motor = {pulse(i, d) { W.pulses.push({i, d, t: performance.now()});
      return Promise.resolve(true); }};
    const button = (v) => ({value: v, pressed: v > 0.5});
    const pad = {get buttons() { return [button(W.state.trigger), button(W.state.squeeze),
      button(0), button(0), button(0), button(0), button(0)]; },
      axes: [0, 0, 0, 0], hapticActuators: [motor]};
    const right = {handedness: 'right', gripSpace: {}, targetRaySpace: {}, gamepad: pad};
    const left = {handedness: 'left', gripSpace: {}, targetRaySpace: {},
      gamepad: {buttons: [button(1), button(1)], axes: [], hapticActuators: []}};
    const s = {
      mode, renderState: {baseLayer: null},
      get visibilityState() { return W.state.visibility; },
      get inputSources() { return W.state.controller ? [left, right] : [left]; },
      updateRenderState(o) { Object.assign(this.renderState, o); },
      async requestReferenceSpace(t) {
        if (t !== 'local') throw new Error('no ' + t);
        W.ref = ref; return ref; },
      requestAnimationFrame(cb) {
        return ended ? 0 : setTimeout(() => { if (!ended) cb(performance.now(), frame); },
          1000 / 72); },
      addEventListener(t, f) { (listeners[t] = listeners[t] || []).push(f); },
      fire(t) { (listeners[t] || []).forEach((f) => f({})); },
      async end() { ended = true; W.session = null; s.fire('end'); },
    };
    const frame = {session: s, getPose(space) {
      if (space !== right.gripSpace) return null;
      const st = W.state;
      return {transform: {position: {x: st.pos[0], y: st.pos[1], z: st.pos[2], w: 1},
        orientation: {x: st.q[0], y: st.q[1], z: st.q[2], w: st.q[3]}},
        emulatedPosition: st.emulated}; }};
    return s;
  }
  Object.defineProperty(navigator, 'xr', {configurable: true, value: {
    async isSessionSupported(m) { return m === 'immersive-vr' || (m === 'immersive-ar' && W.ar); },
    async requestSession(m, opts) {
      if (W.session) throw new Error('a session is running');
      if (!opts || !(opts.requiredFeatures || []).includes('local')) throw new Error('no local');
      return (W.session = makeSession(m)); }}});
})();
"""


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def wait_until(fn, timeout=3.0, period=0.02):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        v = fn()
        if v:
            return v
        time.sleep(period)
    return fn()


class Watcher(Node):
    """What the bridge publishes, and feedback to send in teleop_node's place."""

    def __init__(self):
        super().__init__('page_watcher')
        self.lock = threading.Lock()
        self.inputs = []
        self.link = {}
        self.create_subscription(XrInput, '/teleop_bridge/xr_input', self._input, 1000)
        self.create_subscription(DiagnosticStatus, '/teleop_bridge/link', self._link, 10)
        self.feedback = self.create_publisher(TeleopFeedback, '/teleop_node/feedback', 10)
        self.haptic = self.create_publisher(Float64, '/teleop_node/haptic', 1)

    def _input(self, m):
        with self.lock:
            self.inputs.append((time.monotonic(), m))

    def _link(self, m):
        self.link = {kv.key: kv.value for kv in m.values}

    def count(self):
        with self.lock:
            return len(self.inputs)

    def since(self, n):
        with self.lock:
            return [m for _, m in self.inputs[n:]]

    def last(self):
        with self.lock:
            return self.inputs[-1][1] if self.inputs else None

    def send(self, event, reason=''):
        self.feedback.publish(TeleopFeedback(event=event, reason=reason))


class OtherVersionBridge:
    """A bridge from another protocol version, slow to say hello: the page
    must send nothing before the hello, then stop and not retry."""

    def __init__(self, port):
        self.port, self.connections, self.frames = port, 0, 0
        self.loop = asyncio.new_event_loop()
        self.stop = None
        ready = threading.Event()
        threading.Thread(target=self.loop.run_until_complete, args=(self._serve(ready),),
                         daemon=True).start()
        ready.wait(5.0)

    async def _serve(self, ready):
        self.stop = asyncio.Event()
        async with websockets.serve(self._handler, '127.0.0.1', self.port):
            ready.set()
            await self.stop.wait()

    async def _handler(self, ws, path=None):
        self.connections += 1
        await asyncio.sleep(1.0)
        await ws.send(json.dumps({'type': 'hello', 'version': 2}))
        try:
            async for raw in ws:
                if json.loads(raw).get('type') == 'frame':
                    self.frames += 1
        except websockets.exceptions.ConnectionClosed:
            pass

    def close(self):
        self.loop.call_soon_threadsafe(self.stop.set)


def start_bridge(exe, ws_port, http_port, log):
    return subprocess.Popen([exe, '--ros-args', '-p', f'ws_port:={ws_port}', '-p',
                             f'http_port:={http_port}', '-p', f'web_dir:={WEB}'],
                            stdout=log, stderr=subprocess.STDOUT)


def port_open(port):
    with socket.socket() as s:
        return s.connect_ex(('127.0.0.1', port)) == 0


def run_checks(check, w, pw, url, restart_bridge, shots):
    browser = pw.chromium.launch()
    console = []

    def new_page(fake=True, viewport=None):
        ctx = browser.new_context(viewport=viewport or {'width': 1280, 'height': 800})
        if fake:
            ctx.add_init_script(FAKE_XR)
        page = ctx.new_page()
        page.on('console', lambda m: console.append((m.type, m.text))
                if m.type in ('error', 'warning') else None)
        page.on('pageerror', lambda e: console.append(('pageerror', str(e))))
        return page

    def text(page, sel):
        return page.text_content(sel).strip()

    def shot(page, name):
        if shots:
            page.screenshot(path=os.path.join(shots, name + '.png'), full_page=True)

    def fits(page):
        return page.evaluate('document.documentElement.scrollWidth <= window.innerWidth')

    def xr(page, js):
        return page.evaluate(f'(() => {{ const W = window.__xr; {js} }})()')

    # ── no headset ─────────────────────────────────────────────────────
    bare = new_page(fake=False)
    bare.goto(url)
    check('the page is served and titled', bare.title() == 'FR3 Teleop', bare.title())
    # Headless Chromium has navigator.xr but no device: the honest answer.
    bare.wait_for_function("document.getElementById('hero-title').textContent !== "
                           "'Checking for VR'", timeout=5000)
    check('no headset: says so, Enter VR disabled',
          text(bare, '#hero-title') == 'No VR here' and bare.is_disabled('#enter-vr'),
          text(bare, '#hero-title'))
    bare.context.close()

    # ── ready ──────────────────────────────────────────────────────────
    page = new_page()
    page.goto(url)
    page.wait_for_function("document.getElementById('v-bridge').textContent === 'Connected'",
                           timeout=5000)
    check('fake headset: ready, bridge connected, Enter VR enabled',
          text(page, '#hero-title') == 'Ready' and page.is_enabled('#enter-vr'),
          text(page, '#hero-title'))
    check('no passthrough button when the headset offers none',
          page.is_hidden('#enter-ar'))
    shot(page, 'desktop_ready')

    # ── streaming ──────────────────────────────────────────────────────
    n0 = w.count()
    page.click('#enter-vr')
    got = wait_until(lambda: w.count() > n0 + 5, 3.0)
    check('Enter VR: frames reach the bridge as XrInput', got)
    page.wait_for_function("document.getElementById('hero-title').textContent === 'Streaming'",
                           timeout=3000)
    check('the page says it is streaming', text(page, '#hero-title') == 'Streaming')
    t0, c0 = time.monotonic(), w.count()
    time.sleep(2.0)
    burst = w.since(c0)
    rate = len(burst) / (time.monotonic() - t0)
    check('frames at the XR frame rate', 60 <= rate <= 80, f'{rate:.1f} Hz')
    seqs = [m.seq for m in burst]
    check('seq counts up by one, nothing lost',
          len(seqs) > 1 and all(b - a == 1 for a, b in zip(seqs, seqs[1:])),
          f'{seqs[:3]}...{seqs[-3:]}')
    m = burst[-1]
    check('one session id throughout', len({b.xr_session for b in burst}) == 1, m.xr_session)
    check('the right controller: pose, frame, tracked, visible',
          math.isclose(m.grip.position.x, 0.1, abs_tol=1e-6)
          and math.isclose(m.grip.position.y, 1.2, abs_tol=1e-6)
          and math.isclose(m.grip.position.z, -0.3, abs_tol=1e-6)
          and m.grip.orientation.w == 1.0 and m.header.frame_id == 'xr_local'
          and m.tracked and m.visibility == 'visible' and m.squeeze == 0.0,
          f'{m.grip.position} {m.header.frame_id} {m.tracked} {m.visibility}')
    check('headset time is the XR frame time, in ms',
          0 < burst[-1].headset_time_ms - burst[0].headset_time_ms < 2600)
    wait_until(lambda: w.link.get('rtt_p50_ms', 'nan') != 'nan', 3.0)
    rtt = float(w.link.get('rtt_p50_ms', 'nan'))
    check('the page reports its round trip', 0 <= rtt < 50, f'p50 {rtt} ms')
    page.wait_for_function(
        "document.getElementById('v-link').textContent.includes('ms round trip')", timeout=3000)
    check('the page shows rate and round trip', 'frames/s' in text(page, '#v-link'),
          text(page, '#v-link'))

    # ── the grip ───────────────────────────────────────────────────────
    for v in (1.0, 0.0, 1.0):
        xr(page, f'W.state.squeeze = {v};')
        time.sleep(0.1)
    last = wait_until(lambda: (w.last().squeeze == 1.0 and w.last().squeeze_presses == 2
                               and w.last()), 1.0)
    check('squeeze and two counted presses', bool(last),
          f'squeeze {w.last().squeeze}, presses {w.last().squeeze_presses}')
    xr(page, 'W.state.squeeze = 0.45;')   # inside the hysteresis band: still pressed
    time.sleep(0.1)
    xr(page, 'W.state.squeeze = 1.0;')
    time.sleep(0.1)
    check('a dip inside the hysteresis is not a press', w.last().squeeze_presses == 2,
          w.last().squeeze_presses)
    xr(page, 'W.state.squeeze = 0.0;')

    # ── tracking, recentres, visibility ────────────────────────────────
    xr(page, 'W.state.emulated = true;')
    ok = wait_until(lambda: not w.last().tracked, 1.0)
    page.wait_for_function("document.getElementById('hero-title').textContent === "
                           "'Right controller not tracked'", timeout=2000)
    check('an emulated pose is sent untracked, and the page says so', ok)
    xr(page, 'W.state.emulated = false; W.state.controller = false;')
    ok = wait_until(lambda: (not w.last().tracked and len(w.last().button_values) == 0), 1.0)
    check('no right controller: untracked, no buttons (the left one is ignored)', ok)
    xr(page, 'W.state.controller = true;')
    wait_until(lambda: w.last().tracked, 1.0)
    xr(page, 'W.ref.reset();')
    check('a recentre counts in space_resets', wait_until(lambda: w.last().space_resets == 1, 1.0))
    xr(page, "W.state.visibility = 'visible-blurred'; W.session.fire('visibilitychange');")
    ok = wait_until(lambda: w.last().visibility == 'visible-blurred', 1.0)
    check('visibility is sent, and the page shows the pause',
          ok and text(page, '#v-headset').startswith('Paused'), text(page, '#v-headset'))
    xr(page, "W.state.visibility = 'visible'; W.session.fire('visibilitychange');")

    # ── vibration ──────────────────────────────────────────────────────
    def pulses_after(js_t0):
        return xr(page, f'return W.pulses.filter((p) => p.t >= {js_t0});')

    t_js = page.evaluate('performance.now()')
    w.send(TeleopFeedback.STARTED, "calibrate: drag along the robot's +X")
    got = wait_until(lambda: len(pulses_after(t_js)) >= 2, 2.0)
    p = pulses_after(t_js)
    check('STARTED: two ticks, 150 ms apart',
          got and len(p) == 2 and [x['i'] for x in p] == [0.5, 0.5]
          and 120 <= p[1]['t'] - p[0]['t'] <= 250, p)
    check('the page shows the step', text(page, '#v-feedback').startswith('Calibrate'),
          text(page, '#v-feedback'))
    t_js = page.evaluate('performance.now()')
    w.send(TeleopFeedback.FAULT, 'stale input (0.31 s)')
    got = wait_until(lambda: len(pulses_after(t_js)) >= 2, 2.0)
    p = pulses_after(t_js)
    check('FAULT: a long double buzz, and the reason on screen',
          got and [(x['i'], x['d']) for x in p] == [(1.0, 250), (1.0, 250)]
          and text(page, '#v-reason') == 'stale input (0.31 s)', (p, text(page, '#v-reason')))
    time.sleep(0.5)
    t_js = page.evaluate('performance.now()')
    w.send(TeleopFeedback.CALIBRATED)
    time.sleep(0.03)
    w.send(TeleopFeedback.ENGAGED)
    time.sleep(0.5)
    p = pulses_after(t_js)
    check('a new event cuts the old pattern short',
          [x['i'] for x in p][-1] == 0.3 and 0.8 not in [x['i'] for x in p], p)

    # Contact: a steady buzz on the right controller, never over an event's pattern.
    def contact(level, n):
        for _ in range(n):
            w.haptic.publish(Float64(data=level))
            time.sleep(0.05)

    t_js = page.evaluate('performance.now()')
    contact(0.5, 6)
    time.sleep(0.1)
    p = pulses_after(t_js)
    check('contact at 0.5: a 70 ms pulse at 0.6 per message, so the buzz is steady',
          len(p) >= 5 and all(abs(x['i'] - 0.6) < 1e-9 and x['d'] == 70 for x in p), p)
    t_js = page.evaluate('performance.now()')
    w.send(TeleopFeedback.FAULT, 'pushing 30 N')
    time.sleep(0.05)
    contact(0.5, 5)                              # within FAULT's 620 ms pattern
    time.sleep(0.6)
    p = pulses_after(t_js)
    check('contact waits while an event pattern plays',
          [(x['i'], x['d']) for x in p] == [(1.0, 250), (1.0, 250)], p)
    t_js = page.evaluate('performance.now()')
    contact(0.0, 3)
    time.sleep(0.1)
    check('contact at 0 is silent', pulses_after(t_js) == [], pulses_after(t_js))
    # M6's events cross the real bridge by name, and the page knows them.
    w.send(TeleopFeedback.GRIPPER_EMPTY, 'closed on nothing (0.4 mm)')
    time.sleep(0.3)
    check('a gripper event reaches the page by name, with its reason',
          text(page, '#v-feedback') == 'Gripper closed on nothing'
          and 'closed on nothing (0.4 mm)' in text(page, '#v-reason'),
          (text(page, '#v-feedback'), text(page, '#v-reason')))
    for event in (TeleopFeedback.DRAG_ACCEPTED, TeleopFeedback.DRAG_REJECTED,
                  TeleopFeedback.RELEASED, TeleopFeedback.CLAMP_ON, TeleopFeedback.CLAMP_OFF,
                  TeleopFeedback.ROTATION_LOCKED, TeleopFeedback.ROTATION_UNLOCKED,
                  TeleopFeedback.GRIPPER_CLOSED, TeleopFeedback.GRIPPER_OPENED,
                  TeleopFeedback.GRIPPER_FAILED, TeleopFeedback.STOPPED):
        w.send(event)
        time.sleep(0.05)
    time.sleep(0.3)
    check('every event is shown', text(page, '#v-feedback') == 'TELEOP ended',
          text(page, '#v-feedback'))
    shot(page, 'desktop_streaming')
    errors_steady = list(console)

    # ── a second page ──────────────────────────────────────────────────
    other = new_page()
    other.goto(url)
    page.wait_for_function("document.getElementById('hero-title').textContent === "
                           "'Another page took over'", timeout=3000)
    check('a second page takes over; the first says so and offers Reconnect',
          page.is_visible('#reconnect'))
    n = w.count()
    time.sleep(0.5)
    check('the replaced page sends nothing', w.count() == n, f'{w.count() - n} frames')
    session_before = w.last().xr_session
    seq_before = w.last().seq
    page.click('#reconnect')
    check('Reconnect takes it back', wait_until(lambda: w.count() > n + 10, 3.0))
    other.wait_for_function("document.getElementById('hero-title').textContent === "
                            "'Another page took over'", timeout=3000)
    other.context.close()

    # ── the bridge restarts ────────────────────────────────────────────
    restart_bridge(stop=True)
    page.wait_for_function("document.getElementById('hero-title').textContent === "
                           "'Bridge not reachable'", timeout=3000)
    check('bridge gone: the page says so', True)
    shot(page, 'desktop_bridge_down')
    restart_bridge(stop=False)
    n = w.count()
    check('bridge back: the page reconnects by itself',
          wait_until(lambda: w.count() > n + 10, 8.0))
    after = w.last()
    check('same session, seq carried on', after.xr_session == session_before
          and after.seq > seq_before, f'{after.xr_session} {after.seq}')

    # ── the session ends ───────────────────────────────────────────────
    xr(page, 'W.session.end();')
    time.sleep(0.2)
    n = w.count()
    time.sleep(0.5)
    check('session ended: frames stop', w.count() == n)
    check('and the page says so, ready to enter again',
          text(page, '#hero-title') == 'Ready' and 'VR ended' in text(page, '#hero-detail')
          and page.is_enabled('#enter-vr'), text(page, '#hero-detail'))
    page.click('#enter-vr')
    check('a new session has a new id',
          wait_until(lambda: w.count() > n and w.last().xr_session != session_before, 3.0))

    # ── layout ─────────────────────────────────────────────────────────
    check('desktop: no sideways scroll', fits(page))
    page.context.close()

    # ── a bridge from another version ──────────────────────────────────
    port = free_port()
    stranger = OtherVersionBridge(port)
    odd = new_page()
    odd.goto(url.split('?')[0] + f'?ws={port}')
    odd.wait_for_function("!document.getElementById('enter-vr').disabled", timeout=3000)
    odd.click('#enter-vr')   # in VR before the hello arrives
    odd.wait_for_function("document.getElementById('hero-title').textContent === "
                          "'Page and bridge do not match'", timeout=4000)
    time.sleep(1.0)
    check('another protocol version: nothing sent, said so, no retrying',
          stranger.frames == 0 and stranger.connections == 1 and odd.is_visible('#reconnect'),
          f'{stranger.frames} frames, {stranger.connections} connections')
    stranger.close()
    odd.context.close()
    check('and the console says which versions', any(
        t == 'error' and 'protocol 2, page 1' in m for t, m in console), console[-3:])
    phone = new_page(viewport={'width': 390, 'height': 844})
    phone.goto(url)
    phone.wait_for_function("document.getElementById('v-bridge').textContent === 'Connected'",
                            timeout=5000)
    check('phone width: no sideways scroll', fits(phone))
    box = phone.locator('#enter-vr').bounding_box()
    row = phone.locator('.actions').bounding_box()
    check('phone width: Enter VR spans its row and is a big target',
          box['width'] == row['width'] and box['height'] >= 56, (box, row))
    shot(phone, 'phone_ready')
    phone.context.close()

    check('no console errors or warnings while it worked', not errors_steady, errors_steady)
    browser.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--shots', help='save screenshots here (outside the repo)')
    args = ap.parse_args()
    uri = os.environ.get('CYCLONEDDS_URI', '')
    if os.environ.get('ROS_DOMAIN_ID') != DOMAIN or 'fr3_page_smoke_dds_' not in uri:
        print('refusing: not on the isolated smoke-test domain')
        return 2
    print(f'isolated: ROS_DOMAIN_ID={DOMAIN}, loopback-only DDS ({uri[7:]})')
    exe = os.path.join(LIB, 'xr_bridge')
    if not os.path.exists(exe):
        print(f'not built: {exe}')
        return 2
    if args.shots:
        os.makedirs(args.shots, exist_ok=True)
    ws_port, http_port = free_port(), free_port()
    url = f'http://localhost:{http_port}/?ws={ws_port}'
    log_dir = tempfile.mkdtemp(prefix='fr3_page_smoke_')
    log = open(os.path.join(log_dir, 'xr_bridge.out'), 'w')
    results = []

    def check(name, ok, detail=''):
        results.append(bool(ok))
        print(('PASS ' if ok else 'FAIL ') + name + (f'  [{detail}]' if detail and not ok else ''),
              flush=True)

    rclpy.init()
    w = Watcher()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(w)
    threading.Thread(target=executor.spin, daemon=True).start()
    bridge = [start_bridge(exe, ws_port, http_port, log)]

    def restart_bridge(stop):
        if stop:
            bridge[0].send_signal(signal.SIGINT)
            bridge[0].wait(timeout=10)
        else:
            bridge[0] = start_bridge(exe, ws_port, http_port, log)
            wait_until(lambda: port_open(ws_port), 10.0, 0.1)

    try:
        check('bridge up', wait_until(lambda: port_open(ws_port), 10.0, 0.1))
        time.sleep(1.0)   # discovery between the bridge and the watcher
        with sync_playwright() as pw:
            run_checks(check, w, pw, url, restart_bridge, args.shots)
        check('bridge alive at the end', bridge[0].poll() is None, f'exit {bridge[0].poll()}')
    except Exception as e:                                 # noqa: BLE001 - reported as a failure
        check(f'ran to the end ({type(e).__name__}: {e})', False)
    finally:
        if bridge[0].poll() is None:
            bridge[0].send_signal(signal.SIGINT)
            try:
                bridge[0].wait(timeout=10)
            except subprocess.TimeoutExpired:
                bridge[0].kill()
        executor.shutdown()
        rclpy.shutdown()
        os.remove(uri[len('file://'):])
    print(f'{sum(results)}/{len(results)} checks passed (logs: {log_dir})')
    return 0 if all(results) else 1


if __name__ == '__main__':
    sys.exit(main())
