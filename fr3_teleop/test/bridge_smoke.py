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

"""No-headset smoke test of xr_bridge: a scripted page into the real bridge.

    python3 fr3_teleop/test/bridge_smoke.py        # colcon test runs it

A scripted page speaks the protocol (fr3_teleop_bridge/protocol.py) to the
real xr_bridge over a real WebSocket, and the real teleop_node listens to
what comes out. It checks the page is served, the hello, an echo per frame,
every XrInput field, that teleop_node receives the frames (topic, type and
QoS all match), the link numbers, that bad frames are dropped without
dropping the page, feedback to the page, a second page taking over, that
nothing off loopback can connect, that a busy port fails loudly, a clean
shutdown, and the Wi-Fi route: https and wss with a self-signed certificate.

ISOLATED: ROS_DOMAIN_ID 89, loopback-only DDS, re-executing itself if
started anywhere else. Nothing here can reach a robot. Exit code 0 only if
every check passes.
"""

import asyncio
import http.client
import json
import os
import shutil
import signal
import socket
import ssl
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request

DOMAIN = '89'
HERE = os.path.dirname(os.path.abspath(__file__))
PARAMS_YAML = os.path.normpath(os.path.join(HERE, '..', '..', 'fr3_cell', 'config',
                                            'fr3_params.yaml'))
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

if os.environ.get('ROS_DOMAIN_ID') != DOMAIN or not os.environ.get('_FR3_BRIDGE_SMOKE'):
    fd, xml = tempfile.mkstemp(suffix='.xml', prefix='fr3_bridge_smoke_dds_')
    with os.fdopen(fd, 'w') as f:
        f.write(LO_ONLY)
    os.environ.update(ROS_DOMAIN_ID=DOMAIN, ROS_LOCALHOST_ONLY='0', _FR3_BRIDGE_SMOKE='1',
                      RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
                      CYCLONEDDS_URI='file://' + xml)
    os.execv(sys.executable, [sys.executable] + sys.argv)

import rclpy  # noqa: E402  (after the re-exec, so rclpy sees the isolated env)
from diagnostic_msgs.msg import DiagnosticStatus  # noqa: E402
from fr3_teleop.msg import TeleopFeedback, XrInput  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import Float64  # noqa: E402
import websockets  # noqa: E402


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def lan_ip():
    """This machine's first non-loopback address, or None."""
    out = subprocess.run(['hostname', '-I'], capture_output=True, text=True).stdout.split()
    return next((a for a in out if not a.startswith('127.') and ':' not in a), None)


class Watcher(Node):
    """What the bridge publishes, what teleop_node reports, and feedback to send."""

    def __init__(self):
        super().__init__('bridge_watcher')
        self.lock = threading.Lock()
        self.inputs = []
        self.link = {}
        self.links = []                # every link report, to judge the streaming ones
        self.teleop = {}
        self.create_subscription(XrInput, '/teleop_bridge/xr_input', self._input, 100)
        self.create_subscription(DiagnosticStatus, '/teleop_bridge/link', self._link, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(DiagnosticStatus, '/teleop_node/status', self._teleop, latched)
        self.feedback = self.create_publisher(TeleopFeedback, '/teleop_node/feedback', 10)
        self.haptic = self.create_publisher(Float64, '/teleop_node/haptic', 1)

    def _input(self, m):
        with self.lock:
            self.inputs.append(m)

    def _link(self, m):
        self.link = {kv.key: kv.value for kv in m.values}
        with self.lock:
            self.links.append(self.link)

    def _teleop(self, m):
        self.teleop = {kv.key: kv.value for kv in m.values}


def page_frame(seq, session=777, **over):
    f = {'type': 'frame', 'session': session, 'seq': seq, 't': 1000.0 + seq * 13.9,
         'space': 'local', 'resets': 0, 'visibility': 'visible', 'tracked': True,
         'grip': {'p': [0.1, 1.2, -0.3 - seq * 1e-4], 'q': [0.0, 0.0, 0.0, 1.0]},
         'buttons': [{'v': 0.25, 'p': False}, {'v': 1.0, 'p': True}, {'v': 0.0, 'p': False},
                     {'v': 0.0, 'p': True}, {'v': 1.0, 'p': True}, {'v': 0.0, 'p': False}],
         'axes': [0.0, 0.0, 0.5, -0.5], 'presses': 2, 'rtt_ms': 10.0}
    f.update(over)
    return json.dumps(f)


async def run_checks(check, w, ws_port, http_port, page_text):
    url = f'ws://127.0.0.1:{ws_port}'

    # The page is served, uncached.
    with urllib.request.urlopen(f'http://127.0.0.1:{http_port}/index.html', timeout=5) as r:
        body, cache = r.read().decode(), r.headers.get('Cache-Control')
    check('the page is served', body == page_text and cache == 'no-store', f'cache {cache}')

    async with websockets.connect(url) as ws:
        hello = json.loads(await asyncio.wait_for(ws.recv(), 5))
        check('hello on connect', hello == {'type': 'hello', 'version': 1}, str(hello))

        # Two seconds of frames at 72 Hz, each answered by its own echo.
        echoes = []

        async def read():
            async for raw in ws:
                echoes.append(json.loads(raw))

        reader = asyncio.ensure_future(read())
        sent = 0
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.0:
            sent += 1
            await ws.send(page_frame(sent))
            await asyncio.sleep(1 / 72)
        await asyncio.sleep(0.3)
        seqs = [e['seq'] for e in echoes if e.get('type') == 'echo']
        check('an echo for every frame, in order', seqs == list(range(1, sent + 1)),
              f'{len(seqs)} echoes for {sent} frames')
        with w.lock:
            got = list(w.inputs)
        check('every frame published as XrInput', len(got) == sent, f'{len(got)} of {sent}')
        m = got[-1] if got else None
        now = w.get_clock().now().nanoseconds * 1e-9
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 if m else 0.0
        fields_ok = m is not None and (
            m.xr_session == 777 and m.seq == sent
            and abs(m.headset_time_ms - (1000.0 + sent * 13.9)) < 1e-6
            and abs(m.grip.position.z - (-0.3 - sent * 1e-4)) < 1e-9
            and m.grip.orientation.w == 1.0 and m.tracked and m.visibility == 'visible'
            and abs(m.squeeze - 1.0) < 1e-6 and m.squeeze_presses == 2
            and abs(m.trigger - 0.25) < 1e-6 and m.button_a and not m.button_b
            and m.thumbstick_click and abs(m.thumbstick_x - 0.5) < 1e-6
            and abs(m.thumbstick_y + 0.5) < 1e-6 and len(m.button_values) == 6
            and list(m.button_pressed) == [False, True, False, True, True, False]
            and len(m.axes) == 4 and m.header.frame_id == 'xr_local')
        check('every XrInput field carries the page frame', fields_ok, str(m)[:200])
        check('stamped on arrival at the PC', m is not None and abs(now - stamp) < 2.0,
              f'{now - stamp:.3f} s old')
        age = float(w.teleop.get('input_age_s', 'nan'))
        check('teleop_node receives the frames (topic, type and QoS match)', age < 0.5,
              f'input_age_s {age}')
        with w.lock:
            streaming = [r for r in w.links if r.get('connected') == 'true'
                         and 50.0 <= float(r['rate_hz']) <= 80.0]
        check('link numbers while streaming: rate and the page round trip',
              any(float(r['rtt_p50_ms']) == 10.0 for r in streaming),
              f'{[(r["rate_hz"], r["rtt_p50_ms"]) for r in streaming]}')

        # Bad frames: dropped whole, counted, and the page stays connected.
        with w.lock:
            n0 = len(w.inputs)
        for bad in ('{"type": "frame", "seq": NaN}', page_frame(-1),
                    page_frame(9001, grip={'p': [0, 0], 'q': [0, 0, 0, 1]}), 'garbage'):
            await ws.send(bad)
        await ws.send(page_frame(sent + 1))
        await asyncio.sleep(0.3)
        with w.lock:
            new = w.inputs[n0:]
        check('bad frames are dropped and the page stays connected',
              len(new) == 1 and new[0].seq == sent + 1, f'{[i.seq for i in new]}')
        await asyncio.sleep(1.1)
        check('rejected frames are counted', int(w.link.get('rejected', '0')) >= 4,
              str(w.link.get('rejected')))

        # Feedback to the page.
        echoes.clear()
        w.feedback.publish(TeleopFeedback(event=TeleopFeedback.ENGAGED, reason='go'))
        await asyncio.sleep(0.5)
        fb = [e for e in echoes if e.get('type') == 'feedback']
        check('teleop feedback reaches the page',
              fb == [{'type': 'feedback', 'event': 5, 'name': 'ENGAGED', 'reason': 'go'}],
              str(fb))
        echoes.clear()
        w.haptic.publish(Float64(data=0.4))
        await asyncio.sleep(0.5)
        felt = [e for e in echoes if e.get('type') == 'contact']
        check('the contact level reaches the page', felt == [{'type': 'contact', 'level': 0.4}],
              str(felt))

        # A second page takes over; the first is told and closed.
        async with websockets.connect(url) as ws2:
            hello2 = json.loads(await asyncio.wait_for(ws2.recv(), 5))
            await asyncio.sleep(0.3)
            bye = [e for e in echoes if e.get('type') == 'bye']
            check('a second page takes over and the first is closed',
                  hello2.get('type') == 'hello' and len(bye) == 1 and reader.done(),
                  f'bye {bye}, first reader done {reader.done()}')
            await ws2.send(page_frame(1, session=888))
            await asyncio.sleep(0.3)
            with w.lock:
                last = w.inputs[-1]
            check("the new page's frames are published", last.xr_session == 888, str(last.seq))
        reader.cancel()

    # Nothing off loopback can connect.
    ip = lan_ip()
    if ip is None:
        check('not reachable off loopback (no LAN address to try)', True)
    else:
        with socket.socket() as s:
            s.settimeout(1.0)
            refused = s.connect_ex((ip, ws_port)) != 0
        check('not reachable off loopback', refused, f'tried {ip}:{ws_port}')


def tls_checks(check, bridge_exe, web, page_text, log_dir):
    """The Wi-Fi route: with tls_cert and tls_key, https and wss only."""
    if shutil.which('openssl') is None:
        check('https and wss (openssl makes the test certificate)', False, 'no openssl')
        return
    cert, key = os.path.join(log_dir, 'cert.pem'), os.path.join(log_dir, 'key.pem')
    subprocess.run(['openssl', 'req', '-x509', '-newkey', 'rsa:2048', '-nodes', '-days', '1',
                    '-subj', '/CN=127.0.0.1', '-keyout', key, '-out', cert],
                   check=True, capture_output=True)
    ws_port, http_port = free_port(), free_port()
    cmd = [bridge_exe, '--ros-args', '-p', f'ws_port:={ws_port}', '-p',
           f'http_port:={http_port}', '-p', f'web_dir:={web}', '-p', f'tls_cert:={cert}']
    half = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
    check('tls_cert without tls_key stops the bridge with an error',
          half.returncode == 1 and 'go together' in half.stdout + half.stderr,
          f'exit {half.returncode}')
    log_path = os.path.join(log_dir, 'xr_bridge_tls.out')
    with open(log_path, 'w') as log:
        bridge = subprocess.Popen(cmd + ['-p', f'tls_key:={key}'], stdout=log,
                                  stderr=subprocess.STDOUT)
    try:
        # The ready line is logged after the ports open; a Ctrl-C before it
        # would cut it (and leave a traceback), so wait for the line itself.
        for _ in range(100):
            with open(log_path) as f:
                if 'ready:' in f.read():
                    break
            time.sleep(0.1)
        trust_any = ssl.create_default_context()   # as the operator accepting the warning
        trust_any.check_hostname = False
        trust_any.verify_mode = ssl.CERT_NONE
        with urllib.request.urlopen(f'https://127.0.0.1:{http_port}/index.html', timeout=5,
                                    context=trust_any) as r:
            body = r.read().decode()
        check('https: the page is served', body == page_text)
        try:
            urllib.request.urlopen(f'http://127.0.0.1:{http_port}/index.html', timeout=5)
            plain = 'served'
        except (OSError, http.client.HTTPException) as e:
            plain = f'refused ({type(e).__name__})'
        check('https: the page is not served in the clear', plain.startswith('refused'), plain)

        async def hello_over_wss():
            async with websockets.connect(f'wss://127.0.0.1:{ws_port}', ssl=trust_any,
                                          open_timeout=5) as ws:
                return json.loads(await asyncio.wait_for(ws.recv(), 5))
        hello = asyncio.run(hello_over_wss())
        check('wss: hello on connect', hello == {'type': 'hello', 'version': 1}, str(hello))
    finally:
        bridge.send_signal(signal.SIGINT)
        try:
            bridge.wait(timeout=10)
        except subprocess.TimeoutExpired:
            bridge.kill()
    with open(log_path) as f:
        text = f.read()
    check('the ready line gives the https and wss addresses',
          'page https://localhost:' in text and 'WebSocket wss://localhost:' in text)
    check('a refused handshake is one log line, not a traceback',
          'page request from 127.0.0.1 failed' in text and 'Traceback' not in text)


def main():
    uri = os.environ.get('CYCLONEDDS_URI', '')
    if os.environ.get('ROS_DOMAIN_ID') != DOMAIN or 'fr3_bridge_smoke_dds_' not in uri:
        print('refusing: not on the isolated smoke-test domain')
        return 2
    print(f'isolated: ROS_DOMAIN_ID={DOMAIN}, loopback-only DDS ({uri[7:]})')
    bridge_exe, node_exe = os.path.join(LIB, 'xr_bridge'), os.path.join(LIB, 'teleop_node')
    if not (os.path.exists(bridge_exe) and os.path.exists(node_exe)):
        print(f'not built: {bridge_exe} / {node_exe}')
        return 2
    web = tempfile.mkdtemp(prefix='fr3_bridge_web_')
    page_text = '<!doctype html><title>test page</title>'
    with open(os.path.join(web, 'index.html'), 'w') as f:
        f.write(page_text)
    ws_port, http_port = free_port(), free_port()
    bridge_cmd = [bridge_exe, '--ros-args', '-p', f'ws_port:={ws_port}', '-p',
                  f'http_port:={http_port}', '-p', f'web_dir:={web}']
    log_dir = tempfile.mkdtemp(prefix='fr3_bridge_smoke_')
    bridge_log = open(os.path.join(log_dir, 'xr_bridge.out'), 'w')
    node_log = open(os.path.join(log_dir, 'teleop_node.out'), 'w')
    results = []

    def check(name, ok, detail=''):
        results.append(bool(ok))
        print(('PASS ' if ok else 'FAIL ') + name + (f'  [{detail}]' if detail else ''),
              flush=True)

    rclpy.init()
    w = Watcher()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(w)
    threading.Thread(target=executor.spin, daemon=True).start()
    bridge = subprocess.Popen(bridge_cmd, stdout=bridge_log, stderr=subprocess.STDOUT)
    node = subprocess.Popen([node_exe, '--ros-args', '--params-file', PARAMS_YAML],
                            stdout=node_log, stderr=subprocess.STDOUT)
    try:
        up = False
        for _ in range(100):
            with socket.socket() as s:
                if s.connect_ex(('127.0.0.1', ws_port)) == 0:
                    up = True
                    break
            time.sleep(0.1)
        check('bridge up', up and bridge.poll() is None)
        time.sleep(1.0)   # discovery between the bridge, teleop_node and the watcher
        asyncio.run(run_checks(check, w, ws_port, http_port, page_text))

        # A second bridge on the same ports must refuse to start, loudly.
        clash = subprocess.run(bridge_cmd, capture_output=True, text=True, timeout=30)
        check('a busy port stops a second bridge with an error',
              clash.returncode == 1 and 'cannot start' in clash.stdout + clash.stderr,
              f'exit {clash.returncode}')
        check('bridge alive throughout', bridge.poll() is None, f'exit {bridge.poll()}')
        bridge.send_signal(signal.SIGINT)
        try:
            code = bridge.wait(timeout=10)
        except subprocess.TimeoutExpired:
            code = None
        check('bridge stops cleanly on Ctrl-C', code == 0, f'exit {code}')
        tls_checks(check, bridge_exe, web, page_text, log_dir)
    finally:
        for p in (bridge, node):
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    p.kill()
        executor.shutdown()
        rclpy.shutdown()
        os.remove(uri[len('file://'):])
    print(f'{sum(results)}/{len(results)} checks passed (logs: {log_dir})')
    return 0 if all(results) else 1


if __name__ == '__main__':
    sys.exit(main())
