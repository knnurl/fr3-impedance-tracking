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

"""No-robot smoke test of the cell viewer: the real cell_view and its page in
headless Chromium, with fake cameras and a fake cell.

    python3 fr3_cell/cell/view_smoke.py [--shots DIR]     # colcon test runs it

Two MJPEG servers (roscam/mjpeg.py, the code the real cameras use) stand in
for the D405 and the ZED, one streaming and one "not connected"; a node
publishes robot state, joint states, an equilibrium, teleop's status and the
headset link. It checks every readout, the camera tiles, a joint near its
limit, two sessions at once, a stale robot state, a camera stream that goes
away and comes back, cell_view going away and coming back, the layout at
1920 and 1280 px, and no console errors while all is well. --shots saves
screenshots for review by eye.

ISOLATED: ROS_DOMAIN_ID 92, loopback-only DDS, re-executing itself if
started anywhere else. Nothing here can reach a robot. Exit code 0 only if
every check passes.
"""

import argparse
import os
import pathlib
import socket
import subprocess
import sys
import tempfile
import threading
import time

DOMAIN = '92'
HERE = pathlib.Path(__file__).resolve().parent
PARAMS_YAML = HERE.parent / 'config' / 'fr3_params.yaml'
LO_ONLY = """<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS xmlns="https://cdds.io/config"><Domain id="any">
  <General><Interfaces><NetworkInterface name="lo"/></Interfaces>
    <AllowMulticast>false</AllowMulticast></General>
  <Discovery><ParticipantIndex>auto</ParticipantIndex>
    <MaxAutoParticipantIndex>40</MaxAutoParticipantIndex>
    <Peers><Peer address="localhost"/></Peers></Discovery>
</Domain></CycloneDDS>
"""

if os.environ.get('ROS_DOMAIN_ID') != DOMAIN or not os.environ.get('_FR3_VIEW_SMOKE'):
    fd, xml = tempfile.mkstemp(suffix='.xml', prefix='fr3_view_smoke_dds_')
    with os.fdopen(fd, 'w') as f:
        f.write(LO_ONLY)
    os.environ.update(ROS_DOMAIN_ID=DOMAIN, ROS_LOCALHOST_ONLY='0', _FR3_VIEW_SMOKE='1',
                      RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
                      CYCLONEDDS_URI='file://' + xml)
    os.execv(sys.executable, [sys.executable] + sys.argv)

import numpy as np  # noqa: E402  (after the re-exec, so rclpy sees the isolated env)
from playwright.sync_api import sync_playwright  # noqa: E402
import rclpy  # noqa: E402
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue  # noqa: E402
from franka_msgs.msg import FrankaRobotState  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from roscam.mjpeg import FrameHub, MjpegServer  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402

sys.path.insert(0, str(HERE))
import core  # noqa: E402

READY = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def wait_until(fn, timeout=5.0, period=0.05):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        v = fn()
        if v:
            return v
        time.sleep(period)
    return fn()


class Camera:
    """A fake camera behind a real MJPEG server, restartable on its port."""

    def __init__(self, name, streaming):
        self.name, self.port = name, free_port()
        self.hub, self.server = None, None
        self.streaming = streaming
        self.stop = threading.Event()
        self.start()
        threading.Thread(target=self._run, daemon=True).start()

    def start(self):
        self.hub = FrameHub(max_hz=15)
        if not self.streaming:
            self.hub.state = 'not connected (CAMERA NOT DETECTED)'
        self.server = MjpegServer({self.name: self.hub}, port=self.port).start()

    def down(self):
        self.server.stop()
        self.hub.close()

    def _run(self):
        i = 0
        while not self.stop.is_set():
            if self.streaming:
                img = np.full((480, 640, 3), 30, np.uint8)
                img[:, (i * 8) % 640:(i * 8) % 640 + 40] = (60, 200, 120)
                self.hub.offer(img)
            i += 1
            time.sleep(1 / 30)

    @property
    def base(self):
        return f'http://127.0.0.1:{self.port}/{self.name}'


class FakeCell(Node):
    """The topics cell_view reads, as the real cell publishes them."""

    def __init__(self):
        super().__init__('view_smoke_cell')
        self.state_on = True
        self.q = list(READY)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(FrankaRobotState, core.ROBOT_STATE_TOPIC, 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.gripper_pub = self.create_publisher(JointState, '/franka_gripper/joint_states', 1)
        self.eq_pub = self.create_publisher(PoseStamped, core.EQUILIBRIUM_TOPIC, 10)
        self.teleop_pub = self.create_publisher(DiagnosticStatus, core.TELEOP_STATUS_TOPIC,
                                                latched)
        self.track_pub = self.create_publisher(DiagnosticStatus, core.TRACK_STATUS_TOPIC,
                                               latched)
        self.link_pub = self.create_publisher(DiagnosticStatus, core.TELEOP_LINK_TOPIC, 10)
        self.create_timer(0.01, self._fast)
        self.create_timer(1.0, self._link)

    def _fast(self):
        if self.state_on:
            s = FrankaRobotState()
            s.o_t_ee.pose.position.x, s.o_t_ee.pose.position.y = 0.45, 0.0
            s.o_t_ee.pose.position.z = 0.35
            s.o_t_ee.pose.orientation.x = 1.0
            f = s.o_f_ext_hat_k.wrench.force
            f.x, f.y, f.z = 0.0, 3.0, 4.0
            s.measured_joint_state.position = list(self.q)
            self.state_pub.publish(s)
        # As on the real cell: /joint_states shows the fingers at 0, and the
        # Hand's own node publishes their width (half each) on its topic.
        fingers = ['fr3_finger_joint1', 'fr3_finger_joint2']
        self.joint_pub.publish(JointState(name=fingers, position=[0.0, 0.0]))
        self.gripper_pub.publish(JointState(name=fingers, position=[0.02, 0.02]))
        eq = PoseStamped()
        eq.pose.position.x, eq.pose.position.y, eq.pose.position.z = 0.45, 0.03, 0.35
        eq.pose.orientation.x = 1.0
        self.eq_pub.publish(eq)

    def _link(self):
        values = {'connected': 'true', 'rate_hz': '72.0', 'rtt_p50_ms': '8.4'}
        self.link_pub.publish(DiagnosticStatus(
            values=[KeyValue(key=k, value=v) for k, v in values.items()]))

    def status(self, pub, state, reason='', level=0):
        pub.publish(DiagnosticStatus(level=bytes([level]), values=[
            KeyValue(key='state', value=state), KeyValue(key='reason', value=reason)]))


def start_view(port, cams, log):
    entries = ','.join(f"'{n}|{label}|{c.base}'" for n, label, c in cams)
    return subprocess.Popen(
        [sys.executable, '-u', str(HERE / 'cell_view.py'), '--ros-args',
         '--params-file', str(PARAMS_YAML), '-p', f'view_port:={port}',
         '-p', f'view_cameras:=[{entries}]'],
        stdout=log, stderr=subprocess.STDOUT)


def port_open(port):
    with socket.socket() as s:
        return s.connect_ex(('127.0.0.1', port)) == 0


def run_checks(check, pw, url, cell, wrist, zed, restart_view, shots):
    browser = pw.chromium.launch()
    page = browser.new_page(viewport={'width': 1920, 'height': 1080})
    console = []
    page.on('console', lambda m: console.append((m.type, m.text))
            if m.type in ('error', 'warning') else None)
    page.on('pageerror', lambda e: console.append(('pageerror', str(e))))

    def text(sel):
        return page.text_content(sel).strip()

    def tone(sel):
        return page.get_attribute(sel, 'data-tone')

    def shot(name):
        if shots:
            page.screenshot(path=os.path.join(shots, name + '.png'))

    page.goto(url)
    check('the page is served and titled', page.title() == 'FR3 Cell View', page.title())
    ok = wait_until(lambda: text('#mode-name') == 'TELEOP', 10)
    check('the header names the running session', ok, text('#mode-name'))
    check('and says what it does', text('#mode-text') == 'engaged - lead 30 mm',
          text('#mode-text'))
    labels = page.eval_on_selector_all('.cam .cam-label', 'els => els.map(e => e.textContent)')
    check('both cameras, in the configured order', labels == ['Wrist (D405)', 'Cell (ZED 2i)'],
          labels)
    ok = wait_until(lambda: tone('#cam-wrist') == 'good' and page.eval_on_selector(
        '#cam-wrist img', 'i => i.naturalWidth') == 640, 8)
    check('the streaming camera shows its frames', ok, text('#cam-wrist .cam-text'))
    check('the missing camera says why, over its tile',
          tone('#cam-stationary') == 'bad'
          and text('#cam-stationary .overlay-text') == 'not connected (CAMERA NOT DETECTED)'
          and page.is_visible('#cam-stationary .overlay'),
          text('#cam-stationary .overlay-text'))
    check('the arm readouts', text('#ee') == '450  0  350 mm' and text('#lead') == '30.0 mm'
          and text('#force') == '5.0 N' and text('#gripper') == '40.0 mm',
          f'{text("#ee")} | {text("#lead")} | {text("#force")} | {text("#gripper")}')
    check('seven joints, all clear of their limits',
          page.eval_on_selector_all('#joints li', 'els => els.map(e => e.dataset.tone)')
          == ['good'] * 7)
    ok = wait_until(lambda: text('#s-teleop .s-link')
                    == 'headset: 72 frames/s, 8 ms round trip', 4)   # the link reports at 1 Hz
    check('the sessions', ok and tone('#s-teleop') == 'live'
          and text('#s-teleop .s-state') == 'engaged'
          and text('#s-track .s-state') == 'idle',
          text('#s-teleop') + ' | ' + text('#s-track'))
    check('robot state live', tone('#robot-chip') == 'good', text('#robot-text'))
    shot('view_1920')
    steady_errors = list(console)

    # A joint near its stop, and a second session at once.
    cell.q[1] = -1.70
    ok = wait_until(lambda: page.eval_on_selector('#joints li:nth-child(2)',
                                                  'e => e.dataset.tone') == 'bad', 3)
    check('a joint inside the veto margin turns red', ok)
    cell.status(cell.track_pub, 'tracking')
    ok = wait_until(lambda: text('#mode-name') == 'TELEOP + TRACK' and tone('#mode') == 'bad', 3)
    check('two sessions at once are flagged', ok and 'STOP NOW' in text('#mode-text'),
          text('#mode-text'))
    shot('view_alarm')
    cell.q[1] = READY[1]
    cell.status(cell.track_pub, 'idle')

    # The robot state stops.
    cell.state_on = False
    ok = wait_until(lambda: tone('#robot-chip') == 'bad' and 'stale' in text('#robot-text'), 3)
    check('a stale robot state shows', ok, text('#robot-text'))
    cell.state_on = True
    wait_until(lambda: tone('#robot-chip') == 'good', 3)

    # The wrist stream goes away and comes back on its port.
    wrist.down()
    ok = wait_until(lambda: tone('#cam-wrist') == 'bad'
                    and 'not reachable' in text('#cam-wrist .overlay-text'), 5)
    check('a stream that goes away shows on its tile', ok, text('#cam-wrist .overlay-text'))
    wrist.start()
    ok = wait_until(lambda: wrist.hub.stats()['watchers'] >= 1 and tone('#cam-wrist') == 'good',
                    8)
    check('and the page reconnects when it is back', ok, text('#cam-wrist .cam-text'))

    # cell_view goes away and comes back.
    restart_view(stop=True)
    ok = wait_until(lambda: text('#mode-name') == 'Viewer offline', 5)
    check('the page says when cell_view is gone', ok, text('#mode-name'))
    restart_view(stop=False)
    ok = wait_until(lambda: text('#mode-name') == 'TELEOP', 15)
    check('and recovers when it is back', ok, text('#mode-name'))

    page.set_viewport_size({'width': 1280, 'height': 800})
    time.sleep(0.5)
    check('1280 px wide: no sideways scroll',
          page.evaluate('document.documentElement.scrollWidth <= window.innerWidth'))
    shot('view_1280')
    check('no console errors or warnings while all was well', not steady_errors, steady_errors)
    browser.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--shots', help='save screenshots here (outside the repo)')
    args = ap.parse_args()
    uri = os.environ.get('CYCLONEDDS_URI', '')
    if os.environ.get('ROS_DOMAIN_ID') != DOMAIN or 'fr3_view_smoke_dds_' not in uri:
        print('refusing: not on the isolated smoke-test domain')
        return 2
    print(f'isolated: ROS_DOMAIN_ID={DOMAIN}, loopback-only DDS ({uri[7:]})')
    if args.shots:
        os.makedirs(args.shots, exist_ok=True)
    results = []

    def check(name, ok, detail=''):
        results.append(bool(ok))
        print(('PASS ' if ok else 'FAIL ') + name + (f'  [{detail}]' if detail and not ok else ''),
              flush=True)

    wrist, zed = Camera('wrist', True), Camera('stationary', False)
    cams = [('wrist', 'Wrist (D405)', wrist), ('stationary', 'Cell (ZED 2i)', zed)]
    port = free_port()
    log_dir = tempfile.mkdtemp(prefix='fr3_view_smoke_')
    log = open(os.path.join(log_dir, 'cell_view.out'), 'w')
    rclpy.init()
    cell = FakeCell()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(cell)
    threading.Thread(target=executor.spin, daemon=True).start()
    cell.status(cell.teleop_pub, 'engaged', 'lead 30 mm')
    cell.status(cell.track_pub, 'idle')
    view = [start_view(port, cams, log)]

    def restart_view(stop):
        if stop:
            view[0].terminate()
            view[0].wait(timeout=10)
        else:
            view[0] = start_view(port, cams, log)
            wait_until(lambda: port_open(port), 15, 0.1)

    try:
        check('cell_view up', wait_until(lambda: port_open(port), 15, 0.1))
        with sync_playwright() as pw:
            run_checks(check, pw, f'http://localhost:{port}/', cell, wrist, zed, restart_view,
                       args.shots)
        check('cell_view alive at the end', view[0].poll() is None, f'exit {view[0].poll()}')
    except Exception as e:                                 # noqa: BLE001 - reported as a failure
        check(f'ran to the end ({type(e).__name__}: {e})', False)
    finally:
        if view[0].poll() is None:
            view[0].terminate()
            try:
                view[0].wait(timeout=10)
            except subprocess.TimeoutExpired:
                view[0].kill()
        for c in (wrist, zed):
            c.stop.set()
            c.down()
        executor.shutdown()
        rclpy.shutdown()
        os.remove(uri[len('file://'):])
    print(f'{sum(results)}/{len(results)} checks passed (logs: {log_dir})')
    return 0 if all(results) else 1


if __name__ == '__main__':
    sys.exit(main())
