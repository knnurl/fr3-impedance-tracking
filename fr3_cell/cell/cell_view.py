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

"""cell_view: the cameras and the robot's state on the monitor, in a browser.

    python3 fr3_cell/cell/cell_view.py --ros-args --params-file fr3_params.yaml
    then open http://localhost:8090

READ ONLY. It subscribes and serves; it has no service, no publisher and
no way to move anything. The cameras are not here: each camera's owner
serves its own MJPEG stream (roscam/mjpeg.py: cam_pub's stream_port for the
wrist D405, zed_stream for the ZED 2i), so no image enters the DDS graph,
and the page loads them straight from there. This node serves the page,
polls each camera's stats once a second, and sends the page one JSON
document ten times a second over Server-Sent Events (view_logic.view
decides every text and colour in it).

The robot state comes through a 20 Hz C++ relay (state_relay.py), never at
1 kHz into Python. It listens on loopback unless view_host says otherwise.
"""

import http.server
import json
import pathlib
import sys
import threading
import time
import urllib.request

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import rclpy                                                    # noqa: E402
from diagnostic_msgs.msg import DiagnosticStatus                # noqa: E402
from franka_msgs.msg import FrankaRobotState                    # noqa: E402
from geometry_msgs.msg import PoseStamped                       # noqa: E402
from rclpy.executors import MultiThreadedExecutor               # noqa: E402
from rclpy.node import Node                                     # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import JointState                          # noqa: E402

import core                                                     # noqa: E402
from state_relay import start_throttle, stop_throttle           # noqa: E402
import view_logic                                               # noqa: E402

WEB = HERE / 'view_web'
# The Hand's width: its own node publishes the fingers (half the width each)
# at 15 Hz. /joint_states shows them at 0 on the real cell.
GRIPPER_STATES_TOPIC = '/franka_gripper/joint_states'
FINGERS = ('fr3_finger_joint1', 'fr3_finger_joint2')
STATS_PERIOD_S = 1.0
PUSH_PERIOD_S = 0.1
DEFAULT_CAMERAS = ['wrist|Wrist (D405)|http://127.0.0.1:8091/wrist',
                   'stationary|Cell (ZED 2i)|http://127.0.0.1:8092/stationary']


def parse_cameras(entries):
    """'name|label|base url' entries -> {name: {'label', 'base'}}, in order."""
    cams = {}
    for e in entries:
        parts = e.split('|')
        if len(parts) != 3 or not all(p.strip() for p in parts):
            raise ValueError(f'view_cameras entry {e!r} is not "name|label|url"')
        name, label, base = (p.strip() for p in parts)
        cams[name] = {'label': label, 'base': base.rstrip('/')}
    return cams


class CellView(Node):

    def __init__(self):
        super().__init__('cell_view', automatically_declare_parameters_from_overrides=True)
        self.host = self._param('view_host', '127.0.0.1')
        self.port = int(self._param('view_port', 8090))
        self.cameras = parse_cameras(list(self._param('view_cameras', DEFAULT_CAMERAS)))
        self.lower = list(self._param('tracking_joint_lower', [-2.9] * 7))
        self.upper = list(self._param('tracking_joint_upper', [2.9] * 7))
        self.margin = float(self._param('teleop_joint_margin_rad', 0.14))
        self.lock = threading.Lock()
        self.robot = None
        self.eq = None
        self.statuses = {}
        self.link = None
        self.gripper_m = None
        self.cam_stats = {n: {'label': c['label'], 'stats': None, 'error': 'not polled yet'}
                          for n, c in self.cameras.items()}

        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.relays = [
            start_throttle(core.ROBOT_STATE_TOPIC, '/cell_view/robot_state', hz=20,
                           node_name='cell_view_relay'),
        ]
        self.create_subscription(FrankaRobotState, '/cell_view/robot_state', self._state,
                                 best_effort)
        self.create_subscription(JointState, GRIPPER_STATES_TOPIC, self._joints, best_effort)
        self.create_subscription(PoseStamped, core.EQUILIBRIUM_TOPIC, self._eq, best_effort)
        for name, topic in (('teleop', core.TELEOP_STATUS_TOPIC),
                            ('track', core.TRACK_STATUS_TOPIC),
                            ('grip', core.GRIP_STATUS_TOPIC)):
            self.create_subscription(DiagnosticStatus, topic,
                                     lambda m, n=name: self._status(n, m), latched)
        self.create_subscription(DiagnosticStatus, core.TELEOP_LINK_TOPIC, self._link, 10)

    def _param(self, name, default):
        return (self.get_parameter(name).value if self.has_parameter(name)
                else self.declare_parameter(name, default).value)

    # ── what arrives ───────────────────────────────────────────────────

    def _state(self, m):
        p, f = m.o_t_ee.pose.position, m.o_f_ext_hat_k.wrench.force
        q = list(m.measured_joint_state.position)
        with self.lock:
            self.robot = {'t': time.monotonic(), 'ee': (p.x, p.y, p.z),
                          'force': (f.x, f.y, f.z), 'q': q if len(q) >= 7 else None}

    def _joints(self, m):
        pos = dict(zip(m.name, m.position))
        if all(f in pos for f in FINGERS):
            with self.lock:
                self.gripper_m = pos[FINGERS[0]] + pos[FINGERS[1]]

    def _eq(self, m):
        p = m.pose.position
        with self.lock:
            self.eq = {'t': time.monotonic(), 'p': (p.x, p.y, p.z)}

    def _status(self, name, m):
        values = {kv.key: kv.value for kv in m.values}
        lvl = m.level          # a msg `byte`: rclpy delivers bytes of length 1
        lvl = lvl[0] if isinstance(lvl, (bytes, bytearray)) else int(lvl)
        with self.lock:
            self.statuses[name] = {'t': time.monotonic(), 'state': values.get('state', ''),
                                   'reason': values.get('reason', ''), 'level': lvl}

    def _link(self, m):
        values = {kv.key: kv.value for kv in m.values}
        with self.lock:
            self.link = dict(values, t=time.monotonic())

    # ── what the page gets ─────────────────────────────────────────────

    def poll_cameras(self, stop):
        while not stop.is_set():
            for name, cam in self.cameras.items():
                try:
                    with urllib.request.urlopen(cam['base'] + '/stats.json', timeout=0.5) as r:
                        stats, error = json.loads(r.read()), ''
                except Exception as e:                      # noqa: BLE001 - shown on the page
                    stats, error = None, getattr(e, 'reason', None) or str(e)
                with self.lock:
                    self.cam_stats[name].update(stats=stats, error=str(error))
            stop.wait(STATS_PERIOD_S)

    def snapshot(self):
        with self.lock:
            return view_logic.view(time.monotonic(), self.robot, self.eq, dict(self.statuses),
                                   self.link, self.gripper_m,
                                   {n: dict(c) for n, c in self.cam_stats.items()},
                                   self.lower, self.upper, self.margin)

    def config(self):
        return {'cameras': [{'name': n, 'label': c['label'], 'stream': c['base'] +
                             '/stream.mjpg'} for n, c in self.cameras.items()]}

    def close(self):
        for r in self.relays:
            stop_throttle(r)


def make_handler(view, stop):

    class Handler(http.server.SimpleHTTPRequestHandler):

        def __init__(self, *a, **kw):
            super().__init__(*a, directory=str(WEB), **kw)

        def log_message(self, *args):
            pass

        def end_headers(self):
            self.send_header('Cache-Control', 'no-store')
            super().end_headers()

        def do_GET(self):
            path = self.path.split('?')[0]
            if path == '/config.json':
                body = json.dumps(view.config()).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if path == '/events':
                return self._events()
            return super().do_GET()

        def _events(self):
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.end_headers()
            try:
                while not stop.is_set():
                    self.wfile.write(f'data: {json.dumps(view.snapshot())}\n\n'.encode())
                    self.wfile.flush()
                    stop.wait(PUSH_PERIOD_S)
            except (BrokenPipeError, ConnectionResetError):
                pass  # the page went away

    return Handler


def main():
    rclpy.init()
    view = CellView()
    stop = threading.Event()
    try:
        httpd = http.server.ThreadingHTTPServer((view.host, view.port), make_handler(view, stop))
    except OSError as e:
        view.get_logger().fatal(f'cannot serve on {view.host}:{view.port}: {e}')
        view.close()
        view.destroy_node()
        rclpy.try_shutdown()
        return 1
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    threading.Thread(target=view.poll_cameras, args=(stop,), daemon=True).start()
    view.get_logger().info(f'cell view on http://localhost:{httpd.server_address[1]} '
                           f'(cameras: {", ".join(view.cameras)}) - read only')
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(view)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        httpd.shutdown()
        view.close()
        executor.shutdown()
        view.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
