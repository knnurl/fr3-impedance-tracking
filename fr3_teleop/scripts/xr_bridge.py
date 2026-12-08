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

"""xr_bridge: the WebXR page's WebSocket to ROS 2, and teleop feedback back.

    ros2 run fr3_teleop xr_bridge      # page on http://localhost:8080, WebSocket on 8765
    ros2 run fr3_teleop xr_bridge --ros-args -p host:=<PC address on a private hotspot> \
        -p tls_cert:=cert.pem -p tls_key:=key.pem    # over Wi-Fi: https and wss

It serves the page, takes one JSON frame per XR frame (fr3_teleop_bridge/
protocol.py), stamps it on arrival and publishes it as XrInput on
~/xr_input. It echoes every frame so the page can time the round trip on
its own clock, forwards teleop_node's ~/feedback to the page for the
controller's vibration, and publishes the link's rate, gaps, lost frames
and round trip on ~/link once a second (the numbers M1 asks for).

It decides nothing about motion: that is teleop_node's job, and every frame
it publishes is exactly what the page sent, or nothing.

It listens on 127.0.0.1 by default. Over USB, adb reverse delivers the headset's
connections to localhost, and nobody else on the network may feed a robot
controller. A headset without developer mode has no adb: it must come over
Wi-Fi, on a private hotspot only. WebXR needs a secure page and only localhost
is secure over plain http, so it then serves https and wss with a certificate
(self-signed is fine: the operator accepts it once in the Quest Browser).
One page at a time: a newer one replaces the old, which gets a
"bye" and is closed, so two tabs can never interleave frames.
"""

import asyncio
import functools
import http.server
import logging
import os
import ssl
import sys
import threading
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from fr3_teleop.msg import TeleopFeedback, XrInput
from fr3_teleop_bridge.protocol import FrameError, LinkStats, bye, contact, echo, feedback, hello
from fr3_teleop_bridge.protocol import parse_frame
from rclpy.node import Node
from std_msgs.msg import Float64
import websockets

FEEDBACK_NAMES = {
    TeleopFeedback.STARTED: 'STARTED', TeleopFeedback.DRAG_ACCEPTED: 'DRAG_ACCEPTED',
    TeleopFeedback.CALIBRATED: 'CALIBRATED', TeleopFeedback.DRAG_REJECTED: 'DRAG_REJECTED',
    TeleopFeedback.ENGAGED: 'ENGAGED', TeleopFeedback.RELEASED: 'RELEASED',
    TeleopFeedback.FAULT: 'FAULT', TeleopFeedback.CLAMP_ON: 'CLAMP_ON',
    TeleopFeedback.CLAMP_OFF: 'CLAMP_OFF', TeleopFeedback.STOPPED: 'STOPPED',
    TeleopFeedback.ROTATION_LOCKED: 'ROTATION_LOCKED',
    TeleopFeedback.ROTATION_UNLOCKED: 'ROTATION_UNLOCKED',
    TeleopFeedback.GRIPPER_CLOSED: 'GRIPPER_CLOSED',
    TeleopFeedback.GRIPPER_EMPTY: 'GRIPPER_EMPTY',
    TeleopFeedback.GRIPPER_OPENED: 'GRIPPER_OPENED',
    TeleopFeedback.GRIPPER_FAILED: 'GRIPPER_FAILED',
    TeleopFeedback.SPEED_CHANGED: 'SPEED_CHANGED', TeleopFeedback.SPEED_LIMIT: 'SPEED_LIMIT',
    TeleopFeedback.FINE_ON: 'FINE_ON', TeleopFeedback.FINE_OFF: 'FINE_OFF',
    TeleopFeedback.EPISODE_STARTED: 'EPISODE_STARTED',
    TeleopFeedback.EPISODE_STOPPED: 'EPISODE_STOPPED',
    TeleopFeedback.EPISODE_REFUSED: 'EPISODE_REFUSED',
    TeleopFeedback.TRANSLATION_LOCKED: 'TRANSLATION_LOCKED',
    TeleopFeedback.TRANSLATION_UNLOCKED: 'TRANSLATION_UNLOCKED',
}
LOOPBACK = ('127.0.0.1', 'localhost', '::1')


class QuietFiles(http.server.SimpleHTTPRequestHandler):
    """The page's files, never cached, so a reload always gets the latest."""

    timeout = 10.0   # a connection that never speaks frees its thread

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        super().end_headers()

    def log_message(self, *args):
        pass  # one line per request would bury the bridge's own log


class PageServer(http.server.ThreadingHTTPServer):
    """The page over http, or https given a TLS context. The handshake runs in
    the request's own thread, so a connection that never speaks cannot stall
    the others, and a browser refusing a self-signed certificate is one log
    line, not a traceback."""

    def __init__(self, address, handler, tls, log):
        super().__init__(address, handler)
        self.log = log
        if tls is not None:
            self.socket = tls.wrap_socket(self.socket, server_side=True,
                                          do_handshake_on_connect=False)

    def handle_error(self, request, client_address):
        self.log(f'page request from {client_address[0]} failed: {sys.exc_info()[1]}')


class OneLineToRos(logging.Handler):
    """The websockets library's warnings as one ROS log line each. Its own
    handler prints a full traceback for every connection that is not a
    WebSocket (a port probe, a stray request), which reads like a crash."""

    def __init__(self, ros_logger):
        super().__init__(logging.WARNING)
        self.ros = ros_logger

    def emit(self, record):
        msg = record.getMessage()
        if record.exc_info and record.exc_info[1] is not None:
            msg += f': {record.exc_info[1]}'
        self.ros.warning(f'websockets: {msg}')


class Bridge(Node):

    def __init__(self):
        super().__init__('teleop_bridge')
        self.host = self.declare_parameter('host', '127.0.0.1').value
        self.ws_port = self.declare_parameter('ws_port', 8765).value
        self.http_port = self.declare_parameter('http_port', 8080).value
        web_dir = self.declare_parameter('web_dir', '').value
        self.web_dir = web_dir or os.path.join(get_package_share_directory('fr3_teleop'), 'web')
        self.tls_cert = self.declare_parameter('tls_cert', '').value
        self.tls_key = self.declare_parameter('tls_key', '').value
        self.tls = None                # set by start() when serving https and wss
        feedback_topic = self.declare_parameter(
            'feedback_topic', '/teleop_node/feedback').value
        haptic_topic = self.declare_parameter('haptic_topic', '/teleop_node/haptic').value
        self.pub = self.create_publisher(XrInput, '~/xr_input', 10)
        self.link_pub = self.create_publisher(DiagnosticStatus, '~/link', 10)
        self.create_subscription(TeleopFeedback, feedback_topic, self._feedback, 10)
        self.create_subscription(Float64, haptic_topic, self._haptic, 1)
        self.create_timer(1.0, self._report)
        library = logging.getLogger('websockets')
        library.addHandler(OneLineToRos(self.get_logger()))
        library.propagate = False
        self.lock = threading.Lock()   # the stats, fed by the socket thread, read by the timer
        self.stats = LinkStats()
        self.client = None             # the one connected page
        self.loop = None
        self.httpd = None
        self._stop = None

    # ── servers ─────────────────────────────────────────────────────────

    def start(self):
        if self.host not in LOOPBACK:
            self.get_logger().warning(
                f'listening on {self.host}, not loopback: anyone who can reach it can feed '
                'the teleop node. Use this only on a private link.')
        if bool(self.tls_cert) != bool(self.tls_key):
            raise RuntimeError('tls_cert and tls_key go together: give both or neither')
        if self.tls_cert:
            self.tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            self.tls.load_cert_chain(self.tls_cert, self.tls_key)
        if os.path.isdir(self.web_dir):
            files = functools.partial(QuietFiles, directory=self.web_dir)
            self.httpd = PageServer((self.host, self.http_port), files, self.tls,
                                    self.get_logger().warning)
            threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        else:
            self.get_logger().warning(f'no page to serve: {self.web_dir} does not exist')
        self.loop = asyncio.new_event_loop()
        ready = threading.Event()
        failure = []

        def run():
            asyncio.set_event_loop(self.loop)
            try:
                self.loop.run_until_complete(self._serve(ready))
            except OSError as e:   # the port is taken: say so, do not limp on
                failure.append(e)
                ready.set()

        threading.Thread(target=run, daemon=True).start()
        if not ready.wait(5.0):
            raise RuntimeError('the WebSocket server did not start within 5 s')
        if failure:
            raise failure[0]

    async def _serve(self, ready):
        self._stop = asyncio.Event()
        async with websockets.serve(self._handler, self.host, self.ws_port, max_size=65536,
                                    ssl=self.tls):
            ready.set()
            await self._stop.wait()

    def stop(self):
        if self.loop is not None and self._stop is not None:
            self.loop.call_soon_threadsafe(self._stop.set)
        if self.httpd is not None:
            self.httpd.shutdown()

    # ── the page ────────────────────────────────────────────────────────

    async def _handler(self, ws, path=None):  # websockets < 10.1 also passes the path
        old, self.client = self.client, ws
        if old is not None:
            self.get_logger().warning('a newer page connected - closing the old one')
            await self._close(old, 'another page connected')
        with self.lock:
            self.stats.reset_link()
        self.get_logger().info(f'page connected from {ws.remote_address}')
        try:
            await ws.send(hello())
            async for raw in ws:
                if self.client is not ws:
                    break
                stamp = self.get_clock().now()  # the only stamp on the PC's clock
                try:
                    frame = parse_frame(raw)
                except FrameError as e:
                    with self.lock:
                        self.stats.rejected()
                    self.get_logger().warning(f'frame rejected: {e}',
                                              throttle_duration_sec=2.0)
                    continue
                await ws.send(echo(frame['seq']))
                self.pub.publish(to_msg(frame, stamp))
                with self.lock:
                    self.stats.frame(time.monotonic(), frame['seq'], frame['rtt_ms'])
        except websockets.exceptions.ConnectionClosed:
            pass  # the page went away; teleop_node's heartbeat holds the arm
        finally:
            if self.client is ws:
                self.client = None
                self.get_logger().warning('page disconnected')

    async def _close(self, ws, reason):
        try:
            await ws.send(bye(reason))
            await ws.close(code=4000, reason=reason)
        except websockets.exceptions.ConnectionClosed:
            pass  # already gone

    async def _send(self, ws, text):
        try:
            await ws.send(text)
        except websockets.exceptions.ConnectionClosed:
            pass  # the page went away between the event and the send

    def _feedback(self, msg):
        ws = self.client
        if ws is None or self.loop is None:
            return
        text = feedback(msg.event, FEEDBACK_NAMES.get(msg.event, 'UNKNOWN'), msg.reason)
        asyncio.run_coroutine_threadsafe(self._send(ws, text), self.loop)

    def _haptic(self, msg):
        ws = self.client
        if ws is None or self.loop is None:
            return
        asyncio.run_coroutine_threadsafe(self._send(ws, contact(msg.data)), self.loop)

    # ── the link's numbers ──────────────────────────────────────────────

    def _report(self):
        with self.lock:
            r = self.stats.report(time.monotonic())
        connected = self.client is not None
        status = DiagnosticStatus()
        status.name = self.get_name()
        status.level = DiagnosticStatus.OK if connected else DiagnosticStatus.WARN
        status.message = (f'page connected - {r["rate_hz"]:.0f} Hz, round trip p50 '
                          f'{r["rtt_p50_ms"]:.0f} ms' if connected else 'no page connected')
        values = {'connected': str(connected).lower()}
        for key, v in r.items():
            values[key] = f'{v:.1f}' if isinstance(v, float) else str(v)
        status.values = [KeyValue(key=k, value=v) for k, v in values.items()]
        self.link_pub.publish(status)


def to_msg(frame, stamp):
    """A parsed frame as XrInput, stamped with its arrival on the PC."""
    m = XrInput()
    m.header.stamp = stamp.to_msg()
    m.header.frame_id = frame['frame_id']
    m.xr_session = frame['xr_session']
    m.seq = frame['seq']
    m.headset_time_ms = frame['headset_time_ms']
    m.grip.position.x, m.grip.position.y, m.grip.position.z = frame['position']
    (m.grip.orientation.x, m.grip.orientation.y, m.grip.orientation.z,
     m.grip.orientation.w) = frame['orientation']
    m.tracked = frame['tracked']
    m.squeeze = frame['squeeze']
    m.squeeze_presses = frame['squeeze_presses']
    m.trigger = frame['trigger']
    m.button_a = frame['button_a']
    m.button_b = frame['button_b']
    m.thumbstick_click = frame['thumbstick_click']
    m.thumbstick_x = frame['thumbstick_x']
    m.left_present = frame['left_present']
    m.left_thumbstick_x = frame['left_thumbstick_x']
    m.left_thumbstick_y = frame['left_thumbstick_y']
    m.left_squeeze = frame['left_squeeze']
    m.left_button_x = frame['left_button_x']
    m.left_button_y = frame['left_button_y']
    m.thumbstick_y = frame['thumbstick_y']
    m.button_values = frame['button_values']
    m.button_pressed = frame['button_pressed']
    m.axes = frame['axes']
    m.space_resets = frame['space_resets']
    m.visibility = frame['visibility']
    return m


def main():
    rclpy.init()
    node = Bridge()
    try:
        node.start()
    except (OSError, RuntimeError) as e:
        node.get_logger().fatal(f'cannot start: {e}')
        node.destroy_node()
        rclpy.try_shutdown()
        return 1
    local = node.host in LOOPBACK
    where = 'localhost' if local else node.host
    page_scheme, ws_scheme = ('https', 'wss') if node.tls else ('http', 'ws')
    page = (f'{page_scheme}://{where}:{node.http_port}' if node.httpd else 'no page served')
    if local:
        how = 'Over USB run quest_usb.sh first, then open the page in the Quest Browser.'
    elif node.tls:
        how = ('Open the page in the Quest Browser and accept the certificate warning; if '
               f'the page says the bridge is down, open https://{where}:{node.ws_port} once '
               'and accept it there too.')
    else:
        how = 'Without tls_cert and tls_key, WebXR refuses this page off localhost.'
    node.get_logger().info(
        f'ready: page {page}, WebSocket {ws_scheme}://{where}:{node.ws_port}. {how}')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
