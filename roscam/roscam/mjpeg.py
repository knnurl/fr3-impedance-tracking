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

"""A camera's newest frame as MJPEG over HTTP, for people to watch. No ROS.

Images stay off the DDS graph on this cell (they contend with the 1 kHz FCI
loop), so a camera's owner serves its frames itself, on loopback:

    hub = FrameHub(max_hz=15)
    MjpegServer({'wrist': hub}, port=8091).start()
    ... in the capture loop:  hub.offer(bgr)

    GET /wrist/stream.mjpg   multipart JPEG stream, as fast as the client reads
    GET /wrist/frame.jpg     the newest frame
    GET /stats.json          per camera: state, capture and stream rates, age

offer() costs nothing while nobody watches, and only a frame copy when
someone does: a separate thread encodes, so the capture loop never waits on
JPEG. Each viewer gets the newest frame when it is ready for one; a slow
viewer skips frames and never holds up the camera or the other viewers.
"""

import collections
import http.server
import json
import threading
import time

import cv2

BOUNDARY = 'frame'


class FrameHub:
    """The newest frame of one camera, encoded only while someone watches."""

    def __init__(self, max_hz=15.0, quality=80, max_width=0):
        self.max_hz = float(max_hz)
        self.quality = int(quality)
        self.max_width = int(max_width)
        self.state = 'waiting for the camera'
        self._cond = threading.Condition()
        self._watchers = 0
        self._raw = None
        self._raw_seq = 0
        self._jpeg = None
        self._jpeg_seq = 0
        self._last_copy = -1e9
        self._seen = collections.deque(maxlen=512)      # every offer (2 s window: up to 256 Hz)
        self._encoded = collections.deque(maxlen=512)   # every encode, for the stream rate
        self._closed = False
        threading.Thread(target=self._encode_loop, daemon=True).start()

    # ── the camera's side ──────────────────────────────────────────────

    def due(self):
        """True if a frame offered now would be used: someone watches and the
        rate cap allows it. Lets a camera skip work (a colour conversion)."""
        return self._watchers > 0 and time.monotonic() - self._last_copy >= 1.0 / self.max_hz

    def offer_seen(self):
        """A frame was captured but is not wanted (see due()): it still
        counts for the capture rate and the age, so a live camera looks live."""
        self._seen.append(time.monotonic())
        self.state = 'streaming'

    def offer(self, bgr):
        """A new frame from the capture loop. The caller may change or reuse
        `bgr` afterwards: what is kept is a copy."""
        self.offer_seen()
        now = time.monotonic()
        if not self.due():
            return
        frame = bgr.copy()
        with self._cond:
            self._last_copy = now
            self._raw = frame
            self._raw_seq += 1
            self._cond.notify_all()

    def close(self):
        with self._cond:
            self._closed = True
            self._cond.notify_all()

    # ── the viewers' side ──────────────────────────────────────────────

    def watch(self):
        with self._cond:
            self._watchers += 1

    def unwatch(self):
        with self._cond:
            self._watchers -= 1

    def next_jpeg(self, after_seq, timeout_s):
        """The newest JPEG newer than after_seq as (seq, bytes), or None on timeout."""
        deadline = time.monotonic() + timeout_s
        with self._cond:
            while self._jpeg_seq <= after_seq and not self._closed:
                left = deadline - time.monotonic()
                if left <= 0:
                    return None
                self._cond.wait(left)
            if self._jpeg_seq <= after_seq:
                return None
            return self._jpeg_seq, self._jpeg

    def latest_jpeg(self):
        with self._cond:
            return self._jpeg

    def stats(self):
        now = time.monotonic()

        def rate(times):
            recent = [t for t in times if now - t <= 2.0]
            return len(recent) / 2.0

        seen = list(self._seen)
        return {
            'state': self.state,
            'capture_hz': rate(seen),
            'stream_hz': rate(list(self._encoded)),
            'age_s': (now - seen[-1]) if seen else None,
            'watchers': self._watchers,
        }

    def _encode_loop(self):
        done = 0
        while True:
            with self._cond:
                while self._raw_seq == done and not self._closed:
                    self._cond.wait()
                if self._closed:
                    return
                frame, done = self._raw, self._raw_seq
            if self.max_width and frame.shape[1] > self.max_width:
                h = round(frame.shape[0] * self.max_width / frame.shape[1])
                frame = cv2.resize(frame, (self.max_width, h), interpolation=cv2.INTER_AREA)
            ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if not ok:
                self.state = 'JPEG encoding failed'
                continue
            with self._cond:
                self._jpeg = buf.tobytes()
                self._jpeg_seq += 1
                self._encoded.append(time.monotonic())
                self._cond.notify_all()


class _Handler(http.server.BaseHTTPRequestHandler):
    hubs = {}

    def log_message(self, *args):
        pass  # a line per request would bury the owner's log

    def _send(self, code, body, ctype):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        parts = self.path.split('?')[0].strip('/').split('/')
        if parts == ['stats.json']:
            body = json.dumps({n: h.stats() for n, h in self.hubs.items()}).encode()
            return self._send(200, body, 'application/json')
        if len(parts) != 2 or parts[0] not in self.hubs:
            return self._send(404, b'not found\n', 'text/plain')
        hub = self.hubs[parts[0]]
        if parts[1] == 'stats.json':
            return self._send(200, json.dumps(hub.stats()).encode(), 'application/json')
        if parts[1] == 'frame.jpg':
            jpeg = hub.latest_jpeg()
            if jpeg is None:
                return self._send(503, b'no frame yet\n', 'text/plain')
            return self._send(200, jpeg, 'image/jpeg')
        if parts[1] == 'stream.mjpg':
            return self._stream(hub)
        return self._send(404, b'not found\n', 'text/plain')

    def _stream(self, hub):
        self.send_response(200)
        self.send_header('Content-Type', f'multipart/x-mixed-replace; boundary={BOUNDARY}')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        hub.watch()
        seq = 0
        try:
            while not self.server.stopping:
                got = hub.next_jpeg(seq, timeout_s=1.0)
                if got is None:
                    continue
                seq, jpeg = got
                self.wfile.write(f'--{BOUNDARY}\r\nContent-Type: image/jpeg\r\n'
                                 f'Content-Length: {len(jpeg)}\r\n\r\n'.encode())
                self.wfile.write(jpeg)
                self.wfile.write(b'\r\n')
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError):
            pass  # the viewer went away
        finally:
            hub.unwatch()


class MjpegServer:
    """Serves {name: FrameHub} over HTTP, on loopback unless told otherwise."""

    def __init__(self, hubs, host='127.0.0.1', port=8091):
        handler = type('Handler', (_Handler,), {'hubs': dict(hubs)})
        self.httpd = http.server.ThreadingHTTPServer((host, port), handler)
        self.httpd.daemon_threads = True
        self.httpd.stopping = False
        self.port = self.httpd.server_address[1]

    def start(self):
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        return self

    def stop(self):
        self.httpd.stopping = True
        self.httpd.shutdown()
        self.httpd.server_close()


def read_frames(url, count, timeout_s=5.0):
    """The first `count` JPEGs of an MJPEG stream (for tests and checks)."""
    import urllib.request
    frames = []
    with urllib.request.urlopen(url, timeout=timeout_s) as r:
        while len(frames) < count:
            line = r.readline()
            if not line:
                break
            if line.strip() != f'--{BOUNDARY}'.encode():
                continue
            length = None
            while True:
                header = r.readline().strip()
                if not header:
                    break
                name, _, value = header.decode().partition(':')
                if name.lower() == 'content-length':
                    length = int(value)
            if length is None:
                raise ValueError('a part without Content-Length')
            frames.append(r.read(length))
    return frames
