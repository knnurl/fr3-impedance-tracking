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

"""Reads one camera's MJPEG stream (roscam/mjpeg.py's) on a thread, for the
TELEOP window. No ROS, no Qt: the images come over loopback HTTP from the
camera's owner, never through DDS, as for the cell viewer.

    r = MjpegReader('http://127.0.0.1:8091/wrist', on_jpeg, on_problem)
    r.start() ... r.stop()

on_jpeg(bytes) gets each frame; on_problem(text) says why there are none
(the stream is down, or it answered something that is not MJPEG), and the
reader tries again every retry_s until stopped. Both run on the reader's
thread. The stream is encoded only while someone reads it, so a stopped
reader costs the camera nothing.
"""

import threading
import urllib.request


class MjpegReader:

    def __init__(self, url, on_jpeg, on_problem, retry_s=1.0, timeout_s=3.0):
        self.url = url.rstrip('/') + '/stream.mjpg'
        self.on_jpeg, self.on_problem = on_jpeg, on_problem
        self.retry_s, self.timeout_s = retry_s, timeout_s
        self._stop = threading.Event()
        self._thread = None

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        """Asks the thread to end; it notices within timeout_s (a blocked read)."""
        self._stop.set()

    def running(self):
        return self._thread is not None and self._thread.is_alive()

    def _run(self):
        while not self._stop.is_set():
            try:
                with urllib.request.urlopen(self.url, timeout=self.timeout_s) as r:
                    self._read(r)
            except (OSError, ValueError) as e:   # refused, timed out, reset; a bad part
                if not self._stop.is_set():
                    self.on_problem(f'no stream ({e})')
            self._stop.wait(self.retry_s)

    def _read(self, r):
        """multipart/x-mixed-replace parts, each with a Content-Length."""
        while not self._stop.is_set():
            headers = {}
            while True:
                line = r.readline()
                if not line:
                    raise ValueError('the stream ended')
                line = line.strip()
                if not line:
                    if headers:
                        break
                    continue                    # the CRLF after the last part
                if line.startswith(b'--'):
                    continue                    # the boundary
                key, _, value = line.decode('latin-1').partition(':')
                headers[key.strip().lower()] = value.strip()
            if 'content-length' not in headers:
                raise ValueError('a part without Content-Length')
            jpeg = r.read(int(headers['content-length']))
            if not self._stop.is_set():
                self.on_jpeg(jpeg)
