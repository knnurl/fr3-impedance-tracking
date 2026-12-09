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

"""The TELEOP window's camera reader against roscam's own MJPEG server."""

import socket
import threading
import time

import numpy as np
import pytest

from mjpeg_client import MjpegReader

mjpeg = pytest.importorskip('roscam.mjpeg')


def wait_for(cond, timeout_s=5.0):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


@pytest.fixture
def camera():
    """A served FrameHub fed 30 frames a second, as cam_pub feeds its own."""
    hub = mjpeg.FrameHub(max_hz=60)
    server = mjpeg.MjpegServer({'wrist': hub}, port=0).start()
    stop = threading.Event()

    def feed():
        img = np.zeros((480, 640, 3), np.uint8)
        while not stop.is_set():
            img[:] = (img[0, 0, 0] + 8) % 256
            hub.offer(img)
            time.sleep(1 / 30)
    threading.Thread(target=feed, daemon=True).start()
    yield f'http://127.0.0.1:{server.port}/wrist'
    stop.set()
    server.stop()
    hub.close()


def test_reads_whole_jpeg_frames_from_the_stream(camera):
    frames, problems = [], []
    r = MjpegReader(camera, frames.append, problems.append)
    r.start()
    try:
        assert wait_for(lambda: len(frames) >= 10), problems
    finally:
        r.stop()
    assert all(f[:2] == b'\xff\xd8' and f[-2:] == b'\xff\xd9' for f in frames)
    assert not problems


def test_says_why_when_nothing_serves_and_stops_when_asked():
    with socket.socket() as s:                  # a port nothing listens on
        s.bind(('127.0.0.1', 0))
        port = s.getsockname()[1]
    frames, problems = [], []
    r = MjpegReader(f'http://127.0.0.1:{port}/wrist', frames.append, problems.append,
                    retry_s=0.05)
    r.start()
    assert wait_for(lambda: len(problems) >= 2)  # it keeps trying
    assert problems[0].startswith('no stream') and not frames
    r.stop()
    assert wait_for(lambda: not r.running())


def test_stopping_mid_stream_ends_the_thread_and_frees_the_camera(camera):
    frames = []
    r = MjpegReader(camera, frames.append, lambda _t: None)
    r.start()
    assert wait_for(lambda: len(frames) >= 3)
    r.stop()
    assert wait_for(lambda: not r.running())
    n = len(frames)
    time.sleep(0.2)
    assert len(frames) == n                     # nothing after stop
