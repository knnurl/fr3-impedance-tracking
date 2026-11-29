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

"""The MJPEG streams behind the cell viewer: the hub, the server, the ZED
streamer's loop with a fake camera, and cam_pub serving its colour frames."""

import json
import pathlib
import socket
import tempfile
import threading
import time
import urllib.error
import urllib.request

import cv2
import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter

from roscam import zed_stream
from roscam.mjpeg import FrameHub, MjpegServer, read_frames


def image(value=0, shape=(120, 160)):
    img = np.zeros(shape + (3,), np.uint8)
    img[:, :, 1] = value
    return img


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def feed(hub, stop, value=lambda i: i % 256, period=0.01):
    """A camera offering frames until stop is set."""
    def run():
        i = 0
        while not stop.is_set():
            hub.offer(image(value(i)))
            i += 1
            time.sleep(period)
    t = threading.Thread(target=run, daemon=True)
    t.start()
    return t


def decode(jpeg):
    return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)


def get(url):
    with urllib.request.urlopen(url, timeout=5) as r:
        return r.status, r.headers.get('Content-Type'), r.read()


# --- the hub ------------------------------------------------------------------

def test_nothing_is_copied_or_encoded_while_nobody_watches():
    hub = FrameHub(max_hz=100)
    for i in range(5):
        hub.offer(image(i))
    time.sleep(0.1)
    assert hub.latest_jpeg() is None
    s = hub.stats()
    assert s['state'] == 'streaming' and s['capture_hz'] > 0 and s['stream_hz'] == 0
    hub.close()


def test_a_watcher_gets_the_newest_frame_as_jpeg():
    hub = FrameHub(max_hz=100)
    hub.watch()
    hub.offer(image(200))
    got = hub.next_jpeg(0, timeout_s=2.0)
    assert got is not None
    seq, jpeg = got
    img = decode(jpeg)
    assert img.shape == (120, 160, 3) and abs(int(img[60, 80, 1]) - 200) <= 3
    assert hub.next_jpeg(seq, timeout_s=0.1) is None      # nothing newer
    hub.close()


def test_the_frame_is_copied_so_the_caller_may_draw_on_it():
    hub = FrameHub(max_hz=100)
    hub.watch()
    frame = image(100)
    hub.offer(frame)
    frame[:] = 255                                        # cam_pub draws its overlay after
    _, jpeg = hub.next_jpeg(0, timeout_s=2.0)
    assert abs(int(decode(jpeg)[60, 80, 1]) - 100) <= 3
    hub.close()


def test_the_stream_rate_is_capped():
    hub = FrameHub(max_hz=10)
    hub.watch()
    stop = threading.Event()
    feed(hub, stop, period=0.002)                         # a 500 Hz camera
    time.sleep(1.0)
    stop.set()
    s = hub.stats()
    assert s['capture_hz'] > 100
    assert s['stream_hz'] <= 11
    hub.close()


def test_wide_frames_are_scaled_down():
    hub = FrameHub(max_hz=100, max_width=80)
    hub.watch()
    hub.offer(image(50))
    _, jpeg = hub.next_jpeg(0, timeout_s=2.0)
    assert decode(jpeg).shape == (60, 80, 3)
    hub.close()


def test_age_grows_when_the_camera_stops():
    hub = FrameHub()
    hub.offer_seen()
    time.sleep(0.3)
    assert hub.stats()['age_s'] >= 0.25
    hub.close()


# --- the server ---------------------------------------------------------------

@pytest.fixture
def served():
    hub = FrameHub(max_hz=50)
    server = MjpegServer({'cam': hub}, port=0).start()
    stop = threading.Event()
    yield hub, server, stop
    stop.set()
    server.stop()
    hub.close()


def test_the_stream_is_a_multipart_of_jpegs(served):
    hub, server, stop = served
    feed(hub, stop)
    frames = read_frames(f'http://127.0.0.1:{server.port}/cam/stream.mjpg', 5)
    assert len(frames) == 5
    assert all(decode(f).shape == (120, 160, 3) for f in frames)


def test_stats_frame_and_errors(served):
    hub, server, stop = served
    base = f'http://127.0.0.1:{server.port}'
    with pytest.raises(urllib.error.HTTPError) as e:
        get(base + '/cam/frame.jpg')                      # nobody has watched yet
    assert e.value.code == 503
    with pytest.raises(urllib.error.HTTPError) as e:
        get(base + '/nope/stream.mjpg')
    assert e.value.code == 404
    feed(hub, stop)
    read_frames(base + '/cam/stream.mjpg', 2)
    code, ctype, body = get(base + '/cam/frame.jpg')
    assert code == 200 and ctype == 'image/jpeg' and decode(body) is not None
    code, ctype, body = get(base + '/stats.json')
    stats = json.loads(body)
    assert code == 200 and set(stats) == {'cam'} and stats['cam']['state'] == 'streaming'


def test_a_stalled_viewer_holds_up_nobody(served):
    hub, server, stop = served
    feed(hub, stop)
    stalled = socket.create_connection(('127.0.0.1', server.port))
    stalled.sendall(b'GET /cam/stream.mjpg HTTP/1.1\r\nHost: x\r\n\r\n')   # never reads
    t0 = time.monotonic()
    frames = read_frames(f'http://127.0.0.1:{server.port}/cam/stream.mjpg', 20)
    assert len(frames) == 20 and time.monotonic() - t0 < 3.0
    stalled.close()


def test_watchers_are_counted_and_released(served):
    hub, server, stop = served
    feed(hub, stop)
    read_frames(f'http://127.0.0.1:{server.port}/cam/stream.mjpg', 2)
    deadline = time.monotonic() + 3.0
    while hub.stats()['watchers'] and time.monotonic() < deadline:
        time.sleep(0.05)
    assert hub.stats()['watchers'] == 0                   # back to zero cost


def test_stop_frees_the_port():
    hub = FrameHub()
    server = MjpegServer({'cam': hub}, port=0).start()
    port = server.port
    server.stop()
    hub.close()
    with socket.socket() as s:
        s.bind(('127.0.0.1', port))


# --- the ZED streamer's loop, with a fake camera ---------------------------------

class FakeZed:
    opened = 0
    fail_opens = 2

    def __init__(self, grabs_before_loss=None):
        self.grabs_left = grabs_before_loss

    def open(self):
        FakeZed.opened += 1
        if FakeZed.opened <= FakeZed.fail_opens:
            raise RuntimeError('CAMERA NOT DETECTED')

    def grab(self):
        time.sleep(0.005)
        if self.grabs_left is not None:
            if self.grabs_left <= 0:
                return False
            self.grabs_left -= 1
        return True

    def left_bgr(self):
        return image(77)

    def close(self):
        pass


def test_zed_stream_retries_until_the_camera_appears_then_streams():
    FakeZed.opened, FakeZed.fail_opens = 0, 2
    hub = FrameHub(max_hz=100)
    stop = threading.Event()
    states = []
    t = threading.Thread(target=zed_stream.run, args=(FakeZed, hub, stop),
                         kwargs={'log': states.append, 'retry_s': 0.05}, daemon=True)
    t.start()
    hub.watch()
    got = hub.next_jpeg(0, timeout_s=3.0)
    stop.set()
    t.join(timeout=3.0)
    assert FakeZed.opened == 3
    assert any('not connected (CAMERA NOT DETECTED)' in s for s in states)
    assert got is not None and abs(int(decode(got[1])[60, 80, 1]) - 77) <= 3
    assert not t.is_alive()
    hub.close()


def test_zed_stream_reopens_a_lost_camera():
    FakeZed.opened, FakeZed.fail_opens = 0, 0
    hub = FrameHub()
    stop = threading.Event()
    log = []
    t = threading.Thread(target=zed_stream.run,
                         args=(lambda: FakeZed(grabs_before_loss=5), hub, stop),
                         kwargs={'log': log.append, 'retry_s': 0.05}, daemon=True)
    t.start()
    deadline = time.monotonic() + 5.0
    while FakeZed.opened < 2 and time.monotonic() < deadline:
        time.sleep(0.02)
    stop.set()
    t.join(timeout=3.0)
    assert FakeZed.opened >= 2 and any('lost the camera' in m for m in log)
    hub.close()


def test_zed_stream_counts_frames_nobody_watches_without_converting_them():
    FakeZed.opened, FakeZed.fail_opens = 0, 0
    converted = []

    class Counting(FakeZed):
        def left_bgr(self):
            converted.append(1)
            return image(1)

    hub = FrameHub()
    stop = threading.Event()
    t = threading.Thread(target=zed_stream.run, args=(Counting, hub, stop),
                         kwargs={'log': lambda m: None}, daemon=True)
    t.start()
    time.sleep(0.4)
    stop.set()
    t.join(timeout=3.0)
    assert hub.stats()['capture_hz'] > 10 and not converted
    hub.close()


class StampedZed(FakeZed):
    def stamp_ns(self):
        return time.time_ns()


def _record(ctrl_steps, frames_ctrl):
    """Run the loop with EpisodeFrames; ctrl_steps: (control file text or
    None to delete it, seconds to keep it)."""
    FakeZed.opened, FakeZed.fail_opens = 0, 0
    frames = zed_stream.EpisodeFrames(frames_ctrl, log=lambda m: None)
    hub, stop = FrameHub(), threading.Event()
    t = threading.Thread(target=zed_stream.run, args=(StampedZed, hub, stop),
                         kwargs={'log': lambda m: None, 'frames': frames}, daemon=True)
    t.start()
    for text, seconds in ctrl_steps:
        if text is None:
            frames_ctrl.unlink(missing_ok=True)
        else:
            frames_ctrl.write_text(text)
        time.sleep(seconds)
    stop.set()
    t.join(timeout=3.0)
    frames.close()
    hub.close()


def _rows(images):
    return (images / 'timestamps.csv').read_text().splitlines()


def test_zed_stream_records_episode_frames_in_the_act_layout():
    with tempfile.TemporaryDirectory() as tmp:
        root = pathlib.Path(tmp)
        ctrl, ep = root / 'ctrl.json', root / 'episode_0000_x' / 'images'
        _record([(None, 0.3),
                 (json.dumps({'recording': True, 'images_dir': str(ep)}), 0.5),
                 (json.dumps({'recording': False, 'images_dir': ''}), 0.4)], ctrl)
        rows, jpgs = _rows(ep), sorted(ep.glob('*.jpg'))
        assert rows[0] == 'frame,timestamp_sec,timestamp_nsec'
        assert len(rows) - 1 == len(jpgs) > 10
        assert [r.split(',')[0] for r in rows[1:]] == [str(i) for i in range(len(jpgs))]
        assert [j.name for j in jpgs[:2]] == ['000000.jpg', '000001.jpg']
        stamps = [int(a) * 10**9 + int(b) for _, a, b in (r.split(',') for r in rows[1:])]
        assert stamps == sorted(stamps) and all(0 <= int(r.split(',')[2]) < 10**9
                                                for r in rows[1:])
        assert abs(int(cv2.imread(str(jpgs[0]))[60, 80, 1]) - 77) <= 3
        assert sorted(root.rglob('*.jpg')) == jpgs       # nothing outside the episode


def test_episode_frames_stop_at_the_stop_and_switch_folders():
    with tempfile.TemporaryDirectory() as tmp:
        root = pathlib.Path(tmp)
        ctrl, a, b = root / 'ctrl.json', root / 'a' / 'images', root / 'b' / 'images'
        _record([(json.dumps({'recording': True, 'images_dir': str(a)}), 0.4),
                 (json.dumps({'recording': True, 'images_dir': str(b)}), 0.4),
                 ('{"recording": tr', 0.3),               # torn: not recording
                 (json.dumps({'recording': False, 'images_dir': str(a)}), 0.3)], ctrl)
        for d in (a, b):
            rows = _rows(d)
            assert len(rows) - 1 == len(list(d.glob('*.jpg'))) > 5, d
            assert rows[1].startswith('0,'), d
        assert len(_rows(b)) < 1.5 * len(_rows(a))       # b stopped after its 0.4 s too


# --- cam_pub ----------------------------------------------------------------------

@pytest.fixture(scope='module')
def ros():
    rclpy.init(domain_id=88)                        # never the cell's domain
    yield
    rclpy.shutdown()


def test_cam_pub_serves_its_colour_frames(ros):
    from roscam.cam_pub import ArucoPosePublisher
    port = free_port()
    node = ArucoPosePublisher(parameter_overrides=[
        Parameter('source', value='external'), Parameter('stream_port', value=port)])
    stop = threading.Event()

    def frames():
        while not stop.is_set():
            node.process_frame(image(150), node.self_stamped_header())
            time.sleep(0.02)
    threading.Thread(target=frames, daemon=True).start()
    try:
        got = read_frames(f'http://127.0.0.1:{port}/wrist/stream.mjpg', 3)
        assert len(got) == 3 and abs(int(decode(got[0])[60, 80, 1]) - 150) <= 3
    finally:
        stop.set()
        node.destroy_node()


def test_cam_pub_lives_on_when_the_stream_port_is_taken(ros):
    from roscam.cam_pub import ArucoPosePublisher
    with socket.socket() as busy:
        busy.bind(('127.0.0.1', 0))
        busy.listen()
        node = ArucoPosePublisher(parameter_overrides=[
            Parameter('source', value='external'),
            Parameter('stream_port', value=busy.getsockname()[1])])
        try:
            assert node.stream_hub is None
            node.process_frame(image(1), node.self_stamped_header())   # no stream, no error
        finally:
            node.destroy_node()


def test_cam_pub_has_no_stream_by_default(ros):
    from roscam.cam_pub import ArucoPosePublisher
    node = ArucoPosePublisher(parameter_overrides=[Parameter('source', value='external')])
    try:
        assert node.stream_hub is None and node.stream_server is None
    finally:
        node.destroy_node()
