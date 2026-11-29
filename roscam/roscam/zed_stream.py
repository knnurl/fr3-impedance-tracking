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

"""The stationary ZED 2i's left image as MJPEG, for the cell viewer. No ROS.

    ros2 run roscam zed_stream                 # http://127.0.0.1:8092/stationary/stream.mjpg
    ros2 run roscam zed_stream --port 8092 --resolution HD720 --max-hz 15

It opens the camera with the ZED SDK (pyzed) and depth computation OFF: a
viewer needs no depth, and the SDK's depth runs on the GPU of the PC that
also runs the 1 kHz controller. Frames are converted only while someone
watches, at most --max-hz. Without a camera it keeps retrying and says so on
/stats.json, so the viewer can show "not connected" instead of nothing.

Only one process can open the ZED: stop the ACT image recorder first.

With --record-ctrl it also records the panel's EPISODEs, in the layout of
the ACT collector's image recorder (fr3_act/act_data_collector.py), so its
converter reads them unchanged: while the control file says so, every frame
the camera grabs goes to disk. See EpisodeFrames.
"""

import argparse
import json
import pathlib
import queue
import signal
import threading
import time

import cv2

from roscam.mjpeg import FrameHub, MjpegServer

RETRY_S = 3.0
MAX_FAILED_GRABS = 30
JPEG_QUALITY = 95            # the ACT collector's


class ZedCamera:
    """The ZED through pyzed: open(), grab() -> bool, left_bgr(), close()."""

    def __init__(self, resolution='VGA', fps=30):
        import pyzed.sl as sl                       # only where a ZED is used
        self.sl = sl
        self.resolution = resolution
        self.fps = fps
        self.cam = sl.Camera()
        self.mat = sl.Mat()

    def open(self):
        sl = self.sl
        init = sl.InitParameters()
        init.camera_resolution = getattr(sl.RESOLUTION, self.resolution)
        init.camera_fps = self.fps
        init.depth_mode = sl.DEPTH_MODE.NONE
        err = self.cam.open(init)
        if err != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f'ZED open failed: {err}')

    def grab(self):
        return self.cam.grab() == self.sl.ERROR_CODE.SUCCESS

    def left_bgr(self):
        self.cam.retrieve_image(self.mat, self.sl.VIEW.LEFT)
        return cv2.cvtColor(self.mat.get_data(), cv2.COLOR_BGRA2BGR)

    def stamp_ns(self):
        """When the last grabbed image was taken, host clock, ns."""
        return self.cam.get_timestamp(self.sl.TIME_REFERENCE.IMAGE).get_nanoseconds()

    def close(self):
        self.cam.close()


class EpisodeFrames:
    """The ACT image recorder's output, from this camera loop.

    The control file is the ACT collector's: {"recording": bool,
    "images_dir": str}, written by the panel's EPISODE button. While it says
    record, every grabbed frame goes to images_dir as NNNNNN.jpg (JPEG 95,
    BGR, as cv2 writes it) with a line in timestamps.csv:
    frame,timestamp_sec,timestamp_nsec, the ZED's image time. A missing or
    unreadable file means not recording. A writer thread encodes, so the
    camera loop never waits on the disk; a full queue drops the frame and
    counts it, and the numbering stays gapless.
    """

    POLL_S = 0.1

    def __init__(self, ctrl_path, max_queue=60, log=print):
        self.ctrl = pathlib.Path(ctrl_path)
        self.log = log
        self.dir = None
        self.written = 0
        self.dropped = 0
        self._q = queue.Queue(maxsize=max_queue)
        self._csv = None
        self._polled = float('-inf')
        self._thread = threading.Thread(target=self._writer, name='episode_frames',
                                        daemon=True)
        self._thread.start()

    @property
    def recording(self):
        return self.dir is not None

    def poll(self):
        """Read the control file, at most every POLL_S."""
        now = time.monotonic()
        if now - self._polled < self.POLL_S:
            return
        self._polled = now
        try:
            ctrl = json.loads(self.ctrl.read_text())
            want = str(ctrl.get('images_dir') or '') if ctrl.get('recording') else ''
        except (OSError, ValueError, AttributeError):
            want = ''
        if want != (str(self.dir) if self.dir else ''):
            self._q.put(('switch', want))       # waits for room: never dropped
            self.dir = pathlib.Path(want) if want else None

    def offer(self, bgr, stamp_ns):
        if self.dir is None:
            return
        try:
            self._q.put_nowait(('frame', (bgr, int(stamp_ns))))
        except queue.Full:
            self.dropped += 1

    def close(self):
        self._q.put(('switch', ''))
        self._q.put(('quit', None))
        self._thread.join(timeout=10.0)

    def _writer(self):
        folder, n = None, 0
        while True:
            kind, item = self._q.get()
            if kind == 'quit':
                return
            if kind == 'switch':
                if self._csv is not None:
                    self._csv.close()
                    self._csv = None
                    self.log(f'zed_stream: episode frames stopped, {n} in {folder}'
                             + (f', {self.dropped} dropped' if self.dropped else ''))
                folder, n = None, 0
                if item:
                    try:
                        folder = pathlib.Path(item)
                        folder.mkdir(parents=True, exist_ok=True)
                        self._csv = (folder / 'timestamps.csv').open('w')
                        self._csv.write('frame,timestamp_sec,timestamp_nsec\n')
                        self._csv.flush()
                        self.written = self.dropped = 0
                        self.log(f'zed_stream: episode frames -> {folder}')
                    except OSError as e:
                        self.log(f'zed_stream: episode frames NOT recorded ({e})')
                        folder = None
                continue
            if self._csv is None:
                continue
            bgr, stamp = item
            if not cv2.imwrite(str(folder / f'{n:06d}.jpg'), bgr,
                               [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]):
                self.dropped += 1
                continue
            self._csv.write(f'{n},{stamp // 10**9},{stamp % 10**9}\n')
            self._csv.flush()
            n += 1
            self.written = n


def run(camera_factory, hub, stop, log=print, retry_s=RETRY_S, frames=None):
    """Open, stream, and reopen after a failure, until stop is set. With
    frames (EpisodeFrames), record what its control file asks for."""
    while not stop.is_set():
        try:
            camera = camera_factory()
            camera.open()
        except Exception as e:                                  # noqa: BLE001 - retried
            hub.state = f'not connected ({e})'
            log(f'zed_stream: {hub.state} - retrying in {retry_s:.0f} s')
            stop.wait(retry_s)
            continue
        log('zed_stream: camera open')
        failed = 0
        try:
            while not stop.is_set() and failed < MAX_FAILED_GRABS:
                if not camera.grab():
                    failed += 1
                    time.sleep(0.01)
                    continue
                failed = 0
                if frames is not None:
                    frames.poll()
                if frames is not None and frames.recording:
                    bgr = camera.left_bgr()
                    frames.offer(bgr, camera.stamp_ns())
                    if hub.due():
                        hub.offer(bgr)
                    else:
                        hub.offer_seen()
                elif hub.due():
                    hub.offer(camera.left_bgr())
                else:
                    hub.offer_seen()
        finally:
            camera.close()
        if failed >= MAX_FAILED_GRABS:
            hub.state = 'lost the camera'
            log(f'zed_stream: {hub.state} - reopening')
            stop.wait(retry_s)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=8092)
    ap.add_argument('--name', default='stationary')
    ap.add_argument('--resolution', default='VGA', help='VGA, HD720, HD1080 or HD2K')
    ap.add_argument('--fps', type=int, default=30, help='the camera rate')
    ap.add_argument('--max-hz', type=float, default=15.0, help='the stream rate cap')
    ap.add_argument('--quality', type=int, default=80)
    ap.add_argument('--record-ctrl', default='',
                    help="the panel's EPISODE control file; empty = never record")
    args = ap.parse_args(argv)
    hub = FrameHub(max_hz=args.max_hz, quality=args.quality)
    server = MjpegServer({args.name: hub}, host=args.host, port=args.port).start()
    print(f'zed_stream: http://{args.host}:{server.port}/{args.name}/stream.mjpg', flush=True)
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *a: stop.set())
    signal.signal(signal.SIGTERM, lambda *a: stop.set())
    say = (lambda m: print(m, flush=True))
    frames = EpisodeFrames(args.record_ctrl, log=say) if args.record_ctrl else None
    try:
        run(lambda: ZedCamera(args.resolution, args.fps), hub, stop, log=say, frames=frames)
    finally:
        if frames is not None:
            frames.close()
        server.stop()
        hub.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
