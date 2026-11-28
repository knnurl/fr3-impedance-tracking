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
"""

import argparse
import signal
import threading
import time

import cv2

from roscam.mjpeg import FrameHub, MjpegServer

RETRY_S = 3.0
MAX_FAILED_GRABS = 30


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

    def close(self):
        self.cam.close()


def run(camera_factory, hub, stop, log=print, retry_s=RETRY_S):
    """Open, stream, and reopen after a failure, until stop is set."""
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
                if hub.due():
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
    args = ap.parse_args(argv)
    hub = FrameHub(max_hz=args.max_hz, quality=args.quality)
    server = MjpegServer({args.name: hub}, host=args.host, port=args.port).start()
    print(f'zed_stream: http://{args.host}:{server.port}/{args.name}/stream.mjpg', flush=True)
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *a: stop.set())
    signal.signal(signal.SIGTERM, lambda *a: stop.set())
    try:
        run(lambda: ZedCamera(args.resolution, args.fps), hub, stop,
            log=lambda m: print(m, flush=True))
    finally:
        server.stop()
        hub.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
