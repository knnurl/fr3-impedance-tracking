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

"""The WebSocket protocol between the WebXR page and the bridge. No ROS here.

Page to bridge, one JSON text message per XR frame:

    {"type": "frame",
     "session": 123456789,        # random per XRSession, uint32
     "seq": 42,                   # frame counter from page load, uint32
     "t": 81234.5,                # XRFrame time, ms, the page's performance.now() clock
     "space": "local",            # the reference space the pose is in
     "resets": 0,                 # reference-space reset events seen, uint32
     "visibility": "visible",     # XRSession.visibilityState
     "tracked": true,             # false if the pose is emulated or missing
     "grip": {"p": [x, y, z], "q": [x, y, z, w]},   # right grip space, m; null if none
     "buttons": [{"v": 0.0, "p": false}, ...],      # gamepad, xr-standard order
     "axes": [0.0, 0.0, 0.0, 0.0],                  # gamepad, xr-standard order
     "presses": 3,                # grip presses the page has counted, uint32
     "rtt_ms": 12.5}              # optional: the page's last echo round trip

Bridge to page:

    {"type": "hello", "version": 1}                  on connect
    {"type": "echo", "seq": 42}                      per frame, at once: the page
                                                     times the round trip on its own clock
    {"type": "feedback", "event": 5, "name": "ENGAGED", "reason": ""}
    {"type": "contact", "level": 0.4}                how hard the arm presses, 0 to 1,
                                                     for the right controller's vibration
    {"type": "bye", "reason": "..."}                 when a newer page takes over

A frame that fails any check is dropped whole and counted: nothing half
parsed ever reaches the robot.
"""

import json
import math

VERSION = 1
UINT32_MAX = 2 ** 32 - 1
VISIBILITIES = ('visible', 'visible-blurred', 'hidden')
# xr-standard gamepad mapping (WebXR Gamepads Module).
BUTTON_TRIGGER, BUTTON_SQUEEZE, BUTTON_TOUCHPAD, BUTTON_THUMBSTICK, BUTTON_A, BUTTON_B = range(6)
AXIS_THUMBSTICK_X, AXIS_THUMBSTICK_Y = 2, 3
MAX_BUTTONS = 16
MAX_AXES = 8


class FrameError(ValueError):
    """Why a frame was rejected."""


def _reject_constant(name):
    # json.loads would otherwise turn NaN and Infinity into floats.
    raise FrameError(f'non-finite number {name} in the frame')


def _uint32(frame, key):
    v = frame.get(key)
    if isinstance(v, bool) or not isinstance(v, int) or not 0 <= v <= UINT32_MAX:
        raise FrameError(f'"{key}" must be an integer in [0, 2^32)')
    return v


def _number(v, what):
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise FrameError(f'{what} must be a finite number')
    return float(v)


def _vector(v, n, what):
    if not isinstance(v, list) or len(v) != n:
        raise FrameError(f'{what} must be a list of {n} numbers')
    return [_number(x, what) for x in v]


def parse_frame(text):
    """One page message to a dict of XrInput fields (no header), or FrameError."""
    try:
        frame = json.loads(text, parse_constant=_reject_constant)
    except FrameError:
        raise
    except ValueError as e:
        raise FrameError(f'not JSON: {e}') from None
    if not isinstance(frame, dict) or frame.get('type') != 'frame':
        raise FrameError('not a frame message')

    out = {
        'xr_session': _uint32(frame, 'session'),
        'seq': _uint32(frame, 'seq'),
        'headset_time_ms': _number(frame.get('t'), '"t"'),
        'space_resets': _uint32(frame, 'resets'),
        'squeeze_presses': _uint32(frame, 'presses'),
    }
    space = frame.get('space')
    if not isinstance(space, str) or not space.replace('-', '').isalnum() or len(space) > 32:
        raise FrameError('"space" must be a reference space name')
    out['frame_id'] = 'xr_' + space.replace('-', '_')
    visibility = frame.get('visibility')
    if visibility not in VISIBILITIES:
        raise FrameError(f'"visibility" must be one of {VISIBILITIES}')
    out['visibility'] = visibility
    tracked = frame.get('tracked')
    if not isinstance(tracked, bool):
        raise FrameError('"tracked" must be true or false')

    grip = frame.get('grip')
    if grip is None:
        # No pose at all: the node treats untracked as a fault before it
        # looks at the position, so the identity here never drives anything.
        tracked = False
        p, q = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]
    else:
        if not isinstance(grip, dict):
            raise FrameError('"grip" must be {"p": [...], "q": [...]} or null')
        p = _vector(grip.get('p'), 3, 'grip "p"')
        q = _vector(grip.get('q'), 4, 'grip "q"')
        norm = math.sqrt(sum(x * x for x in q))
        if not 0.9 <= norm <= 1.1:
            raise FrameError(f'grip "q" is not a unit quaternion (|q| = {norm:.3f})')
        q = [x / norm for x in q]
    out['tracked'] = tracked
    out['position'] = p
    out['orientation'] = q

    buttons = frame.get('buttons')
    if not isinstance(buttons, list) or len(buttons) > MAX_BUTTONS:
        raise FrameError(f'"buttons" must be a list of at most {MAX_BUTTONS}')
    values, pressed = [], []
    for b in buttons:
        if not isinstance(b, dict) or not isinstance(b.get('p'), bool):
            raise FrameError('each button must be {"v": number, "p": true|false}')
        v = _number(b.get('v'), 'a button value')
        if not 0.0 <= v <= 1.0:
            raise FrameError('a button value must be in [0, 1]')
        values.append(v)
        pressed.append(b['p'])
    axes = frame.get('axes')
    if not isinstance(axes, list) or len(axes) > MAX_AXES:
        raise FrameError(f'"axes" must be a list of at most {MAX_AXES}')
    axes = [_number(a, 'an axis') for a in axes]
    if any(not -1.0 <= a <= 1.0 for a in axes):
        raise FrameError('an axis must be in [-1, 1]')
    out['button_values'] = values
    out['button_pressed'] = pressed
    out['axes'] = axes

    def value(i):
        return values[i] if i < len(values) else 0.0

    def down(i):
        return pressed[i] if i < len(pressed) else False

    def axis(i):
        return axes[i] if i < len(axes) else 0.0

    out['squeeze'] = value(BUTTON_SQUEEZE)
    out['trigger'] = value(BUTTON_TRIGGER)
    out['thumbstick_click'] = down(BUTTON_THUMBSTICK)
    out['button_a'] = down(BUTTON_A)
    out['button_b'] = down(BUTTON_B)
    out['thumbstick_x'] = axis(AXIS_THUMBSTICK_X)
    out['thumbstick_y'] = axis(AXIS_THUMBSTICK_Y)

    # The left controller: {"stick": [x, y], "x": bool, "y": bool, "grip": 0-1};
    # absent or null when the page sees no left controller. "grip" is
    # optional (an older page sends none): 0.
    left = frame.get('left')
    out['left_present'] = left is not None
    out['left_thumbstick_x'] = out['left_thumbstick_y'] = 0.0
    out['left_button_x'] = out['left_button_y'] = False
    out['left_squeeze'] = 0.0
    if left is not None:
        if not isinstance(left, dict):
            raise FrameError('"left" must be {"stick": [x, y], "x": bool, "y": bool} or null')
        stick = _vector(left.get('stick'), 2, '"left" stick')
        if any(not -1.0 <= v <= 1.0 for v in stick):
            raise FrameError('"left" stick axes must be in [-1, 1]')
        if not isinstance(left.get('x'), bool) or not isinstance(left.get('y'), bool):
            raise FrameError('"left" x and y must be true or false')
        out['left_thumbstick_x'], out['left_thumbstick_y'] = stick
        out['left_button_x'], out['left_button_y'] = left['x'], left['y']
        grip = left.get('grip', 0.0)
        if (isinstance(grip, bool) or not isinstance(grip, (int, float))
                or not 0.0 <= grip <= 1.0):
            raise FrameError('"left" grip must be a number in [0, 1]')
        out['left_squeeze'] = float(grip)

    rtt = frame.get('rtt_ms')
    out['rtt_ms'] = None if rtt is None else _number(rtt, '"rtt_ms"')
    if out['rtt_ms'] is not None and out['rtt_ms'] < 0.0:
        raise FrameError('"rtt_ms" must not be negative')
    return out


def hello():
    return json.dumps({'type': 'hello', 'version': VERSION})


def echo(seq):
    return json.dumps({'type': 'echo', 'seq': seq})


def feedback(event, name, reason):
    return json.dumps({'type': 'feedback', 'event': event, 'name': name, 'reason': reason})


def contact(level):
    """teleop_node's haptic level, kept in [0, 1]; anything else is 0."""
    level = float(level)
    level = min(1.0, max(0.0, level)) if math.isfinite(level) else 0.0
    return json.dumps({'type': 'contact', 'level': round(level, 3)})


def bye(reason):
    return json.dumps({'type': 'bye', 'reason': reason})


def percentile(sorted_values, q):
    """The q-quantile (0..1) of an already sorted list, nearest rank."""
    if not sorted_values:
        return math.nan
    i = min(len(sorted_values) - 1, max(0, math.ceil(q * len(sorted_values)) - 1))
    return sorted_values[i]


class LinkStats:
    """What M1 asks of the link: frame rate, gaps, lost frames, round trip.

    Fed with arrival times on the bridge's clock (s) and the page's round
    trips (ms); read once per report period, which also starts the next one.
    The totals run for the whole connection.
    """

    GAP_S = 0.050  # a gap worth counting: more than 3 frames at 72 Hz

    def __init__(self):
        self.frames = self.bad = self.lost = self.gaps = 0
        self.max_gap_s = 0.0
        self._last_arrival = None
        self._last_seq = None
        self._period_frames = 0
        self._period_max_gap_s = 0.0
        self._period_rtts = []
        self._period_start = None

    def frame(self, arrival_s, seq, rtt_ms=None):
        if self._period_start is None:
            self._period_start = arrival_s
        if self._last_arrival is not None:
            gap = arrival_s - self._last_arrival
            self._period_max_gap_s = max(self._period_max_gap_s, gap)
            self.max_gap_s = max(self.max_gap_s, gap)
            if gap > self.GAP_S:
                self.gaps += 1
        if self._last_seq is not None and seq > self._last_seq + 1:
            self.lost += seq - self._last_seq - 1  # dropped before the bridge
        self._last_arrival = arrival_s
        self._last_seq = seq
        self.frames += 1
        self._period_frames += 1
        if rtt_ms is not None:
            self._period_rtts.append(rtt_ms)

    def rejected(self):
        self.bad += 1

    def reset_link(self):
        """A new connection: the next frame is not a gap after the old one."""
        self._last_arrival = None
        self._last_seq = None

    def report(self, now_s):
        """The period's numbers, then a new period."""
        span = now_s - self._period_start if self._period_start is not None else 0.0
        rtts = sorted(self._period_rtts)
        out = {
            'rate_hz': self._period_frames / span if span > 0 else 0.0,
            'max_gap_ms': self._period_max_gap_s * 1000.0,
            'rtt_p50_ms': percentile(rtts, 0.50),
            'rtt_p95_ms': percentile(rtts, 0.95),
            'rtt_max_ms': rtts[-1] if rtts else math.nan,
            'one_way_p50_ms': percentile(rtts, 0.50) / 2.0,
            'frames': self.frames,
            'lost': self.lost,
            'gaps_over_50ms': self.gaps,
            'worst_gap_ms': self.max_gap_s * 1000.0,
            'rejected': self.bad,
        }
        self._period_frames = 0
        self._period_max_gap_s = 0.0
        self._period_rtts = []
        self._period_start = now_s
        return out
