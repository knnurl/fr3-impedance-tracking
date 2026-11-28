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

"""What the cell viewer shows (view_logic.py), and its camera list."""

import math
import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

import view_logic as V  # noqa: E402

NOW = 1000.0
LOWER = [-2.7, -1.8, -2.9, -3.0, -2.8, 0.5, -3.0]
UPPER = [2.7, 1.8, 2.9, -0.15, 2.8, 4.5, 3.0]
MARGIN = 0.14
READY = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]


def robot(age=0.05, ee=(0.45, 0.0, 0.35), force=(0.0, 3.0, 4.0), q=READY):
    return {'t': NOW - age, 'ee': ee, 'force': force, 'q': q}


def status(state, reason='', level=0, age=0.1):
    return {'t': NOW - age, 'state': state, 'reason': reason, 'level': level}


def test_robot_live_readouts():
    v = V.robot_view(NOW, robot(), {'t': NOW - 0.1, 'p': (0.45, 0.03, 0.39)})
    assert v['tone'] == 'good'
    assert v['ee_mm'] == pytest.approx([450.0, 0.0, 350.0])
    assert v['lead_mm'] == pytest.approx(50.0)
    assert v['force_n'] == pytest.approx(5.0)


def test_robot_stale_or_missing():
    v = V.robot_view(NOW, robot(age=0.8), None)
    assert v['tone'] == 'bad' and 'stale (0.8 s)' in v['text']
    assert v['lead_mm'] is None
    assert V.robot_view(NOW, None, None)['tone'] == 'bad'


def test_an_old_equilibrium_shows_no_lead():
    v = V.robot_view(NOW, robot(), {'t': NOW - 3.0, 'p': (0.5, 0.0, 0.35)})
    assert v['lead_mm'] is None


def test_joints_by_their_room_to_the_limits():
    q = list(READY)
    q[1] = LOWER[1] + 0.10          # inside the margin: the veto acts here
    q[3] = UPPER[3] - 0.20          # inside twice the margin
    joints = V.joints_view(q, LOWER, UPPER, MARGIN)
    assert [j['name'] for j in joints] == [f'J{i}' for i in range(1, 8)]
    assert joints[1]['tone'] == 'bad' and joints[3]['tone'] == 'warn'
    assert joints[0]['tone'] == 'good' and joints[0]['frac'] == pytest.approx(0.5)
    assert joints[1]['room_deg'] == pytest.approx(math.degrees(0.10))
    assert joints[0]['margin_frac'] == pytest.approx(MARGIN / 5.4)
    assert V.joints_view(None, LOWER, UPPER, MARGIN) == []


def test_a_joint_past_its_limit_stays_on_the_bar():
    q = list(READY)
    q[0] = UPPER[0] + 0.1
    j = V.joints_view(q, LOWER, UPPER, MARGIN)[0]
    assert j['frac'] == 1.0 and j['tone'] == 'bad'


def test_node_states_and_levels():
    assert V.node_view(NOW, None) == {'tone': 'idle', 'state': 'not running', 'reason': '',
                                      'active': False}
    assert V.node_view(NOW, status('idle'))['active'] is False
    engaged = V.node_view(NOW, status('engaged'))
    assert engaged['active'] and engaged['tone'] == 'live'
    assert V.node_view(NOW, status('ready', 'headset input stale', 1))['tone'] == 'warn'
    assert V.node_view(NOW, status('idle', 'TRACK is running', 2))['tone'] == 'bad'
    # GRIP drives the arm only while busy; holding means the Hand holds a part.
    assert V.node_view(NOW, status('holding'), active_states=('busy',))['active'] is False
    assert V.node_view(NOW, status('busy'), active_states=('busy',))['active'] is True


def test_the_header_names_the_session_and_flags_two():
    idle = V.node_view(NOW, status('idle'))
    teleop = V.node_view(NOW, status('engaged', 'lead 70 mm cut to 60 mm'))
    track = V.node_view(NOW, status('tracking'))
    m = V.mode_view(teleop, idle, idle)
    assert m['name'] == 'TELEOP' and m['text'] == 'engaged - lead 70 mm cut to 60 mm'
    assert V.mode_view(idle, idle, idle)['name'] == 'no session'
    both = V.mode_view(teleop, track, idle)
    assert both['tone'] == 'bad' and both['name'] == 'TELEOP + TRACK'
    assert 'STOP NOW' in both['text']


def test_link_numbers():
    link = {'t': NOW - 0.5, 'connected': 'true', 'rate_hz': '72.0', 'rtt_p50_ms': '8.4'}
    assert V.link_view(NOW, link) == {'tone': 'good', 'text': '72 frames/s, 8 ms round trip'}
    assert V.link_view(NOW, dict(link, rate_hz='40.0'))['tone'] == 'warn'
    assert 'no round trip yet' in V.link_view(NOW, dict(link, rtt_p50_ms='nan'))['text']
    assert V.link_view(NOW, dict(link, connected='false'))['text'] == 'no page connected'
    assert V.link_view(NOW, dict(link, t=NOW - 5.0)) is None
    assert V.link_view(NOW, None) is None
    assert V.link_view(NOW, dict(link, rate_hz='?'))['tone'] == 'warn'


def test_cameras():
    good = {'state': 'streaming', 'capture_hz': 15.0, 'stream_hz': 14.5, 'age_s': 0.05}
    assert V.camera_view(NOW, {'stats': good}) == {
        'tone': 'good', 'text': '15 Hz camera, 14 Hz to viewers'}
    assert V.camera_view(NOW, {'stats': dict(good, age_s=2.5)})['text'] == 'stalled (2.5 s)'
    off = V.camera_view(NOW, {'stats': {'state': 'not connected (CAMERA NOT DETECTED)'}})
    assert off == {'tone': 'bad', 'text': 'not connected (CAMERA NOT DETECTED)'}
    down = V.camera_view(NOW, {'stats': None, 'error': 'Connection refused'})
    assert down == {'tone': 'bad', 'text': 'stream not reachable (Connection refused)'}


def test_the_whole_view():
    cams = {'wrist': {'label': 'Wrist (D405)', 'stats': None, 'error': 'refused'}}
    statuses = {'teleop': status('engaged'), 'grip': status('holding')}
    v = V.view(NOW, robot(), None, statuses, None, 0.04, cams, LOWER, UPPER, MARGIN)
    assert set(v) == {'robot', 'joints', 'gripper_mm', 'mode', 'teleop', 'track', 'grip',
                      'cams'}
    assert v['mode']['name'] == 'TELEOP' and v['teleop']['link'] is None
    assert v['track']['state'] == 'not running' and v['grip']['active'] is False
    assert v['gripper_mm'] == pytest.approx(40.0)
    assert v['cams']['wrist']['label'] == 'Wrist (D405)' and v['cams']['wrist']['tone'] == 'bad'


def test_a_running_session_whose_status_went_quiet_is_flagged():
    v = V.view(NOW, robot(), None, {'teleop': status('engaged', age=8.0)}, None, None, {},
               LOWER, UPPER, MARGIN)
    assert v['teleop']['tone'] == 'warn' and v['teleop']['reason'] == 'status 8 s old'


def test_camera_list_parsing():
    from cell_view import parse_cameras
    cams = parse_cameras(['wrist|Wrist (D405)|http://127.0.0.1:8091/wrist/',
                          'stationary|Cell (ZED 2i)|http://127.0.0.1:8092/stationary'])
    assert list(cams) == ['wrist', 'stationary']
    assert cams['wrist'] == {'label': 'Wrist (D405)', 'base': 'http://127.0.0.1:8091/wrist'}
    for bad in (['wrist|http://x'], ['|label|http://x'], ['a|b|c|d']):
        with pytest.raises(ValueError):
            parse_cameras(bad)
