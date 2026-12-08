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

"""The bridge's protocol: frame parsing, validation and link statistics."""

import copy
import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from fr3_teleop_bridge.protocol import contact, FrameError, LinkStats, parse_frame  # noqa: E402

# A Quest Touch controller frame: trigger half pulled, grip held, A down,
# thumbstick pushed right and away.
GOOD = {
    'type': 'frame', 'session': 123456789, 'seq': 42, 't': 81234.5, 'space': 'local',
    'resets': 1, 'visibility': 'visible', 'tracked': True,
    'grip': {'p': [0.1, 1.2, -0.3], 'q': [0.0, 0.0, 0.0, 1.0]},
    'buttons': [{'v': 0.5, 'p': False}, {'v': 1.0, 'p': True}, {'v': 0.0, 'p': False},
                {'v': 0.0, 'p': False}, {'v': 1.0, 'p': True}, {'v': 0.0, 'p': False}],
    'axes': [0.0, 0.0, 0.25, -0.75], 'presses': 3, 'rtt_ms': 12.5,
}


def frame(**changes):
    f = copy.deepcopy(GOOD)
    f.update(changes)
    return json.dumps(f)


def test_a_good_frame_maps_every_field():
    out = parse_frame(json.dumps(GOOD))
    assert (out['xr_session'], out['seq'], out['space_resets'], out['squeeze_presses']) == \
        (123456789, 42, 1, 3)
    assert out['headset_time_ms'] == 81234.5
    assert out['frame_id'] == 'xr_local'
    assert out['visibility'] == 'visible' and out['tracked'] is True
    assert out['position'] == [0.1, 1.2, -0.3] and out['orientation'] == [0.0, 0.0, 0.0, 1.0]
    # The named fields come from the xr-standard positions.
    assert out['trigger'] == 0.5 and out['squeeze'] == 1.0
    assert out['button_a'] is True and out['button_b'] is False
    assert out['thumbstick_click'] is False
    assert (out['thumbstick_x'], out['thumbstick_y']) == (0.25, -0.75)
    assert out['button_values'] == [0.5, 1.0, 0.0, 0.0, 1.0, 0.0]
    assert out['button_pressed'] == [False, True, False, False, True, False]
    assert out['axes'] == [0.0, 0.0, 0.25, -0.75]
    assert out['rtt_ms'] == 12.5


def test_a_short_gamepad_reads_as_untouched():
    out = parse_frame(frame(buttons=[], axes=[]))
    assert out['squeeze'] == 0.0 and out['trigger'] == 0.0
    assert out['button_a'] is False and out['thumbstick_x'] == 0.0


def test_no_pose_is_untracked():
    out = parse_frame(frame(grip=None))
    assert out['tracked'] is False


def test_a_quaternion_is_normalised():
    out = parse_frame(frame(grip={'p': [0, 0, 0], 'q': [0, 0, 0, 1.05]}))
    assert out['orientation'] == pytest.approx([0, 0, 0, 1.0])


def test_the_reference_space_names_the_frame():
    assert parse_frame(frame(space='local-floor'))['frame_id'] == 'xr_local_floor'


@pytest.mark.parametrize('bad', [
    'not json',
    json.dumps([1, 2]),
    frame(type='hello'),
    frame(session=-1),
    frame(session=2 ** 32),
    frame(seq=1.5),
    frame(seq=True),
    frame(t='81234'),
    frame(resets=None),
    frame(presses='3'),
    frame(space='local; rm -rf'),
    frame(visibility='gone'),
    frame(tracked='yes'),
    frame(grip={'p': [0, 0], 'q': [0, 0, 0, 1]}),
    frame(grip={'p': [0, 0, 0], 'q': [0, 0, 0, 2]}),
    frame(grip={'p': [0, 0, 'x'], 'q': [0, 0, 0, 1]}),
    frame(buttons=[{'v': 1.5, 'p': True}]),
    frame(buttons=[{'v': 0.5}]),
    frame(buttons=[{'v': 0, 'p': False}] * 17),
    frame(axes=[0, 0, 1.5, 0]),
    frame(axes=[0] * 9),
    frame(rtt_ms=-1),
])
def test_a_bad_frame_is_rejected_whole(bad):
    with pytest.raises(FrameError):
        parse_frame(bad)


@pytest.mark.parametrize('constant', ['NaN', 'Infinity', '-Infinity'])
def test_non_finite_numbers_are_rejected(constant):
    # Python's json would accept these as floats; the protocol must not.
    text = json.dumps(GOOD).replace('81234.5', constant)
    with pytest.raises(FrameError):
        parse_frame(text)


def test_link_stats_rate_gaps_lost_and_round_trip():
    s = LinkStats()
    t = 100.0
    seq = 0
    for i in range(72):                 # one second at 72 Hz, one round trip each
        seq += 1
        s.frame(t, seq, rtt_ms=10.0 + i % 10)
        t += 1.0 / 72.0
    t += 0.2                            # a 200 ms stall that lost 5 frames
    seq += 6
    s.frame(t, seq)
    r = s.report(t)
    assert r['rate_hz'] == pytest.approx(73 / (t - 100.0))
    assert r['max_gap_ms'] == pytest.approx(200.0 + 1000.0 / 72.0, abs=0.01)
    assert r['gaps_over_50ms'] == 1
    assert r['lost'] == 5
    assert r['rtt_p50_ms'] == 14.0 and r['rtt_p95_ms'] == 19.0 and r['rtt_max_ms'] == 19.0
    assert r['one_way_p50_ms'] == 7.0
    # A new period starts empty; totals carry on.
    r2 = s.report(t + 1.0)
    assert r2['rate_hz'] == 0.0 and math.isnan(r2['rtt_p50_ms'])
    assert r2['frames'] == 73 and r2['lost'] == 5


def test_a_new_connection_is_not_a_gap_or_a_loss():
    s = LinkStats()
    s.frame(0.0, 500)
    s.reset_link()
    s.frame(5.0, 1)                     # a reloaded page restarts its counter
    r = s.report(5.0)
    assert r['gaps_over_50ms'] == 0 and r['lost'] == 0


def test_the_left_controller_is_optional_and_checked():
    out = parse_frame(frame())
    assert out['left_present'] is False and out['left_thumbstick_x'] == 0.0
    assert out['left_button_x'] is False and out['left_button_y'] is False
    out = parse_frame(frame(left={'stick': [0.5, -0.25], 'x': True, 'y': False}))
    assert out['left_present'] is True
    assert (out['left_thumbstick_x'], out['left_thumbstick_y']) == (0.5, -0.25)
    assert out['left_button_x'] is True and out['left_button_y'] is False
    assert out['left_squeeze'] == 0.0           # an older page sends no grip
    out = parse_frame(frame(left={'stick': [0.0, 0.0], 'x': False, 'y': False, 'grip': 0.75}))
    assert out['left_squeeze'] == 0.75
    for grip in (1.5, -0.1, 'a', True, float('nan'), None):
        with pytest.raises(FrameError):
            parse_frame(frame(left={'stick': [0.0, 0.0], 'x': False, 'y': False, 'grip': grip}))
    for bad in ({'stick': [1.5, 0.0], 'x': False, 'y': False}, {'stick': [0.0], 'x': False,
                'y': False}, {'stick': [0.0, 0.0], 'x': 1, 'y': False}, [0.0, 0.0], 'x',
                {'stick': [float('nan'), 0.0], 'x': False, 'y': False}):
        with pytest.raises(FrameError):
            parse_frame(frame(left=bad))


def test_contact_level_is_kept_in_zero_to_one():
    assert json.loads(contact(0.4)) == {'type': 'contact', 'level': 0.4}
    assert json.loads(contact(2.0))['level'] == 1.0
    assert json.loads(contact(-0.5))['level'] == 0.0
    assert json.loads(contact(math.nan))['level'] == 0.0
    assert json.loads(contact(math.inf))['level'] == 0.0
