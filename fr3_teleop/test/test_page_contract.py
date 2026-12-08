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

"""The page and the bridge agree: frames the page's own code builds
(web/page_logic.js, run in node) pass the bridge's parser, and the bridge's
own messages pass the page's parser. Either side changing alone fails here."""

import json
import os
import shutil
import subprocess

from fr3_teleop_bridge.protocol import bye, contact, echo, feedback, FrameError, hello, parse_frame
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
LOGIC = os.path.join(HERE, '..', 'web', 'page_logic.js')
NODE = shutil.which('node') or shutil.which('nodejs')

POSE = {'position': {'x': 0.1, 'y': 1.2, 'z': -0.3},
        'orientation': {'x': 0.0, 'y': 0.7071068, 'z': 0.0, 'w': 0.7071068}}
QUEST_BUTTONS = [{'value': 0.25, 'pressed': False}, {'value': 0.8, 'pressed': True},
                 {'value': 0, 'pressed': False}, {'value': 0, 'pressed': True},
                 {'value': 1, 'pressed': True}, {'value': 0, 'pressed': False},
                 {'value': 0, 'pressed': False}]
BASE = {'session': 4000000000, 'seq': 41, 't': 81234.5, 'space': 'local', 'resets': 2,
        'visibility': 'visible', 'pose': POSE, 'emulated': False, 'buttons': QUEST_BUTTONS,
        'axes': [0, 0, 0.5, -0.25], 'presses': 3, 'rttMs': 12.5}


def node(script, payload):
    assert NODE, 'node not found: it is a test dependency (apt install nodejs)'
    out = subprocess.run([NODE, '-e', script, LOGIC, json.dumps(payload)],
                         capture_output=True, text=True, timeout=30)
    assert out.returncode == 0, out.stderr
    return json.loads(out.stdout)


BUILD = """
const P = require(process.argv[1]);
const cases = JSON.parse(process.argv[2]);
console.log(JSON.stringify(cases.map((c) => JSON.stringify(P.buildFrame(c)))));
"""

PARSE = """
const P = require(process.argv[1]);
const msgs = JSON.parse(process.argv[2]);
console.log(JSON.stringify(msgs.map((m) => P.parseServerMessage(m))));
"""


def case(**over):
    c = dict(BASE)
    c.update(over)
    return c


def test_page_frames_pass_the_bridge():
    cases = [case(), case(rttMs=None), case(pose=None, buttons=[], axes=[]),
             case(emulated=True), case(visibility='visible-blurred'), case(visibility='hidden'),
             case(seq=0, session=0, presses=0, resets=0),
             case(buttons=[{'value': 1.0000001, 'pressed': True}], axes=[-1.0000001])]
    texts = node(BUILD, cases)
    parsed = [parse_frame(t) for t in texts]
    full = parsed[0]
    assert full['xr_session'] == 4000000000 and full['seq'] == 41
    assert full['headset_time_ms'] == 81234.5 and full['frame_id'] == 'xr_local'
    assert full['space_resets'] == 2 and full['squeeze_presses'] == 3
    assert full['position'] == [0.1, 1.2, -0.3] and full['tracked'] is True
    assert full['orientation'] == pytest.approx([0.0, 0.7071068, 0.0, 0.7071068], abs=1e-6)
    assert full['squeeze'] == 0.8 and full['trigger'] == 0.25
    assert full['thumbstick_click'] and full['button_a'] and not full['button_b']
    assert full['thumbstick_x'] == 0.5 and full['thumbstick_y'] == -0.25
    assert full['rtt_ms'] == 12.5
    assert parsed[1]['rtt_ms'] is None
    assert parsed[2]['tracked'] is False and parsed[2]['button_values'] == []
    assert parsed[3]['tracked'] is False
    assert [p['visibility'] for p in parsed[4:6]] == ['visible-blurred', 'hidden']
    assert parsed[7]['button_values'] == [1.0] and parsed[7]['axes'] == [-1.0]


def test_a_nan_from_the_controller_is_rejected_not_sent_as_zero():
    texts = node(BUILD, [case(axes=['NaN'])])   # Number('NaN') in the page
    with pytest.raises(FrameError):
        parse_frame(texts[0])


def test_bridge_messages_pass_the_page():
    msgs = [hello(), echo(41), feedback(7, 'FAULT', 'stale input'), bye('another page connected'),
            contact(0.4)]
    assert node(PARSE, msgs) == [
        {'type': 'hello', 'version': 1}, {'type': 'echo', 'seq': 41},
        {'type': 'feedback', 'event': 7, 'name': 'FAULT', 'reason': 'stale input'},
        {'type': 'bye', 'reason': 'another page connected'},
        {'type': 'contact', 'level': 0.4}]
