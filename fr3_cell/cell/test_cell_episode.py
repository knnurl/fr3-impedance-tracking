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

"""EPISODE: the ACT collector's two clicks (actions.Episode, Cell.episode_click).

The folders must be what ~/act_recordings/data_preprocess.py reads: a rosbag
in joints/ and zed_stream's frames in images/. These run the real ros2 bag
(isolated DDS domain 88) and the real zed_stream writer on a fake camera;
the Hand is a stand-in that records the widths it is sent.
"""

import json
import pathlib
import shutil
import tempfile
import threading
import time
import types

import numpy as np
import pytest
import yaml

import actions
import core
from roscam import zed_stream
from roscam.mjpeg import FrameHub

pytestmark = pytest.mark.skipif(shutil.which('ros2') is None, reason='needs ros2 on PATH')
DOMAIN = 88                                         # never the cell's domain


@pytest.fixture
def folder(monkeypatch):
    # Not tmp_path: rosbag2 writes nothing under a path with a backslash, and
    # pytest's has one for a domain user name (DOMAIN\user).
    d = tempfile.TemporaryDirectory(prefix='fr3 episodes ')
    monkeypatch.setenv('FR3_EPISODE_DIR', d.name)
    monkeypatch.setenv('ROS_DOMAIN_ID', str(DOMAIN))
    yield pathlib.Path(d.name)
    d.cleanup()


class FakeZed:
    def open(self):
        pass

    def grab(self):
        time.sleep(1.0 / 30.0)
        return True

    def left_bgr(self):
        return np.full((376, 672, 3), 90, np.uint8)

    def stamp_ns(self):
        return time.time_ns()

    def close(self):
        pass


@pytest.fixture
def camera(folder):
    """zed_stream's loop on a fake ZED, on the panel's control file."""
    frames = zed_stream.EpisodeFrames(folder / core.EPISODE_CTRL_NAME, log=lambda m: None)
    hub, stop = FrameHub(), threading.Event()
    t = threading.Thread(target=zed_stream.run, args=(FakeZed, hub, stop),
                         kwargs={'log': lambda m: None, 'frames': frames}, daemon=True)
    t.start()
    yield
    stop.set()
    t.join(timeout=3.0)
    frames.close()
    hub.close()


@pytest.fixture
def joints():
    """/joint_states and the Hand's at 30 Hz, as the cell publishes them."""
    rclpy = pytest.importorskip('rclpy')
    from sensor_msgs.msg import JointState
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=DOMAIN)
    node = rclpy.create_node('fake_cell_joints', context=context)
    arm = node.create_publisher(JointState, '/joint_states', 10)
    hand = node.create_publisher(JointState, '/franka_gripper/joint_states', 10)
    stop = threading.Event()

    def run():
        while not stop.is_set():
            arm.publish(JointState(name=[f'fr3_joint{i}' for i in range(1, 8)],
                                   position=[0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]))
            hand.publish(JointState(name=['fr3_finger_joint1', 'fr3_finger_joint2'],
                                    position=[0.04, 0.04]))
            time.sleep(1.0 / 30.0)
    t = threading.Thread(target=run, daemon=True)
    t.start()
    yield
    stop.set()
    t.join(timeout=2.0)
    node.destroy_node()
    rclpy.shutdown(context=context)


class Node:
    """The panel node's Hand and grip_node status."""

    def __init__(self, grip_busy=False):
        self.moves = []
        self.grip_busy = grip_busy
        self.felt = []                       # what the operator's controller was told

    def hand_move(self, width_m, speed_mps):
        self.moves.append((width_m, speed_mps, time.time_ns()))
        time.sleep(0.1)
        return True, f'at {width_m * 1000:.0f} mm'

    def grip_status(self):
        return {'state': 'busy' if self.grip_busy else 'idle'}

    def teleop_feedback(self, name, reason=''):
        self.felt.append((name, reason))


def _cell(node):
    c = types.SimpleNamespace(n=node, episode=actions.Episode(), episode_note='',
                              _episode_click=threading.Lock(), logs=[], traces=[])
    c.say = c.logs.append
    c.trace = c.traces.append
    for name in ('episode_click', '_episode_start', '_episode_stop', '_episode_from_headset'):
        setattr(c, name, types.MethodType(getattr(actions.Cell, name), c))
    return c


def _ctrl(folder):
    return json.loads((folder / core.EPISODE_CTRL_NAME).read_text())


def _bag_counts(joints_dir):
    meta = yaml.safe_load((joints_dir / 'metadata.yaml').read_text())
    return {t['topic_metadata']['name']: t['message_count']
            for t in meta['rosbag2_bagfile_information']['topics_with_message_count']}


def test_two_clicks_record_an_episode_in_the_act_layout(folder, camera, joints):
    node = Node()
    c = _cell(node)
    ok, msg = c.episode_click()
    assert ok, msg
    ep = c.episode.dir
    assert ep.parent == folder and ep.name.startswith('episode_0000_')
    assert _ctrl(folder) == {'recording': True, 'images_dir': str(ep / 'images')}
    time.sleep(1.5)
    ok, msg = c.episode_click()
    assert ok, msg
    assert _ctrl(folder)['recording'] is False
    # Closed at 52 mm, then opened at 80 mm, both at 0.4 m/s: the collector's.
    assert [(w, v) for w, v, _ in node.moves] == [(0.052, 0.4), (0.08, 0.4)]
    rows = (ep / 'images' / 'timestamps.csv').read_text().splitlines()
    jpgs = sorted((ep / 'images').glob('*.jpg'))
    assert rows[0] == 'frame,timestamp_sec,timestamp_nsec'
    assert len(rows) - 1 == len(jpgs) >= 30
    stamps = [int(a) * 10**9 + int(b) for _, a, b in (r.split(',') for r in rows[1:])]
    closed_at, opened_at = node.moves[0][2], node.moves[1][2]
    # The close is in the episode, the open is not.
    assert stamps[-1] > closed_at + 0.15e9 and stamps[-1] < opened_at
    counts = _bag_counts(ep / 'joints')
    assert counts.get('/joint_states', 0) > 20, counts
    assert counts.get('/franka_gripper/joint_states', 0) > 20, counts
    assert f'{len(jpgs)} frames' in msg
    assert c.episode.upcoming() == 1 and 'episode 0:' in c.episode_note


def test_a_first_click_without_camera_frames_discards_the_episode(folder):
    node = Node()
    c = _cell(node)
    ok, msg = c.episode_click()
    assert not ok and 'DISCARDED' in msg and '--record-ctrl' in msg
    assert not list(folder.glob('episode_*'))          # nothing for the converter to black-fill
    assert _ctrl(folder)['recording'] is False and not c.episode.running()
    assert node.moves == []


def test_the_hand_is_left_alone_while_grip_node_runs_but_the_episode_still_stops(
        folder, camera):
    node = Node(grip_busy=True)
    c = _cell(node)
    assert c.episode_click()[0]
    time.sleep(0.5)
    ok, msg = c.episode_click()
    assert ok and not c.episode.running() and node.moves == []
    assert 'Hand NOT touched' in c.episode_note


def test_numbering_carries_on_from_the_folder(folder):
    for name in ('episode_0007_20260320_134636', 'episode_0003_x', 'episode_abc_1', 'notes'):
        (folder / name).mkdir()
    assert actions.Episode().next_index() == 8


def test_a_control_file_left_recording_is_cleared(folder):
    (folder / core.EPISODE_CTRL_NAME).write_text(
        json.dumps({'recording': True, 'images_dir': str(folder / 'old')}))
    actions.Episode()
    assert _ctrl(folder) == {'recording': False, 'images_dir': ''}


def test_y_on_the_headset_starts_and_stops_and_the_hand_feels_which(folder, camera, joints):
    node = Node()
    c = _cell(node)
    c._episode_from_headset()
    assert c.episode.running() and node.felt == [('EPISODE_STARTED', '')]
    time.sleep(1.0)
    c._episode_from_headset()
    assert not c.episode.running() and node.felt[-1] == ('EPISODE_STOPPED', '')
    assert len(list(folder.glob('episode_*'))) == 1


def test_y_without_camera_frames_is_refused_and_says_why(folder):
    node = Node()
    c = _cell(node)
    c._episode_from_headset()
    assert len(node.felt) == 1 and node.felt[0][0] == 'EPISODE_REFUSED'
    assert 'DISCARDED' in node.felt[0][1]
