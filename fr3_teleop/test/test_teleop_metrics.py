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

"""teleop_metrics: each number against data whose answer is known, then a
whole bag written with rosbag2 and read back through the command line."""

import math
import pathlib
import shutil
import sys
import tempfile

import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / 'scripts'))

import teleop_metrics as M  # noqa: E402

RNG = np.random.default_rng(7)
FRAME = 1.0 / 72.0


def motion(t):
    """A hand-like path in metres: a few slow sines on each axis."""
    t = np.asarray(t, float)[:, None]
    return 0.05 * np.hstack([np.sin(1.3 * t), np.sin(0.7 * t + 1.0), 0.5 * np.sin(1.9 * t)])


def test_link_counts_gaps_lost_repeats_and_restarts():
    t = np.arange(0, 10, FRAME)
    seq = np.arange(len(t))
    t = t.copy()
    t[300:] += 0.300                 # the link held frames for 300 ms
    seq[500:] += 2                   # two frames dropped before the bridge
    seq = np.insert(seq, 600, seq[599])   # one resend
    t = np.insert(t, 600, t[599] + 0.001)
    head = t.copy()                  # the headset itself never paused
    head[300:] -= 0.300
    k = M.link_stats(t, head, seq)
    assert k['frames'] == len(t)
    assert k['gaps_over_timeout'] == 1 and k['gaps_over_50ms'] == 1
    assert k['gap_max_ms'] == pytest.approx(300 + FRAME * 1e3, abs=0.1)
    # The headset kept its pace: the link held the frames, not the headset.
    assert k['gap_max_headset_ms'] == pytest.approx(FRAME * 1e3, abs=0.1)
    assert k['lost'] == 2 and k['repeats'] == 1 and k['page_restarts'] == 0
    assert k['headset_period_ms'] == pytest.approx(FRAME * 1e3, abs=0.01)
    restarted = M.link_stats([0, 0.1, 0.2], [0, 0.1, 0.2], [50, 51, 0])
    assert restarted['page_restarts'] == 1 and restarted['lost'] == 0
    assert M.link_stats([1.0], [1.0], [1]) is None


def test_round_trip_from_the_link_reports():
    reports = [{'connected': 'true', 'rtt_p50_ms': str(v), 'rtt_p95_ms': str(v + 4),
                'rtt_max_ms': str(v + 9), 'rejected': '0', 'lost': '3'} for v in (8, 10, 12)]
    reports.insert(0, {'connected': 'false', 'rtt_p50_ms': 'nan'})
    q = M.link_rtt(reports)
    assert q['reports'] == 3 and q['rtt_p50_ms'] == 10
    assert q['rtt_p95_worst_ms'] == 16 and q['rtt_max_ms'] == 21 and q['lost'] == '3'
    assert M.link_rtt([{'connected': 'false'}]) is None


def test_still_stretches_and_their_jitter():
    t = np.arange(0, 40, FRAME)
    pos = motion(t) * 4                                  # moving: never still for 5 s
    stand = (t >= 5) & (t < 17)                          # 12 s on the stand
    held = (t >= 25) & (t < 32)                          # 7 s held
    pos[stand] = [0.1, 1.2, -0.3] + RNG.normal(0, 0.0003, (stand.sum(), 3))
    pos[held] = [0.3, 1.1, -0.2] + RNG.normal(0, 0.0010, (held.sum(), 3))
    found = M.still_windows(t, pos)
    assert len(found) == 2
    (a, b), (c, d) = found
    assert t[b] - t[a] == pytest.approx(12, abs=0.3) and t[a] == pytest.approx(5, abs=0.3)
    assert t[d] - t[c] == pytest.approx(7, abs=0.3)
    j = M.jitter(t[a:b + 1], pos[a:b + 1])
    assert j['noise_rms_mm'] == pytest.approx(0.3 * math.sqrt(3), rel=0.1)
    held = M.jitter(t[c:d + 1], pos[c:d + 1])
    assert held['noise_rms_mm'] == pytest.approx(1.0 * math.sqrt(3), rel=0.1)


def test_jitter_tells_noise_from_drift():
    t = np.arange(0, 10, FRAME)
    pos = np.tile([0.1, 1.2, -0.3], (len(t), 1))
    pos[:, 0] += 0.008 * t / 10                       # 8 mm of slow drift
    pos += RNG.normal(0, 0.0004, pos.shape)
    j = M.jitter(t, pos)
    assert j['noise_rms_mm'] == pytest.approx(0.4 * math.sqrt(3), rel=0.12)
    assert j['drift_mm'][0] == pytest.approx(7.6, abs=0.6)    # 8 mm less half a window each end
    assert j['drift_mm'][1] < 0.5


def test_a_gap_in_the_frames_ends_a_still_stretch():
    t = np.concatenate([np.arange(0, 4, FRAME), np.arange(5, 9, FRAME)])   # 1 s with no frames
    pos = np.tile([0.1, 1.2, -0.3], (len(t), 1))
    assert M.still_windows(t, pos) == []            # two 4 s stretches, not one of 9 s


def test_lag_finds_a_known_delay_despite_an_offset_and_noise():
    t_cmd = np.arange(0, 30, 0.01)                  # 100 Hz, as the equilibrium
    cmd = motion(t_cmd)
    t_arm = np.arange(0.3, 30, 0.02)                # 50 Hz, as the relay
    arm = motion(t_arm - 0.140) + [0.0, 0.004, -0.002] + RNG.normal(0, 0.0002, (len(t_arm), 3))
    g = M.lag(t_cmd, cmd, t_arm, arm)
    assert g['lag_ms'] == pytest.approx(140, abs=4)
    assert g['rms_at_lag_mm'] < g['rms_at_zero_mm']
    assert not g['at_limit']


def test_lag_needs_motion():
    t = np.arange(0, 10, 0.01)
    still = np.tile([0.4, 0.0, 0.3], (len(t), 1))
    assert M.lag(t, still, t, still) is None


def test_leads_and_cuts():
    t = np.arange(0, 5, 0.01)
    arm = motion(t)
    eq = arm + [0.030, 0, 0]
    d = M.leads(t, eq, t, arm)
    assert d['p50_mm'] == pytest.approx(30) and d['max_mm'] == pytest.approx(30)
    raw = eq.copy()
    raw[100:150] += [0, 0.020, 0]                   # 50 of 500 ticks cut by 20 mm
    c = M.cuts(t + 0.0004, raw, t, eq)              # stamped a little apart, as two now() calls
    assert c['ticks'] == 500 and c['unpaired'] == 0
    assert c['cut_fraction'] == pytest.approx(0.1)
    assert c['cut_max_mm'] == pytest.approx(20) and c['cut_p95_mm'] == pytest.approx(20)


def test_stopping_distance_after_an_event():
    t = np.arange(0, 6, 0.002)
    x = np.where(t < 2.0, 0.1 * t, 0.2 + 0.1 * 0.15 * (1 - np.exp(-(t - 2.0) / 0.15)))
    arm = np.stack([x, np.zeros_like(t), np.full_like(t, 0.3)], axis=1)
    s = M.stopping(t, arm, 2.0)
    assert s['stopped'] and s['speed_mps'] == pytest.approx(0.1, rel=0.05)
    assert s['travel_mm'] == pytest.approx(15, abs=1.0)  # v * tau, all but the last crawl
    moving = np.stack([0.1 * t, np.zeros_like(t), np.zeros_like(t)], axis=1)
    assert not M.stopping(t, moving, 1.0)['stopped']
    assert M.stopping(t, arm, 7.0) is None
    gap = (t < 1.9) | (t > 2.3)                       # the robot state stopped coming
    assert M.stopping(t[gap], arm[gap], 2.0) is None


def test_the_coast_after_the_frames_stop():
    t = np.arange(0, 6, 0.002)
    x = np.where(t < 2.0, 0.1 * t, 0.2 + 0.1 * 0.15 * (1 - np.exp(-(t - 2.0) / 0.15)))
    arm = np.stack([x, np.zeros_like(t), np.full_like(t, 0.3)], axis=1)
    frames = np.arange(0, 2.0, FRAME)                 # the last frame just before 2 s
    coast = M.since_last_frame(frames, t, arm, 2.25)  # the fault at the timeout
    assert coast['travel_mm'] == pytest.approx(15, abs=1.5)
    assert M.since_last_frame(np.arange(0, 6, FRAME), t, arm, 2.25) is None   # frames kept coming


def test_control_health():
    h = M.control_health([1.0] * 97 + [0.97, 0.99, 1.0], robot_time=[0, 0.001, 0.002, 0.005])
    assert h['min'] == pytest.approx(0.97) and h['below_1'] == pytest.approx(0.02)
    assert h['below_095'] == 0 and h['rows_late'] == 1 and h['worst_dt_ms'] == pytest.approx(3)
    assert M.control_health([0.0, 0.0])['all_zero']


def test_engaged_spans():
    status = [(0, 'ready'), (1, 'engaged'), (2, 'engaged'), (3, 'ready'), (4, 'engaged'),
              (6, 'engaged')]
    assert M.engaged_spans(status) == [(1, 3), (4, 6)]


# ── a whole bag ─────────────────────────────────────────────────────────

@pytest.fixture
def plain_tmp():
    """A temporary directory whose path has no backslash. pytest names its
    own after the user, and rosbag2 reads a backslash in a path (a domain
    user such as DOMAIN\\user) as a separator and writes somewhere else."""
    d = pathlib.Path(tempfile.mkdtemp(prefix='teleop_metrics_'))
    yield d
    shutil.rmtree(d)


def write_bag(path):
    """20 s of a session: the controller on its stand, then 6 s engaged
    with a known arm delay, a 300 ms gap in the frames and a fault."""
    import rosbag2_py
    from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
    from franka_msgs.msg import FrankaRobotState
    from geometry_msgs.msg import PoseStamped
    from rclpy.serialization import serialize_message
    from fr3_teleop.msg import TeleopFeedback, XrInput

    T0 = 1_700_000_000.0
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for name, typ in ((M.XR_TOPIC, 'fr3_teleop/msg/XrInput'),
                      (M.LINK_TOPIC, 'diagnostic_msgs/msg/DiagnosticStatus'),
                      (M.STATUS_TOPIC, 'diagnostic_msgs/msg/DiagnosticStatus'),
                      (M.FEEDBACK_TOPIC, 'fr3_teleop/msg/TeleopFeedback'),
                      (M.RAW_TOPIC, 'geometry_msgs/msg/PoseStamped'),
                      (M.EQ_TOPIC, 'geometry_msgs/msg/PoseStamped'),
                      (M.STATE_TOPICS[0], 'franka_msgs/msg/FrankaRobotState')):
        writer.create_topic(rosbag2_py.TopicMetadata(name=name, type=typ,
                                                     serialization_format='cdr'))
    msgs = []

    def stamp(h, t):
        h.stamp.sec, h.stamp.nanosec = int(T0 + t), int(round((T0 + t) % 1 * 1e9))

    def put(topic, msg, t):
        msgs.append((t, topic, msg))

    base = np.array([0.45, 0.0, 0.35])

    def target(t):                                  # the arm's target while engaged, 8 to 14 s
        return base + motion(np.array([min(max(t, 8.0), 14.0) - 8.0]))[0]

    seq = 0
    for i, t in enumerate(np.arange(0, 20, FRAME)):
        if 12.0 <= t < 12.3:                        # the headset stops for 300 ms
            continue
        seq += 2 if i == 1080 else 1                # one frame lost, at 15 s
        m = XrInput()
        stamp(m.header, t)
        m.seq, m.headset_time_ms, m.tracked = seq, 1e3 * (500 + t), True
        p = [0.1, 1.2, -0.3] + RNG.normal(0, 0.0003, 3) if t < 8 else \
            [0.1, 1.2, -0.3] + 2 * motion(np.array([t]))[0]
        m.grip.position.x, m.grip.position.y, m.grip.position.z = map(float, p)
        put(M.XR_TOPIC, m, t)
    for t in np.arange(8.0, 14.0, 0.01):
        eq = target(t)
        raw = eq + ([0, 0.02, 0] if 10.0 <= t < 10.5 else 0)
        for topic, p in ((M.EQ_TOPIC, eq), (M.RAW_TOPIC, raw)):
            m = PoseStamped()
            stamp(m.header, t)
            m.header.frame_id = 'fr3_link0'
            m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, p)
            put(topic, m, t)
    for t in np.arange(0.0, 20.0, 0.02):
        m = FrankaRobotState()
        stamp(m.header, t)
        p = target(t - 0.150) if t > 8.0 else base
        m.o_t_ee.pose.position.x, m.o_t_ee.pose.position.y, m.o_t_ee.pose.position.z = \
            map(float, p)
        m.control_command_success_rate = 0.97 if abs(t - 11.0) < 0.01 else 1.0
        put(M.STATE_TOPICS[0], m, t)
    for t in range(1, 20):
        m = DiagnosticStatus()
        m.values = [KeyValue(key=k, value=v) for k, v in
                    (('connected', 'true'), ('rtt_p50_ms', '10.0'), ('rtt_p95_ms', '14.0'),
                     ('rtt_max_ms', '19.0'), ('rejected', '0'), ('lost', '1'))]
        put(M.LINK_TOPIC, m, float(t))
    for t, state in ((1.0, 'ready'), (8.0, 'engaged'), (14.0, 'ready')):
        m = DiagnosticStatus()
        m.values = [KeyValue(key='state', value=state), KeyValue(key='reason', value='')]
        put(M.STATUS_TOPIC, m, t)
    for t, event, why in ((8.0, TeleopFeedback.ENGAGED, ''),
                          (14.0, TeleopFeedback.FAULT, 'headset input stale')):
        m = TeleopFeedback()
        stamp(m.header, t)
        m.event, m.reason = event, why
        put(M.FEEDBACK_TOPIC, m, t)
    for t, topic, msg in sorted(msgs, key=lambda e: e[0]):
        writer.write(topic, serialize_message(msg), int(round((T0 + t) * 1e9)))
    del writer


def test_a_whole_bag_through_the_command_line(plain_tmp, capsys):
    bag = plain_tmp / 'bag_test'
    write_bag(bag)
    out = plain_tmp / 'out'
    assert M.main([str(bag), '--out', str(out)]) == 0
    text = (out / 'report.md').read_text()
    assert text == capsys.readouterr().out.split('\n-> ')[0]
    assert 'gaps over the 250 ms input timeout | 1 ' in text
    assert 'lost / repeated frames | 1 / 0' in text
    assert 'median of the p50s 10.0 ms' in text
    # The stand: 8 s still, 0.3 mm of noise per axis.
    row = next(line for line in text.splitlines() if line.startswith('| 0.0 s | 8.0 s'))
    assert 0.4 < float(row.split('|')[3].split()[0]) < 0.65
    r = M.analyse(M.read_bag(bag))
    assert r['lag_eq']['lag_ms'] == pytest.approx(150, abs=5)
    assert r['cuts']['cut_fraction'] == pytest.approx(0.5 / 6, abs=0.01)
    assert r['engaged_s'] == pytest.approx(6.0) and r['engagements'] == 1
    assert r['control']['min'] == pytest.approx(0.97)
    fault = [s for s in r['stops'] if s[1] == 'FAULT']
    assert len(fault) == 1 and fault[0][2] == 'headset input stale' and fault[0][3]['stopped']
    assert fault[0][4] is None                        # frames were still coming at 14 s
    assert 'FAULT 1' in text and '## Not in this bag' not in text
    assert (out / 'following.png').stat().st_size > 10_000
    assert (out / 'link.png').stat().st_size > 5_000


def test_the_state_csv_alone_gives_the_fci_timing(tmp_path, capsys):
    csv = tmp_path / 'state_test.csv'
    rows = ['time,mode,success,x,y,z,stamp']
    for i in range(2000):
        t = 100.0 + i * 0.001 + (0.002 if i >= 1500 else 0.0)   # one row 3 ms late
        rows.append(f'{t:.6f},2,{0.98 if i == 700 else 1.0},0.45,0.0,0.35,{1.7e9 + t:.6f}')
    csv.write_text('\n'.join(rows) + '\n')
    assert M.main(['--state', str(csv)]) == 0
    out = capsys.readouterr().out
    assert 'min 0.980' in out and '1 of 2000 more than 1.5 ms after the last, worst 3.0 ms' in out


def test_refuses_what_is_not_a_teleop_bag(tmp_path, capsys):
    assert M.main([str(tmp_path)]) == 1
    assert 'not a rosbag2 directory' in capsys.readouterr().err
