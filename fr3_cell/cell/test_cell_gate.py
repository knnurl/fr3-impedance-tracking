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

"""Robot-state gate and PAUSE decisions, pinned without a robot.

This logic only really runs when a run is interrupted mid-motion, which is
exactly when a logic slip is least welcome. So:

  * run_resumable retries ONLY failures caused by an interruption
  * robot_block fails closed, and a REFLEX ends a run even with the gate off
  * wait_gate needs an unbroken all-clear before resuming; STOP always wins
  * the mode callback counts MOVE exits and halts motion from the spin thread
  * ALIGN never moves while the impedance controller or the tracking node
    holds the arm

Ported from the Tk panel's test_enable_gate.py (retired 2026-09-24): the
same cases, against actions.Cell and core.run_resumable.
"""

import collections
import threading
import time
import types

import pytest

import actions
import core
import logic

MOVE, IDLE, REFLEX, USER_STOPPED = 2, 1, 4, 5


class _Node:
    def __init__(self, mode=MOVE, age=0.0):
        self.mode, self.age = mode, age
        self.gate_edges = 0
        self.halts = 0

    def robot_mode(self):
        return None if self.mode is None else (self.mode, self.age)

    def halt(self):
        self.halts += 1


def _gui(node, gate_on=True, busy=True):
    g = types.SimpleNamespace(
        n=node, gate_on=gate_on, abort=False, paused=False, pause_reason='',
        gate_fault=None, user_paused=False, busy=busy, logs=[], traces=[], reloads=0,
        _mode_log=collections.deque())
    g.say = g.logs.append
    g.trace = g.traces.append

    def load_calib(quiet=False):
        g.reloads += 1
    g.load_calib = load_calib
    for name in ('robot_block', 'wait_gate', '_gate_fault', '_on_mode_change',
                 '_resume_hook'):
        setattr(g, name, types.MethodType(getattr(actions.Cell, name), g))
    return g


def _later(delay_s, fn):
    t = threading.Timer(delay_s, fn)
    t.start()
    return t


@pytest.fixture
def fast_hold(monkeypatch):
    monkeypatch.setattr(core, 'GATE_RESUME_HOLD_S', 0.15)
    return 0.15


# ---- run_resumable ---------------------------------------------------------

def test_mode_constants_match_franka_msgs():
    """franka_msgs/FrankaRobotState: MOVE=2, REFLEX=4, USER_STOPPED=5."""
    assert (core.MODE_MOVE, core.MODE_REFLEX, core.MODE_USER_STOPPED) == (2, 4, 5)


def test_success_runs_once():
    calls = []
    ok, _ = core.run_resumable(lambda: calls.append(1) or (True, 'executed'),
                               lambda: 0, lambda: True)
    assert ok and len(calls) == 1


def test_real_failure_is_never_retried():
    """A planning failure with nothing interrupting must not loop forever."""
    calls = []

    def attempt():
        calls.append(1)
        assert len(calls) <= 2, 'retried a failure the robot did not cause'
        return False, 'path only 40% complete'
    ok, msg = core.run_resumable(attempt, lambda: 0, lambda: True)
    assert not ok and msg == 'path only 40% complete' and len(calls) == 1


def test_interrupted_attempt_resumes_and_finishes():
    edges, calls = [0], []

    def attempt():
        calls.append(1)
        if len(calls) == 1:
            edges[0] += 1               # robot left MOVE during this attempt
            return False, 'execution error code -7'
        return True, 'executed'
    ok, _ = core.run_resumable(attempt, lambda: edges[0], lambda: True)
    assert ok and len(calls) == 2


def test_stop_during_pause_gives_up_without_moving():
    edges, calls, answers = [0], [], iter([True, False])

    def attempt():
        calls.append(1)
        edges[0] += 1
        return False, 'execution error code -7'
    ok, _ = core.run_resumable(attempt, lambda: edges[0], lambda: next(answers))
    assert not ok and len(calls) == 1


def test_no_resume_hook_means_no_retry():
    edges, calls = [0], []

    def attempt():
        calls.append(1)
        edges[0] += 1
        return False, 'execution error code -7'
    ok, _ = core.run_resumable(attempt, lambda: edges[0], None)
    assert not ok and len(calls) == 1


def test_blocked_at_start_and_stopped_never_attempts():
    calls = []
    ok, _ = core.run_resumable(lambda: calls.append(1) or (True, ''), lambda: 0,
                               lambda: False)
    assert not ok and not calls


# ---- robot_block -------------------------------------------------------------

@pytest.mark.parametrize('mode,age,gate_on,expect', [
    (MOVE, 0.0, True, None),
    (USER_STOPPED, 0.0, True, 'pause'),
    (IDLE, 0.0, True, 'pause'),
    (None, 0.0, True, 'pause'),          # no state yet: fail closed
    (MOVE, 5.0, True, 'pause'),          # stale MOVE is not MOVE
    (USER_STOPPED, 0.0, False, None),    # gate off: user stop not gated
    (None, 0.0, False, None),
    (REFLEX, 0.0, True, 'fatal'),
    (REFLEX, 0.0, False, 'fatal'),       # a reflex ends a run regardless
    (REFLEX, 5.0, False, None),          # stale: unknown, not asserted
])
def test_robot_block_table(mode, age, gate_on, expect):
    blk = _gui(_Node(mode, age), gate_on).robot_block()
    got = None if blk is None else ('fatal' if blk[1] else 'pause')
    assert got == expect, blk


def test_user_stop_reason_names_the_mode():
    """Not 'enabling device': measured 2026-09-15, it is invisible over FCI."""
    blk = _gui(_Node(USER_STOPPED)).robot_block()
    assert 'USER_STOPPED' in blk[0] and 'enabling' not in blk[0]


# ---- wait_gate ------------------------------------------------------------------

def test_open_gate_returns_at_once():
    g = _gui(_Node(MOVE))
    assert g.wait_gate() is True
    assert not g.logs and g.reloads == 0


def test_open_gate_still_honours_stop():
    g = _gui(_Node(MOVE))
    g.abort = True
    assert g.wait_gate() is False


def test_resumes_only_after_an_unbroken_hold(fast_hold):
    node = _Node(USER_STOPPED)
    g = _gui(node)
    seen_paused = []
    _later(0.10, lambda: seen_paused.append(g.paused))
    _later(0.20, lambda: setattr(node, 'mode', MOVE))
    t0 = time.monotonic()
    assert g.wait_gate() is True
    assert time.monotonic() - t0 >= 0.20 + fast_hold - 0.03
    assert seen_paused == [True] and g.paused is False
    assert g.reloads == 1, 'R must be re-based from TF on resume'
    assert [t['rec'] for t in g.traces] == ['gate_pause', 'gate_resume']


def test_flicker_does_not_resume(fast_hold):
    """Held 50 ms then released again: the hold timer must restart."""
    node = _Node(USER_STOPPED)
    g = _gui(node)
    _later(0.10, lambda: setattr(node, 'mode', MOVE))
    _later(0.15, lambda: setattr(node, 'mode', USER_STOPPED))
    _later(0.40, lambda: setattr(node, 'mode', MOVE))
    t0 = time.monotonic()
    assert g.wait_gate() is True
    assert time.monotonic() - t0 >= 0.40 + fast_hold - 0.03


def test_stop_during_pause_ends_the_wait(fast_hold):
    g = _gui(_Node(USER_STOPPED))
    _later(0.10, lambda: setattr(g, 'abort', True))
    assert g.wait_gate() is False
    assert g.paused is False and g.reloads == 0 and g.gate_fault is None


def test_reflex_during_pause_is_a_fault(fast_hold):
    node = _Node(USER_STOPPED)
    g = _gui(node)
    _later(0.10, lambda: setattr(node, 'mode', REFLEX))
    assert g.wait_gate() is False
    assert g.gate_fault == 'robot_reflex' and g.paused is False


def test_reflex_at_start_is_a_fault_without_pausing():
    g = _gui(_Node(REFLEX))
    assert g.wait_gate() is False
    assert g.gate_fault == 'robot_reflex'
    assert 'gate_pause' not in [t['rec'] for t in g.traces]


def test_resume_hook_exists_with_gate_off():
    """PAUSE must be able to resume a Cartesian step with the gate off too."""
    assert _gui(_Node(), gate_on=True)._resume_hook() is not None
    assert _gui(_Node(), gate_on=False)._resume_hook() is not None


# ---- operator PAUSE ------------------------------------------------------------

@pytest.mark.parametrize('gate_on', [True, False])
def test_operator_pause_blocks_whatever_the_gate(gate_on):
    g = _gui(_Node(MOVE), gate_on=gate_on)
    g.user_paused = True
    assert g.robot_block() == ('paused by operator', False)


def test_reflex_outranks_operator_pause():
    g = _gui(_Node(REFLEX))
    g.user_paused = True
    assert g.robot_block()[1] is True


def test_resume_button_continues_after_hold(fast_hold):
    g = _gui(_Node(MOVE), gate_on=False)
    g.user_paused = True
    _later(0.10, lambda: setattr(g, 'user_paused', False))
    t0 = time.monotonic()
    assert g.wait_gate() is True
    assert time.monotonic() - t0 >= 0.10 + fast_hold - 0.03
    assert 'RESUME' in g.logs[0]


# ---- mode callback -------------------------------------------------------------------

@pytest.mark.parametrize('busy,gate_on,prev,mode,halts', [
    (True, True, MOVE, USER_STOPPED, 1),
    (True, True, MOVE, REFLEX, 1),
    (False, True, MOVE, USER_STOPPED, 0),   # nothing running, nothing to halt
    (True, False, MOVE, USER_STOPPED, 0),   # gate off: device ignored
    (True, False, MOVE, REFLEX, 1),         # ...but a reflex still halts
    (True, True, USER_STOPPED, MOVE, 0),    # re-held: resume is wait_gate's job
    (True, True, None, USER_STOPPED, 0),
])
def test_on_mode_change_halts(busy, gate_on, prev, mode, halts):
    node = _Node()
    g = _gui(node, gate_on=gate_on, busy=busy)
    g._on_mode_change(prev, mode)
    assert node.halts == halts
    assert list(g._mode_log)[-1][1:] == (prev, mode)


def _node_class():
    pytest.importorskip('rclpy')
    pytest.importorskip('franka_msgs')
    import ros_node
    return ros_node.CellNodeBase


def test_interrupt_counts_before_halting():
    """Counted BEFORE halt, or the halted step would look like a real failure
    and end the run instead of resuming."""
    base = _node_class()
    seen = []
    fake = types.SimpleNamespace(_lock=threading.Lock(), gate_edges=0)
    fake.halt = lambda: seen.append(fake.gate_edges)
    base.interrupt(fake)
    assert fake.gate_edges == 1 and seen == [1]


def test_mode_cb_counts_move_exits_and_reports_changes():
    base = _node_class()
    fake = types.SimpleNamespace(_lock=threading.Lock(), _mode=None, gate_edges=0,
                                 on_mode_change=None)
    changes = []
    fake.on_mode_change = lambda prev, mode: changes.append((prev, mode))
    for mode in (MOVE, MOVE, USER_STOPPED, USER_STOPPED, MOVE, REFLEX, IDLE):
        base._mode_cb(fake, types.SimpleNamespace(robot_mode=mode))
    assert fake.gate_edges == 2
    assert changes == [(None, MOVE), (MOVE, USER_STOPPED), (USER_STOPPED, MOVE),
                       (MOVE, REFLEX), (REFLEX, IDLE)]


# ---- torque interlock --------------------------------------------------------------
# ALIGN plans on fr3_arm_controller. While the impedance controller holds the
# arm, and above all while the tracking node streams its equilibrium, an
# ALIGN move would fight them. The poller's answer decides, never memory.

ARM_ONLY = {'fr3_arm_controller': 'active',
            'cartesian_impedance_stroke_controller': 'inactive'}


@pytest.mark.parametrize('ctrl,tracking,moves', [
    (ARM_ONLY, False, True),
    ({'fr3_arm_controller': 'active'}, False, True),     # impedance not loaded
    (ARM_ONLY, True, False),
    ({'fr3_arm_controller': 'inactive',
      'cartesian_impedance_stroke_controller': 'active'}, False, False),
    (None, False, False),                                # cannot rule it out
])
def test_align_never_moves_under_impedance_or_tracking(ctrl, tracking, moves):
    node = _Node(MOVE)
    node.controller_states = lambda: ctrl
    g = _gui(node, busy=False)
    g.tracking = tracking
    ran = []
    g.translate = lambda: ran.append(True) or (True, 'executed')
    g.level = g.inplane = g.auto_converge = g.translate
    g.controller = types.MethodType(actions.Cell.controller, g)
    ok, msg = actions.Cell.start_align(g, 'translate')
    assert bool(ran) is moves and ok is moves, msg


# ---------------------------------------------------------------- driver restart

def _reload_rig(monkeypatch, reload_impedance=True):
    clock = [100.0]
    monkeypatch.setattr(actions.time, 'monotonic', lambda: clock[0])
    started = []

    class FakeSpawner:
        def __init__(self, args, **_kw):
            started.append(args)
            self.returncode = None

        def poll(self):
            return self.returncode

    monkeypatch.setattr(actions.subprocess, 'Popen', FakeSpawner)
    said = []
    cell = types.SimpleNamespace(reload_impedance=reload_impedance, _imp_missing_since=None,
                                 _spawner=None, say=said.append, trace=lambda r: None,
                                 n=types.SimpleNamespace(refresh_now=lambda: None))

    def watch(controllers):
        actions.Cell._watch_impedance(cell, types.SimpleNamespace(controllers=controllers))
    return clock, started, said, cell, watch


def test_a_restarted_driver_gets_the_impedance_controller_back(monkeypatch):
    """2026-09-24: T1 restarted, and FLOAT/HOLD stayed blocked until fr3_cell
    was restarted too - its spawner had run once, at launch."""
    clock, started, said, cell, watch = _reload_rig(monkeypatch)
    arm_only = {core.ARM_CONTROLLER: 'active'}
    watch(arm_only)
    clock[0] += actions.IMP_RELOAD_GRACE_S - 1
    watch(arm_only)
    assert started == []                        # the launch's own spawner gets its grace
    clock[0] += 2
    watch(arm_only)
    assert len(started) == 1
    assert '--inactive' in started[0] and str(core.IMPEDANCE_PARAMS) in started[0]
    clock[0] += 60
    watch(arm_only)
    assert len(started) == 1                    # one spawner at a time
    cell._spawner.returncode = 0
    watch({**arm_only, core.IMPEDANCE_CONTROLLER: 'inactive'})
    assert 'loaded again' in said[-1] and cell._spawner is None


def test_a_failed_reload_retries_after_a_full_grace(monkeypatch):
    clock, started, said, cell, watch = _reload_rig(monkeypatch)
    arm_only = {core.ARM_CONTROLLER: 'active'}
    watch(arm_only)
    clock[0] += actions.IMP_RELOAD_GRACE_S + 1
    watch(arm_only)
    cell._spawner.returncode = 1
    watch(arm_only)
    assert 'FAILED' in said[-1] and len(started) == 1
    clock[0] += actions.IMP_RELOAD_GRACE_S + 1
    watch(arm_only)
    assert len(started) == 2


def test_no_reload_in_the_mock_or_while_the_driver_is_down(monkeypatch):
    clock, started, _, _, watch = _reload_rig(monkeypatch, reload_impedance=False)
    watch({core.ARM_CONTROLLER: 'active'})
    clock[0] += 100
    watch({core.ARM_CONTROLLER: 'active'})
    clock, started2, _, _, watch2 = _reload_rig(monkeypatch)
    watch2(None)                                # no controller manager at all
    clock[0] += 100
    watch2(None)
    assert started == [] and started2 == []


def test_a_box_excursion_while_tracking_warns_and_never_stops(monkeypatch):
    """The node holds at the box now; the GUI-side stop is gone (TODO C6)."""
    said, threads = [], []
    cell = types.SimpleNamespace(st=actions.logic.Settings(), _box_fired=False, say=said.append,
                                 trace=lambda r: None,
                                 _thread=lambda *a: threads.append(a))
    monkeypatch.setattr(actions.logic, 'tracking', lambda s, st: True)
    actions.Cell._watch_box(cell, types.SimpleNamespace(tcp=(0.95, 0.0, 0.4)))
    assert threads == [] and 'holds at the box' in said[-1]
    actions.Cell._watch_box(cell, types.SimpleNamespace(tcp=(0.95, 0.0, 0.4)))
    assert len(said) == 1                                  # once per excursion


# ------------------------------------------------ the object pose contract

def _align_cell(raw_age):
    """Enough of a Cell for one ALIGN step: a visible, filtered marker pose;
    the raw detection behind it raw_age seconds old (None = never)."""
    import numpy as np
    n = types.SimpleNamespace(marker=lambda: (np.array([0.0, 0.0, 0.2]), np.eye(3), 0.0, 'cam'),
                              raw_age=lambda: raw_age)
    cell = types.SimpleNamespace(n=n, R=np.eye(3), st=actions.logic.Settings(),
                                 params=types.SimpleNamespace(target_m=0.1, inplane_target=90.0))
    cell._marker_for_motion = lambda: actions.Cell._marker_for_motion(cell)
    return cell


def test_align_steps_refuse_a_pose_with_no_fresh_raw_detection_behind_it():
    """Predictions never drive committed motion: ALIGN checks it again at
    the move, not only in the view's enable."""
    for age in (None, core.RAW_MAX_AGE_S + 0.1):
        cell = _align_cell(age)
        for step in (actions.Cell.translate, actions.Cell.level, actions.Cell.inplane):
            ok, msg = step(cell)
            assert not ok and 'raw pose' in msg, (step.__name__, msg)
    m, why = actions.Cell._marker_for_motion(_align_cell(0.05))
    assert m is not None and why is None


def test_the_pose_source_is_refused_while_tracking_or_gripping():
    set_to = []
    n = types.SimpleNamespace(grip_status=lambda: {'state': 'idle'},
                              set_pose_source=lambda s: (set_to.append(s) or (True, 'ok')))
    node_state = [None]                             # the tracking node's own status
    cell = types.SimpleNamespace(n=n, tracking=False, say=lambda m: None, trace=lambda r: None,
                                 _track_state=lambda: node_state[0])
    assert actions.Cell.set_pose_source(cell, 'marker')[0] and set_to == ['marker']
    assert not actions.Cell.set_pose_source(cell, 'nonsense')[0]
    cell.tracking = True
    assert not actions.Cell.set_pose_source(cell, 'marker')[0]
    cell.tracking = False
    node_state[0] = sorted(logic.TRACK_LIVE_STATES)[0]   # a panel restarted mid-TRACK
    assert not actions.Cell.set_pose_source(cell, 'marker')[0]
    node_state[0] = None
    n.grip_status = lambda: {'state': 'idle', 'holding': 'true'}
    assert not actions.Cell.set_pose_source(cell, 'marker')[0]
    assert set_to == ['marker']                       # nothing sent after the first


class _TeleopNode:
    """teleop_node's parameter service and START, as the panel sees them."""

    def __init__(self, ok=True):
        self.sent, self.ok = [], ok
        self.teleop_start_cli = object()

    def set_teleop_params(self, values, timeout_s=5.0):
        self.sent.append(dict(values))
        return self.ok, 'applied' if self.ok else 'teleop_pivot_m must be in [0, 0.5] m'

    def call_trigger(self, cli, timeout_s, name):
        return True, 'calibrating'

    def refresh_now(self):
        pass


def _teleop_cell(node, pivot_mm):
    c = types.SimpleNamespace(
        n=node, st=logic.Settings(), params=actions.Params(teleop_pivot_mm=pivot_mm),
        tracking=False, teleoping=False, logs=[], traces=[], _pivot_sent_mm=None,
        _pivot_sending=False, _force_sent=None, _force_sending=False, _teleop_at=0.0,
        setpoint=None)
    c.say, c.trace = c.logs.append, c.traces.append
    c.blocked = lambda: None
    c.controller = lambda: 'impedance'
    c.floating_now = lambda: False
    c.open_trace = lambda: None
    for name in ('start_teleop', '_set_teleoping', '_follow_pivot', '_send_pivot',
                 '_teleop_force', '_follow_force', '_send_force'):
        setattr(c, name, types.MethodType(getattr(actions.Cell, name), c))
    return c


def test_teleop_start_hands_over_the_box_the_pivot_and_the_force_settings():
    node = _TeleopNode()
    c = _teleop_cell(node, 80.0)
    ok, _ = c.start_teleop()
    assert ok and c.teleoping
    assert node.sent == [{'teleop_box_x_m': list(c.st.box_x), 'teleop_box_y_m': list(c.st.box_y),
                          'teleop_box_z_max_m': float(c.st.box_z_max), 'teleop_pivot_m': 0.08,
                          'teleop_max_push_n': 15.0, 'teleop_push_fine_only': False,
                          'teleop_force_stop_n': 0.0}]
    c._follow_pivot()                       # unchanged: nothing more is sent
    c._follow_force()
    assert len(node.sent) == 1


def _wait_sent(c, node, n):
    deadline = time.monotonic() + 2.0
    while (c._force_sending or len(node.sent) < n) and time.monotonic() < deadline:
        time.sleep(0.01)


def test_force_settings_changed_during_teleop_are_sent_once_and_said():
    node = _TeleopNode()
    c = _teleop_cell(node, 0.0)
    c.start_teleop()
    c.params = actions.Params(teleop_push_mode='fine + A held', teleop_push_n=12.0,
                              teleop_stop_on=True, teleop_stop_n=25.0)
    c._follow_force()
    _wait_sent(c, node, 2)
    assert node.sent[1:] == [{'teleop_max_push_n': 12.0, 'teleop_push_fine_only': True,
                              'teleop_force_stop_n': 25.0}]
    assert c.logs[-1] == 'TELEOP push cap 12 N in fine mode or A held, force stop 25 N'
    c._follow_force()
    time.sleep(0.05)
    assert len(node.sent) == 2              # sent once
    node.ok = False
    c.params = actions.Params(teleop_push_mode='off')
    c._follow_force()
    _wait_sent(c, node, 3)
    assert 'NOT applied' in c.logs[-1]
    c._follow_force()
    time.sleep(0.05)
    assert len(node.sent) == 3              # said, not retried


def test_no_force_settings_are_sent_outside_teleop():
    node = _TeleopNode()
    c = _teleop_cell(node, 0.0)
    c.params = actions.Params(teleop_push_mode='off')
    c._follow_force()
    time.sleep(0.05)
    assert node.sent == []


def test_a_pivot_changed_during_teleop_is_sent_once_and_a_refusal_is_said():
    node = _TeleopNode()
    c = _teleop_cell(node, 0.0)
    c.start_teleop()
    c.params = actions.Params(teleop_pivot_mm=150.0)
    c._follow_pivot()
    deadline = time.monotonic() + 2.0
    while (c._pivot_sending or len(node.sent) < 2) and time.monotonic() < deadline:
        time.sleep(0.01)
    assert node.sent[1:] == [{'teleop_pivot_m': 0.15}]
    assert 'from the next grip release' in c.logs[-1]
    c._follow_pivot()
    time.sleep(0.05)
    assert len(node.sent) == 2              # sent once
    node.ok = False
    c._send_pivot(600.0)
    assert 'NOT applied' in c.logs[-1] and c._pivot_sent_mm == 600.0   # said, not retried


def test_no_pivot_is_sent_outside_teleop():
    node = _TeleopNode()
    c = _teleop_cell(node, 50.0)
    c._follow_pivot()
    time.sleep(0.05)
    assert node.sent == []


# ---- the TELEOP window's joint -/+ ---------------------------------------------

class _JogNode:
    """Joints, limits, FK and execution, recorded."""

    def __init__(self, q, tcp_z=0.30, mode=MOVE):
        self.q, self.tcp_z, self.mode, self.age = list(q), tcp_z, mode, 0.0
        self.gate_edges, self.halts, self.moves, self.fks = 0, 0, [], []
        self.last_cmd = {}

    def robot_mode(self):
        return (self.mode, self.age)

    def arm_joints(self):
        return list(self.q)

    def joint_limits(self):
        return [(-2.8, 2.8)] * 7, 'test'

    def fk_tcp(self, qs):
        self.fks.append(qs)
        return [__import__('numpy').array([0.45, 0.0, self.tcp_z])] * len(qs), None

    def move_joints(self, goal, seconds):
        self.moves.append((goal, seconds))
        return True, 'executed'


def _jogger(node, controller='arm', floor_m=0.10):
    g = _gui(node)
    g.st = logic.load_settings(actions.HERE / 'config' / 'settings.yaml')
    g.params = types.SimpleNamespace(floor_m=floor_m, speed_pct=20.0)
    g.controller = lambda: controller
    g.stopped = g.abort = True
    g.jog_joint = types.MethodType(actions.Cell.jog_joint, g)
    return g


def test_a_joint_step_moves_that_joint_only_and_checks_the_tcp_first():
    import math
    n = _JogNode([0.1] * 7)
    ok, msg = _jogger(n).jog_joint(3, +1)
    assert ok and msg == 'executed'
    (goal, secs), = n.moves
    assert goal[3] == pytest.approx(0.1 + math.radians(logic.JOG_STEP_DEG))
    assert goal[:3] + goal[4:] == [0.1] * 6
    assert len(n.fks[0]) == 2                     # the middle and the end were checked
    assert secs >= logic.JOG_MIN_S


@pytest.mark.parametrize('case, node_kw, jog_kw, want', [
    ('near its limit', dict(q=[0.0] * 3 + [2.8 - 0.1] + [0.0] * 3), {}, 'from its limit'),
    ('below the floor', dict(q=[0.0] * 7, tcp_z=0.05), {}, 'below the floor'),
    ('impedance active', dict(q=[0.0] * 7), dict(controller='impedance'), 'not active'),
    ('robot not in MOVE', dict(q=[0.0] * 7, mode=IDLE), {}, 'REFUSING'),
])
def test_a_joint_step_is_refused_and_says_why(case, node_kw, jog_kw, want):
    n = _JogNode(**node_kw)
    ok, msg = _jogger(n, **jog_kw).jog_joint(3, +1)
    assert not ok and want in msg, case
    assert n.moves == []
