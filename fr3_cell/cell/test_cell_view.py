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

"""The window's behaviour, offscreen, on visual.py's frozen scenes: Esc
from anywhere, blocked presses that explain themselves, pending state,
exactly one blue step, confirm clicks. No ROS, robot or display."""

import dataclasses
import os
import pathlib

import pytest
import yaml

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
pytest.importorskip('PySide6.QtWidgets')
from PySide6.QtCore import QCoreApplication, Qt  # noqa: E402
from PySide6.QtTest import QTest  # noqa: E402

import logic as L  # noqa: E402
import view  # noqa: E402
import visual  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent
ST = L.load_settings(HERE / 'config' / 'settings.yaml')
PRESETS = yaml.safe_load((HERE / 'config' / 'gain_presets.yaml').read_text())['presets']


class Recorder(visual.SceneBackend):
    def __init__(self, sc):
        super().__init__(sc)
        self.cmds = []
        self.params = []

    def command(self, name, *a):
        self.cmds.append((name, *a))

    def set_param(self, name, value):
        self.params.append((name, value))

    def names(self):
        return [c[0] for c in self.cmds]


@pytest.fixture(scope='module')
def app():
    return view.make_app([])


@pytest.fixture
def make(app):
    made = []

    def build(scene='idle', **snap):
        sc = dict(visual.scenes()[scene])
        if snap:
            sc['snap'] = dataclasses.replace(sc['snap'], **snap)
        b = Recorder(sc)
        w = view.MainWindow(b, ST, PRESETS)
        w.render_timer.stop()
        w.hb_timer.stop()
        w.show()
        for _ in range(2):
            QCoreApplication.processEvents()
            w.render()
        made.append(w)
        return w, b
    yield build
    for w in made:
        w.may_close = True
        w.close()


def test_escape_is_stop_now_whatever_has_focus(app, make):
    w, b = make()
    esc = view.EscapeFilter(w)
    app.installEventFilter(esc)
    try:
        w._toggle_drawer()
        w.floor_edit.setFocus()
        QTest.keyClick(w.floor_edit, Qt.Key_Escape)
        assert b.names().count('stop_now') == 1       # once, however it propagates
        w.target.showPopup()                          # an open dropdown keeps no key
        QTest.keyClick(w.target.view(), Qt.Key_Escape)
        assert b.names().count('stop_now') == 2
    finally:
        app.removeEventFilter(esc)


def test_shortcut_keys_press_their_buttons_but_never_while_typing(app, make):
    w, b = make()
    esc = view.EscapeFilter(w)
    app.installEventFilter(esc)
    try:
        w.activateWindow()
        QCoreApplication.processEvents()
        if app.activeWindow() is not w:
            pytest.skip('no active window on this platform')
        clicked = []
        for name in view.KEYS.values():
            w.buttons[name].clicked.connect(lambda _=False, n=name: clicked.append(n))
        for key in view.KEYS:
            QTest.keyClick(w, key)
        assert clicked == list(view.KEYS.values())       # once each, in order
        assert w.buttons['float'].base.endswith('(F)')
        w._toggle_drawer()
        w.floor_edit.setFocus()
        QTest.keyClick(w.floor_edit, Qt.Key_H)            # typing, not going home
        w.target.showPopup()
        QTest.keyClick(w.target.view(), Qt.Key_T)
        w.target.hidePopup()
        QTest.keyClick(w, Qt.Key_G, Qt.ControlModifier)
        assert clicked == list(view.KEYS.values())
    finally:
        app.removeEventFilter(esc)


def test_blocked_press_explains_and_runs_nothing(make):
    w, b = make('idle')                               # PRE-FLIGHT not done
    assert w.buttons['hold'].state == 'blocked'
    assert 'PRE-FLIGHT' in w.buttons['hold'].toolTip()
    w.buttons['hold'].click()
    assert 'hold' not in b.names() and 'torque_attempt' in b.names()
    assert 'not available' in w.log_box.toPlainText()


def test_next_step_press_runs(make):
    w, b = make('idle')
    assert w.buttons['preflight'].state == 'next'
    w.buttons['preflight'].click()
    assert b.names() == ['preflight']


def test_pending_from_press_until_done(make):
    w, _b = make('idle')
    w.post('pending', 'preflight')
    QCoreApplication.processEvents()
    w.render()
    btn = w.buttons['preflight']
    assert btn.state == 'pending' and '…' in btn.text()
    w.post('done', 'preflight', False, 'the robot never reported IDLE')
    QCoreApplication.processEvents()
    w.render()
    assert btn.state != 'pending'
    assert 'preflight FAILED' in w.log_box.toPlainText()


def test_stops_stay_live_while_busy(make):
    w, _b = make('aligning')
    assert w.buttons['auto_converge'].state == 'pending'
    for name in ('stop_now', 'pause', 'stop_after'):
        assert w.buttons[name].state != 'blocked', name
    assert w.buttons['translate'].state == 'blocked'


@pytest.mark.parametrize('scene', list(visual.scenes()))
def test_at_most_one_blue_step(make, scene):
    w, _b = make(scene)
    blue = [n for n, btn in w.buttons.items() if btn.state == 'next']
    if w.banner_btn.isVisible() and w.banner_btn.state == 'next':
        blue.append('banner:' + w.banner_btn.name)
    assert len(blue) <= 1, blue


def test_stop_now_is_the_only_red_control(make):
    w, _b = make('tracking')
    red = [n for n, btn in w.buttons.items() if btn.objectName() == 'stopNow']
    assert red == ['stop_now']
    assert 'NOT an emergency stop' in w.buttons['stop_now'].toolTip()
    assert w.buttons['release'].objectName() != 'stopNow'


def test_torque_speed_above_threshold_needs_a_confirm(make):
    w, b = make('tracking', tracking=False, track={'state': 'idle', 'policy': 'hold'})
    w.speed.setValue(60)
    assert 'speed' not in b.names()
    assert w.speed_confirm.isVisible() and '60' in w.speed_confirm.text()
    w.speed_confirm.click()
    assert ('speed', 60.0) in b.cmds


def test_speed_locked_while_tracking(make):
    w, _b = make('tracking')
    assert not w.speed.isEnabled()
    assert 'TRACK SPEED' in w.speed.toolTip()


def test_track_speed_is_live_while_tracking(make):
    w, b = make('tracking')
    assert w.tspeed.isEnabled()
    w.tspeed.setValue(8)
    assert ('track_speed', 8.0) in b.cmds
    w.tspeed.setValue(40)                             # above 25 %: confirm first
    assert ('track_speed', 40.0) not in b.cmds and w.tspeed_confirm.isVisible()
    w.tspeed_confirm.click()
    assert ('track_speed', 40.0) in b.cmds


def test_presets_refused_under_load(make):
    w, b = make('tracking', tracking=False, track={'state': 'idle'}, force=(0.0, 0.0, 12.0))
    assert w.preset.blocked and '|F| ext' in w.preset.why
    QTest.mouseClick(w.preset, Qt.LeftButton)
    assert 'not available' in w.log_box.toPlainText()


def test_inactive_section_says_why(make):
    w, _b = make('idle')
    assert w.tq_sec.property('inactive') == 'true'
    assert 'PRE-FLIGHT' in w.tq_sec.toolTip()
    assert w.pos_sec.property('inactive') == 'false'


def test_a_far_saved_pose_needs_a_confirm(make):
    w, b = make('idle')                                # home is 312 mm away
    w.buttons['goto:home'].click()
    assert 'goto:home' not in b.names() and w.pose_confirm.isVisible()
    w.pose_confirm.click()
    assert 'goto:home' in b.names()


def test_failure_surfaces_in_the_banner(make):
    w, _b = make('idle', failure=('translate', 'BLOCKED by the workspace box'))
    assert 'TRANSLATE FAILED' in w.banner_title.text()
    assert w.banner_btn.isVisible() and w.banner_btn.name == 'dismiss'


def test_fast_switch_toggles_and_shows_its_speed(make):
    w, b = make('tracking')
    fast = w.buttons['track_fast']
    assert fast.text() == 'FAST  100 mm/s' and fast.state == 'idle'
    fast.click()
    assert ('track_fast', True) in b.cmds          # the labelled click is the confirm
    w, b = make('tracking', track_fast=True)
    fast = w.buttons['track_fast']
    assert fast.text().startswith('▲ FAST ON') and fast.state == 'warn'
    fast.click()
    assert ('track_fast', False) in b.cmds


def test_fast_blocked_before_track_says_why(make):
    w, b = make('tracking', tracking=False, track={'state': 'idle'})
    w.buttons['track_fast'].click()
    assert not any(c[0] == 'track_fast' for c in b.cmds)
    assert 'only while tracking' in w.log_box.toPlainText()


def test_tracking_on_the_operators_gains_says_so(make):
    track = {'state': 'tracking', 'reason': '', 'policy': 'hold', 'gains': 'operator'}
    w, b = make('tracking', track=track)
    assert w.gain_state.text().startswith('your gains in force')
    assert w.preset.custom_text == 'CUSTOM'
    w, b = make('tracking')                                # an older node: its profile
    assert w.gain_state.text().startswith('tracking profile in force')


def test_the_pose_source_dropdown_is_idle_only_and_never_commands_by_itself(app, make):
    w, b = make('idle')
    assert w.source.currentText() == 'marker' and w.source.isEnabled()
    w.render()
    assert 'pose_source' not in b.names()             # showing is not choosing
    w, b = make('tracking')
    assert not w.source.isEnabled() and 'Not available' in w.source.toolTip()


# ---------------------------------------------------------------- TELEOP window

def test_the_panel_renders_whole_during_teleop(make):
    """Every render runs to the end in TELEOP (the joints line is drawn after
    the telemetry tiles, the torque note after that)."""
    w, _b = make('teleop')
    w.render()                                    # raises if any part of it does
    assert w.joints_lbl.text().startswith('joints  nearest J4')


def test_the_teleop_settings_live_in_the_teleop_window_not_the_drawer(make):
    w, _b = make()
    for name in ('teleop_cb', 'pivot', 'push_mode', 'push_n', 'stop_cb', 'stop_n'):
        widget = getattr(w, name)
        assert widget.window() is w.teleop_win, name
        assert not w.drawer.isAncestorOf(widget), name


def test_a_teleop_setting_changed_in_the_window_reaches_the_backend(make):
    w, b = make()
    w.teleop_win.push_mode.setCurrentText('off')
    w.teleop_win.stop_cb.setChecked(True)
    assert ('teleop_push_mode', 'off') in b.params
    assert ('teleop_stop_on', True) in b.params


def test_the_teleop_window_opens_when_a_session_starts_and_closing_only_hides_it(make):
    w, b = make('idle')
    assert not w.teleop_win.isVisible()
    b.sc['snap'] = visual.scenes()['teleop']['snap']
    w.render()
    assert w.teleop_win.isVisible()
    w.teleop_win.close()                          # the operator puts it away
    assert not w.teleop_win.isVisible() and w.isVisible()
    w.render()                                    # the same session: it stays away
    assert not w.teleop_win.isVisible()
    b.sc['snap'] = visual.scenes()['idle']['snap']
    w.render()
    b.sc['snap'] = visual.scenes()['teleop']['snap']
    w.render()                                    # the next session opens it again
    assert w.teleop_win.isVisible()
    w.may_close = True
    w.close()                                     # the panel closing takes it along
    assert not w.teleop_win.isVisible()


def test_the_teleop_windows_buttons_are_the_panels_own(make):
    w, b = make('teleop')
    tw = w.teleop_win
    assert tw.isVisible()
    assert tw.start_btn.state == w.buttons['teleop'].state
    assert tw.start_btn.text() == 'END TELEOP'
    tw.start_btn.click()
    tw.stop_btn.click()
    assert b.names() == ['end_teleop', 'stop_now']
    assert tw.stop_btn.objectName() == 'stopNow'


def test_a_blocked_start_in_the_teleop_window_says_why_and_runs_nothing(make):
    w, b = make('idle')                           # position mode: TELEOP needs HOLD
    tw = w.teleop_win
    tw.open()
    w.render()
    assert tw.start_btn.state == 'blocked' == w.buttons['teleop'].state
    assert tw.start_btn.toolTip() == w.buttons['teleop'].toolTip()
    tw.start_btn.click()
    assert 'teleop' not in b.names() and 'torque_attempt' in b.names()
    assert 'not available' in w.log_box.toPlainText()


def test_the_teleop_window_shows_the_force_against_the_cap(make):
    w, _b = make('teleop')
    tw = w.teleop_win
    assert tw.tiles['force'].text() == '12.4' and tw.tiles['lead'].text() == '14.2'
    assert tw.force_txt.text().startswith('push cap 15 N in force   ·   force stop off')
    assert tw.state_lbl.text() == 'ENGAGED   ·   FINE'
    assert (tw.force_bar.force, tw.force_bar.cap, tw.force_bar.stop) == (12.4, 15.0, None)


def test_the_teleop_window_shows_each_joint_and_which_are_near_a_limit(make):
    jv = make('teleop')[0].teleop_win.joints
    assert len(jv.rows) == 7 and jv.rows[3][0] == -34.2
    near = [i + 1 for i, r in enumerate(jv.rows) if jv.near(r)]
    assert near == []                              # J4 has 31 deg, the warning is at 16
    jv.set(jv.rows[:3] + ((-10.0, -175.2, -3.6),) + jv.rows[4:])
    assert [i + 1 for i, r in enumerate(jv.rows) if jv.near(r)] == [4]
    jv.set(((5.0, None, None),))                   # limits unknown: never amber
    assert not jv.near(jv.rows[0])


def test_the_teleop_window_shows_nothing_without_a_session(make):
    w, _b = make('idle')
    tw = w.teleop_win
    tw.open()
    w.render()
    assert all(v.text() == '—' for k, v in tw.tiles.items() if k != 'joints')
    assert tw.state_lbl.text() == 'NO SESSION' and tw.force_bar.force is None


def test_the_force_bar_turns_amber_near_the_cap_and_says_at_cap(make):
    bar = make('teleop')[0].teleop_win.force_bar
    for force, want in ((5.0, 'normal'), (12.4, 'near'), (14.6, 'at'), (None, 'off')):
        bar.set(force, 15.0, None)
        assert bar.level() == want, force
    bar.set(21.0, None, 25.0)                     # no cap: the force stop is the limit
    assert bar.level() == 'near'
    bar.set(21.0, None, None)                     # neither: the controller's 30 N
    assert bar.level() == 'normal'


@pytest.fixture
def served_cameras(monkeypatch):
    """Both side-bar cameras served by roscam's own MJPEG server, fed 30 Hz."""
    import threading
    import time
    import numpy as np
    mjpeg = pytest.importorskip('roscam.mjpeg')
    hubs = {'wrist': mjpeg.FrameHub(max_hz=60), 'stationary': mjpeg.FrameHub(max_hz=60)}
    server = mjpeg.MjpegServer(hubs, port=0).start()
    stop = threading.Event()

    def feed():
        img = np.full((480, 640, 3), 90, np.uint8)
        while not stop.is_set():
            for h in hubs.values():
                h.offer(img)
            time.sleep(1 / 30)
    threading.Thread(target=feed, daemon=True).start()
    url = f'http://127.0.0.1:{server.port}'
    monkeypatch.setattr(view.C, 'TELEOP_CAMERAS', (('wrist', 'W', f'{url}/wrist'),
                                                   ('stationary', 'S', f'{url}/stationary')))
    yield hubs
    stop.set()
    server.stop()


def _until(cond, timeout_s=5.0):
    import time
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        QCoreApplication.processEvents()
        if cond():
            return True
        time.sleep(0.02)
    return False


def test_the_camera_side_bar_extends_the_window_and_shows_both_streams(make, served_cameras):
    w, _b = make('teleop')
    tw = w.teleop_win
    width = tw.width()
    assert tw.cams.isHidden() and not tw.readers
    tw.cam_btn.click()
    assert not tw.cams.isHidden() and tw.width() > width
    assert _until(lambda: all(v.pixmap() is not None and not v.pixmap().isNull()
                              for v in tw.cam_views.values()))
    assert all(lbl.text().endswith('fps') for lbl in tw.cam_lbls.values())
    tw.cam_btn.click()                            # folded away: back to its width, no reading
    assert tw.cams.isHidden() and tw.width() == width and not tw.readers
    assert _until(lambda: all(h.stats()['watchers'] == 0 for h in served_cameras.values()))


def test_the_streams_are_read_only_while_the_window_is_shown(make, served_cameras):
    w, _b = make('teleop')
    tw = w.teleop_win
    tw.cam_btn.click()
    assert set(tw.readers) == {'wrist', 'stationary'}
    tw.close()                                    # hidden, still extended
    assert not tw.readers and tw.cam_btn.isChecked()
    tw.open()
    assert set(tw.readers) == {'wrist', 'stationary'}


def test_a_camera_that_is_down_says_so(make, monkeypatch):
    import socket
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        port = s.getsockname()[1]
    monkeypatch.setattr(view.C, 'TELEOP_CAMERAS',
                        (('wrist', 'W', f'http://127.0.0.1:{port}/wrist'),))
    w, _b = make('teleop')
    tw = w.teleop_win
    tw.cam_btn.click()
    assert _until(lambda: tw.cam_lbls['wrist'].text() == 'no stream')
    assert tw.cam_views['wrist'].text().startswith('no stream')
    tw.cam_btn.click()


def test_the_joint_steps_send_the_panels_command_in_position_mode(make):
    w, b = make('idle')                           # POSITION, idle, MoveIt up
    tw = w.teleop_win
    tw.open()
    w.render()
    btn = tw.joints.jog_btns['jog:4:+']
    assert btn.state == 'idle' and btn.text() == '+'
    btn.click()
    tw.joints.jog_btns['jog:2:-'].click()
    assert b.names() == ['jog:4:+', 'jog:2:-']
    assert 'position mode' in tw.jog_txt.text() and 'now:' not in tw.jog_txt.text()


def test_the_joint_steps_are_blocked_under_impedance_and_say_why(make):
    w, b = make('teleop')
    tw = w.teleop_win
    btn = tw.joints.jog_btns['jog:4:+']
    assert btn.state == 'blocked' and 'RELEASE' in btn.toolTip()
    assert 'RELEASE' in tw.jog_txt.text()
    btn.click()
    assert 'jog:4:+' not in b.names()
    assert 'J4 +2 deg: not available' in w.log_box.toPlainText()
