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

"""The TELEOP window: what the Quest session does, its controls and settings.

A second window of the same panel process, never a second panel: it draws
the MainWindow's snapshot and sends through the MainWindow, so the gate,
the backend and the saved settings stay one. Its START / END TELEOP and
STOP NOW are mirrors of the panel's own buttons (same command, same state,
same reason when blocked); Esc is STOP NOW here too (EscapeFilter is
application-wide). The TELEOP settings live here only; MainWindow keeps a
reference to each, so saving and restoring them is unchanged.

The window opens by itself when a TELEOP session starts, and from the
panel's TELEOP WINDOW button; closing it only hides it.
"""

import collections
import time

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPen, QPixmap
from PySide6.QtWidgets import (QCheckBox, QGridLayout, QHBoxLayout, QLabel, QPushButton,
                               QSlider, QVBoxLayout, QWidget)

import choices as C
import logic
from mjpeg_client import MjpegReader
from palette import MONO_FONT, QSS, L, M, T
from view import PLOT_WINDOW_S, ActionButton, RollingPlot, Section, lab, restyle, set_text

FORCE_FULL_N = 40.0          # the bar's right end: past the controller's 30 N cap
CAM_W, CAM_H = 400, 300      # each camera view in the side bar (4:3, the D405's shape)
CAM_SIDE_W = CAM_W + 24      # the side bar, its margins included
CAM_FPS_WINDOW_S = 2.0
# The data tiles, in reading order: key -> (caption, unit).
TILES = {'speed': ('speed', 'm/s'), 'lead': ('lead', 'mm'), 'wrist': ('wrist lead', 'deg'),
         'hand': ('hand', 'mm'), 'force': ('force', 'N'), 'link': ('link', 'Hz · ms'),
         'input': ('input age', 'ms'), 'joints': ('nearest limit', 'deg')}


class TeleopForceBar(QWidget):
    """The tared contact force against the push cap, the force stop and the
    controller's own cap: the number large on the left, a thick bar beside
    it. Amber from NEAR_FRAC of the nearest limit, with AT CAP at the cap."""

    NEAR_FRAC = 0.8
    NUM_W = 150              # the number's column

    def __init__(self, ctrl_n):
        super().__init__()
        self.ctrl_n = ctrl_n
        self.force, self.cap, self.stop = None, None, None
        self.setMinimumHeight(70)

    def set(self, force, cap, stop):
        if (force, cap, stop) != (self.force, self.cap, self.stop):
            self.force, self.cap, self.stop = force, cap, stop
            self.update()

    def level(self):
        """'off' without a reading, 'at' at the cap, 'near' within NEAR_FRAC
        of the nearest limit, else 'normal'."""
        if self.force is None:
            return 'off'
        limit = self.cap or self.stop or self.ctrl_n
        if self.cap and self.force >= self.cap - 0.5:
            return 'at'
        return 'near' if self.force >= self.NEAR_FRAC * limit else 'normal'

    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        lv = self.level()
        tone = QColor(T['amber'] if lv in ('near', 'at') else
                      T['off_ink'] if lv == 'off' else T['ink'])
        big = QFont(MONO_FONT)
        big.setPixelSize(2 * L)
        big.setBold(True)
        p.setFont(big)
        p.setPen(tone)
        p.drawText(QRectF(0, 0, self.NUM_W - 34, 44), Qt.AlignRight | Qt.AlignVCenter,
                   '—' if self.force is None else f'{self.force:.1f}')
        f = QFont(MONO_FONT)
        f.setPixelSize(M)
        p.setFont(f)
        p.setPen(QColor(T['muted']))
        p.drawText(QRectF(self.NUM_W - 30, 0, 30, 44), Qt.AlignLeft | Qt.AlignVCenter, 'N')
        if lv == 'at':
            p.setPen(tone)
            p.drawText(QRectF(0, 44, self.NUM_W - 34, 18), Qt.AlignRight, 'AT CAP')

        x0, w, y, h = self.NUM_W, self.width() - self.NUM_W - 4, 16, 24

        def px(v):
            return x0 + min(max(v, 0.0) / FORCE_FULL_N, 1.0) * w

        p.fillRect(QRectF(x0, y, w, h), QColor(T['sunken']))
        if self.force is not None:
            p.fillRect(QRectF(x0, y, px(self.force) - x0, h), tone)
        marks = [(self.ctrl_n, 'ctrl')]
        if self.cap:
            marks.append((self.cap, 'cap'))
        if self.stop:
            marks.append((self.stop, 'stop'))
        for v, name in marks:
            x = px(v)
            strong = name != 'ctrl'
            p.setPen(QPen(QColor(T['ink'] if strong else T['muted']), 2.5 if strong else 1))
            p.drawLine(QPointF(x, y - 4), QPointF(x, y + h + 4))
            p.setFont(f)
            p.setPen(QColor(T['ink'] if strong else T['muted']))
            # ctrl above the bar, so it never runs into a stop or cap just below it
            ly = y - 18 if name == 'ctrl' else y + h + 5
            p.drawText(QRectF(x - 40, ly, 80, 16), Qt.AlignHCenter, f'{name} {v:.0f}')


class JointBar(QWidget):
    """One joint: its number, its angle, and where it sits between its limits."""

    def __init__(self, number, warn_deg):
        super().__init__()
        self.number, self.warn_deg = number, warn_deg
        self.row = None
        self.setMinimumHeight(24)

    def set(self, row):
        if row != self.row:
            self.row = row
            self.update()

    def near(self):
        if self.row is None:
            return False
        deg, lo, hi = self.row
        return lo is not None and hi is not None and min(deg - lo, hi - deg) <= self.warn_deg

    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        f = QFont(MONO_FONT)
        f.setPixelSize(M)
        p.setFont(f)
        h = self.height()
        row, near = self.row, self.near()
        p.setPen(QColor(T['muted']))
        p.drawText(QRectF(0, 0, 30, h), Qt.AlignVCenter | Qt.AlignLeft, f'J{self.number}')
        p.setPen(QColor(T['amber'] if near else T['ink'] if row else T['off_ink']))
        p.drawText(QRectF(30, 0, 72, h), Qt.AlignVCenter | Qt.AlignRight,
                   '—' if row is None else f'{row[0]:+.1f}°')
        bx, bw = 112, self.width() - 112 - 2
        by, bh = h / 2 - 4, 8
        p.fillRect(QRectF(bx, by, bw, bh), QColor(T['sunken']))
        if row is None or row[1] is None or row[2] is None or row[2] <= row[1]:
            return
        deg, lo, hi = row
        warn = self.warn_deg / (hi - lo) * bw   # the ends within warn_deg of a limit
        p.fillRect(QRectF(bx, by, warn, bh), QColor(T['line']))
        p.fillRect(QRectF(bx + bw - warn, by, warn, bh), QColor(T['line']))
        x = bx + min(max((deg - lo) / (hi - lo), 0.0), 1.0) * bw
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(T['amber'] if near else T['ink']))
        p.drawRoundedRect(QRectF(x - 3, by - 3, 6, bh + 6), 2, 2)


class JointsView(QWidget):
    """J1-J7: each joint's angle between its limits (amber within warn_deg of
    one), with - and + buttons that step it logic.JOG_STEP_DEG in position
    mode. button(name, text) makes a button that sends the panel's command."""

    def __init__(self, warn_deg, button):
        super().__init__()
        self.rows = None
        self.bars, self.jog_btns = [], {}
        g = QGridLayout(self)
        g.setContentsMargins(0, 0, 0, 0)
        g.setHorizontalSpacing(6)
        g.setVerticalSpacing(3)
        for i in range(7):
            bar = JointBar(i + 1, warn_deg)
            self.bars.append(bar)
            g.addWidget(bar, i, 0)
            for col, (sign, text) in enumerate((('-', '−'), ('+', '+'))):
                b = button(f'jog:{i + 1}:{sign}', text)
                b.setFixedSize(34, 24)
                g.addWidget(b, i, 1 + col)
                self.jog_btns[b.name] = b
        g.setColumnStretch(0, 1)

    def set(self, rows):
        self.rows = rows
        for i, bar in enumerate(self.bars):
            bar.set(rows[i] if rows and i < len(rows) else None)

    def near(self, row):
        """Whether a (deg, lo, hi) row is within warn_deg of a limit."""
        bar = JointBar(0, self.bars[0].warn_deg)
        bar.row = row
        return bar.near()


class TeleopWindow(QWidget):

    # From the camera readers' threads to the GUI thread (queued).
    frame_in = Signal(str, QImage)
    problem_in = Signal(str, str)

    def __init__(self, main):
        super().__init__(main, Qt.Window)
        self.m = main
        self.st = main.st
        self.mirrors = []
        self.readers = {}
        self.cam_times = {name: collections.deque() for name, _l, _u in C.TELEOP_CAMERAS}
        self.frame_in.connect(self._on_frame, Qt.QueuedConnection)
        self.problem_in.connect(self._on_problem, Qt.QueuedConnection)
        self.hist = collections.deque(maxlen=int(PLOT_WINDOW_S * 10) + 10)  # (t, N, mm), 10 Hz
        self.setWindowTitle('FR3 TELEOP  ·  Quest 2' + ('  -  MOCK' if main.mock else ''))
        self.setStyleSheet(QSS)
        self.setObjectName('central')
        root = QVBoxLayout(self)
        root.setContentsMargins(12, 10, 12, 12)
        root.setSpacing(10)
        root.addWidget(self._build_head())
        body = QHBoxLayout()
        body.setSpacing(12)
        body.addWidget(self._build_data(), 1)
        side = QVBoxLayout()
        side.setSpacing(10)
        side.addWidget(self._build_controls())
        side.addWidget(self._build_settings())
        side.addWidget(self._build_joints())
        side.addStretch(1)
        sw = QWidget()
        sw.setFixedWidth(340)
        sw.setLayout(side)
        side.setContentsMargins(0, 0, 0, 0)
        body.addWidget(sw)
        self.cams = self._build_cameras()
        self.cams.setVisible(False)
        body.addWidget(self.cams)
        root.addLayout(body, 1)
        self.resize(980, 700)

    # ------------------------------------------------------------ build

    def _build_head(self):
        sec = Section('TELEOP  ·  QUEST 2')
        row = QHBoxLayout()
        self.state_lbl = lab('', 'mode')
        row.addWidget(self.state_lbl, 1)
        # A setting, so it is kept across launches with the others (persist.py).
        self.cam_btn = QPushButton('CAMERAS  ▸')
        self.cam_btn.setProperty('kind', 'quiet')
        self.cam_btn.setCheckable(True)
        self.cam_btn.setFocusPolicy(Qt.NoFocus)
        self.cam_btn.setToolTip('Both camera views (wrist D405, cell ZED 2i) in a side bar, '
                                'live from their MJPEG streams; kept across launches')
        self.cam_btn.toggled.connect(self.set_cameras)
        row.addWidget(self.cam_btn)
        sec.v.addLayout(row)
        self.prompt_lbl = lab('', 'caption', wrap=True)
        sec.v.addWidget(self.prompt_lbl)
        return sec

    def _build_data(self):
        sec = Section('DATA  ·  teleop_node + headset link')
        g = QGridLayout()
        g.setHorizontalSpacing(14)
        g.setVerticalSpacing(4)
        self.tiles = {}
        for i, (key, (cap, unit)) in enumerate(TILES.items()):
            cell = QWidget()
            cl = QVBoxLayout(cell)
            cl.setContentsMargins(0, 0, 0, 2)
            cl.setSpacing(0)
            cl.addWidget(lab(cap.upper(), 'caption'))
            vr = QHBoxLayout()
            vr.setSpacing(4)
            val = lab('—', 'value')
            vr.addWidget(val)
            vr.addWidget(lab(unit, 'unit'), 0, Qt.AlignBottom)
            vr.addStretch(1)
            cl.addLayout(vr)
            g.addWidget(cell, i // 4, i % 4)
            self.tiles[key] = val
        sec.v.addLayout(g)
        sec.v.addSpacing(4)
        sec.v.addWidget(lab('CONTACT FORCE  ·  tared at START and after each grip', 'section'))
        self.force_bar = TeleopForceBar(self.st.controller_max_force_n)
        sec.v.addWidget(self.force_bar)
        self.force_txt = lab('', 'caption', wrap=True)
        sec.v.addWidget(self.force_txt)
        sec.v.addSpacing(4)
        sec.v.addWidget(lab(f'LAST {PLOT_WINDOW_S:.0f} s', 'section'))
        self.plots = [RollingPlot('force', 'N'), RollingPlot('lead', 'mm')]
        for pl in self.plots:
            pl.setMinimumHeight(110)
            sec.v.addWidget(pl, 1)
        return sec

    def _build_controls(self):
        sec = Section('CONTROLS')
        self.start_btn = self._mirror('teleop', 'START TELEOP', 44)
        sec.v.addWidget(self.start_btn)
        self.stop_btn = self._mirror('stop_now', 'STOP NOW   (Esc)', 56)
        self.stop_btn.setObjectName('stopNow')
        sec.v.addWidget(self.stop_btn)
        row = QHBoxLayout()
        row.setSpacing(8)
        row.addWidget(lab('SLOW', 'caption'))
        # Shown, not set: the right stick is its only writer.
        self.speed = QSlider(Qt.Horizontal)
        self.speed.setRange(0, 100)
        self.speed.setFocusPolicy(Qt.NoFocus)
        self.speed.setAttribute(Qt.WA_TransparentForMouseEvents)
        self.speed.setToolTip('The arm\'s top speed: flick the right stick up for faster, '
                              'down for slower')
        row.addWidget(self.speed, 1)
        row.addWidget(lab('FAST', 'caption'))
        sec.v.addLayout(row)
        return sec

    def _build_cameras(self):
        sec = Section('CAMERAS')
        sec.setFixedWidth(CAM_SIDE_W)
        self.cam_lbls, self.cam_views = {}, {}
        for name, label, _url in C.TELEOP_CAMERAS:
            head = QHBoxLayout()
            head.addWidget(lab(label, 'section'))
            self.cam_lbls[name] = lab('', 'caption')
            head.addStretch(1)
            head.addWidget(self.cam_lbls[name])
            sec.v.addLayout(head)
            view = QLabel('')
            view.setFixedSize(CAM_W, CAM_H)
            view.setAlignment(Qt.AlignCenter)
            view.setStyleSheet(f'background: {T["sunken"]}; color: {T["muted"]};')
            sec.v.addWidget(view)
            self.cam_views[name] = view
        sec.v.addStretch(1)
        return sec

    def _build_joints(self):
        sec = Section('JOINTS  ·  deg, between the limits')
        self.joints = JointsView(self.st.joint_warn_deg,
                                 lambda name, text: ActionButton(name, self.m, text))
        sec.v.addWidget(self.joints)
        self.jog_txt = lab('', 'caption', wrap=True)
        sec.v.addWidget(self.jog_txt)
        return sec

    def _mirror(self, name, text, height):
        b = ActionButton(name, self.m, text, height=height)
        self.mirrors.append(b)
        return b

    def _build_settings(self):
        m, st = self.m, self.st
        sec = Section('SETTINGS  ·  kept across launches')
        v = sec.v
        g = m._group(v, 'SESSION')
        # A block, so it is kept across launches (persist.py), unlike the
        # interlocks that are relaxed; the site lock in config/settings.yaml
        # overrides it.
        self.teleop_cb = QCheckBox('TELEOP allowed')
        self.teleop_cb.setFocusPolicy(Qt.NoFocus)
        self.teleop_cb.setChecked(st.teleop_allowed)
        self.teleop_cb.setEnabled(st.teleop_allowed)
        self.teleop_cb.setToolTip('Untick to block TELEOP on this panel; kept across launches. '
                                  if st.teleop_allowed else
                                  'Disabled for this cell: teleop_allowed is false in '
                                  'fr3_cell/cell/config/settings.yaml.')
        self.teleop_cb.toggled.connect(lambda on: m.b.set_param('teleop_enabled', bool(on)))
        m.b.set_param('teleop_enabled', bool(st.teleop_allowed))
        g.addWidget(self.teleop_cb, 0, 0, 1, 2)
        self.pivot = m._spin(0.0, 0, 500, 0, None)   # teleop_node's teleop_pivot_m range
        self.pivot.setToolTip('A held on the right controller turns the tool without moving '
                              'this point: the TCP pushed this far along the tool\'s z. 0 = the '
                              'TCP. Changes during TELEOP count from the next grip release.')
        self.pivot.valueChanged.connect(lambda x: m.b.set_param('teleop_pivot_mm', float(x)))
        g.addWidget(lab('A-hold pivot  mm', 'caption'), 1, 0)
        g.addWidget(self.pivot, 1, 1)

        g = m._group(v, 'FORCE  (live during TELEOP)')
        self.push_mode = m._combo(C.TELEOP_PUSH_MODES, C.TELEOP_PUSH_MODES[0],
                                  lambda t: m.b.set_param('teleop_push_mode', t))
        self.push_mode.setToolTip('When the push cap is on: always, only in fine mode (B) or '
                                  'with A held, or off.')
        self.push_n = m._spin(C.TELEOP_PUSH_N_DEFAULT, *C.TELEOP_PUSH_N_RANGE, 0, None)
        self.push_n.setToolTip('The most the arm presses into anything: the target is cut so '
                               'the controller\'s spring pulls at most this hard. The right '
                               'controller vibrates harder up to it.')
        self.push_n.valueChanged.connect(lambda x: m.b.set_param('teleop_push_n', float(x)))
        self.stop_cb = QCheckBox('force stop: hold when pushed harder')
        self.stop_cb.setFocusPolicy(Qt.NoFocus)
        self.stop_cb.setToolTip('While driving, an external force over the stop holds the arm '
                                'and drops the grip, as a fault: an impact, or a link touching '
                                'something. Release the grip to drive again.')
        self.stop_cb.toggled.connect(lambda on: m.b.set_param('teleop_stop_on', bool(on)))
        self.stop_n = m._spin(C.TELEOP_STOP_N_DEFAULT, *C.TELEOP_STOP_N_RANGE, 0, None)
        self.stop_n.valueChanged.connect(lambda x: m.b.set_param('teleop_stop_n', float(x)))
        g.addWidget(lab('push cap', 'caption'), 0, 0)
        g.addWidget(self.push_mode, 0, 1)
        g.addWidget(lab('push cap  N', 'caption'), 1, 0)
        g.addWidget(self.push_n, 1, 1)
        g.addWidget(self.stop_cb, 2, 0, 1, 2)
        g.addWidget(lab('force stop  N', 'caption'), 3, 0)
        g.addWidget(self.stop_n, 3, 1)
        return sec

    # ------------------------------------------------------------ show

    def open(self):
        self.show()
        self.raise_()

    def closeEvent(self, e):
        """Closing only hides it: the panel owns the session, not this window."""
        e.ignore()
        self.hide()

    def showEvent(self, e):
        super().showEvent(e)
        self._sync_readers()

    def hideEvent(self, e):
        super().hideEvent(e)
        self._sync_readers()

    # ------------------------------------------------------------ cameras

    def set_cameras(self, on):
        """Extend the window with the camera side bar, or fold it away."""
        if on == self.cams.isVisible():
            return
        if self.cam_btn.isChecked() != on:
            self.cam_btn.setChecked(on)          # comes back here through toggled
            return
        grow = CAM_SIDE_W + 12                    # the side bar and the body's spacing
        # The width before: showing the bar can widen the window by itself.
        width = self.width()
        self.cams.setVisible(on)
        self.layout().activate()                  # the new minimum width, before resizing
        self.cam_btn.setText('CAMERAS  ◂' if on else 'CAMERAS  ▸')
        self.resize(width + (grow if on else -grow), self.height())
        self._sync_readers()

    def _sync_readers(self):
        """Read the streams only while the side bar is seen: a stream is
        encoded only while someone reads it."""
        want = self.cams.isVisible() and self.isVisible()
        for name, _label, url in C.TELEOP_CAMERAS:
            r = self.readers.get(name)
            if want and (r is None or not r.running()):
                r = self.readers[name] = MjpegReader(
                    url, lambda jpeg, n=name: self._decode(n, jpeg),
                    lambda text, n=name: self.problem_in.emit(n, text))
                r.start()
                set_text(self.cam_lbls[name], 'connecting ...')
            elif not want and r is not None:
                r.stop()
                self.readers.pop(name)

    def _decode(self, name, jpeg):
        """Reader thread: a QImage may be made off the GUI thread."""
        img = QImage.fromData(jpeg, 'JPG')
        if img.isNull():
            self.problem_in.emit(name, 'a frame that is not a JPEG')
        else:
            self.frame_in.emit(name, img)

    def _on_frame(self, name, img):
        if name not in self.readers:
            return                                # stopped meanwhile
        now = time.monotonic()
        times = self.cam_times[name]
        times.append(now)
        while times and now - times[0] > CAM_FPS_WINDOW_S:
            times.popleft()
        view = self.cam_views[name]
        view.setPixmap(QPixmap.fromImage(img).scaled(view.size(), Qt.KeepAspectRatio,
                                                     Qt.SmoothTransformation))
        set_text(self.cam_lbls[name], f'{len(times) / CAM_FPS_WINDOW_S:.0f} fps')

    def _on_problem(self, name, text):
        if name not in self.readers:
            return
        self.cam_times[name].clear()
        self.cam_views[name].clear()
        self.cam_views[name].setText(text)
        set_text(self.cam_lbls[name], 'no stream')

    # ------------------------------------------------------------ render

    def mirror_buttons(self):
        """After the panel's buttons are drawn: each mirror shows its
        original's state, reason and any changed label (END TELEOP, pending)."""
        for btn in self.mirrors:
            src = self.m.buttons[btn.name]
            btn.show_state(src.state, src.why, None if src.text() == src.base else src.text())

    def render(self, s, now):
        """10 Hz from MainWindow.render, on its snapshot. The plots' history
        is kept while hidden, so opening the window shows the last 30 s."""
        st = self.st
        live = logic.teleop_live(s, st)
        r = logic.teleop_readout(s)
        if live:
            self.hist.append((now, r['force_n'], r['lead_mm']))
        if not self.isVisible():
            return
        self.mirror_buttons()
        state = (s.teleop or {}).get('state') if live else None
        fault = logic.teleop_fault(s, st)
        flags = logic.teleop_heading(s).split(' · ')[2:]      # FINE, ROTATE ONLY @ pivot
        set_text(self.state_lbl, '   ·   '.join([(state or 'no session').upper()] + flags))
        if not (st.teleop_allowed and s.teleop_enabled):
            prompt = 'TELEOP is blocked' + ('' if st.teleop_allowed else ' for this cell')
        elif not s.teleop_node_up:
            prompt = 'teleop_node is not running - launch with teleop:=true'
        elif live:
            prompt = logic.teleop_prompt(s, st) + (f'   ·   FAULT: {fault}' if fault else '')
        else:
            prompt = 'START TELEOP from HOLD, then enter VR on the Quest'
        set_text(self.prompt_lbl, prompt)
        self.prompt_lbl.setStyleSheet(f'color: {T["amber"] if fault else T["muted"]};')

        self.joints.set(s.joints)
        e = logic.enable(s, st).get('jog', logic.Enable(False, 'unknown'))
        for name, btn in self.joints.jog_btns.items():
            btn.show_state('pending' if name in self.m.pending or s.busy == name else
                           'idle' if e.ok else 'blocked', e.why)
        set_text(self.jog_txt, f'−/+ {logic.JOG_STEP_DEG:g}° per press, in position mode at '
                 'MOTION SPEED' + ('' if e.ok else f'   ·   now: {e.why}'))
        tiles, frac = logic.teleop_tiles(s, st)
        jr = s.joint_room
        vals = {'speed': tiles['speed'][0], 'hand': tiles['hand'][0],
                'wrist': tiles['wrist'][0], 'link': tiles['link'][0],
                'lead': None if r['lead_mm'] is None else f'{r["lead_mm"]:.1f}',
                'force': None if r['force_n'] is None else f'{r["force_n"]:.1f}',
                'input': None if r['input_ms'] is None else f'{r["input_ms"]:.0f}',
                'joints': None if jr is None else f'J{jr[0]} {jr[1]:.0f}'}
        limit = r['cap_n'] or r['stop_n']
        warn = {'force': r['force_n'] is not None and limit is not None
                and r['force_n'] >= limit,
                'joints': jr is not None and jr[1] <= st.joint_warn_deg,
                'input': r['input_ms'] is not None and r['input_ms'] > 1000.0}
        for k, val in self.tiles.items():
            txt = vals[k] if live or k == 'joints' else None
            set_text(val, txt if txt is not None else '—')
            restyle(val, level='off' if txt is None else 'warn' if warn.get(k) else 'normal')
        self.speed.setValue(0 if frac is None else round(100 * frac))
        self.speed.setEnabled(frac is not None and live)

        self.force_bar.set(r['force_n'] if live else None, r['cap_n'], r['stop_n'])
        set_text(self.force_txt, r['push_text'] + '   ·   force stop '
                 + ('off' if r['stop_n'] is None else f'{r["stop_n"]:.0f} N')
                 + f'   ·   controller cap {st.controller_max_force_n:g} N')
        refs = []
        if r['cap_n']:
            refs.append((r['cap_n'], f'cap {r["cap_n"]:g}'))
        if r['stop_n']:
            refs.append((r['stop_n'], f'stop {r["stop_n"]:g}'))
        if not refs:
            refs.append((st.controller_max_force_n, f'ctrl {st.controller_max_force_n:g}'))
        self.plots[0].set_data([(t, f) for t, f, _ in self.hist], refs, now)
        self.plots[1].set_data([(t, ld) for t, _, ld in self.hist],
                               [(C.MAX_LEAD_MM, f'cap {C.MAX_LEAD_MM:g}')], now)
