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

"""FR3 Cell Control - the decisions, as pure functions of one Snapshot.

What the operator may press (enable), what the one banner says (banner),
which single button is blue (next_step), what the status bar shows (chips),
and the small numeric maps behind the sliders. No ROS and no Qt here: every
rule is a function of a Snap and the Settings, so it is unit tested without a
robot or a display (test_cell_logic.py).

The rules are the panel spec's, ANDed with every refusal the Tk panel
(retired 2026-09-24) made, so this is never looser than what ran on the arm.
"""

import dataclasses
import math
from dataclasses import dataclass, field

import numpy as np
import yaml

ARM = 'fr3_arm_controller'
IMP = 'cartesian_impedance_stroke_controller'

# franka_msgs/FrankaRobotState robot_mode (pinned to core's copy by a test)
MODE_OTHER, MODE_IDLE, MODE_MOVE, MODE_GUIDING = 0, 1, 2, 3
MODE_REFLEX, MODE_USER_STOPPED, MODE_RECOVERY = 4, 5, 6
ROBOT_MODES = {0: 'OTHER', 1: 'IDLE', 2: 'MOVE', 3: 'GUIDING', 4: 'REFLEX',
               5: 'USER_STOPPED', 6: 'ERROR_RECOVERY'}
CHIP_MODES = {0: 'OTHER', 1: 'IDLE', 2: 'MOVE', 3: 'GUIDING', 4: 'REFLEX',
              5: 'USER STOP', 6: 'RECOVERY'}     # short: the status bar is one line
GATE_REASONS = {0: 'robot mode OTHER', 1: 'robot IDLE - no control loop',
                3: 'hand-guiding', 5: 'robot USER_STOPPED (user stop)',
                6: 'automatic error recovery'}

# Indicator levels. IEC 60073 hues, one meaning each (palette.py):
# normal = grey (ISA-101: healthy and idle things are quiet), active = green
# (a process running and healthy), warn = amber, fault = red. Blue is not a
# level: it marks the one next step, see next_step().
NORMAL, ACTIVE, WARN, FAULT = 'normal', 'active', 'warn', 'fault'

TRACK_LIVE_STATES = ('starting', 'tracking', 'holding', 'stopping')
# teleop_node's ~/status states (teleop_node.cpp mode_name, pinned by a test).
TELEOP_LIVE_STATES = ('starting', 'calibrate_x', 'calibrate_y', 'ready', 'engaged',
                      'stopping')
# What the operator does next, per state: the panel shows it, and the
# controller's vibration (fr3_teleop/msg/TeleopFeedback.msg) confirms each step.
TELEOP_PROMPTS = {
    'starting': 'starting ...',
    'calibrate_x': 'calibrate: hold the grip and drag about 20 cm along the robot\'s +X '
                   '(away from the base), then release',
    'calibrate_y': 'calibrate: hold the grip and drag about 20 cm to the robot\'s left '
                   'and up, then release',
    'ready': 'squeeze the grip to drive; release it to hold',
    'engaged': 'driving - release the grip to hold',
    'stopping': 'stopping ...',
}

# Every control the window has. enable() answers for each of them.
POSITION_CONTROLS = ('translate', 'level', 'inplane', 'auto_converge')
TORQUE_CONTROLS = ('preflight', 'float', 'hold', 'setpoint_minus',
                   'setpoint_plus', 'hold_here', 'track', 'release',
                   'apply_gains', 'preset', 'speed', 'track_speed', 'track_fast',
                   'grip', 'place', 'place_b', 'teleop')
ALWAYS = ('stop_now', 'pause', 'stop_after', 'record', 'episode')


@dataclass(frozen=True)
class Settings:
    """Thresholds, from config/settings.yaml. Values marked there as
    placeholders are guesses for the user to tune on the cell."""
    state_stale_s: float = 0.3          # core.ROBOT_STATE_STALE_S
    driver_down_s: float = 2.0          # core.DRIVER_DOWN_S; also voids PRE-FLIGHT
    pose_stale_s: float = 0.5           # core.POSE_STALE_S
    raw_max_age_s: float = 0.25         # core.RAW_MAX_AGE_S (ALIGN needs a raw pose)
    image_stale_s: float = 1.5
    track_status_stale_s: float = 1.0   # core.TRACK_STATUS_STALE_S
    veto_warn_pct: float = 5.0          # depth_checked veto rate worth a warning
    rt_ok: float = 0.99
    rt_down: float = 0.95
    stationary_rad_s: float = 0.02
    rot_tol_deg: float = 1.0            # core.ROT_TOL_DEG
    inplane_tol_deg: float = 0.5        # core.INPLANE_TOL_DEG
    track_entry_mm: float = 30.0
    track_entry_deg: float = 5.0
    track_max_lead_mm: float = 60.0     # fr3_params tracking_max_lead_m (pinned by a test)
    marker_loss_policy: str = 'hold'
    marker_loss_ms: float = 1000.0
    pose_jump_mm: float = 10.0
    speed_default_pct: float = 20.0
    track_speed_default_pct: float = 10.0
    speed_confirm_pct: float = 25.0
    track_fast_pct: float = 33.3
    grip_cube_mm: float = 55.0
    grip_force_n: float = 20.0
    grip_target_max_age_s: float = 600.0
    position_ceiling_pct: float = 40.0  # core.CEIL_SPEED_PCT
    slew_max_mps: float = 0.25          # MOTION SPEED in torque mode; <= ConfigLimits
    track_slew_max_mps: float = 0.30    # TRACK SPEED; impedance_detail.hpp ConfigLimits
    slew_max_rps: float = 1.0
    preset_max_force_n: float = 5.0
    preset_max_lead_mm: float = 5.0
    push_limit_n: float = 10.0          # core.PUSH_LIMIT_N
    controller_max_force_n: float = 30.0
    lead_warn_mm: float = 20.0
    joint_warn_deg: float = 16.0
    box_x: tuple = (0.20, 0.80)
    box_y: tuple = (-0.45, 0.45)
    box_z_max: float = 0.80
    pose_confirm_mm: float = 50.0
    # Site lock: false blocks TELEOP on this cell whatever the drawer says.
    teleop_allowed: bool = True


MARKER_LOSS_POLICIES = ('hold', 'stop', 'release')
# object_source as the VISION chip names it
SOURCE_LABELS = {'marker': 'MARKER', 'depth_checked': 'DEPTH✓MARKER'}


def load_settings(path):
    """Settings from a yaml file; an unknown key is an error, not ignored."""
    with open(path) as f:
        raw = yaml.safe_load(f) or {}
    names = {f.name for f in dataclasses.fields(Settings)}
    bad = sorted(set(raw) - names)
    if bad:
        raise ValueError(f'{path}: unknown settings {bad}')
    for k, v in raw.items():
        if isinstance(v, list):
            raw[k] = tuple(float(x) for x in v)
    s = Settings(**raw)
    if s.marker_loss_policy not in MARKER_LOSS_POLICIES:
        raise ValueError(f'marker_loss_policy must be one of {MARKER_LOSS_POLICIES}')
    return s


@dataclass
class Snap:
    """Everything the decisions read, as plain values at one instant.

    Built on the GUI thread (actions.Cell.snapshot) from what the ROS
    callbacks stored; the view and these functions only ever see this.
    """
    # robot state (the 50 Hz relay)
    state_age: float = None             # s since the last robot state; None = never
    robot_mode: int = None
    rt_rate: float = None               # control_command_success_rate, 0..1
    tcp: tuple = None                   # (x, y, z) m in fr3_link0
    force: tuple = None                 # o_f_ext_hat_k force, N
    dq_max: float = None                # largest |joint velocity|, rad/s
    joint_room: tuple = None            # (joint number, degrees to its nearer limit)
    joints: tuple = None                # per joint (deg, lower limit deg, upper limit deg)
    errors: tuple = ()                  # current_errors flags that are set
    last_errors: tuple = ()             # last_motion_errors flags that are set
    # controller manager: {name: state}, None when it has not answered lately
    controllers: dict = None
    floating: bool = None               # float_mode as last known; None unknown
    params_ok: bool = False             # controller parameter service reachable
    moveit_up: bool = False
    recover_ready: bool = False         # franka error-recovery server reachable
    # vision
    marker_age: float = None            # s since /object/pose; None = never
    raw_age: float = None               # s since /object/pose_raw; None = never
    pose_source: str = None             # the vision node's object_source (/object/pose_quality)
    # shadow mode (docs/perception.md): the depth estimate against the
    # marker, (mm, deg); False = the estimate failed; None = no shadow
    depth_agree: object = None
    # depth_checked (Phase 4): the marker's veto rate over the recent valid
    # estimates (%), and why the last frame gave no pose (None: it did)
    veto_pct: float = None
    pose_check: str = None
    marker: dict = None                 # marker_errors(), when fresh
    marker_why: str = None
    image_age: float = None
    camera_on: bool = True
    jump_mm: float = 0.0                # largest frame-to-frame jump, last 1 s
    calib: str = 'waiting'              # loaded | waiting | missing | error
    # tracking node
    track_age: float = None
    track: dict = field(default_factory=dict)
    track_node_up: bool = False
    # this GUI session
    busy: str = None                    # command in flight
    preflight: str = 'unknown'          # done | needed | unknown
    thresholds: dict = None             # what this session's PRE-FLIGHT sent
    torque_attempted: bool = False
    tracking: bool = False              # the GUI believes the node streams
    user_paused: bool = False
    gate_on: bool = True
    z_floor_set: bool = True
    inplane_target: float = None        # None = 'off'
    setpoint_lead_mm: float = None
    failure: tuple = None               # (command, message) until acknowledged
    stopped: bool = False
    gains_pending: bool = False
    gains_valid: bool = True
    poses: dict = field(default_factory=dict)   # name -> taught
    recording: float = None             # s since the rosbag started, or None
    episode: float = None               # s since EPISODE started recording, or None
    episode_index: int = None           # the episode recording, else the next one
    episode_note: str = ''              # the last click's outcome
    over_lead_policy: str = 'hold'
    track_fast: bool = False
    track_blind: bool = False           # drawer: TRACK may start without the marker
    grip_node_up: bool = False
    grip: dict = field(default_factory=dict)     # grip_node's status: state, step, holding
    grip_cube_mm: float = 55.0
    grip_target_age: float = None       # s since grip_node last saw target B; None = never
    # teleop node
    teleop_age: float = None
    teleop: dict = field(default_factory=dict)
    teleop_node_up: bool = False
    teleoping: bool = False             # the GUI believes teleop_node streams
    teleop_link: dict = field(default_factory=dict)   # xr_bridge's ~/link fields
    teleop_link_age: float = None
    teleop_enabled: bool = True         # drawer: the operator's TELEOP allowed switch


@dataclass(frozen=True)
class Enable:
    ok: bool
    why: str = ''


@dataclass(frozen=True)
class Banner:
    key: str
    level: str
    title: str
    detail: str
    action: str = None                  # None | 'recover' | 'dismiss'


@dataclass(frozen=True)
class Chip:
    label: str
    value: str
    level: str


# ---------------------------------------------------------------- derived

def fresh(s, st):
    return s.state_age is not None and s.state_age <= st.state_stale_s


def robot_move(s, st):
    return fresh(s, st) and s.robot_mode == MODE_MOVE


def robot_error(s, st):
    """The robot's own fault: REFLEX, or error flags set right now."""
    return fresh(s, st) and (s.robot_mode == MODE_REFLEX or bool(s.errors))


def controller(s):
    """'arm' | 'impedance' | 'none' | 'both', or None when unknown."""
    if s.controllers is None:
        return None
    arm = s.controllers.get(ARM) == 'active'
    imp = s.controllers.get(IMP) == 'active'
    if arm and imp:
        return 'both'
    return 'arm' if arm else 'impedance' if imp else 'none'


def mode(s):
    """POSITION (arm controller) | TORQUE (impedance) | NONE | CONFLICT |
    UNKNOWN - from the controller manager, never from what the GUI pressed."""
    return {'arm': 'POSITION', 'impedance': 'TORQUE', 'none': 'NONE',
            'both': 'CONFLICT', None: 'UNKNOWN'}[controller(s)]


def imp_loaded(s):
    return s.controllers is not None and IMP in s.controllers


def holding(s):
    """Impedance active and known not to float."""
    return controller(s) == 'impedance' and s.floating is False


def marker_fresh(s, st):
    return (s.marker is not None and s.marker_age is not None
            and s.marker_age <= st.pose_stale_s)


def track_live(s, st):
    """The node's own word that it drives (or is about to), when fresh."""
    return (s.track_age is not None and s.track_age <= st.track_status_stale_s
            and s.track.get('state') in TRACK_LIVE_STATES)


def tracking(s, st):
    return s.tracking or track_live(s, st)


def teleop_live(s, st):
    """teleop_node's own word that a session runs, when fresh."""
    return (s.teleop_age is not None and s.teleop_age <= st.track_status_stale_s
            and s.teleop.get('state') in TELEOP_LIVE_STATES)


def teleoping(s, st):
    return s.teleoping or teleop_live(s, st)


def teleop_fault(s, st):
    """teleop_node's fault reason while a session runs (its status at WARN), or None."""
    if not teleop_live(s, st) or s.teleop.get('level') != 1:
        return None
    return s.teleop.get('reason') or s.teleop.get('message') or 'fault'


# xr_bridge reports the link once a second; older than this, it is not news.
TELEOP_LINK_STALE_S = 2.5


def teleop_tiles(s, st):
    """The telemetry section while TELEOP runs, in place of the marker's:
    {key: (text or None, unit)} for speed, hand, wrist and link, and where
    the speed sits in its range (0 slowest, 1 fastest) for the slider, or
    None when that is unknown. From teleop_node's status and the bridge's link."""
    t = s.teleop or {}

    def num(d, key):
        try:
            v = float(d.get(key, 'nan'))
        except (TypeError, ValueError):
            return None
        return v if math.isfinite(v) else None

    speed, lo, hi = num(t, 'speed_mps'), num(t, 'speed_min_mps'), num(t, 'speed_max_mps')
    frac = (min(1.0, max(0.0, (speed - lo) / (hi - lo)))
            if None not in (speed, lo, hi) and hi > lo else None)
    hand, width = t.get('gripper'), num(t, 'width_mm')
    if hand in (None, '', '-'):
        hand_tile = (None, 'mm')
    elif width is None:
        hand_tile = (hand, '')
    else:
        hand_tile = (f'{hand} {width:.0f}', 'mm')
    lead = num(t, 'rot_lead_deg')
    wrist = (None if lead is None or t.get('rotation') in (None, '-')
             else f'{lead:.1f} locked' if t.get('rotation') == 'locked' else f'{lead:.1f}')
    lk = s.teleop_link or {}
    link = None
    if s.teleop_link_age is not None and s.teleop_link_age <= TELEOP_LINK_STALE_S:
        rate, rtt = num(lk, 'rate_hz'), num(lk, 'rtt_p50_ms')
        if lk.get('connected') != 'true':
            link = 'no page'
        elif rate is not None:
            link = f'{rate:.0f} · {rtt:.0f}' if rtt is not None else f'{rate:.0f}'
    tiles = {'speed': (None if speed is None else f'{speed:.2f}', 'm/s'),
             'hand': hand_tile,
             'wrist': (wrist, 'deg'),
             'link': (link, 'Hz · ms')}
    return tiles, frac


def teleop_heading(s):
    """The telemetry section's heading in TELEOP: FINE while B's fine mode is
    on, ROTATE ONLY and the pivot in force while A is held."""
    t = s.teleop or {}
    parts = ['TELEOP · QUEST']
    if t.get('fine') == 'on':
        parts.append('FINE')
    if t.get('position') == 'locked':
        pivot = t.get('pivot_mm')
        parts.append('ROTATE ONLY' if pivot in (None, '', '-') else f'ROTATE ONLY @ {pivot} mm')
    return ' · '.join(parts)


def teleop_prompt(s, st):
    """What the operator does next in TELEOP, or '' when no session runs."""
    if not teleop_live(s, st):
        return ''
    return TELEOP_PROMPTS.get(s.teleop.get('state'), s.teleop.get('state', ''))


def teleop_readout(s):
    """The TELEOP window's numbers from teleop_node's status, None where
    unknown: force_n (tared, filtered), the push cap in force now (cap_n,
    None when off or waiting for fine / A held) and as set (max_push_n), the
    force stop (stop_n, None when off), the lead (lead_mm, rot_lead_deg) and
    the headset input's age (input_ms). push_text says the cap in words."""
    t = s.teleop or {}

    def num(key):
        try:
            v = float(t.get(key, 'nan'))
        except (TypeError, ValueError):
            return None
        return v if math.isfinite(v) else None

    cap, max_push, stop, age = (num('push_cap_n'), num('max_push_n'), num('force_stop_n'),
                                num('input_age_s'))
    if max_push is None:
        text = 'push cap —'
    elif max_push <= 0.0:
        text = 'push cap off'
    elif cap:
        text = f'push cap {max_push:.0f} N in force'
    else:
        text = f'push cap {max_push:.0f} N in fine mode or A held - not in force now'
    return {'force_n': num('force_n'), 'cap_n': cap or None, 'max_push_n': max_push,
            'stop_n': stop or None, 'lead_mm': num('lead_mm'),
            'rot_lead_deg': num('rot_lead_deg'),
            'input_ms': None if age is None else age * 1000.0, 'push_text': text}


def lead_mm(s, st):
    """Spring lead: the node's while it tracks or teleoperates, else the GUI's
    own setpoint."""
    if tracking(s, st) or teleoping(s, st):
        src = s.track if tracking(s, st) else s.teleop
        try:
            v = float(src.get('lead_mm', 'nan'))
            return None if math.isnan(v) else v
        except ValueError:
            return None
    return s.setpoint_lead_mm


def force_n(s):
    return None if s.force is None else float(np.linalg.norm(s.force))


def gate_block(s, st):
    """None if the robot may move now, else (reason, fatal) - the Tk panel's
    robot_block. REFLEX is fatal whatever the gate toggle says."""
    if fresh(s, st) and s.robot_mode == MODE_REFLEX:
        return 'robot in REFLEX - run error recovery', True
    if s.user_paused:
        return 'paused by operator', False
    if not s.gate_on:
        return None
    if not fresh(s, st):
        return 'no robot state - is franka_ros2 up?', False
    if s.robot_mode == MODE_MOVE:
        return None
    return GATE_REASONS.get(s.robot_mode, f'robot mode {s.robot_mode}'), False


def under_load(s, st):
    """Why the arm is not in free space, or None. Presets switch only there."""
    f = force_n(s)
    if f is not None and f > st.preset_max_force_n:
        return (f'|F| ext {f:.1f} N > {st.preset_max_force_n:g} N - '
                'switch gains in free space')
    lead = lead_mm(s, st)
    if lead is not None and lead > st.preset_max_lead_mm:
        return (f'spring lead {lead:.1f} mm > {st.preset_max_lead_mm:g} mm - '
                'let the arm settle first')
    return None


def in_box(p, st, floor_m=None):
    """None if base-frame point p is inside the workspace box, else why."""
    x, y, z = p
    if not st.box_x[0] <= x <= st.box_x[1]:
        return f'x {x*1000:.0f} mm outside [{st.box_x[0]*1000:.0f}, {st.box_x[1]*1000:.0f}]'
    if not st.box_y[0] <= y <= st.box_y[1]:
        return f'y {y*1000:.0f} mm outside [{st.box_y[0]*1000:.0f}, {st.box_y[1]*1000:.0f}]'
    if z > st.box_z_max:
        return f'z {z*1000:.0f} mm above the box top {st.box_z_max*1000:.0f}'
    if floor_m is not None and z < floor_m:
        return f'z {z*1000:.0f} mm below the floor {floor_m*1000:.0f}'
    return None


# ---------------------------------------------------------------- enable

def _first(checks):
    for ok, why in checks:
        if not ok:
            return Enable(False, why)
    return Enable(True, '')


def enable(s, st):
    """{control: Enable} for every control. State-driven: what may be pressed
    now follows from the snapshot alone, never from the order of presses."""
    ctl = controller(s)
    imp_on, arm_on = ctl == 'impedance', ctl == 'arm'
    trk = tracking(s, st)
    tele = teleoping(s, st)
    rm = ROBOT_MODES.get(s.robot_mode, s.robot_mode)
    idle = (s.busy is None, f'waiting for {s.busy}')
    state = (fresh(s, st), 'no robot state - is the driver (terminal 1) up?')
    err = (not robot_error(s, st), 'robot error active - RECOVER first')
    move = (robot_move(s, st), f'robot is {rm}, not MOVE')
    arm = (arm_on, 'impedance holds the arm - RELEASE first' if imp_on
           else 'the controller manager does not answer' if ctl is None
           else f'{ARM} is not active')
    blk = gate_block(s, st)
    gate = (blk is None, f'gate: {blk[0]}' if blk else '')
    marker = (marker_fresh(s, st), s.marker_why or 'marker not visible or stale')
    # Predictions never drive committed motion (docs/tracking.md):
    # the filtered pose coasts through short gaps, so ALIGN also needs a raw
    # detection this fresh, as TRACK does in the node.
    raw = (s.raw_age is not None and s.raw_age <= st.raw_max_age_s,
           'no raw pose yet' if s.raw_age is None else
           f'no raw pose for {s.raw_age * 1000:.0f} ms - the pose is a prediction')
    en = {}

    align = [idle, state, err, (s.moveit_up, 'MoveIt is down'), arm, gate,
             (s.calib == 'loaded', f'no calibration ({s.calib})'), marker, raw]
    en['translate'] = _first(align)
    en['level'] = _first(align)
    en['inplane'] = _first(align + [(s.inplane_target is not None,
                                     'in-plane target is off')])
    en['auto_converge'] = _first(align + [(s.z_floor_set, 'no Z floor set')])
    for name, taught in s.poses.items():
        en[f'goto:{name}'] = _first([idle, state, err, (s.moveit_up, 'MoveIt is down'),
                                     arm, gate, (taught, f'"{name}" is not taught yet '
                                                 '- TEACH it in settings')])

    # The TELEOP window's joint +/-: position mode, as the saved poses.
    en['jog'] = _first([idle, state, err, (s.moveit_up, 'MoveIt is down'), arm, gate])

    stationary = s.dq_max is not None and s.dq_max <= st.stationary_rad_s
    en['preflight'] = _first([
        idle, state, err, (ctl is not None, 'the controller manager does not answer'),
        (not imp_on, 'impedance is active - RELEASE first'), arm, move,
        (stationary, 'the arm is moving' if s.dq_max is not None
         else 'no joint velocities yet')])

    rt = (s.rt_rate is not None and s.rt_rate >= st.rt_down,
          'RT link below {:.0f}%'.format(st.rt_down * 100))
    ladder = [idle, state, err, (s.preflight == 'done', 'run PRE-FLIGHT first'
                                 + (' (not known for this session)'
                                    if s.preflight == 'unknown' else '')),
              rt, move, (imp_loaded(s), f'{IMP} is not loaded - the panel reloads it '
                                        'within ~20 s of a driver restart'),
              (not trk, 'tracking - end TRACK first'),
              (not tele, 'TELEOP - end TELEOP first')]
    en['float'] = _first(ladder + [(not (imp_on and s.floating), 'already floating')])
    en['hold'] = _first(ladder + [(not holding(s),
                                   'already holding - hold HERE re-seeds')])

    torque = [idle, state, err, (imp_on, 'impedance controller is not active'),
              (s.floating is False, 'floating - press HOLD first'),
              (not trk, 'the tracking node owns the equilibrium'),
              (not tele, 'teleop_node owns the equilibrium - end TELEOP first'),
              # grip_node's own word, not only this panel's busy flag: a
              # panel restarted mid-GRIP must not start TRACK under it.
              (s.grip.get('state') != 'busy', 'grip_node is running a sequence')]
    en['setpoint_minus'] = _first(torque + [move])
    en['setpoint_plus'] = en['setpoint_minus']
    en['hold_here'] = _first(torque)

    if trk:
        en['track'] = Enable(True, '')          # the button is END TRACK now
    else:
        m = s.marker or {}
        e_mm, tilt = m.get('err_mm'), m.get('tilt_deg')
        # 'start without marker' skips every marker check: the node holds
        # until it sees one, then approaches at TRACK SPEED (or holds at its
        # lead cap under 'hold') - the same whether the marker was hidden at
        # START or wanders in later.
        seen = [] if s.track_blind else [
            marker,
            (e_mm is not None and e_mm <= st.track_entry_mm,
             f'marker error {e_mm or 0:.0f} mm > TRACK entry {st.track_entry_mm:g} mm'
             ' - ALIGN closer first'),
            (tilt is not None and tilt <= st.track_entry_deg,
             f'tilt {tilt or 0:.1f} deg > TRACK entry {st.track_entry_deg:g} deg'),
            # tracking_node never leads the arm by more than its cap; under
            # 'hold' (or 'stop') a goal beyond it waits (or ends) forever.
            (s.over_lead_policy == 'clamp' or (e_mm or 0) <= st.track_max_lead_mm,
             f'marker error {e_mm or 0:.0f} mm is beyond the tracking node\'s '
             f'{st.track_max_lead_mm:g} mm lead cap - with over lead \'{s.over_lead_policy}\' '
             'it would not move: ALIGN closer, or set over lead to clamp')]
        en['track'] = _first(torque + [
            move, (s.track_node_up, 'the tracking node is not running')] + seen)

    # TELEOP: entered only from HOLD (torque), never beside TRACK or GRIP,
    # and blockable twice: the site's lock and the operator's drawer switch.
    if tele:
        en['teleop'] = Enable(True, '')         # the button is END TELEOP now
    else:
        outside = in_box(s.tcp, st) if s.tcp is not None else None
        en['teleop'] = _first([
            (st.teleop_allowed, 'TELEOP is disabled for this cell (teleop_allowed in '
                                'config/settings.yaml)'),
            (s.teleop_enabled, 'TELEOP is blocked in the settings drawer')] + torque + [
            move, (s.teleop_node_up, 'teleop_node is not running - launch with teleop:=true'),
            (outside is None, f'the arm is outside the workspace box: {outside}')])

    # GRIP drives the equilibrium like TRACK does: never both.
    holding_cube = s.grip.get('holding') == 'true'
    grip_up = (s.grip_node_up, 'grip_node is not running - relaunch fr3_cell')
    en['grip'] = _first(torque + [move, grip_up, marker,
                                  (not holding_cube, 'already holding a cube - PLACE it first')])
    en['place'] = _first(torque + [move, grip_up,
                                   (holding_cube, 'not holding a cube - GRIP one first')])
    age = s.grip_target_age
    en['place_b'] = _first(torque + [move, grip_up,
                                     (holding_cube, 'not holding a cube - GRIP one first'),
                                     (age is not None, 'target B has not been seen - bring it '
                                                       'into the camera view once'),
                                     (age is None or age <= st.grip_target_max_age_s,
                                      f'target B was last seen {age or 0:.0f} s ago - bring it '
                                      'into view again')])

    # RELEASE stays pressable while the controller manager is silent: the Tk panel's
    # RELEASE always was, and a flaky poll must never strand the operator.
    en['release'] = _first([idle, (imp_on or ctl is None,
                                   'impedance controller is not active')])
    load = under_load(s, st)
    gains = [idle, (s.params_ok, 'controller parameters unavailable'),
             (not trk, 'the tracking node owns the gains until TRACK ends'),
             (not tele, 'teleop_node restores the gains at STOP - change them after TELEOP'),
             (load is None, load or '')]
    en['preset'] = _first(gains)
    en['apply_gains'] = _first(gains + [(s.gains_valid, 'a gain is out of range'),
                                        (s.gains_pending, 'nothing to apply')])
    en['speed'] = _first([(not (imp_on and trk),
                           'during TRACK the TRACK SPEED slider sets the limit'),
                          (not (imp_on and tele),
                           'during TELEOP its own slew is in force (teleop_setpoint_slew_mps)')])
    # Before TRACK it only stores the value; while tracking it writes live.
    en['track_speed'] = _first([(not trk or s.params_ok,
                                 'controller parameters unavailable')])
    # FAST is live-only: every START runs at TRACK SPEED (the START lunge).
    en['track_fast'] = _first([(trk, 'FAST works only while tracking - START always '
                                     'runs at TRACK SPEED'),
                               (s.params_ok, 'controller parameters unavailable')])
    en['recover'] = _first([idle, (s.recover_ready, 'error-recovery server not '
                                   'available - relaunch terminal 1'),
                            (robot_error(s, st), 'no robot error to recover from')])
    # The pose source changes only with nothing that reads it moving: the
    # switch resets the object filter and makes a raw gap.
    en['pose_source'] = _first([idle, (not trk, 'tracking - end TRACK first'),
                                (s.grip.get('state') != 'busy', 'grip_node is running a sequence'),
                                (not holding_cube, 'holding a cube - PLACE it first')])
    en['reload_calib'] = _first([idle])
    en['auto_floor'] = _first([idle, marker, (s.tcp is not None, 'no TCP pose')])
    en['teach'] = _first([idle, (s.tcp is not None, 'no TCP pose')])
    for name in ALWAYS:
        en[name] = Enable(True, '')
    return en


# ---------------------------------------------------------------- banner

def banner(s, st):
    """The one highest-priority fault, or READY with the mode.

    Order (spec): no robot state, MoveIt down, RT down, controller mismatch,
    reflex/error, [command failed], PRE-FLIGHT needed, gate blocked, vision.
    MoveIt counts only while position control is possible, RT only while
    the robot runs a control loop; a failed command stays until the next
    success or DISMISS (HMI rule: failures surface here, not only in the log).
    """
    ctl = controller(s)
    busy_pre = s.busy == 'preflight'      # PRE-FLIGHT idles the arm on purpose
    if not fresh(s, st):
        if (s.state_age is None or s.state_age > st.driver_down_s) and ctl is None:
            return Banner('driver_down', FAULT, 'NO ROBOT STATE - DRIVER DOWN',
                          'robot state stopped and the controller manager is gone '
                          '- relaunch terminal 1, then PRE-FLIGHT')
        return Banner('no_state', FAULT, 'NO ROBOT STATE',
                      'no robot state for {} - is franka_ros2 (terminal 1) up?'.format(
                          'ever' if s.state_age is None else f'{s.state_age:.1f} s'))
    if not s.moveit_up and ctl in ('arm', 'none', None):
        return Banner('moveit', WARN, 'MOVEIT DOWN',
                      'compute_cartesian_path / execute_trajectory unavailable - '
                      'position moves are blocked')
    if (s.robot_mode == MODE_MOVE and s.rt_rate is not None
            and s.rt_rate < st.rt_down):
        return Banner('rt', WARN, f'RT DEGRADED  {s.rt_rate*100:.1f}%',
                      'control success rate is low: a network/RT problem, not a '
                      'gain problem (fr3_cell/scripts/fr3_preflight.sh)')
    mismatch = None
    if ctl is None:
        mismatch = 'the controller manager does not answer'
    elif ctl == 'both':
        mismatch = 'both controllers report active'
    elif ctl == 'none' and not busy_pre:
        mismatch = 'no controller holds the arm'
    elif tracking(s, st) and ctl != 'impedance':
        mismatch = 'tracking is live but the impedance controller is not active'
    elif s.tracking and not track_live(s, st):
        mismatch = 'no status from tracking_node - is it still running? end TRACK'
    elif teleoping(s, st) and ctl != 'impedance':
        mismatch = 'TELEOP is live but the impedance controller is not active'
    elif s.teleoping and not teleop_live(s, st):
        mismatch = 'no status from teleop_node - is it still running? end TELEOP'
    elif s.torque_attempted and not imp_loaded(s):
        mismatch = f'{IMP} is not loaded - the panel reloads it within ~20 s of a driver restart'
    if mismatch:
        return Banner('controller', WARN, 'CONTROLLER MISMATCH', mismatch)
    if robot_error(s, st):
        names = ', '.join(s.errors) or 'reflex'
        return Banner('reflex', FAULT, 'ROBOT ERROR  -  REFLEX'
                      if s.robot_mode == MODE_REFLEX else 'ROBOT ERROR', names
                      + ('  -  press RECOVER' if s.recover_ready
                         else '  -  no recovery server: relaunch terminal 1'),
                      'recover' if s.recover_ready else None)
    if s.failure:
        cmd, msg = s.failure
        return Banner('failed', WARN, f'{cmd.upper()} FAILED', msg, 'dismiss')
    if s.preflight != 'done' and (ctl == 'impedance' or s.torque_attempted):
        return Banner('preflight', WARN, 'PRE-FLIGHT NEEDED',
                      'impedance is active without a PRE-FLIGHT this session - the '
                      'reflex thresholds are unknown: RELEASE, then PRE-FLIGHT'
                      if ctl == 'impedance' else
                      'torque mode needs PRE-FLIGHT: it sets the collision reflex '
                      'thresholds and zeroes the FCI payload')
    blk = gate_block(s, st)
    if blk is not None and not busy_pre:
        return Banner('gate', WARN, 'PAUSED' if s.user_paused else 'GATE BLOCKED',
                      blk[0] + ('  -  RESUME continues' if s.user_paused else ''))
    if s.robot_mode != MODE_MOVE and not busy_pre:
        return Banner('gate', WARN, 'ROBOT NOT IN MOVE',
                      f'robot is {ROBOT_MODES.get(s.robot_mode, s.robot_mode)}')
    # TELEOP needs no vision: the operator's hand drives the arm.
    vision_needed = (ctl == 'arm' or tracking(s, st)
                     or (holding(s) and not teleoping(s, st)))
    # depth_checked publishes nothing while GRIP holds the part: by design
    if vision_needed and not marker_fresh(s, st) and s.pose_check != 'HELD':
        src = f' ({s.pose_source})' if s.pose_source else ''
        why = s.marker_why or s.pose_check
        if s.marker_age is None:
            text = why or f'no object pose{src} yet - is the vision node running?'
            return Banner('vision', WARN, 'NO POSE', text)
        return Banner('vision', WARN, 'POSE STALE',
                      f'last object pose{src} {s.marker_age*1000:.0f} ms ago'
                      + (f' - {why}' if why else ''))
    fault = teleop_fault(s, st)
    if fault:
        hint = ('' if s.teleop.get('state', '').startswith('calibrate')
                else '  -  release the grip, then squeeze to drive again')
        return Banner('teleop', WARN, 'TELEOP HOLDING', fault + hint)
    tr = s.track if track_live(s, st) else {}
    if tr.get('state') == 'holding' and tr.get('reason'):
        hint = ('  -  ALIGN closer, or set over lead to clamp'
                # tracking_law.hpp lead_excess(): '... mm/deg from the arm (cap ...)'
                if 'from the arm (cap' in tr['reason'] and tr.get('policy') == 'hold'
                else '  -  the node follows again once clear')
        return Banner('track', WARN, 'TRACK HOLDING', tr['reason'] + hint)
    return Banner('ready', NORMAL, 'READY', ready_detail(s, st))


def ready_detail(s, st):
    ctl = controller(s)
    m = s.marker
    if ctl == 'arm':
        what = f'aligning ({s.busy})' if s.busy else 'arm controller'
        tail = (f'   |e| {m["err_mm"]:.1f} mm   tilt {m["tilt_deg"]:.2f} deg'
                if m else '')
        return f'POSITION: {what}{tail}' + ('   (stopped by operator)'
                                            if s.stopped else '')
    if ctl == 'impedance':
        if teleoping(s, st):
            lead = s.teleop.get('lead_mm', '')
            tail = (f'   lead {lead} mm' if s.teleop.get('state') == 'engaged' and lead
                    else '')
            return f'TORQUE: TELEOP   {teleop_prompt(s, st) or "waiting for teleop_node"}{tail}'
        if tracking(s, st):
            t = s.track

            def v(k):
                x = t.get(k, '')
                return '—' if x in ('', 'nan', '-nan') else x
            return (f'TORQUE: tracking   error {v("pos_err_mm")} mm / {v("rot_err_deg")} deg'
                    f'   lead {v("lead_mm")} mm   over lead: {v("policy")}')
        return 'TORQUE: impedance, ' + ('floating' if s.floating else 'holding')
    return 'no controller active'


# ---------------------------------------------------------------- next step

def next_step(s, st, en):
    """The one control drawn blue: the next mandatory step, or None.

    Align is optional, so it is never blue; the nominal path is
    PRE-FLIGHT -> HOLD -> TRACK, with RECOVER or RELEASE first when the
    state demands it."""
    if not fresh(s, st) or s.busy:
        return None
    if robot_error(s, st):
        return 'recover' if en['recover'].ok else None
    ctl = controller(s)
    if ctl == 'impedance' and s.preflight != 'done':
        return 'release' if en['release'].ok else None
    if ctl == 'arm':
        if s.preflight != 'done':
            return 'preflight' if en['preflight'].ok else None
        return 'hold' if en['hold'].ok else None
    if ctl == 'impedance' and not tracking(s, st):
        if s.floating:
            return 'hold' if en['hold'].ok else None
        return 'track' if en['track'].ok else None
    return None


# ---------------------------------------------------------------- chips

def chips(s, st):
    """FRANKA | MOVEIT | RT | CONTROLLER | PRE-FLIGHT | VISION | GATE - the
    same seven, in the same place, whatever the mode."""
    ctl = controller(s)
    if s.state_age is None:
        franka = Chip('FRANKA', 'no state', FAULT)
    elif not fresh(s, st):
        franka = Chip('FRANKA', f'stale {s.state_age:.1f} s', FAULT)
    else:
        name = CHIP_MODES.get(s.robot_mode, str(s.robot_mode))
        lvl = (NORMAL if s.robot_mode == MODE_MOVE else
               FAULT if s.robot_mode in (MODE_OTHER, MODE_REFLEX) else WARN)
        franka = Chip('FRANKA', name + (' +err' if s.errors else ''),
                      FAULT if s.errors else lvl)
    moveit = Chip('MOVEIT', 'ready' if s.moveit_up else 'down',
                  NORMAL if s.moveit_up else WARN)
    if robot_move(s, st) and s.rt_rate is not None:
        r = s.rt_rate
        rt = Chip('RT', f'{r*100:.1f}%', NORMAL if r >= st.rt_ok
                  else WARN if r >= st.rt_down else FAULT)
    else:
        rt = Chip('RT', '--', NORMAL)
    if ctl is None:
        con = Chip('CONTROLLER', 'no answer', WARN)
    elif ctl == 'both':
        con = Chip('CONTROLLER', 'both active', FAULT)
    elif ctl == 'none':
        con = Chip('CONTROLLER', 'none (PRE-FLIGHT)' if s.busy == 'preflight'
                   else 'none active', NORMAL if s.busy == 'preflight' else WARN)
    elif ctl == 'arm':
        con = Chip('CONTROLLER', ARM, NORMAL)
    else:
        sub = ('tracking' if tracking(s, st) else 'teleop' if teleoping(s, st)
               else 'float' if s.floating
               else 'hold' if s.floating is False else '?')
        con = Chip('CONTROLLER', f'impedance · {sub}', NORMAL)
    relevant = ctl == 'impedance' or s.torque_attempted
    pre = Chip('PRE-FLIGHT', s.preflight,
               NORMAL if s.preflight == 'done' or not relevant else WARN)
    src = f' · {SOURCE_LABELS.get(s.pose_source, s.pose_source.upper())}' if s.pose_source else ''
    if s.pose_source == 'depth_checked':
        if s.veto_pct is not None:
            src += f' · veto {s.veto_pct:.0f}%'
    elif s.depth_agree:
        src += f' · depth Δ{s.depth_agree[0]:.1f} mm {s.depth_agree[1]:.1f}°'
    elif s.depth_agree is False:
        src += ' · depth —'
    if not s.camera_on and s.marker_age is None:
        vis = Chip('VISION', 'off', NORMAL)
    elif s.marker_age is None:
        vis = Chip('VISION', f'no pose{src}', WARN)
    elif marker_fresh(s, st):
        vetoing = (s.pose_source == 'depth_checked' and s.veto_pct is not None
                   and s.veto_pct >= st.veto_warn_pct)
        vis = Chip('VISION', f'{s.marker_age*1000:.0f} ms{src}', WARN if vetoing else NORMAL)
    else:
        vis = Chip('VISION', f'stale {s.marker_age*1000:.0f} ms{src}', WARN)
    blk = gate_block(s, st)
    if blk is not None and blk[1]:
        gate = Chip('GATE', 'reflex', FAULT)
    elif s.user_paused:
        gate = Chip('GATE', 'paused', WARN)
    elif not s.gate_on:
        gate = Chip('GATE', 'off', WARN)
    elif blk is None:
        gate = Chip('GATE', 'open', NORMAL)
    else:
        gate = Chip('GATE', 'blocked', WARN)
    return [franka, moveit, rt, con, pre, vis, gate]


# ---------------------------------------------------------------- sliders

def clamp_pct(pct):
    return max(1.0, min(100.0, float(pct)))


def speed_position(pct, st):
    """Slider % -> MoveIt scaling for the NEXT planned move. the Tk panel's retiming
    stretches time by 1/v, so velocity scales by v and acceleration by v^2."""
    v = clamp_pct(pct) / 100.0 * st.position_ceiling_pct / 100.0
    return {'velocity_scale': v, 'accel_scale': v * v, 'slowdown': 1.0 / v}


def speed_torque(pct, st, track=False):
    """Slider % -> the controller's equilibrium slew caps (m/s, rad/s). TRACK
    SPEED (track) reaches further than MOTION SPEED."""
    f = clamp_pct(pct) / 100.0
    mps = st.track_slew_max_mps if track else st.slew_max_mps
    return {'setpoint_slew_mps': max(0.001, f * mps),
            'setpoint_slew_rps': max(0.001, f * st.slew_max_rps)}


def speed_needs_confirm(pct, st):
    return clamp_pct(pct) > st.speed_confirm_pct


def speed_text(pct, m, st):
    """The physical value under the slider."""
    if m == 'TORQUE':
        t = speed_torque(pct, st)
        return (f'{t["setpoint_slew_mps"]*1000:.0f} mm/s   '
                f'{math.degrees(t["setpoint_slew_rps"]):.1f} deg/s  equilibrium slew')
    p = speed_position(pct, st)
    return (f'next move: velocity x{p["velocity_scale"]:.3f}   '
            f'accel x{p["accel_scale"]:.4f}')


# ---------------------------------------------------------------- gains

GAIN_KEYS = ('k_xy', 'k_z', 'k_rp', 'k_yaw', 'zeta')


def validate_presets(presets, limits, zeta_max=1.0):
    """Problems with a preset list, [] when usable. Ordered soft -> stiff:
    every gain must move one way only across the stops."""
    problems = []
    if len(presets) < 2:
        problems.append('need at least two presets')
    names = [p.get('name') for p in presets]
    if len(set(names)) != len(names) or not all(names):
        problems.append('preset names must be present and unique')
    for p in presets:
        for k in GAIN_KEYS:
            v = p.get(k)
            lo, hi = limits[k]
            if not isinstance(v, (int, float)) or not lo <= v <= hi:
                problems.append(f'{p.get("name")}: {k}={v} outside [{lo:g}, {hi:g}]')
        if isinstance(p.get('zeta'), (int, float)) and p['zeta'] > zeta_max:
            problems.append(f'{p.get("name")}: zeta above {zeta_max:g} '
                            '(controller README: do not raise it above 1.0)')
    if problems:
        return problems
    for k in GAIN_KEYS:
        d = np.diff([float(p[k]) for p in presets])
        if (d > 0).any() and (d < 0).any():
            problems.append(f'{k} is not monotonic across the stops')
    return problems


def preset_index(values, presets, tol=1e-9):
    """Index of the preset equal to values, or None ('Custom')."""
    for i, p in enumerate(presets):
        if all(abs(float(values[k]) - float(p[k])) <= tol for k in GAIN_KEYS):
            return i
    return None


def gain_problem(values, limits):
    for k in GAIN_KEYS:
        v = values.get(k)
        lo, hi = limits[k]
        if v is None or not math.isfinite(v) or not lo <= v <= hi:
            return f'{k} must be within [{lo:g}, {hi:g}]'
    return None


# ---------------------------------------------------------------- vision

def marker_errors(p, R, target_m, inplane_target, pos_tol_m, st):
    """the Tk panel's ALIGN readout, from a camera-frame marker measurement."""
    mz = R[:, 2]
    tilt = float(np.degrees(np.arccos(np.clip(abs(mz @ np.array([0, 0, 1.0])), -1, 1))))
    err = p - np.array([0.0, 0.0, target_m])
    en = float(np.linalg.norm(err))
    ip = float(np.degrees(np.arctan2(R[1, 0], R[0, 0])))
    ip_err = (0.0 if inplane_target is None
              else abs((ip - inplane_target + 180.0) % 360.0 - 180.0))
    return {'dist_mm': float(p[2] * 1000), 'lat_mm': float(np.hypot(p[0], p[1]) * 1000),
            'tilt_deg': tilt, 'ip_deg': ip, 'ip_err_deg': ip_err,
            'err_mm': en * 1000, 'err_xyz_mm': (err * 1000).tolist(),
            'ok': en <= pos_tol_m and tilt <= st.rot_tol_deg
            and ip_err <= st.inplane_tol_deg}


def vision_event(s, st):
    """Why the camera view should enlarge by itself, or None. Not a lost
    marker: the banner already says so, and TRACK may now run without one."""
    if s.camera_on and s.image_age is not None and s.image_age > st.image_stale_s:
        return f'camera frames stale ({s.image_age:.1f} s)'
    if s.jump_mm > st.pose_jump_mm:
        return f'marker pose jumped {s.jump_mm:.0f} mm between frames'
    return None


def marker_loss_action(policy, is_tracking, marker_age, loss_ms):
    """'stop' | 'release' | None. 'hold' is the tracking node's own
    behaviour, so it never needs the GUI (TODO C2 moves the rest there)."""
    if policy == 'hold' or not is_tracking:
        return None
    if marker_age is None or marker_age * 1000.0 > loss_ms:
        return policy
    return None


def joint_nearest_limit(q, limits):
    """(joint number, degrees to its nearer limit) for the joint with the
    least room, or None. Room in degrees is what teleop's and TRACK's
    joint-limit guard acts on; a share of each joint's range named the
    wrong joint when ranges differ."""
    if not q or not limits:
        return None
    nearest = None
    for i, (qi, (lo, hi)) in enumerate(zip(q, limits)):
        if hi <= lo:
            continue
        room = math.degrees(min(qi - lo, hi - qi))
        if nearest is None or room < nearest[1]:
            nearest = (i + 1, room)
    return nearest


def joint_table(q, limits):
    """Each joint as (degrees, lower limit, upper limit) in degrees, the
    limits None where unknown; None without positions."""
    if not q:
        return None
    limits = list(limits or [])
    rows = []
    for i, qi in enumerate(q):
        lo, hi = limits[i] if i < len(limits) else (None, None)
        rows.append((math.degrees(qi), None if lo is None else math.degrees(lo),
                     None if hi is None else math.degrees(hi)))
    return tuple(rows)


# One joint's +/- in the TELEOP window: a position-mode step through the arm
# controller (actions.jog_joint), never under impedance.
JOG_STEP_DEG = 2.0           # per press
JOG_MARGIN_DEG = 5.0         # no step ends closer than this to a limit, unless it backs out
JOG_RATE_RPS = 0.5           # at 100 % motion speed; the slider's position ceiling applies
JOG_MIN_S = 0.5              # the shortest step: a smooth start and stop


def jog_goal(q, index, delta_rad, limits):
    """(goal joints, None) with joint `index` (0-based) moved by delta_rad,
    or (None, why not): it must end JOG_MARGIN_DEG inside its limits, unless
    it is already closer and the step takes it further from the limit."""
    if not q or not 0 <= index < len(q) or q[index] is None:
        return None, 'no joint positions yet'
    if not limits or index >= len(limits) or limits[index] is None:
        return None, 'its limits are unknown'
    lo, hi = limits[index]
    m = math.radians(JOG_MARGIN_DEG)
    goal = list(q)
    goal[index] = q[index] + delta_rad
    if not lo + m <= goal[index] <= hi - m:
        if min(goal[index] - lo, hi - goal[index]) <= min(q[index] - lo, hi - q[index]):
            return None, (f'would end {math.degrees(min(goal[index] - lo, hi - goal[index])):.1f}'
                          f' deg from its limit (the margin is {JOG_MARGIN_DEG:g})')
    return goal, None


def jog_seconds(delta_rad, velocity_scale):
    """How long one step takes at the motion speed slider's velocity scale."""
    return max(JOG_MIN_S, abs(delta_rad) / (JOG_RATE_RPS * max(velocity_scale, 1e-3)))


def teleop_force_params(mode, push_n, stop_on, stop_n):
    """The drawer's TELEOP force settings as teleop_node's parameters. Any
    mode but 'off' and 'fine + A held' caps always: an unknown one errs
    toward the cap."""
    return {'teleop_max_push_n': 0.0 if mode == 'off' else float(push_n),
            'teleop_push_fine_only': mode == 'fine + A held',
            'teleop_force_stop_n': float(stop_n) if stop_on else 0.0}


def teleop_force_text(values):
    """teleop_force_params' values, said: 'push cap 15 N always, force stop off'."""
    n = values['teleop_max_push_n']
    when = 'in fine mode or A held' if values['teleop_push_fine_only'] else 'always'
    cap = 'push cap off' if n <= 0.0 else f'push cap {n:.0f} N {when}'
    stop = values['teleop_force_stop_n']
    return cap + ', force stop ' + (f'{stop:.0f} N' if stop > 0.0 else 'off')
