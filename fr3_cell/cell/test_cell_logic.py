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

"""The panel decisions: enable logic, banner priority, next step, chips and the
slider/preset maps. Pure functions of a Snap - no ROS, robot or display."""

import dataclasses
import math
import pathlib

import pytest
import yaml

import logic as L

HERE = pathlib.Path(__file__).resolve().parent
ST = L.load_settings(HERE / 'config' / 'settings.yaml')
LIMITS = {'k_xy': (0.0, 3000.0), 'k_z': (0.0, 3000.0), 'k_rp': (0.0, 300.0),
          'k_yaw': (0.0, 300.0), 'zeta': (0.1, 2.0)}
GOOD_MARKER = {'dist_mm': 101.0, 'lat_mm': 0.8, 'tilt_deg': 0.3, 'ip_deg': 90.1,
               'ip_err_deg': 0.1, 'err_mm': 1.2, 'err_xyz_mm': [0.5, 0.6, 1.0],
               'ok': True}


def position(**kw):
    """A healthy cell on the arm controller, marker in view, nothing wrong."""
    s = L.Snap(state_age=0.02, robot_mode=L.MODE_MOVE, rt_rate=0.999,
               tcp=(0.45, 0.0, 0.30), force=(0.5, 0.2, -1.0), dq_max=0.001,
               controllers={L.ARM: 'active', L.IMP: 'inactive'}, floating=False,
               params_ok=True, moveit_up=True, recover_ready=True,
               marker_age=0.05, marker=dict(GOOD_MARKER), image_age=0.2,
               raw_age=0.05, pose_source='marker',
               calib='loaded', track_age=0.1, track={'state': 'idle'},
               track_node_up=True, inplane_target=90.0,
               poses={'home': True, 'pre_align': False})
    return dataclasses.replace(s, **kw)


def torque(**kw):
    """Impedance active and holding, PRE-FLIGHT done this session."""
    base = dict(controllers={L.ARM: 'inactive', L.IMP: 'active'},
                floating=False, preflight='done', setpoint_lead_mm=0.0)
    base.update(kw)
    return position(**base)


def tracking(**kw):
    base = dict(tracking=True, track={'state': 'tracking', 'lead_mm': '1.2',
                                      'pos_err_mm': '2.0', 'rot_err_deg': '0.3',
                                      'policy': 'hold'})
    base.update(kw)
    return torque(**base)


# ---------------------------------------------------------------- required

def test_no_robot_state_and_no_marker_blames_the_robot_state():
    """Spec case 1: the Tk panel's ALIGN said NO MARKER while there was no robot state
    at all; the root cause must win."""
    s = position(state_age=None, robot_mode=None, marker_age=None, marker=None,
                 controllers=None)
    b = L.banner(s, ST)
    assert b.key == 'driver_down' and b.level == L.FAULT
    s = dataclasses.replace(s, controllers={L.ARM: 'active'}, state_age=0.8)
    assert L.banner(s, ST).key == 'no_state'


def test_torque_mode_with_stale_marker():
    """Spec case 2: holding on impedance, the marker goes stale."""
    s = torque(marker_age=0.9, marker=None)
    b = L.banner(s, ST)
    assert b.key == 'vision' and b.title == 'POSE STALE' and b.level == L.WARN
    en = L.enable(s, ST)
    assert not en['track'].ok and 'marker' in en['track'].why
    assert en['hold_here'].ok and en['release'].ok        # still in control
    # while tracking: the same banner, and END TRACK stays pressable
    s = tracking(marker_age=0.9, marker=None)
    assert L.banner(s, ST).key == 'vision'
    assert L.enable(s, ST)['track'].ok


def test_track_entry_refused_above_the_threshold():
    """Spec case 3: align is optional, so TRACK may be asked for far away."""
    far = dict(GOOD_MARKER, err_mm=ST.track_entry_mm + 12.0, ok=False)
    en = L.enable(torque(marker=far), ST)
    assert not en['track'].ok and 'TRACK entry' in en['track'].why
    tilted = dict(GOOD_MARKER, tilt_deg=ST.track_entry_deg + 1.0)
    assert 'tilt' in L.enable(torque(marker=tilted), ST)['track'].why
    assert L.enable(torque(), ST)['track'].ok


def test_preset_change_blocked_under_load():
    """Spec case 4: presets switch only in free space."""
    en = L.enable(torque(force=(0.0, 0.0, ST.preset_max_force_n + 3.0)), ST)
    assert not en['preset'].ok and '|F| ext' in en['preset'].why
    assert not en['apply_gains'].ok
    en = L.enable(torque(setpoint_lead_mm=ST.preset_max_lead_mm + 1.0), ST)
    assert not en['preset'].ok and 'spring lead' in en['preset'].why
    assert L.enable(torque(), ST)['preset'].ok


# ---------------------------------------------------------------- banner order

@pytest.mark.parametrize('snap, key', [
    (position(moveit_up=False, rt_rate=0.5), 'moveit'),
    (position(rt_rate=0.90, controllers=None), 'rt'),
    (position(controllers=None, robot_mode=L.MODE_REFLEX), 'controller'),
    (position(robot_mode=L.MODE_REFLEX, failure=('translate', 'x')), 'reflex'),
    (position(failure=('translate', 'boom'), torque_attempted=True), 'failed'),
    (position(torque_attempted=True, user_paused=True), 'preflight'),
    (position(user_paused=True, marker_age=None, marker=None), 'gate'),
    (position(marker_age=None, marker=None), 'vision'),
    (position(), 'ready'),
])
def test_banner_priority(snap, key):
    assert L.banner(snap, ST).key == key


def test_moveit_down_is_no_fault_while_torque_holds():
    s = torque(moveit_up=False)
    assert L.banner(s, ST).key == 'ready'
    assert L.chips(s, ST)[1].level == L.WARN        # still visible in the bar


def test_impedance_without_preflight_is_flagged():
    s = torque(preflight='unknown')
    b = L.banner(s, ST)
    assert b.key == 'preflight' and 'RELEASE' in b.detail
    assert L.next_step(s, ST, L.enable(s, ST)) == 'release'


def test_reflex_offers_recover_only_with_a_server():
    s = position(robot_mode=L.MODE_REFLEX, errors=('cartesian_reflex',))
    b = L.banner(s, ST)
    assert b.key == 'reflex' and b.action == 'recover' and 'cartesian_reflex' in b.detail
    assert L.next_step(s, ST, L.enable(s, ST)) == 'recover'
    s = dataclasses.replace(s, recover_ready=False)
    assert L.banner(s, ST).action is None and 'relaunch' in L.banner(s, ST).detail


def test_preflight_idling_the_arm_is_not_a_mismatch():
    s = position(controllers={L.ARM: 'inactive', L.IMP: 'inactive'},
                 robot_mode=L.MODE_IDLE, busy='preflight')
    assert L.banner(s, ST).key == 'ready'
    s = dataclasses.replace(s, busy=None)
    assert L.banner(s, ST).key == 'controller'


def test_tracking_node_silent_while_tracking_is_a_mismatch():
    s = tracking(track_age=5.0)
    assert L.banner(s, ST).key == 'controller'


# ---------------------------------------------------------------- enable

def test_stop_controls_are_always_enabled():
    for s in (L.Snap(), position(busy='auto_converge'), tracking(busy='x')):
        en = L.enable(s, ST)
        assert all(en[c].ok for c in ('stop_now', 'pause', 'stop_after'))


def test_every_control_has_an_answer_and_disabled_ones_say_why():
    for s in (L.Snap(), position(), torque(), tracking(), position(busy='x')):
        en = L.enable(s, ST)
        for name in L.POSITION_CONTROLS + L.TORQUE_CONTROLS + L.ALWAYS:
            assert name in en
            assert en[name].ok or en[name].why, name


def test_align_needs_state_moveit_arm_gate_marker():
    assert L.enable(position(), ST)['translate'].ok
    for kw, word in ((dict(state_age=None), 'robot state'),
                     (dict(moveit_up=False), 'MoveIt'),
                     (dict(controllers={L.ARM: 'inactive', L.IMP: 'active'}), 'RELEASE'),
                     (dict(robot_mode=L.MODE_USER_STOPPED), 'gate'),
                     (dict(calib='waiting'), 'calibration'),
                     (dict(marker=None), 'marker')):
        en = L.enable(position(**kw), ST)['translate']
        assert not en.ok and word in en.why, (kw, en)


def test_auto_converge_also_needs_the_floor():
    en = L.enable(position(z_floor_set=False), ST)
    assert en['translate'].ok and not en['auto_converge'].ok


def test_preflight_needs_the_arm_stationary():
    assert L.enable(position(), ST)['preflight'].ok
    en = L.enable(position(dq_max=0.3), ST)['preflight']
    assert not en.ok and 'moving' in en.why
    assert not L.enable(torque(), ST)['preflight'].ok


def test_float_hold_need_preflight_and_rt():
    assert not L.enable(position(), ST)['hold'].ok          # preflight unknown
    s = position(preflight='done')
    assert L.enable(s, ST)['hold'].ok and L.enable(s, ST)['float'].ok
    en = L.enable(position(preflight='done', rt_rate=0.9), ST)['hold']
    assert not en.ok and 'RT' in en.why
    assert not L.enable(torque(), ST)['hold'].ok             # already holding
    assert L.enable(torque(floating=True), ST)['hold'].ok


def test_setpoints_need_impedance_holding_and_no_tracking():
    assert L.enable(torque(), ST)['setpoint_plus'].ok
    assert not L.enable(position(preflight='done'), ST)['setpoint_plus'].ok
    assert not L.enable(torque(floating=True), ST)['hold_here'].ok
    assert not L.enable(tracking(), ST)['setpoint_minus'].ok


def test_release_needs_impedance_or_an_unknown_controller():
    assert not L.enable(position(), ST)['release'].ok
    assert L.enable(torque(), ST)['release'].ok
    assert L.enable(torque(controllers=None), ST)['release'].ok


def test_busy_greys_everything_but_the_stops():
    en = L.enable(torque(busy='hold_on'), ST)
    assert not en['release'].ok and en['release'].why == 'waiting for hold_on'
    assert en['stop_now'].ok


def test_gains_locked_while_tracking():
    en = L.enable(tracking(), ST)
    assert not en['preset'].ok and 'tracking' in en['preset'].why
    assert not en['speed'].ok


def test_track_speed_stays_live_while_tracking():
    en = L.enable(tracking(), ST)
    assert en['track_speed'].ok and not en['speed'].ok
    assert 'TRACK SPEED' in en['speed'].why
    en = L.enable(tracking(params_ok=False), ST)
    assert not en['track_speed'].ok
    assert L.enable(position(), ST)['track_speed'].ok     # stored for the next START


def test_saved_pose_needs_teaching():
    en = L.enable(position(), ST)
    assert en['goto:home'].ok and not en['goto:pre_align'].ok


# ---------------------------------------------------------------- next step

def test_exactly_one_next_step_along_the_nominal_path():
    def nxt(s):
        return L.next_step(s, ST, L.enable(s, ST))
    assert nxt(position()) == 'preflight'
    assert nxt(position(preflight='done')) == 'hold'
    assert nxt(torque(floating=True)) == 'hold'
    assert nxt(torque()) == 'track'
    assert nxt(tracking()) is None
    assert nxt(position(busy='preflight')) is None


# ---------------------------------------------------------------- chips

def test_status_bar_is_the_same_seven_everywhere():
    for s in (L.Snap(), position(), torque(), tracking()):
        assert [c.label for c in L.chips(s, ST)] == [
            'FRANKA', 'MOVEIT', 'RT', 'CONTROLLER', 'PRE-FLIGHT', 'VISION', 'GATE']


def test_chips_quiet_when_healthy():
    """ISA-101: nothing is coloured while all is well."""
    assert all(c.level == L.NORMAL for c in L.chips(position(), ST))


# ---------------------------------------------------------------- sliders

def test_speed_maps():
    p = L.speed_position(100, ST)
    assert p['velocity_scale'] == pytest.approx(ST.position_ceiling_pct / 100)
    assert p['accel_scale'] == pytest.approx(p['velocity_scale'] ** 2)
    # the Tk panel's 5 % default
    assert L.speed_position(12.5, ST)['slowdown'] == pytest.approx(20.0)
    t = L.speed_torque(20, ST)
    assert t['setpoint_slew_mps'] == pytest.approx(0.05)
    assert L.speed_torque(100, ST)['setpoint_slew_rps'] == pytest.approx(ST.slew_max_rps)
    assert L.speed_torque(100, ST)['setpoint_slew_mps'] == pytest.approx(0.25)   # MOTION SPEED
    assert L.speed_torque(100, ST, True)['setpoint_slew_mps'] == pytest.approx(0.30)   # TRACK
    assert L.speed_torque(ST.track_fast_pct, ST, True)['setpoint_slew_mps'] == \
        pytest.approx(0.10, abs=1e-3)                                     # FAST stays 100 mm/s
    assert L.speed_torque(0, ST)['setpoint_slew_mps'] >= 0.001
    assert not L.speed_needs_confirm(ST.speed_default_pct, ST)
    assert L.speed_needs_confirm(ST.speed_confirm_pct + 1, ST)


def test_shipped_presets_are_valid_and_contain_commission():
    doc = yaml.safe_load((HERE / 'config' / 'gain_presets.yaml').read_text())
    presets = doc['presets']
    assert L.validate_presets(presets, LIMITS) == []
    com = {'k_xy': 300.0, 'k_z': 800.0, 'k_rp': 20.0, 'k_yaw': 30.0, 'zeta': 1.0}
    i = L.preset_index(com, presets)
    assert i is not None and presets[i]['placeholder'] is False
    assert [p['name'] for p in presets if not p['placeholder']] == ['commission', 'firm', 'stiff']


def test_non_monotonic_presets_are_refused():
    p = [dict(name='a', k_xy=100, k_z=500, k_rp=5, k_yaw=10, zeta=1.0),
         dict(name='b', k_xy=300, k_z=400, k_rp=10, k_yaw=20, zeta=1.0),
         dict(name='c', k_xy=600, k_z=900, k_rp=20, k_yaw=30, zeta=1.0)]
    assert any('k_z' in x for x in L.validate_presets(p, LIMITS))
    p[1]['k_z'] = 700
    assert L.validate_presets(p, LIMITS) == []
    p[2]['zeta'] = 1.5
    assert any('zeta' in x for x in L.validate_presets(p, LIMITS))


def test_custom_values_have_no_preset():
    doc = yaml.safe_load((HERE / 'config' / 'gain_presets.yaml').read_text())
    v = {'k_xy': 151.0, 'k_z': 800.0, 'k_rp': 10.0, 'k_yaw': 20.0, 'zeta': 1.0}
    assert L.preset_index(v, doc['presets']) is None


# ---------------------------------------------------------------- vision etc.

def test_marker_loss_policy():
    assert L.marker_loss_action('hold', True, None, 500) is None
    assert L.marker_loss_action('stop', False, None, 500) is None
    assert L.marker_loss_action('stop', True, 0.3, 500) is None
    assert L.marker_loss_action('stop', True, 0.6, 500) == 'stop'
    assert L.marker_loss_action('release', True, None, 500) == 'release'


def test_vision_events():
    assert L.vision_event(position(), ST) is None
    assert L.vision_event(position(marker_age=2.0), ST) is None     # the banner says it
    assert 'stale' in L.vision_event(position(image_age=9.0), ST)
    assert 'jumped' in L.vision_event(position(jump_mm=ST.pose_jump_mm + 5), ST)


def test_joint_nearest_limit_names_the_joint_with_least_room():
    limits = [(-2.0, 2.0), (-1.0, 1.0)]
    j, room = L.joint_nearest_limit([0.5, 0.95], limits)
    assert j == 2 and room == pytest.approx(math.degrees(0.05))
    assert L.joint_nearest_limit(None, limits) is None


def test_joint_nearest_limit_is_room_not_share_of_range():
    """The arm on 2026-12-03 at 60 s: % from centre named J5 (71 %) while
    J4 had the least room (31.6 deg). Room is what the joint guard acts on."""
    lo = [-2.7437, -1.7837, -2.9007, -3.0421, -2.8065, 0.5445, -3.0159]
    hi = [2.7437, 1.7837, 2.9007, -0.1518, 2.8065, 4.5169, 3.0159]
    q = [0.0, -0.5, 0.0, -2.4907, math.radians(-114.2), 2.6, math.radians(2.9)]
    j, room = L.joint_nearest_limit(q, list(zip(lo, hi)))
    assert j == 4 and room == pytest.approx(math.degrees(-2.4907 + 3.0421))


def test_workspace_box():
    assert L.in_box((0.45, 0.0, 0.3), ST, 0.1) is None
    assert 'x' in L.in_box((0.95, 0.0, 0.3), ST)
    assert 'floor' in L.in_box((0.45, 0.0, 0.05), ST, 0.1)


def test_settings_reject_unknown_keys(tmp_path):
    f = tmp_path / 's.yaml'
    f.write_text('no_such_threshold: 1\n')
    with pytest.raises(ValueError):
        L.load_settings(f)


def test_track_refused_beyond_the_nodes_lead_cap_unless_clamp():
    """2026-09-24: entry raised to 90 mm, TRACK started 85 mm out, and the
    node held forever ('equilibrium would sit 85 mm from the arm, cap 60')."""
    st = dataclasses.replace(ST, track_entry_mm=90.0)
    far = dict(GOOD_MARKER, err_mm=85.0, ok=False)
    en = L.enable(torque(marker=far, over_lead_policy='hold'), st)['track']
    assert not en.ok and 'lead cap' in en.why and 'clamp' in en.why
    assert not L.enable(torque(marker=far, over_lead_policy='stop'), st)['track'].ok
    assert L.enable(torque(marker=far, over_lead_policy='clamp'), st)['track'].ok
    near = dict(GOOD_MARKER, err_mm=ST.track_max_lead_mm - 1)
    assert L.enable(torque(marker=near, over_lead_policy='hold'), st)['track'].ok


def test_track_holding_on_the_lead_cap_says_how_out():
    s = tracking(track={'state': 'holding', 'policy': 'hold',
                        'reason': 'the equilibrium would sit 85 mm from the arm (cap 60 mm)'})
    b = L.banner(s, ST)
    assert b.key == 'track' and 'clamp' in b.detail
    turn = tracking(track={'state': 'holding', 'policy': 'hold',
                           'reason': 'the equilibrium would sit 16.2 deg from the arm '
                                     '(cap 14.9 deg)'})
    assert 'clamp' in L.banner(turn, ST).detail
    stale = tracking(track={'state': 'holding', 'policy': 'hold',
                            'reason': 'Marker pose stale on /x - holding where the arm is.'})
    assert 'clamp' not in L.banner(stale, ST).detail


def test_fast_only_while_tracking():
    """FAST never applies at START: the 100 mm/s profile lunged 49 mm there."""
    en = L.enable(torque(), ST)['track_fast']
    assert not en.ok and 'only while tracking' in en.why
    assert L.enable(tracking(), ST)['track_fast'].ok
    assert not L.enable(tracking(params_ok=False), ST)['track_fast'].ok


def test_start_without_marker_skips_every_marker_check():
    blind = dict(marker=None, marker_age=None)
    en = L.enable(torque(**blind), ST)['track']
    assert not en.ok
    assert L.enable(torque(track_blind=True, **blind), ST)['track'].ok
    far = dict(GOOD_MARKER, err_mm=150.0)               # entry and lead cap skipped too
    assert L.enable(torque(marker=far, track_blind=True), ST)['track'].ok
    # the rest of the TRACK gate still applies
    assert not L.enable(torque(track_blind=True, floating=True, **blind), ST)['track'].ok


def test_grip_needs_the_hold_the_node_and_the_marker_and_never_runs_with_track():
    up = dict(grip_node_up=True)
    assert L.enable(torque(**up), ST)['grip'].ok
    assert 'grip_node' in L.enable(torque(), ST)['grip'].why
    assert not L.enable(torque(marker=None, marker_age=None, **up), ST)['grip'].ok
    assert not L.enable(tracking(**up), ST)['grip'].ok            # both drive the equilibrium
    assert not L.enable(torque(floating=True, **up), ST)['grip'].ok
    held = dict(grip={'holding': 'true'}, **up)
    assert 'PLACE it first' in L.enable(torque(**held), ST)['grip'].why
    assert L.enable(torque(**held), ST)['place'].ok
    assert 'not holding' in L.enable(torque(**up), ST)['place'].why


def test_place_at_b_needs_a_held_cube_and_a_recent_sighting_of_b():
    held = dict(grip_node_up=True, grip={'holding': 'true'})
    assert L.enable(torque(grip_target_age=12.0, **held), ST)['place_b'].ok
    assert 'not been seen' in L.enable(torque(**held), ST)['place_b'].why
    old = ST.grip_target_max_age_s + 1
    assert 'last seen' in L.enable(torque(grip_target_age=old, **held), ST)['place_b'].why
    assert 'not holding' in L.enable(torque(grip_node_up=True, grip_target_age=1.0),
                                     ST)['place_b'].why
    assert not L.enable(tracking(grip_target_age=1.0, **held), ST)['place_b'].ok


# ------------------------------------------------ the object pose contract

def test_align_moves_only_on_a_fresh_raw_pose():
    """The filtered pose coasts through short gaps: ALIGN, like TRACK in the
    node, needs a raw detection at most raw_max_age_s old (docs/tracking.md)."""
    assert L.enable(position(), ST)['translate'].ok
    for age, why in ((None, 'no raw pose yet'), (0.4, 'no raw pose for 400 ms')):
        en = L.enable(position(raw_age=age), ST)
        for name in ('translate', 'level', 'inplane'):
            assert not en[name].ok and why in en[name].why, (name, en[name])
    assert L.enable(position(raw_age=ST.raw_max_age_s - 0.01), ST)['translate'].ok


def test_the_pose_source_changes_only_while_nothing_reads_it_for_motion():
    assert L.enable(position(), ST)['pose_source'].ok
    for s in (tracking(), position(busy='translate'), torque(grip={'state': 'busy'}),
              torque(grip={'state': 'idle', 'holding': 'true'})):
        assert not L.enable(s, ST)['pose_source'].ok


def test_the_vision_chip_and_banners_name_the_pose_source():
    vis = {c.label: c for c in L.chips(position(), ST)}['VISION']
    assert vis.value == '50 ms · MARKER' and vis.level == L.NORMAL
    b = L.banner(torque(marker_age=None, marker=None), ST)
    assert b.title == 'NO POSE' and '(marker)' in b.detail
    assert L.banner(torque(marker_age=0.9, marker=None), ST).title == 'POSE STALE'


def test_the_vision_chip_shows_the_shadow_estimate_against_the_marker():
    chip = lambda s: {c.label: c for c in L.chips(s, ST)}['VISION'].value   # noqa: E731
    assert chip(position(depth_agree=(0.44, 0.31))) == '50 ms · MARKER · depth Δ0.4 mm 0.3°'
    assert chip(position(depth_agree=False)) == '50 ms · MARKER · depth —'
    assert chip(position(depth_agree=None)) == '50 ms · MARKER'


def test_depth_checked_shows_its_veto_rate_and_why_a_pose_is_missing():
    chip = lambda s: {c.label: c for c in L.chips(s, ST)}['VISION'].value   # noqa: E731
    s = position(pose_source='depth_checked', veto_pct=2.4, depth_agree=(0.4, 0.3))
    assert chip(s) == '50 ms · DEPTH✓MARKER · veto 2%'
    assert chip(position(pose_source='depth_checked')) == '50 ms · DEPTH✓MARKER'
    why = 'vetoed by the marker: 3.4 mm, 0.8 deg'
    b = L.banner(torque(marker_age=0.9, marker=None, pose_source='depth_checked',
                        pose_check=why), ST)
    assert b.title == 'POSE STALE' and b.detail.endswith(why) and '(depth_checked)' in b.detail
    b = L.banner(torque(marker_age=None, marker=None, pose_check='acquiring 3/5'), ST)
    assert b.title == 'NO POSE' and b.detail == 'acquiring 3/5'


def test_held_is_not_an_alarm_and_a_high_veto_rate_is_a_warning():
    s = torque(marker_age=0.9, marker=None, pose_source='depth_checked', pose_check='HELD')
    b = L.banner(s, ST)
    assert b is None or b.title not in ('POSE STALE', 'NO POSE')
    vis = lambda s: {c.label: c for c in L.chips(s, ST)}['VISION']                 # noqa: E731
    assert vis(position(pose_source='depth_checked', veto_pct=4.0)).level == L.NORMAL
    assert vis(position(pose_source='depth_checked', veto_pct=5.0)).level == L.WARN


def test_the_quality_keys_go_stale_with_the_vision_node():
    import threading
    import types

    import core
    import ros_node
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    n = types.SimpleNamespace(_lock=threading.Lock(), _pose_source=None, _depth_agree=None,
                              _veto=None, _quality_at=None)
    n._age = lambda t: ros_node.CellNode._age(n, t)
    n._quality_fresh = lambda: ros_node.CellNode._quality_fresh(n)
    kv = {'source': 'depth_checked', 'veto_pct': '2.5', 'check': 'acquiring 3/5',
          'depth_valid': 'true', 'agree_mm': '0.40', 'agree_deg': '0.30'}
    msg = DiagnosticArray(status=[DiagnosticStatus(
        values=[KeyValue(key=k, value=v) for k, v in kv.items()])])
    ros_node.CellNode._quality_cb(n, msg)
    assert ros_node.CellNode.veto(n) == (2.5, 'acquiring 3/5')
    assert ros_node.CellNode.depth_agree(n) == (0.40, 0.30)
    n._quality_at -= core.QUALITY_STALE_S + 0.1              # the vision node went quiet
    assert ros_node.CellNode.veto(n) == (None, None)
    assert ros_node.CellNode.depth_agree(n) is None


# ---------------------------------------------------------------- TELEOP

def teleop(state='ready', **kw):
    base = dict(teleoping=True, teleop_age=0.1, teleop_node_up=True,
                teleop={'state': state, 'level': 0, 'reason': '', 'lead_mm': '3.0'})
    base.update(kw)
    return torque(**base)


def holding_for_teleop(**kw):
    base = dict(teleop_node_up=True, teleop_age=0.1, teleop={'state': 'idle', 'level': 0})
    base.update(kw)
    return torque(**base)


def test_teleop_tiles_show_speed_hand_wrist_and_link():
    """In TELEOP the marker tiles show teleop_node's speed, Hand and wrist,
    and the bridge's link, with the speed's place in its range for the slider."""
    s = holding_for_teleop(
        teleop={'state': 'engaged', 'level': 0, 'speed_mps': '0.100', 'speed_min_mps': '0.025',
                'speed_max_mps': '0.150', 'gripper': 'closed', 'width_mm': '42.4',
                'rotation': 'locked', 'rot_lead_deg': '3.24'},
        teleop_link={'connected': 'true', 'rate_hz': '90.0', 'rtt_p50_ms': '1.9'},
        teleop_link_age=0.4)
    tiles, frac = L.teleop_tiles(s, ST)
    assert list(tiles) == ['speed', 'hand', 'wrist', 'link']
    assert tiles['speed'] == ('0.10', 'm/s')
    assert tiles['hand'] == ('closed 42', 'mm')
    assert tiles['wrist'] == ('3.2 locked', 'deg')
    assert tiles['link'] == ('90 · 2', 'Hz · ms')
    assert frac == pytest.approx(0.6)  # START's 0.10 on 0.025 to 0.15


def test_teleop_tiles_say_nothing_they_do_not_know():
    tiles, frac = L.teleop_tiles(holding_for_teleop(), ST)  # idle: no speed, Hand, wrist, link
    assert all(txt is None for txt, _ in tiles.values()) and frac is None
    s = holding_for_teleop(teleop={'speed_mps': '-', 'gripper': 'unknown', 'width_mm': '-'},
                           teleop_link={'connected': 'true', 'rate_hz': '90.0'},
                           teleop_link_age=L.TELEOP_LINK_STALE_S + 1)
    tiles, frac = L.teleop_tiles(s, ST)
    assert tiles['speed'][0] is None and frac is None
    assert tiles['hand'] == ('unknown', '')
    assert tiles['link'][0] is None  # a stale link report is not shown
    s = dataclasses.replace(s, teleop_link={'connected': 'false'}, teleop_link_age=0.2)
    assert L.teleop_tiles(s, ST)[0]['link'][0] == 'no page'


def test_teleop_speed_slider_stays_inside_its_range():
    for speed, want in (('0.150', 1.0), ('0.025', 0.0), ('0.500', 1.0), ('0.000', 0.0)):
        s = holding_for_teleop(teleop={'speed_mps': speed, 'speed_min_mps': '0.025',
                                       'speed_max_mps': '0.15'})
        assert L.teleop_tiles(s, ST)[1] == pytest.approx(want), speed


def test_teleop_heading_says_fine_while_b_has_it_on():
    assert L.teleop_heading(holding_for_teleop(teleop={'fine': 'on'})) == 'TELEOP · QUEST · FINE'
    for fine in ('off', '-', None):
        assert L.teleop_heading(holding_for_teleop(teleop={'fine': fine})) == 'TELEOP · QUEST'


def test_teleop_heading_says_rotate_only_and_the_pivot_while_a_is_held():
    s = holding_for_teleop(teleop={'fine': 'off', 'position': 'locked', 'pivot_mm': '100'})
    assert L.teleop_heading(s) == 'TELEOP · QUEST · ROTATE ONLY @ 100 mm'
    s = holding_for_teleop(teleop={'fine': 'on', 'position': 'locked'})
    assert L.teleop_heading(s) == 'TELEOP · QUEST · FINE · ROTATE ONLY'
    s = holding_for_teleop(teleop={'fine': 'off', 'position': 'on', 'pivot_mm': '100'})
    assert L.teleop_heading(s) == 'TELEOP · QUEST'


def test_teleop_readout_reads_the_force_and_the_cap_in_force():
    s = holding_for_teleop(teleop={'force_n': '12.4', 'push_cap_n': '15', 'max_push_n': '15',
                                   'force_stop_n': '0', 'lead_mm': '8.5',
                                   'rot_lead_deg': '1.2', 'input_age_s': '0.012'})
    r = L.teleop_readout(s)
    assert (r['force_n'], r['cap_n'], r['max_push_n'], r['stop_n']) == (12.4, 15.0, 15.0, None)
    assert (r['lead_mm'], r['rot_lead_deg']) == (8.5, 1.2)
    assert r['input_ms'] == pytest.approx(12.0)
    assert r['push_text'] == 'push cap 15 N in force'


def test_teleop_readout_says_when_the_cap_is_off_or_waiting():
    waiting = holding_for_teleop(teleop={'push_cap_n': '0', 'max_push_n': '15',
                                         'force_stop_n': '25'})
    r = L.teleop_readout(waiting)
    assert r['cap_n'] is None and r['stop_n'] == 25.0
    assert r['push_text'] == 'push cap 15 N in fine mode or A held - not in force now'
    off = holding_for_teleop(teleop={'push_cap_n': '0', 'max_push_n': '0'})
    assert L.teleop_readout(off)['push_text'] == 'push cap off'
    r = L.teleop_readout(holding_for_teleop(teleop={'force_n': '-'}))   # no state yet
    assert r['force_n'] is None and r['input_ms'] is None and r['push_text'] == 'push cap —'


def test_joint_table_is_degrees_with_the_limits():
    rows = L.joint_table([0.0, math.pi / 2], [(-math.pi, math.pi), (0.0, math.pi)])
    assert [list(r) for r in rows] == [pytest.approx([0.0, -180.0, 180.0]),
                                       pytest.approx([90.0, 0.0, 180.0])]
    assert L.joint_table([0.1], None) == ((pytest.approx(5.7296, abs=1e-3), None, None),)
    assert L.joint_table(None, [(0, 1)]) is None


def test_a_joint_step_ends_inside_its_limits_less_the_margin():
    lim = [(-1.0, 1.0)] * 7
    q = [0.0] * 7
    goal, why = L.jog_goal(q, 3, math.radians(2), lim)
    assert why is None and goal[3] == pytest.approx(math.radians(2)) and goal[:3] == q[:3]
    near = [0.0] * 3 + [1.0 - math.radians(6)] + [0.0] * 3   # 6 deg of room
    assert L.jog_goal(near, 3, math.radians(2), lim)[1].startswith('would end 4.0 deg')
    assert L.jog_goal(near, 3, -math.radians(2), lim)[1] is None     # away from it
    inside = [0.0] * 3 + [1.0 - math.radians(3)] + [0.0] * 3  # already inside the margin
    assert L.jog_goal(inside, 3, -math.radians(2), lim)[1] is None   # backing out is allowed
    assert L.jog_goal(inside, 3, math.radians(2), lim)[1] is not None
    assert L.jog_goal(None, 3, 0.03, lim)[1] == 'no joint positions yet'
    assert L.jog_goal(q, 3, 0.03, None)[1] == 'its limits are unknown'


def test_a_joint_step_takes_longer_at_a_slower_motion_speed():
    d = math.radians(2)
    assert L.jog_seconds(d, 1.0) == L.JOG_MIN_S                     # short: the floor
    assert L.jog_seconds(d, 0.05) == pytest.approx(d / (L.JOG_RATE_RPS * 0.05))
    assert L.jog_seconds(d, 0.0) > 10                               # never divides by 0


def test_the_joint_steps_are_position_mode_only():
    assert L.enable(position(), ST)['jog'].ok
    assert 'RELEASE' in L.enable(torque(), ST)['jog'].why
    assert not L.enable(position(moveit_up=False), ST)['jog'].ok
    assert not L.enable(position(busy='translate'), ST)['jog'].ok


def test_teleop_only_from_hold():
    assert L.enable(holding_for_teleop(), ST)['teleop'].ok
    s = holding_for_teleop(controllers={L.ARM: 'active', L.IMP: 'inactive'})
    assert 'impedance controller is not active' in L.enable(s, ST)['teleop'].why
    s = holding_for_teleop(floating=True)
    assert 'HOLD' in L.enable(s, ST)['teleop'].why


def test_teleop_can_be_blocked_twice():
    s = holding_for_teleop(teleop_enabled=False)
    assert 'blocked in the settings drawer' in L.enable(s, ST)['teleop'].why
    locked = dataclasses.replace(ST, teleop_allowed=False)
    why = L.enable(holding_for_teleop(), locked)['teleop'].why
    assert 'disabled for this cell' in why


def test_teleop_needs_its_node_and_the_arm_in_the_box():
    s = holding_for_teleop(teleop_node_up=False)
    assert 'teleop_node is not running' in L.enable(s, ST)['teleop'].why
    s = holding_for_teleop(tcp=(0.95, 0.0, 0.30))
    assert 'outside the workspace box' in L.enable(s, ST)['teleop'].why


def test_teleop_refused_while_track_or_grip_runs():
    s = tracking(teleop_node_up=True)
    assert not L.enable(s, ST)['teleop'].ok
    s = holding_for_teleop(grip={'state': 'busy'})
    assert 'grip_node' in L.enable(s, ST)['teleop'].why


def test_nothing_else_writes_the_equilibrium_or_gains_during_teleop():
    en = L.enable(teleop(), ST)
    assert en['teleop'].ok                                  # END TELEOP
    for name in ('track', 'grip', 'setpoint_plus', 'hold_here', 'float', 'hold',
                 'preset', 'apply_gains', 'speed'):
        assert not en[name].ok, name
    assert 'TELEOP' in en['track'].why or 'teleop_node' in en['track'].why
    for name in ('stop_now', 'pause', 'stop_after', 'release'):
        assert en[name].ok, name


def test_teleop_fault_is_the_banner_and_the_prompt_follows_the_state():
    s = teleop('ready', teleop={'state': 'ready', 'level': 1,
                                'reason': 'headset input stale'})
    b = L.banner(s, ST)
    assert b.key == 'teleop' and 'headset input stale' in b.detail
    assert 'release the grip' in b.detail
    s = teleop('calibrate_y')
    assert L.banner(s, ST).key == 'ready'
    assert 'left and up' in L.banner(s, ST).detail
    assert 'squeeze the grip' in L.ready_detail(teleop('ready'), ST)


def test_teleop_needs_no_vision():
    s = teleop('engaged', marker_age=None, marker=None)
    assert L.banner(s, ST).key == 'ready'


def test_teleop_silent_node_is_a_mismatch():
    s = teleop(teleop_age=5.0)
    b = L.banner(s, ST)
    assert b.key == 'controller' and 'teleop_node' in b.detail


def test_teleop_chip():
    con = L.chips(teleop('engaged'), ST)[3]
    assert con.value == 'impedance · teleop'


def test_teleop_force_params_map_the_drawer_to_teleop_node():
    assert L.teleop_force_params('always', 15.0, False, 25.0) == {
        'teleop_max_push_n': 15.0, 'teleop_push_fine_only': False, 'teleop_force_stop_n': 0.0}
    assert L.teleop_force_params('fine + A held', 12.0, True, 25.0) == {
        'teleop_max_push_n': 12.0, 'teleop_push_fine_only': True, 'teleop_force_stop_n': 25.0}
    assert L.teleop_force_params('off', 15.0, True, 30.0)['teleop_max_push_n'] == 0.0
    # An unknown mode errs toward the cap, never off.
    assert L.teleop_force_params('?', 15.0, False, 25.0)['teleop_max_push_n'] == 15.0


def test_teleop_force_text_says_what_is_in_force():
    say = lambda *a: L.teleop_force_text(L.teleop_force_params(*a))   # noqa: E731
    assert say('always', 15.0, False, 25.0) == 'push cap 15 N always, force stop off'
    assert say('fine + A held', 12.0, True, 25.0) == \
        'push cap 12 N in fine mode or A held, force stop 25 N'
    assert say('off', 15.0, False, 25.0) == 'push cap off, force stop off'
