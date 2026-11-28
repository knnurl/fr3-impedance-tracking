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

"""What the cell viewer shows, decided from what cell_view received. No ROS.

cell_view.py gathers the latest robot state, equilibrium, node statuses,
link numbers and camera stats; view() turns them into the one JSON document
the page renders, every text and colour included, so the page only draws
and every rule here is tested (test_view_logic.py).

Tones: 'good', 'live' (in motion), 'warn', 'bad', 'idle'.
"""

import math

ROBOT_STALE_S = 0.5        # the relay runs at 20 Hz: ten missed messages
EQ_RECENT_S = 2.0          # an equilibrium this recent is what the arm is pulled to
CAMERA_STALL_S = 1.0       # no frame for this long: stalled
LINK_STALE_S = 3.0         # the bridge reports once a second
STATUS_STALE_S = 5.0       # latched statuses refresh at 1-5 Hz while their node runs


def robot_view(now, robot, eq):
    """robot: {'t', 'ee' (m, 3), 'force' (N, 3)} or None; eq: {'t', 'p'} or None."""
    if robot is None:
        return {'tone': 'bad', 'text': 'no robot state', 'ee_mm': None, 'lead_mm': None,
                'force_n': None}
    age = now - robot['t']
    ee = [v * 1000.0 for v in robot['ee']]
    lead = None
    if eq is not None and now - eq['t'] <= EQ_RECENT_S:
        lead = math.dist(eq['p'], robot['ee']) * 1000.0
    force = math.hypot(*robot['force'])
    if age > ROBOT_STALE_S:
        tone, text = 'bad', f'robot state stale ({age:.1f} s)'
    else:
        tone, text = 'good', 'robot state live'
    return {'tone': tone, 'text': text, 'ee_mm': ee, 'lead_mm': lead, 'force_n': force}


def joints_view(q, lower, upper, margin_rad):
    """Each joint's place between its limits. Inside the node's margin of a
    limit is 'bad' (the joint-limit veto acts there), inside twice it 'warn'."""
    if q is None:
        return []
    out = []
    for i, (v, lo, hi) in enumerate(zip(q, lower, upper)):
        room = min(v - lo, hi - v)
        tone = 'bad' if room <= margin_rad else 'warn' if room <= 2 * margin_rad else 'good'
        out.append({'name': f'J{i + 1}', 'deg': math.degrees(v),
                    'frac': min(1.0, max(0.0, (v - lo) / (hi - lo))),
                    'margin_frac': margin_rad / (hi - lo),
                    'room_deg': math.degrees(room), 'tone': tone})
    return out


def node_view(now, status, active_states=None):
    """A node's latched ~/status: {'t', 'state', 'reason', 'level'} or None.
    active_states: the states in which the node drives the arm (None: any but idle)."""
    if status is None:
        return {'tone': 'idle', 'state': 'not running', 'reason': '', 'active': False}
    state, reason, level = status['state'], status.get('reason', ''), status.get('level', 0)
    active = (state not in ('idle', '') if active_states is None
              else state in active_states)
    if level >= 2:
        tone = 'bad'
    elif level == 1:
        tone = 'warn'
    else:
        tone = 'live' if active else 'idle'
    return {'tone': tone, 'state': state, 'reason': reason, 'active': active}


def mode_view(teleop, track, grip):
    """Which node's session runs now, for the header. At most one should."""
    driving = [(n, v) for n, v in (('TELEOP', teleop), ('TRACK', track), ('GRIP', grip))
               if v['active']]
    if len(driving) > 1:
        return {'name': ' + '.join(n for n, _ in driving), 'tone': 'bad',
                'text': 'two sessions at once - press STOP NOW'}
    if not driving:
        return {'name': 'no session', 'tone': 'idle', 'text': 'TELEOP, TRACK and GRIP are idle'}
    name, v = driving[0]
    return {'name': name, 'tone': v['tone'], 'text': v['state'] +
            (f' - {v["reason"]}' if v['reason'] else '')}


def link_view(now, link):
    """xr_bridge's ~/link values ({'t', ...}) or None."""
    if link is None or now - link['t'] > LINK_STALE_S:
        return None
    if link.get('connected') != 'true':
        return {'tone': 'idle', 'text': 'no page connected'}
    try:
        rate, rtt = float(link['rate_hz']), float(link['rtt_p50_ms'])
    except (KeyError, ValueError):
        return {'tone': 'warn', 'text': 'link numbers unreadable'}
    rtt_txt = 'no round trip yet' if math.isnan(rtt) else f'{rtt:.0f} ms round trip'
    tone = 'good' if rate >= 60 else 'warn'
    return {'tone': tone, 'text': f'{rate:.0f} frames/s, {rtt_txt}'}


def camera_view(now, cam):
    """cam: {'label', 'stats' (the server's, or None), 'error', 't' (last poll)}."""
    stats = cam.get('stats')
    if stats is None:
        return {'tone': 'bad', 'text': f'stream not reachable ({cam.get("error") or "no reply"})'}
    state = stats.get('state', '')
    if state != 'streaming':
        return {'tone': 'bad', 'text': state or 'no state'}
    age = stats.get('age_s')
    if age is None or age > CAMERA_STALL_S:
        return {'tone': 'warn', 'text': 'stalled' + (f' ({age:.1f} s)' if age else '')}
    return {'tone': 'good', 'text': f'{stats.get("capture_hz", 0):.0f} Hz camera, '
                                    f'{stats.get("stream_hz", 0):.0f} Hz to viewers'}


def view(now, robot, eq, statuses, link, gripper_m, cams, lower, upper, margin_rad):
    teleop = node_view(now, statuses.get('teleop'))
    track = node_view(now, statuses.get('track'))
    grip = node_view(now, statuses.get('grip'), active_states=('busy',))
    for name, v in (('teleop', teleop), ('track', track), ('grip', grip)):
        s = statuses.get(name)
        if s is not None and now - s['t'] > STATUS_STALE_S and v['active']:
            v['tone'], v['reason'] = 'warn', f'status {now - s["t"]:.0f} s old'
    return {
        'robot': robot_view(now, robot, eq),
        'joints': joints_view(None if robot is None else robot.get('q'), lower, upper,
                              margin_rad),
        'gripper_mm': None if gripper_m is None else gripper_m * 1000.0,
        'mode': mode_view(teleop, track, grip),
        'teleop': dict(teleop, link=link_view(now, link)),
        'track': track,
        'grip': grip,
        'cams': {name: dict(camera_view(now, c), label=c['label'])
                 for name, c in cams.items()},
    }
