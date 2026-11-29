#!/usr/bin/env python3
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

"""teleop_metrics: the numbers in a teleop bag, for the build log.

    ros2 run fr3_teleop teleop_metrics BAG [BAG ...] [--state state_*.csv]
                                       [--still T0 T1] [--out DIR]
    ros2 run fr3_teleop teleop_metrics --state state_*.csv     # the FCI timing only

Reads a bag the panel's REC wrote (or any bag with the teleop topics),
prints a report and writes it to BAG_metrics/report.md with two plots
beside it. Each section needs some topics; a section whose topics are
missing says so instead of guessing.

  link        /teleop_bridge/xr_input: frame rate, gaps (and whether the
              headset or the link made the worst one), lost and repeated
              frames; /teleop_bridge/link: the round trip the page measured
  still hand  stretches of 5 s or more with the hand (or the controller on
              its stand) within 10 mm: the tracking noise a filter would
              remove. --still T0 T1 measures a stretch you name instead
  following   the equilibrium, ~/target_raw and the arm (the robot-state
              relay in the bag, or the 1 kHz CSV with --state): how far the
              arm lags the target in time, how far the target leads it, what
              the limits cut
  events      ~/feedback: counts, every fault, and the arm's travel after
              each fault, release and stop (the stopping distance)
  control     the FCI's control_command_success_rate, and with --state the
              robot-time gaps between state rows: the controller-timing check

Times are seconds from the bag's first message. Every stamp used is a
header stamp on the PC's clock; the CSV's `stamp` column is the same clock.
"""

import argparse
import collections
import math
import pathlib
import sys

import numpy as np

XR_TOPIC = '/teleop_bridge/xr_input'
LINK_TOPIC = '/teleop_bridge/link'
STATUS_TOPIC = '/teleop_node/status'
FEEDBACK_TOPIC = '/teleop_node/feedback'
RAW_TOPIC = '/teleop_node/target_raw'
EQ_TOPIC = '/cartesian_impedance_stroke_controller/equilibrium_pose'
# The panel's 50 Hz relay first (REC records it); the 1 kHz original if a
# bag has it instead.
STATE_TOPICS = ('/cell_panel/robot_state', '/franka_robot_state_broadcaster/robot_state')

GAP_S = 0.050          # a gap worth counting: more than 3 frames at 72 Hz (as the bridge)
TIMEOUT_S = 0.25       # teleop_input_timeout_s: a gap this long drops the clutch
STILL_TOL_M = 0.010    # "still": every axis within this range
STILL_MIN_S = 5.0
CUT_MIN_M = 0.0005     # a raw target this far from the equilibrium was cut
STOP_WINDOW_S = 0.2    # the arm has stopped when it moves under 3 mm/s over this
STOP_SPEED_MPS = 0.003
STOP_LIMIT_S = 5.0
ARM_GAP_S = 0.1        # no robot state for this long around an event: no stopping figure
NOISE_WINDOW_S = 0.5   # still-hand noise: what is left after a running mean this long

# Plot colours: the first three categorical slots of the reference palette,
# in order, and its critical status colour for faults. Line style tells the
# series apart too, so colour never carries identity alone.
INK = '#1f1f1f'
INK_2 = '#6b6b6b'
GRID = '#e6e6e6'
SERIES = (('target_raw', "hand's target, before the limits", '#257de0', (0, (4, 2)), 1.2),
          ('eq', 'equilibrium, published', '#f47230', '-', 2.0),
          ('arm', 'arm, measured', '#00b894', '-', 2.0))
CRITICAL = '#dc3c3d'


# ── the analysis: plain numpy, no ROS ────────────────────────────────────

def link_stats(t, headset_s, seq):
    """Frames as the bridge received them: rate, gaps, lost and repeated.

    t: arrival stamps (s); headset_s: the headset's frame times (s, its own
    clock); seq: the page's frame counter. A counter that goes back is a
    new page, not lost frames.
    """
    t, headset_s = np.asarray(t, float), np.asarray(headset_s, float)
    seq = np.asarray(seq, np.int64)
    if len(t) < 2 or t[-1] <= t[0]:
        return None
    dt = np.diff(t)
    dseq = np.diff(seq)
    worst = int(np.argmax(dt))
    head_dt = np.diff(headset_s)
    return {
        'frames': len(t),
        'span_s': t[-1] - t[0],
        'rate_hz': (len(t) - 1) / (t[-1] - t[0]),
        'gap_p50_ms': np.percentile(dt, 50) * 1e3,
        'gap_p95_ms': np.percentile(dt, 95) * 1e3,
        'gap_p99_ms': np.percentile(dt, 99) * 1e3,
        'gap_max_ms': dt[worst] * 1e3,
        'gap_max_at': t[worst],
        # The headset's own frame times across the worst gap: about the same
        # means the headset paused; much shorter means the link held frames.
        'gap_max_headset_ms': head_dt[worst] * 1e3 if dseq[worst] > 0 else math.nan,
        'gaps_over_50ms': int((dt > GAP_S).sum()),
        'gaps_over_timeout': int((dt > TIMEOUT_S).sum()),
        'lost': int((dseq[dseq > 1] - 1).sum()),
        'repeats': int((dseq == 0).sum()),
        'page_restarts': int((dseq < 0).sum()),
        'headset_period_ms': float(np.median(head_dt[dseq == 1]) * 1e3)
        if np.any(dseq == 1) else math.nan,
        'inter_arrival_ms': dt * 1e3,
    }


def link_rtt(reports):
    """The bridge's link reports (dicts of strings, one per report period)."""
    def col(key):
        out = []
        for r in reports:
            if r.get('connected') != 'true':
                continue
            try:
                v = float(r.get(key, 'nan'))
            except ValueError:
                v = math.nan
            if math.isfinite(v):
                out.append(v)
        return out
    p50, p95, mx = col('rtt_p50_ms'), col('rtt_p95_ms'), col('rtt_max_ms')
    if not p50:
        return None
    last = [r for r in reports if r.get('connected') == 'true'][-1]
    return {'reports': len(p50), 'rtt_p50_ms': float(np.median(p50)),
            'rtt_p95_worst_ms': max(p95) if p95 else math.nan,
            'rtt_max_ms': max(mx) if mx else math.nan,
            'rejected': last.get('rejected', '?'), 'lost': last.get('lost', '?')}


def still_windows(t, pos, tol_m=STILL_TOL_M, min_s=STILL_MIN_S, gap_s=TIMEOUT_S):
    """The longest stretches, not overlapping, with every axis within tol_m.

    A gap in the frames over gap_s ends a stretch. Returns (i, j) index
    pairs, longest first.
    """
    t, pos = np.asarray(t, float), np.asarray(pos, float)
    n = len(t)
    start = np.zeros(n, dtype=np.int64)
    hi = [collections.deque() for _ in range(3)]
    lo = [collections.deque() for _ in range(3)]
    i = 0
    for j in range(n):
        if j > 0 and t[j] - t[j - 1] > gap_s:
            i = j
            for q in hi + lo:
                q.clear()
        for a in range(3):
            v = pos[j, a]
            while hi[a] and pos[hi[a][-1], a] <= v:
                hi[a].pop()
            hi[a].append(j)
            while lo[a] and pos[lo[a][-1], a] >= v:
                lo[a].pop()
            lo[a].append(j)
        while any(pos[hi[a][0], a] - pos[lo[a][0], a] > tol_m for a in range(3)):
            i += 1
            for a in range(3):
                if hi[a][0] < i:
                    hi[a].popleft()
                if lo[a][0] < i:
                    lo[a].popleft()
        start[j] = i
    # Every j ends the longest still stretch that ends there; keep the long
    # ones, longest first, none overlapping.
    cands = [(t[j] - t[start[j]], int(start[j]), j) for j in range(n)
             if t[j] - t[start[j]] >= min_s]
    cands.sort(reverse=True)
    picked = []
    for _, a, b in cands:
        if all(b < pa or a > pb for pa, pb in picked):
            picked.append((a, b))
    return picked


def jitter(t, pos):
    """How much a still hand moves, in two parts: noise, what is left after
    a NOISE_WINDOW_S running mean (what a smoothing filter would remove),
    and drift, how far that running mean wanders (slow, real motion)."""
    t, pos = np.asarray(t, float), np.asarray(pos, float)
    if len(t) < 3:
        return None
    w = max(3, int(round(NOISE_WINDOW_S / np.median(np.diff(t)))))
    if len(t) < 2 * w:
        return None
    kernel = np.ones(w) / w
    mean = np.stack([np.convolve(pos[:, a], kernel, mode='valid') for a in range(3)], axis=1)
    centre = pos[(w - 1) // 2:(w - 1) // 2 + len(mean)]
    noise = np.linalg.norm(centre - mean, axis=1)
    steps = np.linalg.norm(np.diff(pos, axis=0), axis=1)
    return {'start': t[0], 'duration_s': t[-1] - t[0], 'frames': len(t),
            'noise_rms_mm': math.sqrt(float(np.mean(noise ** 2))) * 1e3,
            'noise_p95_mm': float(np.percentile(noise, 95)) * 1e3,
            'drift_mm': (mean.max(axis=0) - mean.min(axis=0)) * 1e3,
            'step_p95_mm': float(np.percentile(steps, 95)) * 1e3}


def hold_at(t_src, x_src, t):
    """x_src as a controller sees it: each value holds until the next."""
    k = np.searchsorted(t_src, t, side='right') - 1
    return x_src[np.clip(k, 0, len(t_src) - 1)], k >= 0


def interp(t_src, x_src, t):
    return np.stack([np.interp(t, t_src, x_src[:, a]) for a in range(x_src.shape[1])], axis=1)


def lag(t_cmd, cmd, t_arm, arm, max_lag_s=1.0, step_s=0.002, min_move_m=0.001):
    """The delay that best lines the arm up with a commanded position.

    The command holds between messages (as the controller holds an
    equilibrium); the arm is interpolated. Judged only where the command
    moved more than min_move_m in the max_lag_s before, so long idle spells
    do not dilute it. Returns the delay, the RMS distance at that delay and
    at none, and how long the command was moving.
    """
    t_cmd, cmd = np.asarray(t_cmd, float), np.asarray(cmd, float)
    t_arm, arm = np.asarray(t_arm, float), np.asarray(arm, float)
    if len(t_cmd) < 2 or len(t_arm) < 2:
        return None
    lo, hi = max(t_cmd[0], t_arm[0]), min(t_cmd[-1], t_arm[-1])
    k_max = int(round(max_lag_s / step_s))
    grid = np.arange(lo, hi, step_s)
    if len(grid) <= 2 * k_max:
        return None
    c, _ = hold_at(t_cmd, cmd, grid)
    m = interp(t_arm, arm, grid)
    idx = np.arange(k_max, len(grid))
    moving = np.linalg.norm(c[idx] - c[idx - k_max], axis=1) > min_move_m
    idx = idx[moving]
    if len(idx) < 50:
        return None
    err = np.array([np.mean(np.sum((c[idx - k] - m[idx]) ** 2, axis=1))
                    for k in range(k_max + 1)])
    k = int(np.argmin(err))
    shift = float(k)
    if 0 < k < k_max:  # a parabola through the three around the minimum
        a, b, d = err[k - 1], err[k], err[k + 1]
        den = a - 2 * b + d
        if den > 0:
            shift += 0.5 * (a - d) / den
    return {'lag_ms': shift * step_s * 1e3, 'rms_at_lag_mm': math.sqrt(err[k]) * 1e3,
            'rms_at_zero_mm': math.sqrt(err[0]) * 1e3, 'moving_s': len(idx) * step_s,
            'at_limit': k == k_max}


def leads(t_eq, eq, t_arm, arm):
    """|equilibrium - arm| at each equilibrium, the arm interpolated."""
    t_eq, eq = np.asarray(t_eq, float), np.asarray(eq, float)
    t_arm, arm = np.asarray(t_arm, float), np.asarray(arm, float)
    inside = (t_eq >= t_arm[0]) & (t_eq <= t_arm[-1])
    if inside.sum() < 2:
        return None
    d = np.linalg.norm(eq[inside] - interp(t_arm, arm, t_eq[inside]), axis=1)
    return {'n': int(inside.sum()), 'p50_mm': float(np.percentile(d, 50)) * 1e3,
            'p95_mm': float(np.percentile(d, 95)) * 1e3, 'max_mm': float(d.max()) * 1e3}


def cuts(t_raw, raw, t_eq, eq, pair_s=0.005):
    """What the limits took off: each raw target against the equilibrium of
    the same tick (the nearest one within pair_s)."""
    t_raw, raw = np.asarray(t_raw, float), np.asarray(raw, float)
    t_eq, eq = np.asarray(t_eq, float), np.asarray(eq, float)
    if len(t_raw) == 0 or len(t_eq) == 0:
        return None
    k = np.clip(np.searchsorted(t_eq, t_raw), 1, len(t_eq) - 1)
    k = np.where(np.abs(t_eq[k - 1] - t_raw) < np.abs(t_eq[k] - t_raw), k - 1, k)
    paired = np.abs(t_eq[k] - t_raw) <= pair_s
    if not paired.any():
        return None
    d = np.linalg.norm(raw[paired] - eq[k[paired]], axis=1)
    cut = d > CUT_MIN_M
    return {'ticks': int(paired.sum()), 'unpaired': int((~paired).sum()),
            'cut_fraction': float(cut.mean()),
            'cut_p95_mm': float(np.percentile(d[cut], 95)) * 1e3 if cut.any() else 0.0,
            'cut_max_mm': float(d.max()) * 1e3}


def stopping(t_arm, arm, t_event):
    """The arm's travel from an event until it stops (or STOP_LIMIT_S)."""
    t_arm, arm = np.asarray(t_arm, float), np.asarray(arm, float)
    if not (t_arm[0] <= t_event <= t_arm[-1] - STOP_WINDOW_S):
        return None
    k = np.searchsorted(t_arm, t_event)
    if t_arm[k] - t_event > ARM_GAP_S or (k > 0 and t_event - t_arm[k - 1] > ARM_GAP_S):
        return None  # the robot state was not coming in: nothing to judge by
    p0 = interp(t_arm, arm, np.array([t_event]))[0]
    before = interp(t_arm, arm, np.array([max(t_arm[0], t_event - 0.1)]))[0]
    speed0 = np.linalg.norm(p0 - before) / max(1e-6, t_event - max(t_arm[0], t_event - 0.1))
    last = min(t_arm[-1] - STOP_WINDOW_S, t_event + STOP_LIMIT_S)
    ts = t_arm[(t_arm >= t_event) & (t_arm <= last)]
    for t in ts:
        a, b = interp(t_arm, arm, np.array([t, t + STOP_WINDOW_S]))
        if np.linalg.norm(b - a) < STOP_SPEED_MPS * STOP_WINDOW_S:
            return {'speed_mps': speed0, 'travel_mm': np.linalg.norm(a - p0) * 1e3,
                    'stop_ms': (t - t_event) * 1e3, 'stopped': True}
    end = interp(t_arm, arm, np.array([ts[-1] if len(ts) else t_event]))[0]
    return {'speed_mps': speed0, 'travel_mm': np.linalg.norm(end - p0) * 1e3,
            'stop_ms': ((ts[-1] if len(ts) else t_event) - t_event) * 1e3, 'stopped': False}


def since_last_frame(t_xr, t_arm, arm, t_event):
    """If the headset frames had stopped before an event (a stale-input
    fault is declared only at the timeout), the arm's travel from the last
    frame until it stopped: the coast the timeout allows. None otherwise."""
    k = np.searchsorted(t_xr, t_event, side='right') - 1
    if k < 0 or t_event - t_xr[k] <= GAP_S:
        return None
    return stopping(t_arm, arm, float(t_xr[k]))


def control_health(success, robot_time=None):
    """control_command_success_rate (the FCI's share of the last 100 commands
    that arrived in time), and with 1 kHz rows, the robot-time gaps."""
    s = np.asarray(success, float)
    if len(s) == 0:
        return None
    out = {'samples': len(s), 'all_zero': bool(np.all(s == 0.0))}
    if not out['all_zero']:
        out.update(min=float(s.min()), mean=float(s.mean()),
                   below_1=float((s < 1.0).mean()), below_095=float((s < 0.95).mean()))
    if robot_time is not None and len(robot_time) > 1:
        dt = np.diff(np.asarray(robot_time, float))
        out.update(rows=len(robot_time), rows_late=int((dt > 0.0015).sum()),
                   worst_dt_ms=float(dt.max()) * 1e3, median_dt_ms=float(np.median(dt)) * 1e3)
    return out


def engaged_spans(status):
    """[(t0, t1)] where ~/status said engaged; status is [(t, state)]."""
    spans, since = [], None
    for t, state in status:
        if state == 'engaged' and since is None:
            since = t
        elif state != 'engaged' and since is not None:
            spans.append((since, t))
            since = None
    if since is not None and status:
        spans.append((since, status[-1][0]))
    return spans


# ── reading ──────────────────────────────────────────────────────────────

def _stamp(header, fallback):
    s = header.stamp.sec + header.stamp.nanosec * 1e-9
    return s if s > 0 else fallback


def read_bag(path):
    """The teleop topics of one bag, as arrays and lists."""
    import rosbag2_py
    import yaml
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    meta = yaml.safe_load((pathlib.Path(path) / 'metadata.yaml').read_text())
    storage = meta['rosbag2_bagfile_information']['storage_identifier']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    state_topic = next((t for t in STATE_TOPICS if t in types), None)
    wanted = {XR_TOPIC, LINK_TOPIC, STATUS_TOPIC, FEEDBACK_TOPIC, RAW_TOPIC, EQ_TOPIC,
              state_topic} & set(types)
    reader.set_filter(rosbag2_py.StorageFilter(topics=sorted(wanted)))
    classes = {t: get_message(types[t]) for t in wanted}

    xr = {'t': [], 'head': [], 'seq': [], 'pos': [], 'tracked': []}
    poses = {'eq': ([], []), 'target_raw': ([], [])}
    arm = {'t': [], 'pos': [], 'success': []}
    link, status, feedback = [], [], []
    t0 = t1 = None
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        tb = t_ns * 1e-9
        t0 = tb if t0 is None else min(t0, tb)
        t1 = tb if t1 is None else max(t1, tb)
        msg = deserialize_message(data, classes[topic])
        if topic == XR_TOPIC:
            p = msg.grip.position
            xr['t'].append(_stamp(msg.header, tb))
            xr['head'].append(msg.headset_time_ms * 1e-3)
            xr['seq'].append(msg.seq)
            xr['pos'].append((p.x, p.y, p.z))
            xr['tracked'].append(msg.tracked)
        elif topic in (EQ_TOPIC, RAW_TOPIC):
            p = msg.pose.position
            ts, ps = poses['eq' if topic == EQ_TOPIC else 'target_raw']
            ts.append(_stamp(msg.header, tb))
            ps.append((p.x, p.y, p.z))
        elif topic == state_topic:
            p = msg.o_t_ee.pose.position
            arm['t'].append(_stamp(msg.header, tb))
            arm['pos'].append((p.x, p.y, p.z))
            arm['success'].append(msg.control_command_success_rate)
        elif topic == LINK_TOPIC:
            link.append({kv.key: kv.value for kv in msg.values})
        elif topic == STATUS_TOPIC:
            values = {kv.key: kv.value for kv in msg.values}
            status.append((tb, values.get('state', ''), values.get('reason', '')))
        elif topic == FEEDBACK_TOPIC:
            feedback.append((_stamp(msg.header, tb), msg.event, msg.reason))

    def arr(d):
        return {k: np.asarray(v, float) for k, v in d.items()}
    out = {'t0': t0, 't1': t1, 'topics': types, 'state_topic': state_topic,
           'xr': arr(xr) if xr['t'] else None,
           'arm': arr(arm) if arm['t'] else None, 'arm_source': state_topic,
           'link': link, 'status': status, 'feedback': feedback}
    for name, (ts, ps) in poses.items():
        out[name] = {'t': np.asarray(ts, float), 'pos': np.asarray(ps, float)} if ts else None
    # A bag is in arrival order; stamps can cross by a little. Sort each by stamp.
    for name in ('eq', 'target_raw', 'arm'):
        d = out[name]
        if d is not None:
            order = np.argsort(d['t'], kind='stable')
            out[name] = {k: v[order] for k, v in d.items()}
    return out


def read_state_csv(path):
    """state_recorder's 1 kHz CSV: robot time, success, O_T_EE, header stamp."""
    with open(path) as f:
        names = f.readline().strip().split(',')
    want = ['time', 'success', 'x', 'y', 'z', 'stamp']
    missing = [n for n in want if n not in names]
    if missing:
        raise ValueError(f'{path}: no column {", ".join(missing)} - not a state_recorder CSV?')
    cols = np.loadtxt(path, delimiter=',', skiprows=1, usecols=[names.index(n) for n in want],
                      ndmin=2)
    order = np.argsort(cols[:, 5], kind='stable')
    cols = cols[order]
    return {'t': cols[:, 5], 'pos': cols[:, 2:5], 'success': cols[:, 1],
            'robot_time': cols[:, 0]}


# ── the report ───────────────────────────────────────────────────────────

def event_names():
    from fr3_teleop.msg import TeleopFeedback
    # rosidl puts a message's constants on its metaclass.
    return {getattr(TeleopFeedback, n): n for n in dir(type(TeleopFeedback))
            if n.isupper() and isinstance(getattr(TeleopFeedback, n), int)}


def f1(v):
    return '-' if v is None or (isinstance(v, float) and not math.isfinite(v)) else f'{v:.1f}'


def analyse(bag, state=None, still=None):
    """Every section's numbers; None where the bag lacks what it needs."""
    t0 = bag['t0']
    r = {'t0': t0}
    xr = bag['xr']
    r['link'] = link_stats(xr['t'], xr['head'], xr['seq']) if xr is not None else None
    r['rtt'] = link_rtt(bag['link']) if bag['link'] else None

    r['still'] = []
    if xr is not None:
        ok = xr['tracked'] > 0.5
        t, pos = xr['t'][ok], xr['pos'][ok]
        if still is not None:
            sel = (t >= t0 + still[0]) & (t <= t0 + still[1])
            j = jitter(t[sel], pos[sel])
            r['still'] = [j] if j else []
            r['still_named'] = True
        else:
            r['still'] = [jitter(t[a:b + 1], pos[a:b + 1]) for a, b in still_windows(t, pos)[:3]]
            r['still_named'] = False

    if state is not None:
        arm, r['arm_source'] = state, 'the 1 kHz state CSV'
    elif bag['arm'] is not None:
        arm, r['arm_source'] = bag['arm'], bag['arm_source']
    else:
        arm, r['arm_source'] = None, None
    r['arm'] = arm
    eq, raw = bag['eq'], bag['target_raw']
    r['lag_eq'] = lag(eq['t'], eq['pos'], arm['t'], arm['pos']) if eq and arm else None
    r['lag_raw'] = lag(raw['t'], raw['pos'], arm['t'], arm['pos']) if raw and arm else None
    r['lead'] = leads(eq['t'], eq['pos'], arm['t'], arm['pos']) if eq and arm else None
    r['cuts'] = cuts(raw['t'], raw['pos'], eq['t'], eq['pos']) if raw and eq else None
    spans = engaged_spans([(t, s) for t, s, _ in bag['status']])
    r['engaged_s'] = sum(b - a for a, b in spans) if bag['status'] else None
    r['engagements'] = len(spans)

    names = event_names()
    r['counts'] = collections.Counter(names.get(e, str(e)) for _, e, _ in bag['feedback'])
    r['stops'] = []
    for t, e, why in bag['feedback']:
        name = names.get(e, str(e))
        if name in ('FAULT', 'RELEASED', 'STOPPED'):
            s = stopping(arm['t'], arm['pos'], t) if arm else None
            coast = (since_last_frame(xr['t'], arm['t'], arm['pos'], t)
                     if arm and xr is not None else None)
            r['stops'].append((t - t0, name, why, s, coast))
    if state is not None:
        r['control'] = control_health(state['success'], state['robot_time'])
    elif bag['arm'] is not None:
        r['control'] = control_health(bag['arm']['success'])
    else:
        r['control'] = None
    return r


def report_md(name, r, bag):
    L = [f'# Teleop metrics: {name}', '']
    missing = []

    L += ['## Link (headset to bridge)', '']
    k = r['link']
    if k is None:
        missing.append(XR_TOPIC)
        L += [f'Not measured: no `{XR_TOPIC}` frames.', '']
    else:
        head = (f' (the headset\'s own frames were {f1(k["gap_max_headset_ms"])} ms apart '
                'then: about the same means the headset paused, much less means the link '
                'held frames)') if math.isfinite(k['gap_max_headset_ms']) else ''
        L += ['| | |', '|---|---|',
              f'| frames | {k["frames"]} over {k["span_s"]:.1f} s |',
              f'| rate | {k["rate_hz"]:.1f} frames/s (headset frame period '
              f'{f1(k["headset_period_ms"])} ms) |',
              f'| time between frames p50 / p95 / p99 | {f1(k["gap_p50_ms"])} / '
              f'{f1(k["gap_p95_ms"])} / {f1(k["gap_p99_ms"])} ms |',
              f'| worst gap | {f1(k["gap_max_ms"])} ms at {k["gap_max_at"] - r["t0"]:.1f} s |',
              f'| gaps over 50 ms | {k["gaps_over_50ms"]} |',
              f'| gaps over the {TIMEOUT_S * 1e3:.0f} ms input timeout | '
              f'{k["gaps_over_timeout"]} (each drops the clutch) |',
              f'| lost / repeated frames | {k["lost"]} / {k["repeats"]} |',
              f'| page restarts | {k["page_restarts"]} |', '']
        if head:
            L += [f'Worst gap{head}.', '']
    q = r['rtt']
    if q is None:
        L += [f'Round trip: not measured (no connected `{LINK_TOPIC}` report).', '']
    else:
        L += [f'Round trip page to bridge to page, from {q["reports"]} reports: median of the '
              f'p50s {f1(q["rtt_p50_ms"])} ms (one way about {f1(q["rtt_p50_ms"] / 2)} ms), '
              f'worst p95 {f1(q["rtt_p95_worst_ms"])} ms, worst single '
              f'{f1(q["rtt_max_ms"])} ms. The bridge rejected {q["rejected"]} frames.', '']

    L += ['## Still hand: the tracking noise', '']
    if k is None:
        L += ['Not measured: no headset frames.', '']
    elif not r['still']:
        L += [f'No stretch of {STILL_MIN_S:.0f} s with the hand within {STILL_TOL_M * 1e3:.0f} mm '
              '(tracked frames only). Rest the controller on its stand, or hold it still, '
              'and record again; or name a stretch with --still.', '']
    else:
        what = ('The stretch named with --still' if r['still_named'] else
                f'The longest stretches of {STILL_MIN_S:.0f} s or more with every axis within '
                f'{STILL_TOL_M * 1e3:.0f} mm (on the stand, or held still)')
        L += [f'{what}. Noise is the distance from a {NOISE_WINDOW_S:.1f} s running mean: '
              'what a smoothing filter would remove. Drift is how far that mean wandered on '
              'each axis: slow motion a filter should keep. A step is one frame to the next.',
              '', '| from | for | noise RMS | noise p95 | drift x / y / z | step p95 |',
              '|---|---|---|---|---|---|']
        for j in r['still']:
            drift = ' / '.join(f'{v:.1f}' for v in j['drift_mm'])
            L.append(f'| {j["start"] - r["t0"]:.1f} s | {j["duration_s"]:.1f} s | '
                     f'{j["noise_rms_mm"]:.2f} mm | {j["noise_p95_mm"]:.2f} mm | {drift} mm | '
                     f'{j["step_p95_mm"]:.2f} mm |')
        L.append('')

    L += ['## Following: target, equilibrium, arm', '']
    if r['arm'] is None:
        missing.append('a robot state (' + ' or '.join(STATE_TOPICS) + ', or --state)')
        L += ['Not measured: no robot state in the bag and no --state CSV.', '']
    else:
        L += [f'Arm from {r["arm_source"]}.', '']
        rows = []
        for key, what in (('lag_raw', "the hand's target (before the limits)"),
                          ('lag_eq', 'the published equilibrium')):
            g = r[key]
            if g is not None:
                note = ' (at the 1 s search limit: no clear delay)' if g['at_limit'] else ''
                rows.append(f'| {what} | {g["lag_ms"]:.0f} ms{note} | '
                            f'{g["rms_at_lag_mm"]:.1f} mm | {g["rms_at_zero_mm"]:.1f} mm | '
                            f'{g["moving_s"]:.1f} s |')
        if rows:
            L += ['How far behind the arm runs: the delay that best lines it up with each '
                  'command, over the time the command was moving.', '',
                  '| arm behind | delay | RMS off at that delay | RMS off with none '
                  '| judged over |',
                  '|---|---|---|---|---|'] + rows + ['']
            if r['lag_raw'] is not None and r['rtt'] is not None:
                total = r['lag_raw']['lag_ms'] + r['rtt']['rtt_p50_ms'] / 2
                L += [f'Hand to arm: about {total:.0f} ms (half the median round trip, then '
                      'the target to the arm).', '']
        else:
            L += ['Delay: not measured (the target did not move while the arm was recorded).',
                  '']
        d = r['lead']
        if d is not None:
            L += [f'The equilibrium led the arm by p50 {d["p50_mm"]:.1f} mm, p95 '
                  f'{d["p95_mm"]:.1f} mm, max {d["max_mm"]:.1f} mm ({d["n"]} equilibria).', '']
    c = r['cuts']
    if c is not None:
        unpaired = (f' {c["unpaired"]} raw targets had no equilibrium beside them: a target '
                    'the joint-limit veto keeps refusing publishes nothing after its first hold.'
                    if c['unpaired'] else '')
        L += [f'The limits cut {c["cut_fraction"] * 100:.1f} % of the {c["ticks"]} engaged ticks '
              f'(by more than {CUT_MIN_M * 1e3:.1f} mm): p95 {c["cut_p95_mm"]:.1f} mm, max '
              f'{c["cut_max_mm"]:.1f} mm.{unpaired}', '']
    elif bag['target_raw'] is None:
        missing.append(RAW_TOPIC)
    if r['engaged_s'] is not None:
        grabs = 'grab' if r['engagements'] == 1 else 'grabs'
        L += [f'Engaged {r["engaged_s"]:.1f} s in {r["engagements"]} {grabs}.', '']

    L += ['## Events and stopping', '']
    if not r['counts']:
        missing.append(FEEDBACK_TOPIC)
        L += [f'No `{FEEDBACK_TOPIC}` events.', '']
    else:
        L += [', '.join(f'{n} {c}' for n, c in sorted(r['counts'].items())), '']
        if r['stops']:
            L += ['The arm after each fault, release and stop: its speed at the event, then '
                  f'its travel until it moved under {STOP_SPEED_MPS * 1e3:.0f} mm/s. When the '
                  'headset frames had stopped before the event (a stale-input fault comes only '
                  'at the timeout), the last column adds the travel from the last frame until '
                  'the arm stopped: the coast the timeout allowed.', '',
                  '| at | event | reason | speed | travel | stopped after '
                  '| since the last frame |',
                  '|---|---|---|---|---|---|---|']
            for t, name, why, s, coast in r['stops']:
                since = '-' if coast is None else f'{coast["travel_mm"]:.1f} mm'
                if s is None:
                    L.append(f'| {t:.1f} s | {name} | {why} | - | - | no arm data | {since} |')
                else:
                    after = f'{s["stop_ms"]:.0f} ms' if s['stopped'] else \
                        f'still moving at {s["stop_ms"]:.0f} ms'
                    L.append(f'| {t:.1f} s | {name} | {why} | {s["speed_mps"] * 1e3:.0f} mm/s | '
                             f'{s["travel_mm"]:.1f} mm | {after} | {since} |')
            L.append('')

    L += control_md(r['control'])
    if missing:
        L += ['## Not in this bag', ''] + [f'- {m}' for m in missing] + ['']
    return '\n'.join(L)


def broken(t, y, gap_s=0.1):
    """t, y with a NaN wherever the samples stop for gap_s, so a line is not
    drawn across a stretch with nothing in it."""
    cut = np.flatnonzero(np.diff(t) > gap_s) + 1
    return np.insert(t, cut, np.nan), np.insert(y, cut, np.nan)


def control_md(h):
    L = ['## Control', '']
    if h is None:
        return L + ['Not measured: no robot state.', '']
    if h['all_zero']:
        L += [f'control_command_success_rate is 0 in all {h["samples"]} samples: a mock or '
              'simulated robot, which does not report it.', '']
    else:
        L += [f'control_command_success_rate over {h["samples"]} samples: min {h["min"]:.3f}, '
              f'mean {h["mean"]:.4f}; under 1.00 in {h["below_1"] * 100:.2f} %, under 0.95 in '
              f'{h["below_095"] * 100:.2f} %.', '']
    if 'rows' in h:
        L += [f'State rows in robot time: median {h["median_dt_ms"]:.2f} ms apart, '
              f'{h["rows_late"]} of {h["rows"]} more than 1.5 ms after the last, worst '
              f'{h["worst_dt_ms"]:.1f} ms.', '']
    return L


def plots(out, r, bag):
    """following.png and link.png; says which it wrote."""
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return ['plots skipped: matplotlib is not installed']
    plt.rcParams.update({'axes.edgecolor': INK_2, 'axes.labelcolor': INK, 'xtick.color': INK_2,
                         'ytick.color': INK_2, 'text.color': INK, 'axes.grid': True,
                         'grid.color': GRID, 'grid.linewidth': 0.8, 'font.size': 10,
                         'axes.spines.top': False, 'axes.spines.right': False,
                         'axes.axisbelow': True})
    wrote = []
    t0 = r['t0']
    series = {'target_raw': bag['target_raw'], 'eq': bag['eq'], 'arm': r['arm']}
    if bag['eq'] is not None and r['arm'] is not None:
        fig, axes = plt.subplots(3, 1, sharex=True, figsize=(11, 7.5))
        for a, ax in enumerate(axes):
            for key, label, colour, style, width in SERIES:
                d = series[key]
                if d is None:
                    continue
                if key == 'eq':  # the controller holds an equilibrium until the next
                    ax.step(d['t'] - t0, d['pos'][:, a] * 1e3, where='post', color=colour,
                            ls=style, lw=width, label=label)
                else:            # the raw target exists only while published
                    tt, yy = broken(d['t'] - t0, d['pos'][:, a] * 1e3)
                    ax.plot(tt, yy, color=colour, ls=style, lw=width, label=label)
            for t, name, *_ in r['stops']:
                if name == 'FAULT':
                    ax.axvline(t, color=CRITICAL, lw=1.0, ls=(0, (1, 2)))
            ax.set_ylabel(f'{"xyz"[a]} (mm)')
        handles, labels = axes[0].get_legend_handles_labels()
        if any(e[1] == 'FAULT' for e in r['stops']):
            handles.append(plt.Line2D([], [], color=CRITICAL, lw=1.0, ls=(0, (1, 2))))
            labels.append('fault')
        axes[0].legend(handles, labels, loc='lower left', bbox_to_anchor=(0, 1.02), ncol=4,
                       frameon=False)
        axes[-1].set_xlabel('time from the bag start (s)')
        fig.suptitle('Following: base frame', x=0.01, ha='left', fontsize=12)
        fig.tight_layout()
        fig.savefig(out / 'following.png', dpi=110, facecolor='white')
        plt.close(fig)
        wrote.append('following.png')
    k = r['link']
    if k is not None:
        fig, ax = plt.subplots(figsize=(8, 4))
        gaps = k['inter_arrival_ms']
        top = max(float(gaps.max()), TIMEOUT_S * 1e3 * 1.1)
        ax.hist(gaps, bins=np.linspace(0, top, 120), color=SERIES[0][2], rwidth=0.85)
        ax.set_yscale('log')
        for x, label, colour in ((GAP_S * 1e3, '50 ms gap', INK_2),
                                 (TIMEOUT_S * 1e3, 'input timeout', CRITICAL)):
            ax.axvline(x, color=colour, lw=1.2, ls=(0, (4, 2)))
            ax.text(x, 1.0, f' {label}', transform=ax.get_xaxis_transform(), va='top',
                    ha='left', color=INK, fontsize=9)
        ax.set_xlabel('time between headset frames at the bridge (ms)')
        ax.set_ylabel('frames (log)')
        ax.set_title(f'Link: {k["frames"]} frames, {k["rate_hz"]:.1f} frames/s', loc='left')
        fig.tight_layout()
        fig.savefig(out / 'link.png', dpi=110, facecolor='white')
        plt.close(fig)
        wrote.append('link.png')
    return wrote


def main(argv=None):
    ap = argparse.ArgumentParser(description='The numbers in a teleop bag, for the build log.')
    ap.add_argument('bags', nargs='*', type=pathlib.Path,
                    help='rosbag2 directories; none with --state reports only the FCI timing')
    ap.add_argument('--state', type=pathlib.Path,
                    help="state_recorder's 1 kHz CSV for the arm and the control timing")
    ap.add_argument('--still', type=float, nargs=2, metavar=('T0', 'T1'),
                    help='measure the hand jitter over this stretch (s from the bag start)')
    ap.add_argument('--out', type=pathlib.Path,
                    help='where to write (default: BAG_metrics beside each bag)')
    args = ap.parse_args(argv)
    if args.out is not None and len(args.bags) > 1:
        ap.error('--out takes one bag')
    if not args.bags and args.state is None:
        ap.error('give a bag, or --state alone for the FCI timing')
    state = read_state_csv(args.state) if args.state else None
    if not args.bags:  # the controller-timing check: no teleop needed
        print('\n'.join([f'# FCI timing: {args.state.name}', '']
                        + control_md(control_health(state['success'], state['robot_time']))))
        return 0
    status = 0
    for path in args.bags:
        if not (path / 'metadata.yaml').is_file():
            print(f'{path}: not a rosbag2 directory (no metadata.yaml)', file=sys.stderr)
            status = 1
            continue
        bag = read_bag(path)
        if bag['t0'] is None or not ({XR_TOPIC, EQ_TOPIC, FEEDBACK_TOPIC} & set(bag['topics'])):
            print(f'{path}: no teleop topics in this bag', file=sys.stderr)
            status = 1
            continue
        if state is not None and not (state['t'][0] < bag['t1'] and
                                      state['t'][-1] > bag['t0']):
            print(f'{args.state}: does not overlap {path} in time', file=sys.stderr)
            status = 1
            continue
        r = analyse(bag, state, args.still)
        out = args.out or path.parent / (path.resolve().name + '_metrics')
        out.mkdir(parents=True, exist_ok=True)
        text = report_md(path.resolve().name, r, bag)
        wrote = plots(out, r, bag)
        text += '\n' + '\n'.join(f'![{w}]({w})' if w.endswith('.png') else w
                                 for w in wrote) + '\n'
        (out / 'report.md').write_text(text)
        print(text)
        print(f'-> {out / "report.md"}')
    return status


if __name__ == '__main__':
    raise SystemExit(main())
