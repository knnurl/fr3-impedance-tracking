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

"""No-robot smoke test of teleop_node: the real node in a fake FR3 cell.

    python3 fr3_teleop/test/teleop_smoke.py          # colcon test runs it
    python3 fr3_teleop/test/teleop_smoke.py --gdb    # backtrace if the node dies

It fakes everything teleop_node talks to: the controller manager, the
impedance controller's parameters and transition events, the robot state,
TRACK's and GRIP's status, and a headset publishing XrInput at 72 Hz from a
yaw the node has to calibrate out. The fake arm is the controller's own
equilibrium slewing at the controller's slew, followed through the spring
with Coulomb friction: it rests up to F/k short (6.5 N breakaway), as the
FR3 does. It has no spring lag or overshoot, so its coast numbers are the
node's decisions plus friction, not the real arm's stopping distance.

It drives START (and its refusals: no input, a held grip, gains too soft
for friction, TRACK or GRIP running), calibration, the clutch, and every
fault the build plan's M4 names (a frozen pose, dropped messages, a burst
after a stall, a jumped pose, an unplugged cable), plus a lost controller,
a hidden session, a recentre, a new XR session, the lead and box clamps, a
joint-limit veto, a stale robot state, TRACK starting mid-session, a buzz,
the controller leaving ACTIVE and STOP. Faults that must hold are injected
while the arm slides with the target ~60 mm ahead, and judged by the arm:
one hold where it is, then silence, and a bounded coast. Every equilibrium
published is checked for the base frame and the orientation START set.

ISOLATED: it always runs on ROS_DOMAIN_ID 86 with a loopback-only DDS config
of its own, re-executing itself if started anywhere else, so it cannot see
or be seen by a live cell on domain 0. Exit code 0 only if every check passes.
"""

import math
import os
import subprocess
import sys
import tempfile
import threading
import time

DOMAIN = '86'
HERE = os.path.dirname(os.path.abspath(__file__))
PARAMS_YAML = os.path.normpath(os.path.join(HERE, '..', '..', 'fr3_cell', 'config',
                                            'fr3_params.yaml'))
try:
    from ament_index_python.packages import get_package_prefix
    NODE = os.path.join(get_package_prefix('fr3_teleop'), 'lib', 'fr3_teleop', 'teleop_node')
except Exception:                                          # noqa: BLE001 - reported at start
    NODE = ''
LO_ONLY = """<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS xmlns="https://cdds.io/config"><Domain id="any">
  <General><Interfaces><NetworkInterface name="lo"/></Interfaces>
    <AllowMulticast>false</AllowMulticast></General>
  <Discovery><ParticipantIndex>auto</ParticipantIndex>
    <MaxAutoParticipantIndex>40</MaxAutoParticipantIndex>
    <Peers><Peer address="localhost"/></Peers></Discovery>
</Domain></CycloneDDS>
"""

if os.environ.get('ROS_DOMAIN_ID') != DOMAIN or not os.environ.get('_FR3_TELEOP_SMOKE'):
    fd, xml = tempfile.mkstemp(suffix='.xml', prefix='fr3_teleop_smoke_dds_')
    with os.fdopen(fd, 'w') as f:
        f.write(LO_ONLY)
    os.environ.update(ROS_DOMAIN_ID=DOMAIN, ROS_LOCALHOST_ONLY='0', _FR3_TELEOP_SMOKE='1',
                      RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
                      CYCLONEDDS_URI='file://' + xml)
    os.execv(sys.executable, [sys.executable] + sys.argv)

import numpy as np  # noqa: E402  (after the re-exec, so rclpy sees the isolated env)
import rclpy  # noqa: E402
import yaml  # noqa: E402
from controller_manager_msgs.msg import ControllerState  # noqa: E402
from controller_manager_msgs.srv import ListControllers  # noqa: E402
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue  # noqa: E402
from fr3_teleop.msg import TeleopFeedback, XrInput  # noqa: E402
from franka_msgs.action import Grasp, Move  # noqa: E402
from franka_msgs.msg import FrankaRobotState  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from lifecycle_msgs.msg import State, TransitionEvent  # noqa: E402
from rcl_interfaces.srv import SetParameters  # noqa: E402
from rclpy.action import ActionServer, CancelResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Empty, Float64  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

IMP = 'cartesian_impedance_stroke_controller'
PARAMS = yaml.safe_load(open(PARAMS_YAML))['/**']['ros__parameters']
OPERATOR_GAINS = [150.0, 150.0, 800.0]       # the controller's own defaults: too soft for teleop
COMMISSION = [300.0, 300.0, 800.0]           # the panel's commission preset
FRICTION_N = 6.5                             # the fake arm's breakaway at the TCP, N
FRICTION_NM = 0.6                            # and its wrist's, Nm
BASE = PARAMS['BASE_FRAME_ID']
TOOL_DOWN = (1.0, 0.0, 0.0, 0.0)             # x, y, z, w: the tool pointing down
OPERATOR_SLEW = 0.05                         # what the fake controller starts with
OPERATOR_ZETA = 1.0                          # above the teleop cap on purpose
TELEOP_SLEW = PARAMS['teleop_setpoint_slew_mps']
TELEOP_SLEW_RPS = PARAMS['teleop_setpoint_slew_rps']
SPEED_LEVELS = PARAMS['teleop_speed_levels_mps']
SPEED_MAX = SPEED_LEVELS[-1]
SPEED_REPEAT_S = PARAMS['teleop_speed_repeat_s']
FINE_SCALE = PARAMS['teleop_fine_scale']
SWIVEL_MAX = PARAMS['teleop_swivel_max_rps']
SCALE = PARAMS['teleop_scale']
BOX_X = [0.20, 0.55]                         # the panel's box for this run: x max near the arm

# WebXR (x right, y up, z toward the viewer) to the base, for a headset that
# faced 0.6 rad off the robot's +X when the session began: teleop_law.hpp's
# xr_axes_to_base and base_from_xr, written out again so the test does not
# trust the code it checks.
R_AXES = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
YAW = 0.6


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


XR_FROM_BASE = (rz(-YAW) @ R_AXES).T
HAND0 = np.array([0.1, 1.2, -0.3])           # somewhere in the XR space


def quat_angle_deg(a, b):
    return math.degrees(2.0 * math.acos(min(1.0, abs(float(np.dot(a, b))))))


# Quaternions as (x, y, z, w), written out here rather than taken from tf2.
def q_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw,
                     aw * bw - ax * bx - ay * by - az * bz])


def q_about(axis, rad):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    return np.append(axis * math.sin(rad / 2.0), math.cos(rad / 2.0))


def q_toward(a, b, max_rad):
    """a turned toward b along the shortest way, by at most max_rad."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    if np.dot(a, b) < 0.0:
        b = -b
    half = math.acos(min(1.0, float(np.dot(a, b))))
    if 2.0 * half <= max_rad or half < 1e-12:
        return b
    t = max_rad / (2.0 * half)
    return (math.sin((1.0 - t) * half) * a + math.sin(t * half) * b) / math.sin(half)


class Cell(Node):
    """The arm and its state. The controller slews its own equilibrium (xd)
    toward the published target; the arm follows xd through the spring and
    sticks until the spring pulls harder than the breakaway, so it rests up
    to F/k short along each axis. The tool points down, so the tool-frame
    stiffness axes lie along the base axes."""

    def __init__(self, ctl):
        super().__init__('fake_cell')
        self.ctl = ctl
        self.lock = threading.Lock()
        self.ee = np.array([0.45, 0.0, 0.35])
        self.xd = self.ee.copy()                 # the controller's slewed equilibrium
        self.quat = list(TOOL_DOWN)
        self.rot_on = False                      # M6: the wrist follows the equilibrium's turn
        self.qd = None                           # the controller's slewed orientation
        self.eq_q = None
        self.max_rot_lead = 0.0                  # largest angle(eq, wrist) seen on arrival, deg
        self.eq = None
        self.eq_count = 0
        self.f_ext = np.zeros(3)                 # the last external force reported
        self.eq_log = []                         # (t, target, quat, frame_id, arm at arrival)
        self.raw_log = []                        # (t, the hand target before the limits, frame)
        self.max_lead = 0.0                      # largest |eq - arm| seen on arrival
        self.state_on = True
        self.nan_pose = False                    # report a non-finite position
        self.buzz_nm = 0.0
        self.wall_z = None                       # a table: the arm cannot go below it
        self.f_extra = np.zeros(3)               # an external force besides the table, N
        self.t_last = time.monotonic()
        self.q = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]   # FR3 ready pose
        self.dq = [0.0] * 7
        self.state_pub = self.create_publisher(
            FrankaRobotState, PARAMS['tracking_state_topic'], 1)
        self.create_subscription(PoseStamped, PARAMS['equilibrium_topic'], self._eq, 10)
        self.create_subscription(PoseStamped, '/teleop_node/target_raw', self._raw, 10)
        self.transition_pub = self.create_publisher(
            TransitionEvent, f'/{IMP}/transition_event', 10)
        self.create_timer(0.01, self._arm)

    def _eq(self, msg):
        p, o = msg.pose.position, msg.pose.orientation
        with self.lock:
            self.eq = np.array([p.x, p.y, p.z])
            self.eq_q = np.array([o.x, o.y, o.z, o.w])
            self.max_rot_lead = max(self.max_rot_lead, quat_angle_deg(self.eq_q, self.quat))
            self.eq_count += 1
            self.max_lead = max(self.max_lead, float(np.linalg.norm(self.eq - self.ee)))
            self.eq_log.append((time.monotonic(), self.eq.copy(), (o.x, o.y, o.z, o.w),
                                msg.header.frame_id, self.ee.copy()))

    def _raw(self, msg):
        p = msg.pose.position
        with self.lock:
            self.raw_log.append((time.monotonic(), np.array([p.x, p.y, p.z]),
                                 msg.header.frame_id))

    def raws(self):
        with self.lock:
            return len(self.raw_log)

    def raw_since(self, n):
        with self.lock:
            return self.raw_log[n:]

    def _arm(self):
        slew = self.ctl.slew()
        slew_rps = self.ctl.slew_rps()
        k = self.ctl.k_pos()
        k_rot = self.ctl.k_rot()
        now = time.monotonic()
        with self.lock:
            dt, self.t_last = now - self.t_last, now
            if self.eq is not None:
                d = self.eq - self.xd
                n = np.linalg.norm(d)
                step = slew * dt        # by elapsed time: a late callback catches up
                self.xd = self.eq.copy() if n <= step else self.xd + d * (step / n)
            for i in range(3):
                band = FRICTION_N / k[i]
                gap = self.xd[i] - self.ee[i]
                if abs(gap) > band:
                    self.ee[i] = self.xd[i] - math.copysign(band, gap)
            # On the table the spring presses the arm into it: the estimate
            # reads that push (the arm's on the world), as the FR3's does.
            f_ext = self.f_extra.copy()
            if self.wall_z is not None and self.ee[2] <= self.wall_z:
                self.ee[2] = self.wall_z
                f_ext[2] += min(0.0, k[2] * (self.xd[2] - self.ee[2]))
            if self.rot_on and self.eq_q is not None:
                # The controller slews its orientation; the wrist sticks until
                # the spring beats friction, as for position.
                self.qd = q_toward(self.quat if self.qd is None else self.qd, self.eq_q,
                                   slew_rps * dt)
                band = FRICTION_NM / min(k_rot)
                if math.radians(quat_angle_deg(self.qd, self.quat)) > band:
                    self.quat = list(q_toward(self.qd, self.quat, band))
            ee, on = self.ee.copy(), self.state_on
            self.f_ext = f_ext
            q, dq = list(self.q), list(self.dq)
        if not on:
            return
        state = FrankaRobotState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.o_t_ee.header.frame_id = 'fr3_link0'
        state.o_t_ee.pose.position.x, state.o_t_ee.pose.position.y, \
            state.o_t_ee.pose.position.z = map(float, ee)
        if self.nan_pose:
            state.o_t_ee.pose.position.x = math.nan
        o = state.o_t_ee.pose.orientation
        o.x, o.y, o.z, o.w = self.quat
        w = state.o_f_ext_hat_k.wrench.force
        w.x, w.y, w.z = map(float, f_ext)
        tau = [0.2, -21.0, 0.4, 14.0, 0.6, 2.1, 0.1]
        tau[0] += self.buzz_nm * math.sin(2 * math.pi * 40.0 * time.monotonic())
        state.measured_joint_state.effort = tau
        state.measured_joint_state.position = q
        state.measured_joint_state.velocity = dq
        self.state_pub.publish(state)

    def pos(self):
        with self.lock:
            return self.ee.copy()

    def eqs(self):
        with self.lock:
            return self.eq_count

    def target(self):
        with self.lock:
            return None if self.eq is None else self.eq.copy()

    def wrist(self):
        with self.lock:
            return np.array(self.quat), (None if self.eq_q is None else self.eq_q.copy())

    def log_since(self, n):
        with self.lock:
            return self.eq_log[n:]


class Controller(Node):
    """The impedance controller's parameter surface."""

    def __init__(self):
        super().__init__(IMP)
        self.declare_parameter('float_mode', False)
        self.declare_parameter('k_pos_tool', OPERATOR_GAINS)
        self.declare_parameter('k_rot_tool', [10.0, 10.0, 20.0])
        self.declare_parameter('damping_ratio', OPERATOR_ZETA)
        self.declare_parameter('setpoint_slew_mps', OPERATOR_SLEW)
        self.declare_parameter('setpoint_slew_rps', 0.5)
        self.swivel_lock = threading.Lock()
        self.swivels = []
        self.create_subscription(Float64, PARAMS['teleop_swivel_topic'], self._swivel, 10)

    def slew(self):
        return float(self.get_parameter('setpoint_slew_mps').value)

    def zeta(self):
        return float(self.get_parameter('damping_ratio').value)

    def k_pos(self):
        return list(self.get_parameter('k_pos_tool').value)

    def slew_rps(self):
        return float(self.get_parameter('setpoint_slew_rps').value)

    def k_rot(self):
        return list(self.get_parameter('k_rot_tool').value)

    def _swivel(self, m):
        with self.swivel_lock:
            self.swivels.append(m.data)

    def swivel(self):
        """(how many swivel rates have arrived, the last one or None)."""
        with self.swivel_lock:
            return len(self.swivels), (self.swivels[-1] if self.swivels else None)


class Hand(Node):
    """The Franka Hand's actions and width, as franka_gripper serves them.

    Records every goal; the fingers move in 0.3 s (3 s when slow, so a goal
    can be caught in flight); a cancel stops them where they are; fail makes
    the next goal abort with that error. part is what sits between the
    fingers: a grasp stops at its width (0: nothing there).
    """

    def __init__(self):
        super().__init__('franka_gripper')
        self.lock = threading.Lock()
        self.width = 0.08
        self.part = 0.04
        self.fail = ''
        self.slow = False
        self.silent = False                  # no width on the topic: unknown
        self.goals = []
        self.cancelled = 0
        group = ReentrantCallbackGroup()
        accept = (lambda _goal: CancelResponse.ACCEPT)
        self.servers = [
            ActionServer(self, Grasp, PARAMS['teleop_grasp_action'], self._grasp,
                         cancel_callback=accept, callback_group=group),
            ActionServer(self, Move, PARAMS['teleop_move_action'], self._move,
                         cancel_callback=accept, callback_group=group)]
        self.js = self.create_publisher(JointState, PARAMS['teleop_gripper_states_topic'], 1)
        self.create_timer(1.0 / 15.0, self._publish_width, callback_group=group)

    def _publish_width(self):
        with self.lock:
            if self.silent:
                return
            half = self.width / 2.0
        self.js.publish(JointState(name=['fr3_finger_joint1', 'fr3_finger_joint2'],
                                   position=[half, half]))

    def _run(self, handle, target, result, feedback):
        with self.lock:
            w0, duration = self.width, 3.0 if self.slow else 0.3
        t0 = time.monotonic()
        while time.monotonic() - t0 < duration:
            if handle.is_cancel_requested:
                handle.canceled()
                with self.lock:
                    self.cancelled += 1
                return result(success=False, error='cancelled')
            with self.lock:
                self.width = w0 + (target - w0) * (time.monotonic() - t0) / duration
                handle.publish_feedback(feedback(current_width=self.width))
            time.sleep(0.02)
        with self.lock:
            self.width = target
            error, self.fail = self.fail, ''
        if error:
            handle.abort()
            return result(success=False, error=error)
        handle.publish_feedback(feedback(current_width=target))
        handle.succeed()
        return result(success=True, error='')

    def _grasp(self, handle):
        g = handle.request
        with self.lock:
            self.goals.append(('grasp', g.width, g.force, g.epsilon.inner, g.epsilon.outer))
            part = self.part
        return self._run(handle, part, Grasp.Result, Grasp.Feedback)

    def _move(self, handle):
        g = handle.request
        with self.lock:
            self.goals.append(('move', g.width, g.speed))
        return self._run(handle, g.width, Move.Result, Move.Feedback)

    def asked(self):
        with self.lock:
            return list(self.goals)


class ControllerManager(Node):
    def __init__(self):
        super().__init__('controller_manager')
        self.create_service(ListControllers, '~/list_controllers', self._list)

    def _list(self, _req, res):
        res.controller = [ControllerState(name=IMP, state='active')]
        return res


class Headset(Node):
    """The bridge's output: the right controller at 72 Hz, stamped on arrival.

    The page's side of the protocol is faked too: a random XR session id, a
    frame counter, the headset clock, an analog grip with a press count, and
    the session's visibility.
    """

    def __init__(self):
        super().__init__('fake_headset')
        self.lock = threading.Lock()
        self.hand = HAND0.copy()
        self.q = np.array([0.0, 0.0, 0.0, 1.0])  # the hand's orientation, XR axes
        self.trigger = 0.0
        self.a = False
        self.b = False
        self.stick_x = 0.0                       # the right stick, sideways: the elbow
        self.left_y = 0.0                        # the left stick, up/down: the height
        self.left_x = 0.0                        # and sideways: the twist, or the Hand's jog
        self.left_grip = 0.0                     # the left grip: held, x jogs the Hand
        self.left_btn_y = False                  # Y: EPISODE
        self.stick = 0.0                         # -1 up, +1 down, as WebXR
        self.offset = np.zeros(3)                # a tracking shift on top of the hand
        self.squeeze = False
        self.presses = 0
        self.tracked = True
        self.visibility = 'visible'
        self.session = 4242
        self.resets = 0
        self.on = False
        self.resend = False                  # True: re-send the last frame, same seq
        self.seq = 0
        self.last = None
        self.pub = self.create_publisher(XrInput, PARAMS['teleop_input_topic'], 10)
        self.create_timer(1.0 / 72.0, self._frame)

    def _msg(self, hand, squeeze, sent_s=None):
        m = XrInput()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'xr_local'
        self.seq += 1
        m.xr_session = self.session
        m.seq = self.seq
        m.headset_time_ms = (time.monotonic() if sent_s is None else sent_s) * 1000.0
        m.grip.position.x, m.grip.position.y, m.grip.position.z = map(float, hand)
        (m.grip.orientation.x, m.grip.orientation.y, m.grip.orientation.z,
         m.grip.orientation.w) = map(float, self.q)
        m.trigger = float(self.trigger)
        m.button_a = bool(self.a)
        m.thumbstick_y = float(self.stick)
        m.button_b = bool(self.b)
        m.thumbstick_x = float(self.stick_x)
        m.left_present = True
        m.left_thumbstick_y = float(self.left_y)
        m.left_thumbstick_x = float(self.left_x)
        m.left_squeeze = float(self.left_grip)
        m.left_button_y = bool(self.left_btn_y)
        m.tracked = self.tracked
        m.squeeze = 1.0 if squeeze else 0.0
        m.squeeze_presses = self.presses
        m.space_resets = self.resets
        m.visibility = self.visibility
        return m

    def _frame(self):
        with self.lock:
            if not self.on:
                return
            if self.resend and self.last is not None:
                msg = self.last                    # same seq, restamped by the bridge
                msg.header.stamp = self.get_clock().now().to_msg()
            else:
                msg = self._msg(self.hand + self.offset, self.squeeze)
            self.last = msg
        self.pub.publish(msg)

    def burst(self, path, squeeze):
        """A backlog flushed at once after a stall: frames the headset sent
        during the stall, each stamped as it arrives."""
        now = time.monotonic()
        for i, hand in enumerate(path):
            with self.lock:
                msg = self._msg(hand, squeeze, sent_s=now - (len(path) - i) / 72.0)
            self.pub.publish(msg)


class Operator(Node):
    """What the panel does: the box, START / STOP and the latched status."""

    def __init__(self):
        super().__init__('smoke_operator')
        self.status = {}
        self.level = None
        self.events = []                         # TeleopFeedback codes, in order
        self.create_subscription(TeleopFeedback, '/teleop_node/feedback',
                                 lambda m: self.events.append(m.event), 10)
        self.episode_asks = 0                    # Y presses teleop_node passed to the panel
        self.create_subscription(Empty, '/teleop_node/episode_toggle', self._episode, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(DiagnosticStatus, '/teleop_node/status', self._status, latched)
        self.track_pub = self.create_publisher(
            DiagnosticStatus, PARAMS['teleop_track_status_topic'], latched)
        self.grip_pub = self.create_publisher(
            DiagnosticStatus, PARAMS['teleop_grip_status_topic'], latched)
        self.start = self.create_client(Trigger, '/teleop_node/start_teleop')
        self.stop = self.create_client(Trigger, '/teleop_node/stop_teleop')
        self.params = self.create_client(SetParameters, '/teleop_node/set_parameters')
        self.haptics = []                        # the right controller's vibration levels
        self.create_subscription(Float64, '/teleop_node/haptic',
                                 lambda m: self.haptics.append(m.data), 10)

    def _episode(self, _):
        self.episode_asks += 1

    def _status(self, msg):
        self.status = {kv.key: kv.value for kv in msg.values}
        self.level = msg.level

    def state(self):
        return self.status.get('state'), self.status.get('reason', '')

    def other(self, pub, state):
        """TRACK's or GRIP's latched ~/status, as those nodes publish it."""
        pub.publish(DiagnosticStatus(values=[KeyValue(key='state', value=state)]))


def main():
    uri = os.environ.get('CYCLONEDDS_URI', '')
    if os.environ.get('ROS_DOMAIN_ID') != DOMAIN or 'fr3_teleop_smoke_dds_' not in uri:
        print('refusing: not on the isolated smoke-test domain')
        return 2
    print(f'isolated: ROS_DOMAIN_ID={DOMAIN}, loopback-only DDS ({uri[7:]})')
    if not os.path.exists(NODE):
        print(f'teleop_node not built: {NODE}')
        return 2
    log_dir = tempfile.mkdtemp(prefix='fr3_teleop_smoke_')
    cmd = [NODE, '--ros-args', '--params-file', PARAMS_YAML]
    if '--gdb' in sys.argv:
        cmd = ['gdb', '-q', '-batch', '-ex', 'run', '-ex', 'bt', '--args'] + cmd

    rclpy.init()
    ctl = Controller()
    cell, cm, hs, op, hand = Cell(ctl), ControllerManager(), Headset(), Operator(), Hand()
    executor = MultiThreadedExecutor(num_threads=8)
    for n in (cell, ctl, cm, hs, op, hand):
        executor.add_node(n)
    threading.Thread(target=executor.spin, daemon=True).start()
    node_log = open(os.path.join(log_dir, 'teleop_node.out'), 'w')
    node = subprocess.Popen(cmd, stdout=node_log, stderr=subprocess.STDOUT)
    results = []

    def check(name, ok, detail=''):
        results.append(bool(ok))
        print(('PASS ' if ok else 'FAIL ') + name + (f'  [{detail}]' if detail else ''),
              flush=True)

    def wait_for(pred, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout and node.poll() is None and not pred():
            time.sleep(0.02)
        return pred()

    def call(client):
        fut = client.call_async(Trigger.Request())
        wait_for(fut.done, 25.0)
        return fut.result() if fut.done() else None

    def mode():
        return op.state()[0]

    def move(d_base, seconds):
        """The hand moves d_base metres in the room, in 10 ms steps."""
        with hs.lock:
            start = hs.hand.copy()
        end = start + XR_FROM_BASE @ np.asarray(d_base, float)
        n = max(1, int(seconds / 0.01))
        for i in range(1, n + 1):
            with hs.lock:
                hs.hand = start + (end - start) * (i / n)
            time.sleep(0.01)

    def grip(on):
        with hs.lock:
            if on and not hs.squeeze:
                hs.presses += 1                  # the page counts each press
            hs.squeeze = on
        time.sleep(0.1)

    def calibrate():
        for d in ([0.2, 0.0, 0.0], [0.0, 0.2, 0.15]):          # +X, then left and up
            grip(True)
            move(d, 0.6)
            grip(False)
            move([-v for v in d], 0.6)
        return wait_for(lambda: mode() == 'ready', 2)

    def still(seconds=0.5, tol=0.002):
        p0 = cell.pos()
        time.sleep(seconds)
        return np.linalg.norm(cell.pos() - p0) < tol, np.linalg.norm(cell.pos() - p0)

    def band(axis):
        """How far friction leaves the arm short along a base axis, m."""
        return FRICTION_N / ctl.k_pos()[axis]

    def rests_near_target():
        gap = cell.target() - cell.pos()
        return all(abs(gap[i]) <= band(i) + 0.001 for i in range(3)), gap

    def set_gains(k):
        ctl.set_parameters([Parameter('k_pos_tool', value=list(k))])

    def regrab():
        grip(False)
        grip(True)
        return wait_for(lambda: mode() == 'engaged', 1)

    direction = [1.0]

    def mid_move_fault(name, inject, detect, bound_m, clear, after_mode='ready'):
        """The hand races (0.5 m/s, a 0.25 m/s target against the 0.1 m/s
        slew), so the arm slides with the target ~60 mm ahead when the fault
        lands. Judged by the arm: the last equilibrium after the fault is a
        hold where the arm was, nothing follows it, and the arm stops within
        bound_m of where it was when the fault landed."""
        direction[0] = -direction[0]             # back and forth, to stay in the box
        mover = threading.Thread(target=move, args=([0.0, 0.3 * direction[0], 0.0], 0.6))
        mover.start()
        time.sleep(0.4)
        lead = float(np.linalg.norm(cell.target() - cell.pos()))
        p0, n0 = cell.pos(), cell.eqs()
        inject()
        seen = wait_for(detect, 1.0)
        mover.join()
        time.sleep(0.7)
        log = cell.log_since(n0)
        coast = float(np.linalg.norm(cell.pos() - p0))
        last = log[-1] if log else None
        hold = last is not None and float(np.linalg.norm(last[1] - last[4])) < 0.003
        quiet = last is not None and time.monotonic() - last[0] > 0.5
        check(f'{name} mid-move: one hold where the arm was, then silence, coast within '
              f'{bound_m * 1000:.0f} mm',
              seen and lead > 0.045 and hold and quiet and coast <= bound_m
              and mode() == after_mode,
              f'lead {lead * 1000:.0f} mm at the fault, coast {coast * 1000:.1f} mm, '
              f'hold {hold}, silent {quiet}, {len(log)} msgs, {op.state()}')
        clear()

    tick_bound = 0.006                           # one frame and one tick at the slew, plus slack
    stale_bound = TELEOP_SLEW * PARAMS['teleop_input_timeout_s'] + 0.010

    try:
        up = op.start.wait_for_service(timeout_sec=30) and wait_for(lambda: mode() == 'idle', 10)
        check('node up and idle', up, str(op.state()))
        op.other(op.track_pub, 'idle')
        op.other(op.grip_pub, 'idle')
        time.sleep(1.0)

        r = call(op.start)
        check('START refused with no headset input',
              r is not None and not r.success and 'no fresh headset input' in r.message,
              r.message if r else 'no reply')
        hs.on = True
        grip(True)
        r = call(op.start)
        check('START refused with the grip held',
              r is not None and not r.success and 'release the grip' in r.message,
              r.message if r else 'no reply')
        grip(False)

        req = SetParameters.Request()
        req.parameters = [Parameter('teleop_box_x_m', value=BOX_X).to_parameter_msg()]
        fut = op.params.call_async(req)
        wait_for(fut.done, 5)
        check('the panel box is set', fut.done() and fut.result().results[0].successful)

        # Gains friction would stall: the controller's own 150 N/m leaves the
        # arm ~43 mm short, over half the 60 mm lead cap.
        r = call(op.start)
        check('START refused at gains too soft for friction',
              r is not None and not r.success and 'too soft' in r.message
              and 'commission' in r.message, r.message if r else 'no reply')
        set_gains(COMMISSION)

        # One writer: not while TRACK runs or a grip sequence does.
        op.other(op.track_pub, 'tracking')
        time.sleep(0.3)
        r = call(op.start)
        check('START refused while TRACK runs',
              r is not None and not r.success and 'TRACK is running' in r.message,
              r.message if r else 'no reply')
        op.other(op.track_pub, 'idle')
        op.other(op.grip_pub, 'busy')
        time.sleep(0.3)
        r = call(op.start)
        check('START refused while a grip sequence runs',
              r is not None and not r.success and 'GRIP is running' in r.message,
              r.message if r else 'no reply')
        op.other(op.grip_pub, 'idle')
        cell.nan_pose = True
        time.sleep(0.3)
        r = call(op.start)
        check('START refused on a non-finite measured pose',
              r is not None and not r.success and 'not finite' in r.message,
              r.message if r else 'no reply')
        cell.nan_pose = False
        time.sleep(0.3)
        check('nothing published before the first START', cell.eqs() == 0 and cell.raws() == 0,
              f'{cell.eqs()} equilibria, {cell.raws()} raw targets')

        r = call(op.start)
        check('START succeeds', bool(r and r.success), r.message if r else 'no reply')
        check('teleop slew applied', abs(ctl.slew() - TELEOP_SLEW) < 1e-9, str(ctl.slew()))
        check('operator zeta capped at 0.5', abs(ctl.zeta() - 0.5) < 1e-9, str(ctl.zeta()))
        check('operator stiffness kept', ctl.k_pos() == COMMISSION, str(ctl.k_pos()))
        check('status calibrate_x', wait_for(lambda: mode() == 'calibrate_x', 2), str(op.state()))

        # Calibration never moves the arm.
        n0, r0, p0 = cell.eqs(), cell.raws(), cell.pos()
        check('calibration reaches ready', calibrate(), str(op.state()))
        check('nothing published while calibrating', cell.eqs() == n0 and cell.raws() == r0,
              f'{cell.eqs() - n0} equilibria, {cell.raws() - r0} raw targets')
        check('the arm did not move while calibrating', np.linalg.norm(cell.pos() - p0) < 1e-4)
        yaw = float(op.status.get('yaw_deg', 'nan'))
        check('the headset yaw is calibrated out', abs(yaw - math.degrees(YAW)) < 1.0,
              f'{yaw:.1f} deg, true {math.degrees(YAW):.1f}')

        # The clutch: hand motion in the room is scaled target motion, same
        # direction, and the arm rests within friction of the target.
        e0 = cell.target()
        grip(True)
        check('a press engages', wait_for(lambda: mode() == 'engaged', 1), str(op.state()))
        move([0.08, 0.0, 0.0], 1.0)
        time.sleep(1.0)
        d = cell.target() - e0
        check('80 mm of hand along +X is a 40 mm target along +X',
              abs(d[0] - 0.08 * SCALE) < 0.002 and abs(d[1]) < 0.002 and abs(d[2]) < 0.002,
              f'{d * 1000} mm')
        ok, gap = rests_near_target()
        check(f'and the arm rests within friction of it ({band(0) * 1000:.1f} mm at k_xy)', ok,
              f'gap {gap * 1000} mm')
        move([0.0, 0.0, 0.06], 0.6)
        time.sleep(1.0)
        d2 = cell.target() - e0
        check('and up is up', abs(d2[2] - 0.06 * SCALE) < 0.002, f'{d2 * 1000} mm')

        # Release mid-motion: the arm stops where it is, it does not coast to the target.
        # 0.2 m/s of target, twice the slew, long enough that the arm slides.
        p0 = cell.pos()
        move([0.0, 0.16, 0.0], 0.4)
        grip(False)
        lag = np.linalg.norm(cell.pos() - p0)
        ok, drift = still()
        check('release mid-move holds where the arm is',
              ok and mode() == 'ready' and lag > 0.005,
              f'drift {drift * 1000:.1f} mm after release, {lag * 1000:.0f} mm moved')

        # Re-grab with the hand somewhere else: no jump.
        move([0.0, -0.10, 0.0], 0.5)
        grip(True)
        ok, drift = still()
        check('re-grab elsewhere never jumps', ok and mode() == 'engaged',
              f'{drift * 1000:.1f} mm')

        # The arm settles 3 deg off START's orientation. Holds must keep
        # START's, or the wrist ratchets one clutch cycle at a time.
        with cell.lock:
            cell.quat = [math.sin(math.radians(91.5)), 0.0, 0.0, math.cos(math.radians(91.5))]
        n0 = cell.eqs()
        for _ in range(3):
            move([0.0, 0.02, 0.0], 0.2)
            grip(False)
            grip(True)
        time.sleep(0.3)
        worst = max((quat_angle_deg(e[2], TOOL_DOWN) for e in cell.log_since(n0)), default=99.0)
        check("holds keep START's orientation, not the arm's 3 deg tilt", worst < 0.1,
              f'worst {worst:.2f} deg over {cell.eqs() - n0} msgs')
        with cell.lock:
            cell.quat = list(TOOL_DOWN)

        # Faults that must hold, each injected mid-move.
        def stop_frames():
            hs.on = False

        def resume_frames():
            hs.on = True
            time.sleep(0.2)
            regrab()

        mid_move_fault('frames stop', stop_frames, lambda: 'stale' in op.state()[1],
                       stale_bound, resume_frames)

        def jump():
            with hs.lock:
                hs.offset = hs.offset + XR_FROM_BASE @ np.array([0.0, 0.3, 0.0])

        mid_move_fault('a jumped pose', jump, lambda: 'jumped' in op.state()[1], tick_bound,
                       regrab)

        def lose():
            hs.tracked = False

        def find():
            hs.tracked = True
            regrab()

        mid_move_fault('a lost controller', lose, lambda: 'not tracked' in op.state()[1],
                       tick_bound, find)

        def hide():
            with hs.lock:
                hs.visibility = 'visible-blurred'

        def show():
            with hs.lock:
                hs.visibility = 'visible'
            regrab()

        mid_move_fault('a hidden XR session', hide, lambda: 'not showing' in op.state()[1],
                       tick_bound, show)

        def stop_joint():
            with cell.lock:
                cell.q[1], cell.dq[1] = -1.70, -0.10

        def clear_joint():
            with cell.lock:
                cell.q[1], cell.dq[1] = -0.785, 0.0

        mid_move_fault('a joint at its stop', stop_joint, lambda: 'J2' in op.state()[1],
                       tick_bound, clear_joint, after_mode='engaged')
        time.sleep(1.5)            # the hand moved on while vetoed: let the arm catch up first
        e0 = cell.target()
        move([0.0, 0.0, 0.02], 0.2)
        time.sleep(0.5)
        check('it drives again once the joint is clear, still engaged',
              abs(cell.target()[2] - e0[2] - 0.01) < 0.002 and op.level == DiagnosticStatus.OK
              and mode() == 'engaged',
              f'{(cell.target()[2] - e0[2]) * 1000:.1f} mm, {op.state()}')

        # The burst after a stall: the backlog arrives at once, grip still held.
        hs.on = False
        wait_for(lambda: 'stale' in op.state()[1], 1.0)
        n0, p0 = cell.eqs(), cell.pos()
        with hs.lock:
            start = hs.hand.copy()
        path = [start + hs.offset + XR_FROM_BASE @ np.array([0.0, 0.01 * i, 0.0])
                for i in range(1, 16)]
        hs.burst(path, True)
        with hs.lock:
            hs.hand = path[-1] - hs.offset
        hs.on = True
        time.sleep(0.5)
        check('a burst of old poses after a stall moves nothing',
              cell.eqs() == n0 and np.linalg.norm(cell.pos() - p0) < 1e-4 and mode() == 'ready',
              f'{cell.eqs() - n0} msgs, {op.state()}')
        grip(False)
        grip(True)
        ok, drift = still()
        check('release and press re-engages without a jump', ok and mode() == 'engaged',
              f'{drift * 1000:.1f} mm, {op.state()}')

        # A dropped frame here and there is not a fault: 150 ms gaps under the 250 ms heartbeat.
        for _ in range(3):
            hs.on = False
            time.sleep(0.15)
            hs.on = True
            time.sleep(0.2)
        check('short gaps under the heartbeat do not drop the clutch', mode() == 'engaged',
              str(op.state()))

        # The same gaps with the hand moving at 0.6 m/s: 90 mm between two
        # frames is a hand, judged against headset time, not a jump.
        p0 = cell.pos()
        mover = threading.Thread(target=move, args=([0.0, 0.30, 0.0], 0.5))
        mover.start()
        for _ in range(2):
            time.sleep(0.08)
            hs.on = False
            time.sleep(0.15)
            hs.on = True
        mover.join()
        time.sleep(0.3)
        check('a hand moving through short gaps keeps the clutch',
              mode() == 'engaged' and 'jumped' not in op.state()[1]
              and cell.pos()[1] - p0[1] > 0.02,
              f'{op.state()}, arm moved {(cell.pos()[1] - p0[1]) * 1000:.0f} mm')
        move([0.0, -0.30, 0.0], 0.6)
        time.sleep(1.0)

        # A bridge or page that re-sends its last frame: same seq, fresh
        # stamps. Only new frames keep the heartbeat alive.
        faults0 = op.events.count(TeleopFeedback.FAULT)
        hs.resend = True
        resent = wait_for(lambda: 'stale' in op.state()[1], 1.0)
        ok, drift = still()
        check('a resent frame does not keep the heartbeat alive',
              resent and mode() == 'ready' and ok, f'{op.state()}, drift {drift * 1000:.1f} mm')
        faults = op.events.count(TeleopFeedback.FAULT) - faults0
        check('a continuing stall is one fault event, not one per tick', faults == 1,
              f'{faults} FAULT events')
        hs.resend = False
        regrab()

        # The lead cap: the hand races ahead of a slew-limited arm.
        e0, r0, n0 = cell.target(), cell.raws(), cell.eqs()
        with cell.lock:
            cell.max_lead = 0.0
        move([0.0, -0.4, 0.0], 0.4)              # 1 m/s of hand: 0.5 m/s of target
        time.sleep(3.0)
        d = cell.target() - e0
        # ~/target_raw is the hand's ask: the full 200 mm while the published
        # target is still held near the arm by the lead cap.
        raws = cell.raw_since(r0)
        far = next((e for e in raws if np.linalg.norm(e[1] - e0) >= 0.195), None)
        eq_then = [e for e in cell.log_since(n0) if far is not None and e[0] <= far[0] + 0.005]
        lead_then = np.linalg.norm(eq_then[-1][1] - e0) if eq_then else math.nan
        check("the raw target shows the hand's ask that the lead cap cut",
              far is not None and lead_then < 0.15,
              f'raw reached {max((np.linalg.norm(e[1] - e0) for e in raws), default=0) * 1000:.0f}'
              f' mm while the target was {lead_then * 1000:.0f} mm out')
        # Judged by the arm on every equilibrium it receives, not by the node's
        # own status. 1 mm of slack: the arm moves between the node's read and here.
        check('the target never leads the arm by more than 60 mm',
              45.0 < cell.max_lead * 1000 <= 61.0, f'max lead {cell.max_lead * 1000:.1f} mm')
        ok, gap = rests_near_target()
        check('and the target still ends where the hand says, the arm within friction of it',
              abs(d[1] - (-0.4 * SCALE)) < 0.002 and ok,
              f'{d[1] * 1000:.1f} mm in y, gap {gap * 1000} mm')

        # The box: the panel's x max is 0.55 m. Backing off the wall moves the
        # target at once: what the box cut is not kept in the mapping.
        # The reason shows only while the hand pushes past the wall (the cut
        # moves the anchor), so judge the published target and the clamp event.
        clamps0 = op.events.count(TeleopFeedback.CLAMP_ON)
        r0, n0 = cell.raws(), cell.eqs()
        move([0.3, 0.0, 0.0], 0.6)
        boxed = op.events.count(TeleopFeedback.CLAMP_ON) > clamps0
        past = max((e[1][0] for e in cell.raw_since(r0)), default=math.nan)
        eq_max = max((e[1][0] for e in cell.log_since(n0)), default=math.nan)
        check('the raw target shows the push past the wall that the box cut',
              past > BOX_X[1] + 0.001 and eq_max <= BOX_X[1] + 1e-6,
              f'raw x up to {past:.4f} m, published x up to {eq_max:.4f} m')
        time.sleep(1.5)
        x_eq = cell.target()[0]
        check('the box holds the target at the wall, the arm within friction of it',
              boxed and abs(x_eq - BOX_X[1]) < 1e-6
              and BOX_X[1] - cell.pos()[0] <= band(0) + 0.001,
              f'target x {x_eq:.4f} m, arm x {cell.pos()[0]:.4f} m, {op.state()}')
        move([-0.04, 0.0, 0.0], 0.3)
        time.sleep(0.3)
        check('40 mm of hand back off the wall moves the target 20 mm back at once',
              abs(cell.target()[0] - (BOX_X[1] - 0.04 * SCALE)) < 0.002,
              f'target x {cell.target()[0]:.4f} m')
        move([-0.26, 0.0, 0.0], 0.6)
        time.sleep(1.0)

        # A stale robot state: nothing can be published, the clutch drops.
        n0 = cell.eqs()
        cell.state_on = False
        lost = wait_for(lambda: 'robot state stale' in op.state()[1], 1.0)
        time.sleep(0.2)
        n1 = cell.eqs()
        time.sleep(0.3)
        cell.state_on = True
        time.sleep(0.3)
        check('a stale robot state publishes nothing and drops the clutch',
              lost and cell.eqs() == n1 and mode() == 'ready',
              f'{cell.eqs() - n0} msgs, {op.state()}')
        regrab()

        # A recentre, mid-move: hold, and the yaw must be found again.
        def recentre():
            hs.resets += 1

        mid_move_fault('a recentre', recentre, lambda: mode() == 'calibrate_x', tick_bound,
                       lambda: None, after_mode='calibrate_x')
        check('the recentre asks for calibration', 'recentred' in op.state()[1], str(op.state()))
        grip(False)
        check('recalibration works', calibrate(), str(op.state()))

        # VR left and re-entered (or the page reloaded): a new XR session
        # with the reset count unchanged. The old yaw must not survive it.
        grip(True)
        with hs.lock:
            hs.session += 1
        renewed = wait_for(lambda: mode() == 'calibrate_x', 1.0)
        check('a new XR session asks for calibration again',
              renewed and 'new headset session' in op.state()[1], str(op.state()))
        grip(False)
        check('and calibrates again', calibrate(), str(op.state()))

        # TRACK started from the command line mid-session: teleop stops at
        # once, publishes nothing more, and leaves the gains to TRACK.
        grip(True)
        wait_for(lambda: mode() == 'engaged', 1)
        n0 = cell.eqs()
        op.other(op.track_pub, 'tracking')
        yielded = wait_for(lambda: mode() == 'idle' and 'TRACK is running' in op.state()[1], 2)
        time.sleep(0.2)
        n1 = cell.eqs()
        move([0.0, 0.05, 0.0], 0.3)
        time.sleep(0.3)
        check('TRACK starting mid-session stops teleop, which then publishes nothing',
              yielded and cell.eqs() == n1 and op.level == DiagnosticStatus.ERROR,
              f'{cell.eqs() - n1} msgs after, {op.state()}')
        check('and leaves the gains to TRACK', abs(ctl.slew() - TELEOP_SLEW) < 1e-9,
              f'slew {ctl.slew()}')
        # TRACK stops and restores; teleop may start again.
        op.other(op.track_pub, 'idle')
        ctl.set_parameters([Parameter('setpoint_slew_mps', value=OPERATOR_SLEW),
                            Parameter('damping_ratio', value=OPERATOR_ZETA)])
        grip(False)
        time.sleep(0.3)
        r = call(op.start)
        check('START after TRACK stopped', bool(r and r.success), r.message if r else 'no reply')
        check('and calibrates', calibrate(), str(op.state()))

        # The controller leaves ACTIVE: teleop ends by itself and restores.
        cell.transition_pub.publish(TransitionEvent(goal_state=State(
            id=State.PRIMARY_STATE_INACTIVE, label='inactive')))
        ended = wait_for(lambda: mode() == 'idle' and 'left ACTIVE' in op.state()[1], 3)
        check('the controller leaving ACTIVE ends teleop', ended, str(op.state()))
        check('and puts the slew and damping back',
              wait_for(lambda: abs(ctl.slew() - OPERATOR_SLEW) < 1e-9
                       and abs(ctl.zeta() - OPERATOR_ZETA) < 1e-9, 3),
              f'slew {ctl.slew()}, zeta {ctl.zeta()}')

        # A buzz ends teleop by itself.
        r = call(op.start)
        check('START again', bool(r and r.success), r.message if r else 'no reply')
        # The meter is tuned for 1 kHz; this fake publishes at 100 Hz, where
        # 10 Nm reads only ~3.6 against the 3.5 stop. 15 Nm keeps a margin.
        cell.buzz_nm = 15.0
        buzzed = wait_for(lambda: 'buzz' in op.state()[1] and mode() in ('stopping', 'idle'), 3)
        check('a 40 Hz buzz stops teleop', buzzed, str(op.state()))
        check('and restores the gains',
              wait_for(lambda: abs(ctl.slew() - OPERATOR_SLEW) < 1e-9, 3), str(ctl.slew()))
        cell.buzz_nm = 0.0
        # A leftover buzz would stop the next session by itself, and the STOP
        # checks below would pass with STOP broken.
        decayed = wait_for(lambda: float(op.status.get('buzz_nm', 'nan'))
                           < PARAMS['teleop_buzz_stop_nm'] / 4, 5)
        check('the buzz meter decays before the next START', decayed,
              op.status.get('buzz_nm', '?'))

        # STOP during START's settle: nothing half-started is left behind.
        wait_for(lambda: mode() == 'idle', 3)
        fut = op.start.call_async(Trigger.Request())
        time.sleep(0.4)
        r = call(op.stop)
        wait_for(fut.done, 10)
        rs = fut.result() if fut.done() else None
        check('STOP during START: START says so, gains unchanged, idle',
              rs is not None and not rs.success and 'stopped during start' in rs.message
              and abs(ctl.slew() - OPERATOR_SLEW) < 1e-9
              and wait_for(lambda: mode() == 'idle', 2),
              f'{rs.message if rs else "no reply"}, slew {ctl.slew()}, {op.state()}')

        # STOP, as STOP NOW and END TELEOP call it, with the arm moving.
        r = call(op.start)
        check('START once more', bool(r and r.success), r.message if r else 'no reply')
        check('and calibrates', calibrate(), str(op.state()))
        grip(True)
        wait_for(lambda: mode() == 'engaged', 1)
        mover = threading.Thread(target=move, args=([0.0, 0.2, 0.0], 0.6))
        mover.start()
        time.sleep(0.3)
        was = mode()
        r = call(op.stop)
        check('STOP mid-move: the session was running and its gains are restored',
              was == 'engaged' and r is not None and r.success
              and r.message == 'teleop stopped, gains restored',
              f'was {was}, {r.message if r else "no reply"}')
        n1, r1 = cell.eqs(), cell.raws()
        mover.join()
        time.sleep(0.5)
        check('nothing published after STOP while the hand moves on',
              cell.eqs() == n1 and cell.raws() == r1,
              f'{cell.eqs() - n1} equilibria, {cell.raws() - r1} raw targets')
        check('slew and damping restored',
              abs(ctl.slew() - OPERATOR_SLEW) < 1e-9 and abs(ctl.zeta() - OPERATOR_ZETA) < 1e-9,
              f'slew {ctl.slew()}, zeta {ctl.zeta()}')
        check('status idle', wait_for(lambda: mode() == 'idle', 2), str(op.state()))
        r = call(op.stop)
        check('a second STOP says nothing was running',
              r is not None and r.success and r.message == 'teleop was not running',
              r.message if r else 'no reply')

        # A status left by a TRACK that has since died (no publisher on its
        # topic) must not lock TELEOP out.
        grip(False)
        op.other(op.track_pub, 'tracking')
        time.sleep(0.3)
        op.destroy_publisher(op.track_pub)
        time.sleep(1.0)
        r = call(op.start)
        check("a dead TRACK's leftover status does not block START",
              bool(r and r.success), r.message if r else 'no reply')
        call(op.stop)

        # ── M6: orientation, the rotation lock, the Hand ──────────────────
        n_m6 = cell.eqs()
        band_rot = math.degrees(FRICTION_NM / min(ctl.k_rot()))

        def turn(axis_xr, deg, seconds):
            """The hand turns deg about an axis fixed in the room (XR axes)."""
            n = max(1, int(seconds / 0.01))
            step = q_about(axis_xr, math.radians(deg) / n)
            for _ in range(n):
                with hs.lock:
                    hs.q = q_mul(step, hs.q)
                time.sleep(0.01)

        def trigger():
            """One press and release of the trigger."""
            with hs.lock:
                hs.trigger = 1.0
            time.sleep(0.15)
            with hs.lock:
                hs.trigger = 0.0
            time.sleep(0.15)

        def press_a():
            with hs.lock:
                hs.a = True
            time.sleep(0.15)
            with hs.lock:
                hs.a = False
            time.sleep(0.15)

        def event_after(k, code, timeout=3.0):
            return wait_for(lambda: code in op.events[k:], timeout)

        up = [0.0, 1.0, 0.0]                     # XR up: the base's z whatever the yaw
        with cell.lock:
            cell.rot_on, cell.qd = True, None
        ctl.set_parameters([Parameter('k_rot_tool', value=[2.0, 2.0, 2.0])])
        r = call(op.start)
        check('START refused at a wrist too soft for friction',
              r is not None and not r.success and 'wrist friction' in r.message,
              r.message if r else 'no reply')
        ctl.set_parameters([Parameter('k_rot_tool', value=[10.0, 10.0, 20.0])])
        r = call(op.start)
        check('M6: START with the wrist turning', bool(r and r.success),
              r.message if r else 'no reply')
        trigger()                                # while calibrating: ignored
        calibrate()
        trigger_while_calibrating = len(hand.asked())
        check('the trigger does nothing while calibrating', trigger_while_calibrating == 0,
              str(hand.asked()))
        grip(True)
        wait_for(lambda: mode() == 'engaged', 1)
        turn(up, 20.0, 0.5)
        time.sleep(1.5)
        wrist, eq_q = cell.wrist()
        want = q_mul(q_about([0.0, 0.0, 1.0], math.radians(20.0)), TOOL_DOWN)
        check('20 deg of hand about up turns the tool 20 deg about the base z',
              eq_q is not None and quat_angle_deg(eq_q, want) < 0.5,
              f'{quat_angle_deg(eq_q, want):.2f} deg off')
        check('and the wrist follows to within its friction band',
              quat_angle_deg(wrist, eq_q) <= band_rot + 0.1,
              f'{quat_angle_deg(wrist, eq_q):.2f} deg vs {band_rot:.2f}')
        check('status: rotation on', op.status.get('rotation') == 'on', str(op.status))

        # The angular lead cap, judged by the wrist on every equilibrium.
        with cell.lock:
            cell.max_rot_lead = 0.0
        turn(up, 50.0, 0.15)                     # 5.8 rad/s: fast, not a glitch
        time.sleep(3.0)
        check('the target never leads the wrist by more than 15 deg',
              8.0 < cell.max_rot_lead <= 15.0 + 0.6,
              f'max {cell.max_rot_lead:.2f} deg')

        # The twist box: 70 deg so far, 40 more asks for 110. Under the cell's
        # teleop_max_twist_rad the box holds the tool there; at pi (no box,
        # the cell's value since 2026-12-03) the whole 110 goes through.
        twist_max = math.degrees(PARAMS['teleop_max_twist_rad'])
        boxed_at = min(110.0, twist_max)
        k = len(op.events)
        turn(up, 40.0, 0.4)
        time.sleep(2.0)
        _, eq_q = cell.wrist()
        boxed = quat_angle_deg(eq_q, TOOL_DOWN)
        if twist_max < 110.0:
            check(f'the twist box holds the tool at {twist_max:.0f} deg from START',
                  abs(boxed - twist_max) < 0.5 and TeleopFeedback.CLAMP_ON in op.events[k:],
                  f'{boxed:.2f} deg')
        else:
            check(f'no twist box ({twist_max:.0f} deg): the tool turns the whole 110 deg',
                  abs(boxed - 110.0) < 0.5, f'{boxed:.2f} deg')
        turn(up, -10.0, 0.2)
        time.sleep(1.0)
        _, eq_q = cell.wrist()
        check('turning back moves at once',
              abs(quat_angle_deg(eq_q, TOOL_DOWN) - (boxed_at - 10.0)) < 0.5,
              f'{quat_angle_deg(eq_q, TOOL_DOWN):.2f} deg')

        # The rotation lock (A).
        k = len(op.events)
        press_a()
        check('A locks the rotation', event_after(k, TeleopFeedback.ROTATION_LOCKED)
              and wait_for(lambda: op.status.get('rotation') == 'locked', 1),
              str(op.status.get('rotation')))
        _, held = cell.wrist()
        p0 = cell.target()
        turn(up, 20.0, 0.3)
        move([0.0, 0.0, 0.04], 0.3)              # up: far from every wall
        time.sleep(1.0)
        _, eq_q = cell.wrist()
        check('locked: the hand turns, the tool does not, the arm still moves',
              quat_angle_deg(eq_q, held) < 0.1 and cell.target()[2] - p0[2] > 0.015,
              f'{quat_angle_deg(eq_q, held):.2f} deg, {(cell.target()[2] - p0[2]) * 1000:.0f} mm')
        k = len(op.events)
        press_a()
        time.sleep(0.3)
        _, eq_q = cell.wrist()
        check('A again unlocks without a jump',
              TeleopFeedback.ROTATION_UNLOCKED in op.events[k:]
              and quat_angle_deg(eq_q, held) < 0.1,
              f'{quat_angle_deg(eq_q, held):.2f} deg')

        # A held: translation locked, and the arm stiffer in translation
        # until it is let go.
        stiff = [max(k, PARAMS['teleop_lock_k_pos']) for k in COMMISSION]
        k = len(op.events)
        with hs.lock:
            hs.a = True
        check('A held locks the translation and stiffens the arm',
              event_after(k, TeleopFeedback.TRANSLATION_LOCKED)
              and wait_for(lambda: ctl.k_pos() == stiff, 2), str(ctl.k_pos()))
        k = len(op.events)
        with hs.lock:
            hs.a = False
        check('letting A go unlocks it and puts the operator\'s stiffness back',
              event_after(k, TeleopFeedback.TRANSLATION_UNLOCKED)
              and wait_for(lambda: ctl.k_pos() == COMMISSION, 2)
              and TeleopFeedback.ROTATION_LOCKED not in op.events[k:], str(ctl.k_pos()))

        # The speed: one flick of the stick, one step of the controller's slew.
        def flick(direction):                    # -1 up (faster), +1 down, as WebXR
            with hs.lock:
                hs.stick = 0.9 * direction
            time.sleep(0.15)
            with hs.lock:
                hs.stick = 0.0
            time.sleep(0.15)

        # Fine mode (B): the hand moves the arm by FINE_SCALE, not the scale.
        def press_b():
            with hs.lock:
                hs.b = True
            time.sleep(0.15)
            with hs.lock:
                hs.b = False
            time.sleep(0.15)

        k = len(op.events)
        press_b()
        check('B turns fine mode on', event_after(k, TeleopFeedback.FINE_ON)
              and wait_for(lambda: op.status.get('fine') == 'on', 1), str(op.status.get('fine')))
        p0 = cell.target()
        move([0.0, 0.0, 0.04], 0.3)              # 40 mm of hand, up
        time.sleep(1.0)
        rise = cell.target()[2] - p0[2]
        check(f'fine: 40 mm of hand moves the target {40 * FINE_SCALE:.0f} mm',
              abs(rise - 0.04 * FINE_SCALE) < 0.0015, f'{rise * 1000:.1f} mm')
        k = len(op.events)
        press_b()
        check('B again: the normal scale', event_after(k, TeleopFeedback.FINE_OFF)
              and wait_for(lambda: op.status.get('fine') == 'off', 1), str(op.status.get('fine')))

        slower = SPEED_LEVELS[SPEED_LEVELS.index(TELEOP_SLEW) - 1]
        check("status: the speed starts at START's", op.status.get('speed_mps')
              == f'{TELEOP_SLEW:.3f}', str(op.status.get('speed_mps')))
        k = len(op.events)
        flick(+1)
        check('the stick down slows the arm a step: the controller slew, rotation in proportion',
              event_after(k, TeleopFeedback.SPEED_CHANGED)
              and wait_for(lambda: abs(ctl.slew() - slower) < 1e-9
                           and abs(ctl.slew_rps() - TELEOP_SLEW_RPS * slower / TELEOP_SLEW)
                           < 1e-9, 2.0)
              and wait_for(lambda: op.status.get('speed_mps') == f'{slower:.3f}', 1.0),
              f'slew {ctl.slew()}, rps {ctl.slew_rps()}, status {op.status.get("speed_mps")}')
        k = len(op.events)
        with hs.lock:                            # held up: a step now, then one per repeat
            hs.stick = -0.9
        time.sleep(SPEED_REPEAT_S * 1.5)
        held = ctl.slew()
        with hs.lock:
            hs.stick = 0.0
        time.sleep(0.15)
        check('the stick held up steps again after a repeat',
              abs(held - SPEED_LEVELS[SPEED_LEVELS.index(TELEOP_SLEW) + 1]) < 1e-9,
              f'slew {held}')
        k = len(op.events)
        for _ in range(len(SPEED_LEVELS)):       # flicks to the ceiling, then one more
            flick(-1)
        check('up past START to the ceiling, then a limit, never faster',
              event_after(k, TeleopFeedback.SPEED_LIMIT)
              and abs(ctl.slew() - SPEED_MAX) < 1e-9
              and abs(ctl.slew_rps() - min(1.0, TELEOP_SLEW_RPS * SPEED_MAX / TELEOP_SLEW)) < 1e-9,
              f'slew {ctl.slew()}, rps {ctl.slew_rps()} (the controller caps it at 1.0)')
        flick(+1)                                # left slowed: STOP has a change to undo

        # The elbow: the right stick's sideways rate, to the controller every tick.
        def swivel_after(value, seconds=0.5):
            time.sleep(seconds)
            return ctl.swivel()

        with hs.lock:
            hs.stick_x = 1.0
        n0, last = swivel_after(1.0)
        check('the right stick sideways swings the elbow: full stick is the full rate',
              last is not None and abs(last - SWIVEL_MAX) < 1e-9, f'last {last}')
        with hs.lock:
            hs.stick_x = 0.6
        _, last = swivel_after(0.3)
        check('part stick, part rate past the deadband', last is not None and abs(  # float32 stick
            last - SWIVEL_MAX * (0.6 - 0.2) / 0.8) < 1e-6, f'last {last}')
        with hs.lock:
            hs.stick_x = 0.0
        n1, last = swivel_after(0.5)
        n2, _ = swivel_after(0.5)
        check('at rest: zero, still sent every tick', last == 0.0 and n2 - n1 > 30,
              f'last {last}, {n2 - n1} rates in 0.5 s')
        with hs.lock:
            hs.stick_x = 1.0
            hs.tracked = False                   # the right controller out of view
        _, last = swivel_after(0.5)
        check('the right controller lost: the arm holds, the elbow still swings',
              last is not None and abs(last - SWIVEL_MAX) < 1e-6
              and 'not tracked' in op.state()[1], f'last {last}, {op.state()}')
        with hs.lock:
            hs.tracked = True
        with hs.lock:
            hs.stick_x = 1.0
            hs.on = False                        # the frames stop, the stick still over
        _, last = swivel_after(0.6)
        check('stale input: zero to the controller', last == 0.0, f'last {last}')
        with hs.lock:
            hs.on = True
        _, last = swivel_after(0.3)
        check('frames back, the stick held through: still zero until it rests',
              last == 0.0, f'last {last}')
        with hs.lock:
            hs.stick_x = 0.0
        grip(False)                              # the stall dropped the clutch: grab again
        time.sleep(0.2)

        # The left stick, grip released: the height nudge moves the held pose,
        # and at rest the target comes back to where the arm got to.
        z0 = cell.target()[2]
        with hs.lock:
            hs.left_y = -1.0                     # pushed away: up
        time.sleep(1.0)
        rise = cell.target()[2] - z0
        check('the left stick up, grip released: the tool rises at the nudge speed',
              abs(rise - PARAMS['teleop_nudge_max_mps']) < 0.006, f'{rise * 1000:.1f} mm in 1 s')
        with hs.lock:
            hs.left_y = 0.0
        time.sleep(0.3)
        gap = np.linalg.norm(cell.target() - cell.pos())
        check('at rest the target is where the arm is: no overshoot after the stick',
              gap < 0.001 and cell.target()[2] - z0 < rise - 0.002,
              f'target {gap * 1000:.1f} mm from the arm, '
              f'{(cell.target()[2] - z0) * 1000:.1f} mm up of {rise * 1000:.1f}')

        # The left grip held, its stick sideways: one short step at a time from
        # where the fingers are, the next when the last is done; never a
        # cancel, and at rest only the step in flight finishes.
        step = PARAMS['teleop_gripper_jog_step_m']
        with hand.lock:
            n_goals, cancelled, w0 = len(hand.goals), hand.cancelled, hand.width
        with hs.lock:
            hs.left_grip, hs.left_x = 1.0, -1.0  # left: close
        time.sleep(0.5)
        with hs.lock:
            hs.left_x = 0.0
        with hand.lock:
            at_release = len(hand.goals)
        time.sleep(1.0)                          # the step in flight finishes
        with hs.lock:
            hs.left_grip = 0.0
        with hand.lock:
            goals, stopped, width = hand.goals[n_goals:], hand.cancelled - cancelled, hand.width
            after = len(hand.goals) - at_release
        widths = [w0] + [g[1] for g in goals]
        steps = [a - b for a, b in zip(widths, widths[1:])]
        check('left grip + stick left steps the Hand closed, nothing queued after the stick',
              len(goals) >= 1 and all(g[0] == 'move' for g in goals) and stopped == 0
              and all(0.0 < d <= step + 1e-6 for d in steps) and after <= 1  # one in the post
              and abs(width - widths[-1]) < 1e-6,
              f'steps {[round(d * 1000, 1) for d in steps]} mm, {after} goals after the '
              f'release, cancelled {stopped}, width {width * 1000:.1f} mm')

        # Y: teleop_node asks the panel for an EPISODE, once per press.
        n_asks = op.episode_asks
        with hs.lock:
            hs.left_btn_y = True
        time.sleep(0.3)
        with hs.lock:
            hs.left_btn_y = False
        time.sleep(0.3)
        check('Y asks the panel for an EPISODE, once per press', op.episode_asks == n_asks + 1,
              f'{op.episode_asks - n_asks} asks')

        # Force. The push cap from the yaml, the force since START's tare.
        def set_teleop(name, value):
            req = SetParameters.Request()
            req.parameters = [Parameter(name, value=value).to_parameter_msg()]
            fut = op.params.call_async(req)
            wait_for(fut.done, 5)
            return fut.done() and fut.result().results[0].successful

        cap = PARAMS['teleop_max_push_n']
        check(f'status: the push cap {cap:.0f} N in force, the force near 0',
              wait_for(lambda: op.status.get('push_cap_n') == f'{cap:.0f}'
                       and abs(float(op.status.get('force_n', 'nan'))) < 1.0, 1),
              str({k: op.status.get(k) for k in ('push_cap_n', 'force_n', 'force_stop_n')}))
        check('a push cap under 5 N is refused live', not set_teleop('teleop_max_push_n', 3.0))
        # A table 10 mm under the arm, and the hand goes 150 mm down (75 of target).
        with cell.lock:
            cell.wall_z = cell.ee[2] - 0.010
        n_haptic = len(op.haptics)
        grip(True)
        move([0.0, 0.0, -0.15], 1.5)
        time.sleep(1.0)
        with cell.lock:
            pressed = -cell.f_ext[2]
        check(f'pressing into a table, the arm pushes at most the {cap:.0f} N cap',
              cap - 1.0 < pressed <= cap + 0.3, f'{pressed:.1f} N')
        force_n = float(op.status.get('force_n', 'nan'))
        check('the status reads the push; the right controller vibrates at full',
              abs(force_n - pressed) < 1.0 and len(op.haptics) > n_haptic
              and op.haptics[-1] > 0.95, f'{force_n:.1f} N, levels {op.haptics[n_haptic:][-3:]}')
        grip(False)
        time.sleep(0.5)
        with cell.lock:
            cell.wall_z = None
        check('released: the push is gone and the vibration stops',
              op.haptics[-1] == 0.0 and abs(float(op.status.get('force_n', 'nan'))) < 1.0,
              f'last level {op.haptics[-1]}, {op.status.get("force_n")} N')
        # The guard, switched on live: a 25 N hit while driving holds and drops the clutch.
        check('the force guard is switched on live at 20 N',
              set_teleop('teleop_force_stop_n', 20.0))
        grip(True)
        time.sleep(0.2)
        k = len(op.events)
        with cell.lock:
            cell.f_extra = np.array([25.0, 0.0, 0.0])
        check('a 25 N hit while driving: a hold, a fault, the clutch dropped',
              event_after(k, TeleopFeedback.FAULT, 1.0)
              and wait_for(lambda: mode() == 'ready', 1)
              and 'pushing' in op.status.get('reason', ''), op.status.get('reason', ''))
        with cell.lock:
            cell.f_extra = np.zeros(3)
        grip(False)
        set_teleop('teleop_force_stop_n', 0.0)
        time.sleep(0.2)

        grip(True)
        time.sleep(0.3)

        # A tracking flip mid-turn: one hold, then silence; the wrist stops.
        k = len(op.events)
        with hs.lock:
            hs.q = q_mul(q_about(up, math.radians(60.0)), hs.q)    # 60 deg in one frame
        faulted = event_after(k, TeleopFeedback.FAULT, 1.0)
        time.sleep(0.1)                          # the hold went out before the event
        n1 = cell.eqs()
        time.sleep(0.5)
        _, eq_q = cell.wrist()
        wrist, _ = cell.wrist()
        check('a 60 deg flip in one frame is a tracking glitch: it holds, then publishes nothing',
              faulted and 'turned' in op.state()[1] and cell.eqs() == n1 and mode() == 'ready',
              f'{cell.eqs() - n1} msgs after, {op.state()}')
        check('and the wrist stops within its friction band of the hold',
              quat_angle_deg(wrist, eq_q) <= band_rot + 0.1,
              f'{quat_angle_deg(wrist, eq_q):.2f} deg')

        # The Hand. Released (READY): the trigger still works there.
        grip(False)
        k = len(op.events)
        trigger()
        check('the trigger closes the Hand: a grasp at any width, 20 N',
              event_after(k, TeleopFeedback.GRIPPER_CLOSED)
              and hand.asked()[-1] == ('grasp', 0.0, 20.0, 0.005, 0.08),
              str(hand.asked()[-1:]))
        check('status: gripper closed, at the part',
              wait_for(lambda: op.status.get('gripper') == 'closed'
                       and op.status.get('width_mm') == '40.0', 1.5), str(op.status))
        k = len(op.events)
        trigger()
        check('again opens it', event_after(k, TeleopFeedback.GRIPPER_OPENED)
              and hand.asked()[-1] == ('move', 0.08, 0.1), str(hand.asked()[-1:]))
        with hand.lock:
            hand.part = 0.0
        k = len(op.events)
        trigger()
        check('closing on nothing says so', event_after(k, TeleopFeedback.GRIPPER_EMPTY),
              str(op.events[k:]))
        trigger()
        event_after(k, TeleopFeedback.GRIPPER_OPENED)
        with hand.lock:
            hand.part, hand.fail = 0.04, 'object lost'
        k = len(op.events)
        trigger()
        check('a failed grasp is reported with its error',
              event_after(k, TeleopFeedback.GRIPPER_FAILED)
              and wait_for(lambda: op.status.get('gripper') == 'failed', 1.5),
              str(op.events[k:]))

        # A press on a stale frame does nothing, then or later.
        trigger()                                # the toggle thinks closed: this opens
        time.sleep(0.6)
        n_goals = len(hand.asked())
        with hs.lock:
            hs.on = False                        # the frames stop
        time.sleep(0.4)
        with hs.lock:
            hs.trigger = 1.0
            hs.on = True                         # back, with the trigger already down
        time.sleep(0.4)
        with hs.lock:
            hs.trigger = 0.0
        time.sleep(0.3)
        check('a press held through a fault does nothing', len(hand.asked()) == n_goals,
              str(hand.asked()[n_goals:]))

        # STOP during a slow grasp cancels it and never opens the Hand.
        with hand.lock:
            hand.slow = True
        trigger()                                # a close, 3 s long
        time.sleep(1.0)
        n_goals = len(hand.asked())
        with hand.lock:
            cancelled0 = hand.cancelled          # the jog's stop came earlier
        r = call(op.stop)
        time.sleep(1.0)
        with hand.lock:
            width, cancelled = hand.width, hand.cancelled - cancelled0
        check('STOP cancels a grasp in flight and never opens the Hand',
              bool(r and r.success) and cancelled == 1 and len(hand.asked()) == n_goals
              and hand.asked()[-1][0] == 'grasp' and width < 0.075,
              f'cancelled {cancelled}, goals after STOP {hand.asked()[n_goals:]}, '
              f'width {width * 1000:.0f} mm')
        with hand.lock:
            hand.slow = False
        check('and puts back the slew the stick changed', abs(ctl.slew() - OPERATOR_SLEW) < 1e-9,
              f'slew {ctl.slew()}')

        # A Hand whose width is unknown at START counts as closed and is
        # opened, so shut fingers never run into a part; the first press closes.
        with hand.lock:
            hand.silent = True
        time.sleep(1.2)                          # the last width it heard goes stale
        n_goals, k = len(hand.asked()), len(op.events)
        r = call(op.start)
        check('START opens a Hand whose width is unknown',
              bool(r and r.success) and event_after(k, TeleopFeedback.GRIPPER_OPENED)
              and hand.asked()[n_goals:] == [('move', 0.08, 0.1)],
              f'goals {hand.asked()[n_goals:]}, events {op.events[k:]}')
        calibrate()
        k = len(op.events)
        trigger()
        check('and the first press then closes it',
              event_after(k, TeleopFeedback.GRIPPER_CLOSED)
              and [g[0] for g in hand.asked()[n_goals:]] == ['move', 'grasp'],
              str(hand.asked()[n_goals:]))
        call(op.stop)
        with hand.lock:
            hand.silent = False
        with cell.lock:
            cell.rot_on = False

        wanted = {TeleopFeedback.STARTED, TeleopFeedback.DRAG_ACCEPTED, TeleopFeedback.CALIBRATED,
                  TeleopFeedback.ENGAGED, TeleopFeedback.RELEASED, TeleopFeedback.FAULT,
                  TeleopFeedback.CLAMP_ON, TeleopFeedback.CLAMP_OFF, TeleopFeedback.STOPPED,
                  TeleopFeedback.ROTATION_LOCKED, TeleopFeedback.ROTATION_UNLOCKED,
                  TeleopFeedback.GRIPPER_CLOSED, TeleopFeedback.GRIPPER_EMPTY,
                  TeleopFeedback.GRIPPER_OPENED, TeleopFeedback.GRIPPER_FAILED,
                  TeleopFeedback.SPEED_CHANGED, TeleopFeedback.SPEED_LIMIT,
                  TeleopFeedback.FINE_ON, TeleopFeedback.FINE_OFF}
        check('feedback reports every kind of event the run produced',
              wanted <= set(op.events), f'missing {sorted(wanted - set(op.events))}')
        log = cell.log_since(0)
        frames = {e[3] for e in log}
        worst = max((quat_angle_deg(e[2], TOOL_DOWN) for e in log[:n_m6]), default=0.0)
        check(f'every equilibrium is in {BASE}, the tool pointing down until M6 turns it',
              frames == {BASE} and worst < 0.5,
              f'{len(log)} msgs, frames {frames}, worst {worst:.2f} deg before M6')
        norms = [abs(float(np.linalg.norm(e[2])) - 1.0) for e in log]
        check('every equilibrium orientation is a unit quaternion', max(norms) < 1e-6,
              f'worst |q| - 1 = {max(norms):.2e}')
        raw_frames = {e[2] for e in cell.raw_since(0)}
        check(f'every raw target is in {BASE}', raw_frames == {BASE},
              f'{cell.raws()} msgs, frames {raw_frames}')
        check('node alive throughout', node.poll() is None, f'exit code {node.poll()}')
    finally:
        if node.poll() is None:
            node.terminate()
        try:
            node.wait(timeout=20)
        except subprocess.TimeoutExpired:
            node.kill()
        executor.shutdown()
        rclpy.shutdown()
        os.remove(uri[len('file://'):])
    print(f'{sum(results)}/{len(results)} checks passed (node output: {log_dir})')
    return 0 if all(results) else 1


if __name__ == '__main__':
    sys.exit(main())
