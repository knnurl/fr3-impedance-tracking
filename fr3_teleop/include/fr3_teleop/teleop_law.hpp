// Copyright 2026 Kaan Ural
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Pure law for Quest 2 teleoperation on the Cartesian-impedance backend: the
// rotation from the WebXR reference space to the robot base, its yaw
// calibration, the clutch with relative mapping, the input checks, and the
// clamps on what may be published. Position only; orientation comes at M6.
// No ROS here, so every decision is unit-tested (test/test_teleop_law.cpp).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>

#include "fr3_tracking/tracking_law.hpp"

namespace teleop_law {

using tracking_law::clamp_norm;
using tracking_law::deg;
using tracking_law::finite_pose;
using tracking_law::finite_vec;
using tracking_law::mm;

// Every entry is a node parameter; the defaults here are only for the tests.
// Comparisons against these are written to fail closed on NaN.
struct Config
{
    double scale{0.5};             // robot metres per hand metre
    double input_timeout_s{0.25};  // heartbeat: older input drops the clutch
    // How far the target may lead the measured arm. The controller keeps
    // slewing toward the last target if this node dies, so this is also the
    // worst coast after a crash. Same cap as TRACK.
    double max_lead_m{0.060};
    // The workspace box and floor, absolute in the base frame. Teleop clamps
    // to them rather than holding, so the arm slides along a wall instead of
    // freezing and dropping the clutch every time the operator touches one.
    double z_floor_m{0.10};
    double box_x_min{-1e9}, box_x_max{1e9};
    double box_y_min{-1e9}, box_y_max{1e9};
    double box_z_max{1e9};
    // Calibration drags: long enough that ~2 mm of tracking noise is under a
    // degree of yaw. The first is level (it is a horizontal direction); the
    // second goes to the robot's left within calib_axis_tol_rad of +Y AND
    // climbs between the two rise angles, so a vertical mirror shows too.
    double calib_min_m{0.15};
    double calib_max_slope{0.25};  // |vertical| / horizontal, ~14 deg
    double calib_axis_tol_rad{0.35};
    double calib_rise_min_rad{0.35};  // ~20 deg
    double calib_rise_max_rad{1.22};  // ~70 deg
    // The jump guard: a new frame may be at most this far from the last one,
    // judged against the headset time between them, so a short gap in the
    // stream is not mistaken for a teleport. A fast hand peaks near 2 m/s; a
    // tracking relocalisation moves faster. The slack covers tracking noise.
    double max_hand_speed_mps{3.0};
    double hand_step_slack_m{0.02};
    // The grip is analog. Engaging above one threshold and releasing below a
    // lower one stops a grip held near a single threshold from chattering.
    double squeeze_engage{0.6};
    double squeeze_release{0.3};
    // Frames arriving later than the best path seen in this window, by more
    // than input_timeout_s, are stale even though they keep arriving (a
    // backlog over a slow link). Long enough to remember the best path, short
    // enough that headset-to-PC clock drift stays well under a millisecond.
    double lateness_window_s{60.0};
    // Orientation. The hand's rotation since the grip press turns the target
    // about the base's axes through the TCP, its angle times rot_scale.
    double rot_scale{1.0};
    // The orientation box, relative to START's orientation: the tool axis
    // tilts at most max_tilt_rad, and the tool turns about that axis at most
    // max_twist_rad either way. Cut, not held, and the cut folds into the
    // anchor, as for the workspace box.
    double max_tilt_rad{0.785};
    double max_twist_rad{1.571};
    // How far the target orientation may lead the measured one: as
    // max_lead_m, the worst turn left if this node dies. TRACK's value.
    double max_lead_rad{0.26};
    // The angular jump guard, as the positional one: a hand turns at a few
    // rad/s at most; a tracking glitch flips faster. The slack is noise.
    double max_hand_rate_rps{10.0};
    double hand_turn_slack_rad{0.1};
    // A hold takes the measured orientation only when the wrist lags the
    // target by more than this. Within it the spring cannot beat the wrist's
    // friction, so nothing would move and the commanded orientation is kept:
    // taking the measured one there would ratchet at every release. Beyond
    // it the wrist is turning, and the measured orientation stops it. The
    // node sets 1.5 x the friction band of the gains in force; the default
    // keeps the commanded orientation always.
    double rot_hold_band_rad{M_PI};
    // The trigger drives the gripper, with hysteresis like the grip.
    double trigger_engage{0.7};
    double trigger_release{0.3};
    // The right stick steps the arm's top speed (the controller's slew)
    // through speed_levels_mps, one level per flick: up faster, down slower.
    // Held, it steps again every speed_repeat_s. Every session starts on the
    // level nearest speed_start_mps; the ends stop there. Hysteresis as the
    // trigger.
    double speed_start_mps{0.10};
    std::vector<double> speed_levels_mps{0.05, 0.10, 0.15, 0.20, 0.30};
    double speed_repeat_s{0.4};
    double stick_engage{0.7};
    double stick_release{0.3};
    // B toggles fine mode: the hand-to-arm scale drops to fine_scale.
    double fine_scale{0.125};
    // The sticks' analog moves, each past stick_deadband and scaled linearly
    // to its maximum: the right stick's x swings the elbow with the tool held
    // (right is +; only while |x| > |y|, the speed's axis); the left stick
    // moves the tool along its own z (y; up is back from the fingertips, so up
    // with the tool pointing down) and twists it about that z (x), in READY
    // and ENGAGED, grip held or not. With the left grip held, y moves along
    // the base's z instead (up is up) and x jogs the Hand.
    double swivel_max_rps{0.3};
    double nudge_max_mps{0.02};
    double twist_max_rps{0.3};
    double stick_deadband{0.2};
    double tick_s{0.01};  // the node's tick, for integrating the nudges and timing A
    // A: a click (released within a_hold_s) toggles the rotation lock; held
    // longer it locks translation while held, and the hand turns the tool
    // about the pivot, pivot_m along the tool's z from the TCP (0 = the TCP).
    double a_hold_s{0.4};
    double pivot_m{0.0};
};

// WebXR reference spaces are x right, y up, z toward the viewer, so -z is
// forward. The base (fr3_link0) is x forward, y left, z up. Rows are the base
// axes in XR coordinates: base x = -xr z, base y = -xr x, base z = xr y. A
// proper rotation (det +1), so it cannot mirror.
inline tf2::Matrix3x3 xr_axes_to_base()
{
    return tf2::Matrix3x3(0.0, 0.0, -1.0,  //
                          -1.0, 0.0, 0.0,  //
                          0.0, 1.0, 0.0);
}

// The full rotation from the XR reference space to the base. The axis swap is
// fixed, but a `local` space takes its yaw from wherever the headset faced
// when the session began, so the yaw is measured at every START.
inline tf2::Matrix3x3 base_from_xr(double yaw_rad)
{
    tf2::Matrix3x3 rz;
    rz.setRPY(0.0, 0.0, -yaw_rad);
    return rz * xr_axes_to_base();
}

inline double wrap_pi(double a)
{
    return std::atan2(std::sin(a), std::cos(a));
}

// Empty if a drag d (already in base-like axes) is usable as a direction.
inline std::string drag_problem(const tf2::Vector3 &d, const Config &cfg)
{
    if (!finite_vec(d)) {
        return "the controller position is not finite";
    }
    const double across = std::hypot(d.x(), d.y());
    if (!(across >= cfg.calib_min_m)) {
        return "the drag was " + mm(across) + " mm across, at least " + mm(cfg.calib_min_m) +
               " mm is needed";
    }
    if (!(std::abs(d.z()) <= cfg.calib_max_slope * across)) {
        return "the drag climbed " + deg(std::atan2(std::abs(d.z()), across)) +
               " deg, keep it level";
    }
    return {};
}

struct Calibration
{
    bool ok{false};
    double yaw_rad{NAN};
    std::string reason;
};

// The yaw of the XR space from one drag the operator made along the robot's
// +X. Both frames are fixed to the room, so this is a fact about where the
// headset sits, not about where the operator stands: after it, the arm moves
// in the same physical direction as the hand from anywhere in the room.
// A drag, not a pointing gesture, because pointing depends on how the
// controller sits in the hand and on wrist pitch.
inline Calibration calibrate_yaw(const tf2::Vector3 &start_xr, const tf2::Vector3 &end_xr,
                                 const Config &cfg)
{
    const tf2::Vector3 d = xr_axes_to_base() * (end_xr - start_xr);
    const std::string why = drag_problem(d, cfg);
    if (!why.empty()) {
        return {false, NAN, why};
    }
    return {true, std::atan2(d.y(), d.x()), {}};
}

// The second drag, to the robot's left and up, checks the first under the
// calibrated rotation, every session rather than only in the unit tests. A
// horizontal mirror anywhere in the chain (the page, the bridge, this file)
// lands it near -Y; a vertical one (y negated, or all three axes) turns the
// climb into a fall. A level +Y drag would pass both of those, and then
// hand-up would drive the arm down.
inline std::string check_left_up_drag(double yaw_rad, const tf2::Vector3 &start_xr,
                                      const tf2::Vector3 &end_xr, const Config &cfg)
{
    const tf2::Vector3 d = base_from_xr(yaw_rad) * (end_xr - start_xr);
    if (!finite_vec(d)) {
        return "the controller position is not finite";
    }
    if (!(d.length() >= cfg.calib_min_m)) {
        return "the drag was " + mm(d.length()) + " mm long, at least " + mm(cfg.calib_min_m) +
               " mm is needed";
    }
    const double across = std::hypot(d.x(), d.y());
    const double off = wrap_pi(std::atan2(d.y(), d.x()) - M_PI_2);
    if (!(std::abs(off) <= cfg.calib_axis_tol_rad)) {
        return "the drag went " + deg(std::abs(off)) + " deg from the robot's left (limit " +
               deg(cfg.calib_axis_tol_rad) + " deg) - calibrate again";
    }
    const double rise = std::atan2(d.z(), across);
    if (!(rise >= cfg.calib_rise_min_rad && rise <= cfg.calib_rise_max_rad)) {
        return "the drag climbed " + deg(rise) + " deg, it must go up between " +
               deg(cfg.calib_rise_min_rad) + " and " + deg(cfg.calib_rise_max_rad) +
               " deg - calibrate again";
    }
    return {};
}

// The target projected into the workspace box, the floor its bottom. The
// reason names each limit that cut it; empty if none did.
inline tf2::Vector3 box_target(const tf2::Vector3 &p, const Config &cfg, std::string *reason)
{
    tf2::Vector3 out(std::clamp(p.x(), cfg.box_x_min, cfg.box_x_max),
                     std::clamp(p.y(), cfg.box_y_min, cfg.box_y_max),
                     std::clamp(p.z(), cfg.z_floor_m, cfg.box_z_max));
    std::string why;
    if (p.z() < cfg.z_floor_m) {
        why = "at the floor";
    }
    if (out.x() != p.x() || out.y() != p.y() || p.z() > cfg.box_z_max) {
        why += std::string(why.empty() ? "" : " and ") + "at the workspace box";
    }
    if (reason) {
        *reason = why;
    }
    return out;
}

// The target cut back to max_lead_m around the arm, along the line to it.
inline tf2::Vector3 lead_target(const tf2::Vector3 &p, const tf2::Vector3 &measured,
                                const Config &cfg, std::string *reason)
{
    const tf2::Vector3 out = measured + clamp_norm(p - measured, cfg.max_lead_m);
    if (reason) {
        *reason = (out - p).length() > 1e-9 ? "lead " + mm((p - measured).length()) +
                                                  " mm cut to " + mm(cfg.max_lead_m) + " mm"
                                            : std::string();
    }
    return out;
}

inline std::string newtons(double n)
{
    return std::to_string(static_cast<int>(std::lround(n)));
}

// The push cap: the target pulled back toward the arm, along the line to
// it, until the controller's spring force there, |K (target - arm)| with K
// diagonal on the target orientation's axes (as the controller builds it),
// is at most max_n. Against an object the arm cannot follow its target, so
// this is the most it presses, however far the hand goes. The force is
// linear along the line, so one scale is exact.
inline tf2::Vector3 push_target(const tf2::Vector3 &p, const tf2::Vector3 &measured,
                                const tf2::Quaternion &q, const tf2::Vector3 &k_tool, double max_n,
                                std::string *reason)
{
    const tf2::Vector3 d = p - measured;
    const tf2::Vector3 local = tf2::quatRotate(q.inverse(), d);
    const double f =
        tf2::Vector3(k_tool.x() * local.x(), k_tool.y() * local.y(), k_tool.z() * local.z())
            .length();
    if (reason) {
        reason->clear();
    }
    if (!(f > max_n)) {
        return p;  // NaN as well: the caller's finite check holds on it
    }
    if (reason) {
        *reason = "push " + newtons(f) + " N cut to " + newtons(max_n) + " N";
    }
    return measured + d * (max_n / f);
}

// Both limits: the box first, then the lead. The lead cut comes last, so the
// target is never more than max_lead_m from the arm, wherever the arm is.
// The box holds too while the arm is inside it, because the lead cut moves
// the target along the line to the arm and the box is convex; an arm outside
// it (START refuses that) gets a target at most max_lead_m on its way in.
inline tf2::Vector3 clamp_target(const tf2::Vector3 &p, const tf2::Vector3 &measured,
                                 const Config &cfg, std::string *reason)
{
    std::string box_why, lead_why;
    const tf2::Vector3 out = lead_target(box_target(p, cfg, &box_why), measured, cfg, &lead_why);
    if (reason) {
        *reason = box_why + (box_why.empty() || lead_why.empty() ? "" : ", ") + lead_why;
    }
    return out;
}

// -q, the same rotation (tf2 declares unary minus twice, so `-q` is ambiguous).
inline tf2::Quaternion flip(const tf2::Quaternion &q)
{
    return tf2::Quaternion(-q.x(), -q.y(), -q.z(), -q.w());
}

// The angle of a rotation, the short way round, in [0, pi]. atan2 rather
// than tf2's acos, which loses precision at small angles.
inline double rotation_angle(const tf2::Quaternion &q)
{
    const double v = std::sqrt(q.x() * q.x() + q.y() * q.y() + q.z() * q.z());
    return 2.0 * std::atan2(v, std::abs(q.w()));
}

// The rotation taking a to b, in the base frame, the short way round.
inline double angle_between(const tf2::Quaternion &a, const tf2::Quaternion &b)
{
    return rotation_angle(b * a.inverse());
}

// q's rotation with its angle times s, about the same axis, the short way
// round: q and -q are the same rotation and give the same result.
inline tf2::Quaternion scale_rotation(tf2::Quaternion q, double s)
{
    if (q.w() < 0.0) {
        q = flip(q);
    }
    const tf2::Vector3 v(q.x(), q.y(), q.z());
    const double len = v.length();
    if (!(len > 1e-12)) {
        return tf2::Quaternion(0.0, 0.0, 0.0, 1.0);
    }
    return tf2::Quaternion(v / len, 2.0 * std::atan2(len, q.w()) * s);
}

// The orientation box. d = q * start^-1 is the turn from START's
// orientation, in the base frame. It splits into a twist about START's tool
// axis n (z of the tool) and a swing, whose axis is square to n: the swing
// alone moves the tool axis, so its angle is the tilt. Each is cut to its
// limit, about the same axis.
inline tf2::Quaternion box_rotation(const tf2::Quaternion &q, const tf2::Quaternion &start,
                                    const Config &cfg, std::string *reason)
{
    tf2::Quaternion d = q * start.inverse();
    if (d.w() < 0.0) {
        d = flip(d);
    }
    const tf2::Vector3 n = tf2::quatRotate(start, tf2::Vector3(0.0, 0.0, 1.0));
    const double along = tf2::Vector3(d.x(), d.y(), d.z()).dot(n);
    const double twist = 2.0 * std::atan2(along, d.w());  // signed, about n
    tf2::Quaternion tw(n.x() * along, n.y() * along, n.z() * along, d.w());
    tw = tw.length() > 1e-12 ? tw.normalized() : tf2::Quaternion(0.0, 0.0, 0.0, 1.0);
    const tf2::Quaternion swing = d * tw.inverse();
    const double tilt = rotation_angle(swing);
    std::string why;
    if (!(std::abs(twist) <= cfg.max_twist_rad)) {
        tw = tf2::Quaternion(n, std::copysign(cfg.max_twist_rad, twist));
        why = "twist " + deg(std::abs(twist)) + " deg cut to " + deg(cfg.max_twist_rad) + " deg";
    }
    tf2::Quaternion sw = swing;
    if (!(tilt <= cfg.max_tilt_rad)) {
        sw = scale_rotation(swing, cfg.max_tilt_rad / tilt);
        why += std::string(why.empty() ? "" : ", ") + "tilt " + deg(tilt) + " deg cut to " +
               deg(cfg.max_tilt_rad) + " deg";
    }
    if (reason) {
        *reason = why;
    }
    return (sw * tw * start).normalized();
}

// The target orientation cut back to max_lead_rad from the measured one,
// along the shortest turn between them.
inline tf2::Quaternion lead_rotation(const tf2::Quaternion &q, const tf2::Quaternion &measured,
                                     const Config &cfg, std::string *reason)
{
    const double a = angle_between(measured, q);
    if (reason) {
        reason->clear();
    }
    if (!(a > cfg.max_lead_rad)) {
        return q;  // NaN as well: the caller's finite check holds on it
    }
    if (reason) {
        *reason = "turn " + deg(a) + " deg cut to " + deg(cfg.max_lead_rad) + " deg";
    }
    return (scale_rotation(q * measured.inverse(), cfg.max_lead_rad / a) * measured).normalized();
}

// How much later than the best path a frame arrived, without synchronised
// clocks: offset = arrival on the PC - send time on the headset is the true
// delay plus an unknown, constant clock difference, so its excess over the
// smallest offset in a recent window is how late this frame is. The window
// minimum is kept in a monotonic deque, so each update is amortised O(1).
class LatenessMeter
{
public:
    void reset() { window_.clear(); }

    double update(double arrival_s, double headset_s, double window_s)
    {
        const double offset = arrival_s - headset_s;
        while (!window_.empty() && window_.back().second >= offset) {
            window_.pop_back();
        }
        window_.emplace_back(arrival_s, offset);
        while (window_.front().first < arrival_s - window_s) {
            window_.pop_front();
        }
        return offset - window_.front().second;
    }

private:
    std::deque<std::pair<double, double>> window_;  // (arrival, offset), offsets increasing
};

// The newest headset frame, as the node sees it this tick. The node repeats
// the same frame on ticks with nothing new; `seq` tells the law which is which.
struct Input
{
    tf2::Vector3 grip_xr{NAN, NAN, NAN};  // grip-space position in the XR reference space, m
    tf2::Quaternion grip_q_xr{0.0, 0.0, 0.0, 1.0};  // and its orientation there
    bool tracked{true};          // false when the headset only estimates the pose (out of view)
    bool visible{true};          // false when the XR session is hidden or blurred (a system menu)
    double squeeze{0.0};         // the grip button, analog 0 to 1: the clutch
    uint32_t presses{0};         // grip presses the page has counted; catches one hidden in a gap
    double trigger{0.0};         // the trigger, analog 0 to 1: the gripper
    bool button_a{false};        // A: the rotation lock
    double stick_y{0.0};         // the stick, -1 pushed away (up) to +1 pulled back: the speed
    bool button_b{false};        // B: fine mode
    double stick_x{0.0};         // the stick, -1 left to +1 right: the elbow
    bool left_present{false};    // the page sees a left controller
    double left_x{0.0};          // its stick, -1 left to +1 right: the tool's twist
    double left_y{0.0};          // -1 pushed away (up) to +1 pulled back: the tool's height
    double left_squeeze{0.0};    // its grip, 0 to 1: held, the stick's x jogs the Hand
    bool left_button_y{false};   // Y: EPISODE start / stop
    uint32_t seq{0};             // the page's frame counter
    double headset_time_s{NAN};  // when the headset sent the frame, on its own clock
    double arrival_s{NAN};       // when the frame first reached the node, on the node's clock
    double age_s{NAN};           // how long ago that was; NaN = no input yet
    // Which XR session and how many reference-space resets (recentres) the
    // frame comes from. Either changing means a new reference space, so the
    // calibrated yaw no longer holds. Counters rather than flags, so a
    // dropped message cannot hide one.
    uint32_t xr_session{0};
    uint32_t space_resets{0};
};

// What a tick does. kHold publishes the measured pose once, so the arm stops
// where it is instead of coasting on to the last target. `fault` separates
// what the operator must be told (stale input, a jump, a recentre, a veto)
// from the ordinary (a release, a clamp).
struct Command
{
    enum class Act { kNone, kPublish, kHold };
    // What the operator's hand should feel: the bridge plays each one on the
    // controller, because the operator watches the arm, not the panel.
    // Faults and clamps are reported when they begin (and a clamp when it
    // ends), never once per tick.
    enum class Event {
        kNone,
        kEngaged,
        kReleased,
        kDragAccepted,
        kCalibrated,
        kDragRejected,
        kFault,
        kClampOn,
        kClampOff,
        kRotationLocked,
        kRotationUnlocked,
        kSpeedChanged,
        kSpeedLimit,
        kFineOn,
        kFineOff,
        kTranslationLocked,
        kTranslationUnlocked
    };
    // What the Franka Hand should do. The law only decides; the node sends
    // the action. Never on a faulty frame, never while calibrating.
    enum class Gripper { kNone, kClose, kOpen };
    // Built field by field ({act, eq, reason, fault, event}); target_raw is
    // set after, where there is one.
    Command() = default;
    Command(Act a, const tf2::Transform &e, std::string why, bool f, Event ev)
        : act(a), eq(e), reason(std::move(why)), fault(f), event(ev)
    {}
    Act act{Act::kNone};
    tf2::Transform eq;
    std::string reason;
    bool fault{false};
    Event event{Event::kNone};
    // Where the hand asked the arm to go this tick, before the box and the
    // lead cap cut it (in the session's orientation). For the record only:
    // the node publishes it beside the equilibrium so a bag shows what each
    // limit took away. Empty when no target was computed (calibrating,
    // released, a fault).
    std::optional<tf2::Transform> target_raw;
    Gripper gripper{Gripper::kNone};
    // The arm's new top speed, when the stick changed it; the node sets the
    // controller's slew to it. Not in `reason`, which marks a clamp.
    std::optional<double> speed_mps;
    // The elbow's swivel rate this tick, rad/s along the arm's self-motion
    // (the node sends it to the controller every tick; 0 = hold the elbow).
    double swivel_rps{0.0};
    // Y was pressed: the node asks the panel to start or stop an EPISODE.
    bool episode_toggle{false};
    // The left grip held and its stick pushed sideways: how fast the Hand's
    // width should change, -1 (closing at full speed) to +1 (opening), 0
    // still. The node moves a target width at this rate and the fingers
    // after it.
    double gripper_jog{0.0};
};

// A last check on a target before it is committed (the node's joint-limit
// veto): empty to allow it, otherwise why not.
using Veto = std::function<std::string(const tf2::Transform &)>;

// Force, from the node every tick; all of it live (the panel's settings and
// the gains in force can change mid-session).
struct Force
{
    tf2::Vector3 k_pos_tool{0.0, 0.0, 0.0};  // the stiffness in force, N/m on the tool's axes
    double max_push_n{0.0};                  // the push cap (push_target); 0 = off
    bool push_fine_only{false};              // the cap only in fine mode or with A held
    // The force guard: while the arm is being driven (ENGAGED, or a nudge),
    // an external force over stop_n holds it where it is and drops the
    // clutch, as a fault. It catches what the cap cannot: an impact, a link
    // touching something. 0 = off.
    double stop_n{0.0};
    // The external force, tared and filtered: the arm's push on the world,
    // N, in the base frame.
    tf2::Vector3 contact_n{0.0, 0.0, 0.0};
};

// One TELEOP session, from START to STOP. The node seeds it with the measured
// pose it published at START and the XR session it saw then, and calls
// tick() at a fixed rate with the newest frame, after its own robot-state
// checks.
//
// Calibrate along +X, then left and up, then READY. In READY a press of the grip engages:
// the anchor is the last pose this session published and the hand position
// is stored. While held, target = anchor + scale * R * (hand - hand at
// press), boxed (the cut moves the anchor) and lead-capped. Releasing, an
// input fault or a new reference space holds at the measured position, in
// the session's orientation, and drops the clutch. After any fault a press counts
// only once a release has been seen, so a burst of old poses after a stall
// can never move the arm. A vetoed target holds once and stays engaged, so
// the operator backs out by moving the hand back.
//
// Orientation: target orientation = scale(R dQ R^T) * anchor orientation,
// where dQ is the hand's turn since the press in XR axes and R the
// calibrated rotation, so the tool turns about the base axes through the
// TCP as the hand turns. Boxed against START's orientation (the cut folds
// into the anchor), then lead-capped against the measured orientation. A
// toggles a rotation lock (re-anchoring, so no jump). The trigger toggles
// the gripper, in READY and ENGAGED only; after a fault a trigger or A press
// counts only once released, as the grip.
class Session
{
public:
    enum class Mode { kCalibrateX, kCalibrateY, kReady, kEngaged };

    // hand_closed: whether the Franka Hand is closed at START (the node reads
    // its width), so the first trigger press asks for the other.
    Session(const Config &cfg, const tf2::Transform &seed, uint32_t xr_session,
            uint32_t space_resets, bool hand_closed = false)
        : cfg_(cfg),
          last_(seed),
          session_(xr_session),
          resets_(space_resets),
          start_rot_(seed.getRotation().normalized()),
          hand_closed_(hand_closed)
    {
        pivot_m_ = pending_pivot_m_ = cfg_.pivot_m;
        // START's level: the one nearest START's speed.
        const auto &lv = cfg_.speed_levels_mps;
        for (std::size_t i = 1; i < lv.size(); ++i) {
            if (std::abs(lv[i] - cfg_.speed_start_mps) <
                std::abs(lv[speed_level_] - cfg_.speed_start_mps)) {
                speed_level_ = static_cast<int>(i);
            }
        }
    }

    Command tick(const Input &in, const tf2::Transform &measured_ee, const Veto &veto = nullptr)
    {
        return finish(step(in, measured_ee, veto));
    }

    // The node could not read the arm (stale robot state), so it cannot
    // publish a hold: drop the clutch and publish nothing. The controller
    // finishes slewing to the last target, at most max_lead_m away, and that
    // target stays the anchor for the next engage.
    Command interrupt(const std::string &why)
    {
        has_prev_ = false;
        drop_clutch();
        return finish(none(why, true));
    }

    Mode mode() const { return mode_; }
    double yaw_rad() const { return yaw_; }
    bool rotation_locked() const { return rot_locked_; }
    bool hand_closed() const { return hand_closed_; }
    // The top speed the stick has chosen: the controller's slew.
    double speed_mps() const
    {
        return cfg_.speed_levels_mps.empty() ? cfg_.speed_start_mps
                                             : cfg_.speed_levels_mps[speed_level_];
    }
    bool fine() const { return fine_; }
    bool position_locked() const { return pos_locked_; }
    // The pivot for A held, from the panel at any time; it takes effect once
    // the grip is released (or now, if it is), never mid-drive.
    void set_pivot(double m)
    {
        if (std::isfinite(m)) {
            pending_pivot_m_ = m;
        }
    }
    double pivot_m() const { return pivot_m_; }
    void set_force(const Force &f) { force_ = f; }
    // Empty unless the force guard trips now. A force that is not a number
    // trips it: the guard is on and cannot tell.
    std::string force_stop() const
    {
        if (!(force_.stop_n > 0.0)) {
            return {};
        }
        const double f = force_.contact_n.length();
        if (f <= force_.stop_n) {
            return {};
        }
        if (!std::isfinite(f)) {
            return "the external force is unknown - release the grip";
        }
        return "pushing " + newtons(f) + " N, over the " + newtons(force_.stop_n) +
               " N stop - release the grip";
    }
    // Whether the push cap cuts targets now.
    bool push_capped() const
    {
        return force_.max_push_n > 0.0 && (!force_.push_fine_only || fine_ || pos_locked_);
    }
    const tf2::Transform &last_published() const { return last_; }

private:
    Command step(const Input &in, const tf2::Transform &measured_ee, const Veto &veto)
    {
        quiet_fault_ = false;
        if (!finite_pose(measured_ee)) {
            has_prev_ = false;
            drop_clutch();
            return none("the measured pose is not finite", true);  // never a hold at NaN
        }
        const bool new_frame = !has_seq_ || in.seq != last_seq_;
        if (!std::isnan(in.age_s)) {
            // A new reference space: another XR session (a page reload, VR
            // left and re-entered), a recentre, or a frame counter that went
            // backwards (a restarted page, or a second publisher).
            const bool new_session = in.xr_session != session_ || (has_seq_ && in.seq < last_seq_);
            if (new_session || in.space_resets != resets_) {
                session_ = in.xr_session;
                resets_ = in.space_resets;
                last_seq_ = in.seq;
                has_seq_ = true;
                const bool engaged = mode_ == Mode::kEngaged;
                restart_calibration();
                const std::string why = new_session ? "a new headset session - calibrate again"
                                                    : "the headset recentred - calibrate again";
                return engaged ? hold(measured_ee, why, true) : none(why, true);
            }
            last_seq_ = in.seq;
            has_seq_ = true;
        }
        const std::string frame_bad = frame_fault(in, new_frame);
        const std::string bad = frame_bad.empty() ? hand_fault(in, new_frame) : frame_bad;
        if (!bad.empty()) {
            const bool engaged = mode_ == Mode::kEngaged;
            const bool elbow_rest = elbow_release_required_;
            const bool nudge_rest = nudge_release_required_;
            drop_clutch();
            Command c = engaged ? hold(measured_ee, bad, true) : none(bad, true);
            if (frame_bad.empty()) {
                // Only the right controller is at fault: the hand no longer
                // drives, but the frame is fresh, so the elbow and the left
                // stick still answer.
                elbow_release_required_ = elbow_rest;
                nudge_release_required_ = nudge_rest;
                if (mode_ == Mode::kReady) {
                    const Nudge n = nudge(in);
                    if (!engaged && n.active()) {
                        c = nudge_ready(n, measured_ee, veto, bad);
                    } else if (!engaged && nudged_) {
                        c = settle_nudge(measured_ee, bad);
                    }
                    c.swivel_rps = elbow(in, false);
                    c.gripper_jog = n.jog;
                    // Not driving: a lost right controller is said on the
                    // panel, not buzzed into the hand.
                    quiet_fault_ = !engaged;
                }
            }
            return c;
        }

        // The grip, with hysteresis. A press is the grip going down, or the
        // page's press count moving while it looked held throughout: a
        // release and a press inside one gap.
        bool squeezed = squeezed_;
        if (in.squeeze >= cfg_.squeeze_engage) {
            squeezed = true;
        } else if (in.squeeze <= cfg_.squeeze_release) {
            squeezed = false;
        }
        const bool recount = has_presses_ && in.presses != last_presses_;
        const bool press = squeezed && (!squeezed_ || recount);
        const bool release = !squeezed && squeezed_;
        squeezed_ = squeezed;
        last_presses_ = in.presses;
        has_presses_ = true;
        if (!squeezed) {
            release_required_ = false;
        }
        const bool armed = press && !release_required_;

        // The trigger and A, followed in every mode so a press held through
        // calibration or a fault never fires later.
        bool trig = triggered_;
        if (in.trigger >= cfg_.trigger_engage) {
            trig = true;
        } else if (in.trigger <= cfg_.trigger_release) {
            trig = false;
        }
        const bool trigger_press = trig && !triggered_;
        triggered_ = trig;
        if (!trig) {
            trigger_release_required_ = false;
        }
        // A, timed: a press starts the count; one held through calibration or
        // a fault never counts.
        const bool a_released = !in.button_a && a_down_;
        if (in.button_a && !a_down_) {
            a_ticks_ = 0;
            a_valid_ =
                !a_release_required_ && mode_ != Mode::kCalibrateX && mode_ != Mode::kCalibrateY;
        }
        if (in.button_a) {
            ++a_ticks_;
        }
        a_down_ = in.button_a;
        if (!in.button_a) {
            a_release_required_ = false;
        }
        const bool a_long = a_ticks_ * cfg_.tick_s >= cfg_.a_hold_s;
        // The stick: past stick_engage up (WebXR's -y) or down is a flick,
        // and the next one counts once it is back inside stick_release; held
        // there, it steps again every speed_repeat_s. Only while the push is
        // mostly up or down: sideways is the elbow's.
        const bool y_axis = std::abs(in.stick_y) > std::abs(in.stick_x);
        int stick = stick_dir_;
        if (y_axis && in.stick_y <= -cfg_.stick_engage) {
            stick = 1;
        } else if (y_axis && in.stick_y >= cfg_.stick_engage) {
            stick = -1;
        } else if (std::abs(in.stick_y) <= cfg_.stick_release) {
            stick = 0;
        }
        int flick = stick_dir_ == 0 ? stick : 0;
        bool repeat = false;
        if (stick != 0 && stick == stick_dir_) {
            ++stick_ticks_;
            const int every =
                std::max(1, static_cast<int>(std::lround(cfg_.speed_repeat_s / cfg_.tick_s)));
            if (stick_ticks_ % every == 0) {
                flick = stick;
                repeat = true;
            }
        } else {
            stick_ticks_ = 0;
        }
        stick_dir_ = stick;
        if (stick == 0) {
            stick_release_required_ = false;
            stick_counted_ = false;
        }
        const bool b_press = in.button_b && !b_down_;
        b_down_ = in.button_b;
        if (!in.button_b) {
            b_release_required_ = false;
        }
        const bool y_press = in.left_button_y && !y_down_;
        y_down_ = in.left_button_y;
        if (!in.left_button_y) {
            y_release_required_ = false;
        }
        if (mode_ == Mode::kCalibrateX || mode_ == Mode::kCalibrateY) {
            return calibrate(in, armed, release);
        }
        Command::Gripper hand = Command::Gripper::kNone;
        if (trigger_press && !trigger_release_required_) {
            hand = hand_closed_ ? Command::Gripper::kOpen : Command::Gripper::kClose;
            hand_closed_ = !hand_closed_;
        }
        // A held past a_hold_s: translation locked until it is let go; let go
        // sooner, a click: the rotation lock toggles. Each re-anchors, no jump.
        Command::Event lock_event = Command::Event::kNone;
        if (a_valid_ && in.button_a && a_long && !pos_locked_) {
            pos_locked_ = true;
            lock_event = Command::Event::kTranslationLocked;
        } else if (a_released && pos_locked_) {
            pos_locked_ = false;
            lock_event = Command::Event::kTranslationUnlocked;
        } else if (a_released && a_valid_ && !a_long) {
            rot_locked_ = !rot_locked_;
            lock_event =
                rot_locked_ ? Command::Event::kRotationLocked : Command::Event::kRotationUnlocked;
        }
        if (a_released) {
            a_valid_ = false;
        }
        if (lock_event != Command::Event::kNone && mode_ == Mode::kEngaged) {
            engage(in);  // re-anchor: the next target is the last one, no jump
        }
        Command::Event speed_event = Command::Event::kNone;
        std::optional<double> speed;
        // A repeat only continues a push whose first flick counted (not one
        // held through calibration).
        if (flick != 0 && !stick_release_required_ && !cfg_.speed_levels_mps.empty() &&
            (!repeat || stick_counted_)) {
            stick_counted_ = true;
            const int top = static_cast<int>(cfg_.speed_levels_mps.size()) - 1;
            const int level = std::clamp(speed_level_ + flick, 0, top);
            if (level != speed_level_) {
                speed_level_ = level;
                speed = speed_mps();
                speed_event = Command::Event::kSpeedChanged;
            } else if (!repeat) {
                speed_event = Command::Event::kSpeedLimit;  // already at that end; once per push
            }
        }
        Command::Event fine_event = Command::Event::kNone;
        if (b_press && !b_release_required_) {
            fine_ = !fine_;
            fine_event = fine_ ? Command::Event::kFineOn : Command::Event::kFineOff;
            if (mode_ == Mode::kEngaged) {
                engage(in);  // re-anchor: the scale changes from here, no jump
            }
        }
        // The left stick's nudge: in ENGAGED it moves the anchor, so it adds
        // to the hand's motion; in READY it moves the held pose itself.
        const Nudge n = nudge(in);
        if (mode_ == Mode::kEngaged && n.active()) {
            anchor_.setOrigin(anchor_.getOrigin() + nudge_travel(n));
            anchor_.setRotation(
                (anchor_.getRotation() * tf2::Quaternion(tf2::Vector3(0.0, 0.0, 1.0), n.dtheta))
                    .normalized());
        }
        Command c = drive(in, measured_ee, veto, armed, press, squeezed);
        if (c.act == Command::Act::kNone && !c.fault && mode_ == Mode::kReady) {
            if (n.active()) {
                c = nudge_ready(n, measured_ee, veto, {});
            } else if (nudged_) {
                c = settle_nudge(measured_ee, {});
            }
        }
        if (mode_ != Mode::kReady) {
            nudged_ = twisted_ = false;  // driving: the hand's motion, not the nudge's
        }
        c.gripper = hand;
        c.gripper_jog = hand == Command::Gripper::kNone ? n.jog : 0.0;  // a trigger press wins
        c.speed_mps = speed;
        c.swivel_rps = elbow(in, c.fault);
        c.episode_toggle = y_press && !y_release_required_;
        if (c.event == Command::Event::kNone) {
            c.event = lock_event;
        }
        if (c.event == Command::Event::kNone) {
            c.event = fine_event;
        }
        if (c.event == Command::Event::kNone) {
            c.event = speed_event;
        }
        return c;
    }

    // An analog stick axis past the deadband, rescaled to [-1, 1]; 0 inside.
    double past_deadband(double v) const
    {
        const double mag = std::min(1.0, std::abs(v));
        if (!(mag > cfg_.stick_deadband)) {
            return 0.0;
        }
        const double u = (mag - cfg_.stick_deadband) / (1.0 - cfg_.stick_deadband);
        return v > 0.0 ? u : -u;
    }

    // The right stick's elbow rate, while the push is mostly sideways. Zero
    // on a faulty frame, and after a fault until the stick has been back at
    // rest, so a stick held through a stall never swings the elbow.
    double elbow(const Input &in, bool fault)
    {
        const double x = std::isfinite(in.stick_x) ? in.stick_x : 0.0;
        const double y = std::isfinite(in.stick_y) ? in.stick_y : 0.0;
        if (std::abs(x) <= cfg_.stick_deadband) {
            elbow_release_required_ = false;
        }
        const double u = std::abs(x) > std::abs(y) ? past_deadband(x) : 0.0;
        if (u == 0.0 || fault || elbow_release_required_) {
            return 0.0;
        }
        return u * cfg_.swivel_max_rps;
    }

    struct Nudge
    {
        double dz{0.0};      // m this tick, back along the tool's z
        double dtheta{0.0};  // rad this tick, about the tool's own z
        double jog{0.0};     // the Hand's rate, -1 close to +1 open (the left grip held)
        bool base{false};    // dz is up along the base's z, not along the tool's (grip held)
        bool active() const { return dz != 0.0 || dtheta != 0.0; }
    };

    // The left stick this tick: travel along the tool's z from y (up is
    // WebXR's -y), twist from x, each past the deadband. With the left grip
    // held, y travels along the base's z (up is up) and x jogs the Hand
    // instead of twisting (right opens), while the push is mostly sideways.
    // Nothing after a frame fault until the stick has been back at rest;
    // nothing outside READY and ENGAGED.
    Nudge nudge(const Input &in)
    {
        const double squeeze =
            in.left_present && std::isfinite(in.left_squeeze) ? in.left_squeeze : 0.0;
        if (squeeze >= cfg_.squeeze_engage) {
            left_squeezed_ = true;
        } else if (squeeze <= cfg_.squeeze_release) {
            left_squeezed_ = false;
        }
        const double x = in.left_present && std::isfinite(in.left_x) ? in.left_x : 0.0;
        const double y = in.left_present && std::isfinite(in.left_y) ? in.left_y : 0.0;
        const double ux = past_deadband(x);
        const double uy = past_deadband(y);
        if (ux == 0.0 && uy == 0.0) {
            nudge_release_required_ = false;
            return {};
        }
        if (nudge_release_required_ || (mode_ != Mode::kReady && mode_ != Mode::kEngaged)) {
            return {};
        }
        Nudge n{-uy * cfg_.nudge_max_mps * cfg_.tick_s, ux * cfg_.twist_max_rps * cfg_.tick_s};
        if (left_squeezed_) {
            n.dtheta = 0.0;
            n.base = true;
            if (std::abs(x) > std::abs(y) && ux != 0.0) {
                n.jog = ux;
                hand_closed_ = false;  // jogged: the trigger's next press grasps
            }
        }
        return n;
    }

    // d metres back along the tool's z (away from the fingertips), in the base
    // frame, for the orientation last commanded.
    tf2::Vector3 back_along_tool(double d) const
    {
        return tf2::quatRotate(last_.getRotation(), tf2::Vector3(0.0, 0.0, -d));
    }

    // A nudge's travel in the base frame: along the tool's z, or the base's.
    tf2::Vector3 nudge_travel(const Nudge &n) const
    {
        return n.base ? tf2::Vector3(0.0, 0.0, n.dz) : back_along_tool(n.dz);
    }

    // The target with every limit applied: the tilt-and-twist box around
    // START's orientation, the rotation lead, the box and the floor, the lead
    // cap, the push cap. `cut` names each that cut; boxed and boxed_q are
    // before the leads, so the push cut stays in the mapping as the lead cut
    // does: a hand that outran the controller's slew in free space is caught
    // up with, not lost.
    // With a pivot (A held), the position is not `want` but wherever puts
    // the pivot, pivot_m along the tool's z, still for the limited orientation.
    struct Limited
    {
        tf2::Transform eq;
        tf2::Vector3 boxed;
        tf2::Quaternion boxed_q;
        std::string cut;
    };

    Limited limit(const tf2::Vector3 &want, const tf2::Quaternion &want_q,
                  const tf2::Transform &measured_ee,
                  const std::optional<tf2::Vector3> &pivot = std::nullopt) const
    {
        Limited l;
        std::string box_why, lead_why, tilt_why, turn_why;
        l.boxed_q = box_rotation(want_q, start_rot_, cfg_, &tilt_why);
        const tf2::Quaternion q =
            lead_rotation(l.boxed_q, measured_ee.getRotation(), cfg_, &turn_why);
        const tf2::Vector3 at =
            pivot ? *pivot - tf2::quatRotate(q, tf2::Vector3(0.0, 0.0, pivot_m_)) : want;
        l.boxed = box_target(at, cfg_, &box_why);
        tf2::Vector3 p = lead_target(l.boxed, measured_ee.getOrigin(), cfg_, &lead_why);
        std::string push_why;
        if (push_capped()) {
            p = push_target(p, measured_ee.getOrigin(), q, force_.k_pos_tool, force_.max_push_n,
                            &push_why);
        }
        for (const std::string *part : {&box_why, &lead_why, &push_why, &tilt_why, &turn_why}) {
            if (!part->empty()) {
                l.cut += (l.cut.empty() ? "" : ", ") + *part;
            }
        }
        l.eq = tf2::Transform(q, p);
        return l;
    }

    // READY, the stick back at rest after a nudge: hold where the arm got
    // to, not where the target had run ahead to. Friction keeps the arm a
    // spring's stretch behind a moving target; left there, that stretch
    // played out after the release as overshoot. The twist is taken from the
    // wrist too when it was twisting; the tilt stays the commanded one.
    Command settle_nudge(const tf2::Transform &measured_ee, const std::string &fault_why)
    {
        tf2::Quaternion q = last_.getRotation();
        if (twisted_) {
            tf2::Quaternion d = q.inverse() * measured_ee.getRotation();  // in the tool frame
            if (d.w() < 0.0) {
                d = flip(d);
            }
            tf2::Quaternion twist(0.0, 0.0, d.z(), d.w());
            if (twist.length() > 1e-12) {
                q = (q * twist.normalized()).normalized();
            }
        }
        nudged_ = twisted_ = false;
        last_ = tf2::Transform(q, measured_ee.getOrigin());
        const bool fault = !fault_why.empty();
        return {Command::Act::kHold, last_, fault_why, fault, Command::Event::kNone};
    }

    // READY, the grip released: the left stick moves the held pose itself,
    // through the same limits and the joint-limit veto. `fault_why`, when the
    // right controller is at fault meanwhile, rides along as the fault.
    Command nudge_ready(const Nudge &n, const tf2::Transform &measured_ee, const Veto &veto,
                        const std::string &fault_why)
    {
        if (const std::string stop = force_stop(); !stop.empty()) {
            drop_clutch();  // the stick must come back to rest before it nudges again
            return hold(measured_ee, stop, true);
        }
        nudged_ = true;
        twisted_ = twisted_ || n.dtheta != 0.0;
        const tf2::Vector3 want = last_.getOrigin() + nudge_travel(n);
        const tf2::Quaternion want_q =
            (last_.getRotation() * tf2::Quaternion(tf2::Vector3(0.0, 0.0, 1.0), n.dtheta))
                .normalized();
        const Limited l = limit(want, want_q, measured_ee);
        if (!finite_pose(l.eq)) {
            return hold(measured_ee, "the target pose is not finite", true);
        }
        if (veto) {
            const std::string no = veto(l.eq);
            if (!no.empty()) {
                Command c = vetoed_ ? none(no, true) : hold(measured_ee, no, true);
                vetoed_ = true;
                return c;
            }
        }
        vetoed_ = false;
        last_ = l.eq;
        const bool fault = !fault_why.empty();
        Command c{Command::Act::kPublish, l.eq, fault ? fault_why : l.cut, fault,
                  Command::Event::kNone};
        c.target_raw = tf2::Transform(want_q, want);
        return c;
    }

    // READY and ENGAGED: the clutch, then the target.
    Command drive(const Input &in, const tf2::Transform &measured_ee, const Veto &veto, bool armed,
                  bool press, bool squeezed)
    {
        Command::Event event = Command::Event::kNone;
        if (mode_ != Mode::kEngaged) {
            pivot_m_ = pending_pivot_m_;  // a new pivot counts from the next grab, never mid-drive
        }
        switch (mode_) {
            case Mode::kCalibrateX:
            case Mode::kCalibrateY:
                return none({}, false);  // not reached: step() calibrates
            case Mode::kReady:
                if (!armed) {
                    return none({}, false);
                }
                engage(in);
                event = Command::Event::kEngaged;
                break;
            case Mode::kEngaged:
                if (!squeezed) {
                    mode_ = Mode::kReady;
                    return hold(measured_ee, "clutch released", false, Command::Event::kReleased);
                }
                if (press) {
                    // Released and pressed again inside a gap: re-anchor
                    // where the target is, so the hidden reposition of the
                    // hand does not drive the arm back.
                    engage(in);
                    event = Command::Event::kEngaged;
                }
                break;
        }
        if (const std::string stop = force_stop(); !stop.empty()) {
            drop_clutch();
            return hold(measured_ee, stop, true);
        }
        const double scale = fine_ ? cfg_.fine_scale : cfg_.scale;
        // The hand's turn since the press, about the base's axes, scaled.
        tf2::Quaternion turn(0.0, 0.0, 0.0, 1.0);
        if (!rot_locked_) {
            const tf2::Quaternion d_xr = in.grip_q_xr.normalized() * q0_.inverse();
            turn = scale_rotation(rot_q_ * d_xr * rot_q_.inverse(), cfg_.rot_scale);
        }
        tf2::Quaternion want_q = (turn * anchor_.getRotation()).normalized();
        tf2::Vector3 want = anchor_.getOrigin() + rot_ * (in.grip_xr - hand0_) * scale;
        // A held: rotation only, about the pivot on the tool's z, pivot_m from
        // the TCP. The point is fixed once, where the lock (or the grab)
        // anchored, and never re-derived from the anchor: the box and lead
        // cuts change the anchor every tick, and a pivot following them walks
        // away. limit() places the TCP for the orientation it lets through.
        std::optional<tf2::Vector3> pivot;
        if (pos_locked_) {
            if (!pivot_point_) {
                pivot_point_ =
                    anchor_.getOrigin() +
                    tf2::quatRotate(anchor_.getRotation(), tf2::Vector3(0.0, 0.0, pivot_m_));
            }
            pivot = pivot_point_;
            want = *pivot - tf2::quatRotate(want_q, tf2::Vector3(0.0, 0.0, pivot_m_));
        } else {
            pivot_point_.reset();
        }
        std::optional<tf2::Transform> raw;
        if (finite_vec(want) && std::isfinite(want_q.w())) {
            raw = tf2::Transform(want_q, want);
        }
        const Limited l = limit(want, want_q, measured_ee, pivot);
        const tf2::Transform &eq = l.eq;
        const tf2::Vector3 &boxed = l.boxed;
        const tf2::Quaternion &boxed_q = l.boxed_q;
        const std::string &cut = l.cut;
        if (!finite_pose(eq)) {
            drop_clutch();
            return hold(measured_ee, "the target pose is not finite", true);
        }
        if (veto) {
            const std::string no = veto(eq);
            if (!no.empty()) {
                // A second veto in a row publishes nothing: the hold already went out.
                Command c = vetoed_ ? none(no, true) : hold(measured_ee, no, true);
                vetoed_ = true;
                c.target_raw = raw;
                return c;
            }
        }
        vetoed_ = false;
        last_ = eq;
        // What the box cut off leaves the mapping: hand motion back from a
        // wall moves the arm at once, instead of first unwinding the overshoot.
        // The lead cut stays in it, so the arm catches up with a fast hand.
        // Locked, the position is the pivot's, not the anchor's; the unlock
        // re-anchors where the arm was sent.
        if (!pivot) {
            anchor_.setOrigin(anchor_.getOrigin() + (boxed - want));
        }
        anchor_.setRotation((turn.inverse() * boxed_q).normalized());
        Command c{Command::Act::kPublish, eq, cut, false, event};
        c.target_raw = raw;
        return c;
    }

    // Events on edges: a fault when one begins, a clamp when it begins and ends.
    Command finish(Command c)
    {
        if (c.fault) {
            if (!in_fault_ && c.event == Command::Event::kNone && !quiet_fault_) {
                c.event = Command::Event::kFault;
            }
            in_fault_ = true;
        } else {
            in_fault_ = false;
        }
        const bool clamped = c.act == Command::Act::kPublish && !c.fault && !c.reason.empty();
        if (clamped != clamped_ && c.event == Command::Event::kNone) {
            c.event = clamped ? Command::Event::kClampOn : Command::Event::kClampOff;
        }
        clamped_ = clamped;
        return c;
    }

    // Empty if this frame may drive the arm, otherwise why not. Judged
    // per new frame: a repeated frame (the node ticks faster than the
    // headset sends) carries no new motion, and only its age grows.
    // Faults of the frame itself, judged per new frame: whether it may count
    // at all. The elbow needs only these to pass; the arm needs hand_fault's
    // too. A repeated frame (the node ticks faster than the headset sends)
    // carries no new motion, and only its age grows.
    std::string frame_fault(const Input &in, bool new_frame)
    {
        std::string why;
        if (std::isnan(in.age_s)) {
            why = "no headset input yet";
        } else if (!(in.age_s <= cfg_.input_timeout_s)) {
            why = "headset input stale";
        } else if (!in.visible) {
            why = "the headset is not showing the session - close any system menu";
        } else if (!std::isfinite(in.headset_time_s) || !std::isfinite(in.arrival_s)) {
            why = "the headset frame has no usable time";
        }
        if (!why.empty()) {
            has_prev_ = false;  // the next good frame is not judged against an old one
            return why;
        }
        if (new_frame) {
            late_s_ = lateness_.update(in.arrival_s, in.headset_time_s, cfg_.lateness_window_s);
        }
        if (!(late_s_ <= cfg_.input_timeout_s)) {
            return "headset frames arriving " + mm(late_s_) + " ms late";
        }
        return {};
    }

    // Faults of the right controller: it must be tracked, finite, and move
    // no faster than a hand can (else a tracking glitch, which faults once).
    std::string hand_fault(const Input &in, bool new_frame)
    {
        std::string why;
        if (!in.tracked) {
            why = "the controller is not tracked - keep it in the headset's view";
        } else if (!finite_vec(in.grip_xr)) {
            why = "the controller position is not finite";
        } else if (!(std::abs(in.grip_q_xr.length() - 1.0) <= 0.1)) {
            why = "the controller orientation is not a rotation";
        }
        if (!why.empty()) {
            has_prev_ = false;
            return why;
        }
        if (new_frame) {
            const tf2::Vector3 step = in.grip_xr - prev_grip_;
            const double dt = std::max(0.0, in.headset_time_s - prev_time_);
            const bool jumped = has_prev_ && !(step.length() <= cfg_.max_hand_speed_mps * dt +
                                                                    cfg_.hand_step_slack_m);
            const tf2::Quaternion q = in.grip_q_xr.normalized();
            const double turned = has_prev_ ? angle_between(prev_q_, q) : 0.0;
            const bool flipped =
                has_prev_ && !(turned <= cfg_.max_hand_rate_rps * dt + cfg_.hand_turn_slack_rad);
            if (jumped) {
                why = "the controller jumped " + mm(step.length()) + " mm in " + mm(dt) +
                      " ms - tracking glitch";
            } else if (flipped) {
                why = "the controller turned " + deg(turned) + " deg in " + mm(dt) +
                      " ms - tracking glitch";
            }
            // After a jump the new place is the reference, so one glitch
            // faults once.
            prev_grip_ = in.grip_xr;
            prev_q_ = q;
            prev_time_ = in.headset_time_s;
            has_prev_ = true;
        }
        return why;
    }

    void engage(const Input &in)
    {
        mode_ = Mode::kEngaged;
        anchor_ = last_;
        pivot_point_.reset();  // a lock or a grab: the pivot from here
        hand0_ = in.grip_xr;
        q0_ = in.grip_q_xr.normalized();
        vetoed_ = false;
    }

    Command none(const std::string &why, bool fault, Command::Event event = Command::Event::kNone)
    {
        return {Command::Act::kNone, last_, why, fault, event};
    }

    // Where the arm is, in the orientation the session commands unless the
    // wrist lags it by more than rot_hold_band_rad (it is turning: stop it
    // where it is). Taking the arm's own orientation at rest would adopt its
    // friction error at every release, and the wrist would ratchet away from
    // START's orientation.
    Command hold(const tf2::Transform &measured_ee, const std::string &why, bool fault,
                 Command::Event event = Command::Event::kNone)
    {
        const tf2::Quaternion kept = last_.getRotation();
        const tf2::Quaternion m = measured_ee.getRotation();
        const bool turning = angle_between(kept, m) > cfg_.rot_hold_band_rad;
        last_ = tf2::Transform(turning ? m : kept, measured_ee.getOrigin());
        return {Command::Act::kHold, last_, why, fault, event};
    }

    // Out of ENGAGED, and a press counts only once a release is seen.
    void drop_clutch()
    {
        if (mode_ == Mode::kEngaged) {
            mode_ = Mode::kReady;
        }
        release_required_ = true;
        trigger_release_required_ = true;
        a_release_required_ = true;
        a_valid_ = false;
        pos_locked_ = false;
        stick_release_required_ = true;
        b_release_required_ = true;
        elbow_release_required_ = true;
        nudge_release_required_ = true;
        y_release_required_ = true;
        dragging_ = false;
        vetoed_ = false;
    }

    void restart_calibration()
    {
        mode_ = Mode::kCalibrateX;
        release_required_ = true;
        dragging_ = false;
        vetoed_ = false;
        has_prev_ = false;  // the new space's first frame is not a jump
        lateness_.reset();  // nor is a restarted headset clock late
        late_s_ = 0.0;
        yaw_ = NAN;
    }

    // The robot never moves while calibrating: the grip only marks drags.
    Command calibrate(const Input &in, bool press, bool release)
    {
        if (press) {
            dragging_ = true;
            drag_start_ = in.grip_xr;
            return none({}, false);
        }
        if (!(release && dragging_)) {
            return none({}, false);
        }
        dragging_ = false;
        if (mode_ == Mode::kCalibrateX) {
            const Calibration c = calibrate_yaw(drag_start_, in.grip_xr, cfg_);
            if (!c.ok) {
                return none("+X drag rejected: " + c.reason, true, Command::Event::kDragRejected);
            }
            yaw_ = c.yaw_rad;
            mode_ = Mode::kCalibrateY;
            return none({}, false, Command::Event::kDragAccepted);
        }
        const std::string why = check_left_up_drag(yaw_, drag_start_, in.grip_xr, cfg_);
        if (!why.empty()) {
            restart_calibration();
            release_required_ = false;  // the grip is released now; the next press starts a drag
            return none("left-and-up drag rejected: " + why, true, Command::Event::kDragRejected);
        }
        rot_ = base_from_xr(yaw_);
        rot_.getRotation(rot_q_);
        mode_ = Mode::kReady;
        return none({}, false, Command::Event::kCalibrated);
    }

    Config cfg_;
    Mode mode_{Mode::kCalibrateX};
    tf2::Transform last_;
    uint32_t session_;
    uint32_t resets_;
    bool has_seq_{false};
    uint32_t last_seq_{0};
    // The clutch: the grip's hysteresis state, the page's press count, and
    // whether a release must be seen before a press counts (set by every
    // fault). A session starts released, because the node's START refuses a
    // held grip: a press that lands before the first tick (during START's
    // settle) then starts the first calibration drag instead of vanishing,
    // and a session always begins in calibration, where a press moves
    // nothing.
    bool squeezed_{false};
    bool has_presses_{false};
    uint32_t last_presses_{0};
    bool release_required_{false};
    // The jump guard and the lateness meter.
    bool has_prev_{false};
    tf2::Vector3 prev_grip_;
    double prev_time_{NAN};
    LatenessMeter lateness_;
    double late_s_{0.0};
    bool dragging_{false};
    bool vetoed_{false};
    bool in_fault_{false};     // for edge-only fault and clamp events
    bool quiet_fault_{false};  // this step's fault is the right hand's, while not driving
    bool clamped_{false};
    tf2::Vector3 drag_start_;
    double yaw_{NAN};
    tf2::Matrix3x3 rot_;
    tf2::Transform anchor_;
    tf2::Vector3 hand0_;
    // Orientation: START's (the box is relative to it), the hand's at the
    // press, the calibrated rotation as a quaternion, the last frame's (the
    // angular jump guard), and the lock.
    tf2::Quaternion start_rot_;
    tf2::Quaternion q0_{0.0, 0.0, 0.0, 1.0};
    tf2::Quaternion rot_q_{0.0, 0.0, 0.0, 1.0};
    tf2::Quaternion prev_q_{0.0, 0.0, 0.0, 1.0};
    bool rot_locked_{false};
    // The trigger and A: hysteresis or edge state, and whether a release
    // must be seen first (after a fault, as the grip).
    bool triggered_{false};
    bool trigger_release_required_{false};
    bool a_down_{false};
    bool a_release_required_{false};
    bool hand_closed_;
    // The speed: steps available each way from START's, the one in force
    // (0 = START's), and the stick's last direction (+1 up, -1 down, 0 at rest).
    int speed_level_{0};
    int stick_dir_{0};
    int stick_ticks_{0};         // ticks the stick has been held past engage the same way
    bool stick_counted_{false};  // this push's first flick changed (or hit) the speed
    bool stick_release_required_{false};
    // Fine mode (B): the fine scale in force, and B's edge state.
    bool fine_{false};
    bool b_down_{false};
    bool b_release_required_{false};
    // The sticks' analog moves and Y: a fault asks for each at rest first.
    bool elbow_release_required_{false};
    bool nudge_release_required_{false};
    bool left_squeezed_{false};  // the left grip, with the right grip's hysteresis
    bool nudged_{false};         // READY: the left stick moved the held pose; settle at rest
    bool twisted_{false};        // and twisted it
    // A held: the point the tool turns about, fixed at the lock or the grab.
    std::optional<tf2::Vector3> pivot_point_;
    bool y_down_{false};
    bool y_release_required_{false};
    // A: how long it has been held, and whether this press may count; held
    // past a_hold_s it locks translation (rotation about the pivot).
    int a_ticks_{0};
    bool a_valid_{false};
    bool pos_locked_{false};
    Force force_;
    double pivot_m_{0.0};
    double pending_pivot_m_{0.0};
};

}  // namespace teleop_law
