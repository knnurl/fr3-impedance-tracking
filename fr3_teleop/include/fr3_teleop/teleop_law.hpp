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
// calibration, the clutch with relative mapping, the heartbeat, and the clamps
// on what may be published. Position only; orientation comes at M6. No ROS
// here, so every decision is unit-tested (test/test_teleop_law.cpp).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <string>

#include <tf2/LinearMath/Matrix3x3.h>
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
    // degree of yaw, flat enough to be a horizontal direction, and the second
    // within this angle of the robot's +Y.
    double calib_min_m{0.15};
    double calib_max_slope{0.25};  // |vertical| / horizontal, ~14 deg
    double calib_axis_tol_rad{0.35};
    // Largest hand motion between two ticks that is still a hand. 80 mm in a
    // 10 ms tick is 8 m/s; a fast flick peaks near 2 m/s, so even two merged
    // XR frames pass. A tracking relocalisation teleports further, and the
    // lead cap alone would still chase it for 60 mm.
    double max_hand_step_m{0.08};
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
    if (across < cfg.calib_min_m) {
        return "the drag was " + mm(across) + " mm across, at least " + mm(cfg.calib_min_m) +
               " mm is needed";
    }
    if (std::abs(d.z()) > cfg.calib_max_slope * across) {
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

// The second drag, along the robot's +Y, checks the first under the
// calibrated rotation. A mirrored axis anywhere in the chain (the page, the
// bridge, this file) lands it near -Y, so it is caught every session rather
// than only by the unit tests.
inline std::string check_left_drag(double yaw_rad, const tf2::Vector3 &start_xr,
                                   const tf2::Vector3 &end_xr, const Config &cfg)
{
    const tf2::Vector3 d = base_from_xr(yaw_rad) * (end_xr - start_xr);
    const std::string why = drag_problem(d, cfg);
    if (!why.empty()) {
        return why;
    }
    const double off = wrap_pi(std::atan2(d.y(), d.x()) - M_PI_2);
    if (std::abs(off) > cfg.calib_axis_tol_rad) {
        return "the +Y drag came out " + deg(std::abs(off)) + " deg from the robot's +Y (limit " +
               deg(cfg.calib_axis_tol_rad) + " deg) - calibrate again";
    }
    return {};
}

// The target cut back to max_lead_m around the arm, then into the box. In
// that order because projecting onto a convex box never moves a point
// further from a point inside it, so the lead bound survives the box clamp
// whenever the arm is inside the box (START refuses otherwise). Empty reason
// if nothing was cut.
inline tf2::Vector3 clamp_target(const tf2::Vector3 &p, const tf2::Vector3 &measured,
                                 const Config &cfg, std::string *reason)
{
    tf2::Vector3 out = measured + clamp_norm(p - measured, cfg.max_lead_m);
    std::string why;
    if ((out - p).length() > 1e-9) {
        why = "lead " + mm((p - measured).length()) + " mm cut to " + mm(cfg.max_lead_m) + " mm";
    }
    const tf2::Vector3 lead_cut = out;
    out.setX(std::clamp(out.x(), cfg.box_x_min, cfg.box_x_max));
    out.setY(std::clamp(out.y(), cfg.box_y_min, cfg.box_y_max));
    out.setZ(std::clamp(out.z(), cfg.z_floor_m, cfg.box_z_max));
    if ((out - lead_cut).length() > 1e-9) {
        why += std::string(why.empty() ? "" : ", ") +
               (out.z() == cfg.z_floor_m && lead_cut.z() < cfg.z_floor_m ? "at the floor"
                                                                         : "at the workspace box");
    }
    if (reason) {
        *reason = why;
    }
    return out;
}

// The latest headset sample, as the node sees it this tick.
struct Input
{
    tf2::Vector3 grip_xr{NAN, NAN, NAN};  // grip-space position in the XR reference space, m
    bool tracked{true};   // false when the headset only estimates the pose (out of view)
    bool squeeze{false};  // the grip button: the clutch
    double age_s{NAN};    // since the bridge stamped it on arrival; NaN = none yet
    // How many reference-space resets (a recenter) the page has seen. A count
    // rather than a flag, so a dropped message cannot hide one.
    uint32_t space_resets{0};
};

// What a tick does. kHold publishes the measured pose once, so the arm stops
// where it is instead of coasting on to the last target. `fault` separates
// what the operator must be told (stale input, a jump, a recentre, a veto)
// from the ordinary (a release, a clamp).
struct Command
{
    enum class Act { kNone, kPublish, kHold };
    Act act{Act::kNone};
    tf2::Transform eq;
    std::string reason;
    bool fault{false};
};

// A last check on a target before it is committed (the node's joint-limit
// veto): empty to allow it, otherwise why not.
using Veto = std::function<std::string(const tf2::Transform &)>;

// One TELEOP session, from START to STOP. The node seeds it with the measured
// pose it published at START, and calls tick() at a fixed rate with the
// newest sample, after its own robot-state checks (measured_ee is valid).
//
// Calibrate +X, then +Y, then READY. In READY a fresh press of the grip
// engages: the anchor is the last pose this session published and the hand
// position is stored. While held, target = anchor + scale * R * (hand - hand
// at press), clamped. Releasing, stale input, a tracking jump, or a recenter
// holds at the measured pose and drops the clutch; after an input fault the
// grip must be seen released before a press counts again, so a burst of old
// poses after a stall can never move the arm. A vetoed target holds once and
// stays engaged, so the operator backs out by moving the hand back.
class Session
{
public:
    enum class Mode { kCalibrateX, kCalibrateY, kReady, kEngaged };

    Session(const Config &cfg, const tf2::Transform &seed, uint32_t space_resets)
        : cfg_(cfg), last_(seed), resets_(space_resets)
    {}

    Command tick(const Input &in, const tf2::Transform &measured_ee, const Veto &veto = nullptr)
    {
        if (in.space_resets != resets_) {
            resets_ = in.space_resets;
            const bool engaged = mode_ == Mode::kEngaged;
            restart_calibration();
            const std::string why = "the headset recentred - calibrate again";
            return engaged ? hold(measured_ee, why, true) : none(why, true);
        }
        const bool fresh = in.age_s <= cfg_.input_timeout_s && in.tracked && finite_vec(in.grip_xr);
        std::string why;
        if (std::isnan(in.age_s)) {
            why = "no headset input yet";
        } else if (!(in.age_s <= cfg_.input_timeout_s)) {
            why = "headset input stale";
        } else if (!in.tracked) {
            why = "the controller is not tracked - keep it in the headset's view";
        } else if (!finite_vec(in.grip_xr)) {
            why = "the controller position is not finite";
        } else if (has_prev_ && (in.grip_xr - prev_grip_).length() > cfg_.max_hand_step_m) {
            why = "the controller jumped " + mm((in.grip_xr - prev_grip_).length()) +
                  " mm in one tick - tracking glitch";
        }
        // After a stall the first sample is not judged against a stale one;
        // after a jump the new place is the reference, so one glitch faults once.
        has_prev_ = fresh;
        if (fresh) {
            prev_grip_ = in.grip_xr;
        }
        if (!why.empty()) {
            const bool engaged = mode_ == Mode::kEngaged;
            drop_clutch();
            return engaged ? hold(measured_ee, why, true) : none(why, true);
        }
        const bool press = in.squeeze && !was_squeezed_;
        const bool release = !in.squeeze && was_squeezed_;
        was_squeezed_ = in.squeeze;

        switch (mode_) {
            case Mode::kCalibrateX:
            case Mode::kCalibrateY:
                return calibrate(in, press, release);
            case Mode::kReady:
                if (!press) {
                    return none({}, false);
                }
                mode_ = Mode::kEngaged;
                anchor_ = last_;
                hand0_ = in.grip_xr;
                vetoed_ = false;
                break;
            case Mode::kEngaged:
                if (!in.squeeze) {
                    mode_ = Mode::kReady;
                    return hold(measured_ee, "clutch released", false);
                }
                break;
        }
        const tf2::Vector3 want = anchor_.getOrigin() + rot_ * (in.grip_xr - hand0_) * cfg_.scale;
        std::string cut;
        const tf2::Vector3 p = clamp_target(want, measured_ee.getOrigin(), cfg_, &cut);
        const tf2::Transform eq(anchor_.getRotation(), p);
        if (!finite_pose(eq)) {
            drop_clutch();
            return hold(measured_ee, "the target pose is not finite", true);
        }
        if (veto) {
            const std::string no = veto(eq);
            if (!no.empty()) {
                if (vetoed_) {
                    return none(no, true);  // the hold already went out
                }
                vetoed_ = true;
                return hold(measured_ee, no, true);
            }
        }
        vetoed_ = false;
        last_ = eq;
        return {Command::Act::kPublish, eq, cut, false};
    }

    // The node could not read the arm (stale robot state), so it cannot
    // publish a hold: drop the clutch and publish nothing. The controller
    // finishes slewing to the last target, at most max_lead_m away, and that
    // target stays the anchor for the next engage.
    Command interrupt(const std::string &why)
    {
        has_prev_ = false;
        drop_clutch();
        return none(why, true);
    }

    Mode mode() const { return mode_; }
    double yaw_rad() const { return yaw_; }
    const tf2::Transform &last_published() const { return last_; }

private:
    Command none(const std::string &why, bool fault)
    {
        return {Command::Act::kNone, last_, why, fault};
    }

    Command hold(const tf2::Transform &measured_ee, const std::string &why, bool fault)
    {
        last_ = measured_ee;
        return {Command::Act::kHold, measured_ee, why, fault};
    }

    // Out of ENGAGED, and a press counts only once a release is seen.
    void drop_clutch()
    {
        if (mode_ == Mode::kEngaged) {
            mode_ = Mode::kReady;
        }
        was_squeezed_ = true;
        dragging_ = false;
        vetoed_ = false;
    }

    void restart_calibration()
    {
        mode_ = Mode::kCalibrateX;
        dragging_ = false;
        was_squeezed_ = true;
        yaw_ = NAN;
        vetoed_ = false;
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
                return none("+X drag rejected: " + c.reason, true);
            }
            yaw_ = c.yaw_rad;
            mode_ = Mode::kCalibrateY;
            return none({}, false);
        }
        const std::string why = check_left_drag(yaw_, drag_start_, in.grip_xr, cfg_);
        if (!why.empty()) {
            restart_calibration();
            was_squeezed_ = false;  // the grip is released now; the next press starts a drag
            return none("+Y drag rejected: " + why, true);
        }
        rot_ = base_from_xr(yaw_);
        mode_ = Mode::kReady;
        return none({}, false);
    }

    Config cfg_;
    Mode mode_{Mode::kCalibrateX};
    tf2::Transform last_;
    uint32_t resets_;
    bool was_squeezed_{true};
    bool has_prev_{false};
    tf2::Vector3 prev_grip_;
    bool dragging_{false};
    bool vetoed_{false};
    tf2::Vector3 drag_start_;
    double yaw_{NAN};
    tf2::Matrix3x3 rot_;
    tf2::Transform anchor_;
    tf2::Vector3 hand0_;
};

}  // namespace teleop_law
