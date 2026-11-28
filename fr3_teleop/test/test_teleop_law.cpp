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

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "fr3_teleop/teleop_law.hpp"

using teleop_law::base_from_xr;
using teleop_law::calibrate_yaw;
using teleop_law::check_left_drag;
using teleop_law::clamp_target;
using teleop_law::Command;
using teleop_law::Config;
using teleop_law::Input;
using teleop_law::Session;
using teleop_law::xr_axes_to_base;

namespace {

constexpr double kTol = 1e-9;

void expect_near(const tf2::Vector3 &a, const tf2::Vector3 &b, double tol = kTol)
{
    EXPECT_NEAR(a.x(), b.x(), tol);
    EXPECT_NEAR(a.y(), b.y(), tol);
    EXPECT_NEAR(a.z(), b.z(), tol);
}

// The XR displacement that the rotation for this headset yaw maps to d_base.
tf2::Vector3 xr_from_base(double yaw, const tf2::Vector3 &d_base)
{
    return base_from_xr(yaw).transpose() * d_base;
}

Input sample(const tf2::Vector3 &p, bool squeeze, double age_s = 0.01, uint32_t resets = 0)
{
    Input in;
    in.grip_xr = p;
    in.squeeze = squeeze;
    in.age_s = age_s;
    in.space_resets = resets;
    return in;
}

const tf2::Transform kArm(tf2::Quaternion(1.0, 0.0, 0.0, 0.0), tf2::Vector3(0.45, 0.0, 0.40));
const tf2::Vector3 kHand(0.1, 1.2, -0.3);  // somewhere in the XR space

// Moves the hand from `from` to `to` in steps of at most 20 mm, as a real
// hand does between 100 Hz ticks (the jump guard rejects teleports), and
// returns the last tick's command. `all_none` is cleared if any tick acted.
Command walk(Session &s, const tf2::Vector3 &from, const tf2::Vector3 &to, bool squeeze,
             const tf2::Transform &arm = kArm, bool *all_none = nullptr,
             const teleop_law::Veto &veto = nullptr)
{
    const int n = std::max(1, static_cast<int>(std::ceil((to - from).length() / 0.02)));
    Command c;
    for (int i = 1; i <= n; ++i) {
        c = s.tick(sample(from + (to - from) * (static_cast<double>(i) / n), squeeze), arm, veto);
        if (all_none && c.act != Command::Act::kNone) {
            *all_none = false;
        }
    }
    return c;
}

// Both calibration drags, made physically along the robot's +X then +Y with
// a headset at this yaw. Leaves the grip released at kHand.
void calibrate(Session &s, double yaw)
{
    const tf2::Vector3 x_end = kHand + xr_from_base(yaw, tf2::Vector3(0.2, 0.0, 0.0));
    const tf2::Vector3 y_end = kHand + xr_from_base(yaw, tf2::Vector3(0.0, 0.2, 0.0));
    s.tick(sample(kHand, false), kArm);
    s.tick(sample(kHand, true), kArm);
    walk(s, kHand, x_end, true);
    s.tick(sample(x_end, false), kArm);
    walk(s, x_end, kHand, false);
    s.tick(sample(kHand, true), kArm);
    walk(s, kHand, y_end, true);
    s.tick(sample(y_end, false), kArm);
    walk(s, y_end, kHand, false);
}

}  // namespace

// --- Frames -----------------------------------------------------------------

TEST(Frames, XrForwardLeftUpMapToBaseXYZ)
{
    const tf2::Matrix3x3 r = xr_axes_to_base();
    expect_near(r * tf2::Vector3(0, 0, -1), tf2::Vector3(1, 0, 0));  // forward
    expect_near(r * tf2::Vector3(-1, 0, 0), tf2::Vector3(0, 1, 0));  // left
    expect_near(r * tf2::Vector3(0, 1, 0), tf2::Vector3(0, 0, 1));   // up
}

TEST(Frames, AxisSwapIsAProperRotation)
{
    const tf2::Matrix3x3 r = xr_axes_to_base();
    EXPECT_NEAR(r.determinant(), 1.0, kTol);
    const tf2::Matrix3x3 i = r * r.transpose();
    for (int k = 0; k < 3; ++k) {
        expect_near(i.getRow(k), tf2::Matrix3x3::getIdentity().getRow(k));
    }
}

TEST(Frames, YawTurnsOnlyAboutUp)
{
    const tf2::Matrix3x3 r = base_from_xr(0.7);
    expect_near(r * tf2::Vector3(0, 1, 0), tf2::Vector3(0, 0, 1));
}

// --- Yaw calibration --------------------------------------------------------

TEST(Calibration, RecoversHeadsetYawAllRound)
{
    const Config cfg;
    for (double yaw : {0.0, M_PI_2, M_PI, -3.0 * M_PI_4, 0.3}) {
        const tf2::Vector3 d = xr_from_base(yaw, tf2::Vector3(0.2, 0.0, 0.0));
        const auto c = calibrate_yaw(kHand, kHand + d, cfg);
        ASSERT_TRUE(c.ok) << c.reason;
        EXPECT_NEAR(teleop_law::wrap_pi(c.yaw_rad - yaw), 0.0, 1e-9) << "yaw " << yaw;
        expect_near(base_from_xr(c.yaw_rad) * d, tf2::Vector3(0.2, 0.0, 0.0));
    }
}

TEST(Calibration, TwoMillimetresOfNoiseCostsUnderADegree)
{
    const Config cfg;
    const tf2::Vector3 d = xr_from_base(0.0, tf2::Vector3(0.2, 0.002, 0.0));
    const auto c = calibrate_yaw(kHand, kHand + d, cfg);
    ASSERT_TRUE(c.ok);
    EXPECT_LT(std::abs(c.yaw_rad), 1.0 * M_PI / 180.0);
}

TEST(Calibration, RejectsShortSteepAndNonFiniteDrags)
{
    const Config cfg;
    EXPECT_FALSE(calibrate_yaw(kHand, kHand + xr_from_base(0, {0.10, 0, 0}), cfg).ok);
    EXPECT_FALSE(calibrate_yaw(kHand, kHand + xr_from_base(0, {0.20, 0, 0.10}), cfg).ok);
    EXPECT_TRUE(calibrate_yaw(kHand, kHand + xr_from_base(0, {0.20, 0, 0.04}), cfg).ok);
    EXPECT_FALSE(calibrate_yaw(kHand, tf2::Vector3(NAN, 0, 0), cfg).ok);
}

TEST(Calibration, LeftDragCatchesAMirror)
{
    const Config cfg;
    const double yaw = 0.4;
    const auto left = [&](const tf2::Vector3 &b) { return kHand + xr_from_base(yaw, b); };
    EXPECT_EQ(check_left_drag(yaw, kHand, left({0, 0.2, 0}), cfg), "");
    EXPECT_EQ(check_left_drag(yaw, kHand, left({0.05, 0.2, 0}), cfg), "");  // 14 deg off
    EXPECT_NE(check_left_drag(yaw, kHand, left({0, -0.2, 0}), cfg), "");    // mirrored
    EXPECT_NE(check_left_drag(yaw, kHand, left({0.2, 0.2, 0}), cfg), "");   // 45 deg off
}

// --- Clamps -----------------------------------------------------------------

TEST(Clamp, LeadIsCutAlongTheLineToTheArm)
{
    const Config cfg;
    std::string why;
    const tf2::Vector3 m(0.45, 0.0, 0.40);
    const tf2::Vector3 p = clamp_target(m + tf2::Vector3(0.3, 0.0, 0.0), m, cfg, &why);
    expect_near(p, m + tf2::Vector3(0.060, 0.0, 0.0));
    EXPECT_NE(why.find("lead"), std::string::npos);
}

TEST(Clamp, InsideEverythingIsUntouched)
{
    Config cfg;
    cfg.box_x_min = 0.2;
    cfg.box_x_max = 0.8;
    std::string why = "x";
    const tf2::Vector3 m(0.45, 0.0, 0.40);
    expect_near(clamp_target(m + tf2::Vector3(0.01, 0.02, 0.0), m, cfg, &why),
                m + tf2::Vector3(0.01, 0.02, 0.0));
    EXPECT_EQ(why, "");
}

TEST(Clamp, BoxAndFloorSlideTheTarget)
{
    Config cfg;
    cfg.box_x_max = 0.47;
    std::string why;
    const tf2::Vector3 m(0.45, 0.0, 0.40);
    expect_near(clamp_target(m + tf2::Vector3(0.05, 0.03, 0.0), m, cfg, &why),
                tf2::Vector3(0.47, 0.03, 0.40));
    EXPECT_NE(why.find("box"), std::string::npos);
    const tf2::Vector3 low(0.45, 0.0, 0.12);
    expect_near(clamp_target(low + tf2::Vector3(0.0, 0.0, -0.05), low, cfg, &why),
                tf2::Vector3(0.45, 0.0, 0.10));
    EXPECT_NE(why.find("floor"), std::string::npos);
}

// --- Session ----------------------------------------------------------------

TEST(Session, NothingMovesWhileCalibrating)
{
    Session s(Config{}, kArm, 0);
    const tf2::Vector3 far = kHand + tf2::Vector3(0.5, 0.0, 0.0);
    bool all_none = true;
    EXPECT_EQ(s.tick(sample(kHand, false), kArm).act, Command::Act::kNone);
    EXPECT_EQ(s.tick(sample(kHand, true), kArm).act, Command::Act::kNone);
    walk(s, kHand, far, true, kArm, &all_none);
    EXPECT_EQ(s.tick(sample(far, false), kArm).act, Command::Act::kNone);
    ASSERT_EQ(s.mode(), Session::Mode::kCalibrateY);  // a real drag completed
    EXPECT_EQ(s.tick(sample(far, true), kArm).act, Command::Act::kNone);
    walk(s, far, kHand, true, kArm, &all_none);
    EXPECT_TRUE(all_none);
}

TEST(Session, CalibrationReachesReady)
{
    Session s(Config{}, kArm, 0);
    calibrate(s, 1.1);
    EXPECT_EQ(s.mode(), Session::Mode::kReady);
    EXPECT_NEAR(s.yaw_rad(), 1.1, 1e-9);
}

TEST(Session, BadSecondDragRestartsCalibration)
{
    Session s(Config{}, kArm, 0);
    const tf2::Vector3 x_end = kHand + xr_from_base(0, {0.2, 0, 0});
    const tf2::Vector3 minus_y = kHand + xr_from_base(0, {0, -0.2, 0});
    s.tick(sample(kHand, false), kArm);
    s.tick(sample(kHand, true), kArm);
    walk(s, kHand, x_end, true);
    s.tick(sample(x_end, false), kArm);
    ASSERT_EQ(s.mode(), Session::Mode::kCalibrateY);
    walk(s, x_end, kHand, false);
    s.tick(sample(kHand, true), kArm);
    walk(s, kHand, minus_y, true);
    const Command c = s.tick(sample(minus_y, false), kArm);
    EXPECT_EQ(s.mode(), Session::Mode::kCalibrateX);
    EXPECT_NE(c.reason.find("+Y drag rejected"), std::string::npos);
}

TEST(Session, HandMotionMapsScaledIntoTheBaseFrame)
{
    const double yaw = -2.0;
    Session s(Config{}, kArm, 0);
    calibrate(s, yaw);
    ASSERT_EQ(s.tick(sample(kHand, true), kArm).act, Command::Act::kPublish);
    // 40 mm forward and 20 mm up in the room: half that at scale 0.5.
    const Command c = s.tick(sample(kHand + xr_from_base(yaw, {0.04, 0.0, 0.02}), true), kArm);
    ASSERT_EQ(c.act, Command::Act::kPublish);
    expect_near(c.eq.getOrigin(), kArm.getOrigin() + tf2::Vector3(0.02, 0.0, 0.01));
    EXPECT_NEAR(c.eq.getRotation().angleShortestPath(kArm.getRotation()), 0.0, 1e-9);
}

TEST(Session, EngagingNeverJumps)
{
    Session s(Config{}, kArm, 0);
    calibrate(s, 0.0);
    // The hand wandered far from where calibration ended: only motion counts.
    const tf2::Vector3 far = kHand + tf2::Vector3(0.3, -0.2, 0.1);
    walk(s, kHand, far, false);
    const Command c = s.tick(sample(far, true), kArm);
    ASSERT_EQ(c.act, Command::Act::kPublish);
    expect_near(c.eq.getOrigin(), kArm.getOrigin());
}

TEST(Session, ReleaseHoldsAndRegrabAnchorsThere)
{
    Session s(Config{}, kArm, 0);
    calibrate(s, 0.0);
    s.tick(sample(kHand, true), kArm);
    s.tick(sample(kHand + xr_from_base(0, {0.04, 0, 0}), true), kArm);
    // The arm got 15 mm of the 20 mm when the operator let go.
    const tf2::Transform arm(kArm.getRotation(), kArm.getOrigin() + tf2::Vector3(0.015, 0, 0));
    const Command rel = s.tick(sample(kHand + xr_from_base(0, {0.04, 0, 0}), false), arm);
    EXPECT_EQ(rel.act, Command::Act::kHold);
    expect_near(rel.eq.getOrigin(), arm.getOrigin());
    // Re-grab with the hand back where it started: the target stays put.
    const Command again = s.tick(sample(kHand, true), arm);
    ASSERT_EQ(again.act, Command::Act::kPublish);
    expect_near(again.eq.getOrigin(), arm.getOrigin());
}

TEST(Session, StaleInputHoldsAndDropsTheClutch)
{
    Session s(Config{}, kArm, 0);
    calibrate(s, 0.0);
    s.tick(sample(kHand, true), kArm);
    const Command c = s.tick(sample(kHand, true, 0.30), kArm);
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_EQ(s.mode(), Session::Mode::kReady);
    EXPECT_NE(c.reason.find("stale"), std::string::npos);
    // Further stale ticks publish nothing: the hold went out once.
    EXPECT_EQ(s.tick(sample(kHand, true, 0.5), kArm).act, Command::Act::kNone);
}

TEST(Session, BurstAfterAStallCannotMoveTheArm)
{
    Session s(Config{}, kArm, 0);
    calibrate(s, 0.0);
    s.tick(sample(kHand, true), kArm);
    s.tick(sample(kHand, true, 0.30), kArm);  // stall
    // The backlog arrives fresh-stamped, grip still held, hand far away.
    for (double dx : {0.05, 0.10, 0.15}) {
        const Command c = s.tick(sample(kHand + tf2::Vector3(dx, 0, 0), true), kArm);
        EXPECT_EQ(c.act, Command::Act::kNone);
    }
    // Only release then press engages again, and without a jump.
    const tf2::Vector3 there = kHand + tf2::Vector3(0.15, 0, 0);
    EXPECT_EQ(s.tick(sample(there, false), kArm).act, Command::Act::kNone);
    const Command c = s.tick(sample(there, true), kArm);
    ASSERT_EQ(c.act, Command::Act::kPublish);
    expect_near(c.eq.getOrigin(), kArm.getOrigin());
}

TEST(Session, TrackingJumpHoldsAndDropsTheClutch)
{
    Session s(Config{}, kArm, 0);
    calibrate(s, 0.0);
    s.tick(sample(kHand, true), kArm);
    // A fast but real hand: 30 mm per tick keeps publishing.
    tf2::Vector3 hand = kHand;
    for (int i = 0; i < 2; ++i) {
        hand += xr_from_base(0, {0.03, 0, 0});
        ASSERT_EQ(s.tick(sample(hand, true), kArm).act, Command::Act::kPublish);
    }
    // A relocalisation teleports the controller 200 mm.
    hand += xr_from_base(0, {0.0, 0.2, 0});
    const Command c = s.tick(sample(hand, true), kArm);
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_NE(c.reason.find("jumped"), std::string::npos);
    EXPECT_EQ(s.mode(), Session::Mode::kReady);
    // Steady at the new place: one fault, no re-engage while still held.
    EXPECT_EQ(s.tick(sample(hand, true), kArm).act, Command::Act::kNone);
    EXPECT_EQ(s.tick(sample(hand, false), kArm).act, Command::Act::kNone);
    EXPECT_EQ(s.tick(sample(hand, true), kArm).act, Command::Act::kPublish);
}

TEST(Session, JumpDuringCalibrationAbortsTheDrag)
{
    Session s(Config{}, kArm, 0);
    s.tick(sample(kHand, false), kArm);
    s.tick(sample(kHand, true), kArm);
    // The drag "ends" 200 mm away in one tick: not a drag, a glitch.
    s.tick(sample(kHand + xr_from_base(0, {0.2, 0, 0}), true), kArm);
    s.tick(sample(kHand + xr_from_base(0, {0.2, 0, 0}), false), kArm);
    EXPECT_EQ(s.mode(), Session::Mode::kCalibrateX);
}

TEST(Session, NoInputYetIsStale)
{
    Session s(Config{}, kArm, 0);
    const Command c = s.tick(Input{}, kArm);
    EXPECT_EQ(c.act, Command::Act::kNone);
    EXPECT_EQ(c.reason, "no headset input yet");
}

TEST(Session, NonFinitePositionIsStale)
{
    Session s(Config{}, kArm, 0);
    calibrate(s, 0.0);
    s.tick(sample(kHand, true), kArm);
    EXPECT_EQ(s.tick(sample(tf2::Vector3(NAN, 0, 0), true), kArm).act, Command::Act::kHold);
}

TEST(Session, RecentreHoldsAndRecalibrates)
{
    Session s(Config{}, kArm, 0);
    calibrate(s, 0.0);
    s.tick(sample(kHand, true, 0.01, 0), kArm);
    ASSERT_EQ(s.mode(), Session::Mode::kEngaged);
    const Command c = s.tick(sample(kHand, true, 0.01, 1), kArm);
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_EQ(s.mode(), Session::Mode::kCalibrateX);
    // A grip held through the recentre does not start a drag: releasing it
    // after a valid-looking +X motion must not complete one.
    const tf2::Vector3 fwd = kHand + tf2::Vector3(0, 0, -0.2);
    for (int i = 1; i <= 10; ++i) {
        s.tick(sample(kHand + (fwd - kHand) * (i / 10.0), true, 0.01, 1), kArm);
    }
    s.tick(sample(fwd, false, 0.01, 1), kArm);
    EXPECT_EQ(s.mode(), Session::Mode::kCalibrateX);
}

TEST(Session, FastHandIsClampedToTheLeadCap)
{
    Session s(Config{}, kArm, 0);
    calibrate(s, 0.0);
    s.tick(sample(kHand, true), kArm);
    // The hand sweeps 1 m while the arm has not moved yet.
    const tf2::Vector3 end = kHand + xr_from_base(0, {1.0, 0, 0});
    const Command c = walk(s, kHand, end, true);
    ASSERT_EQ(c.act, Command::Act::kPublish);
    EXPECT_NEAR((c.eq.getOrigin() - kArm.getOrigin()).length(), 0.060, 1e-9);
    // The anchor is untouched: once the arm catches up, the target is where
    // the hand says (0.5 m at scale 0.5), not where the clamp left it.
    const tf2::Transform caught(kArm.getRotation(), kArm.getOrigin() + tf2::Vector3(0.48, 0, 0));
    const Command later = s.tick(sample(end, true), caught);
    expect_near(later.eq.getOrigin(), kArm.getOrigin() + tf2::Vector3(0.5, 0, 0));
}

TEST(Session, UntrackedControllerHoldsAsAFault)
{
    Session s(Config{}, kArm, 0);
    calibrate(s, 0.0);
    s.tick(sample(kHand, true), kArm);
    Input lost = sample(kHand, true);
    lost.tracked = false;
    const Command c = s.tick(lost, kArm);
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_TRUE(c.fault);
    EXPECT_NE(c.reason.find("not tracked"), std::string::npos);
    EXPECT_EQ(s.mode(), Session::Mode::kReady);
}

TEST(Session, ReleaseIsNotAFaultButStaleIs)
{
    Session s(Config{}, kArm, 0);
    calibrate(s, 0.0);
    s.tick(sample(kHand, true), kArm);
    const Command rel = s.tick(sample(kHand, false), kArm);
    EXPECT_EQ(rel.act, Command::Act::kHold);
    EXPECT_FALSE(rel.fault);
    s.tick(sample(kHand, true), kArm);
    EXPECT_TRUE(s.tick(sample(kHand, true, 0.3), kArm).fault);
}

TEST(Session, InterruptDropsTheClutchAndKeepsTheTargetAsAnchor)
{
    Session s(Config{}, kArm, 0);
    calibrate(s, 0.0);
    s.tick(sample(kHand, true), kArm);
    const tf2::Vector3 there = kHand + xr_from_base(0, {0.04, 0, 0});
    const Command moved = s.tick(sample(there, true), kArm);
    ASSERT_EQ(moved.act, Command::Act::kPublish);
    // The robot state went stale: nothing can be published.
    const Command c = s.interrupt("robot state stale");
    EXPECT_EQ(c.act, Command::Act::kNone);
    EXPECT_TRUE(c.fault);
    EXPECT_EQ(s.mode(), Session::Mode::kReady);
    // Still held when the state returns: no re-engage.
    EXPECT_EQ(s.tick(sample(there, true), kArm).act, Command::Act::kNone);
    s.tick(sample(there, false), kArm);
    // The controller is still slewing to the last target, so that is the anchor.
    const Command again = s.tick(sample(there, true), kArm);
    ASSERT_EQ(again.act, Command::Act::kPublish);
    expect_near(again.eq.getOrigin(), moved.eq.getOrigin());
}

TEST(Session, VetoHoldsOnceStaysEngagedAndLetsGo)
{
    Session s(Config{}, kArm, 0);
    calibrate(s, 0.0);
    s.tick(sample(kHand, true), kArm);
    // Pretend a joint stop lies beyond x + 15 mm.
    const teleop_law::Veto veto = [](const tf2::Transform &eq) {
        return eq.getOrigin().x() > kArm.getOrigin().x() + 0.015 ? std::string("J2 at its stop")
                                                                 : std::string();
    };
    tf2::Vector3 hand = kHand;
    Command c;
    for (int i = 0; i < 4; ++i) {  // 10 mm of target per step at scale 0.5
        hand += xr_from_base(0, {0.02, 0, 0});
        c = s.tick(sample(hand, true), kArm, veto);
        if (c.act != Command::Act::kPublish) {
            break;
        }
    }
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_TRUE(c.fault);
    expect_near(c.eq.getOrigin(), kArm.getOrigin());
    EXPECT_EQ(s.mode(), Session::Mode::kEngaged);
    // Pushing further: no second hold on the wire.
    hand += xr_from_base(0, {0.02, 0, 0});
    EXPECT_EQ(s.tick(sample(hand, true), kArm, veto).act, Command::Act::kNone);
    // Backing the hand out publishes again, without a re-grab.
    const tf2::Vector3 back = kHand + xr_from_base(0, {0.02, 0, 0});
    const Command out = walk(s, hand, back, true, kArm, nullptr, veto);
    EXPECT_EQ(out.act, Command::Act::kPublish);
}
