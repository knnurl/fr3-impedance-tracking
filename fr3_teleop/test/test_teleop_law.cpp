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
#include <random>
#include <vector>

#include "fr3_teleop/teleop_law.hpp"

using teleop_law::base_from_xr;
using teleop_law::calibrate_yaw;
using teleop_law::check_left_up_drag;
using teleop_law::clamp_target;
using teleop_law::Command;
using teleop_law::Config;
using teleop_law::Force;
using teleop_law::Input;
using teleop_law::Session;
using teleop_law::xr_axes_to_base;

namespace {

constexpr double kTol = 1e-9;
constexpr double kFrame = 1.0 / 72.0;  // the Quest's frame period, s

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

const tf2::Transform kArm(tf2::Quaternion(1.0, 0.0, 0.0, 0.0), tf2::Vector3(0.45, 0.0, 0.40));
const tf2::Vector3 kHand(0.1, 1.2, -0.3);  // somewhere in the XR space

// The headset stream as the node hands it to the law: each frame gets the
// next seq and headset time, the page counts a press whenever the grip goes
// down, and stall() is what the node repeats while nothing new arrives.
struct Feed
{
    tf2::Vector3 hand{kHand};
    double squeeze{0.0};
    uint32_t presses{0};
    uint32_t seq{0};
    uint32_t session{7};
    uint32_t resets{0};
    double headset_s{100.0};  // the headset's clock
    double node_s{5000.0};    // the node's clock, unrelated
    double late_s{0.0};       // extra delay on the link
    bool visible{true};
    bool tracked{true};
    tf2::Quaternion q{0.0, 0.0, 0.0, 1.0};  // the hand's orientation in the XR space
    double trigger{0.0};
    bool a{false};
    double stick{0.0};  // -1 up, +1 down, as WebXR
    bool b{false};
    double stick_x{0.0};  // the right stick, sideways: the elbow
    bool left{true};      // a left controller in view
    double left_x{0.0};   // its stick: x the twist, y the height
    double left_y{0.0};
    double left_grip{0.0};  // its grip: held, x jogs the Hand
    bool y{false};          // Y: EPISODE
    Input last;

    void grip(bool on)
    {
        if (on && squeeze < 0.5) {
            ++presses;
        }
        squeeze = on ? 1.0 : 0.0;
    }

    // A new frame, sent dt after the last one.
    Input frame(double dt = kFrame)
    {
        headset_s += dt;
        node_s += dt;
        ++seq;
        last.grip_xr = hand;
        last.grip_q_xr = q;
        last.trigger = trigger;
        last.button_a = a;
        last.stick_y = stick;
        last.button_b = b;
        last.stick_x = stick_x;
        last.left_present = left;
        last.left_x = left_x;
        last.left_y = left_y;
        last.left_squeeze = left_grip;
        last.left_button_y = y;
        last.tracked = tracked;
        last.visible = visible;
        last.squeeze = squeeze;
        last.presses = presses;
        last.seq = seq;
        last.headset_time_s = headset_s;
        last.arrival_s = node_s + late_s;
        last.age_s = 0.005;
        last.xr_session = session;
        last.space_resets = resets;
        return last;
    }

    // Nothing new: the last frame again, this old.
    Input stall(double age_s)
    {
        Input in = last;
        in.age_s = age_s;
        return in;
    }
};

Session start(const Feed &f, const Config &cfg = Config{})
{
    return Session(cfg, kArm, f.session, f.resets);
}

Command tick(Session &s, Feed &f, const tf2::Transform &arm = kArm,
             const teleop_law::Veto &veto = nullptr, double dt = kFrame)
{
    return s.tick(f.frame(dt), arm, veto);
}

// Moves the hand to `to` in steps of at most 20 mm, one frame each, as a
// real hand does, and returns the last tick's command. `all_none` is cleared
// if any tick acted.
Command walk(Session &s, Feed &f, const tf2::Vector3 &to, const tf2::Transform &arm = kArm,
             bool *all_none = nullptr, const teleop_law::Veto &veto = nullptr)
{
    const tf2::Vector3 from = f.hand;
    const int n = std::max(1, static_cast<int>(std::ceil((to - from).length() / 0.02)));
    Command c;
    for (int i = 1; i <= n; ++i) {
        f.hand = from + (to - from) * (static_cast<double>(i) / n);
        c = tick(s, f, arm, veto);
        if (all_none && c.act != Command::Act::kNone) {
            *all_none = false;
        }
    }
    return c;
}

// Both calibration drags, made physically along the robot's +X, then to its
// left and up, with a headset at this yaw. Leaves the grip released at kHand.
void calibrate(Session &s, Feed &f, double yaw, const tf2::Transform &arm = kArm)
{
    const tf2::Vector3 x_end = kHand + xr_from_base(yaw, tf2::Vector3(0.2, 0.0, 0.0));
    const tf2::Vector3 y_end = kHand + xr_from_base(yaw, tf2::Vector3(0.0, 0.2, 0.15));
    tick(s, f, arm);
    f.grip(true);
    tick(s, f, arm);
    walk(s, f, x_end, arm);
    f.grip(false);
    tick(s, f, arm);
    walk(s, f, kHand, arm);
    f.grip(true);
    tick(s, f, arm);
    walk(s, f, y_end, arm);
    f.grip(false);
    tick(s, f, arm);
    walk(s, f, kHand, arm);
}

// Calibrated at yaw 0 and engaged at kHand.
void engaged(Session &s, Feed &f)
{
    calibrate(s, f, 0.0);
    f.grip(true);
    ASSERT_EQ(tick(s, f).act, Command::Act::kPublish);
    ASSERT_EQ(s.mode(), Session::Mode::kEngaged);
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

TEST(Calibration, NanLimitsFailClosed)
{
    Config cfg;
    cfg.calib_max_slope = NAN;
    EXPECT_FALSE(calibrate_yaw(kHand, kHand + xr_from_base(0, {0.20, 0, 0.10}), cfg).ok);
    cfg = Config{};
    cfg.calib_axis_tol_rad = NAN;
    EXPECT_NE(check_left_up_drag(0.0, kHand, kHand + xr_from_base(0, {0, 0.2, 0.15}), cfg), "");
    cfg = Config{};
    cfg.calib_rise_min_rad = NAN;
    EXPECT_NE(check_left_up_drag(0.0, kHand, kHand + xr_from_base(0, {0, 0.2, 0.15}), cfg), "");
}

TEST(Calibration, LeftAndUpDragChecksBothAxes)
{
    const Config cfg;
    const double yaw = 0.4;
    const auto drag = [&](const tf2::Vector3 &b) { return kHand + xr_from_base(yaw, b); };
    EXPECT_EQ(check_left_up_drag(yaw, kHand, drag({0, 0.2, 0.15}), cfg), "");     // 37 deg up
    EXPECT_EQ(check_left_up_drag(yaw, kHand, drag({0.05, 0.2, 0.15}), cfg), "");  // 14 deg off
    EXPECT_NE(check_left_up_drag(yaw, kHand, drag({0, -0.2, 0.15}), cfg), "");    // to the right
    EXPECT_NE(check_left_up_drag(yaw, kHand, drag({0.2, 0.2, 0.15}), cfg), "");   // 45 deg off
    EXPECT_NE(check_left_up_drag(yaw, kHand, drag({0, 0.2, 0}), cfg), "");        // level
    EXPECT_NE(check_left_up_drag(yaw, kHand, drag({0, 0.2, -0.15}), cfg), "");    // down
    EXPECT_NE(check_left_up_drag(yaw, kHand, drag({0, 0.04, 0.2}), cfg), "");     // 79 deg up
    EXPECT_NE(check_left_up_drag(yaw, kHand, drag({0, 0.08, 0.06}), cfg), "");    // 100 mm
}

// The mirrors a level +Y drag let through (review LAW-6): with the XR data
// negated in y, or in all three axes, both drags used to pass and hand-up
// then drove the arm down. Each must now fail calibration, and an unmirrored
// stream must pass it.
TEST(Calibration, VerticalMirrorsFailInASession)
{
    const tf2::Matrix3x3 none = tf2::Matrix3x3::getIdentity();
    const tf2::Matrix3x3 flip_y(1, 0, 0, 0, -1, 0, 0, 0, 1);
    const tf2::Matrix3x3 flip_xyz(-1, 0, 0, 0, -1, 0, 0, 0, -1);
    const tf2::Matrix3x3 flip_x(-1, 0, 0, 0, 1, 0, 0, 0, 1);
    for (double yaw : {0.0, 1.0, -2.5}) {
        for (const auto &[mirror, should_pass] :
             {std::pair{none, true}, std::pair{flip_y, false}, std::pair{flip_xyz, false},
              std::pair{flip_x, false}}) {
            Feed f;
            Session s = start(f);
            const tf2::Vector3 x_end = kHand + mirror * xr_from_base(yaw, {0.2, 0, 0});
            const tf2::Vector3 up_end = kHand + mirror * xr_from_base(yaw, {0, 0.2, 0.15});
            tick(s, f);
            f.grip(true);
            tick(s, f);
            walk(s, f, x_end);
            f.grip(false);
            tick(s, f);
            walk(s, f, kHand);
            f.grip(true);
            tick(s, f);
            walk(s, f, up_end);
            f.grip(false);
            tick(s, f);
            EXPECT_EQ(s.mode() == Session::Mode::kReady, should_pass) << "yaw " << yaw;
        }
    }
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

TEST(Clamp, FloorAndWallTogetherNameBoth)
{
    Config cfg;
    cfg.box_x_max = 0.47;
    std::string why;
    const tf2::Vector3 low(0.45, 0.0, 0.12);
    expect_near(clamp_target(low + tf2::Vector3(0.04, 0.0, -0.04), low, cfg, &why),
                tf2::Vector3(0.47, 0.0, 0.10));
    EXPECT_NE(why.find("floor"), std::string::npos);
    EXPECT_NE(why.find("box"), std::string::npos);
}

// The order of the two cuts, over random targets and arms: the lead bound
// holds wherever the arm is, and the box holds whenever the arm is inside it.
TEST(Clamp, LeadAlwaysHoldsAndTheBoxWhileTheArmIsInside)
{
    Config cfg;
    cfg.box_x_min = 0.20;
    cfg.box_x_max = 0.80;
    cfg.box_y_min = -0.45;
    cfg.box_y_max = 0.45;
    cfg.box_z_max = 0.80;
    std::mt19937 rng(20261128);
    std::uniform_real_distribution<double> u(-0.5, 1.5);
    auto inside = [&](const tf2::Vector3 &v) {
        return v.x() >= cfg.box_x_min - 1e-12 && v.x() <= cfg.box_x_max + 1e-12 &&
               v.y() >= cfg.box_y_min - 1e-12 && v.y() <= cfg.box_y_max + 1e-12 &&
               v.z() >= cfg.z_floor_m - 1e-12 && v.z() <= cfg.box_z_max + 1e-12;
    };
    int arms_inside = 0;
    double worst_lead = 0.0;
    for (int i = 0; i < 200000; ++i) {
        const tf2::Vector3 arm(u(rng), u(rng), u(rng));
        // Targets near the arm as well as far, so both cuts get exercised.
        const double reach = (i % 2) ? 0.1 : 1.0;
        const tf2::Vector3 p = arm + tf2::Vector3(u(rng), u(rng), u(rng)) * reach;
        const tf2::Vector3 out = clamp_target(p, arm, cfg, nullptr);
        worst_lead = std::max(worst_lead, (out - arm).length());
        ASSERT_LE((out - arm).length(), cfg.max_lead_m + 1e-12) << "arm outside: " << !inside(arm);
        if (inside(arm)) {
            ++arms_inside;
            ASSERT_TRUE(inside(out));
        }
    }
    EXPECT_GT(arms_inside, 1000);
    EXPECT_NEAR(worst_lead, cfg.max_lead_m, 1e-9);
    // The case that broke the other order: the arm 50 mm below the floor.
    const tf2::Vector3 sunk(0.45, 0.0, cfg.z_floor_m - 0.05);
    const tf2::Vector3 out = clamp_target(sunk + tf2::Vector3(0.05, 0.0, 0.0), sunk, cfg, nullptr);
    EXPECT_LE((out - sunk).length(), cfg.max_lead_m + 1e-12);
}

// --- Lateness ---------------------------------------------------------------

TEST(Lateness, MeasuresDelayBeyondTheBestPathWithoutSyncedClocks)
{
    teleop_law::LatenessMeter m;
    // Clocks 1234.5 s apart, 20 ms of true delay, then one frame 300 ms late.
    for (int i = 0; i < 10; ++i) {
        EXPECT_NEAR(m.update(1234.5 + i * kFrame + 0.020, i * kFrame, 60.0), 0.0, 1e-9);
    }
    EXPECT_NEAR(m.update(1234.5 + 10 * kFrame + 0.320, 10 * kFrame, 60.0), 0.300, 1e-9);
}

TEST(Lateness, ForgetsTheBestPathAfterTheWindow)
{
    teleop_law::LatenessMeter m;
    m.update(0.0, 0.0, 1.0);  // a best case of 0 delay, then 50 ms for 2 s
    double late = NAN;
    for (int i = 1; i <= 144; ++i) {
        late = m.update(i * kFrame + 0.050, i * kFrame, 1.0);
    }
    EXPECT_NEAR(late, 0.0, 1e-9);
}

// --- Session ----------------------------------------------------------------

TEST(Session, NothingMovesWhileCalibrating)
{
    Feed f;
    Session s = start(f);
    const tf2::Vector3 far = kHand + tf2::Vector3(0.5, 0.0, 0.0);
    bool all_none = true;
    EXPECT_EQ(tick(s, f).act, Command::Act::kNone);
    f.grip(true);
    EXPECT_EQ(tick(s, f).act, Command::Act::kNone);
    walk(s, f, far, kArm, &all_none);
    f.grip(false);
    EXPECT_EQ(tick(s, f).act, Command::Act::kNone);
    ASSERT_EQ(s.mode(), Session::Mode::kCalibrateY);  // a real drag completed
    f.grip(true);
    EXPECT_EQ(tick(s, f).act, Command::Act::kNone);
    walk(s, f, kHand, kArm, &all_none);
    EXPECT_TRUE(all_none);
}

TEST(Session, CalibrationReachesReady)
{
    Feed f;
    Session s = start(f);
    calibrate(s, f, 1.1);
    EXPECT_EQ(s.mode(), Session::Mode::kReady);
    EXPECT_NEAR(s.yaw_rad(), 1.1, 1e-9);
}

TEST(Session, BadSecondDragRestartsCalibration)
{
    Feed f;
    Session s = start(f);
    const tf2::Vector3 x_end = kHand + xr_from_base(0, {0.2, 0, 0});
    const tf2::Vector3 minus_y = kHand + xr_from_base(0, {0, -0.2, 0.15});
    tick(s, f);
    f.grip(true);
    tick(s, f);
    walk(s, f, x_end);
    f.grip(false);
    tick(s, f);
    ASSERT_EQ(s.mode(), Session::Mode::kCalibrateY);
    walk(s, f, kHand);
    f.grip(true);
    tick(s, f);
    walk(s, f, minus_y);
    f.grip(false);
    const Command c = tick(s, f);
    EXPECT_EQ(s.mode(), Session::Mode::kCalibrateX);
    EXPECT_NE(c.reason.find("left-and-up drag rejected"), std::string::npos);
}

TEST(Session, HandMotionMapsScaledIntoTheBaseFrame)
{
    const double yaw = -2.0;
    Feed f;
    Session s = start(f);
    calibrate(s, f, yaw);
    f.grip(true);
    ASSERT_EQ(tick(s, f).act, Command::Act::kPublish);
    // 40 mm forward and 20 mm up in the room: half that at scale 0.5.
    f.hand += xr_from_base(yaw, {0.04, 0.0, 0.02});
    const Command c = tick(s, f);
    ASSERT_EQ(c.act, Command::Act::kPublish);
    expect_near(c.eq.getOrigin(), kArm.getOrigin() + tf2::Vector3(0.02, 0.0, 0.01));
    EXPECT_NEAR(c.eq.getRotation().angleShortestPath(kArm.getRotation()), 0.0, 1e-9);
}

TEST(Session, EngagingNeverJumps)
{
    Feed f;
    Session s = start(f);
    calibrate(s, f, 0.0);
    // The hand wandered far from where calibration ended: only motion counts.
    walk(s, f, kHand + tf2::Vector3(0.3, -0.2, 0.1));
    f.grip(true);
    const Command c = tick(s, f);
    ASSERT_EQ(c.act, Command::Act::kPublish);
    expect_near(c.eq.getOrigin(), kArm.getOrigin());
}

TEST(Session, ReleaseHoldsAndRegrabAnchorsThere)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.hand += xr_from_base(0, {0.04, 0, 0});
    tick(s, f);
    // The arm got 15 mm of the 20 mm when the operator let go.
    const tf2::Transform arm(kArm.getRotation(), kArm.getOrigin() + tf2::Vector3(0.015, 0, 0));
    f.grip(false);
    const Command rel = tick(s, f, arm);
    EXPECT_EQ(rel.act, Command::Act::kHold);
    EXPECT_FALSE(rel.fault);
    expect_near(rel.eq.getOrigin(), arm.getOrigin());
    // Re-grab with the hand back where it started: the target stays put.
    f.hand = kHand;
    f.grip(true);
    const Command again = tick(s, f, arm);
    ASSERT_EQ(again.act, Command::Act::kPublish);
    expect_near(again.eq.getOrigin(), arm.getOrigin());
}

TEST(Session, StaleInputHoldsAndDropsTheClutch)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    const Command c = s.tick(f.stall(0.30), kArm);
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_TRUE(c.fault);
    EXPECT_EQ(s.mode(), Session::Mode::kReady);
    EXPECT_NE(c.reason.find("stale"), std::string::npos);
    // Further stale ticks publish nothing: the hold went out once.
    EXPECT_EQ(s.tick(f.stall(0.5), kArm).act, Command::Act::kNone);
}

TEST(Session, BurstAfterAStallCannotMoveTheArm)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    s.tick(f.stall(0.30), kArm);
    // The backlog arrives, grip still held, the hand far away.
    f.hand += tf2::Vector3(0.05, 0, 0);
    EXPECT_EQ(tick(s, f, kArm, nullptr, 0.30).act, Command::Act::kNone);
    for (int i = 0; i < 2; ++i) {
        f.hand += tf2::Vector3(0.05, 0, 0);
        EXPECT_EQ(tick(s, f).act, Command::Act::kNone);
    }
    // Only release then press engages again, and without a jump.
    f.grip(false);
    EXPECT_EQ(tick(s, f).act, Command::Act::kNone);
    f.grip(true);
    const Command c = tick(s, f);
    ASSERT_EQ(c.act, Command::Act::kPublish);
    expect_near(c.eq.getOrigin(), kArm.getOrigin());
}

TEST(Session, ReleasedBeforeAStallPressedDuringItDoesNotEngage)
{
    // The case the release rule exists for: the grip was up before the
    // stall, went down during it, and the backlog arrives pressed.
    Feed f;
    Session s = start(f);
    calibrate(s, f, 0.0);
    s.tick(f.stall(0.30), kArm);
    f.grip(true);
    f.hand += tf2::Vector3(0.05, 0, 0);
    EXPECT_EQ(tick(s, f, kArm, nullptr, 0.30).act, Command::Act::kNone);
    f.hand += tf2::Vector3(0.05, 0, 0);
    EXPECT_EQ(tick(s, f).act, Command::Act::kNone);
    EXPECT_EQ(s.mode(), Session::Mode::kReady);
    f.grip(false);
    tick(s, f);
    f.grip(true);
    EXPECT_EQ(tick(s, f).act, Command::Act::kPublish);
}

TEST(Session, TrackingJumpHoldsAndDropsTheClutch)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    // A fast but real hand: 30 mm per frame (2.2 m/s) keeps publishing.
    for (int i = 0; i < 2; ++i) {
        f.hand += xr_from_base(0, {0.03, 0, 0});
        ASSERT_EQ(tick(s, f).act, Command::Act::kPublish);
    }
    // A relocalisation teleports the controller 200 mm in one frame.
    f.hand += xr_from_base(0, {0.0, 0.2, 0});
    const Command c = tick(s, f);
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_NE(c.reason.find("jumped"), std::string::npos);
    EXPECT_EQ(s.mode(), Session::Mode::kReady);
    // Steady at the new place: one fault, no re-engage while still held.
    EXPECT_EQ(tick(s, f).act, Command::Act::kNone);
    f.grip(false);
    EXPECT_EQ(tick(s, f).act, Command::Act::kNone);
    f.grip(true);
    EXPECT_EQ(tick(s, f).act, Command::Act::kPublish);
}

TEST(Session, FastHandThroughAShortGapKeepsTheClutch)
{
    // 0.6 m/s with a 150 ms gap: 90 mm between frames is a hand, not a jump.
    Feed f;
    Session s = start(f);
    engaged(s, f);
    const tf2::Vector3 step = xr_from_base(0, {0.6 * kFrame, 0, 0});
    for (int i = 0; i < 5; ++i) {
        f.hand += step;
        ASSERT_EQ(tick(s, f).act, Command::Act::kPublish);
    }
    f.hand += xr_from_base(0, {0.6 * 0.15, 0, 0});
    const Command c = tick(s, f, kArm, nullptr, 0.15);
    EXPECT_EQ(c.act, Command::Act::kPublish) << c.reason;
    EXPECT_EQ(s.mode(), Session::Mode::kEngaged);
}

TEST(Session, JumpDuringCalibrationAbortsTheDrag)
{
    Feed f;
    Session s = start(f);
    tick(s, f);
    f.grip(true);
    tick(s, f);
    // The drag "ends" 200 mm away in one frame: not a drag, a glitch.
    f.hand += xr_from_base(0, {0.2, 0, 0});
    tick(s, f);
    f.grip(false);
    tick(s, f);
    EXPECT_EQ(s.mode(), Session::Mode::kCalibrateX);
}

TEST(Session, NoInputYetIsStale)
{
    Feed f;
    Session s = start(f);
    const Command c = s.tick(Input{}, kArm);
    EXPECT_EQ(c.act, Command::Act::kNone);
    EXPECT_EQ(c.reason, "no headset input yet");
}

TEST(Session, NonFinitePositionIsAFault)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.hand = tf2::Vector3(NAN, 0, 0);
    EXPECT_EQ(tick(s, f).act, Command::Act::kHold);
}

TEST(Session, NonFiniteMeasuredPoseInterrupts)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    const tf2::Transform bad(kArm.getRotation(), tf2::Vector3(NAN, 0, 0));
    const Command c = tick(s, f, bad);
    EXPECT_EQ(c.act, Command::Act::kNone);  // never a hold at a NaN pose
    EXPECT_TRUE(c.fault);
    EXPECT_EQ(s.mode(), Session::Mode::kReady);
}

TEST(Session, HiddenSessionHolds)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.visible = false;
    const Command c = tick(s, f);
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_TRUE(c.fault);
    EXPECT_NE(c.reason.find("not showing"), std::string::npos);
}

TEST(Session, LateFramesAreStaleThoughTheyKeepComing)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.late_s = 0.10;  // jitter well under the heartbeat drives on
    EXPECT_EQ(tick(s, f).act, Command::Act::kPublish);
    f.late_s = 0.30;  // a backlog: every frame arrives 300 ms after the best path
    const Command c = tick(s, f);
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_NE(c.reason.find("late"), std::string::npos);
    EXPECT_EQ(tick(s, f).act, Command::Act::kNone);
}

TEST(Session, ResentFrameCarriesNoMotion)
{
    // The node repeats the last frame between headset frames: same seq, so
    // no new jump judgement and no new lateness sample.
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.hand += xr_from_base(0, {0.02, 0, 0});
    const Command a = tick(s, f);
    const Command b = s.tick(f.stall(0.01), kArm);
    ASSERT_EQ(b.act, Command::Act::kPublish);
    expect_near(b.eq.getOrigin(), a.eq.getOrigin());
}

TEST(Session, GripHysteresisStopsChatter)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.squeeze = 0.45;  // between the thresholds: still held
    EXPECT_EQ(tick(s, f).act, Command::Act::kPublish);
    f.squeeze = 0.2;
    EXPECT_EQ(tick(s, f).act, Command::Act::kHold);
    f.squeeze = 0.45;  // rising, not yet a press
    EXPECT_EQ(tick(s, f).act, Command::Act::kNone);
    f.squeeze = 0.7;
    EXPECT_EQ(tick(s, f).act, Command::Act::kPublish);
}

TEST(Session, ReclutchHiddenInAGapIsCaughtByThePressCount)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.hand += xr_from_base(0, {0.04, 0, 0});
    const Command moved = tick(s, f);  // target +20 mm
    // Inside one gap the operator released, brought the hand back and pressed
    // again. The node only sees "held" before and after, and the hand back.
    f.hand = kHand;
    ++f.presses;
    const Command c = tick(s, f, kArm, nullptr, 0.1);
    ASSERT_EQ(c.act, Command::Act::kPublish);
    expect_near(c.eq.getOrigin(), moved.eq.getOrigin());  // not driven back
    f.hand += xr_from_base(0, {0.04, 0, 0});
    expect_near(tick(s, f).eq.getOrigin(), moved.eq.getOrigin() + tf2::Vector3(0.02, 0, 0));
}

TEST(Session, RecentreHoldsAndRecalibrates)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.resets = 1;
    const Command c = tick(s, f);
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_EQ(s.mode(), Session::Mode::kCalibrateX);
    // A grip held through the recentre does not start a drag: releasing it
    // after a valid-looking +X motion must not complete one.
    walk(s, f, kHand + tf2::Vector3(0, 0, -0.2));
    f.grip(false);
    tick(s, f);
    EXPECT_EQ(s.mode(), Session::Mode::kCalibrateX);
}

TEST(Session, RecentreIsNotFollowedByAJumpFault)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.resets = 1;
    f.hand += tf2::Vector3(0.3, 0, 0);  // the new origin moved every position
    EXPECT_NE(tick(s, f).reason.find("recentred"), std::string::npos);
    const Command next = tick(s, f);
    EXPECT_EQ(next.reason, "");
    EXPECT_FALSE(next.fault);
}

TEST(Session, NewXrSessionRecalibrates)
{
    // A page reload or a VR re-entry: a new local space, the reset count
    // unchanged. The old yaw must not survive it.
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.session = 8;
    const Command c = tick(s, f, kArm, nullptr, 3.0);
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_NE(c.reason.find("new headset session"), std::string::npos);
    EXPECT_EQ(s.mode(), Session::Mode::kCalibrateX);
}

TEST(Session, FrameCounterGoingBackwardsRecalibrates)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.seq = 3;
    tick(s, f);
    EXPECT_EQ(s.mode(), Session::Mode::kCalibrateX);
}

TEST(Session, FastHandIsClampedToTheLeadCap)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    // The hand sweeps 1 m while the arm has not moved yet.
    const tf2::Vector3 end = kHand + xr_from_base(0, {1.0, 0, 0});
    const Command c = walk(s, f, end);
    ASSERT_EQ(c.act, Command::Act::kPublish);
    EXPECT_NEAR((c.eq.getOrigin() - kArm.getOrigin()).length(), 0.060, 1e-9);
    // The anchor is untouched: once the arm catches up, the target is where
    // the hand says (0.5 m at scale 0.5), not where the clamp left it.
    const tf2::Transform caught(kArm.getRotation(), kArm.getOrigin() + tf2::Vector3(0.48, 0, 0));
    const Command later = tick(s, f, caught);
    expect_near(later.eq.getOrigin(), kArm.getOrigin() + tf2::Vector3(0.5, 0, 0));
}

TEST(Session, UntrackedControllerHoldsAsAFault)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.tracked = false;
    const Command c = tick(s, f);
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_TRUE(c.fault);
    EXPECT_NE(c.reason.find("not tracked"), std::string::npos);
    EXPECT_EQ(s.mode(), Session::Mode::kReady);
}

TEST(Session, InterruptDropsTheClutchAndKeepsTheTargetAsAnchor)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.hand += xr_from_base(0, {0.04, 0, 0});
    const Command moved = tick(s, f);
    ASSERT_EQ(moved.act, Command::Act::kPublish);
    // The robot state went stale: nothing can be published.
    const Command c = s.interrupt("robot state stale");
    EXPECT_EQ(c.act, Command::Act::kNone);
    EXPECT_TRUE(c.fault);
    EXPECT_EQ(s.mode(), Session::Mode::kReady);
    // Still held when the state returns: no re-engage.
    EXPECT_EQ(tick(s, f).act, Command::Act::kNone);
    f.grip(false);
    tick(s, f);
    // The controller is still slewing to the last target, so that is the anchor.
    f.grip(true);
    const Command again = tick(s, f);
    ASSERT_EQ(again.act, Command::Act::kPublish);
    expect_near(again.eq.getOrigin(), moved.eq.getOrigin());
}

TEST(Session, VetoHoldsOnceStaysEngagedAndLetsGo)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    // Pretend a joint stop lies beyond x + 15 mm.
    const teleop_law::Veto veto = [](const tf2::Transform &eq) {
        return eq.getOrigin().x() > kArm.getOrigin().x() + 0.015 ? std::string("J2 at its stop")
                                                                 : std::string();
    };
    Command c;
    for (int i = 0; i < 4; ++i) {  // 10 mm of target per step at scale 0.5
        f.hand += xr_from_base(0, {0.02, 0, 0});
        c = tick(s, f, kArm, veto);
        if (c.act != Command::Act::kPublish) {
            break;
        }
    }
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_TRUE(c.fault);
    expect_near(c.eq.getOrigin(), kArm.getOrigin());
    EXPECT_EQ(s.mode(), Session::Mode::kEngaged);
    // Pushing further: no second hold on the wire.
    f.hand += xr_from_base(0, {0.02, 0, 0});
    EXPECT_EQ(tick(s, f, kArm, veto).act, Command::Act::kNone);
    // Backing the hand out publishes again, without a re-grab.
    const Command out = walk(s, f, kHand + xr_from_base(0, {0.02, 0, 0}), kArm, nullptr, veto);
    EXPECT_EQ(out.act, Command::Act::kPublish);
}

TEST(Session, ASecondVetoInOneEngagementHoldsAgain)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    const teleop_law::Veto veto = [](const tf2::Transform &eq) {
        return eq.getOrigin().x() > kArm.getOrigin().x() + 0.015 ? std::string("J2 at its stop")
                                                                 : std::string();
    };
    for (int episode = 0; episode < 2; ++episode) {
        Command c;
        for (int i = 0; i < 4 && c.act != Command::Act::kHold; ++i) {
            f.hand += xr_from_base(0, {0.02, 0, 0});
            c = tick(s, f, kArm, veto);
        }
        EXPECT_EQ(c.act, Command::Act::kHold) << "episode " << episode;
        const Command out = walk(s, f, kHand, kArm, nullptr, veto);
        EXPECT_EQ(out.act, Command::Act::kPublish) << "episode " << episode;
    }
}

TEST(Session, AVetoRightAfterAReGrabHolds)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    bool stop = false;
    const teleop_law::Veto veto = [&stop](const tf2::Transform &) {
        return stop ? std::string("J2 at its stop") : std::string();
    };
    stop = true;
    f.hand += xr_from_base(0, {0.02, 0, 0});
    EXPECT_EQ(tick(s, f, kArm, veto).act, Command::Act::kHold);
    // Released while vetoed, and grabbed again with the joint still there:
    // the new engagement's first target is vetoed too, and must hold.
    f.grip(false);
    tick(s, f, kArm, veto);
    f.grip(true);
    const Command c = tick(s, f, kArm, veto);
    EXPECT_EQ(s.mode(), Session::Mode::kEngaged);
    EXPECT_EQ(c.act, Command::Act::kHold);
}

// A relocalisation during a stall or an interrupt is not a jump: the clutch
// already dropped, and the fault says what happened, not "tracking glitch".
TEST(Session, TheFirstFrameAfterAStallOrInterruptIsNotAJump)
{
    for (const bool interrupted : {false, true}) {
        Feed f;
        Session s = start(f);
        engaged(s, f);
        if (interrupted) {
            s.interrupt("robot state stale");
        } else {
            s.tick(f.stall(0.30), kArm);
        }
        f.hand += tf2::Vector3(1.5, 0.0, 0.0);  // 1.5 m in 0.3 s: a jump if judged
        const Command c = tick(s, f, kArm, nullptr, 0.30);
        EXPECT_EQ(c.reason.find("jumped"), std::string::npos) << c.reason;
        EXPECT_FALSE(c.fault) << c.reason;
    }
}

TEST(Session, TheWallHasNoDeadZone)
{
    Config cfg;
    cfg.box_x_max = kArm.getOrigin().x() + 0.05;
    Feed f;
    Session s = start(f, cfg);
    engaged(s, f);
    // 300 mm of target toward a wall 50 mm away.
    Command c = walk(s, f, f.hand + xr_from_base(0, {0.6, 0, 0}));
    ASSERT_EQ(c.act, Command::Act::kPublish);
    EXPECT_NEAR(c.eq.getOrigin().x(), cfg.box_x_max, 1e-9);
    EXPECT_NE(c.reason.find("box"), std::string::npos);
    // 20 mm of hand back is 10 mm of arm back, at once.
    c = walk(s, f, f.hand + xr_from_base(0, {-0.02, 0, 0}));
    ASSERT_EQ(c.act, Command::Act::kPublish);
    EXPECT_NEAR(c.eq.getOrigin().x(), cfg.box_x_max - 0.010, 1e-9);
    EXPECT_EQ(c.reason, "");
}

TEST(Session, HoldsKeepTheSessionOrientation)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    // The arm settles a little tilted after every move; position-only teleop
    // must not adopt that, or it ratchets one clutch cycle at a time.
    for (int cycle = 1; cycle <= 20; ++cycle) {
        tf2::Quaternion tilt;
        tilt.setRPY(0.005 * cycle, 0.0, 0.0);
        const tf2::Transform arm(tilt * kArm.getRotation(),
                                 kArm.getOrigin() + tf2::Vector3(0.001 * cycle, 0, 0));
        f.grip(false);
        const Command held = tick(s, f, arm);
        ASSERT_EQ(held.act, Command::Act::kHold);
        expect_near(held.eq.getOrigin(), arm.getOrigin());
        EXPECT_NEAR(held.eq.getRotation().angleShortestPath(kArm.getRotation()), 0.0, 1e-9);
        f.grip(true);
        const Command again = tick(s, f, arm);
        ASSERT_EQ(again.act, Command::Act::kPublish);
        EXPECT_NEAR(again.eq.getRotation().angleShortestPath(kArm.getRotation()), 0.0, 1e-9);
    }
    // A fault hold too.
    tf2::Quaternion tilt;
    tilt.setRPY(0.0, 0.05, 0.0);
    const tf2::Transform arm(tilt * kArm.getRotation(), kArm.getOrigin());
    f.tracked = false;
    const Command c = tick(s, f, arm);
    ASSERT_EQ(c.act, Command::Act::kHold);
    EXPECT_NEAR(c.eq.getRotation().angleShortestPath(kArm.getRotation()), 0.0, 1e-9);
}

// The session's own clamp order (it cuts inline, to move the anchor by the
// box's cut). With the arm sagged below the floor, the floor lifts the
// target, and the lead bound must still hold against where the arm is.
TEST(Session, TheLeadBoundHoldsWithTheArmBelowTheFloor)
{
    const Config cfg;
    Feed f;
    const tf2::Transform seed(kArm.getRotation(), tf2::Vector3(0.45, 0.0, cfg.z_floor_m + 0.01));
    Session s(cfg, seed, f.session, f.resets);
    calibrate(s, f, 0.0);
    f.grip(true);
    ASSERT_EQ(tick(s, f, seed).act, Command::Act::kPublish);
    const tf2::Transform sunk(seed.getRotation(), tf2::Vector3(0.45, 0.0, cfg.z_floor_m - 0.04));
    // 100 mm of hand along +X and 60 mm down: 50 mm ahead and 30 mm down of
    // target, which the floor stops at the floor.
    const Command c = walk(s, f, f.hand + xr_from_base(0, {0.1, 0, -0.06}), sunk);
    ASSERT_EQ(c.act, Command::Act::kPublish);
    EXPECT_LE((c.eq.getOrigin() - sunk.getOrigin()).length(), cfg.max_lead_m + 1e-9);
    EXPECT_NEAR(c.eq.getOrigin().z(), cfg.z_floor_m, 0.02);
    EXPECT_NE(c.reason.find("floor"), std::string::npos);
    EXPECT_NE(c.reason.find("lead"), std::string::npos);
}

// --- Feedback events ----------------------------------------------------------

namespace {

using Event = Command::Event;

// Ticks and walks that keep every event that is not kNone.
struct Events
{
    std::vector<Event> seen;

    Command tick(Session &s, Feed &f, const tf2::Transform &arm = kArm)
    {
        const Command c = s.tick(f.frame(), arm);
        if (c.event != Event::kNone) {
            seen.push_back(c.event);
        }
        return c;
    }

    void walk(Session &s, Feed &f, const tf2::Vector3 &to, const tf2::Transform &arm = kArm)
    {
        const tf2::Vector3 from = f.hand;
        const int n = std::max(1, static_cast<int>(std::ceil((to - from).length() / 0.02)));
        for (int i = 1; i <= n; ++i) {
            f.hand = from + (to - from) * (static_cast<double>(i) / n);
            tick(s, f, arm);
        }
    }
};

}  // namespace

TEST(Events, CalibrationAndClutchReportEachStepOnce)
{
    Feed f;
    Session s = start(f);
    Events e;
    e.tick(s, f);
    f.grip(true);
    e.tick(s, f);
    e.walk(s, f, kHand + xr_from_base(0, {0.2, 0, 0}));
    f.grip(false);
    e.tick(s, f);
    e.walk(s, f, kHand);
    f.grip(true);
    e.tick(s, f);
    e.walk(s, f, kHand + xr_from_base(0, {0, 0.2, 0.15}));
    f.grip(false);
    e.tick(s, f);
    e.walk(s, f, kHand);
    f.grip(true);
    e.tick(s, f);
    e.walk(s, f, kHand + xr_from_base(0, {0.02, 0, 0}));
    f.grip(false);
    e.tick(s, f);
    EXPECT_EQ(e.seen, (std::vector<Event>{Event::kDragAccepted, Event::kCalibrated, Event::kEngaged,
                                          Event::kReleased}));
}

TEST(Events, RejectedDragIsReported)
{
    Feed f;
    Session s = start(f);
    Events e;
    e.tick(s, f);
    f.grip(true);
    e.tick(s, f);
    e.walk(s, f, kHand + xr_from_base(0, {0.1, 0, 0}));  // too short
    f.grip(false);
    e.tick(s, f);
    EXPECT_EQ(e.seen, std::vector<Event>{Event::kDragRejected});
}

TEST(Events, AStallIsOneFaultNotOnePerTick)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    Events e;
    for (double age : {0.3, 0.4, 0.5, 0.6}) {
        const Command c = s.tick(f.stall(age), kArm);
        if (c.event != Event::kNone) {
            e.seen.push_back(c.event);
        }
    }
    e.tick(s, f);  // frames are back, the grip still held: nothing to report
    f.grip(false);
    e.tick(s, f);
    f.grip(true);
    e.tick(s, f);
    EXPECT_EQ(e.seen, (std::vector<Event>{Event::kFault, Event::kEngaged}));
}

TEST(Events, AClampIsReportedWhenItBeginsAndEnds)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    Events e;
    e.walk(s, f, kHand + xr_from_base(0, {0.4, 0, 0}));  // 200 mm of target: cut at 60 mm
    const tf2::Transform caught(kArm.getRotation(), kArm.getOrigin() + tf2::Vector3(0.19, 0, 0));
    e.tick(s, f, caught);  // the arm caught up: nothing cut any more
    e.tick(s, f, caught);
    EXPECT_EQ(e.seen, (std::vector<Event>{Event::kClampOn, Event::kClampOff}));
}

TEST(Session, APressBeforeTheFirstTickStartsTheFirstDrag)
{
    // START checks the grip before its 1 s settle; an operator who squeezes
    // during the settle, or right after START returns, gets a first frame
    // that is already held. That press must start the drag, not vanish.
    Feed f;
    Session s = start(f);
    Events e;
    f.grip(true);
    e.tick(s, f);
    e.walk(s, f, kHand + xr_from_base(0, {0.2, 0, 0}));
    f.grip(false);
    e.tick(s, f);
    EXPECT_EQ(s.mode(), Session::Mode::kCalibrateY);
    EXPECT_EQ(e.seen, std::vector<Event>{Event::kDragAccepted});
}

// --- The raw target (~/target_raw) -------------------------------------------

TEST(RawTarget, EqualsTheEquilibriumInsideEveryLimit)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    const Command c = walk(s, f, kHand + xr_from_base(0, {0.04, 0.02, 0}));
    ASSERT_EQ(c.act, Command::Act::kPublish);
    ASSERT_TRUE(c.target_raw.has_value());
    expect_near(c.target_raw->getOrigin(), c.eq.getOrigin());
    EXPECT_NEAR(c.target_raw->getRotation().angleShortestPath(c.eq.getRotation()), 0.0, 1e-12);
}

TEST(RawTarget, ShowsWhatTheLeadCapAndTheWallCut)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    // 1 m of hand at scale 0.5 asks for 0.5 m; the lead cap publishes 60 mm.
    const Command lead = walk(s, f, kHand + xr_from_base(0, {1.0, 0, 0}));
    ASSERT_EQ(lead.act, Command::Act::kPublish);
    ASSERT_TRUE(lead.target_raw.has_value());
    expect_near(lead.target_raw->getOrigin(), kArm.getOrigin() + tf2::Vector3(0.5, 0, 0));
    EXPECT_NEAR((lead.eq.getOrigin() - kArm.getOrigin()).length(), 0.060, 1e-9);

    // At a wall the cut folds into the anchor, so the raw target shows each
    // tick's push past it: the last 20 mm of hand, 10 mm of arm.
    Config cfg;
    cfg.box_x_max = kArm.getOrigin().x() + 0.05;
    Feed g;
    Session w = start(g, cfg);
    engaged(w, g);
    const Command wall = walk(w, g, g.hand + xr_from_base(0, {0.6, 0, 0}));
    ASSERT_EQ(wall.act, Command::Act::kPublish);
    ASSERT_TRUE(wall.target_raw.has_value());
    EXPECT_NEAR(wall.eq.getOrigin().x(), cfg.box_x_max, 1e-9);
    EXPECT_NEAR(wall.target_raw->getOrigin().x(), cfg.box_x_max + 0.010, 1e-9);
}

TEST(RawTarget, OnlyWhenTheHandAskedForSomewhere)
{
    Feed f;
    Session s = start(f);
    EXPECT_FALSE(tick(s, f).target_raw.has_value());  // calibrating
    calibrate(s, f, 0.0);
    EXPECT_FALSE(tick(s, f).target_raw.has_value());  // ready, released
    f.grip(true);
    EXPECT_TRUE(tick(s, f).target_raw.has_value());                   // engaged
    EXPECT_FALSE(s.tick(f.stall(1.0), kArm).target_raw.has_value());  // stale: a fault hold
    f.grip(false);
    tick(s, f);
    f.grip(true);
    ASSERT_TRUE(tick(s, f).target_raw.has_value());
    f.grip(false);
    const Command released = tick(s, f);
    EXPECT_EQ(released.act, Command::Act::kHold);
    EXPECT_FALSE(released.target_raw.has_value());
    // A vetoed target was still asked for: the record shows where.
    f.grip(true);
    tick(s, f);
    const teleop_law::Veto no = [](const tf2::Transform &) {
        return std::string("J4 at its stop");
    };
    f.hand += xr_from_base(0, {0.02, 0, 0});
    const Command vetoed = tick(s, f, kArm, no);
    EXPECT_EQ(vetoed.act, Command::Act::kHold);
    ASSERT_TRUE(vetoed.target_raw.has_value());
    EXPECT_GT(vetoed.target_raw->getOrigin().x(), kArm.getOrigin().x() + 0.005);
}

// --- M6: orientation -----------------------------------------------------------

namespace {

constexpr double kDeg = M_PI / 180.0;
const tf2::Vector3 kXrRight(1, 0, 0), kXrUp(0, 1, 0), kXrBack(0, 0, 1);

double between(const tf2::Quaternion &a, const tf2::Quaternion &b)
{
    return teleop_law::angle_between(a, b);
}

// Turns the hand by `rad` about an axis fixed in the XR space, in frames of
// at most 5 deg (under the angular jump guard). With `follow` the arm has
// reached each target before the next frame, so the lead cap never cuts.
Command turn(Session &s, Feed &f, const tf2::Vector3 &axis_xr, double rad, bool follow = true,
             tf2::Transform *arm_io = nullptr)
{
    tf2::Transform arm = arm_io ? *arm_io : kArm;
    const int n = std::max(1, static_cast<int>(std::ceil(std::abs(rad) / (5 * kDeg))));
    const tf2::Quaternion step(axis_xr, rad / n);
    Command c;
    for (int i = 0; i < n; ++i) {
        f.q = (step * f.q).normalized();
        c = tick(s, f, arm);
        if (follow && c.act == Command::Act::kPublish) {
            arm.setRotation(c.eq.getRotation());
        }
    }
    if (arm_io) {
        *arm_io = arm;
    }
    return c;
}

}  // namespace

TEST(Orientation, ScaleAndAnglesTakeTheShortWay)
{
    const tf2::Quaternion q(tf2::Vector3(0, 0, 1), 40 * kDeg);
    const tf2::Quaternion neg(-q.x(), -q.y(), -q.z(), -q.w());
    EXPECT_NEAR(teleop_law::rotation_angle(q), 40 * kDeg, 1e-12);
    EXPECT_NEAR(teleop_law::rotation_angle(neg), 40 * kDeg, 1e-12);
    EXPECT_NEAR(between(teleop_law::scale_rotation(q, 0.5),
                        tf2::Quaternion(tf2::Vector3(0, 0, 1), 20 * kDeg)),
                0.0, 1e-12);
    EXPECT_NEAR(between(teleop_law::scale_rotation(neg, 0.5),
                        tf2::Quaternion(tf2::Vector3(0, 0, 1), 20 * kDeg)),
                0.0, 1e-12);
    // A tiny angle keeps its precision (acos would lose it).
    EXPECT_NEAR(teleop_law::rotation_angle(tf2::Quaternion(tf2::Vector3(1, 0, 0), 1e-7)), 1e-7,
                1e-15);
}

TEST(Orientation, HandTurnsMapToTheBaseAxesAtEveryYaw)
{
    for (double yaw : {0.0, 1.0, -2.0, 3.0}) {
        for (const tf2::Vector3 &axis : {kXrRight, kXrUp, kXrBack}) {
            Feed f;
            Session s = start(f);
            calibrate(s, f, yaw);
            f.grip(true);
            ASSERT_EQ(tick(s, f).act, Command::Act::kPublish);
            const Command c = turn(s, f, axis, 10 * kDeg);
            ASSERT_EQ(c.act, Command::Act::kPublish);
            const tf2::Vector3 base_axis = base_from_xr(yaw) * axis;
            const tf2::Quaternion want = tf2::Quaternion(base_axis, 10 * kDeg) * kArm.getRotation();
            EXPECT_NEAR(between(c.eq.getRotation(), want), 0.0, 1e-9)
                << "yaw " << yaw << ", axis " << axis.x() << " " << axis.y() << " " << axis.z();
        }
    }
    // Up is up whatever the yaw: a turn about XR up is a turn about base z.
    EXPECT_NEAR((base_from_xr(2.0) * kXrUp - tf2::Vector3(0, 0, 1)).length(), 0.0, 1e-12);
}

TEST(Orientation, ScaleHalvesTheTurn)
{
    Config cfg;
    cfg.rot_scale = 0.5;
    Feed f;
    Session s = start(f, cfg);
    engaged(s, f);
    const Command c = turn(s, f, kXrUp, 20 * kDeg);
    EXPECT_NEAR(between(c.eq.getRotation(), kArm.getRotation()), 10 * kDeg, 1e-9);
}

TEST(Orientation, EngagingNeverJumpsInOrientation)
{
    Feed f;
    Session s = start(f);
    calibrate(s, f, 0.4);
    // Any hand pose, reached at a hand's pace (a snap would be a tracking glitch).
    turn(s, f, tf2::Vector3(1, 2, 3).normalized(), 70 * kDeg);
    f.grip(true);
    const Command c = tick(s, f);
    ASSERT_EQ(c.act, Command::Act::kPublish);
    EXPECT_NEAR(between(c.eq.getRotation(), kArm.getRotation()), 0.0, 1e-12);
}

TEST(Orientation, ASignFlipIsNeitherAJumpNorATurn)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    const Command before = turn(s, f, kXrUp, 8 * kDeg);
    f.q = tf2::Quaternion(-f.q.x(), -f.q.y(), -f.q.z(), -f.q.w());
    tf2::Transform arm(before.eq.getRotation(), kArm.getOrigin());
    const Command c = tick(s, f, arm);
    EXPECT_EQ(c.act, Command::Act::kPublish);
    EXPECT_FALSE(c.fault);
    EXPECT_NEAR(between(c.eq.getRotation(), before.eq.getRotation()), 0.0, 1e-9);
}

TEST(Orientation, AFlipFasterThanAHandIsATrackingGlitch)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.q = tf2::Quaternion(kXrUp, 60 * kDeg) * f.q;  // 60 deg in one 14 ms frame
    const Command c = tick(s, f);
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_TRUE(c.fault);
    EXPECT_NE(c.reason.find("turned"), std::string::npos) << c.reason;
    EXPECT_EQ(s.mode(), Session::Mode::kReady);
    // The new orientation is the reference: a re-grab from there is fine.
    f.grip(false);
    tick(s, f);
    f.grip(true);
    EXPECT_EQ(tick(s, f).act, Command::Act::kPublish);
}

TEST(Orientation, TheLeadCapCutsAlongTheShortestTurnAndTheWristCatchesUp)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    const Command c = turn(s, f, kXrUp, 40 * kDeg, false);  // the arm does not turn
    ASSERT_EQ(c.act, Command::Act::kPublish);
    Config cfg;
    EXPECT_NEAR(between(c.eq.getRotation(), kArm.getRotation()), cfg.max_lead_rad, 1e-9);
    EXPECT_NE(c.reason.find("turn"), std::string::npos) << c.reason;
    // About the same axis as the hand: base z.
    const tf2::Quaternion cut(tf2::Vector3(0, 0, 1), cfg.max_lead_rad);
    EXPECT_NEAR(between(c.eq.getRotation(), cut * kArm.getRotation()), 0.0, 1e-9);
    // The cut is not kept: once the wrist catches up, the target is the hand's 40 deg.
    const tf2::Transform caught(
        tf2::Quaternion(tf2::Vector3(0, 0, 1), 35 * kDeg) * kArm.getRotation(), kArm.getOrigin());
    const Command later = tick(s, f, caught);
    EXPECT_NEAR(between(later.eq.getRotation(), kArm.getRotation()), 40 * kDeg, 1e-9);
}

TEST(Orientation, TheTiltBoxCutsAndTurningBackMovesAtOnce)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    tf2::Transform arm = kArm;
    // About XR forward-back = base x: the tool axis (down) tilts.
    Command c = turn(s, f, kXrBack, -60 * kDeg, true, &arm);
    ASSERT_EQ(c.act, Command::Act::kPublish);
    Config cfg;
    EXPECT_NEAR(between(c.eq.getRotation(), kArm.getRotation()), cfg.max_tilt_rad, 1e-9);
    EXPECT_NE(c.reason.find("tilt"), std::string::npos) << c.reason;
    c = turn(s, f, kXrBack, 10 * kDeg, true, &arm);
    EXPECT_NEAR(between(c.eq.getRotation(), kArm.getRotation()), cfg.max_tilt_rad - 10 * kDeg,
                1e-9);
    EXPECT_EQ(c.reason, "");
}

TEST(Orientation, TheTwistBoxCutsAndTurningBackMovesAtOnce)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    tf2::Transform arm = kArm;
    // About XR up = base z: the tool turns about its own (vertical) axis.
    Command c = turn(s, f, kXrUp, 120 * kDeg, true, &arm);
    Config cfg;
    EXPECT_NEAR(between(c.eq.getRotation(), kArm.getRotation()), cfg.max_twist_rad, 1e-9);
    EXPECT_NE(c.reason.find("twist"), std::string::npos) << c.reason;
    c = turn(s, f, kXrUp, -10 * kDeg, true, &arm);
    EXPECT_NEAR(between(c.eq.getRotation(), kArm.getRotation()), cfg.max_twist_rad - 10 * kDeg,
                1e-9);
}

TEST(Orientation, TheBoxAloneAndTheLeadAloneAlwaysHold)
{
    std::mt19937 rng(11);
    std::normal_distribution<double> g(0.0, 1.0);
    auto random_q = [&]() { return tf2::Quaternion(g(rng), g(rng), g(rng), g(rng)).normalized(); };
    Config cfg;
    const tf2::Quaternion start = kArm.getRotation();
    const tf2::Vector3 n = tf2::quatRotate(start, tf2::Vector3(0, 0, 1));
    for (int i = 0; i < 200000; ++i) {
        const tf2::Quaternion q = random_q(), measured = random_q();
        const tf2::Quaternion boxed = teleop_law::box_rotation(q, start, cfg, nullptr);
        const tf2::Vector3 axis = tf2::quatRotate(boxed, tf2::Vector3(0, 0, 1));
        const double tilt = std::atan2(axis.cross(n).length(), axis.dot(n));
        ASSERT_LE(tilt, cfg.max_tilt_rad + 1e-9) << i;
        const tf2::Quaternion out = teleop_law::lead_rotation(boxed, measured, cfg, nullptr);
        ASSERT_LE(between(out, measured), cfg.max_lead_rad + 1e-9) << i;
        ASSERT_NEAR(out.length(), 1.0, 1e-9) << i;
    }
}

TEST(Orientation, TheBoxHoldsPastAQuarterTurn)
{
    // The cell runs 100 deg of tilt and twist: past 90 deg the tool axis points
    // up from START's, and the box must still pass what is inside and cut the rest.
    Config cfg;
    cfg.max_tilt_rad = cfg.max_twist_rad = 100 * kDeg;
    const tf2::Quaternion start = kArm.getRotation();
    const tf2::Vector3 n = tf2::quatRotate(start, tf2::Vector3(0, 0, 1));
    const tf2::Vector3 side = tf2::quatRotate(start, tf2::Vector3(1, 0, 0));
    auto tilt_of = [&](const tf2::Quaternion &q) {
        const tf2::Vector3 axis = tf2::quatRotate(q, tf2::Vector3(0, 0, 1));
        return std::atan2(axis.cross(n).length(), axis.dot(n));
    };
    std::string why;
    for (double twist : {0.0, 95 * kDeg, -95 * kDeg}) {
        const tf2::Quaternion in =
            tf2::Quaternion(side, 95 * kDeg) * tf2::Quaternion(n, twist) * start;
        const tf2::Quaternion boxed = teleop_law::box_rotation(in, start, cfg, &why);
        EXPECT_EQ(why, "") << twist;
        EXPECT_NEAR(between(boxed, in), 0.0, 1e-9) << twist;
    }
    const tf2::Quaternion over = tf2::Quaternion(side, 120 * kDeg) * start;
    const tf2::Quaternion boxed = teleop_law::box_rotation(over, start, cfg, &why);
    EXPECT_NEAR(tilt_of(boxed), 100 * kDeg, 1e-9);
    EXPECT_NE(why.find("tilt 120 deg cut to 100 deg"), std::string::npos) << why;
    const tf2::Quaternion spun = tf2::Quaternion(n, 130 * kDeg) * start;
    teleop_law::box_rotation(spun, start, cfg, &why);
    EXPECT_NE(why.find("twist 130 deg cut to 100 deg"), std::string::npos) << why;
    std::mt19937 rng(12);
    std::normal_distribution<double> g(0.0, 1.0);
    for (int i = 0; i < 100000; ++i) {
        const tf2::Quaternion q = tf2::Quaternion(g(rng), g(rng), g(rng), g(rng)).normalized();
        ASSERT_LE(tilt_of(teleop_law::box_rotation(q, start, cfg, nullptr)),
                  cfg.max_tilt_rad + 1e-9)
            << i;
    }
}

TEST(Orientation, ANonRotationIsAnInputFault)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.q = tf2::Quaternion(0.0, 0.0, 0.0, 0.5);
    const Command c = tick(s, f);
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_TRUE(c.fault);
    EXPECT_NE(c.reason.find("orientation"), std::string::npos) << c.reason;
}

// --- M6: the rotation lock (A) -------------------------------------------------

TEST(RotationLock, AKeepsTheOrientationAndAgainLetsItTurnWithoutAJump)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    tf2::Transform arm = kArm;
    turn(s, f, kXrUp, 10 * kDeg, true, &arm);
    f.a = true;  // a click: the toggle comes at the release
    tick(s, f, arm);
    f.a = false;
    Command c = tick(s, f, arm);
    EXPECT_EQ(c.event, Command::Event::kRotationLocked);
    EXPECT_TRUE(s.rotation_locked());
    const tf2::Quaternion held = c.eq.getRotation();
    c = turn(s, f, kXrUp, 20 * kDeg, true, &arm);  // turns, and also moves:
    f.hand += xr_from_base(0, {0.02, 0, 0});
    c = tick(s, f, arm);
    EXPECT_NEAR(between(c.eq.getRotation(), held), 0.0, 1e-9);
    EXPECT_GT(c.eq.getOrigin().x(), kArm.getOrigin().x() + 0.005);  // position still follows
    f.a = true;
    tick(s, f, arm);
    f.a = false;
    c = tick(s, f, arm);
    EXPECT_EQ(c.event, Command::Event::kRotationUnlocked);
    EXPECT_NEAR(between(c.eq.getRotation(), held), 0.0, 1e-9);  // no jump to the hand's 30 deg
    c = turn(s, f, kXrUp, 5 * kDeg, true, &arm);
    EXPECT_NEAR(between(c.eq.getRotation(), held), 5 * kDeg, 1e-9);
}

TEST(RotationLock, APressDuringAFaultDoesNotToggleLater)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.a = true;
    s.tick(f.stall(1.0), kArm);  // stale, A down
    f.grip(false);
    EXPECT_NE(tick(s, f).event, Command::Event::kRotationLocked);
    EXPECT_FALSE(s.rotation_locked());
    f.a = false;
    EXPECT_NE(tick(s, f).event, Command::Event::kRotationLocked);  // its release neither
    f.a = true;                                                    // a fresh click counts
    tick(s, f);
    f.a = false;
    EXPECT_EQ(tick(s, f).event, Command::Event::kRotationLocked);
}

// --- M6: holds (D4) ------------------------------------------------------------

TEST(OrientationHold, MeasuredOnlyWhenTheWristLagsBeyondItsFrictionBand)
{
    Config cfg;
    cfg.rot_hold_band_rad = 2.6 * kDeg;  // 1.5 x 1.7 deg, commission's band
    const tf2::Quaternion a = kArm.getRotation();
    for (const double lag_deg : {1.5, 10.0}) {
        Feed f;
        Session s = start(f, cfg);
        engaged(s, f);
        const tf2::Transform arm(tf2::Quaternion(tf2::Vector3(1, 0, 0), lag_deg * kDeg) * a,
                                 kArm.getOrigin());
        f.grip(false);
        const Command c = tick(s, f, arm);
        ASSERT_EQ(c.act, Command::Act::kHold);
        const double kept = between(c.eq.getRotation(), a);
        if (lag_deg < 2.6) {
            EXPECT_NEAR(kept, 0.0, 1e-9) << "within the band: commanded";
        } else {
            EXPECT_NEAR(between(c.eq.getRotation(), arm.getRotation()), 0.0, 1e-9)
                << "beyond it: measured";
        }
    }
}

TEST(OrientationHold, NoRatchetOverTwentyClutchCycles)
{
    Config cfg;
    cfg.rot_hold_band_rad = 2.6 * kDeg;
    Feed f;
    Session s = start(f, cfg);
    calibrate(s, f, 0.0);
    // The wrist rests 1.5 deg off, alternately either way, as friction leaves it.
    for (int i = 0; i < 20; ++i) {
        const double off = (i % 2 ? 1.5 : -1.5) * kDeg;
        const tf2::Transform arm(tf2::Quaternion(tf2::Vector3(0, 1, 0), off) * kArm.getRotation(),
                                 kArm.getOrigin());
        f.grip(true);
        tick(s, f, arm);
        f.grip(false);
        const Command c = tick(s, f, arm);
        ASSERT_EQ(c.act, Command::Act::kHold);
        ASSERT_NEAR(between(c.eq.getRotation(), kArm.getRotation()), 0.0, 1e-9) << i;
    }
}

// --- M6: the gripper -------------------------------------------------------------

TEST(Gripper, TheTriggerTogglesInReadyAndEngaged)
{
    using G = Command::Gripper;
    Feed f;
    Session s = start(f);
    calibrate(s, f, 0.0);  // READY
    f.trigger = 0.75;
    EXPECT_EQ(tick(s, f).gripper, G::kClose);
    f.trigger = 0.5;  // still held (above release)
    EXPECT_EQ(tick(s, f).gripper, G::kNone);
    f.trigger = 0.2;
    EXPECT_EQ(tick(s, f).gripper, G::kNone);
    f.trigger = 0.8;
    EXPECT_EQ(tick(s, f).gripper, G::kOpen);
    f.trigger = 0.0;
    tick(s, f);
    f.grip(true);  // ENGAGED
    ASSERT_EQ(tick(s, f).act, Command::Act::kPublish);
    f.trigger = 1.0;
    const Command c = tick(s, f);
    EXPECT_EQ(c.gripper, G::kClose);
    EXPECT_EQ(c.act, Command::Act::kPublish);  // and the arm still follows
    EXPECT_TRUE(s.hand_closed());
}

TEST(Gripper, HysteresisStopsChatter)
{
    using G = Command::Gripper;
    Feed f;
    Session s = start(f);
    calibrate(s, f, 0.0);
    int asks = 0;
    for (double v : {0.69, 0.5, 0.65, 0.71, 0.4, 0.69, 0.35, 0.68, 0.31, 0.7}) {
        f.trigger = v;
        asks += tick(s, f).gripper != G::kNone;
    }
    EXPECT_EQ(asks, 1);  // only the 0.71: it never fell to 0.3 after
}

TEST(Gripper, NothingWhileCalibratingNorFromAPressHeldThrough)
{
    using G = Command::Gripper;
    Feed f;
    Session s = start(f);
    f.trigger = 1.0;
    EXPECT_EQ(tick(s, f).gripper, G::kNone);
    calibrate(s, f, 0.0);  // the trigger stays pressed throughout
    EXPECT_EQ(tick(s, f).gripper, G::kNone);
    f.trigger = 0.0;
    tick(s, f);
    f.trigger = 1.0;
    EXPECT_EQ(tick(s, f).gripper, G::kClose);
}

TEST(Gripper, NothingOnAFaultyFrameNorAfterIt)
{
    using G = Command::Gripper;
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.trigger = 1.0;
    const Command stale = s.tick(f.stall(1.0), kArm);
    EXPECT_TRUE(stale.fault);
    EXPECT_EQ(stale.gripper, G::kNone);
    EXPECT_EQ(tick(s, f).gripper, G::kNone);  // fresh again, the trigger still down
    f.tracked = false;                        // a press on an untracked frame
    f.trigger = 0.0;
    tick(s, f);
    f.trigger = 1.0;
    EXPECT_EQ(tick(s, f).gripper, G::kNone);
    f.tracked = true;
    f.trigger = 0.0;
    tick(s, f);
    f.trigger = 1.0;
    EXPECT_EQ(tick(s, f).gripper, G::kClose);  // released and pressed on good frames
}

TEST(Gripper, AHandClosedAtStartOpensFirst)
{
    Feed f;
    Session s(Config{}, kArm, f.session, f.resets, true);
    calibrate(s, f, 0.0);
    f.trigger = 1.0;
    EXPECT_EQ(tick(s, f).gripper, Command::Gripper::kOpen);
}

// --- the speed, on the stick -------------------------------------------------------

// One flick of the stick, up (-1) or down (+1): past engage, then back to rest.
Command flick(Session &s, Feed &f, double dir)
{
    f.stick = 0.9 * dir;
    const Command c = tick(s, f);
    f.stick = 0.0;
    tick(s, f);
    return c;
}

TEST(Speed, StartsAtStartsSpeedAndStepsOneLevelPerFlick)
{
    using E = Command::Event;
    Feed f;
    Session s = start(f);
    EXPECT_DOUBLE_EQ(s.speed_mps(), 0.10);
    calibrate(s, f, 0.0);
    f.stick = 0.9;  // down
    Command c = tick(s, f);
    EXPECT_EQ(c.event, E::kSpeedChanged);
    ASSERT_TRUE(c.speed_mps.has_value());
    EXPECT_NEAR(*c.speed_mps, 0.05, 1e-12);
    for (double v : {0.9, 0.95, 0.5, 0.31}) {  // held briefly, or not back inside the release band
        f.stick = v;
        c = tick(s, f);
        EXPECT_FALSE(c.speed_mps.has_value()) << v;
    }
    f.stick = 0.0;
    tick(s, f);
    EXPECT_NEAR(*flick(s, f, -1).speed_mps, 0.10, 1e-12);  // up is faster
    EXPECT_NEAR(*flick(s, f, -1).speed_mps, 0.15, 1e-12);
}

TEST(Speed, FiveLevelsStoppingAtTheCeilingAndTheFloorWithALimitEvent)
{
    using E = Command::Event;
    Feed f;
    Session s = start(f);
    calibrate(s, f, 0.0);
    for (double want : {0.15, 0.20, 0.30}) {
        EXPECT_NEAR(*flick(s, f, -1).speed_mps, want, 1e-12);
    }
    Command c = flick(s, f, -1);
    EXPECT_EQ(c.event, E::kSpeedLimit);
    EXPECT_FALSE(c.speed_mps.has_value());
    EXPECT_NEAR(s.speed_mps(), 0.30, 1e-12);
    for (double want : {0.20, 0.15, 0.10, 0.05}) {
        EXPECT_NEAR(*flick(s, f, +1).speed_mps, want, 1e-12);
    }
    c = flick(s, f, +1);
    EXPECT_EQ(c.event, E::kSpeedLimit);
    EXPECT_NEAR(s.speed_mps(), 0.05, 1e-12);
}

TEST(Speed, HeldTheStickStepsAgainEveryRepeatAndSaysTheEndOnce)
{
    using E = Command::Event;
    Feed f;
    Session s = start(f);  // 0.10, a 0.4 s repeat at 0.01 s ticks
    calibrate(s, f, 0.0);
    f.stick = -0.9;  // up, and held
    std::vector<std::pair<int, double>> steps;
    int limits = 0;
    for (int i = 0; i < 200; ++i) {  // 2 s
        const Command c = tick(s, f);
        if (c.speed_mps) {
            steps.emplace_back(i, *c.speed_mps);
        }
        limits += c.event == E::kSpeedLimit;
    }
    ASSERT_EQ(steps.size(), 3u);  // 0.15 at once, then 0.20 and 0.30 a repeat apart
    EXPECT_EQ(steps[0].first, 0);
    EXPECT_EQ(steps[1].first, 40);
    EXPECT_EQ(steps[2].first, 80);
    EXPECT_NEAR(steps[2].second, 0.30, 1e-12);
    EXPECT_EQ(limits, 0);  // held at the top: no buzz every repeat
    f.stick = 0.0;
    tick(s, f);
    EXPECT_EQ(flick(s, f, -1).event, E::kSpeedLimit);  // a fresh push at the top says so
}

TEST(Speed, StartsOnTheLevelNearestStartsSpeed)
{
    Config cfg;
    cfg.speed_start_mps = 0.12;
    Feed f;
    Session s = start(f, cfg);
    EXPECT_DOUBLE_EQ(s.speed_mps(), 0.10);
    cfg.speed_levels_mps = {0.02, 0.04};
    Session s2 = start(f, cfg);
    EXPECT_DOUBLE_EQ(s2.speed_mps(), 0.04);
}

TEST(Speed, NothingWhileCalibratingNorFromAStickHeldThroughAFault)
{
    Feed f;
    Session s = start(f);
    f.stick = 0.9;
    EXPECT_FALSE(tick(s, f).speed_mps.has_value());
    calibrate(s, f, 0.0);  // the stick stays down throughout
    EXPECT_FALSE(tick(s, f).speed_mps.has_value());
    EXPECT_DOUBLE_EQ(s.speed_mps(), 0.10);
    f.stick = 0.0;
    tick(s, f);
    f.grip(true);
    tick(s, f);  // engaged
    f.stick = 0.9;
    s.tick(f.stall(1.0), kArm);  // stale, the stick going down
    f.grip(false);
    EXPECT_FALSE(tick(s, f).speed_mps.has_value());  // fresh again, still down
    f.stick = 0.0;
    tick(s, f);
    EXPECT_TRUE(flick(s, f, +1).speed_mps.has_value());  // a fresh flick counts
}

TEST(Speed, AFlickWhileDrivingKeepsTheArmFollowing)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.stick = 0.9;
    const Command c = tick(s, f);
    EXPECT_EQ(c.act, Command::Act::kPublish);
    EXPECT_TRUE(c.speed_mps.has_value());
    EXPECT_TRUE(c.reason.empty());  // a speed change is not a clamp
    EXPECT_EQ(s.mode(), Session::Mode::kEngaged);
}

// --- fine mode, on B ----------------------------------------------------------------

void press_b(Session &s, Feed &f, Command *c = nullptr)
{
    f.b = true;
    const Command first = tick(s, f);
    if (c) {
        *c = first;
    }
    f.b = false;
    tick(s, f);
}

TEST(FineMode, BHalvesTheScaleWithoutAJumpAndBAgainRestoresIt)
{
    using E = Command::Event;
    Feed f;
    Session s = start(f);
    engaged(s, f);
    EXPECT_FALSE(s.fine());
    Command c;
    press_b(s, f, &c);
    EXPECT_EQ(c.event, E::kFineOn);
    EXPECT_TRUE(s.fine());
    EXPECT_EQ(c.act, Command::Act::kPublish);
    const tf2::Vector3 before = c.eq.getOrigin();
    expect_near(before, kArm.getOrigin(), 1e-9);  // toggling moved nothing
    // 80 mm of hand along +X: 10 mm of arm in fine mode (a quarter), not 40.
    c = walk(s, f, f.hand + xr_from_base(0.0, tf2::Vector3(0.08, 0.0, 0.0)));
    EXPECT_NEAR(c.eq.getOrigin().x() - before.x(), 0.010, 1e-6);
    const tf2::Vector3 fine_end = c.eq.getOrigin();
    press_b(s, f, &c);
    EXPECT_EQ(c.event, E::kFineOff);
    expect_near(c.eq.getOrigin(), fine_end, 1e-9);  // and back without a jump
    c = walk(s, f, f.hand + xr_from_base(0.0, tf2::Vector3(0.08, 0.0, 0.0)));
    EXPECT_NEAR(c.eq.getOrigin().x() - fine_end.x(), 0.040, 1e-6);
}

TEST(FineMode, StartsOffEverySessionAndIgnoresAPressHeldThroughAFault)
{
    Feed f;
    Session s = start(f);
    f.b = true;
    tick(s, f);
    calibrate(s, f, 0.0);  // B held through calibration: nothing
    EXPECT_FALSE(s.fine());
    f.b = false;
    tick(s, f);
    f.grip(true);
    tick(s, f);
    f.b = true;
    s.tick(f.stall(1.0), kArm);  // stale, B going down
    f.grip(false);
    tick(s, f);
    EXPECT_FALSE(s.fine());
    f.b = false;
    tick(s, f);
    press_b(s, f);
    EXPECT_TRUE(s.fine());  // a fresh press counts
    Session next = start(f);
    EXPECT_FALSE(next.fine());
}

// --- the elbow, on the right stick's x -------------------------------------------

TEST(Swivel, TheRightStickSidewaysMapsPastTheDeadbandToARate)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    for (const auto &[x, want] : std::vector<std::pair<double, double>>{
             {0.0, 0.0}, {0.2, 0.0}, {-0.15, 0.0}, {0.6, 0.15}, {1.0, 0.3}, {-1.0, -0.3}}) {
        f.stick_x = x;
        EXPECT_NEAR(tick(s, f).swivel_rps, want, 1e-12) << x;
    }
}

TEST(Swivel, InReadyAndEngagedButNotWhileCalibrating)
{
    Feed f;
    Session s = start(f);
    f.stick_x = 1.0;
    EXPECT_EQ(tick(s, f).swivel_rps, 0.0);
    calibrate(s, f, 0.0);  // READY, the stick still over
    EXPECT_NEAR(tick(s, f).swivel_rps, 0.3, 1e-12);
    f.grip(true);
    const Command c = tick(s, f);  // ENGAGED: the hand drives, the elbow still swings
    EXPECT_EQ(c.act, Command::Act::kPublish);
    EXPECT_NEAR(c.swivel_rps, 0.3, 1e-12);
}

TEST(Swivel, NothingOnAFaultNorFromAStickHeldThroughOne)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.stick_x = 1.0;
    EXPECT_NEAR(tick(s, f).swivel_rps, 0.3, 1e-12);
    EXPECT_EQ(s.tick(f.stall(1.0), kArm).swivel_rps, 0.0);  // stale input
    f.grip(false);
    EXPECT_EQ(tick(s, f).swivel_rps, 0.0);  // fresh again, the stick still over
    f.stick_x = 0.0;
    tick(s, f);
    f.stick_x = 1.0;
    EXPECT_NEAR(tick(s, f).swivel_rps, 0.3, 1e-12);  // back at rest first, then it counts
}

TEST(Swivel, TheRightSticksTwoAxesNeverBothAct)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.stick_x = 0.8;  // mostly up: the speed's axis, not the elbow's
    f.stick = -0.9;
    Command c = tick(s, f);
    EXPECT_EQ(c.swivel_rps, 0.0);
    EXPECT_TRUE(c.speed_mps.has_value());
    f.stick_x = 0.0;
    f.stick = 0.0;
    tick(s, f);
    f.stick_x = 0.95;  // mostly sideways: the elbow's, not a speed flick
    f.stick = -0.75;
    c = tick(s, f);
    EXPECT_GT(c.swivel_rps, 0.0);
    EXPECT_FALSE(c.speed_mps.has_value());
}

TEST(Swivel, TheElbowAnswersWhileOnlyTheRightControllerIsLost)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.stick_x = 1.0;
    f.tracked = false;  // the right controller out of view: the arm holds
    Command c = tick(s, f);
    EXPECT_TRUE(c.fault);
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_NEAR(c.swivel_rps, 0.3, 1e-12);  // but the elbow still swings
    c = tick(s, f);
    EXPECT_EQ(c.act, Command::Act::kNone);
    EXPECT_NEAR(c.swivel_rps, 0.3, 1e-12);
    f.tracked = true;  // back in view, the stick held throughout: no rest needed
    EXPECT_NEAR(tick(s, f).swivel_rps, 0.3, 1e-12);
}

TEST(Swivel, ATrackingGlitchHoldsTheArmButNotTheElbow)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.stick_x = -1.0;
    f.hand = f.hand + tf2::Vector3(0.5, 0.0, 0.0);  // half a metre in one frame
    const Command c = tick(s, f);
    EXPECT_TRUE(c.fault);
    EXPECT_NE(c.reason.find("jumped"), std::string::npos);
    EXPECT_NEAR(c.swivel_rps, -0.3, 1e-12);
}

TEST(Swivel, AHiddenSessionStopsTheElbowToo)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.stick_x = 1.0;
    f.visible = false;  // a system menu: the frame itself is not to be trusted
    EXPECT_EQ(tick(s, f).swivel_rps, 0.0);
    f.visible = true;
    EXPECT_EQ(tick(s, f).swivel_rps, 0.0);  // and the stick must rest first
    f.stick_x = 0.0;
    tick(s, f);
    f.stick_x = 1.0;
    EXPECT_NEAR(tick(s, f).swivel_rps, 0.3, 1e-12);
}

// --- the left stick: height and twist, grip held or not ------------------------------

TEST(Nudge, WithTheGripReleasedTheLeftStickMovesTheHeldPoseItself)
{
    Feed f;
    Session s = start(f);
    calibrate(s, f, 0.0);  // READY: the grip released
    f.left_y = -1.0;       // pushed away: up
    tf2::Vector3 p = kArm.getOrigin();
    for (int i = 0; i < 50; ++i) {  // 0.5 s at 0.02 m/s
        const Command c = tick(s, f);
        ASSERT_EQ(c.act, Command::Act::kPublish) << i;
        p = c.eq.getOrigin();
    }
    EXPECT_NEAR(p.z() - kArm.getOrigin().z(), 0.010, 1e-9);
    EXPECT_NEAR(p.x(), kArm.getOrigin().x(), 1e-9);
    // At rest: held where the arm is (here it never moved), then nothing more.
    const tf2::Transform risen(kArm.getRotation(), kArm.getOrigin() + tf2::Vector3(0, 0, 0.004));
    f.left_y = 0.0;
    const Command c = tick(s, f, risen);
    EXPECT_EQ(c.act, Command::Act::kHold);
    expect_near(c.eq.getOrigin(), risen.getOrigin(), 1e-9);
    EXPECT_EQ(tick(s, f, risen).act, Command::Act::kNone);
}

TEST(Nudge, AtRestTheTargetComesBackToTheArmNoOvershoot)
{
    // On the arm the target ran ahead of a friction-held arm while the stick
    // was over, and the arm carried on after the release.
    Feed f;
    Session s = start(f);
    calibrate(s, f, 0.0);
    f.left_y = -1.0;
    for (int i = 0; i < 100; ++i) {  // 1 s, 20 mm of target
        tick(s, f);
    }
    // The arm got 12 mm up and a little sideways (friction).
    const tf2::Transform arm(kArm.getRotation(),
                             kArm.getOrigin() + tf2::Vector3(0.001, 0.0, 0.012));
    f.left_y = 0.0;
    const Command c = tick(s, f, arm);
    EXPECT_EQ(c.act, Command::Act::kHold);
    expect_near(c.eq.getOrigin(), arm.getOrigin(), 1e-9);
    EXPECT_NEAR(between(c.eq.getRotation(), kArm.getRotation()), 0.0, 1e-9);  // no twist: kept
}

TEST(Nudge, AtRestTheTwistComesBackToTheWristsTiltStays)
{
    Feed f;
    Session s = start(f);
    calibrate(s, f, 0.0);
    f.left_x = 1.0;
    for (int i = 0; i < 50; ++i) {  // 0.5 s at 0.3 rad/s: 0.15 rad of target
        tick(s, f);
    }
    // The wrist turned 0.1 rad about the tool's z, and sags 0.02 rad in tilt.
    const tf2::Quaternion wrist = kArm.getRotation() * tf2::Quaternion(tf2::Vector3(0, 0, 1), 0.1) *
                                  tf2::Quaternion(tf2::Vector3(1, 0, 0), 0.02);
    f.left_x = 0.0;
    const Command c = tick(s, f, tf2::Transform(wrist, kArm.getOrigin()));
    EXPECT_EQ(c.act, Command::Act::kHold);
    const tf2::Quaternion d = kArm.getRotation().inverse() * c.eq.getRotation();
    EXPECT_NEAR(d.getAngle(), 0.1, 1e-3);               // the wrist's twist
    EXPECT_NEAR(std::abs(d.getAxis().z()), 1.0, 1e-6);  // and only a twist: the tilt kept
}

TEST(Nudge, UpAndDownTravelAlongTheToolsZNotTheBases)
{
    // A tool tilted 30 deg about the base x: up on the stick backs it off
    // along its own axis, so it moves sideways as well as up.
    const tf2::Quaternion tilted =
        tf2::Quaternion(tf2::Vector3(1.0, 0.0, 0.0), 30 * kDeg) * kArm.getRotation();
    const tf2::Transform arm(tilted, kArm.getOrigin());
    Feed f;
    Session s(Config{}, arm, f.session, f.resets);
    calibrate(s, f, 0.0, arm);
    f.left_y = -1.0;  // pushed away: back from the fingertips
    Command c;
    for (int i = 0; i < 50; ++i) {  // 0.5 s at 0.02 m/s
        c = tick(s, f, arm);
        ASSERT_EQ(c.act, Command::Act::kPublish) << i;
    }
    const tf2::Vector3 moved = c.eq.getOrigin() - arm.getOrigin();
    const tf2::Vector3 tool_z = tf2::quatRotate(tilted, tf2::Vector3(0, 0, 1));
    expect_near(moved, tool_z * -0.010, 1e-9);
    EXPECT_GT(std::abs(moved.y()), 0.004);  // not straight up
}

TEST(Nudge, WithTheLeftGripHeldUpAndDownTravelAlongTheBasesZ)
{
    // The same tilted tool: with the left grip held, up on the stick is
    // straight up in the base, not along the tool.
    const tf2::Quaternion tilted =
        tf2::Quaternion(tf2::Vector3(1.0, 0.0, 0.0), 30 * kDeg) * kArm.getRotation();
    const tf2::Transform arm(tilted, kArm.getOrigin());
    Feed f;
    Session s(Config{}, arm, f.session, f.resets);
    calibrate(s, f, 0.0, arm);
    f.left_grip = 1.0;
    f.left_y = -1.0;  // pushed away: up
    Command c;
    for (int i = 0; i < 50; ++i) {  // 0.5 s at 0.02 m/s
        c = tick(s, f, arm);
        ASSERT_EQ(c.act, Command::Act::kPublish) << i;
        EXPECT_DOUBLE_EQ(c.gripper_jog, 0.0) << i;
    }
    expect_near(c.eq.getOrigin() - arm.getOrigin(), tf2::Vector3(0.0, 0.0, 0.010), 1e-9);
    expect_near(tf2::quatRotate(c.eq.getRotation(), tf2::Vector3(0, 0, 1)),
                tf2::quatRotate(tilted, tf2::Vector3(0, 0, 1)), 1e-9);  // not turned
    f.left_y = 0.0;
    for (int i = 0; i < 100; ++i) {
        tick(s, f, tf2::Transform(tilted, c.eq.getOrigin()));  // the arm got there
    }
    f.left_y = 1.0;  // pulled back: down
    for (int i = 0; i < 50; ++i) {
        c = tick(s, f, tf2::Transform(tilted, c.eq.getOrigin()));
    }
    EXPECT_NEAR(c.eq.getOrigin().z() - arm.getOrigin().z(), 0.0, 1e-6);
    EXPECT_NEAR(c.eq.getOrigin().y() - arm.getOrigin().y(), 0.0, 1e-9);
}

TEST(Nudge, WhileDrivingTheGripHeldNudgeMovesTheAnchorUpTheBasesZ)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.left_grip = 1.0;
    f.left_y = -1.0;
    Command c;
    for (int i = 0; i < 50; ++i) {
        c = tick(s, f);
    }
    EXPECT_NEAR(c.eq.getOrigin().z() - kArm.getOrigin().z(), 0.010, 1e-6);
    EXPECT_NEAR(c.eq.getOrigin().x() - kArm.getOrigin().x(), 0.0, 1e-9);
}

TEST(Nudge, TheTwistTurnsTheToolAboutItsOwnZ)
{
    Feed f;
    Session s = start(f);
    calibrate(s, f, 0.0);
    f.left_x = 1.0;
    Command c;
    for (int i = 0; i < 20; ++i) {  // 0.2 s at 0.3 rad/s = 0.06 rad
        c = tick(s, f);
    }
    const tf2::Quaternion d = kArm.getRotation().inverse() * c.eq.getRotation();
    EXPECT_NEAR(d.getAngle(), 0.06, 1e-9);
    EXPECT_NEAR(std::abs(d.getAxis().z()), 1.0, 1e-9);  // about the tool's z
    expect_near(c.eq.getOrigin(), kArm.getOrigin(), 1e-9);
}

TEST(Nudge, WhileDrivingItAddsToTheHandsMotion)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.left_y = 1.0;  // pulled back: down
    Command c;
    for (int i = 0; i < 50; ++i) {
        c = tick(s, f);
    }
    EXPECT_NEAR(c.eq.getOrigin().z() - kArm.getOrigin().z(), -0.010, 1e-9);
    f.left_y = 0.0;
    c = walk(s, f, f.hand + xr_from_base(0.0, tf2::Vector3(0.08, 0.0, 0.0)));
    EXPECT_NEAR(c.eq.getOrigin().x() - kArm.getOrigin().x(), 0.040, 1e-6);  // the hand still drives
    EXPECT_NEAR(c.eq.getOrigin().z() - kArm.getOrigin().z(), -0.010, 1e-6);  // and the nudge stays
}

TEST(Nudge, NotWhileCalibratingNorAfterAStaleFrameUntilTheStickRests)
{
    Feed f;
    Session s = start(f);
    f.left_y = -1.0;
    EXPECT_EQ(tick(s, f).act, Command::Act::kNone);  // calibrating: nothing moves
    f.left_y = 0.0;  // at rest through the calibration: no nudge before the stall
    calibrate(s, f, 0.0);
    f.left_y = -1.0;
    s.tick(f.stall(1.0), kArm);
    EXPECT_EQ(tick(s, f).act, Command::Act::kNone);  // fresh again, the stick still over
    f.left_y = 0.0;
    tick(s, f);
    f.left_y = -1.0;
    EXPECT_EQ(tick(s, f).act, Command::Act::kPublish);
}

TEST(Jog, TheLeftGripTurnsTheTwistIntoTheHandsJog)
{
    Feed f;
    Session s = start(f);
    calibrate(s, f, 0.0);
    f.left_grip = 1.0;
    f.left_x = 1.0;  // right: open
    Command c = tick(s, f);
    EXPECT_DOUBLE_EQ(c.gripper_jog, 1.0);
    EXPECT_EQ(c.act, Command::Act::kNone);  // the tool does not twist
    f.left_x = -1.0;                        // left: close
    EXPECT_DOUBLE_EQ(tick(s, f).gripper_jog, -1.0);
    f.left_x = 0.6;  // part way: in proportion past the deadband
    EXPECT_NEAR(tick(s, f).gripper_jog, (0.6 - 0.2) / 0.8, 1e-9);
    f.left_x = 0.0;  // back: still
    EXPECT_DOUBLE_EQ(tick(s, f).gripper_jog, 0.0);
    f.left_x = -0.9;  // mostly up: the height, not the Hand
    f.left_y = -1.0;
    c = tick(s, f);
    EXPECT_DOUBLE_EQ(c.gripper_jog, 0.0);
    EXPECT_EQ(c.act, Command::Act::kPublish);
    f.left_y = 0.0;
    f.left_grip = 0.0;  // the grip let go: x twists again
    f.left_x = 1.0;
    c = tick(s, f);
    EXPECT_DOUBLE_EQ(c.gripper_jog, 0.0);
    EXPECT_EQ(c.act, Command::Act::kPublish);
}

TEST(Jog, WhileDrivingTooAndATriggerPressWins)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    f.left_grip = 1.0;
    f.left_x = -1.0;
    EXPECT_DOUBLE_EQ(tick(s, f).gripper_jog, -1.0);
    f.trigger = 1.0;  // jogged: the next press grasps
    Command c = tick(s, f);
    EXPECT_EQ(c.gripper, Command::Gripper::kClose);
    EXPECT_DOUBLE_EQ(c.gripper_jog, 0.0);
}

TEST(Jog, NotWhileCalibratingNorAfterAStaleFrameUntilTheStickRests)
{
    Feed f;
    Session s = start(f);
    f.left_grip = 1.0;
    f.left_x = 1.0;
    EXPECT_DOUBLE_EQ(tick(s, f).gripper_jog, 0.0);  // calibrating
    calibrate(s, f, 0.0);
    f.left_grip = 1.0;
    f.left_x = 1.0;
    EXPECT_DOUBLE_EQ(tick(s, f).gripper_jog, 1.0);
    EXPECT_DOUBLE_EQ(s.tick(f.stall(1.0), kArm).gripper_jog, 0.0);  // stale: the fingers stop
    EXPECT_DOUBLE_EQ(tick(s, f).gripper_jog, 0.0);                  // fresh, the stick still over
    f.left_x = 0.0;
    tick(s, f);
    f.left_x = 1.0;
    EXPECT_DOUBLE_EQ(tick(s, f).gripper_jog, 1.0);
}

TEST(Jog, TheRightControllerLostStillLetsTheLeftJog)
{
    Feed f;
    Session s = start(f);
    calibrate(s, f, 0.0);
    f.tracked = false;
    f.left_grip = 1.0;
    f.left_x = 1.0;
    const Command c = tick(s, f);
    EXPECT_TRUE(c.fault);
    EXPECT_DOUBLE_EQ(c.gripper_jog, 1.0);
    EXPECT_NE(c.event, Command::Event::kFault);  // not driving: no buzz for the right hand
}

TEST(Jog, ALostRightHandBuzzesWhileDrivingAndCalibrating)
{
    Feed f;
    Session s = start(f);
    f.tracked = false;
    EXPECT_EQ(tick(s, f).event, Command::Event::kFault);  // calibrating
    Feed g;
    Session t = start(g);
    engaged(t, g);
    g.tracked = false;
    EXPECT_EQ(tick(t, g).event, Command::Event::kFault);  // driving
}

TEST(Nudge, StaysInTheBox)
{
    Config cfg;
    cfg.box_z_max = kArm.getOrigin().z() + 0.003;
    Feed f;
    Session s = start(f, cfg);
    calibrate(s, f, 0.0);
    f.left_y = -1.0;
    Command c;
    for (int i = 0; i < 100; ++i) {
        c = tick(s, f);
    }
    EXPECT_NEAR(c.eq.getOrigin().z(), cfg.box_z_max, 1e-9);
    EXPECT_FALSE(c.reason.empty());  // cut, and said so
}

// --- X held: rotation only; Y: EPISODE ----------------------------------------------

// Holds A down for `ticks` ticks (10 ms each by default).
Command hold_a(Session &s, Feed &f, int ticks)
{
    f.a = true;
    Command c;
    for (int i = 0; i < ticks; ++i) {
        c = tick(s, f);
    }
    return c;
}

TEST(TranslationLock, AHeldTheHandOnlyTurnsTheToolAboutTheTcp)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    hold_a(s, f, 39);  // under 0.4 s: nothing yet
    EXPECT_FALSE(s.position_locked());
    Command c = tick(s, f);  // the 40th tick: 0.4 s
    EXPECT_EQ(c.event, Command::Event::kTranslationLocked);
    EXPECT_TRUE(s.position_locked());
    const tf2::Vector3 held = c.eq.getOrigin();
    c = walk(s, f, f.hand + xr_from_base(0.0, tf2::Vector3(0.08, 0.05, 0.04)));
    expect_near(c.eq.getOrigin(), held, 1e-9);  // the hand moved, the tool did not
    f.q = tf2::Quaternion(tf2::Vector3(0.0, 1.0, 0.0), 0.2) * f.q;  // the hand turns
    c = tick(s, f);
    EXPECT_GT(kArm.getRotation().angleShortestPath(c.eq.getRotation()), 0.1);
    expect_near(c.eq.getOrigin(), held, 1e-9);  // pivot 0: about the TCP
    f.a = false;  // let go: translation again, from here, and no rotation-lock toggle
    c = tick(s, f);
    EXPECT_EQ(c.event, Command::Event::kTranslationUnlocked);
    expect_near(c.eq.getOrigin(), held, 1e-9);
    EXPECT_FALSE(s.position_locked());
    EXPECT_FALSE(s.rotation_locked());
}

TEST(TranslationLock, ThePivotStaysPutWhileTheToolTurns)
{
    Config cfg;
    cfg.pivot_m = 0.10;  // 100 mm along the tool's z, past the fingertips
    Feed f;
    Session s = start(f, cfg);
    engaged(s, f);
    const tf2::Vector3 pivot =
        kArm.getOrigin() + tf2::quatRotate(kArm.getRotation(), tf2::Vector3(0, 0, 0.10));
    hold_a(s, f, 45);
    // The hand turns in steps; the arm follows each target, so the leads allow it.
    tf2::Transform arm = kArm;
    Command c;
    for (int i = 0; i < 10; ++i) {
        f.q = tf2::Quaternion(tf2::Vector3(1.0, 0.0, 0.0), 0.02) * f.q;
        c = tick(s, f, arm);
        arm = c.eq;
    }
    EXPECT_GT(kArm.getRotation().angleShortestPath(c.eq.getRotation()), 0.15);
    const tf2::Vector3 now_pivot =
        c.eq.getOrigin() + tf2::quatRotate(c.eq.getRotation(), tf2::Vector3(0, 0, 0.10));
    expect_near(now_pivot, pivot, 1e-6);                              // the pivot did not move
    EXPECT_GT((c.eq.getOrigin() - kArm.getOrigin()).length(), 0.01);  // the TCP did
}

TEST(TranslationLock, AWristBehindTheHandIsCutSteadilyNotEveryOtherTick)
{
    // The arm lagged on 2026-12-03: with the lead cap applied twice the cut
    // sat on its own boundary and CLAMP flipped on and off every tick.
    Feed f;
    Session s = start(f);
    engaged(s, f);
    hold_a(s, f, 45);
    ASSERT_TRUE(s.position_locked());
    for (int i = 0; i < 10; ++i) {  // 30 deg, at a hand's pace; the wrist stays
        f.q = tf2::Quaternion(tf2::Vector3(0.0, 1.0, 0.0), 3 * kDeg) * f.q;
        tick(s, f);
    }
    for (int i = 0; i < 30; ++i) {
        const Command c = tick(s, f);  // the arm never moves: always 30 deg behind
        ASSERT_EQ(c.act, Command::Act::kPublish) << i;
        ASSERT_NE(c.reason.find("turn"), std::string::npos) << i << ": '" << c.reason << "'";
        expect_near(c.eq.getOrigin(), kArm.getOrigin(), 1e-9);  // pivot 0: the TCP stays
        ASSERT_NEAR(between(c.eq.getRotation(), kArm.getRotation()), Config{}.max_lead_rad, 1e-6)
            << i;
    }
}

// The pivot point while A is held: pivot_m along the tool's z from the TCP.
tf2::Vector3 pivot_of(const tf2::Transform &eq, double pivot_m)
{
    return eq.getOrigin() + tf2::quatRotate(eq.getRotation(), tf2::Vector3(0, 0, pivot_m));
}

TEST(TranslationLock, AWristLaggingTheCapNeverWalksThePivot)
{
    // On the arm, 2026-12-03: pivot 30 mm, the wrist behind the hand, and
    // the target ran 400 mm off to the box. The pivot must not move at all.
    Config cfg;
    cfg.pivot_m = 0.03;
    Feed f;
    Session s = start(f, cfg);
    engaged(s, f);
    hold_a(s, f, 45);
    ASSERT_TRUE(s.position_locked());
    const tf2::Vector3 pivot = pivot_of(kArm, 0.03);
    for (int i = 0; i < 10; ++i) {  // 30 deg, at a hand's pace
        f.q = tf2::Quaternion(tf2::Vector3(1.0, 0.0, 0.0), 3 * kDeg) * f.q;
        tick(s, f);
    }
    // About the XR x: a tilt (about the vertical would only twist the tool
    // about the axis the pivot sits on).
    for (int i = 0; i < 300; ++i) {  // 3 s with the wrist stuck where it was
        const Command c = tick(s, f);
        ASSERT_EQ(c.act, Command::Act::kPublish) << i;
        ASSERT_LT((pivot_of(c.eq, 0.03) - pivot).length(), 1e-9) << i;
        ASSERT_LT((c.eq.getOrigin() - kArm.getOrigin()).length(), 2 * 0.03 + 1e-9) << i;
    }
}

TEST(TranslationLock, TheTiltBoxNeverWalksThePivotEither)
{
    Config cfg;
    cfg.pivot_m = 0.05;
    cfg.max_tilt_rad = 10 * kDeg;
    Feed f;
    Session s = start(f, cfg);
    engaged(s, f);
    hold_a(s, f, 45);
    const tf2::Vector3 pivot = pivot_of(kArm, 0.05);
    tf2::Transform arm = kArm;
    for (int i = 0; i < 200; ++i) {  // into the box and on, the arm following
        if (i < 15) {
            f.q = tf2::Quaternion(tf2::Vector3(1.0, 0.0, 0.0), 2 * kDeg) * f.q;
        }
        const Command c = tick(s, f, arm);
        ASSERT_EQ(c.act, Command::Act::kPublish) << i;
        ASSERT_LT((pivot_of(c.eq, 0.05) - pivot).length(), 1e-9) << i;
        arm = c.eq;
    }
}

TEST(TranslationLock, ANewPivotCountsFromTheNextGrabNeverMidDrive)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    s.set_pivot(0.2);
    tick(s, f);
    EXPECT_DOUBLE_EQ(s.pivot_m(), 0.0);  // engaged: not yet
    f.grip(false);
    tick(s, f);
    tick(s, f);
    EXPECT_DOUBLE_EQ(s.pivot_m(), 0.2);  // released: now
}

TEST(TranslationLock, AFaultLetsGoOfIt)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    hold_a(s, f, 45);
    ASSERT_TRUE(s.position_locked());
    s.tick(f.stall(1.0), kArm);
    EXPECT_FALSE(s.position_locked());
}

TEST(Episode, YAsksOncePerPressAndNotFromAPressHeldThroughAFault)
{
    Feed f;
    Session s = start(f);
    calibrate(s, f, 0.0);
    f.y = true;
    EXPECT_TRUE(tick(s, f).episode_toggle);
    EXPECT_FALSE(tick(s, f).episode_toggle);  // held: once
    f.y = false;
    tick(s, f);
    f.grip(true);
    tick(s, f);
    f.y = true;
    s.tick(f.stall(1.0), kArm);  // stale, Y going down
    f.grip(false);
    EXPECT_FALSE(tick(s, f).episode_toggle);
    f.y = false;
    tick(s, f);
    f.y = true;
    EXPECT_TRUE(tick(s, f).episode_toggle);  // a fresh press counts
}

// --- the push cap -------------------------------------------------------------------

namespace {

// The commission gains: soft across the tool, stiffer along its z.
const tf2::Vector3 kCommissionK(300.0, 300.0, 800.0);

double spring_n(const tf2::Transform &eq, const tf2::Vector3 &arm, const tf2::Vector3 &k)
{
    const tf2::Vector3 local = tf2::quatRotate(eq.getRotation().inverse(), eq.getOrigin() - arm);
    return tf2::Vector3(k.x() * local.x(), k.y() * local.y(), k.z() * local.z()).length();
}

Force cap15(bool fine_only = false)
{
    Force f;
    f.k_pos_tool = kCommissionK;
    f.max_push_n = 15.0;
    f.push_fine_only = fine_only;
    return f;
}

}  // namespace

TEST(PushCap, CutsAlongTheLineToTheSpringForceOnTheToolAxes)
{
    const tf2::Vector3 arm(0.4, 0.0, 0.3);
    const tf2::Quaternion down(1.0, 0.0, 0.0, 0.0);  // tool z = base -z
    std::string why;
    // 40 mm down = 40 mm along the tool's z at 800 N/m: 32 N, cut to 15 N.
    const tf2::Vector3 out = teleop_law::push_target(arm + tf2::Vector3(0, 0, -0.04), arm, down,
                                                     kCommissionK, 15.0, &why);
    expect_near(out, arm + tf2::Vector3(0, 0, -15.0 / 800.0));
    EXPECT_EQ(why, "push 32 N cut to 15 N");
    // Sideways the same 40 mm is 12 N at 300 N/m: untouched.
    const tf2::Vector3 side = arm + tf2::Vector3(0.04, 0, 0);
    expect_near(teleop_law::push_target(side, arm, down, kCommissionK, 15.0, &why), side);
    EXPECT_TRUE(why.empty());
    // Diagonal: the direction is kept, and the force lands on the cap.
    const tf2::Vector3 diag = arm + tf2::Vector3(0.05, 0.0, -0.05);
    const tf2::Vector3 cut = teleop_law::push_target(diag, arm, down, kCommissionK, 15.0, &why);
    EXPECT_NEAR((cut - arm).normalized().dot((diag - arm).normalized()), 1.0, 1e-12);
    EXPECT_NEAR(spring_n(tf2::Transform(down, cut), arm, kCommissionK), 15.0, 1e-9);
    // NaN is passed on for the caller's finite check, never turned into a number.
    const tf2::Vector3 nan(NAN, 0.0, 0.0);
    EXPECT_TRUE(std::isnan(teleop_law::push_target(nan, arm, down, kCommissionK, 15.0, &why).x()));
}

TEST(PushCap, PressingIntoSomethingStaysAtTheCapHoweverFarTheHandGoes)
{
    using E = Command::Event;
    Feed f;
    Session s = start(f);
    s.set_force(cap15());
    engaged(s, f);
    // The arm is blocked at kArm (a table); the hand goes 0.5 m down.
    bool saw_clamp = false;
    const tf2::Vector3 from = f.hand;
    Command c;
    for (int i = 1; i <= 25; ++i) {
        f.hand = from + xr_from_base(0, {0, 0, -0.02 * i});
        c = tick(s, f);
        saw_clamp = saw_clamp || c.event == E::kClampOn;
        ASSERT_EQ(c.act, Command::Act::kPublish);
        ASSERT_LE(spring_n(c.eq, kArm.getOrigin(), kCommissionK), 15.0 + 1e-9) << i;
    }
    EXPECT_NEAR(spring_n(c.eq, kArm.getOrigin(), kCommissionK), 15.0, 1e-9);
    EXPECT_NEAR(kArm.getOrigin().z() - c.eq.getOrigin().z(), 15.0 / 800.0, 1e-9);
    EXPECT_NE(c.reason.find("push"), std::string::npos) << c.reason;
    EXPECT_TRUE(saw_clamp);
}

TEST(PushCap, TheCutStaysInTheMappingAsTheLeadCutDoes)
{
    Feed f;
    Session s = start(f);
    s.set_force(cap15());
    engaged(s, f);
    // 200 mm of hand along +X: 100 mm of target, cut to 50 mm (15 N at 300 N/m).
    const Command c = walk(s, f, kHand + xr_from_base(0, {0.2, 0, 0}));
    EXPECT_NEAR(c.eq.getOrigin().x() - kArm.getOrigin().x(), 0.05, 1e-9);
    // In free space the arm follows; once it is nearly there the target is
    // where the hand says, not 50 mm short of it.
    const tf2::Transform caught(kArm.getRotation(), kArm.getOrigin() + tf2::Vector3(0.09, 0, 0));
    expect_near(tick(s, f, caught).eq.getOrigin(), kArm.getOrigin() + tf2::Vector3(0.1, 0, 0));
}

TEST(PushCap, OffLeavesOnlyTheLeadCap)
{
    Feed f;
    Session s = start(f);
    Force off = cap15();
    off.max_push_n = 0.0;
    s.set_force(off);
    engaged(s, f);
    const Command c = walk(s, f, kHand + xr_from_base(0, {0, 0, -0.5}));
    EXPECT_NEAR((c.eq.getOrigin() - kArm.getOrigin()).length(), 0.060, 1e-9);
    EXPECT_FALSE(s.push_capped());
}

TEST(PushCap, FineOnlyCapsInFineModeAndWithAHeldOnly)
{
    Feed f;
    Session s = start(f);
    s.set_force(cap15(true));
    engaged(s, f);
    EXPECT_FALSE(s.push_capped());
    Command c = walk(s, f, kHand + xr_from_base(0, {0, 0, -0.5}));
    EXPECT_NEAR((c.eq.getOrigin() - kArm.getOrigin()).length(), 0.060, 1e-9);  // the lead cap only
    press_b(s, f, &c);
    EXPECT_TRUE(s.push_capped());
    c = walk(s, f, f.hand + xr_from_base(0, {0, 0, -0.5}));
    EXPECT_NEAR(spring_n(c.eq, kArm.getOrigin(), kCommissionK), 15.0, 1e-9);
    press_b(s, f);
    EXPECT_FALSE(s.push_capped());
    hold_a(s, f, 45);
    ASSERT_TRUE(s.position_locked());
    EXPECT_TRUE(s.push_capped());
}

TEST(PushCap, TheStiffnessInForceSetsTheDistance)
{
    // A held raises k_pos to 1500 N/m: the same 15 N is 10 mm.
    Feed f;
    Session s = start(f);
    Force stiff = cap15();
    stiff.k_pos_tool = tf2::Vector3(1500.0, 1500.0, 1500.0);
    s.set_force(stiff);
    engaged(s, f);
    const Command c = walk(s, f, kHand + xr_from_base(0, {0.2, 0, 0}));
    EXPECT_NEAR(c.eq.getOrigin().x() - kArm.getOrigin().x(), 0.01, 1e-9);
}

// --- the force guard ----------------------------------------------------------------

namespace {

Force guard25(const tf2::Vector3 &contact)
{
    Force f = cap15();
    f.stop_n = 25.0;
    f.contact_n = contact;
    return f;
}

}  // namespace

TEST(ForceGuard, OverTheStopWhileDrivingHoldsDropsTheClutchAndBuzzes)
{
    using E = Command::Event;
    Feed f;
    Session s = start(f);
    s.set_force(guard25({0, 0, 0}));
    engaged(s, f);
    walk(s, f, kHand + xr_from_base(0, {0.02, 0, 0}));
    // Something hits the arm: 30 N.
    const tf2::Transform hit(kArm.getRotation(), kArm.getOrigin() + tf2::Vector3(0.005, 0, 0));
    s.set_force(guard25({30.0, 0, 0}));
    const Command c = tick(s, f, hit);
    EXPECT_EQ(c.act, Command::Act::kHold);
    expect_near(c.eq.getOrigin(), hit.getOrigin());
    EXPECT_TRUE(c.fault);
    EXPECT_EQ(c.event, E::kFault);
    EXPECT_EQ(c.reason, "pushing 30 N, over the 25 N stop - release the grip");
    EXPECT_EQ(s.mode(), Session::Mode::kReady);
    // The grip still held: nothing moves, however the hand goes.
    s.set_force(guard25({0, 0, 0}));
    bool all_none = true;
    walk(s, f, f.hand + xr_from_base(0, {0.1, 0, 0}), hit, &all_none);
    EXPECT_TRUE(all_none);
    // Released and pressed again, the force gone: it drives again, from the hold.
    f.grip(false);
    tick(s, f, hit);
    f.grip(true);
    const Command again = tick(s, f, hit);
    EXPECT_EQ(again.act, Command::Act::kPublish);
    EXPECT_EQ(s.mode(), Session::Mode::kEngaged);
    expect_near(again.eq.getOrigin(), hit.getOrigin());
}

TEST(ForceGuard, UnderTheStopOrOffNothingHappens)
{
    Feed f;
    Session s = start(f);
    s.set_force(guard25({0, 24.0, 0}));
    engaged(s, f);
    Command c = walk(s, f, kHand + xr_from_base(0, {0.02, 0, 0}));
    EXPECT_EQ(c.act, Command::Act::kPublish);
    EXPECT_FALSE(c.fault);
    Force off = guard25({0, 0, 60.0});
    off.stop_n = 0.0;
    s.set_force(off);
    c = walk(s, f, f.hand + xr_from_base(0, {0.02, 0, 0}));
    EXPECT_EQ(c.act, Command::Act::kPublish);
    EXPECT_FALSE(c.fault);
    EXPECT_EQ(s.mode(), Session::Mode::kEngaged);
}

TEST(ForceGuard, AnUnknownForceTripsItWhenOn)
{
    Feed f;
    Session s = start(f);
    engaged(s, f);
    s.set_force(guard25({NAN, 0, 0}));
    const Command c = tick(s, f);
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_TRUE(c.fault);
    EXPECT_NE(c.reason.find("unknown"), std::string::npos) << c.reason;
}

TEST(ForceGuard, APressWhilePushingDoesNotEngage)
{
    Feed f;
    Session s = start(f);
    calibrate(s, f, 0.0);
    s.set_force(guard25({0, 0, 40.0}));
    f.grip(true);
    const Command c = tick(s, f);
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_TRUE(c.fault);
    EXPECT_EQ(s.mode(), Session::Mode::kReady);
}

TEST(ForceGuard, ReadyAndStillAPushOnTheHeldArmIsNotAFault)
{
    // 2026-12-03 13:13: hands pushed the held arm at 20-31 N. Nothing was
    // being driven, so nothing to stop.
    Feed f;
    Session s = start(f);
    calibrate(s, f, 0.0);
    s.set_force(guard25({31.0, 0, 0}));
    const Command c = tick(s, f);
    EXPECT_EQ(c.act, Command::Act::kNone);
    EXPECT_FALSE(c.fault);
}

TEST(ForceGuard, ANudgeIntoSomethingHoldsAndWaitsForTheStickAtRest)
{
    Feed f;
    Session s = start(f);
    calibrate(s, f, 0.0);
    f.left_y = 1.0;  // pulled back: toward the fingertips, down into the table
    ASSERT_EQ(tick(s, f).act, Command::Act::kPublish);
    s.set_force(guard25({0, 0, -30.0}));
    Command c = tick(s, f);
    EXPECT_EQ(c.act, Command::Act::kHold);
    EXPECT_TRUE(c.fault);
    s.set_force(guard25({0, 0, 0}));
    for (int i = 0; i < 5; ++i) {
        c = tick(s, f);
        EXPECT_NE(c.act, Command::Act::kPublish) << i;  // the stick still pulled
    }
    f.left_y = 0.0;
    tick(s, f);
    f.left_y = 1.0;
    EXPECT_EQ(tick(s, f).act, Command::Act::kPublish);
}
