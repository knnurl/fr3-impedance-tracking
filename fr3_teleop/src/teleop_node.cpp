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

// Quest 2 teleoperation on the Cartesian-impedance backend.
//
// Streams the impedance controller's equilibrium at teleop_period_s from the
// right controller's grip position, through the calibration, clutch,
// heartbeat and clamps in teleop_law.hpp; this file is only their plumbing.
// It is built the way tracking_node is, because the same properties are
// load-bearing:
//
//   * THE OPERATOR. The node comes up idle and publishes NOTHING until
//     ~/start_teleop, which only the panel calls. Every hold publishes the
//     measured position once, because a silent publisher lets the controller
//     keep slewing to the last target.
//   * THREADING. ~/start_teleop blocks on the controller manager and the
//     controller's parameter service, so the node is spun by a
//     MultiThreadedExecutor and STOP has its own callback group: a STOP is
//     never queued behind a START.
//   * THE GAINS. START snapshots the operator's gains and slew, changes only
//     the slew (and damping when it caps it), and STOP restores the whole
//     snapshot, including on Ctrl-C, as TRACK does. So a gain change made
//     during TELEOP is undone at STOP, and the joint-limit veto keeps the
//     stiffness read at START: the panel locks the gains while TELEOP runs.
//     START refuses gains so soft that friction would stall the arm.
//   * ONE WRITER. START refuses while TRACK or a grip sequence runs, and a
//     session that finds one running stops at once (see yield_to).
//   * THE HAND. The law decides open or close from the trigger; this node
//     sends the franka_gripper action without waiting for it, one goal at a
//     time (a new press cancels the goal in flight). STOP, a buzz stop, the
//     controller leaving ACTIVE and a yield cancel a goal in flight, which
//     stops the fingers where they are: nothing here ever opens the Hand
//     except a press asking it to.
//
// Subscriptions only store the latest message and its arrival; all work
// happens in the timer - except the buzz meter, which must see every 1 kHz
// robot state.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <future>
#include <map>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/exceptions.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <franka_msgs/action/grasp.hpp>
#include <franka_msgs/action/move.hpp>
#include <franka_msgs/msg/franka_robot_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <lifecycle_msgs/msg/transition_event.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "fr3_teleop/msg/teleop_feedback.hpp"
#include "fr3_teleop/msg/xr_input.hpp"
#include "fr3_teleop/teleop_law.hpp"
#include "fr3_tracking/tracking_law.hpp"

using namespace std::chrono_literals;
using controller_manager_msgs::srv::ListControllers;
using diagnostic_msgs::msg::DiagnosticStatus;
using fr3_teleop::msg::TeleopFeedback;
using fr3_teleop::msg::XrInput;
using franka_msgs::action::Grasp;
using franka_msgs::action::Move;
using std_srvs::srv::Trigger;
using teleop_law::Command;
using teleop_law::Session;

struct Params
{
    std::string base_frame;
    std::string impedance_controller;
    std::string equilibrium_topic;
    std::string input_topic;
    std::string state_topic;
    double period_s{0.01};
    double input_timeout_s{0.25};
    double state_timeout_s{0.1};
    double scale{0.5};
    double max_lead_m{0.060};
    double max_hand_speed_mps{3.0};
    double hand_step_slack_m{0.02};
    double squeeze_engage{0.6};
    double squeeze_release{0.3};
    double lateness_window_s{60.0};
    double z_floor_m{0.10};
    std::vector<double> box_x_m, box_y_m;  // START re-reads them
    double box_z_max_m{0.80};
    std::vector<double> joint_lower, joint_upper;
    double joint_margin_rad{0.14};
    double buzz_stop_nm{3.5};
    double settle_s{1.0};
    double profile_timeout_s{2.0};
    double slew_mps{0.10};
    double slew_rps{0.5};
    double damping_ratio_max{0.5};
    double calib_min_m{0.15};
    double calib_max_slope{0.25};
    double calib_axis_tol_rad{0.35};
    double calib_rise_min_rad{0.35};
    double calib_rise_max_rad{1.22};
    double friction_n{6.5};
    std::string track_status_topic, grip_status_topic;
    // Orientation (M6).
    double rot_scale{1.0};
    double max_tilt_rad{0.785};
    double max_twist_rad{1.571};
    double max_lead_rad{0.26};
    double max_hand_rate_rps{10.0};
    double hand_turn_slack_rad{0.1};
    double friction_nm{0.6};
    // The trigger and the Franka Hand (M6).
    double trigger_engage{0.7};
    double trigger_release{0.3};
    // The right stick steps the top speed through speed_levels_mps from
    // slew_mps (START's, one of them), again every speed_repeat_s while held;
    // B drops the scale to fine_scale.
    std::vector<double> speed_levels_mps;
    double speed_repeat_s{0.4};
    double stick_engage{0.7};
    double stick_release{0.3};
    double fine_scale{0.125};
    // The right stick's x swings the elbow (a rate sent to the controller);
    // the left stick nudges the tool's height and twist.
    std::string swivel_topic;
    double swivel_max_rps{0.3};
    double nudge_max_mps{0.02};
    double twist_max_rps{0.3};
    double stick_deadband{0.2};
    // A held: rotation about the pivot, pivot_m along the tool's z from the
    // TCP. The panel may change pivot_m at any time; it counts from the next grab.
    double a_hold_s{0.4};
    double pivot_m{0.0};
    std::string grasp_action, move_action, gripper_states_topic;
    double grasp_force_n{20.0};
    double grasp_speed_mps{0.05};
    double grasp_epsilon_inner_m{0.005};
    double grasp_epsilon_outer_m{0.08};
    double grasp_empty_m{0.003};
    double open_width_m{0.08};
    double open_speed_mps{0.1};
    double jog_step_m{0.01};
    double lock_k_pos{1500.0};
    // Force (live from the panel): the push cap (0 = off) and whether it is
    // only on in fine mode or with A held; the force guard (0 = off); the
    // external force where the right controller starts to vibrate.
    double max_push_n{15.0};
    bool push_fine_only{false};
    double force_stop_n{0.0};
    double haptic_from_n{5.0};
};

// The feedback message's code for a law event; 0 for none.
// The impedance controller's own cap on setpoint_slew_rps (validate_slew).
constexpr double kControllerSlewRpsMax = 1.0;

// The pivot for A held: on the tool's z, from the TCP out to half a metre.
bool pivot_ok(double m)
{
    return std::isfinite(m) && m >= 0.0 && m <= 0.5;
}

// The push cap: 0 (off), or from 5 N (joint friction alone is ~6.5 N at the
// TCP, so less would not drive) to the controller's own 30 N ceiling.
bool push_ok(double n)
{
    return n == 0.0 || (n >= 5.0 && n <= 30.0);
}

// The force guard: 0 (off), or 10 N (over the 9.7 N seen in free-space
// teleop on 2026-12-03) to 38 N, under the robot's 40 N collision reflex.
bool stop_ok(double n)
{
    return n == 0.0 || (n >= 10.0 && n <= 38.0);
}

bool haptic_from_ok(double n)
{
    return std::isfinite(n) && n >= 0.0 && n <= 20.0;
}

// The external force's low-pass: 10 Hz, over the estimate's noise.
constexpr double kForceTauS = 1.0 / (2.0 * M_PI * 10.0);

uint8_t feedback_code(Command::Event event)
{
    switch (event) {
        case Command::Event::kEngaged:
            return TeleopFeedback::ENGAGED;
        case Command::Event::kReleased:
            return TeleopFeedback::RELEASED;
        case Command::Event::kDragAccepted:
            return TeleopFeedback::DRAG_ACCEPTED;
        case Command::Event::kCalibrated:
            return TeleopFeedback::CALIBRATED;
        case Command::Event::kDragRejected:
            return TeleopFeedback::DRAG_REJECTED;
        case Command::Event::kFault:
            return TeleopFeedback::FAULT;
        case Command::Event::kClampOn:
            return TeleopFeedback::CLAMP_ON;
        case Command::Event::kClampOff:
            return TeleopFeedback::CLAMP_OFF;
        case Command::Event::kRotationLocked:
            return TeleopFeedback::ROTATION_LOCKED;
        case Command::Event::kRotationUnlocked:
            return TeleopFeedback::ROTATION_UNLOCKED;
        case Command::Event::kSpeedChanged:
            return TeleopFeedback::SPEED_CHANGED;
        case Command::Event::kSpeedLimit:
            return TeleopFeedback::SPEED_LIMIT;
        case Command::Event::kFineOn:
            return TeleopFeedback::FINE_ON;
        case Command::Event::kFineOff:
            return TeleopFeedback::FINE_OFF;
        case Command::Event::kTranslationLocked:
            return TeleopFeedback::TRANSLATION_LOCKED;
        case Command::Event::kTranslationUnlocked:
            return TeleopFeedback::TRANSLATION_UNLOCKED;
        case Command::Event::kNone:
            break;
    }
    return 0;
}

const char *mode_name(Session::Mode mode)
{
    switch (mode) {
        case Session::Mode::kCalibrateX:
            return "calibrate_x";
        case Session::Mode::kCalibrateY:
            return "calibrate_y";
        case Session::Mode::kReady:
            return "ready";
        case Session::Mode::kEngaged:
            return "engaged";
    }
    return "?";
}

class TeleopNode : public rclcpp::Node
{
public:
    explicit TeleopNode(const rclcpp::NodeOptions &options) : Node("teleop_node", options)
    {
        load_params();
        // Only the joint limits and margin of tracking_law's Config are read,
        // by joint_limit_veto.
        std::copy_n(params_.joint_lower.begin(), 7, joint_cfg_.joint_lower.begin());
        std::copy_n(params_.joint_upper.begin(), 7, joint_cfg_.joint_upper.begin());
        joint_cfg_.joint_margin_rad = params_.joint_margin_rad;

        srv_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        stop_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        param_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        tick_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

        rclcpp::SubscriptionOptions sub_options;
        sub_options.callback_group = tick_group_;
        // Best effort, depth 1: it matches a bridge publishing reliable or best
        // effort, and only the newest frame matters. A frame's age runs from
        // its FIRST arrival, so a resend of the same frame never refreshes
        // the heartbeat.
        input_sub_ = create_subscription<XrInput>(
            params_.input_topic, rclcpp::QoS(1).best_effort(),
            [this](XrInput::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(input_mutex_);
                if (!latest_input_ || msg->seq != latest_input_->seq ||
                    msg->xr_session != latest_input_->xr_session) {
                    latest_input_arrival_ = std::chrono::steady_clock::now();
                }
                latest_input_ = *msg;
            },
            sub_options);
        state_sub_ = create_subscription<franka_msgs::msg::FrankaRobotState>(
            params_.state_topic, rclcpp::QoS(1),
            [this](franka_msgs::msg::FrankaRobotState::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(state_mutex_);
                tf2::fromMsg(msg->o_t_ee.pose, latest_ee_);
                // The estimated external force, the arm's push on the world,
                // low-passed at each sample; a gap or a NaN restarts it.
                const auto &w = msg->o_f_ext_hat_k.wrench.force;
                const tf2::Vector3 f(w.x, w.y, w.z);
                const auto now = std::chrono::steady_clock::now();
                const double dt =
                    std::chrono::duration<double>(now - latest_state_arrival_).count();
                if (!has_state_ || !(dt > 0.0 && dt < 0.1) ||
                    !tracking_law::finite_vec(force_filt_)) {
                    force_filt_ = f;
                } else {
                    force_filt_ += (f - force_filt_) * (dt / (kForceTauS + dt));
                }
                has_state_ = true;
                const auto &js = msg->measured_joint_state;
                has_joints_ = js.position.size() >= 7 && js.velocity.size() >= 7;
                if (has_joints_) {
                    std::copy_n(js.position.begin(), 7, latest_q_.begin());
                    std::copy_n(js.velocity.begin(), 7, latest_dq_.begin());
                }
                if (js.effort.size() >= tracking_law::BuzzMeter::kJoints) {
                    std::array<double, tracking_law::BuzzMeter::kJoints> tau;
                    std::copy_n(js.effort.begin(), tau.size(), tau.begin());
                    buzz_nm_ = buzz_.update(tau, &buzz_joint_);
                }
                latest_state_arrival_ = now;
            },
            sub_options);

        // If the controller leaves ACTIVE (a RELEASE, a crash, another
        // client's switch), teleop ends by itself: an orphaned session would
        // resume streaming at the next activation with nobody holding the grip.
        rclcpp::SubscriptionOptions transition_options;
        transition_options.callback_group = stop_group_;
        transition_sub_ = create_subscription<lifecycle_msgs::msg::TransitionEvent>(
            "/" + params_.impedance_controller + "/transition_event", rclcpp::QoS(10),
            [this](lifecycle_msgs::msg::TransitionEvent::SharedPtr msg) {
                if ((!active_ && !starting_) ||
                    msg->goal_state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
                    return;
                }
                halt_teleop(params_.impedance_controller + " left ACTIVE (now '" +
                                msg->goal_state.label + "')",
                            true);
            },
            transition_options);

        // The other nodes that write the equilibrium. Their latched ~/status
        // says whether they are running; the panel locks them out of each
        // other too, and this covers a start from the command line.
        rclcpp::SubscriptionOptions other_options;
        other_options.callback_group = stop_group_;
        const auto latched = rclcpp::QoS(1).reliable().transient_local();
        for (const auto &topic : {params_.track_status_topic, params_.grip_status_topic}) {
            other_subs_.push_back(create_subscription<DiagnosticStatus>(
                topic, latched,
                [this, topic](DiagnosticStatus::SharedPtr msg) {
                    for (const auto &kv : msg->values) {
                        if (kv.key == "state") {
                            std::lock_guard<std::mutex> lock(others_mutex_);
                            other_state_[topic] = kv.value;
                        }
                    }
                },
                other_options));
        }

        // The Franka Hand: its width (15 Hz from its own node), and its two
        // actions, whose replies come on their own group so a slow Hand never
        // holds up the tick.
        hand_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions hand_options;
        hand_options.callback_group = hand_group_;
        width_sub_ = create_subscription<sensor_msgs::msg::JointState>(
            params_.gripper_states_topic, rclcpp::QoS(1).best_effort(),
            [this](sensor_msgs::msg::JointState::SharedPtr msg) {
                if (msg->position.size() < 2) {
                    return;
                }
                std::lock_guard<std::mutex> lock(hand_mutex_);
                hand_width_ = msg->position[0] + msg->position[1];
                hand_width_arrival_ = std::chrono::steady_clock::now();
            },
            hand_options);
        grasp_client_ =
            rclcpp_action::create_client<Grasp>(this, params_.grasp_action, hand_group_);
        move_client_ = rclcpp_action::create_client<Move>(this, params_.move_action, hand_group_);

        eq_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(params_.equilibrium_topic,
                                                                    rclcpp::QoS(1));
        // The hand's target before the box and the lead cap, for the record.
        target_raw_pub_ =
            create_publisher<geometry_msgs::msg::PoseStamped>("~/target_raw", rclcpp::QoS(10));
        status_pub_ = create_publisher<DiagnosticStatus>(
            "~/status", rclcpp::QoS(1).reliable().transient_local());
        // Events for the operator's hand; the bridge forwards them to the page.
        feedback_pub_ = create_publisher<TeleopFeedback>("~/feedback", rclcpp::QoS(10).reliable());
        swivel_pub_ =
            create_publisher<std_msgs::msg::Float64>(params_.swivel_topic, rclcpp::QoS(1));
        // How hard the arm presses, 0 to 1, for the right controller's
        // vibration; the bridge forwards it to the page.
        haptic_pub_ = create_publisher<std_msgs::msg::Float64>("~/haptic", rclcpp::QoS(1));
        // Y: start or stop an EPISODE. The panel listens, runs it, and reports
        // started, stopped or refused on ~/feedback, as teleop's own events.
        episode_pub_ =
            create_publisher<std_msgs::msg::Empty>("~/episode_toggle", rclcpp::QoS(10).reliable());
        param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
            this, params_.impedance_controller, rmw_qos_profile_parameters, param_group_);
        list_client_ = create_client<ListControllers>(
            "/controller_manager/list_controllers", rmw_qos_profile_services_default, param_group_);

        // The pivot and the force settings may change mid-session (the
        // panel's drawer); anything else set at run time is read when it is
        // used (the box at START). All are checked before any is taken.
        pivot_m_.store(params_.pivot_m);
        max_push_n_.store(params_.max_push_n);
        push_fine_only_.store(params_.push_fine_only);
        force_stop_n_.store(params_.force_stop_n);
        haptic_from_n_.store(params_.haptic_from_n);
        pivot_cb_ =
            add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> &ps) {
                rcl_interfaces::msg::SetParametersResult r;
                r.successful = true;
                auto number = [](const rclcpp::Parameter &p) {
                    return p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ? p.as_double()
                                                                                   : NAN;
                };
                auto refuse = [&r](const std::string &why) {
                    r.successful = false;
                    r.reason = why;
                };
                for (const auto &p : ps) {
                    const std::string &name = p.get_name();
                    if (name == "teleop_pivot_m" && !pivot_ok(number(p))) {
                        refuse("teleop_pivot_m must be a number in [0, 0.5] m");
                    } else if (name == "teleop_max_push_n" && !push_ok(number(p))) {
                        refuse("teleop_max_push_n must be 0 (off) or in [5, 30] N");
                    } else if (name == "teleop_force_stop_n" && !stop_ok(number(p))) {
                        refuse("teleop_force_stop_n must be 0 (off) or in [10, 38] N");
                    } else if (name == "teleop_haptic_from_n" && !haptic_from_ok(number(p))) {
                        refuse("teleop_haptic_from_n must be in [0, 20] N");
                    } else if (name == "teleop_push_fine_only" &&
                               p.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
                        refuse("teleop_push_fine_only must be true or false");
                    }
                }
                if (!r.successful) {
                    return r;
                }
                for (const auto &p : ps) {
                    const std::string &name = p.get_name();
                    if (name == "teleop_pivot_m") {
                        pivot_m_.store(number(p));
                    } else if (name == "teleop_max_push_n") {
                        max_push_n_.store(number(p));
                    } else if (name == "teleop_force_stop_n") {
                        force_stop_n_.store(number(p));
                    } else if (name == "teleop_haptic_from_n") {
                        haptic_from_n_.store(number(p));
                    } else if (name == "teleop_push_fine_only") {
                        push_fine_only_.store(p.as_bool());
                    }
                }
                return r;
            });

        start_srv_ = create_service<Trigger>(
            "~/start_teleop",
            [this](const std::shared_ptr<Trigger::Request>,
                   std::shared_ptr<Trigger::Response> res) { on_start(res); },
            rmw_qos_profile_services_default, srv_group_);
        stop_srv_ = create_service<Trigger>(
            "~/stop_teleop",
            [this](const std::shared_ptr<Trigger::Request>,
                   std::shared_ptr<Trigger::Response> res) {
                const auto [ok, msg] = halt_teleop("stopped from ~/stop_teleop", false);
                res->success = ok;
                res->message = msg;
            },
            rmw_qos_profile_services_default, stop_group_);

        timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::duration<double>(params_.period_s)),
            [this]() { tick(); }, tick_group_);
        // ~5 Hz, so a late subscriber and a dead node both show. It also
        // finishes a buzz stop: tick() holds control_mutex_, which
        // halt_teleop() takes, so it cannot restore the gains itself.
        status_timer_ = create_wall_timer(
            200ms,
            [this]() {
                if (stop_pending_) {
                    halt_teleop("", true);
                }
                publish_status();
            },
            stop_group_);

        // A PRE-shutdown callback still has a spinning executor, so the
        // restore's reply can arrive; on_shutdown runs too late for that.
        get_node_base_interface()->get_context()->add_pre_shutdown_callback([this]() {
            const auto [ok, msg] = halt_teleop("the node is shutting down", false);
            (void)ok;
            if (msg.find("NOT restored") != std::string::npos) {
                RCLCPP_FATAL(get_logger(),
                             "Shutting down with the teleop slew STILL IN FORCE (%s).",
                             msg.c_str());
            }
        });
        RCLCPP_INFO(get_logger(),
                    "Teleop node idle: nothing is published until ~/start_teleop. %.0f Hz, "
                    "scale %.2f, heartbeat %.2f s, lead cap %.0f mm.",
                    1.0 / params_.period_s, params_.scale, params_.input_timeout_s,
                    params_.max_lead_m * 1000.0);
        publish_status();
    }

    ~TeleopNode() override { halt_teleop("the node is shutting down", false); }

private:
    // ── configuration ───────────────────────────────────────────────────

    void load_params()
    {
        auto &p = params_;
        // Every value comes from the yaml: a missing key is a refusal that
        // names it, never a silent C++ default.
        auto get = [this](const std::string &name, auto &field) {
            if (!get_parameter(name, field)) {
                throw std::runtime_error(name + " is missing - it must be set in the params yaml");
            }
        };
        get("BASE_FRAME_ID", p.base_frame);
        get("impedance_controller", p.impedance_controller);
        get("equilibrium_topic", p.equilibrium_topic);
        get("teleop_input_topic", p.input_topic);
        // The cell-wide values TRACK uses too, so the floor and the joint
        // limits have one source.
        get("tracking_state_topic", p.state_topic);
        get("tracking_z_floor_m", p.z_floor_m);
        get("tracking_joint_lower", p.joint_lower);
        get("tracking_joint_upper", p.joint_upper);
        get("teleop_period_s", p.period_s);
        get("teleop_input_timeout_s", p.input_timeout_s);
        get("teleop_state_timeout_s", p.state_timeout_s);
        get("teleop_scale", p.scale);
        get("teleop_max_lead_m", p.max_lead_m);
        get("teleop_max_hand_speed_mps", p.max_hand_speed_mps);
        get("teleop_hand_step_slack_m", p.hand_step_slack_m);
        get("teleop_squeeze_engage", p.squeeze_engage);
        get("teleop_squeeze_release", p.squeeze_release);
        get("teleop_lateness_window_s", p.lateness_window_s);
        get("teleop_box_x_m", p.box_x_m);
        get("teleop_box_y_m", p.box_y_m);
        get("teleop_box_z_max_m", p.box_z_max_m);
        get("teleop_joint_margin_rad", p.joint_margin_rad);
        get("teleop_buzz_stop_nm", p.buzz_stop_nm);
        get("teleop_settle_s", p.settle_s);
        get("teleop_profile_timeout_s", p.profile_timeout_s);
        get("teleop_setpoint_slew_mps", p.slew_mps);
        get("teleop_setpoint_slew_rps", p.slew_rps);
        get("teleop_damping_ratio_max", p.damping_ratio_max);
        get("teleop_calib_min_m", p.calib_min_m);
        get("teleop_calib_max_slope", p.calib_max_slope);
        get("teleop_calib_axis_tol_rad", p.calib_axis_tol_rad);
        get("teleop_calib_rise_min_rad", p.calib_rise_min_rad);
        get("teleop_calib_rise_max_rad", p.calib_rise_max_rad);
        get("teleop_friction_n", p.friction_n);
        get("teleop_track_status_topic", p.track_status_topic);
        get("teleop_grip_status_topic", p.grip_status_topic);
        get("teleop_rot_scale", p.rot_scale);
        get("teleop_max_tilt_rad", p.max_tilt_rad);
        get("teleop_max_twist_rad", p.max_twist_rad);
        get("teleop_max_lead_rad", p.max_lead_rad);
        get("teleop_max_hand_rate_rps", p.max_hand_rate_rps);
        get("teleop_hand_turn_slack_rad", p.hand_turn_slack_rad);
        get("teleop_friction_nm", p.friction_nm);
        get("teleop_trigger_engage", p.trigger_engage);
        get("teleop_trigger_release", p.trigger_release);
        get("teleop_speed_levels_mps", p.speed_levels_mps);
        get("teleop_speed_repeat_s", p.speed_repeat_s);
        get("teleop_fine_scale", p.fine_scale);
        get("teleop_swivel_topic", p.swivel_topic);
        get("teleop_swivel_max_rps", p.swivel_max_rps);
        get("teleop_nudge_max_mps", p.nudge_max_mps);
        get("teleop_twist_max_rps", p.twist_max_rps);
        get("teleop_stick_deadband", p.stick_deadband);
        get("teleop_a_hold_s", p.a_hold_s);
        get("teleop_pivot_m", p.pivot_m);
        get("teleop_stick_engage", p.stick_engage);
        get("teleop_stick_release", p.stick_release);
        get("teleop_grasp_action", p.grasp_action);
        get("teleop_move_action", p.move_action);
        get("teleop_gripper_states_topic", p.gripper_states_topic);
        get("teleop_grasp_force_n", p.grasp_force_n);
        get("teleop_grasp_speed_mps", p.grasp_speed_mps);
        get("teleop_grasp_epsilon_inner_m", p.grasp_epsilon_inner_m);
        get("teleop_grasp_epsilon_outer_m", p.grasp_epsilon_outer_m);
        get("teleop_grasp_empty_m", p.grasp_empty_m);
        get("teleop_open_width_m", p.open_width_m);
        get("teleop_open_speed_mps", p.open_speed_mps);
        get("teleop_gripper_jog_step_m", p.jog_step_m);
        get("teleop_lock_k_pos", p.lock_k_pos);
        get("teleop_max_push_n", p.max_push_n);
        get("teleop_push_fine_only", p.push_fine_only);
        get("teleop_force_stop_n", p.force_stop_n);
        get("teleop_haptic_from_n", p.haptic_from_n);

        auto positive = [](double v) { return std::isfinite(v) && v > 0.0; };
        const std::pair<const char *, double> must_be_positive[] = {
            {"teleop_period_s", p.period_s},
            {"teleop_input_timeout_s", p.input_timeout_s},
            {"teleop_state_timeout_s", p.state_timeout_s},
            {"teleop_max_lead_m", p.max_lead_m},
            {"teleop_max_hand_speed_mps", p.max_hand_speed_mps},
            {"teleop_hand_step_slack_m", p.hand_step_slack_m},
            {"teleop_lateness_window_s", p.lateness_window_s},
            {"teleop_profile_timeout_s", p.profile_timeout_s},
            {"teleop_buzz_stop_nm", p.buzz_stop_nm},
            {"teleop_setpoint_slew_mps", p.slew_mps},
            {"teleop_setpoint_slew_rps", p.slew_rps},
            {"teleop_speed_repeat_s", p.speed_repeat_s},
            {"teleop_damping_ratio_max", p.damping_ratio_max},
            {"teleop_calib_min_m", p.calib_min_m},
            {"teleop_friction_n", p.friction_n},
            {"teleop_max_hand_rate_rps", p.max_hand_rate_rps},
            {"teleop_hand_turn_slack_rad", p.hand_turn_slack_rad},
            {"teleop_friction_nm", p.friction_nm},
            {"teleop_grasp_epsilon_inner_m", p.grasp_epsilon_inner_m},
            {"teleop_grasp_epsilon_outer_m", p.grasp_epsilon_outer_m},
            {"teleop_grasp_empty_m", p.grasp_empty_m}};
        for (const auto &[name, v] : must_be_positive) {
            if (!positive(v)) {
                throw std::runtime_error(std::string(name) + " must be finite and positive");
            }
        }
        // Scaling up would amplify the operator's tremor and the tracking
        // noise into the arm; reach comes from re-grabbing instead.
        if (!(p.scale > 0.0 && p.scale <= 1.0)) {
            throw std::runtime_error("teleop_scale must be in (0, 1]");
        }
        // The same ceiling TRACK and the panel hold the equilibrium lead to.
        if (p.max_lead_m > 0.060) {
            throw std::runtime_error("teleop_max_lead_m must not exceed the panel's 60 mm cap");
        }
        // The heartbeat only means something if the loop runs well inside it,
        // and a long one would let a stall drive the arm.
        if (!(p.input_timeout_s <= 0.5)) {
            throw std::runtime_error("teleop_input_timeout_s must be at most 0.5 s");
        }
        if (!(p.period_s < p.input_timeout_s / 2.0)) {
            throw std::runtime_error("teleop_period_s must be under half teleop_input_timeout_s");
        }
        if (!(p.settle_s >= 0.0 && p.settle_s <= 5.0)) {
            throw std::runtime_error("teleop_settle_s must be in [0, 5]");
        }
        // Written so NaN fails: these switch safety checks on and off.
        if (!(p.calib_max_slope > 0.0 && p.calib_max_slope <= 1.0)) {
            throw std::runtime_error("teleop_calib_max_slope must be in (0, 1]");
        }
        if (!(p.calib_axis_tol_rad > 0.0 && p.calib_axis_tol_rad <= 0.5)) {
            throw std::runtime_error("teleop_calib_axis_tol_rad must be in (0, 0.5]");
        }
        if (!(p.calib_rise_min_rad > 0.0 && p.calib_rise_min_rad < p.calib_rise_max_rad &&
              p.calib_rise_max_rad < M_PI_2)) {
            throw std::runtime_error(
                "teleop_calib_rise_min_rad and teleop_calib_rise_max_rad must satisfy 0 < min < "
                "max < pi/2");
        }
        if (!(p.squeeze_release > 0.0 && p.squeeze_release < p.squeeze_engage &&
              p.squeeze_engage < 1.0)) {
            throw std::runtime_error(
                "teleop_squeeze_release and teleop_squeeze_engage must satisfy 0 < release < "
                "engage < 1");
        }
        if (p.joint_lower.size() != 7 || p.joint_upper.size() != 7) {
            throw std::runtime_error("tracking_joint_lower/upper need 7 entries each");
        }
        if (!std::isfinite(p.joint_margin_rad) || p.joint_margin_rad < 0.0 ||
            p.joint_margin_rad > 0.5) {
            throw std::runtime_error("teleop_joint_margin_rad must be in [0, 0.5]");
        }
        // Orientation: as for position, a scale over 1 would amplify tremor,
        // and the lead cap is TRACK's ceiling.
        if (!(p.rot_scale > 0.0 && p.rot_scale <= 1.0)) {
            throw std::runtime_error("teleop_rot_scale must be in (0, 1]");
        }
        // pi is no box: neither angle can be larger.
        if (!(p.max_tilt_rad > 0.0 && p.max_tilt_rad <= M_PI)) {
            throw std::runtime_error("teleop_max_tilt_rad must be in (0, pi]");
        }
        if (!(p.max_twist_rad > 0.0 && p.max_twist_rad <= M_PI)) {
            throw std::runtime_error("teleop_max_twist_rad must be in (0, pi]");
        }
        if (!(p.max_lead_rad > 0.0 && p.max_lead_rad <= 0.26)) {
            throw std::runtime_error("teleop_max_lead_rad must be in (0, 0.26] (TRACK's cap)");
        }
        if (!(p.trigger_release > 0.0 && p.trigger_release < p.trigger_engage &&
              p.trigger_engage < 1.0)) {
            throw std::runtime_error(
                "teleop_trigger_release and teleop_trigger_engage must satisfy 0 < release < "
                "engage < 1");
        }
        // The stick's levels rise, START's speed is one of them, and the
        // fastest is within what the controller accepts.
        const auto &lv = p.speed_levels_mps;
        bool rising = lv.size() >= 2 && std::isfinite(lv.front()) && lv.front() > 0.0;
        for (std::size_t i = 1; rising && i < lv.size(); ++i) {
            rising = std::isfinite(lv[i]) && lv[i] > lv[i - 1];
        }
        if (!rising || lv.back() > 0.30 || std::none_of(lv.begin(), lv.end(), [&p](double v) {
                return std::abs(v - p.slew_mps) < 1e-9;
            })) {
            throw std::runtime_error(
                "teleop_speed_levels_mps must be at least two rising speeds above 0, at most "
                "0.30 (the controller's slew cap), one of them teleop_setpoint_slew_mps");
        }
        if (!(p.slew_rps <= kControllerSlewRpsMax)) {
            throw std::runtime_error("teleop_setpoint_slew_rps must be at most 1.0 rad/s");
        }
        // The controller caps the swivel at its own swivel_max_rps (<= 1.5).
        if (!(p.swivel_max_rps > 0.0 && p.swivel_max_rps <= 1.5)) {
            throw std::runtime_error("teleop_swivel_max_rps must be in (0, 1.5] rad/s");
        }
        if (!(p.stick_deadband >= 0.0 && p.stick_deadband < 1.0)) {
            throw std::runtime_error("teleop_stick_deadband must be in [0, 1)");
        }
        // The nudges are fine adjustments, well under the slowest speed step.
        if (!(p.nudge_max_mps > 0.0 && p.nudge_max_mps <= 0.05)) {
            throw std::runtime_error("teleop_nudge_max_mps must be in (0, 0.05] m/s");
        }
        if (!(p.twist_max_rps > 0.0 && p.twist_max_rps <= 0.5)) {
            throw std::runtime_error("teleop_twist_max_rps must be in (0, 0.5] rad/s");
        }
        if (!(p.a_hold_s >= 0.15 && p.a_hold_s <= 1.5)) {
            throw std::runtime_error("teleop_a_hold_s must be in [0.15, 1.5] s");
        }
        if (!pivot_ok(p.pivot_m)) {
            throw std::runtime_error("teleop_pivot_m must be in [0, 0.5] m");
        }
        // Fine mode only ever slows the mapping down.
        if (!(p.fine_scale > 0.0 && p.fine_scale <= p.scale)) {
            throw std::runtime_error("teleop_fine_scale must be in (0, teleop_scale]");
        }
        if (!(p.stick_release > 0.0 && p.stick_release < p.stick_engage && p.stick_engage < 1.0)) {
            throw std::runtime_error(
                "teleop_stick_release and teleop_stick_engage must satisfy 0 < release < "
                "engage < 1");
        }
        // The Franka Hand: 70 N continuous force, 80 mm stroke, 0.1 m/s.
        if (!(p.grasp_force_n > 0.0 && p.grasp_force_n <= 70.0)) {
            throw std::runtime_error("teleop_grasp_force_n must be in (0, 70]");
        }
        if (!(p.open_width_m > 0.0 && p.open_width_m <= 0.08)) {
            throw std::runtime_error("teleop_open_width_m must be in (0, 0.08]");
        }
        if (!(p.grasp_speed_mps > 0.0 && p.grasp_speed_mps <= 0.1) ||
            !(p.open_speed_mps > 0.0 && p.open_speed_mps <= 0.1)) {
            throw std::runtime_error(
                "teleop_grasp_speed_mps and teleop_open_speed_mps must be in (0, 0.1]");
        }
        if (!(p.jog_step_m > 0.0 && p.jog_step_m <= 0.02)) {
            throw std::runtime_error("teleop_gripper_jog_step_m must be in (0, 0.02]");
        }
        // The controller's own ceiling for k_pos_tool; 0 leaves the stiffness alone.
        if (!(p.lock_k_pos >= 0.0 && p.lock_k_pos <= 3000.0)) {
            throw std::runtime_error("teleop_lock_k_pos must be in [0, 3000] N/m");
        }
        if (!push_ok(p.max_push_n)) {
            throw std::runtime_error("teleop_max_push_n must be 0 (off) or in [5, 30] N");
        }
        if (!stop_ok(p.force_stop_n)) {
            throw std::runtime_error("teleop_force_stop_n must be 0 (off) or in [10, 38] N");
        }
        if (!haptic_from_ok(p.haptic_from_n)) {
            throw std::runtime_error("teleop_haptic_from_n must be in [0, 20] N");
        }
        if (!(p.grasp_empty_m < p.open_width_m)) {
            throw std::runtime_error("teleop_grasp_empty_m must be under teleop_open_width_m");
        }
    }

    // ── the impedance controller's parameters (as tracking_node) ────────

    std::pair<bool, std::string> apply_params(const std::vector<rclcpp::Parameter> &values)
    {
        if (!param_client_->wait_for_service(1s)) {
            return {false, params_.impedance_controller +
                               " is not answering - is the controller spawned?"};
        }
        auto future = param_client_->set_parameters_atomically(values);
        if (future.wait_for(std::chrono::duration<double>(params_.profile_timeout_s)) !=
            std::future_status::ready) {
            return {false, "the impedance controller did not answer"};
        }
        const auto result = future.get();
        return {result.successful, result.successful ? std::string("applied") : result.reason};
    }

    std::optional<std::vector<rclcpp::Parameter>> read_controller_params(
        const std::vector<std::string> &names)
    {
        if (!param_client_->wait_for_service(1s)) {
            return std::nullopt;
        }
        auto future = param_client_->get_parameters(names);
        if (future.wait_for(std::chrono::duration<double>(params_.profile_timeout_s)) !=
            std::future_status::ready) {
            return std::nullopt;
        }
        const auto values = future.get();
        if (values.size() != names.size()) {
            return std::nullopt;
        }
        for (const auto &value : values) {
            if (value.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
                return std::nullopt;
            }
        }
        return values;
    }

    std::string controller_inactive()
    {
        if (!list_client_->wait_for_service(1s)) {
            return "the controller manager is not answering - is ros2_control up?";
        }
        auto future =
            list_client_->async_send_request(std::make_shared<ListControllers::Request>());
        if (future.wait_for(std::chrono::duration<double>(params_.profile_timeout_s)) !=
            std::future_status::ready) {
            return "the controller manager did not answer";
        }
        const auto response = future.get();  // named: see tracking_node's 09-23 segfault
        for (const auto &c : response->controller) {
            if (c.name == params_.impedance_controller) {
                return c.state == "active" ? std::string()
                                           : params_.impedance_controller + " is " + c.state +
                                                 ", not active - put the arm on it first";
            }
        }
        return params_.impedance_controller + " is not loaded";
    }

    // ── freshness ───────────────────────────────────────────────────────

    std::optional<tf2::Transform> fresh_measured_ee()
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!has_state_) {
            return std::nullopt;
        }
        const double age =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - latest_state_arrival_)
                .count();
        if (age > params_.state_timeout_s) {
            return std::nullopt;
        }
        return latest_ee_;
    }

    std::optional<std::pair<std::array<double, 7>, std::array<double, 7>>> fresh_joints()
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        const double age =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - latest_state_arrival_)
                .count();
        if (!has_joints_ || age > params_.state_timeout_s) {
            return std::nullopt;
        }
        return std::make_pair(latest_q_, latest_dq_);
    }

    double buzz_level(int *joint = nullptr)
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (joint) {
            *joint = buzz_joint_;
        }
        return buzz_nm_;
    }

    // The newest headset frame for the law. Its age runs from the frame's
    // first arrival here, or from the bridge's header stamp (PC time at
    // arrival in the bridge) when that is older, which also counts the
    // bridge-to-node hop. Arrival is on the node's steady clock, which the
    // law's lateness meter needs to be monotonic.
    teleop_law::Input latest_input()
    {
        std::lock_guard<std::mutex> lock(input_mutex_);
        teleop_law::Input in;
        if (!latest_input_) {
            return in;  // age NaN: no input yet
        }
        const auto &m = *latest_input_;
        in.grip_xr = tf2::Vector3(m.grip.position.x, m.grip.position.y, m.grip.position.z);
        in.grip_q_xr = tf2::Quaternion(m.grip.orientation.x, m.grip.orientation.y,
                                       m.grip.orientation.z, m.grip.orientation.w);
        in.trigger = m.trigger;
        in.button_a = m.button_a;
        in.stick_y = m.thumbstick_y;
        in.button_b = m.button_b;
        in.stick_x = m.thumbstick_x;
        in.left_present = m.left_present;
        in.left_x = m.left_thumbstick_x;
        in.left_y = m.left_thumbstick_y;
        in.left_squeeze = m.left_squeeze;
        in.left_button_y = m.left_button_y;
        in.tracked = m.tracked;
        in.visible = m.visibility == "visible";
        in.squeeze = m.squeeze;
        in.presses = m.squeeze_presses;
        in.seq = m.seq;
        in.headset_time_s = m.headset_time_ms / 1000.0;
        in.arrival_s =
            std::chrono::duration<double>(latest_input_arrival_.time_since_epoch()).count();
        in.xr_session = m.xr_session;
        in.space_resets = m.space_resets;
        in.age_s =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - latest_input_arrival_)
                .count();
        const rclcpp::Time stamp(m.header.stamp);
        if (stamp.nanoseconds() != 0) {
            try {
                const double stamp_age = (get_clock()->now() - stamp).seconds();
                // Name a skewed clock rather than leave a "stale" or a
                // silently ignored stamp unexplained.
                if (stamp_age < -0.05 || stamp_age > in.age_s + 0.1) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                                         "The bridge's stamps are %.3f s off this node's clock "
                                         "(arrival age %.3f s) - are the clocks skewed?",
                                         stamp_age, in.age_s);
                }
                if (stamp_age >= -0.05) {
                    in.age_s = std::max(in.age_s, stamp_age);
                }
            } catch (const std::exception &) {
                // mismatched clock types (sim time): arrival age stands
            }
        }
        return in;
    }

    // ── START and STOP ──────────────────────────────────────────────────

    void on_start(const std::shared_ptr<Trigger::Response> &res)
    {
        {
            std::lock_guard<std::mutex> lock(control_mutex_);
            if (active_ || restore_) {
                res->success = false;
                res->message = active_ ? "already in teleop"
                                       : "the last session is still stopping - try again";
                return;
            }
            starting_ = true;
            start_aborted_ = false;
            set_state("starting", "", DiagnosticStatus::OK);
        }
        const std::string why = start_session();
        bool aborted = false;
        {
            std::lock_guard<std::mutex> lock(control_mutex_);
            starting_ = false;
            aborted = start_aborted_;
        }
        res->success = why.empty();
        res->message = why.empty() ? "teleop - calibrate: drag along the robot's +X" : why;
        if (!why.empty() && !aborted) {
            set_state("idle", why, DiagnosticStatus::ERROR);
        }
    }

    std::string start_session()
    {
        const std::string inactive = controller_inactive();
        if (!inactive.empty()) {
            return inactive;
        }
        const std::string other = other_writer();
        if (!other.empty()) {
            return other + " - stop it before TELEOP";
        }
        // The panel's box for this session, read here and only here.
        std::vector<double> box_x = params_.box_x_m, box_y = params_.box_y_m;
        double box_z_max = params_.box_z_max_m;
        get_parameter("teleop_box_x_m", box_x);
        get_parameter("teleop_box_y_m", box_y);
        get_parameter("teleop_box_z_max_m", box_z_max);
        if (box_x.size() != 2 || box_y.size() != 2 || !(box_x[0] < box_x[1]) ||
            !(box_y[0] < box_y[1]) || !(box_z_max > params_.z_floor_m)) {
            return "teleop_box_x_m/y_m need [min, max] and teleop_box_z_max_m must sit above "
                   "the Z floor";
        }
        const auto measured = fresh_measured_ee();
        if (!measured) {
            return "no fresh robot state on " + params_.state_topic;
        }
        if (!teleop_law::finite_pose(*measured)) {
            return "the measured pose is not finite";
        }
        // The box holds the target only while the arm is inside it: an arm
        // outside would be pulled in on the first engage (teleop_law::clamp_target).
        const tf2::Vector3 &p = measured->getOrigin();
        if (!(p.x() >= box_x[0] && p.x() <= box_x[1] && p.y() >= box_y[0] && p.y() <= box_y[1] &&
              p.z() >= params_.z_floor_m && p.z() <= box_z_max)) {
            return "the arm is outside the teleop box - move it inside before TELEOP";
        }
        const teleop_law::Input in = latest_input();
        if (!(in.age_s <= params_.input_timeout_s)) {
            return "no fresh headset input on " + params_.input_topic +
                   " - is the bridge running and the page in VR?";
        }
        if (!in.tracked) {
            return "the controller is not tracked - bring it into the headset's view";
        }
        if (!in.visible) {
            return "the headset is not showing the session - close any system menu";
        }
        if (!(in.squeeze <= params_.squeeze_release)) {
            return "release the grip before TELEOP";
        }
        const auto floating = read_controller_params({"float_mode"});
        if (!floating) {
            return "could not read float_mode from " + params_.impedance_controller;
        }
        if (floating->front().as_bool()) {
            return "the controller is in float_mode - press HOLD first";
        }
        const auto snapshot = read_controller_params({"k_pos_tool", "k_rot_tool", "damping_ratio",
                                                      "setpoint_slew_mps", "setpoint_slew_rps"});
        if (!snapshot) {
            return "could not read the current gains from " + params_.impedance_controller +
                   " - refusing to change what cannot be put back";
        }
        auto axes = [](const rclcpp::Parameter &prm) {
            const auto k = prm.as_double_array();
            return k.size() == 3 ? tf2::Vector3(k[0], k[1], k[2]) : tf2::Vector3(0, 0, 0);
        };
        const tf2::Vector3 k_pos = axes((*snapshot)[0]);
        const tf2::Vector3 k_rot = axes((*snapshot)[1]);
        if (!(k_pos.length() > 0.0) || !(k_rot.length() > 0.0)) {
            return "the stiffness in force is zero - apply gains before TELEOP";
        }
        // Joint friction parks the arm F/k short of the target, along the
        // softest axis worst. Past half the lead cap the arm barely follows
        // the hand, and at the cap it may not move at all. TRACK refuses the
        // same; the soft preset and the controller's own defaults fail here.
        const double k_min = std::min({k_pos.x(), k_pos.y(), k_pos.z()});
        if (!(k_min > 0.0 && params_.friction_n / k_min <= 0.5 * params_.max_lead_m)) {
            char why[240];
            std::snprintf(why, sizeof(why),
                          "the gains in force are too soft for teleop: friction (%.1f N) alone "
                          "leaves the arm up to %.0f mm short of the hand at k_pos %.0f N/m, "
                          "over half the %.0f mm lead cap - apply commission or stiffer",
                          params_.friction_n, params_.friction_n / k_min * 1000.0, k_min,
                          params_.max_lead_m * 1000.0);
            return why;
        }
        // The same for the wrist: its friction leaves the tool up to
        // friction_nm / k_rot off the target orientation.
        const double kr_min = std::min({k_rot.x(), k_rot.y(), k_rot.z()});
        if (!(kr_min > 0.0 && params_.friction_nm / kr_min <= 0.5 * params_.max_lead_rad)) {
            char why[240];
            std::snprintf(why, sizeof(why),
                          "the gains in force are too soft for teleop: wrist friction (%.1f Nm) "
                          "alone leaves the tool up to %.1f deg off at k_rot %.0f Nm/rad, over "
                          "half the %.0f deg turn cap - apply commission or stiffer",
                          params_.friction_nm, params_.friction_nm / kr_min * 180.0 / M_PI, kr_min,
                          params_.max_lead_rad * 180.0 / M_PI);
            return why;
        }
        {
            std::lock_guard<std::mutex> lock(control_mutex_);
            if (start_aborted_) {
                return "stopped during start";
            }
            restore_ = snapshot;
            k_pos_axes_ = k_pos;
            k_rot_axes_ = k_rot;
        }

        // Re-seed at the arm and settle before any parameter changes, as
        // TRACK does. This published pose is what the session anchors on.
        const tf2::Transform seed = *measured;
        publish_equilibrium(seed);
        std::this_thread::sleep_for(std::chrono::duration<double>(params_.settle_s));
        {
            std::lock_guard<std::mutex> lock(control_mutex_);
            if (start_aborted_) {
                return "stopped during start";
            }
        }
        // The operator's stiffness stays; teleop sets its own slew, and caps
        // damping as TRACK does (the 40 Hz wrist buzz at zeta 1.0 when the
        // wrist moves).
        std::vector<rclcpp::Parameter> session{{"setpoint_slew_mps", params_.slew_mps},
                                               {"setpoint_slew_rps", params_.slew_rps}};
        const double zeta_op = (*snapshot)[2].as_double();
        if (zeta_op > params_.damping_ratio_max) {
            session.emplace_back("damping_ratio", params_.damping_ratio_max);
        }
        const auto [ok, reason] = apply_params(session);

        std::lock_guard<std::mutex> lock(control_mutex_);
        if (start_aborted_) {
            starting_ = false;
            const auto [back, why_not] = apply_params(*snapshot);
            if (!back) {
                RCLCPP_ERROR(get_logger(),
                             "Stopped during start, but the gains were NOT restored (%s).",
                             why_not.c_str());
                set_state("idle", "stopped during start - gains NOT restored: " + why_not,
                          DiagnosticStatus::WARN);
                return "stopped during start, but the gains were NOT restored: " + why_not;
            }
            return "stopped during start, gains restored";
        }
        if (!ok) {
            restore_.reset();
            return "the controller refused the teleop slew: " + reason;
        }

        teleop_law::Config cfg;
        cfg.scale = params_.scale;
        cfg.input_timeout_s = params_.input_timeout_s;
        cfg.max_lead_m = params_.max_lead_m;
        cfg.max_hand_speed_mps = params_.max_hand_speed_mps;
        cfg.hand_step_slack_m = params_.hand_step_slack_m;
        cfg.squeeze_engage = params_.squeeze_engage;
        cfg.squeeze_release = params_.squeeze_release;
        cfg.lateness_window_s = params_.lateness_window_s;
        cfg.z_floor_m = params_.z_floor_m;
        cfg.box_x_min = box_x[0];
        cfg.box_x_max = box_x[1];
        cfg.box_y_min = box_y[0];
        cfg.box_y_max = box_y[1];
        cfg.box_z_max = box_z_max;
        cfg.calib_min_m = params_.calib_min_m;
        cfg.calib_max_slope = params_.calib_max_slope;
        cfg.calib_axis_tol_rad = params_.calib_axis_tol_rad;
        cfg.calib_rise_min_rad = params_.calib_rise_min_rad;
        cfg.calib_rise_max_rad = params_.calib_rise_max_rad;
        cfg.rot_scale = params_.rot_scale;
        cfg.max_tilt_rad = params_.max_tilt_rad;
        cfg.max_twist_rad = params_.max_twist_rad;
        cfg.max_lead_rad = params_.max_lead_rad;
        cfg.max_hand_rate_rps = params_.max_hand_rate_rps;
        cfg.hand_turn_slack_rad = params_.hand_turn_slack_rad;
        // Within this the wrist's spring cannot beat its friction (with
        // margin): a hold keeps the commanded orientation there.
        cfg.rot_hold_band_rad = 1.5 * params_.friction_nm / kr_min;
        cfg.trigger_engage = params_.trigger_engage;
        cfg.trigger_release = params_.trigger_release;
        cfg.speed_start_mps = params_.slew_mps;  // every session starts at START's slew
        cfg.speed_levels_mps = params_.speed_levels_mps;
        cfg.speed_repeat_s = params_.speed_repeat_s;
        cfg.fine_scale = params_.fine_scale;
        cfg.swivel_max_rps = params_.swivel_max_rps;
        cfg.nudge_max_mps = params_.nudge_max_mps;
        cfg.twist_max_rps = params_.twist_max_rps;
        cfg.stick_deadband = params_.stick_deadband;
        cfg.tick_s = params_.period_s;
        cfg.a_hold_s = params_.a_hold_s;
        cfg.pivot_m = pivot_m_.load();
        cfg.stick_engage = params_.stick_engage;
        cfg.stick_release = params_.stick_release;
        // The first trigger press asks for the other state. A Hand whose
        // width is unknown counts as closed and is opened below, so shut
        // fingers never run into the part; the first press then closes it.
        bool hand_closed = false;
        bool open_hand = false;
        {
            std::lock_guard<std::mutex> lock(hand_mutex_);
            const bool known = std::isfinite(hand_width_) &&
                               std::chrono::steady_clock::now() - hand_width_arrival_ < 1s;
            hand_closed = known && hand_width_ < params_.open_width_m - 0.005;
            open_hand = !known;
            hand_state_ = known ? (hand_closed ? "closed" : "open") : "unknown";
        }
        const teleop_law::Input now = latest_input();
        session_.emplace(cfg, seed, now.xr_session, now.space_resets, hand_closed);
        stiff_ = false;
        stiff_in_force_ = false;
        {
            // Zero for the force: what the estimate reads now, the arm still
            // and touching nothing (START holds it), the Hand's load included.
            std::lock_guard<std::mutex> lock(state_mutex_);
            force_tare_ = force_filt_;
        }
        retare_ = false;
        haptic_level_ = 0.0;
        {
            std::lock_guard<std::mutex> hand_lock(hand_mutex_);
            jog_stalled_ = false;
        }
        last_mode_ = session_->mode();
        fault_.clear();
        active_ = true;  // last: everything the tick reads is in place
        starting_ = false;
        set_state(mode_name(last_mode_), "drag along the robot's +X", DiagnosticStatus::OK);
        send_feedback(TeleopFeedback::STARTED, "calibrate: drag along the robot's +X");
        if (open_hand) {
            RCLCPP_INFO(get_logger(), "The Hand's width is unknown: opening it.");
            send_hand(false);
        }
        RCLCPP_INFO(
            get_logger(),
            "TELEOP: slew %.3f m/s, scale %.2f, box x [%.2f, %.2f] y [%.2f, %.2f] z "
            "[%.2f, %.2f] m. Calibrate: drag along the robot's +X, then to its left and up.",
            params_.slew_mps, params_.scale, box_x[0], box_x[1], box_y[0], box_y[1],
            params_.z_floor_m, box_z_max);
        return {};
    }

    // Stop publishing, hold where the arm is, put the gains back. Always
    // succeeds: publishing halts whatever the controller says.
    std::pair<bool, std::string> halt_teleop(std::string why, bool fault)
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        if (starting_) {
            start_aborted_ = true;
        }
        if (stop_pending_.exchange(false)) {
            why = pending_reason_;
            fault = true;
        }
        const uint8_t level = fault ? DiagnosticStatus::WARN : DiagnosticStatus::OK;
        const bool was_active = active_.exchange(false);
        session_.reset();
        cancel_hand();
        publish_swivel(0.0);  // the elbow holds now, not at the controller's timeout
        if (haptic_level_ > 0.0) {
            std_msgs::msg::Float64 still;
            still.data = 0.0;
            haptic_pub_->publish(still);
            haptic_level_ = 0.0;
        }
        {
            std::lock_guard<std::mutex> status_lock(status_mutex_);
            yaw_deg_ = NAN;  // nothing from the last session lingers on the panel
            lead_mm_ = 0.0;
            rot_lead_deg_ = 0.0;
            rotation_ = "-";
            speed_mps_ = NAN;
            fine_ = "-";
            position_ = "-";
            pivot_now_m_ = NAN;
            force_n_ = NAN;
            push_capped_ = false;
        }
        if (!was_active && !restore_) {
            if (!starting_) {
                return {true, "teleop was not running"};
            }
            set_state("idle", why, level);
            return {true, "start aborted"};
        }
        set_state("stopping", why, level);
        send_feedback(TeleopFeedback::STOPPED, why);
        const auto measured = fresh_measured_ee();
        if (measured) {
            publish_equilibrium(*measured);
        } else {
            RCLCPP_WARN(get_logger(),
                        "No fresh robot state at stop - the equilibrium is left "
                        "where it was.");
        }
        if (!restore_) {
            set_state("idle", why, level);
            return {true, "teleop stopped"};
        }
        wait_speed();  // a speed change still in flight lands before the restore, not after
        const auto [ok, reason] = apply_params(*restore_);
        restore_.reset();
        if (!ok) {
            RCLCPP_ERROR(get_logger(), "Teleop stopped, but the gains were NOT restored (%s).",
                         reason.c_str());
            set_state("idle", why + " - gains NOT restored: " + reason, DiagnosticStatus::WARN);
            return {true, "teleop stopped, but the gains were NOT restored: " + reason};
        }
        set_state("idle", why, level);
        return {true, "teleop stopped, gains restored"};
    }

    // ── the loop ────────────────────────────────────────────────────────

    void tick()
    {
        if (!active_) {
            return;
        }
        std::lock_guard<std::mutex> lock(control_mutex_);
        if (!active_ || !session_) {
            return;
        }
        const std::string other = other_writer();
        if (!other.empty()) {
            yield_to(other);
            return;
        }
        const auto measured = fresh_measured_ee();
        int buzz_joint = 0;
        const double buzz_nm = buzz_level(&buzz_joint);
        if (buzz_nm > params_.buzz_stop_nm) {
            char why[160];
            std::snprintf(why, sizeof(why),
                          "buzz: J%d %.2f Nm rms above 20 Hz (stop at %.2f Nm) - teleop stopped",
                          buzz_joint + 1, buzz_nm, params_.buzz_stop_nm);
            stop_from_tick(measured, why);
            return;
        }
        Command c;
        if (!measured) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Robot state stale on %s.",
                                 params_.state_topic.c_str());
            c = session_->interrupt("robot state stale");
            publish_swivel(0.0);
        } else {
            const auto joints = fresh_joints();
            const teleop_law::Veto veto = [&](const tf2::Transform &eq) -> std::string {
                if (!joints) {
                    return "no joint state to check the joint limits against";
                }
                std::string no =
                    tracking_law::joint_limit_veto(joints->first, joints->second, eq, *measured,
                                                   joint_cfg_, k_pos_axes_, k_rot_axes_);
                // The shared veto speaks to TRACK's operator.
                const auto hint = no.find(" - move the marker");
                if (hint != std::string::npos) {
                    no = no.substr(0, hint) + " - move the hand back";
                }
                return no;
            };
            session_->set_pivot(pivot_m_.load());  // the law applies it with the grip released
            const tf2::Vector3 contact = contact_force();
            session_->set_force(force_now(contact));
            c = session_->tick(latest_input(), *measured, veto);
            send_haptic(contact.length());
            if (c.act != Command::Act::kNone) {
                publish_equilibrium(c.eq);
            }
            if (c.target_raw) {
                publish_pose(*target_raw_pub_, *c.target_raw);
            }
            if (c.gripper != Command::Gripper::kNone) {
                send_hand(c.gripper == Command::Gripper::kClose);
            } else {
                follow_jog(c.gripper_jog);
            }
            // A held (rotation only): stiffer in translation, so friction
            // leaves the TCP less far off; the operator's back at the unlock.
            const bool locked = session_->position_locked();
            if (locked != stiff_ && params_.lock_k_pos > 0.0) {
                stiff_ = locked;
                if (locked) {
                    stiff_in_force_ = true;  // the cap counts it now; softer only once it is
                }
                const double k = params_.lock_k_pos;
                set_stiffness(locked ? tf2::Vector3(std::max(k_pos_axes_.x(), k),
                                                    std::max(k_pos_axes_.y(), k),
                                                    std::max(k_pos_axes_.z(), k))
                                     : k_pos_axes_);
            }
            if (c.speed_mps) {
                set_speed(*c.speed_mps);
            }
            // Every tick, zero included: the controller lets a rate count
            // only while fresh, so a stopped node stops the elbow too.
            publish_swivel(c.swivel_rps);
            if (c.episode_toggle) {
                // The panel runs EPISODE and answers on ~/feedback itself.
                episode_pub_->publish(std_msgs::msg::Empty());
            }
            if (c.fault && c.event != Command::Event::kNone) {
                RCLCPP_WARN(get_logger(), "%s", c.reason.c_str());  // once per fault
            }
            std::lock_guard<std::mutex> status_lock(status_mutex_);
            lead_mm_ = c.act == Command::Act::kPublish
                           ? (c.eq.getOrigin() - measured->getOrigin()).length() * 1000.0
                           : 0.0;
            rot_lead_deg_ =
                c.act == Command::Act::kPublish
                    ? teleop_law::angle_between(measured->getRotation(), c.eq.getRotation()) *
                          180.0 / M_PI
                    : 0.0;
        }
        report(c);
    }

    // A fault reason stays on ~/status until the mode moves on or the arm is
    // driven again, so a one-tick glitch is still on the panel's banner.
    void report(const Command &c)
    {
        if (c.event == Command::Event::kSpeedChanged || c.event == Command::Event::kSpeedLimit) {
            char why[64];
            const double v = session_->speed_mps();
            std::snprintf(why, sizeof(why), "%s%.2f m/s",
                          c.event == Command::Event::kSpeedChanged      ? "speed "
                          : v >= params_.speed_levels_mps.back() - 1e-9 ? "fastest: "
                                                                        : "slowest: ",
                          v);
            send_feedback(feedback_code(c.event), why);
        } else if (c.event != Command::Event::kNone) {
            send_feedback(feedback_code(c.event), c.reason);
        }
        const Session::Mode mode = session_->mode();
        if ((mode != last_mode_ || c.act == Command::Act::kPublish) && !c.fault) {
            fault_.clear();
        }
        if (c.fault) {
            fault_ = c.reason;
        }
        last_mode_ = mode;
        {
            std::lock_guard<std::mutex> lock(status_mutex_);
            yaw_deg_ = session_->yaw_rad() * 180.0 / M_PI;
            rotation_ = session_->rotation_locked() ? "locked" : "on";
            speed_mps_ = session_->speed_mps();
            fine_ = session_->fine() ? "on" : "off";
            position_ = session_->position_locked() ? "locked" : "on";
            pivot_now_m_ = session_->pivot_m();
            push_capped_ = session_->push_capped();
        }
        const std::string reason = !fault_.empty() ? fault_ : c.reason;
        set_state(mode_name(mode), reason,
                  fault_.empty() ? DiagnosticStatus::OK : DiagnosticStatus::WARN);
    }

    // ── the elbow ───────────────────────────────────────────────────────

    void publish_swivel(double rps)
    {
        std_msgs::msg::Float64 m;
        m.data = rps;
        swivel_pub_->publish(m);
        std::lock_guard<std::mutex> lock(status_mutex_);
        swivel_rps_ = rps;
    }

    // ── force ───────────────────────────────────────────────────────────

    // The external force since the tare, filtered: the arm's push on the
    // world, N, base frame. A gripper result re-tares first.
    tf2::Vector3 contact_force()
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (retare_.exchange(false)) {
            force_tare_ = force_filt_;
        }
        return force_filt_ - force_tare_;
    }

    // What the law needs this tick. The stiffness is the higher one while
    // the A-hold's may still be in force, so the cap never counts on a
    // softer spring than the controller has.
    teleop_law::Force force_now(const tf2::Vector3 &contact) const
    {
        teleop_law::Force f;
        f.k_pos_tool = k_pos_axes_;
        if (stiff_in_force_ && params_.lock_k_pos > 0.0) {
            const double k = params_.lock_k_pos;
            f.k_pos_tool = tf2::Vector3(std::max(k_pos_axes_.x(), k), std::max(k_pos_axes_.y(), k),
                                        std::max(k_pos_axes_.z(), k));
        }
        f.max_push_n = max_push_n_.load();
        f.push_fine_only = push_fine_only_.load();
        f.stop_n = force_stop_n_.load();
        f.contact_n = contact;
        return f;
    }

    // The right controller's vibration: 0 under haptic_from_n, rising to 1
    // at the push cap (or 15 N with the cap off). 20 Hz while there is any,
    // and one 0 when it ends.
    void send_haptic(double force_n)
    {
        const double from = haptic_from_n_.load();
        const double cap = max_push_n_.load();
        const double full = cap > from ? cap : std::max(from + 1.0, 15.0);
        const double level =
            std::isfinite(force_n) ? std::clamp((force_n - from) / (full - from), 0.0, 1.0) : 0.0;
        const int every = std::max(1, static_cast<int>(std::lround(0.05 / params_.period_s)));
        const bool due = ++haptic_ticks_ >= every;
        if ((level > 0.0 && due) || (level == 0.0 && haptic_level_ > 0.0)) {
            std_msgs::msg::Float64 m;
            m.data = level;
            haptic_pub_->publish(m);
            haptic_ticks_ = 0;
            haptic_level_ = level;
        }
        std::lock_guard<std::mutex> lock(status_mutex_);
        force_n_ = force_n;
    }

    // ── the speed ───────────────────────────────────────────────────────

    // The stick's new top speed: the controller's slew, rotation in
    // proportion. Asynchronous, so the tick never waits on the controller.
    // Under control_mutex_, from the tick.
    void set_speed(double mps)
    {
        // Rotation in proportion, up to what the controller accepts.
        const double rps =
            std::min(kControllerSlewRpsMax, params_.slew_rps * mps / params_.slew_mps);
        auto done = [this, mps](std::shared_future<rcl_interfaces::msg::SetParametersResult> f) {
            const auto result = f.get();
            if (!result.successful) {
                RCLCPP_WARN(get_logger(), "The controller refused the speed %.2f m/s: %s", mps,
                            result.reason.c_str());
            }
        };
        std::lock_guard<std::mutex> lock(speed_mutex_);
        speed_future_ =
            param_client_->set_parameters_atomically({rclcpp::Parameter("setpoint_slew_mps", mps),
                                                      rclcpp::Parameter("setpoint_slew_rps", rps)},
                                                     done);
    }

    // The translational stiffness, without waiting. In the same queue as the
    // speed (one client, served in order), so STOP's restore comes after it.
    void set_stiffness(const tf2::Vector3 &k)
    {
        const bool soft = !stiff_;
        auto done = [this, soft](std::shared_future<rcl_interfaces::msg::SetParametersResult> f) {
            const auto result = f.get();
            if (!result.successful) {
                RCLCPP_WARN(get_logger(), "The controller refused the stiffness: %s",
                            result.reason.c_str());
            } else if (soft) {
                stiff_in_force_ = false;
            }
        };
        std::lock_guard<std::mutex> lock(speed_mutex_);
        speed_future_ = param_client_->set_parameters_atomically(
            {rclcpp::Parameter("k_pos_tool", std::vector<double>{k.x(), k.y(), k.z()})}, done);
    }

    // Waits (at most profile_timeout_s) for a speed change in flight.
    void wait_speed()
    {
        std::shared_future<rcl_interfaces::msg::SetParametersResult> pending;
        {
            std::lock_guard<std::mutex> lock(speed_mutex_);
            pending = speed_future_;
            speed_future_ = {};
        }
        if (pending.valid()) {
            pending.wait_for(std::chrono::duration<double>(params_.profile_timeout_s));
        }
    }

    // ── the Franka Hand ─────────────────────────────────────────────────

    // Close (a grasp at any width) or open, without waiting. A goal still in
    // flight is cancelled first: one goal at a time, the newest press wins.
    // Under control_mutex_, from the tick.
    void send_hand(bool close)
    {
        send_hand_goal(close, params_.open_width_m, params_.open_speed_mps, false);
    }

    // A grasp (close), or a move to `width` at `speed`; a jog's move ends
    // quietly, wherever it ends.
    void send_hand_goal(bool close, double width, double speed, bool jog)
    {
        std::lock_guard<std::mutex> lock(hand_mutex_);
        send_hand_goal_locked(close, width, speed, jog);
    }

    // The left grip's jog, every tick: while the stick is over and no move
    // is in flight, one short move from where the fingers are, of up to
    // teleop_gripper_jog_step_m in proportion to the push. Nothing queues:
    // at rest, only the step in flight finishes. Never a cancel: the Franka
    // Hand takes over a second to honour one, and the fingers run on
    // meanwhile. A step that ends short (a part, or the Hand refusing) holds
    // the fingers where they are until the stick has been back at rest.
    void follow_jog(double rate)
    {
        constexpr double kJogMinStepM = 0.001;  // a step shorter than this is the end of travel
        std::lock_guard<std::mutex> lock(hand_mutex_);
        if (rate == 0.0) {
            jog_stalled_ = false;
            return;
        }
        const bool known = std::isfinite(hand_width_) &&
                           std::chrono::steady_clock::now() - hand_width_arrival_ < 1s;
        if (jog_stalled_ || !known || hand_state_ == "moving") {
            return;
        }
        const double width = hand_jogging_ && std::isfinite(hand_feedback_width_)
                                 ? hand_feedback_width_
                                 : hand_width_;
        const double to = std::clamp(width + rate * params_.jog_step_m, 0.0, params_.open_width_m);
        if (std::abs(to - width) >= kJogMinStepM) {
            send_hand_goal_locked(false, to, params_.open_speed_mps, true);
        }
    }

    void send_hand_goal_locked(bool close, double width, double speed, bool jog)
    {
        cancel_hand_locked();
        const uint64_t id = ++hand_id_;
        hand_closing_ = close;
        hand_jogging_ = jog;
        hand_feedback_width_ = NAN;
        auto &client = close ? static_cast<rclcpp_action::ClientBase &>(*grasp_client_)
                             : static_cast<rclcpp_action::ClientBase &>(*move_client_);
        if (!client.action_server_is_ready()) {
            if (jog) {
                jog_stall_locked("the Franka Hand is not answering");
                return;
            }
            hand_state_ = "failed";
            send_feedback(TeleopFeedback::GRIPPER_FAILED,
                          "the Franka Hand is not answering on " +
                              (close ? params_.grasp_action : params_.move_action));
            return;
        }
        hand_state_ = "moving";
        if (close) {
            Grasp::Goal goal;
            goal.width = 0.0;  // teleop does not know the part: any width counts
            goal.speed = params_.grasp_speed_mps;
            goal.force = params_.grasp_force_n;
            goal.epsilon.inner = params_.grasp_epsilon_inner_m;
            goal.epsilon.outer = params_.grasp_epsilon_outer_m;
            rclcpp_action::Client<Grasp>::SendGoalOptions opts;
            opts.goal_response_callback = [this, id](auto handle) {
                on_hand_goal(id, handle ? std::static_pointer_cast<void>(handle) : nullptr,
                             [this, handle]() { grasp_client_->async_cancel_goal(handle); });
            };
            opts.feedback_callback = [this, id](auto, const auto feedback) {
                on_hand_width(id, feedback->current_width);
            };
            opts.result_callback = [this, id](const auto &r) {
                on_hand_result(id, r.code, r.result && r.result->success,
                               r.result ? r.result->error : std::string());
            };
            grasp_client_->async_send_goal(goal, opts);
        } else {
            Move::Goal goal;
            goal.width = width;
            goal.speed = speed;
            rclcpp_action::Client<Move>::SendGoalOptions opts;
            opts.goal_response_callback = [this, id](auto handle) {
                on_hand_goal(id, handle ? std::static_pointer_cast<void>(handle) : nullptr,
                             [this, handle]() { move_client_->async_cancel_goal(handle); });
            };
            opts.feedback_callback = [this, id](auto, const auto feedback) {
                on_hand_width(id, feedback->current_width);
            };
            opts.result_callback = [this, id](const auto &r) {
                on_hand_result(id, r.code, r.result && r.result->success,
                               r.result ? r.result->error : std::string());
            };
            move_client_->async_send_goal(goal, opts);
        }
    }

    // A jog that could not go on: the fingers stay where they are, said in
    // the log and on the panel, never buzzed; the next jog after the stick
    // rests starts from the width they report.
    void jog_stall_locked(const std::string &why)
    {
        hand_state_ = "jogged";
        jog_stalled_ = true;
        RCLCPP_INFO(get_logger(), "The Hand's jog stopped: %s", why.c_str());
    }

    // STOP, a buzz stop, the controller leaving ACTIVE, a yield: a goal in
    // flight is cancelled, which stops the fingers where they are.
    void cancel_hand()
    {
        std::lock_guard<std::mutex> lock(hand_mutex_);
        cancel_hand_locked();
    }

    void cancel_hand_locked()
    {
        if (hand_cancel_) {
            try {
                hand_cancel_();
            } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
                // it ended between its result and its reply here: nothing to stop
            }
            hand_cancel_ = nullptr;
            hand_state_ = "stopped";
        } else if (hand_state_ == "moving") {
            hand_state_ = "stopped";  // its reply, when it comes, is cancelled then
        }
        ++hand_id_;  // replies to anything sent before are now stale
    }

    void on_hand_goal(uint64_t id, const std::shared_ptr<void> &accepted,
                      std::function<void()> cancel)
    {
        std::lock_guard<std::mutex> lock(hand_mutex_);
        if (id != hand_id_) {
            if (accepted) {
                try {
                    cancel();  // superseded or stopped while it was being sent
                } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
                    // already over
                }
            }
            return;
        }
        if (!accepted) {
            if (hand_jogging_) {
                jog_stall_locked("the Franka Hand refused the jog");
                return;
            }
            hand_state_ = "failed";
            send_feedback(TeleopFeedback::GRIPPER_FAILED, "the Franka Hand refused the goal");
            return;
        }
        hand_cancel_ = std::move(cancel);
    }

    void on_hand_width(uint64_t id, double width)
    {
        std::lock_guard<std::mutex> lock(hand_mutex_);
        if (id == hand_id_) {
            hand_feedback_width_ = width;
        }
    }

    void on_hand_result(uint64_t id, rclcpp_action::ResultCode code, bool success,
                        const std::string &error)
    {
        std::lock_guard<std::mutex> lock(hand_mutex_);
        if (id != hand_id_) {
            return;  // superseded or stopped: the newer goal or the STOP reports
        }
        hand_cancel_ = nullptr;
        if (code == rclcpp_action::ResultCode::CANCELED) {
            hand_state_ = "stopped";
            return;
        }
        if (hand_jogging_) {
            if (code != rclcpp_action::ResultCode::SUCCEEDED || !success) {
                jog_stall_locked("the jog ended short: " + error);
            } else {
                hand_state_ = "jogged";
            }
            return;
        }
        if (code != rclcpp_action::ResultCode::SUCCEEDED || !success) {
            hand_state_ = "failed";
            send_feedback(TeleopFeedback::GRIPPER_FAILED,
                          error.empty() ? std::string("the Franka Hand did not finish") : error);
            return;
        }
        // A part picked up or let go changes the load the estimate reads.
        retare_ = true;
        if (!hand_closing_) {
            hand_state_ = "open";
            send_feedback(TeleopFeedback::GRIPPER_OPENED, "");
            return;
        }
        // Closed on something, or on nothing: the last width it reported.
        const double width =
            std::isfinite(hand_feedback_width_) ? hand_feedback_width_ : hand_width_;
        if (std::isfinite(width) && width < params_.grasp_empty_m) {
            hand_state_ = "empty";
            char why[64];
            std::snprintf(why, sizeof(why), "closed on nothing (%.1f mm)", width * 1000.0);
            send_feedback(TeleopFeedback::GRIPPER_EMPTY, why);
            return;
        }
        hand_state_ = "closed";
        char why[64];
        std::snprintf(why, sizeof(why), "holding at %.1f mm", width * 1000.0);
        send_feedback(TeleopFeedback::GRIPPER_CLOSED, why);
    }

    // Ends teleop from inside tick(), holding where the arm is. The gain
    // restore needs the lock this tick holds; the status timer finishes it.
    void stop_from_tick(const std::optional<tf2::Transform> &measured, const std::string &why)
    {
        RCLCPP_WARN(get_logger(), "Stopping teleop: %s", why.c_str());
        if (measured) {
            publish_equilibrium(*measured);
        }
        active_ = false;
        pending_reason_ = why;
        stop_pending_ = true;
        set_state("stopping", why, DiagnosticStatus::WARN);
    }

    // Another node writes the equilibrium now: a start from the command
    // line, or a START that raced this one. A hold or a gain restore from
    // here would fight it, so teleop just stops: it publishes nothing and
    // leaves the gains to that node. Under control_mutex_, from the tick.
    void yield_to(const std::string &other)
    {
        const std::string why =
            other + " - teleop stopped, publishing nothing and leaving the gains to it";
        RCLCPP_ERROR(get_logger(), "%s", why.c_str());
        active_ = false;
        session_.reset();
        restore_.reset();
        cancel_hand();
        {
            std::lock_guard<std::mutex> lock(status_mutex_);
            yaw_deg_ = NAN;
            lead_mm_ = 0.0;
            rot_lead_deg_ = 0.0;
            rotation_ = "-";
        }
        send_feedback(TeleopFeedback::STOPPED, why);
        set_state("idle", why, DiagnosticStatus::ERROR);
    }

    // Empty, or which other node is writing the equilibrium. TRACK is busy
    // in any state but idle (it also holds gains of its own); GRIP while a
    // grip or place runs. A status left behind by a node that has since
    // died does not count: its topic then has no publisher.
    std::string other_writer()
    {
        std::map<std::string, std::string> states;
        {
            std::lock_guard<std::mutex> lock(others_mutex_);
            states = other_state_;
        }
        const std::string &track = states[params_.track_status_topic];
        const std::string &grip = states[params_.grip_status_topic];
        const struct
        {
            const std::string &topic;
            const char *name;
            bool busy;
        } others[] = {
            {params_.track_status_topic, "TRACK", !track.empty() && track != "idle"},
            {params_.grip_status_topic, "GRIP", grip == "busy"},
        };
        for (const auto &o : others) {
            if (o.busy && count_publishers(o.topic) > 0) {
                return std::string(o.name) + " is running (" + o.topic + ": " + states[o.topic] +
                       ")";
            }
        }
        return {};
    }

    void send_feedback(uint8_t event, const std::string &reason)
    {
        TeleopFeedback msg;
        msg.header.stamp = get_clock()->now();
        msg.event = event;
        msg.reason = reason;
        feedback_pub_->publish(msg);
    }

    void publish_equilibrium(const tf2::Transform &pose) { publish_pose(*eq_pub_, pose); }

    void publish_pose(rclcpp::Publisher<geometry_msgs::msg::PoseStamped> &pub,
                      const tf2::Transform &pose)
    {
        geometry_msgs::msg::PoseStamped msg;
        msg.header.stamp = get_clock()->now();
        msg.header.frame_id = params_.base_frame;
        // The controller drops any pose whose |q| is outside 1.0 +/- 0.1.
        tf2::Transform normalised = pose;
        normalised.setRotation(pose.getRotation().normalized());
        tf2::toMsg(normalised, msg.pose);
        pub.publish(msg);
    }

    // ── ~/status ────────────────────────────────────────────────────────

    // Published at once when the state or level changes, so the panel's
    // banner never lags a fault; a new reason alone rides the 5 Hz timer, or
    // a clamp whose reason quotes a live distance would publish at 100 Hz.
    void set_state(const std::string &state, const std::string &reason, uint8_t level)
    {
        {
            std::lock_guard<std::mutex> lock(status_mutex_);
            const bool changed = state_ != state || level_ != level;
            state_ = state;
            reason_ = reason;
            level_ = level;
            if (!changed) {
                return;
            }
        }
        publish_status();
    }

    void publish_status()
    {
        const double input_age = latest_input().age_s;  // the age the gate judges
        const double buzz = buzz_level();
        std::string hand;
        double width = NAN;
        {
            std::lock_guard<std::mutex> lock(hand_mutex_);
            hand = hand_state_;
            width = hand_width_;
        }

        std::lock_guard<std::mutex> lock(status_mutex_);
        DiagnosticStatus msg;
        msg.level = level_;
        msg.name = get_name();
        msg.message = reason_.empty() ? state_ : state_ + " - " + reason_;
        auto add = [&msg](const std::string &key, const std::string &value) {
            diagnostic_msgs::msg::KeyValue kv;
            kv.key = key;
            kv.value = value;
            msg.values.push_back(kv);
        };
        auto num = [](double v, int decimals) {
            char buf[32];
            std::snprintf(buf, sizeof(buf), "%.*f", decimals, v);
            return std::string(buf);
        };
        add("state", state_);
        add("reason", reason_);
        add("input_age_s", num(input_age, 3));
        add("yaw_deg", num(yaw_deg_, 1));
        add("lead_mm", num(lead_mm_, 1));
        add("rot_lead_deg", num(rot_lead_deg_, 1));
        add("rotation", rotation_);
        add("gripper", hand);
        add("width_mm", std::isfinite(width) ? num(width * 1000.0, 1) : "-");
        add("buzz_nm", num(buzz, 2));
        add("scale", num(params_.scale, 2));
        add("slew_mps", num(params_.slew_mps, 3));
        add("speed_mps", std::isfinite(speed_mps_) ? num(speed_mps_, 3) : "-");
        add("speed_min_mps", num(params_.speed_levels_mps.front(), 3));
        add("speed_max_mps", num(params_.speed_levels_mps.back(), 3));
        add("fine", fine_);
        add("swivel_rps", num(swivel_rps_, 2));
        add("position", position_);
        // In force during a session (a new one waits for the grip's release), else as set.
        add("pivot_mm",
            num((std::isfinite(pivot_now_m_) ? pivot_now_m_ : pivot_m_.load()) * 1000.0, 0));
        add("force_n", std::isfinite(force_n_) ? num(force_n_, 1) : "-");
        // The cap cutting now (0 when off, or fine-only and not fine or A held).
        add("push_cap_n", num(push_capped_ ? max_push_n_.load() : 0.0, 0));
        add("max_push_n", num(max_push_n_.load(), 0));
        add("push_fine_only", push_fine_only_.load() ? "true" : "false");
        add("force_stop_n", num(force_stop_n_.load(), 0));
        status_pub_->publish(msg);
    }

    // ── state ───────────────────────────────────────────────────────────

    Params params_;
    tracking_law::Config joint_cfg_;
    std::mutex control_mutex_;  // serialises STOP against the tick; guards restore_
    std::optional<std::vector<rclcpp::Parameter>> restore_;

    rclcpp::CallbackGroup::SharedPtr srv_group_;
    rclcpp::CallbackGroup::SharedPtr stop_group_;
    rclcpp::CallbackGroup::SharedPtr param_group_;
    rclcpp::CallbackGroup::SharedPtr tick_group_;
    rclcpp::CallbackGroup::SharedPtr hand_group_;

    rclcpp::Subscription<XrInput>::SharedPtr input_sub_;
    rclcpp::Subscription<franka_msgs::msg::FrankaRobotState>::SharedPtr state_sub_;
    rclcpp::Subscription<lifecycle_msgs::msg::TransitionEvent>::SharedPtr transition_sub_;
    std::vector<rclcpp::Subscription<DiagnosticStatus>::SharedPtr> other_subs_;
    std::mutex others_mutex_;
    std::map<std::string, std::string> other_state_;  // status topic -> its last state
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr eq_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_raw_pub_;
    rclcpp::Publisher<DiagnosticStatus>::SharedPtr status_pub_;
    rclcpp::Publisher<TeleopFeedback>::SharedPtr feedback_pub_;
    rclcpp::AsyncParametersClient::SharedPtr param_client_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr swivel_pub_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr episode_pub_;
    std::atomic<double> pivot_m_{0.0};      // A held: the pivot, as the panel last set it
    std::atomic<double> max_push_n_{15.0};  // the force settings, as the panel last set them
    std::atomic<bool> push_fine_only_{false};
    std::atomic<double> force_stop_n_{0.0};
    std::atomic<double> haptic_from_n_{5.0};
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr haptic_pub_;
    int haptic_ticks_{0};       // the tick's: since the last haptic message
    double haptic_level_{0.0};  // the tick's: the last level sent
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr pivot_cb_;
    std::mutex speed_mutex_;  // guards speed_future_: the tick sets it, STOP waits on it
    std::shared_future<rcl_interfaces::msg::SetParametersResult> speed_future_;
    rclcpp::Client<ListControllers>::SharedPtr list_client_;
    rclcpp::Service<Trigger>::SharedPtr start_srv_;
    rclcpp::Service<Trigger>::SharedPtr stop_srv_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr status_timer_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr width_sub_;
    rclcpp_action::Client<Grasp>::SharedPtr grasp_client_;
    rclcpp_action::Client<Move>::SharedPtr move_client_;

    // The Franka Hand. hand_id_ names the newest goal; replies to older ones
    // are ignored. hand_cancel_ cancels the goal in flight once it is known.
    std::mutex hand_mutex_;
    uint64_t hand_id_{0};
    bool hand_closing_{false};
    bool hand_jogging_{false};  // the goal in flight is the left grip's jog
    bool jog_stalled_{false};   // a jog ended short: none until the stick rests
    std::function<void()> hand_cancel_;
    double hand_feedback_width_{NAN};
    double hand_width_{NAN};  // from its joint states
    std::chrono::steady_clock::time_point hand_width_arrival_;
    std::string hand_state_{"unknown"};

    std::mutex input_mutex_;
    std::optional<XrInput> latest_input_;
    std::chrono::steady_clock::time_point latest_input_arrival_;

    std::mutex state_mutex_;
    tf2::Transform latest_ee_;
    tracking_law::BuzzMeter buzz_;
    double buzz_nm_{0.0};
    int buzz_joint_{0};
    bool has_state_{false};
    std::array<double, 7> latest_q_{};
    std::array<double, 7> latest_dq_{};
    bool has_joints_{false};
    tf2::Vector3 force_filt_{0.0, 0.0, 0.0};  // the external force, low-passed
    tf2::Vector3 force_tare_{0.0, 0.0, 0.0};  // its zero: START, then each gripper result
    std::atomic<bool> retare_{false};
    std::chrono::steady_clock::time_point latest_state_arrival_;

    std::atomic<bool> active_{false};
    std::atomic<bool> starting_{false};
    bool start_aborted_{false};
    std::atomic<bool> stop_pending_{false};
    std::string pending_reason_;
    // Tick thread (under control_mutex_), and START before active_ goes true.
    std::optional<Session> session_;
    Session::Mode last_mode_{Session::Mode::kCalibrateX};
    std::string fault_;
    tf2::Vector3 k_pos_axes_{0.0, 0.0, 0.0};
    std::atomic<bool> stiff_in_force_{false};  // the A-hold's may be in force (asked, not undone)
    bool stiff_{false};                        // the A-hold stiffness is in force; the tick's
    tf2::Vector3 k_rot_axes_{0.0, 0.0, 0.0};

    std::mutex status_mutex_;
    std::string state_{"idle"};
    std::string reason_;
    uint8_t level_{DiagnosticStatus::OK};
    double yaw_deg_{NAN};
    double lead_mm_{0.0};
    double rot_lead_deg_{0.0};
    std::string rotation_{"-"};  // on or locked, from the tick; - outside a session
    double speed_mps_{NAN};      // the stick's top speed; NaN outside a session
    std::string fine_{"-"};      // B's fine mode, on or off; - outside a session
    double swivel_rps_{0.0};     // the last swivel rate sent to the controller
    std::string position_{"-"};  // A held: locked (rotation only); on; - outside a session
    double pivot_now_m_{NAN};    // the pivot the law uses; NaN outside a session
    double force_n_{NAN};        // the external force since the tare; NaN outside a session
    bool push_capped_{false};    // the push cap is cutting targets now
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions node_options;
    // Without this get_parameter finds nothing and the yaml is ignored.
    node_options.automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<TeleopNode>(node_options);
    // MUST be multi-threaded: ~/start_teleop blocks on service replies that
    // only another executor thread can deliver.
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
    rclcpp::shutdown();
    return 0;
}
