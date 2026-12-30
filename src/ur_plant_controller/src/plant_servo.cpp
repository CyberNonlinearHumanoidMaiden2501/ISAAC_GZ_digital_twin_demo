// Copyright 2026 Qingyu Geng
//
// plant_servo — the in-plant servo (stage-2 true fix). Replaces the
// gz_ros2_control stack (scaled JTC + JSB) with an in-plant controller
// shaped like the real robot's internal 500 Hz servo:
//
//   FollowJointTrajectory action (same name/type as the old scaled JTC)
//     -> quintic spline interpolation
//     -> 500 Hz PID (joint-side torque, yaml gains; `ros2 param reload`
//        re-reads them)
//     -> motor torque command = joint torque / N (gear ratio from
//        plant_config.yaml actuator.joints.<joint>.N)
//     -> /plant/actuator/<joint>/motor_torque_override (gz; the plugin's
//        motor-shaft torque command input)
//     -> actuator plugin (FOC + flexspline + friction) -> DART
//
// Ground-truth /joint_states is republished from the plugin's
// joint_position / joint_velocity / torque topics.
//
// servo_mode:
//   monitor — full feedback path live, PID runs internally, but
//     motor_torque_override carries NaN (plugin falls back to the
//     JointForceCmd passthrough — the JTC still drives the arm) and every
//     owned topic is published under /plant/servo/ (debug names) so
//     nothing collides with the live gz_ros2_control stack. The action
//     server is NOT created — the old JTC owns that name.
//   active  — motor_torque_override carries the PID motor torque command,
//     the action server binds the real names (T3: after gz_ros2_control is
//     deleted).
//
// TODO (T3 pin list, docs/plan_stage2_realism.md open items):
//   - cancel/preempt result codes: verify against the JTC 4.42.1 source.
//   - OLD_HEADER_TIMESTAMP zero-stamp rule: pin against JTC source.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/vector3d.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <yaml-cpp/yaml.h>

namespace ur_plant_controller
{
namespace
{
constexpr char kActuatorPrefix[] = "/plant/actuator/";
constexpr char kDebugPrefix[] = "/plant/servo/";
constexpr std::size_t kNumJoints = 6;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

/// Rest-to-rest quintic over [0, T]: zero velocity and acceleration at
/// both ends (q0 -> q1, optional nonzero boundary velocities v0/v1).
std::array<double, 6> QuinticCoeffs(double _q0, double _q1, double _v0,
                                    double _v1, double _T)
{
  const double dq = _q1 - _q0;
  return {_q0, _v0, 0.0,
          (20.0 * dq - _T * (8.0 * _v1 + 12.0 * _v0)) / (2.0 * _T * _T * _T),
          (-30.0 * dq + _T * (14.0 * _v1 + 16.0 * _v0)) /
              (2.0 * _T * _T * _T * _T),
          (12.0 * dq - 6.0 * _T * (_v0 + _v1)) /
              (2.0 * _T * _T * _T * _T * _T)};
}
}  // namespace

struct JointFeedback
{
  std::atomic<double> position{0.0};
  std::atomic<double> velocity{0.0};
  std::atomic<double> effort{0.0};  // resolved joint torque (plugin /torque z)
  std::atomic<bool> fresh{false};
  std::atomic<double> lastArrivalSim{0.0};  // node sim-clock seconds
};

/// One quintic segment; per-joint coefficient arrays (segment-local time).
struct Segment
{
  double t0{0.0};
  double t1{0.0};
  std::array<std::array<double, 6>, kNumJoints> c{};
};

struct TrajectoryPlan
{
  rclcpp::Time startTime;
  double endTime{0.0};  // seconds after startTime
  std::vector<Segment> segments;
  std::array<double, kNumJoints> qFinal{};  // holds for degenerate plans
};

class PlantServo : public rclcpp::Node
{
public:
  using FollowJt = control_msgs::action::FollowJointTrajectory;
  using GoalHandle = rclcpp_action::ServerGoalHandle<FollowJt>;

  PlantServo() : Node("plant_servo")
  {
    // --- parameters (all declared, so --params-file / reload work) ---
    joints_ = declare_parameter<std::vector<std::string>>(
        "joints", {"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                   "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"});
    if (joints_.size() != kNumJoints)
    {
      RCLCPP_FATAL(get_logger(), "joints must list exactly %zu joints",
                   kNumJoints);
      throw std::runtime_error("bad joints parameter");
    }
    declare_parameter<std::string>("servo_mode", "monitor");
    declare_parameter<double>("update_rate", 500.0);
    declare_parameter<bool>("accept_goals", true);
    declare_parameter<std::string>("controller_name",
                                   "scaled_joint_trajectory_controller");
    declare_parameter<std::string>("ur_type", "ur5e");
    declare_parameter<double>("staleness_timeout", 0.25);
    declare_parameter<double>("stopped_velocity_tolerance", 0.2);
    declare_parameter<double>("goal_time", 0.0);
    for (const auto &j : joints_)
    {
      declare_parameter("gains." + j, std::vector<double>{0.0, 0.0, 0.0, 0.0});
      declare_parameter("constraints." + j,
                        std::vector<double>{0.2, 0.1});
    }
    LoadLimits();
    LoadControlParams();
    add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &)
        {
          LoadControlParams();  // `ros2 param reload` lands here
          rcl_interfaces::msg::SetParametersResult res;
          res.successful = true;
          return res;
        });

    ConnectGz();

    // --- publishers (names depend on the mode; monitor keeps everything
    // under /plant/servo/ so nothing collides with gz_ros2_control) ---
    const std::string stateTopic =
        IsMonitor() ? std::string(kDebugPrefix) + "joint_states"
                    : "/joint_states";
    pubState_ = create_publisher<sensor_msgs::msg::JointState>(stateTopic, 10);
    const std::string ctrlTopic =
        IsMonitor() ? std::string(kDebugPrefix) + "controller_state"
                    : "/" + controllerName_ + "/controller_state";
    pubCtrlState_ =
        create_publisher<control_msgs::msg::JointTrajectoryControllerState>(
            ctrlTopic, 10);

    // The action server only exists in active mode — in monitor mode the
    // old JTC owns /scaled_joint_trajectory_controller/* (two servers on
    // one action name would split clients between them).
    if (!IsMonitor())
    {
      actionServer_ = rclcpp_action::create_server<FollowJt>(
          this, "/" + controllerName_ + "/follow_joint_trajectory",
          [this](const rclcpp_action::GoalUUID &_uuid,
                 std::shared_ptr<const FollowJt::Goal> _goal)
          { return HandleGoal(_uuid, _goal); },
          [this](std::shared_ptr<GoalHandle> _gh)
          { return HandleCancel(_gh); },
          [this](std::shared_ptr<GoalHandle> _gh)
          { HandleAccepted(_gh); });
    }

    // --- control loop (500 Hz, sim clock) + controller_state (100 Hz) ---
    // create_timer (not create_wall_timer): the node clock follows /clock
    // when use_sim_time is true, so the loop is paced by sim time.
    loopTimer_ = create_timer(
        std::chrono::duration<double>(1.0 / updateRate_),
        [this] { Loop(); });
    stateTimer_ = create_timer(std::chrono::milliseconds(10),
                               [this] { PublishControllerState(); });

    RCLCPP_INFO(get_logger(), "plant_servo up: mode=%s rate=%.0f Hz",
                servoMode_.c_str(), updateRate_);
  }

private:
  bool IsMonitor() const { return servoMode_ == "monitor"; }

  /// Effort/velocity limits and gear ratios from ur_plant_description's
  /// plant_config.yaml (models.<ur_type> table; actuator.joints.<joint>.N).
  /// Fallback: UR5e vendor values and N = 101.
  void LoadLimits()
  {
    const std::vector<double> fallbackEffort{150, 150, 150, 28, 28, 28};
    const std::vector<double> fallbackVel{3.1416, 3.1416, 3.1416,
                                          3.1416, 3.1416, 3.1416};
    std::vector<double> effort = fallbackEffort, vel = fallbackVel;
    std::vector<double> gear(kNumJoints, 101.0);
    try
    {
      const std::string path =
          ament_index_cpp::get_package_share_directory("ur_plant_description") +
          "/config/plant_config.yaml";
      const YAML::Node root = YAML::LoadFile(path);
      const YAML::Node n = root["models"][urType_];
      if (n)
      {
        if (n["effort_limits"] && n["effort_limits"].size() == kNumJoints)
          effort = n["effort_limits"].as<std::vector<double>>();
        if (n["velocity_limits"] && n["velocity_limits"].size() == kNumJoints)
          vel = n["velocity_limits"].as<std::vector<double>>();
      }
      const YAML::Node aj = root["actuator"]["joints"];
      if (aj)
      {
        for (std::size_t j = 0; j < kNumJoints; ++j)
        {
          const YAML::Node jn = aj[joints_[j]];
          if (jn && jn["N"])
            gear[j] = jn["N"].as<double>();
        }
      }
    }
    catch (const std::exception &e)
    {
      RCLCPP_WARN(get_logger(),
                  "plant_config.yaml limits unavailable (%s) — UR5e fallback",
                  e.what());
    }
    for (std::size_t j = 0; j < kNumJoints; ++j)
    {
      cfg_[j].effortLimit = effort[j];
      cfg_[j].velocityLimit = vel[j];
      cfg_[j].gearRatio = gear[j];
    }
  }

  /// Re-read the tunable parameters into cfg_ (startup + param reload).
  void LoadControlParams()
  {
    servoMode_ = get_parameter("servo_mode").as_string();
    updateRate_ = get_parameter("update_rate").as_double();
    acceptGoals_ = get_parameter("accept_goals").as_bool();
    controllerName_ = get_parameter("controller_name").as_string();
    urType_ = get_parameter("ur_type").as_string();
    stalenessTimeout_ = get_parameter("staleness_timeout").as_double();
    stoppedVelTol_ =
        get_parameter("stopped_velocity_tolerance").as_double();
    goalTime_ = get_parameter("goal_time").as_double();
    for (std::size_t j = 0; j < kNumJoints; ++j)
    {
      const auto g = get_parameter("gains." + joints_[j]).as_double_array();
      const auto c =
          get_parameter("constraints." + joints_[j]).as_double_array();
      cfg_[j].p = g[0];
      cfg_[j].i = g[1];
      cfg_[j].d = g[2];
      cfg_[j].iClamp = g[3];
      cfg_[j].trajTol = c[0];
      cfg_[j].goalTol = c[1];
    }
  }

  /// gz-transport: motor_torque_override out, joint state + torque in.
  void ConnectGz()
  {
    for (std::size_t j = 0; j < kNumJoints; ++j)
    {
      const std::string base = std::string(kActuatorPrefix) + joints_[j];
      pubMotorTorque_[j] = gzNode_.Advertise<gz::msgs::Double>(
          base + "/motor_torque_override");
      gzNode_.Subscribe(base + "/joint_position", &PlantServo::OnPosition,
                        this);
      gzNode_.Subscribe(base + "/joint_velocity", &PlantServo::OnVelocity,
                        this);
      gzNode_.Subscribe(base + "/torque", &PlantServo::OnTorque, this);
    }
  }

  /// Joint index from a gz topic name ("/plant/actuator/<joint>/<suffix>").
  int JointIndex(const std::string &_topic, const std::string &_suffix)
  {
    const std::string prefix = kActuatorPrefix;
    if (_topic.rfind(prefix, 0) != 0)
      return -1;
    const std::string body = _topic.substr(prefix.size());
    const auto end = body.rfind("/" + _suffix);
    if (end == std::string::npos)
      return -1;
    const std::string name = body.substr(0, end);
    for (std::size_t j = 0; j < joints_.size(); ++j)
      if (joints_[j] == name)
        return static_cast<int>(j);
    return -1;
  }

  void OnPosition(const gz::msgs::Double &_msg,
                  const gz::transport::MessageInfo &_info)
  {
    const int j = JointIndex(_info.Topic(), "joint_position");
    if (j < 0)
      return;
    fb_[j].position = _msg.data();
    fb_[j].fresh = true;
    const double nowSim = get_clock()->now().seconds();
    fb_[j].lastArrivalSim = nowSim;
    TrackLatency(j, nowSim);
  }

  void OnVelocity(const gz::msgs::Double &_msg,
                  const gz::transport::MessageInfo &_info)
  {
    const int j = JointIndex(_info.Topic(), "joint_velocity");
    if (j >= 0)
      fb_[j].velocity = _msg.data();
  }

  void OnTorque(const gz::msgs::Vector3d &_msg,
                const gz::transport::MessageInfo &_info)
  {
    const int j = JointIndex(_info.Topic(), "torque");
    if (j >= 0)
      fb_[j].effort = _msg.z();  // resolved joint torque
  }

  /// Inter-arrival statistics for the shoulder_pan position stream — the
  /// evidence for the control-path hop-latency risk item (T2 gate). Uses the
  /// node sim clock, like the rest of the control path.
  void TrackLatency(int _j, double _nowSim)
  {
    if (_j != 0)
      return;
    if (lastMsgSim_ > 0.0)
    {
      const double dtMs = (_nowSim - lastMsgSim_) * 1e3;
      if (latN_ == 0 || dtMs < latMin_)
        latMin_ = dtMs;
      if (dtMs > latMax_)
        latMax_ = dtMs;
      latSum_ += dtMs;
      ++latN_;
    }
    lastMsgSim_ = _nowSim;
    if (lastLogSim_ == 0.0)
      lastLogSim_ = _nowSim;
    if (_nowSim - lastLogSim_ >= 10.0 && latN_ > 0)
    {
      RCLCPP_INFO(get_logger(),
                  "gz hop (shoulder_pan position): min %.3f mean %.3f "
                  "max %.3f ms over %d msgs",
                  latMin_, latSum_ / latN_, latMax_, latN_);
      latMin_ = latMax_ = latSum_ = 0.0;
      latN_ = 0;
      lastLogSim_ = _nowSim;
    }
  }

  // ---------------------------------------------------------------- action

  rclcpp_action::GoalResponse HandleGoal(
      const rclcpp_action::GoalUUID &,
      std::shared_ptr<const FollowJt::Goal> _goal)
  {
    if (!acceptGoals_)
      return rclcpp_action::GoalResponse::REJECT;  // activate_joint_controller=false
    const auto &traj = _goal->trajectory;
    if (traj.points.empty())
      return rclcpp_action::GoalResponse::REJECT;
    if (traj.joint_names.size() != kNumJoints)
      return rclcpp_action::GoalResponse::REJECT;
    for (const auto &j : joints_)
      if (std::find(traj.joint_names.begin(), traj.joint_names.end(), j) ==
          traj.joint_names.end())
        return rclcpp_action::GoalResponse::REJECT;
    // Points must be non-decreasing in time (a leading t=0 point is fine —
    // it becomes the plan start; example_move sends one).
    for (std::size_t i = 1; i < traj.points.size(); ++i)
      if (rclcpp::Duration(traj.points[i].time_from_start) <=
          rclcpp::Duration(traj.points[i - 1].time_from_start))
        return rclcpp_action::GoalResponse::REJECT;
    for (const auto &f : fb_)
      if (!f.fresh)
        return rclcpp_action::GoalResponse::REJECT;  // not initialized
    // Zero/unset stamp means "now" — all three clients send stamp 0.
    rclcpp::Time stamp = rclcpp::Time(traj.header.stamp);
    if (stamp.nanoseconds() == 0)
      stamp = get_clock()->now();
    if (lastGoalStamp_.nanoseconds() != 0 && stamp < lastGoalStamp_)
      return rclcpp_action::GoalResponse::REJECT;  // OLD_HEADER_TIMESTAMP
    lastGoalStamp_ = stamp;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse HandleCancel(std::shared_ptr<GoalHandle>)
  {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void HandleAccepted(std::shared_ptr<GoalHandle> _gh)
  {
    // Preempt any in-flight goal. TODO (T3): pin the preempt result code
    // against the JTC 4.42.1 source.
    if (activeGoal_)
    {
      activeGoal_->succeed(
          std::make_shared<FollowJt::Result>(MakeResult(0, "preempted")));
      activeGoal_.reset();
    }
    plan_ = BuildPlan(_gh->get_goal()->trajectory);
    activeGoal_ = _gh;
    // No _gh->execute() here: HandleGoal returns ACCEPT_AND_EXECUTE, so the
    // handle is ALREADY in EXECUTING — an execute() call is an invalid
    // transition ("EXECUTING with event EXECUTE") that kills the goal.
    RCLCPP_INFO(get_logger(), "goal accepted: %zu segment(s), %.1f s",
                plan_->segments.size(), plan_->endTime);
  }

  static FollowJt::Result MakeResult(int _code, const std::string &_msg)
  {
    FollowJt::Result res;
    res.error_code = _code;
    res.error_string = _msg;
    return res;
  }

  /// Build the quintic plan from the goal's points, starting from the
  /// CURRENT state (a leading t=0 point replaces the start — the
  /// example_move pattern). Joint order in the message is remapped to
  /// the canonical joints_ order.
  std::shared_ptr<TrajectoryPlan> BuildPlan(
      const trajectory_msgs::msg::JointTrajectory &_traj)
  {
    auto plan = std::make_shared<TrajectoryPlan>();
    plan->startTime = get_clock()->now();

    std::array<std::size_t, kNumJoints> order{};
    for (std::size_t j = 0; j < kNumJoints; ++j)
      order[j] = static_cast<std::size_t>(
          std::find(_traj.joint_names.begin(), _traj.joint_names.end(),
                    joints_[j]) -
          _traj.joint_names.begin());

    auto posOf = [&](const trajectory_msgs::msg::JointTrajectoryPoint &_p,
                     std::size_t _j) { return _p.positions[order[_j]]; };
    auto velOf = [&](const trajectory_msgs::msg::JointTrajectoryPoint &_p,
                     std::size_t _j) -> double
    {
      return _p.velocities.empty() ? 0.0 : _p.velocities[order[_j]];
    };

    std::array<double, kNumJoints> q0{}, v0{};
    for (std::size_t j = 0; j < kNumJoints; ++j)
    {
      q0[j] = fb_[j].position;  // start from the current state
      v0[j] = 0.0;
    }

    std::size_t start = 0;
    if (!_traj.points.empty() &&
        rclcpp::Duration(_traj.points[0].time_from_start) <=
            rclcpp::Duration::from_seconds(1e-9))
    {
      for (std::size_t j = 0; j < kNumJoints; ++j)
        q0[j] = posOf(_traj.points[0], j);
      start = 1;
    }

    double tPrev = 0.0;
    for (std::size_t i = start; i < _traj.points.size(); ++i)
    {
      const double t1 =
          rclcpp::Duration(_traj.points[i].time_from_start).seconds();
      Segment s;
      s.t0 = tPrev;
      s.t1 = t1;
      for (std::size_t j = 0; j < kNumJoints; ++j)
      {
        const double q1 = posOf(_traj.points[i], j);
        const double v1 = velOf(_traj.points[i], j);
        s.c[j] = QuinticCoeffs(q0[j], q1, v0[j], v1, t1 - tPrev);
        q0[j] = q1;
        v0[j] = v1;
      }
      plan->segments.push_back(s);
      tPrev = t1;
    }
    plan->endTime = tPrev;
    plan->qFinal = q0;  // q0 tracks the last point (or the t=0 start)
    return plan;
  }

  /// Desired state at time `_t` (seconds after the plan start).
  void EvalPlan(const TrajectoryPlan &_plan, double _t,
                std::array<double, kNumJoints> &_q,
                std::array<double, kNumJoints> &_dq)
  {
    if (_plan.segments.empty())
    {
      _q = _plan.qFinal;  // degenerate plan: only a t=0 start point
      _dq.fill(0.0);
      return;
    }
    Segment s = _plan.segments.back();
    for (const auto &seg : _plan.segments)
    {
      s = seg;
      if (_t < seg.t1)
        break;
    }
    double ts = _t - s.t0;
    if (_t > _plan.endTime)
      ts = s.t1 - s.t0;  // hold the final pose
    for (std::size_t j = 0; j < kNumJoints; ++j)
    {
      const auto &c = s.c[j];
      _q[j] = c[0] + c[1] * ts + c[2] * ts * ts + c[3] * ts * ts * ts +
              c[4] * ts * ts * ts * ts + c[5] * ts * ts * ts * ts * ts;
      _dq[j] = c[1] + 2 * c[2] * ts + 3 * c[3] * ts * ts +
               4 * c[4] * ts * ts * ts + 5 * c[5] * ts * ts * ts * ts;
    }
  }

  // ------------------------------------------------------------ main loop

  void Loop()
  {
    const rclcpp::Time now = get_clock()->now();
    const double nowSim = now.seconds();

    // Staleness (sim clock — gz Double messages carry no stamp, so arrival
    // is stamped with the node sim clock). Freeze on stale feedback.
    bool stale = false;
    for (const auto &f : fb_)
      if (!f.fresh || nowSim - f.lastArrivalSim > stalenessTimeout_)
        stale = true;
    if (stale)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "plant feedback stale — holding last effort");
      PublishState(now);
      return;
    }

    // Initialize the hold pose on the first complete sample.
    if (!holdInit_)
    {
      for (std::size_t j = 0; j < kNumJoints; ++j)
        holdPos_[j] = fb_[j].position;
      holdInit_ = true;
      RCLCPP_INFO(get_logger(), "feedback locked; holding current pose");
    }

    // Desired state: goal or hold.
    std::array<double, kNumJoints> qDes{}, dqDes{};
    const bool goalActive = (plan_ != nullptr && activeGoal_ != nullptr &&
                             !activeGoal_->is_canceling());
    if (goalActive)
      EvalPlan(*plan_, (now - plan_->startTime).seconds(), qDes, dqDes);
    else
      qDes = holdPos_;  // dqDes stays zero

    // Cancel → hold the current pose and answer.
    if (activeGoal_ && activeGoal_->is_canceling())
    {
      holdPos_ = lastActual_;
      plan_.reset();
      // TODO (T3): pin the cancel result code against JTC 4.42.1.
      activeGoal_->succeed(
          std::make_shared<FollowJt::Result>(MakeResult(0, "Goal canceled")));
      activeGoal_.reset();
      qDes = holdPos_;
    }

    // PID per joint (joint-side torque), then reflect through the gearbox:
    // the actuator plugin's command boundary is motor-shaft torque (Nm).
    std::array<double, kNumJoints> tauJoint{}, tauMotor{};
    for (std::size_t j = 0; j < kNumJoints; ++j)
    {
      const double q = fb_[j].position;
      const double dq = fb_[j].velocity;
      const double e = qDes[j] - q;
      iState_[j] = std::clamp(iState_[j] + e / updateRate_,
                              -cfg_[j].iClamp, cfg_[j].iClamp);
      tauJoint[j] = std::clamp(cfg_[j].p * e + cfg_[j].i * iState_[j] +
                                   cfg_[j].d * (dqDes[j] - dq),
                               -cfg_[j].effortLimit, cfg_[j].effortLimit);
      tauMotor[j] = tauJoint[j] / cfg_[j].gearRatio;
      lastActual_[j] = q;
    }
    lastDesired_ = qDes;
    lastDesiredVel_ = dqDes;
    lastMotorTorque_ = tauMotor;

    // Motor torque command out: NaN in monitor mode (plugin fallback).
    for (std::size_t j = 0; j < kNumJoints; ++j)
    {
      gz::msgs::Double msg;
      msg.set_data(IsMonitor() ? kNaN : tauMotor[j]);
      pubMotorTorque_[j].Publish(msg);
    }

    // Goal bookkeeping.
    if (activeGoal_ && plan_)
    {
      const double t = (now - plan_->startTime).seconds();
      const std::shared_ptr<GoalHandle> gh = activeGoal_;
      const auto goal = gh->get_goal();
      FollowJt::Feedback fbMsg;
      fbMsg.desired.positions.assign(qDes.begin(), qDes.end());
      fbMsg.actual.positions.assign(lastActual_.begin(), lastActual_.end());
      for (std::size_t j = 0; j < kNumJoints; ++j)
        fbMsg.error.positions.push_back(lastDesired_[j] - lastActual_[j]);
      gh->publish_feedback(std::make_shared<FollowJt::Feedback>(fbMsg));

      // Path tolerance: enforced only when the goal carries one (the
      // three clients send none — JTC behaves the same way).
      bool aborted = false;
      if (!goal->path_tolerance.empty())
      {
        for (std::size_t j = 0; j < kNumJoints; ++j)
          if (std::abs(qDes[j] - lastActual_[j]) >
              goal->path_tolerance[j].position)
          {
            gh->abort(std::make_shared<FollowJt::Result>(MakeResult(
                FollowJt::Result::PATH_TOLERANCE_VIOLATED,
                "Path tolerance violated")));
            aborted = true;
            break;
          }
      }

      if (!aborted && t >= plan_->endTime + goalTime_)
      {
        // Goal tolerance per joint (goal message tolerances win).
        bool atGoal = true;
        for (std::size_t j = 0; j < kNumJoints; ++j)
        {
          const double tol =
              goal->goal_tolerance.empty() ? cfg_[j].goalTol
                                           : goal->goal_tolerance[j].position;
          if (std::abs(qDes[j] - lastActual_[j]) > tol ||
              std::abs(fb_[j].velocity) > stoppedVelTol_)
            atGoal = false;
        }
        const double tolTime =
            rclcpp::Duration(goal->goal_time_tolerance).seconds();
        if (atGoal)
        {
          gh->succeed(std::make_shared<FollowJt::Result>(MakeResult(
              FollowJt::Result::SUCCESSFUL, "Goal reached, success!")));
          plan_.reset();
          activeGoal_.reset();
          holdPos_ = qDes;
        }
        else if (t > plan_->endTime + goalTime_ + tolTime)
        {
          gh->abort(std::make_shared<FollowJt::Result>(MakeResult(
              FollowJt::Result::GOAL_TOLERANCE_VIOLATED,
              "Goal or velocity tolerance violated")));
          plan_.reset();
          activeGoal_.reset();
          holdPos_ = lastActual_;
        }
      }
      if (aborted)
      {
        plan_.reset();
        activeGoal_.reset();
        holdPos_ = lastActual_;
      }
    }

    PublishState(now);
  }

  /// Ground-truth republish: position + velocity from the plugin, effort
  /// from the resolved joint torque.
  void PublishState(const rclcpp::Time &_now)
  {
    if (!holdInit_)
      return;
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = _now;
    msg.name = joints_;
    for (std::size_t j = 0; j < kNumJoints; ++j)
    {
      msg.position.push_back(fb_[j].position);
      msg.velocity.push_back(fb_[j].velocity);
      msg.effort.push_back(fb_[j].effort);
    }
    pubState_->publish(msg);
  }

  void PublishControllerState()
  {
    if (!holdInit_)
      return;
    control_msgs::msg::JointTrajectoryControllerState msg;
    msg.header.stamp = get_clock()->now();
    msg.joint_names = joints_;
    msg.reference.positions.assign(lastDesired_.begin(), lastDesired_.end());
    msg.reference.velocities.assign(lastDesiredVel_.begin(),
                                    lastDesiredVel_.end());
    msg.feedback.positions.assign(lastActual_.begin(), lastActual_.end());
    for (std::size_t j = 0; j < kNumJoints; ++j)
    {
      msg.feedback.velocities.push_back(fb_[j].velocity);
      msg.error.positions.push_back(lastDesired_[j] - lastActual_[j]);
      msg.error.velocities.push_back(lastDesiredVel_[j] - fb_[j].velocity);
      msg.output.effort.push_back(lastMotorTorque_[j]);
    }
    pubCtrlState_->publish(msg);
  }

  // --------------------------------------------------------------- members

  struct JointCfg
  {
    double p{0}, i{0}, d{0}, iClamp{0};
    double trajTol{0.2}, goalTol{0.1};
    double effortLimit{150.0}, velocityLimit{3.1416};
    double gearRatio{101.0};
  };

  // parameters
  std::vector<std::string> joints_;
  std::string servoMode_{"monitor"};
  std::string controllerName_{"scaled_joint_trajectory_controller"};
  std::string urType_{"ur5e"};
  double updateRate_{500.0};
  double stalenessTimeout_{0.25};
  bool acceptGoals_{true};
  double stoppedVelTol_{0.2};
  double goalTime_{0.0};
  std::array<JointCfg, kNumJoints> cfg_{};

  // gz-transport control path
  gz::transport::Node gzNode_;
  std::array<gz::transport::Node::Publisher, kNumJoints> pubMotorTorque_;
  std::array<JointFeedback, kNumJoints> fb_;

  // control state
  std::array<double, kNumJoints> iState_{};
  std::array<double, kNumJoints> holdPos_{};
  std::array<double, kNumJoints> lastDesired_{};
  std::array<double, kNumJoints> lastDesiredVel_{};
  std::array<double, kNumJoints> lastActual_{};
  std::array<double, kNumJoints> lastMotorTorque_{};
  bool holdInit_{false};

  // trajectory state
  std::shared_ptr<TrajectoryPlan> plan_;
  std::shared_ptr<GoalHandle> activeGoal_;
  rclcpp::Time lastGoalStamp_{0, 0, RCL_ROS_TIME};

  // ROS surfaces
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pubState_;
  rclcpp::Publisher<control_msgs::msg::JointTrajectoryControllerState>::
      SharedPtr pubCtrlState_;
  rclcpp_action::Server<FollowJt>::SharedPtr actionServer_;
  rclcpp::TimerBase::SharedPtr loopTimer_;
  rclcpp::TimerBase::SharedPtr stateTimer_;

  // hop-latency stats (shoulder_pan position stream, sim-time seconds)
  double lastMsgSim_{0.0};
  double lastLogSim_{0.0};
  double latMin_{0.0}, latMax_{0.0}, latSum_{0.0};
  int latN_{0};
};
}  // namespace ur_plant_controller

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<ur_plant_controller::PlantServo>());
  }
  catch (const std::exception &e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("plant_servo"), "%s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
