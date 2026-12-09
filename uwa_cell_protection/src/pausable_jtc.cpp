// Copyright 2026 UWA contributors. SPDX-License-Identifier: Apache-2.0
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cctype>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <joint_trajectory_controller/joint_trajectory_controller.hpp>
#include <action_msgs/msg/goal_status_array.hpp>
#include <nlohmann/json.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp_action/create_server.hpp>
#include <realtime_tools/realtime_thread_safe_box.hpp>
#include <std_msgs/msg/string.hpp>

#include "uwa_cell_protection/directional_probe.hpp"
#include "uwa_cell_protection/pause_ramp.hpp"
#include "uwa_cell_protection/probe_brake.hpp"
#include "uwa_cell_protection/srv/get_probe_status.hpp"
#include "uwa_cell_protection/srv/prepare_probe.hpp"

namespace uwa_cell_protection
{
using Json = nlohmann::json;
using GoalID = rclcpp_action::GoalUUID;
// The normal JTC goal tolerance can exceed the permitted probe speed. Use the
// measured near-standstill state for the contact report and return point.
static constexpr double probe_still_joint_velocity_rad_s = 0.005;

enum class ProbeState
{
  Idle, Taring, Ready, Running, Braking, Settling, ForceLimit, TravelExhausted, Canceled,
  MeasurementUnavailable, ControllerError
};

static bool probe_terminal(ProbeState state)
{
  return state >= ProbeState::ForceLimit;
}

static const char * probe_state_name(ProbeState state)
{
  switch (state) {
    case ProbeState::Idle: return "idle";
    case ProbeState::Taring: return "taring";
    case ProbeState::Ready: return "ready";
    case ProbeState::Running: return "running";
    case ProbeState::Braking:
    case ProbeState::Settling: return "braking";
    case ProbeState::ForceLimit: return "force_limit";
    case ProbeState::TravelExhausted: return "travel_exhausted";
    case ProbeState::Canceled: return "canceled";
    case ProbeState::MeasurementUnavailable: return "measurement_unavailable";
    case ProbeState::ControllerError: return "controller_error";
  }
  return "controller_error";
}

struct ProbeRequest
{
  GoalID id{};
  ProbeVector direction{};
  double threshold = 0.0;
};

struct ProbeReport
{
  GoalID id{};
  ProbeState state = ProbeState::Idle;
  double tare_force = missing_probe_value;
  double tare_scatter = missing_probe_value;
  double trigger_force = missing_probe_value;
  double peak_force = 0.0;
  double trigger_stamp = missing_probe_value;
  double brake_stamp = missing_probe_value;
  double stopped_stamp = missing_probe_value;
  double trigger_phase = missing_probe_value;
  double stopped_phase = missing_probe_value;
  ProbeJoints trigger_joints{};
  ProbeJoints stopped_joints{};
  ProbeJoints stopped_command{};
};

class PausableJointTrajectoryController final
  : public joint_trajectory_controller::JointTrajectoryController
{
  using Base = joint_trajectory_controller::JointTrajectoryController;
  using GoalHandle = rclcpp_action::ServerGoalHandle<FollowJTrajAction>;
  std::mutex admission_;
  bool have_command_{false};
  uint64_t generation_{0};
  std::string reason_;
  std::atomic<bool> requested_pause_{false};
  std::atomic<double> factor_report_{1.0};
  std::atomic<double> phase_report_{0.0};
  std::atomic<bool> active_report_{false};
  std::atomic<bool> deactivated_with_goal_{false};
  std::shared_ptr<GoalHandle> retained_goal_;
  std::string retained_uuid_;
  std::string active_uuid_;
  Json recovery_trajectory_;
  std::string recovery_sha_;
  std::string recovery_reserved_uuid_;
  bool recovery_consumed_{true};
  std::string active_recovery_sha_;
  std::atomic<bool> active_recovery_valid_{false};
  double factor_{1.0};
  double acceleration_{0.2};
  double normal_velocity_{0.1};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr pause_subscription_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pause_publisher_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr action_status_;

  using PrepareProbe = srv::PrepareProbe;
  using GetProbeStatus = srv::GetProbeStatus;
  using GoalStatus = action_msgs::msg::GoalStatus;
  std::string probe_prefix_;
  std::array<size_t, 8> probe_interfaces_{};
  rclcpp::Service<PrepareProbe>::SharedPtr prepare_probe_service_;
  rclcpp::Service<GetProbeStatus>::SharedPtr probe_status_service_;
  GoalID probe_reserved_{};  // Protected by admission_.
  GoalID probe_admitted_{};
  bool probe_active_lifecycle_ = false;
  realtime_tools::RealtimeThreadSafeBox<ProbeRequest> probe_request_;
  ProbeRequest probe_request_rt_;
  realtime_tools::RealtimeThreadSafeBox<ProbeReport> probe_status_;
  std::atomic<bool> probe_owned_{false};
  std::atomic<bool> probe_canceled_{false};
  std::atomic<int8_t> probe_action_status_{GoalStatus::STATUS_UNKNOWN};
  ProbeReport probe_;
  ProbeTare probe_tare_;
  ProbeState probe_stop_ = ProbeState::Idle;
  double probe_stamp_ = missing_probe_value;
  std::atomic<double> probe_duration_{0.0};
  ProbeSplineBounds probe_spline_bounds_;
  ProbeBrakeRamp probe_brake_;
  unsigned probe_still_samples_ = 0;
  bool probe_path_sampled_ = false;
  GoalID published_probe_{};
  ProbeState published_probe_state_ = ProbeState::Idle;

  std::array<std::string, 8> probe_interface_names() const
  {
    return {probe_prefix_ + "rtde_sample/device_timestamp",
      probe_prefix_ + "tcp_fts_sensor/force.x", probe_prefix_ + "tcp_fts_sensor/force.y",
      probe_prefix_ + "tcp_fts_sensor/force.z", probe_prefix_ + "tcp_pose/orientation.x",
      probe_prefix_ + "tcp_pose/orientation.y", probe_prefix_ + "tcp_pose/orientation.z",
      probe_prefix_ + "tcp_pose/orientation.w"};
  }

  double probe_interface(size_t index) const
  {
    return state_interfaces_[probe_interfaces_[index]].get_optional(1).value_or(missing_probe_value);
  }

  void prepare_probe(const PrepareProbe::Request & request, PrepareProbe::Response & response)
  {
    const auto & axis = request.direction_base;
    const double norm = std::hypot(axis.x, axis.y, axis.z);
    if (request.goal_id.uuid == GoalID{} || !std::isfinite(norm) || norm <= 0.0 ||
        !std::isfinite(request.force_threshold_n) || request.force_threshold_n <= 0.0) {
      response.message = "A goal UUID, finite direction and positive force threshold are required";
      return;
    }
    std::lock_guard<std::mutex> lock(admission_);
    if (!probe_active_lifecycle_ || active_report_.load() || rt_has_pending_goal_ || probe_owned_.load() ||
        probe_admitted_ != GoalID{}) {
      response.message = "The trajectory controller must be active and idle at the preposition";
      return;
    }
    if (probe_reserved_ == request.goal_id.uuid) {
      response.message = "The probe UUID is already registered";
      return;
    }
    probe_reserved_ = request.goal_id.uuid;
    probe_canceled_ = false;
    probe_action_status_ = GoalStatus::STATUS_UNKNOWN;
    probe_request_.set(ProbeRequest{probe_reserved_, {axis.x / norm, axis.y / norm, axis.z / norm},
      request.force_threshold_n});
    response.success = true;
  }

  void get_probe_status(const GetProbeStatus::Request & request, GetProbeStatus::Response & response)
  {
    std::lock_guard<std::mutex> lock(admission_);
    if (request.goal_id.uuid == GoalID{} || request.goal_id.uuid != probe_reserved_) {
      response.message = "Unknown probe UUID";
      return;
    }
    const auto report = probe_status_.get();
    response.success = true;
    if (report.id != probe_reserved_) {
      response.state = "taring";
      return;
    }
    response.state = probe_state_name(report.state);
    if (report.state == ProbeState::MeasurementUnavailable) {
      response.message = "The probe could not obtain a valid force measurement";
    }
    if (report.state == ProbeState::ControllerError) {
      response.message = "The trajectory controller could not finish the probe";
    }
    response.tare_force_n = report.tare_force;
    response.tare_scatter_n = report.tare_scatter;
    response.trigger_force_n = report.trigger_force;
    response.peak_force_n = report.peak_force;
    response.trigger_device_timestamp = report.trigger_stamp;
    response.brake_started_device_timestamp = report.brake_stamp;
    response.stopped_device_timestamp = report.stopped_stamp;
    response.trigger_phase_s = report.trigger_phase;
    response.stopped_command_phase_s = report.stopped_phase;
    response.trigger_positions = report.trigger_joints;
    response.stopped_positions = report.stopped_joints;
    response.stopped_command_positions = report.stopped_command;
  }

  bool probe_ready(const GoalID & id)
  {
    const auto report = probe_status_.get();
    return report.id == id && report.state == ProbeState::Ready;
  }

  void discard_pending_probe()
  {
    if (probe_reserved_ == GoalID{}) {return;}
    const auto report = probe_status_.get();
    if (report.id != probe_reserved_ || !probe_terminal(report.state)) {
      probe_reserved_ = GoalID{};
      probe_request_.set(ProbeRequest{});
    }
  }

  ProbeSplineBounds probe_spline_bounds(const trajectory_msgs::msg::JointTrajectory & trajectory) const
  {
    ProbeSplineBounds bounds;
    const auto & points = trajectory.points;
    if (!has_position_command_interface_ || has_velocity_command_interface_ ||
      has_acceleration_command_interface_ || has_effort_command_interface_ ||
      interpolation_method_ != joint_trajectory_controller::interpolation_methods::DEFAULT_INTERPOLATION ||
      trajectory.joint_names != params_.joints || points.size() < 2 ||
      rclcpp::Duration(points.front().time_from_start).nanoseconds() != 0) {return bounds;}
    const auto & final = points.back();
    const auto not_zero = [](double value) {return value != 0.0;};
    if (std::any_of(final.velocities.begin(), final.velocities.end(), not_zero) ||
      std::any_of(final.accelerations.begin(), final.accelerations.end(), not_zero)) {return bounds;}

    for (size_t i = 1; i < points.size(); ++i) {
      const auto & left = points[i - 1];
      const auto & right = points[i];
      const double duration = (rclcpp::Duration(right.time_from_start) -
        rclcpp::Duration(left.time_from_start)).seconds();
      if (!bounds.include(duration, left.positions, left.velocities, left.accelerations,
          right.positions, right.velocities, right.accelerations)) {return bounds;}
    }
    bounds.valid = true;
    return bounds;
  }

  // Called only for a registered probe. The normal controller path keeps its own
  // timing, including access to the native speed scaling state.
  bool sample_probe(const ProbeRequest & request)
  {
    if (probe_.id != request.id) {
      probe_ = ProbeReport{};
      probe_.id = request.id;
      probe_.state = ProbeState::Taring;
      probe_tare_ = ProbeTare{};
      probe_stamp_ = missing_probe_value;
      probe_stop_ = ProbeState::Idle;
      probe_brake_ = {};
      probe_still_samples_ = 0;
      probe_path_sampled_ = false;
    }
    if (probe_terminal(probe_.state)) {
      // A force failure can race goal admission after a previously ready tare.
      if (probe_owned_.load()) {request_probe_stop(ProbeState::MeasurementUnavailable);}
      else {return true;}
    }
    if (probe_owned_.load() && probe_.state == ProbeState::Ready) {probe_.state = ProbeState::Running;}
    const double stamp = probe_interface(0);
    const auto sample = probe_sample(stamp, probe_stamp_);
    if (sample == ProbeSample::Repeated) {return false;}
    if (sample == ProbeSample::Invalid) {
      if (std::isfinite(probe_stamp_)) {
        probe_stamp_ = missing_probe_value;
        if (probe_owned_.load()) {request_probe_stop(ProbeState::MeasurementUnavailable);}
        else {probe_.state = ProbeState::MeasurementUnavailable;}
      }
      return false;
    }
    const double projected = probe_force_projection(
      {probe_interface(1), probe_interface(2), probe_interface(3)},
      {probe_interface(4), probe_interface(5), probe_interface(6), probe_interface(7)},
      request.direction);
    if (!std::isfinite(projected)) {
      if (probe_owned_.load()) {request_probe_stop(ProbeState::MeasurementUnavailable);}
      else {probe_.state = ProbeState::MeasurementUnavailable;}
      return true;
    }
    if (probe_.state == ProbeState::Taring && probe_tare_.observe(stamp, projected)) {
      probe_.tare_force = probe_tare_.offset();
      probe_.tare_scatter = probe_tare_.scatter();
      probe_.state = probe_tare_.count >= 5 && probe_.tare_scatter < request.threshold ?
        ProbeState::Ready : ProbeState::MeasurementUnavailable;
    }
    if (probe_owned_.load() && probe_.state >= ProbeState::Running) {
      const double force = probe_.tare_force - projected;
      probe_.peak_force = std::max(probe_.peak_force, force);
      if (probe_.state == ProbeState::Running && force >= request.threshold) {
        probe_.trigger_force = force;
        probe_.trigger_stamp = stamp;
        probe_.trigger_phase = last_probe_command_phase();
        for (size_t i = 0; i < probe_.trigger_joints.size(); ++i) {
          probe_.trigger_joints[i] = joint_state_interface_[0][i].get().get_optional(1)
            .value_or(missing_probe_value);
        }
        request_probe_stop(ProbeState::ForceLimit);
      }
    }
    return true;
  }

  void request_probe_stop(ProbeState reason)
  {
    if (probe_stop_ == ProbeState::Idle) {
      probe_stop_ = reason;
      probe_.state = ProbeState::Braking;
    }
  }

  double last_probe_command_phase() const
  {
    if (!probe_path_sampled_) {return 0.0;}
    return std::clamp(rclcpp::Duration(state_desired_.time_from_start).seconds() +
      update_period_.seconds(), 0.0, probe_duration_.load());
  }

  void publish_probe()
  {
    if ((probe_.id != published_probe_ || probe_.state != published_probe_state_) &&
        probe_status_.try_set(probe_)) {
      published_probe_ = probe_.id;
      published_probe_state_ = probe_.state;
    }
  }

  void close_probe(ProbeState outcome)
  {
    probe_.state = outcome;
    publish_probe();
    probe_owned_ = false;
  }

  void update_probe_result(bool fresh, bool pause, const RealtimeGoalHandlePtr & active)
  {
    const auto terminal_status = probe_action_status_.load();
    if (!active && terminal_status >= GoalStatus::STATUS_SUCCEEDED &&
        terminal_status != GoalStatus::STATUS_SUCCEEDED) {
      close_probe(terminal_status == GoalStatus::STATUS_CANCELED ?
        ProbeState::Canceled : ProbeState::ControllerError);
      return;
    }
    const bool at_endpoint = !active && terminal_status == GoalStatus::STATUS_SUCCEEDED;
    if (!active && !at_endpoint) {return;}
    if (probe_stop_ == ProbeState::Idle && !at_endpoint) {return;}
    if (!fresh && !at_endpoint) {return;}
    const bool frozen = factor_ <= 0.0 && probe_stop_ != ProbeState::Idle;
    if (!frozen && !at_endpoint) {return;}
    probe_.state = ProbeState::Settling;
    if (!fresh) {return;}
    const bool still = std::all_of(state_current_.velocities.begin(), state_current_.velocities.end(),
      [](double velocity) {return std::abs(velocity) <= probe_still_joint_velocity_rad_s;});
    probe_still_samples_ = still ? probe_still_samples_ + 1u : 0u;
    if (probe_still_samples_ < 3) {return;}
    probe_.stopped_stamp = probe_stamp_;
    probe_.stopped_phase = at_endpoint ? probe_duration_.load() : last_probe_command_phase();
    std::copy_n(state_current_.positions.begin(), 6, probe_.stopped_joints.begin());
    std::copy_n(last_commanded_state_.positions.begin(), 6, probe_.stopped_command.begin());
    if (active) {
      // Replace the insertion by a hold at its last checked command before the
      // global pause factor can increase again. Finish the same action goal.
      const auto hold = set_hold_position();
      std::copy_n(probe_.stopped_command.begin(), 6, hold->points[0].positions.begin());
      pending_traj_msg_.reset();
      rt_active_goal_deferred_ = false;
      // Probe ownership excludes trajectory writers until both slots hold this command.
      new_trajectory_msg_.initRT(hold);
      auto result = active->preallocated_result_;
      if (probe_canceled_.load()) {
        active->setCanceled(result);
      } else if (probe_stop_ == ProbeState::MeasurementUnavailable) {
        result->error_code = FollowJTrajAction::Result::PATH_TOLERANCE_VIOLATED;
        active->setAborted(result);
      } else {
        result->error_code = FollowJTrajAction::Result::SUCCESSFUL;
        active->setSucceeded(result);
      }
      rt_active_goal_.writeFromNonRT(RealtimeGoalHandlePtr());
      rt_has_pending_goal_ = false;
      factor_ = pause ? 0.0 : 1.0;
    }
    close_probe(probe_stop_ == ProbeState::Idle ? ProbeState::TravelExhausted : probe_stop_);
  }

  bool rejects_new_motion() const
  {
    return requested_pause_.load(std::memory_order_acquire) || factor_report_.load() < 1.0 - 1e-9;
  }

  bool matches_recovery(const FollowJTrajAction::Goal & goal) const
  {
    if (!requested_pause_.load() || recovery_consumed_ || !recovery_trajectory_.is_object()) {
      return false;
    }
    try {
      const auto & trajectory = goal.trajectory;
      if (trajectory.joint_names != recovery_trajectory_.at("joint_names").get<std::vector<std::string>>() ||
        trajectory.points.size() != recovery_trajectory_.at("points").size()) {return false;}
      for (size_t i = 0; i < trajectory.points.size(); ++i) {
        const auto & actual = trajectory.points[i];
        const auto & expected = recovery_trajectory_.at("points").at(i);
        if (actual.positions != expected.at("positions").get<std::vector<double>>() ||
          actual.velocities != expected.value("velocities", std::vector<double>{}) ||
          actual.accelerations != expected.value("accelerations", std::vector<double>{}) ||
          !actual.effort.empty()) {return false;}
        const double seconds = expected.at("time").get<double>();
        if (!std::isfinite(seconds) || seconds < 0.0) {return false;}
        const int64_t expected_ns = std::llround(seconds * 1e9);
        const int64_t actual_ns = int64_t(actual.time_from_start.sec) * 1000000000LL +
          actual.time_from_start.nanosec;
        if (std::abs(actual_ns - expected_ns) > 1) {return false;}
      }
      return true;
    } catch (const std::exception &) {return false;}
  }

  void command(const std_msgs::msg::String & message)
  {
    try {
      const auto value = Json::parse(message.data);
      if (!value.is_object() || !value.contains("generation") ||
        !value["generation"].is_number_unsigned() || !value.contains("paused") ||
        !value["paused"].is_boolean()) {
        throw std::invalid_argument("generation must be unsigned and paused must be boolean");
      }
      const auto generation = value.at("generation").get<uint64_t>();
      const bool paused = value.at("paused").get<bool>();
      const auto reason = value.value("reason", std::string{});
      Json recovery;
      std::string recovery_sha;
      if (paused && value.contains("recovery_trajectory")) {
        recovery_sha = value.value("recovery_reviewed_sha256", std::string{});
        if (recovery_sha.size() != 64 || !std::all_of(recovery_sha.begin(), recovery_sha.end(),
          [](unsigned char ch) {return std::isxdigit(ch);})) {
          throw std::invalid_argument("Recovery needs its reviewed SHA-256");
        }
        recovery = value.at("recovery_trajectory");
        if (!recovery.is_object()) {throw std::invalid_argument("Recovery trajectory must be an object");}
      }
      std::lock_guard<std::mutex> lock(admission_);
      if (have_command_ && generation <= generation_) {return;}
      if (paused && !requested_pause_.load()) {
        const auto active = *rt_active_goal_.readFromNonRT();
        retained_goal_ = active ? active->gh_ : nullptr;
        retained_uuid_ = retained_goal_ ? rclcpp_action::to_string(retained_goal_->get_goal_id()) : "";
        deactivated_with_goal_ = false;
      }
      generation_ = generation;
      have_command_ = true;
      reason_ = reason;
      if (paused) {
        recovery_reserved_uuid_.clear();
        recovery_trajectory_ = nullptr;
        recovery_sha_.clear();
        recovery_consumed_ = true;
        if (!recovery.is_null()) {
          recovery_trajectory_ = std::move(recovery);
          recovery_sha_ = std::move(recovery_sha);
          recovery_consumed_ = false;
        }
      }
      requested_pause_.store(paused, std::memory_order_release);
    } catch (const std::exception & error) {
      RCLCPP_WARN(get_node()->get_logger(), "Ignored invalid pause command: %s", error.what());
    }
  }

  void publish_status()
  {
    std::lock_guard<std::mutex> lock(admission_);
    bool resumable = !deactivated_with_goal_.load();
    Json value{{"generation", generation_}, {"paused", requested_pause_.load()},
      {"factor", factor_report_.load()}, {"resumable", resumable},
      {"phase_time_s", phase_report_.load()}, {"action_active", active_report_.load()},
      {"reason", reason_}};
    value["recovery_authorized"] = !recovery_consumed_;
    value["active_recovery_sha256"] = active_report_.load() && active_recovery_valid_.load() ?
      active_recovery_sha_ : "";
    if (active_report_.load()) {value["active_goal"] = active_uuid_;}
    std_msgs::msg::String message;
    message.data = value.dump();
    pause_publisher_->publish(message);
  }

public:
  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {
    auto configuration = Base::state_interface_configuration();
    if (!probe_prefix_.empty()) {
      const auto names = probe_interface_names();
      configuration.names.insert(configuration.names.end(), names.begin(), names.end());
    }
    return configuration;
  }

  controller_interface::CallbackReturn on_init() override
  {
    if (Base::on_init() != controller_interface::CallbackReturn::SUCCESS) {
      return controller_interface::CallbackReturn::ERROR;
    }
    acceleration_ = auto_declare<double>("pause_joint_acceleration", 0.2);
    normal_velocity_ = auto_declare<double>("pause_joint_velocity", 0.1);
    probe_prefix_ = auto_declare<std::string>("probe_prefix", "");
    if (!std::isfinite(acceleration_) || acceleration_ <= 0.0 ||
      !std::isfinite(normal_velocity_) || normal_velocity_ <= 0.0) {
      return controller_interface::CallbackReturn::ERROR;
    }
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override
  {
    if (Base::on_configure(state) != controller_interface::CallbackReturn::SUCCESS) {
      return controller_interface::CallbackReturn::ERROR;
    }
    if (!has_position_command_interface_ || has_velocity_command_interface_ ||
      has_acceleration_command_interface_ || has_effort_command_interface_ ||
      params_.allow_trajectory_replacement) {
      RCLCPP_ERROR(get_node()->get_logger(),
        "Pausable JTC requires position-only commands and trajectory replacement disabled");
      return controller_interface::CallbackReturn::ERROR;
    }
    if (!probe_prefix_.empty()) {
      if (dof_ != 6 || !has_velocity_state_interface_) {
        RCLCPP_ERROR(get_node()->get_logger(), "Probe requires six joints with position and velocity state");
        return controller_interface::CallbackReturn::ERROR;
      }
      prepare_probe_service_ = get_node()->create_service<PrepareProbe>("~/prepare_probe",
        [this](PrepareProbe::Request::SharedPtr request, PrepareProbe::Response::SharedPtr response) {
          prepare_probe(*request, *response);
        });
      probe_status_service_ = get_node()->create_service<GetProbeStatus>("~/get_probe_status",
        [this](GetProbeStatus::Request::SharedPtr request, GetProbeStatus::Response::SharedPtr response) {
          get_probe_status(*request, *response);
        });
    }
    // Rebind the nonvirtual base callbacks. A pause never cancels/preempts the
    // existing goal; commands submitted during the pause cannot replace it.
    action_server_.reset();
    action_server_ = rclcpp_action::create_server<FollowJTrajAction>(
      get_node()->get_node_base_interface(), get_node()->get_node_clock_interface(),
      get_node()->get_node_logging_interface(), get_node()->get_node_waitables_interface(),
      std::string(get_node()->get_name()) + "/follow_joint_trajectory",
      [this](const rclcpp_action::GoalUUID & uuid,
      std::shared_ptr<const FollowJTrajAction::Goal> goal) {
        std::lock_guard<std::mutex> lock(admission_);
        if (probe_owned_.load() || probe_admitted_ != GoalID{}) {return rclcpp_action::GoalResponse::REJECT;}
        const bool probe_goal = probe_reserved_ != GoalID{} && uuid == probe_reserved_;
        if (probe_goal && (!probe_active_lifecycle_ || !probe_ready(uuid) || rejects_new_motion())) {
          return rclcpp_action::GoalResponse::REJECT;
        }
        if (rejects_new_motion()) {
          if (!recovery_reserved_uuid_.empty() || !matches_recovery(*goal)) {
            return rclcpp_action::GoalResponse::REJECT;
          }
          const auto response = Base::goal_received_callback(uuid, goal);
          if (response != rclcpp_action::GoalResponse::REJECT) {
            recovery_reserved_uuid_ = rclcpp_action::to_string(uuid);
          }
          return response;
        }
        const auto response = Base::goal_received_callback(uuid, goal);
        if (probe_goal && response != rclcpp_action::GoalResponse::REJECT) {probe_admitted_ = uuid;}
        return response;
      },
      [this](std::shared_ptr<GoalHandle> goal) {
        std::lock_guard<std::mutex> lock(admission_);
        if (probe_owned_.load() && goal->get_goal_id() == probe_reserved_) {
          const auto active = *rt_active_goal_.readFromNonRT();
          if (!active || active->gh_ != goal) {return rclcpp_action::CancelResponse::REJECT;}
          probe_canceled_ = true;
          return rclcpp_action::CancelResponse::ACCEPT;
        }
        if (rclcpp_action::to_string(goal->get_goal_id()) == active_uuid_) {
          if (requested_pause_.load() && active_report_.load()) {deactivated_with_goal_ = true;}
          active_recovery_valid_ = false;
        }
        return Base::goal_cancelled_callback(goal);
      },
      [this](std::shared_ptr<GoalHandle> goal) {
        std::lock_guard<std::mutex> lock(admission_);
        const auto uuid = rclcpp_action::to_string(goal->get_goal_id());
        const bool probe_goal = probe_reserved_ != GoalID{} && goal->get_goal_id() == probe_reserved_;
        const bool admitted_probe = probe_goal && goal->get_goal_id() == probe_admitted_;
        if (probe_goal) {probe_admitted_ = GoalID{};}
        const bool recovery = uuid == recovery_reserved_uuid_ && matches_recovery(*goal->get_goal());
        if (probe_owned_.load() || (probe_goal &&
            (!probe_active_lifecycle_ || !admitted_probe || !probe_ready(goal->get_goal_id()))) ||
            (rejects_new_motion() && !recovery)) {
          auto result = std::make_shared<FollowJTrajAction::Result>();
          result->error_code = FollowJTrajAction::Result::INVALID_GOAL;
          result->error_string = "Software pause received before goal admission completed";
          goal->abort(result);
          return;
        }
        active_uuid_ = uuid;
        // A newly reviewed normal task owns its own lifecycle. A canceled or
        // aborted previous task must not keep its old resumability diagnosis.
        deactivated_with_goal_ = false;
        if (recovery) {
          recovery_consumed_ = true;
          recovery_reserved_uuid_.clear();
          retained_goal_ = goal;
          retained_uuid_ = uuid;
          active_recovery_sha_ = recovery_sha_;
          active_recovery_valid_ = true;
        } else {
          retained_goal_.reset();
          retained_uuid_.clear();
          active_recovery_sha_.clear();
          active_recovery_valid_ = false;
        }
        if (probe_goal) {
          const auto & trajectory = goal->get_goal()->trajectory;
          probe_duration_ = rclcpp::Duration(trajectory.points.back().time_from_start).seconds();
          probe_spline_bounds_ = probe_spline_bounds(trajectory);
          probe_owned_ = true;
        } else {
          // A different valid trajectory may take the arm. Its motion makes a
          // preposition tare obsolete, and remains an ordinary goal.
          discard_pending_probe();
        }
        Base::goal_accepted_callback(goal);
      });
    joint_command_subscriber_.reset();
    joint_command_subscriber_ = get_node()->create_subscription<trajectory_msgs::msg::JointTrajectory>(
      "~/joint_trajectory", rclcpp::SystemDefaultsQoS(),
      [this](const trajectory_msgs::msg::JointTrajectory::SharedPtr message) {
        std::lock_guard<std::mutex> lock(admission_);
        if (!rejects_new_motion() && !probe_owned_.load() && probe_admitted_ == GoalID{}) {
          discard_pending_probe();
          Base::topic_callback(message);
        }
      });
    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    pause_subscription_ = get_node()->create_subscription<std_msgs::msg::String>(
      "~/pause_command", qos, [this](const std_msgs::msg::String & message) {command(message);});
    pause_publisher_ = get_node()->create_publisher<std_msgs::msg::String>("~/pause_status", qos);
    action_status_ = get_node()->create_subscription<action_msgs::msg::GoalStatusArray>(
      "~/follow_joint_trajectory/_action/status", qos,
      [this](const action_msgs::msg::GoalStatusArray & message) {
        std::lock_guard<std::mutex> lock(admission_);
        for (const auto & entry : message.status_list) {
          if (entry.goal_info.goal_id.uuid == probe_reserved_) {probe_action_status_ = entry.status;}
          if (rclcpp_action::to_string(entry.goal_info.goal_id.uuid) == retained_uuid_ &&
            (entry.status == action_msgs::msg::GoalStatus::STATUS_ABORTED ||
            entry.status == action_msgs::msg::GoalStatus::STATUS_CANCELED)) {
            deactivated_with_goal_ = true;
            active_recovery_valid_ = false;
          }
        }
      });
    status_timer_ = get_node()->create_wall_timer(std::chrono::milliseconds(100),
      [this]() {publish_status();});
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
  {
    if (!probe_prefix_.empty()) {
      const auto names = probe_interface_names();
      for (size_t i = 0; i < names.size(); ++i) {
        const auto interface = std::find_if(state_interfaces_.begin(), state_interfaces_.end(),
          [&names, i](const auto & candidate) {return candidate.get_name() == names[i];});
        if (interface == state_interfaces_.end()) {
          RCLCPP_ERROR(get_node()->get_logger(), "Missing probe state interface %s", names[i].c_str());
          return controller_interface::CallbackReturn::ERROR;
        }
        probe_interfaces_[i] = static_cast<size_t>(std::distance(state_interfaces_.begin(), interface));
      }
    }
    factor_ = requested_pause_.load() ? 0.0 : 1.0;
    factor_report_ = factor_;
    active_report_ = false;
    const auto activated = Base::on_activate(state);
    if (!probe_prefix_.empty()) {
      std::lock_guard<std::mutex> lock(admission_);
      probe_active_lifecycle_ = activated == controller_interface::CallbackReturn::SUCCESS;
    }
    return activated;
  }

  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override
  {
    if (requested_pause_.load() && active_report_.load()) {deactivated_with_goal_ = true;}
    active_recovery_valid_ = false;
    active_report_ = false;
    if (!probe_prefix_.empty()) {
      std::lock_guard<std::mutex> lock(admission_);
      probe_active_lifecycle_ = false;
      if (probe_reserved_ != GoalID{}) {
        if (probe_.id != probe_reserved_) {probe_ = ProbeReport{};}
        probe_.id = probe_reserved_;
        if (!probe_terminal(probe_.state)) {probe_.state = ProbeState::ControllerError;}
        probe_status_.set(probe_);
      }
      probe_owned_ = false;
      probe_admitted_ = GoalID{};
      probe_request_.set(ProbeRequest{});
    }
    return Base::on_deactivate(state);
  }

  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override
  {
    const bool paused = requested_pause_.load(std::memory_order_acquire);
    bool probe_sample_fresh = true;
    bool probe_in_progress = false;
    bool probe_request_present = false;
    if (!probe_prefix_.empty()) {
      if (const auto request = probe_request_.try_get()) {probe_request_rt_ = *request;}
      probe_request_present = probe_request_rt_.id != GoalID{};
      if (probe_request_present) {
        probe_sample_fresh = sample_probe(probe_request_rt_);
        probe_in_progress = probe_owned_.load();
        if (probe_in_progress && probe_canceled_.load()) {request_probe_stop(ProbeState::Canceled);}
      }
    }
    const bool probe_braking = probe_in_progress && probe_stop_ != ProbeState::Idle;
    const bool stop = paused || probe_braking;
    const double increment = probe_in_progress && !probe_sample_fresh ? 0.0 : period.seconds();
    double previous = factor_;
    const double factor_before = factor_;
    const auto incoming = *new_trajectory_msg_.readFromRT();
    const auto current = current_trajectory_ ? current_trajectory_->get_trajectory_msg() : nullptr;
    const bool future_incoming = incoming && incoming != current && !is_internal_hold(incoming) &&
      rclcpp::Time(incoming->header.stamp, time.get_clock_type()) > time;
    const bool before_start = current && !is_internal_hold(current) &&
      current_trajectory_->is_sampled_already() &&
      traj_time_ < current_trajectory_->time_from_start();
    std::optional<double> force_progress;
    if (stop && (future_incoming || before_start || (probe_braking && !probe_path_sampled_))) {
      // No moving segment has started. Freeze its remaining start delay too.
      factor_ = previous = 0.0;
    } else {
      if (probe_braking && probe_stop_ == ProbeState::ForceLimit && !paused && !probe_canceled_.load() &&
        probe_spline_bounds_.valid) {
        if (probe_brake_.duration == 0.0 && increment > 0.0 && factor_ > 0.0) {
          // JTC stores the last issued spline sample (including its fixed
          // lookahead), with derivatives in unscaled trajectory time.
          probe_brake_ = make_probe_brake(factor_, update_period_.seconds(), acceleration_,
            factor_ * normal_velocity_ / acceleration_, last_commanded_state_.velocities,
            last_commanded_state_.accelerations, probe_spline_bounds_);
          if (probe_brake_.duration >= factor_ * normal_velocity_ / acceleration_) {
            probe_brake_.duration = missing_probe_value;
          }
        }
        if (probe_brake_.duration > 0.0) {force_progress = probe_brake_.advance(increment, factor_);}
      } else if (probe_braking) {
        // A shared pause or explicit cancellation keeps the existing rate.
        probe_brake_ = {};
      }
      if (!force_progress) {
        factor_ = next_pause_factor(factor_, stop, increment, acceleration_, normal_velocity_,
          command_next_.velocities, command_next_.accelerations);
      }
    }
    if (probe_braking && probe_sample_fresh && (factor_ < factor_before || factor_before <= 0.0) &&
        !std::isfinite(probe_.brake_stamp)) {
      probe_.brake_stamp = probe_stamp_;
    }
    // The public period parameter is JTC6.9.0's trajectory-clock increment.
    // The base subsequently multiplies it by the native UR scaling state.
    // Never overwrite scaling_factor_: it belongs to the hardware layer.
    // Keep JTC's fixed native lookahead. Shrinking it with the pause factor
    // would move the sampled point backwards near the end of the ramp. Once
    // virtual time is frozen, this same future point remains a constant hold.
    const double progress = probe_in_progress && !probe_sample_fresh ? 0.0 :
      force_progress.value_or((previous + factor_) * 0.5);
    const auto result = Base::update(time, period * progress);
    if (probe_in_progress) {
      const auto path = current_trajectory_ ? current_trajectory_->get_trajectory_msg() : nullptr;
      probe_path_sampled_ |= path && !is_internal_hold(path);
      update_probe_result(probe_sample_fresh, paused, *rt_active_goal_.readFromRT());
    }
    if (probe_request_present) {publish_probe();}
    factor_report_.store(factor_);
    const auto active = *rt_active_goal_.readFromRT();
    active_report_.store(static_cast<bool>(active));
    phase_report_.store(rclcpp::Duration(state_desired_.time_from_start).seconds());
    return result;
  }
};
}  // namespace uwa_cell_protection

PLUGINLIB_EXPORT_CLASS(uwa_cell_protection::PausableJointTrajectoryController,
  controller_interface::ControllerInterface)
