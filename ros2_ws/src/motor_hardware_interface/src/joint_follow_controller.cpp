#include "motor_hardware_interface/joint_follow_controller.hpp"
#include <set>
#include <string>
#include "controller_interface/helpers.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace motor_hardware_interface {
using Callback = controller_interface::CallbackReturn;
using Return = controller_interface::return_type;

void JointFollowController::publish_command_state_rt(int64_t stamp_ns, bool active) {
  const uint64_t seq = command_state_seq_.load(std::memory_order_relaxed);
  command_state_seq_.store(seq + 1, std::memory_order_release);
  command_state_slot_.stamp_ns = stamp_ns;
  command_state_slot_.target_stamp_ns = target_stamp_;
  command_state_slot_.count = profiles_.size();
  command_state_slot_.active = active;
  command_state_slot_.jerk_smoothing_s = jerk_smoothing_s_;
  for (std::size_t i = 0; i < profiles_.size(); ++i) {
    // Export the exact internal trapezoid state that PositionProfile::target() plans from
    // (alongside jerk_smoothing_s) so upstream guards certify the exact S-curve output.
    command_state_slot_.position[i] = profiles_[i].raw_position();
    command_state_slot_.velocity[i] = profiles_[i].raw_velocity();
  }
  command_state_seq_.store(seq + 2, std::memory_order_release);
}

bool JointFollowController::read_command_state_nonrt(CommandStateSample &out) const {
  for (int attempt = 0; attempt < 8; ++attempt) {
    const uint64_t seq1 = command_state_seq_.load(std::memory_order_acquire);
    if ((seq1 & 1U) != 0U) continue;
    out = command_state_slot_;
    std::atomic_thread_fence(std::memory_order_acquire);
    const uint64_t seq2 = command_state_seq_.load(std::memory_order_acquire);
    if (seq1 == seq2) return true;
  }
  return false;
}

Callback JointFollowController::on_init() {
  try {
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<std::vector<double>>("max_velocity", {});
    auto_declare<double>("jerk_smoothing_s", 0.05);
    parameter_callback_ = get_node()->add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter> &parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto &parameter : parameters) {
          if (parameter.get_name() == "joints" || parameter.get_name() == "max_velocity" ||
              parameter.get_name() == "jerk_smoothing_s") {
            result.successful = false;
            result.reason = "follow joints, velocity limits and jerk smoothing are immutable";
          }
        }
        return result;
      });
  } catch (const std::exception &error) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
    return Callback::ERROR;
  }
  return Callback::SUCCESS;
}

Callback JointFollowController::on_configure(const rclcpp_lifecycle::State &) {
  try {
    joints_ = get_node()->get_parameter("joints").as_string_array();
    const auto limits = get_node()->get_parameter("max_velocity").as_double_array();
    jerk_smoothing_s_ = get_node()->get_parameter("jerk_smoothing_s").as_double();
    const std::set<std::string> names(joints_.begin(), joints_.end());
    if (joints_.empty() || joints_.size() > TargetSample::kMaxJoints ||
        names.count("") || names.size() != joints_.size() || limits.size() != joints_.size() ||
        !std::isfinite(jerk_smoothing_s_) || jerk_smoothing_s_ < 0.0 || jerk_smoothing_s_ > 0.5) {
      throw std::invalid_argument("follow joints, velocity limits and jerk smoothing must be valid");
    }
    profiles_.clear();
    for (const auto velocity : limits) profiles_.emplace_back(velocity, 2 * velocity, jerk_smoothing_s_);
    target_.initRT(TargetSample{});
    subscription_ = get_node()->create_subscription<sensor_msgs::msg::JointState>("~/target", 1,
      [this](sensor_msgs::msg::JointState::SharedPtr message) {
        if (message->name != joints_ || message->position.size() != joints_.size() ||
            !message->velocity.empty() || !message->effort.empty() ||
            message->header.stamp.sec < 0 || message->header.stamp.nanosec >= 1000000000) return;
        TargetSample sample;
        sample.stamp_ns = rclcpp::Time(message->header.stamp).nanoseconds();
        sample.max_age_ns = TargetSample::kDefaultMaxAgeNs;
        const auto & fid = message->header.frame_id;
        static constexpr const char kMaxAgePrefix[] = "max_age_ns:";
        if (!fid.empty()) {
          if (fid.rfind(kMaxAgePrefix, 0) != 0) return;
          try {
            const std::string num = fid.substr(sizeof(kMaxAgePrefix) - 1);
            std::size_t consumed = 0;
            const int64_t parsed = std::stoll(num, &consumed);
            if (consumed != num.size() || parsed <= 0 || parsed > TargetSample::kDefaultMaxAgeNs) return;
            sample.max_age_ns = parsed;
          } catch (...) {
            return;
          }
        }
        sample.count = joints_.size();
        for (std::size_t i = 0; i < joints_.size(); ++i) {
          if (!std::isfinite(message->position[i])) return;
          sample.position[i] = message->position[i];
        }
        target_.writeFromNonRT(sample);
      });
    command_state_pub_ = rclcpp::create_publisher<sensor_msgs::msg::JointState>(
      get_node(), "~/command_state", rclcpp::SensorDataQoS());
    // Publish real-time commanded (position, velocity) outside the RT update loop at 100 Hz
    // so upstream collision guards observe exact profile state even under 40 Hz continuous follow.
    command_state_timer_ = get_node()->create_wall_timer(std::chrono::milliseconds(10), [this]() {
      CommandStateSample snap;
      if (!read_command_state_nonrt(snap) || !snap.active || snap.count != joints_.size() ||
          snap.stamp_ns <= 0) {
        return;
      }
      sensor_msgs::msg::JointState msg;
      msg.header.stamp = rclcpp::Time(snap.stamp_ns);
      msg.header.frame_id = std::to_string(snap.target_stamp_ns);
      msg.name = joints_;
      msg.position.assign(snap.position.begin(), snap.position.begin() + snap.count);
      msg.velocity.assign(snap.velocity.begin(), snap.velocity.begin() + snap.count);
      msg.effort.assign(snap.count, snap.jerk_smoothing_s);
      command_state_pub_->publish(msg);
    });
    diagnostics_pub_ = rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      get_node(), "~/diagnostics", 1);
    // Publish outside the update loop. Keep the original fault stamp so an old
    // diagnostic cannot stop a later control session after a stop barrier.
    diagnostics_timer_ = get_node()->create_wall_timer(std::chrono::milliseconds(100), [this]() {
      const auto stamp = fault_stamp_.load();
      if (!stamp) return;
      const auto joint = fault_joint_.load();
      diagnostic_msgs::msg::DiagnosticArray message;
      message.header.stamp = rclcpp::Time(stamp);
      diagnostic_msgs::msg::DiagnosticStatus status;
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.name = get_node()->get_node_base_interface()->get_fully_qualified_name();
      status.message = joint < 0 ? "连续跟随控制周期无效" :
        "连续跟随关节反馈无效：" + joints_[static_cast<std::size_t>(joint)];
      message.status.push_back(std::move(status));
      diagnostics_pub_->publish(message);
    });
  } catch (const std::exception &error) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
    return Callback::ERROR;
  }
  return Callback::SUCCESS;
}

controller_interface::InterfaceConfiguration JointFollowController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration result{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const auto &name : joints_) for (const auto *channel : {"position", "velocity"}) {
    result.names.push_back(name + "/" + channel);
  }
  return result;
}

controller_interface::InterfaceConfiguration JointFollowController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration result{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const auto &name : joints_) result.names.push_back(name + "/position");
  return result;
}

Callback JointFollowController::on_activate(const rclcpp_lifecycle::State &) {
  active_ = false;
  positions_.clear(); velocities_.clear(); measured_.clear();
  if (command_interfaces_.size() != 2 * joints_.size() || state_interfaces_.size() != joints_.size() ||
      !controller_interface::get_ordered_interfaces(command_interfaces_, joints_, "position", positions_) ||
      !controller_interface::get_ordered_interfaces(command_interfaces_, joints_, "velocity", velocities_) ||
      !controller_interface::get_ordered_interfaces(state_interfaces_, joints_, "position", measured_)) return Callback::ERROR;
  for (const auto &state : measured_) if (!std::isfinite(state.get().get_value())) return Callback::ERROR;
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    profiles_[i].reset(measured_[i].get().get_value());
    positions_[i].get().set_value(profiles_[i].position());
    velocities_[i].get().set_value(0);
  }
  // DDS may still deliver an inactive-period sample after activation.
  activation_stamp_ = get_node()->now().nanoseconds();
  target_stamp_ = 0;
  fault_stamp_ = 0;
  active_ = true;
  publish_command_state_rt(activation_stamp_, true);
  return Callback::SUCCESS;
}

Callback JointFollowController::on_deactivate(const rclcpp_lifecycle::State &) {
  active_ = false;
  fault_stamp_ = 0;
  publish_command_state_rt(0, false);
  for (auto &command : velocities_) command.get().set_value(0);
  return Callback::SUCCESS;
}

Return JointFollowController::update(const rclcpp::Time &time, const rclcpp::Duration &period) {
  if (fault_stamp_.load()) return Return::ERROR;
  if (!active_) return Return::OK;
  const double dt = period.seconds();
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const double measured = measured_[i].get().get_value();
    if (!std::isfinite(measured) || !std::isfinite(dt) || dt <= 0 || dt > .1) {
      fault_joint_ = std::isfinite(measured) ? -1 : static_cast<int>(i);
      fault_stamp_ = std::max<int64_t>(1, get_node()->now().nanoseconds());
      RCLCPP_ERROR(get_node()->get_logger(), "follow feedback or update period invalid: %s", joints_[i].c_str());
      publish_command_state_rt(0, false);
      for (auto &command : velocities_) command.get().set_value(0);
      return Return::ERROR;
    }
  }
  const auto *sample = target_.readFromRT();
  if (sample && sample->count == joints_.size()) {
    const auto stamp = sample->stamp_ns;
    const auto age = time.nanoseconds() - stamp;
    if (stamp >= activation_stamp_ && stamp > target_stamp_ &&
        age >= -50000000 && age <= sample->max_age_ns) {
      for (std::size_t i = 0; i < joints_.size(); ++i) profiles_[i].target(sample->position[i]);
      target_stamp_ = stamp;
    }
  }
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    profiles_[i].advance(dt);
    positions_[i].get().set_value(profiles_[i].position());
    velocities_[i].get().set_value(profiles_[i].velocity());
  }
  publish_command_state_rt(time.nanoseconds(), true);
  return Return::OK;
}
}  // namespace motor_hardware_interface

PLUGINLIB_EXPORT_CLASS(motor_hardware_interface::JointFollowController, controller_interface::ControllerInterface)
