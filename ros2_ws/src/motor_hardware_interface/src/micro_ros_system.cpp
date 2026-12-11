#include "motor_hardware_interface/micro_ros_system.hpp"

#include <algorithm>
#include <cerrno>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <limits>
#include <thread>
#include <utility>

#include <yaml-cpp/yaml.h>

#include "firmware_msgs/msg/motor_command_target.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/utilities.hpp"

namespace motor_hardware_interface {
namespace {
constexpr std::size_t kMotorMax = 48;
constexpr uint16_t kIdMax = 64;
constexpr auto kMotionFresh = std::chrono::milliseconds(300);
constexpr auto kControlFresh = std::chrono::milliseconds(300);
constexpr auto kNeckFresh = std::chrono::milliseconds(300);
constexpr auto kClockFutureTolerance = std::chrono::milliseconds(20);
constexpr double kNeckRawCenter = 2048.0;
constexpr double kNeckCurrentToNm = 0.0065;
using Clock = std::chrono::steady_clock;

inline double neck_raw_per_rad() {
  static const double kScale = 4096.0 / (2.0 * std::acos(-1.0));
  return kScale;
}

bool newer(uint32_t sequence, uint32_t previous) {
  return static_cast<int32_t>(sequence - previous) > 0;
}

uint64_t now_ns() {
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count());
}

uint64_t elapsed_ms(Clock::time_point from, Clock::time_point to) {
  return static_cast<uint64_t>(std::max<int64_t>(0,
    std::chrono::duration_cast<std::chrono::milliseconds>(to - from).count()));
}

uint64_t stamp_to_ns(const builtin_interfaces::msg::Time &t) {
  if (t.sec < 0) return 0U;
  return static_cast<uint64_t>(t.sec) * 1000000000ULL + static_cast<uint64_t>(t.nanosec);
}

builtin_interfaces::msg::Time ns_to_stamp(uint64_t ns) {
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<int32_t>(ns / 1000000000ULL);
  t.nanosec = static_cast<uint32_t>(ns % 1000000000ULL);
  return t;
}

bool source_stamp_ok(uint64_t sync_time_ns, Clock::time_point received,
                     std::chrono::milliseconds limit, Clock::time_point now) {
  if (sync_time_ns == 0U) {
    return false;
  }
  const int64_t delta = static_cast<int64_t>(now_ns()) - static_cast<int64_t>(sync_time_ns);
  if (delta < -std::chrono::duration_cast<std::chrono::nanoseconds>(kClockFutureTolerance).count() ||
      delta > std::chrono::duration_cast<std::chrono::nanoseconds>(limit).count()) {
    return false;
  }
  return elapsed_ms(received, now) <= static_cast<uint64_t>(limit.count());
}

bool within(const std::optional<double> &bound, double value, bool upper) {
  return !bound || (upper ? value <= *bound : value >= *bound);
}

double normalize_boundary_roundoff(double value, const std::optional<double> &lower,
                                  const std::optional<double> &upper) {
  // JTC 插值可能在原边界外产生 double 运算噪声；仅归一该量级，限值本身不变。
  const auto roundoff = [](double bound) {
    return 64.0 * std::numeric_limits<double>::epsilon() * std::max(1.0, std::abs(bound));
  };
  if (lower && value < *lower && *lower - value <= roundoff(*lower)) return *lower;
  if (upper && value > *upper && value - *upper <= roundoff(*upper)) return *upper;
  return value;
}

bool healthy_motion_source(uint8_t source) {
  return source == firmware_msgs::msg::MotorMotionStateTarget::TARGET_SOURCE_NONE ||
         source == firmware_msgs::msg::MotorMotionStateTarget::TARGET_SOURCE_SNAPSHOT;
}

bool healthy_execution(uint8_t state) {
  return state == firmware_msgs::msg::MotorState::EXECUTION_IDLE ||
         state == firmware_msgs::msg::MotorState::EXECUTION_HOLDING ||
         state == firmware_msgs::msg::MotorState::EXECUTION_COMMAND ||
         state == firmware_msgs::msg::MotorState::EXECUTION_SOFT_STOP ||
         state == firmware_msgs::msg::MotorState::EXECUTION_ENABLING;
}

std::string joined(const std::vector<std::string> &names) {
  std::string result;
  for (const auto &name : names) {
    if (!result.empty()) {
      result += ",";
    }
    result += name;
  }
  return result;
}
} // namespace

bool MicroRosSystem::load_model(const std::string &path, std::string &error) {
  if (path.empty()) {
    error = "hardware parameter 'config_file' is required";
    return false;
  }
  gravity_excluded_motor_ids_.clear();
  motor_id_to_neck_servo_.fill(0U);
  try {
    const auto transmissions = info_.hardware_parameters.find("transmissions_file");
    model_ = std::make_unique<robot_transmission::Model>(robot_transmission::Model::load(
      path, transmissions == info_.hardware_parameters.end() ? "" : transmissions->second));
    const auto doc = YAML::LoadFile(path);
    const auto hardware = doc["motor_hardware"];
    const auto excluded = hardware["gravity_excluded_motor_ids"];
    if (excluded && !excluded.IsNull()) {
      if (!excluded.IsSequence()) {
        error = "gravity_excluded_motor_ids must be a sequence";
        return false;
      }
      for (const auto &item : excluded) {
        if (!item.IsScalar()) {
          error = "gravity_excluded_motor_ids entries must be integer motor IDs in 1..64";
          return false;
        }
        const std::string raw = item.Scalar();
        char *end = nullptr;
        errno = 0;
        const long parsed = std::strtol(raw.c_str(), &end, 10);
        if (raw.empty() || errno != 0 || end != raw.c_str() + raw.size() ||
            parsed < 1 || parsed > static_cast<long>(kIdMax)) {
          error = "gravity_excluded_motor_ids entry out of range 1..64: " + raw;
          return false;
        }
        gravity_excluded_motor_ids_.insert(static_cast<uint16_t>(parsed));
      }
    }
    const auto motors = hardware["motors"];
    std::set<uint8_t> seen_neck_servos;
    if (motors && motors.IsMap()) {
      for (const auto &entry : motors) {
        const auto servo_node = entry.second["neck_servo_id"];
        if (!servo_node || servo_node.IsNull()) {
          continue;
        }
        if (!servo_node.IsScalar()) {
          error = "neck_servo_id must be integer 1..8";
          return false;
        }
        const std::string raw = servo_node.Scalar();
        char *end = nullptr;
        errno = 0;
        const long servo_id = std::strtol(raw.c_str(), &end, 10);
        if (raw.empty() || errno != 0 || end != raw.c_str() + raw.size() ||
            servo_id < 1 || servo_id > 8) {
          error = "neck_servo_id out of range 1..8: " + raw;
          return false;
        }
        const int motor_id = entry.second["id"].as<int>();
        if (motor_id < 1 || motor_id > static_cast<int>(kIdMax)) {
          error = "neck motor_id out of range 1..64: " + std::to_string(motor_id);
          return false;
        }
        if (!seen_neck_servos.insert(static_cast<uint8_t>(servo_id)).second) {
          error = "duplicate neck_servo_id: " + raw;
          return false;
        }
        motor_id_to_neck_servo_[motor_id] = static_cast<uint8_t>(servo_id);
      }
    }
    return true;
  } catch (const std::exception &exception) {
    error = "transmission model: " + std::string(exception.what());
    return false;
  }
}

bool MicroRosSystem::parse_limit(const std::string &raw, std::optional<double> &bound, std::string &error) const {
  auto text = raw;
  text.erase(text.begin(), std::find_if(text.begin(), text.end(), [](unsigned char c) {
    return !std::isspace(c);
  }));
  text.erase(std::find_if(text.rbegin(), text.rend(), [](unsigned char c) {
    return !std::isspace(c);
  }).base(), text.end());
  if (text.empty()) {
    return true;
  }
  errno = 0;
  char *end = nullptr;
  const double value = std::strtod(text.c_str(), &end);
  if (errno != 0 || end != text.c_str() + text.size() || !std::isfinite(value)) {
    error = "command interface bound is not a finite number: " + raw;
    return false;
  }
  bound = value;
  return true;
}

bool MicroRosSystem::build_interface_mapping(std::string &error) {
  const auto &actuators = model_->actuator_names();
  if (actuators.size() > kMotorMax) {
    error = "configured actuators exceed 48";
    return false;
  }
  const auto &ids = model_->actuator_ids();
  motor_id_to_actuator_idx_.fill(-1);
  neck_servo_to_actuator_idx_.fill(-1);
  expected_ids_.clear();
  expected_can_ids_.clear();
  expected_can_mask_ = 0ULL;
  expected_neck_mask_ = 0U;
  has_neck_actuators_ = false;
  actuator_idx_to_motor_id_.clear();
  actuator_idx_to_motor_id_.reserve(actuators.size());
  for (std::size_t ai = 0; ai < actuators.size(); ++ai) {
    const auto &name = actuators[ai];
    const auto id = static_cast<uint16_t>(ids.at(name));
    if (id == 0U || id > kIdMax) {
      error = "configured actuator id outside 1..64: " + name;
      return false;
    }
    if (!id_to_actuator_.emplace(id, name).second || !expected_ids_.insert(id).second) {
      error = "configured actuator motor_id is duplicated: " + std::to_string(id);
      return false;
    }
    motor_id_to_actuator_idx_[id] = static_cast<int>(ai);
    actuator_idx_to_motor_id_.push_back(id);
    const uint8_t servo_id = motor_id_to_neck_servo_[id];
    if (servo_id != 0U) {
      neck_servo_to_actuator_idx_[servo_id - 1U] = static_cast<int>(ai);
      expected_neck_mask_ |= static_cast<uint8_t>(1U << (servo_id - 1U));
      has_neck_actuators_ = true;
    } else {
      expected_can_ids_.insert(id);
      expected_can_mask_ |= (1ULL << (id - 1U));
    }
  }
  if (expected_can_ids_.size() > rt_command_msg_.targets.max_size()) {
    error = "configured CAN motors exceed Schema 8 limit (37)";
    return false;
  }

  const auto &model_joints = model_->joint_names();
  const std::set<std::string> expected_joints(model_joints.begin(), model_joints.end());
  if (expected_joints.size() != model_joints.size()) {
    error = "transmission model contains duplicate joints";
    return false;
  }
  std::set<std::string> ros_joints;
  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    const auto &joint = info_.joints[index];
    if (!ros_joints.insert(joint.name).second) {
      error = "ros2_control contains duplicate joint " + joint.name;
      return false;
    }
    std::set<std::string> commands;
    Limit position_limit;
    Limit velocity_limit;
    Limit effort_limit;
    for (const auto &interface : joint.command_interfaces) {
      if (interface.name == hardware_interface::HW_IF_POSITION) {
        if (!parse_limit(interface.min, position_limit.min, error) ||
            !parse_limit(interface.max, position_limit.max, error)) {
          return false;
        }
      } else if (interface.name == hardware_interface::HW_IF_VELOCITY) {
        if (!parse_limit(interface.min, velocity_limit.min, error) ||
            !parse_limit(interface.max, velocity_limit.max, error)) {
          return false;
        }
      } else if (interface.name == hardware_interface::HW_IF_EFFORT) {
        if (!parse_limit(interface.min, effort_limit.min, error) ||
            !parse_limit(interface.max, effort_limit.max, error)) {
          return false;
        }
      } else {
        error = "joint " + joint.name + " has unsupported command interface " + interface.name;
        return false;
      }
      if (!commands.insert(interface.name).second) {
        error = "joint " + joint.name + " has duplicate command interfaces";
        return false;
      }
    }
    if (commands.count(hardware_interface::HW_IF_POSITION) == 0U ||
        commands.count(hardware_interface::HW_IF_VELOCITY) == 0U) {
      error = "joint " + joint.name + " requires position and velocity command interfaces";
      return false;
    }
    std::set<std::string> states;
    for (const auto &interface : joint.state_interfaces) {
      if (interface.name != hardware_interface::HW_IF_POSITION &&
          interface.name != hardware_interface::HW_IF_VELOCITY &&
          interface.name != hardware_interface::HW_IF_EFFORT) {
        error = "joint " + joint.name + " has unsupported state interface " + interface.name;
        return false;
      }
      if (!states.insert(interface.name).second) {
        error = "joint " + joint.name + " has duplicate state interfaces";
        return false;
      }
    }
    if (states.size() != 3U) {
      error = "joint " + joint.name + " requires position, velocity and effort states";
      return false;
    }
    if ((position_limit.min && position_limit.max &&
         *position_limit.min > *position_limit.max) ||
        (velocity_limit.min && velocity_limit.max &&
         *velocity_limit.min > *velocity_limit.max) ||
        (effort_limit.min && effort_limit.max && *effort_limit.min > *effort_limit.max)) {
      error = "joint " + joint.name + " has reversed command limits";
      return false;
    }
    joint_indices_.emplace(joint.name, index);
    for (const auto &interface : commands) {
      if (interface == hardware_interface::HW_IF_EFFORT) {
        effort_command_interfaces_.insert(joint.name + "/" + interface);
      } else {
        required_command_interfaces_.insert(joint.name + "/" + interface);
      }
    }
    position_limits_.push_back(position_limit);
    velocity_limits_.push_back(velocity_limit);
    effort_limits_.push_back(effort_limit);
  }
  if (ros_joints != expected_joints) {
    std::vector<std::string> missing;
    std::vector<std::string> extra;
    for (const auto &name : expected_joints) {
      if (ros_joints.count(name) == 0U) {
        missing.push_back(name);
      }
    }
    for (const auto &name : ros_joints) {
      if (expected_joints.count(name) == 0U) {
        extra.push_back(name);
      }
    }
    error = "ROS/model joints differ; missing=" + joined(missing) + " extra=" + joined(extra);
    return false;
  }
  gravity_hold_joint_.assign(info_.joints.size(), false);
  gravity_hold_motor_ids_.assign(info_.joints.size(), {});
  const auto &actuator_ids = model_->actuator_ids();
  for (const auto &group : model_->groups()) {
    std::vector<uint16_t> motor_ids;
    motor_ids.reserve(group.actuators.size());
    for (const auto &actuator : group.actuators) {
      motor_ids.push_back(static_cast<uint16_t>(actuator_ids.at(actuator)));
    }
    const bool is_coupled = group.joints.size() > 1U || group.actuators.size() > 1U;
    const bool is_excluded = std::any_of(
      motor_ids.begin(), motor_ids.end(),
      [this](uint16_t id) { return gravity_excluded_motor_ids_.count(id) > 0U; });
    if (!is_coupled && !is_excluded) {
      continue;
    }
    for (const auto &joint_name : group.joints) {
      const auto idx_it = joint_indices_.find(joint_name);
      if (idx_it != joint_indices_.end()) {
        gravity_hold_joint_[idx_it->second] = true;
        gravity_hold_motor_ids_[idx_it->second] = motor_ids;
      }
    }
  }
  model_joint_to_hw_idx_.resize(model_joints.size());
  hw_joint_to_model_idx_.resize(info_.joints.size());
  for (std::size_t mi = 0; mi < model_joints.size(); ++mi) {
    const auto hw_idx = joint_indices_.at(model_joints[mi]);
    model_joint_to_hw_idx_[mi] = hw_idx;
    hw_joint_to_model_idx_[hw_idx] = mi;
  }
  group_is_neck_.assign(model_->group_count(), 0U);
  for (std::size_t gi = 0; gi < model_->group_count(); ++gi) {
    bool any_neck = false;
    bool any_can = false;
    for (const std::size_t ai : model_->group_actuator_indices(gi)) {
      const uint16_t mid = actuator_idx_to_motor_id_[ai];
      if (motor_id_to_neck_servo_[mid] != 0U) {
        any_neck = true;
      } else {
        any_can = true;
      }
    }
    if (any_neck && any_can) {
      error = "transmission group mixes CAN and neck servo actuators: " + model_->groups()[gi].name;
      return false;
    }
    group_is_neck_[gi] = any_neck ? 1U : 0U;
  }
  rt_actuators_in_.resize(actuators.size());
  rt_actuators_out_.resize(actuators.size());
  rt_actuator_present_.assign(actuators.size(), 0U);
  rt_motor_enabled_.assign(actuators.size(), 0U);
  rt_joints_in_.resize(model_joints.size());
  rt_joints_out_.resize(model_joints.size());
  rt_measured_positions_.resize(model_joints.size());
  rt_effort_claimed_.assign(info_.joints.size(), 0U);
  rt_motion_claimed_ = false;
  rt_command_msg_.targets.reserve(expected_can_ids_.size());
  return true;
}

hardware_interface::CallbackReturn
MicroRosSystem::on_init(const hardware_interface::HardwareInfo &info) {
  if (hardware_interface::SystemInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  std::string error;
  const auto config = info_.hardware_parameters.find("config_file");
  if (!load_model(config == info_.hardware_parameters.end() ? "" : config->second, error) ||
      !build_interface_mapping(error)) {
    RCLCPP_ERROR(rclcpp::get_logger("micro_ros_system"), "invalid configuration: %s", error.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (!rclcpp::ok()) {
    RCLCPP_ERROR(rclcpp::get_logger("micro_ros_system"), "ROS context is not initialized");
    return hardware_interface::CallbackReturn::ERROR;
  }
  try {
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    node_ = std::make_shared<rclcpp::Node>("micro_ros_system_" + info_.name, options);
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    node_->declare_parameter("position_limit_names", std::vector<std::string>{});
    node_->declare_parameter("position_limit_bounds", std::vector<double>{});
    position_limits_callback_ = node_->add_on_set_parameters_callback(
      [this, defaults = position_limits_](const std::vector<rclcpp::Parameter> &parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        const rclcpp::Parameter *names = nullptr, *bounds = nullptr;
        for (const auto &parameter : parameters) {
          if (parameter.get_name() == "position_limit_names") names = &parameter;
          if (parameter.get_name() == "position_limit_bounds") bounds = &parameter;
        }
        if (!names && !bounds) return result;
        const auto reject = [&](const char *reason) {
          result.successful = false; result.reason = reason; return result;
        };
        if (!names || !bounds || parameters.size() != 2) {
          return reject("position limit names and bounds must be set atomically together");
        }
        const bool motion_claimed = std::any_of(
          claimed_command_interfaces_.begin(), claimed_command_interfaces_.end(),
          [this](const auto &name) { return required_command_interfaces_.count(name); });
        if (motion_claimed) {
          return reject("stop and release position/velocity command interfaces before updating position limits");
        }
        if (names->get_type() != rclcpp::ParameterType::PARAMETER_STRING_ARRAY ||
            bounds->get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
          return reject("position limit names and bounds have invalid types");
        }
        const auto &joints = names->as_string_array();
        const auto &values = bounds->as_double_array();
        if (joints.empty() || values.size() != 2 * joints.size()) {
          return reject("position limits need nonempty joints and one lower/upper pair per joint");
        }
        auto next = defaults;
        std::set<std::string> seen;
        for (std::size_t i = 0; i < joints.size(); ++i) {
          const auto joint = joint_indices_.find(joints[i]);
          if (joint == joint_indices_.end() || !seen.insert(joints[i]).second ||
              !std::isfinite(values[2*i]) || !std::isfinite(values[2*i+1]) ||
              values[2*i] >= values[2*i+1]) {
            return reject("position limits contain unknown/duplicate joints or invalid bounds");
          }
          next[joint->second] = Limit{values[2*i], values[2*i+1]};
        }
        position_limits_ = std::move(next);
        const auto invalid = std::numeric_limits<double>::quiet_NaN();
        recovery_min_.assign(info_.joints.size(), invalid);
        recovery_max_.assign(info_.joints.size(), invalid);
        return result;
      });
    if (!expected_can_ids_.empty()) {
      command_pub_ = node_->create_publisher<Command>("/motor/command",
        rclcpp::QoS(1).reliable());
      motion_sub_ = node_->create_subscription<Motion>("/motor/motion",
        rclcpp::QoS(1).best_effort(), [this](Motion::SharedPtr message) { on_motion(message); });
      control_sub_ = node_->create_subscription<Control>("/motor/state",
        rclcpp::QoS(1).best_effort(), [this](Control::SharedPtr message) { on_control(message); });
    }
    if (has_neck_actuators_) {
      neck_command_pub_ = node_->create_publisher<NeckCommand>("/neck/command",
        rclcpp::QoS(1).best_effort());
      neck_state_sub_ = node_->create_subscription<NeckState>("/neck/state",
        rclcpp::QoS(1).best_effort(), [this](NeckState::SharedPtr message) { on_neck_state(message); });
      stop_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/control/stop",
        rclcpp::QoS(1).reliable());
    }
    stop_sub_ = node_->create_subscription<std_msgs::msg::Empty>("/control/stop",
      rclcpp::QoS(1).reliable(), [this](std_msgs::msg::Empty::SharedPtr) { close_writer(); });
  } catch (const std::exception &exception) {
    RCLCPP_ERROR(rclcpp::get_logger("micro_ros_system"), "ROS node setup failed: %s", exception.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  const auto unlimited = std::numeric_limits<double>::quiet_NaN();
  position_.assign(info_.joints.size(), unlimited);
  velocity_.assign(info_.joints.size(), 0.0);
  effort_.assign(info_.joints.size(), 0.0);
  command_position_.assign(info_.joints.size(), unlimited);
  command_velocity_.assign(info_.joints.size(), 0.0);
  command_effort_.assign(info_.joints.size(), 0.0);
  recovery_min_.assign(info_.joints.size(), unlimited);
  recovery_max_.assign(info_.joints.size(), unlimited);
  neck_servo_valid_.fill(0U);
  prev_neck_valid_.fill(false);
  prev_neck_pos_.fill(0.0);
  prev_neck_stamp_ns_.fill(0ULL);
  last_mapped_motion_seq_ = 0U;
  last_mapped_neck_seq_ = 0U;
  last_mapping_complete_ = false;
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> MicroRosSystem::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> result;
  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    result.emplace_back(info_.joints[index].name, hardware_interface::HW_IF_POSITION, &position_[index]);
    result.emplace_back(info_.joints[index].name, hardware_interface::HW_IF_VELOCITY, &velocity_[index]);
    result.emplace_back(info_.joints[index].name, hardware_interface::HW_IF_EFFORT, &effort_[index]);
  }
  return result;
}

hardware_interface::return_type MicroRosSystem::prepare_command_mode_switch(
  const std::vector<std::string> &start_interfaces,
  const std::vector<std::string> &stop_interfaces) {
  std::set<std::string> next;
  std::set<std::string> started;
  return transitioned_claims(start_interfaces, stop_interfaces, next, started) ?
    hardware_interface::return_type::OK : hardware_interface::return_type::ERROR;
}

std::vector<hardware_interface::CommandInterface> MicroRosSystem::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> result;
  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    result.emplace_back(info_.joints[index].name, hardware_interface::HW_IF_POSITION,
                        &command_position_[index]);
    result.emplace_back(info_.joints[index].name, hardware_interface::HW_IF_VELOCITY,
                        &command_velocity_[index]);
    if (effort_command_interfaces_.count(info_.joints[index].name + "/effort")) {
      result.emplace_back(info_.joints[index].name, hardware_interface::HW_IF_EFFORT,
                          &command_effort_[index]);
    }
  }
  return result;
}

bool MicroRosSystem::transitioned_claims(
  const std::vector<std::string> &start_interfaces,
  const std::vector<std::string> &stop_interfaces,
  std::set<std::string> &next,
  std::set<std::string> &started) const {
  next = claimed_command_interfaces_;
  started.clear();
  for (const auto &name : stop_interfaces) {
    next.erase(name);
  }
  for (const auto &name : start_interfaces) {
    if (required_command_interfaces_.count(name) || effort_command_interfaces_.count(name)) {
      if (next.count(name)) {
        return false;
      }
      next.insert(name);
      started.insert(name);
    }
  }
  const auto complete_group = [](const auto &claims, const auto &group) {
    const auto count = std::count_if(group.begin(), group.end(),
      [&](const auto &name) { return claims.count(name); });
    return count == 0 || static_cast<std::size_t>(count) == group.size();
  };
  return complete_group(started, required_command_interfaces_) &&
         complete_group(started, effort_command_interfaces_) &&
         complete_group(next, required_command_interfaces_) &&
         complete_group(next, effort_command_interfaces_);
}

void MicroRosSystem::close_writer() {
  writer_enabled_ = false;
  armed_ = false;
  const auto invalid = std::numeric_limits<double>::quiet_NaN();
  command_position_.assign(info_.joints.size(), invalid);
  command_velocity_.assign(info_.joints.size(), 0.0);
  std::fill(command_effort_.begin(), command_effort_.end(), 0.0);
  recovery_min_.assign(info_.joints.size(), invalid);
  recovery_max_.assign(info_.joints.size(), invalid);
}

bool MicroRosSystem::fail(std::string error) {
  const bool should_stop_neck = !faulted_ && has_neck_actuators_ && stop_pub_ &&
    latest_neck_state_ && (latest_neck_state_->enabled_mask & expected_neck_mask_) != 0U;
  faulted_ = true;
  armed_ = false;
  motion_valid_ = false;
  control_valid_ = false;
  latest_motion_.reset();
  latest_control_.reset();
  last_mapped_motion_seq_ = 0U;
  last_mapped_neck_seq_ = 0U;
  last_mapping_complete_ = false;
  // 广播器可能继续发布，不能把故障前的测量重新标成新反馈。
  const auto invalid = std::numeric_limits<double>::quiet_NaN();
  std::fill(position_.begin(), position_.end(), invalid);
  std::fill(velocity_.begin(), velocity_.end(), invalid);
  std::fill(effort_.begin(), effort_.end(), invalid);
  std::fill(command_effort_.begin(), command_effort_.end(), 0.0);
  if (should_stop_neck) {
    stop_pub_->publish(std_msgs::msg::Empty());
  }
  if (node_) {
    RCLCPP_ERROR(node_->get_logger(), "%s", error.c_str());
  }
  return false;
}

void MicroRosSystem::on_motion(const Motion::SharedPtr message) {
  if (expected_can_ids_.empty()) {
    return;
  }
  if (!message || message->seq == 0U || message->states.size() > kIdMax) {
    fail("invalid motion snapshot");
    return;
  }
  // DDS 初次发现可带来旧帧；激活前等待新测量，运行后仍锁存故障。
  const uint64_t motion_stamp_ns = stamp_to_ns(message->header.stamp);
  if (motion_stamp_ns < session_time_floor_ns_) {
    if (active_) fail("invalid motion snapshot");
    return;
  }
  uint64_t seen_mask = 0ULL;
  for (const auto &state : message->states) {
    if (state.motor_id == 0U || state.motor_id > kIdMax) {
      fail("invalid or duplicate motion motor id");
      return;
    }
    const uint64_t bit = 1ULL << (state.motor_id - 1U);
    if ((seen_mask & bit) != 0ULL) {
      fail("invalid or duplicate motion motor id");
      return;
    }
    seen_mask |= bit;
    if ((expected_can_mask_ & bit) == 0ULL) {
      continue;
    }
    if (!healthy_motion_source(state.target_source)) {
      fail("invalid motion snapshot id/source/value/age");
      return;
    }
    if (!std::isfinite(state.position) || !std::isfinite(state.velocity) ||
        !std::isfinite(state.effort) || state.state_age_ms == std::numeric_limits<uint32_t>::max()) {
      if (!active_) {
        return;
      }
      fail("invalid motion snapshot id/source/value/age");
      return;
    }
  }
  if ((seen_mask & expected_can_mask_) != expected_can_mask_) {
    fail("motion snapshot misses configured actuator");
    return;
  }
  const auto now = Clock::now();
  if (!source_stamp_ok(motion_stamp_ns, now, kMotionFresh, now)) {
    motion_valid_ = false;
    latest_motion_.reset();
    if (active_ && writer_enabled_) {
      const auto delta_ms = (static_cast<int64_t>(now_ns()) - static_cast<int64_t>(motion_stamp_ns)) / 1000000LL;
      fail("motion snapshot is stale (source_delta_ms=" + std::to_string(delta_ms) + ")");
    }
    return;
  }
  const auto received_ns = now_ns();
  const auto delay_ns = received_ns > motion_stamp_ns ?
    received_ns - motion_stamp_ns : 0U;
  // 桥已累计部分源延迟；保守再次计入以覆盖桥到本回调的排队时间。
  const uint64_t source_delay_ms = (delay_ns + 999999U) / 1000000U;
  for (const auto &state : message->states) {
    if ((expected_can_mask_ & (1ULL << (state.motor_id - 1U))) != 0ULL &&
        static_cast<uint64_t>(state.state_age_ms) + source_delay_ms > kMotionFresh.count()) {
      motion_valid_ = false;
      latest_motion_.reset();
      if (active_ && writer_enabled_) {
        fail("motion snapshot is stale (motor_id=" + std::to_string(state.motor_id) +
             ", state_age_ms=" + std::to_string(state.state_age_ms) +
             ", source_delay_ms=" + std::to_string(source_delay_ms) + ")");
      }
      return;
    }
  }
  if (motion_seq_ != 0U && !newer(message->seq, motion_seq_)) {
    fail("motion sequence is replay or out of order");
    return;
  }
  motion_seq_ = message->seq;
  latest_motion_ = *message;
  auto &states = latest_motion_->states;
  states.erase(std::remove_if(states.begin(), states.end(), [this](const auto &state) {
    return (expected_can_mask_ & (1ULL << (state.motor_id - 1U))) == 0ULL;
  }), states.end());
  motion_received_ = now;
  motion_source_delay_ms_ = source_delay_ms;
  motion_valid_ = true;
}

void MicroRosSystem::on_control(const Control::SharedPtr message) {
  if (expected_can_ids_.empty()) {
    return;
  }
  const uint64_t control_stamp_ns = message ? stamp_to_ns(message->header.stamp) : 0U;
  if (!message || message->schema_version != Control::SCHEMA_VERSION ||
      message->session_id == 0U || message->sequence == 0U || control_stamp_ns == 0U ||
      message->motors.size() > kIdMax) {
    fail("invalid control snapshot header/coverage");
    return;
  }
  uint64_t seen_mask = 0ULL;
  for (const auto &state : message->motors) {
    if (state.motor_id == 0U || state.motor_id > kIdMax) {
      fail("invalid or duplicate control motor id");
      return;
    }
    const uint64_t bit = 1ULL << (state.motor_id - 1U);
    if ((seen_mask & bit) != 0ULL) {
      fail("invalid or duplicate control motor id");
      return;
    }
    seen_mask |= bit;
    if ((expected_can_mask_ & bit) != 0ULL &&
        (state.unified_fault_code != 0U || state.vendor_fault_code != 0U ||
         state.control_lifecycle ==
           firmware_msgs::msg::MotorState::CONTROL_LIFECYCLE_ERROR_PROCESSING)) {
      fail("configured motor reports a current fault");
      return;
    }
  }
  if ((seen_mask & expected_can_mask_) != expected_can_mask_) {
    fail("control snapshot misses configured actuator");
    return;
  }
  const auto now = Clock::now();
  if (!source_stamp_ok(control_stamp_ns, now, kControlFresh, now)) {
    control_valid_ = false;
    latest_control_.reset();
    if (active_ && writer_enabled_) fail("control stream snapshot is stale");
    return;
  }
  if (control_session_ != message->session_id) {
    if (active_ && control_session_ != 0U) {
      fail("control session changed while active");
      return;
    }
    control_session_ = message->session_id;
    session_time_floor_ns_ = control_stamp_ns;
    control_seq_ = 0U;
    motion_seq_ = 0U;
    last_mapped_motion_seq_ = 0U;
    last_mapping_complete_ = false;
    latest_motion_.reset();
    motion_valid_ = false;
  } else if (control_seq_ != 0U && !newer(message->sequence, control_seq_)) {
    fail("control sequence is replay or out of order");
    return;
  }
  control_seq_ = message->sequence;
  latest_control_ = *message;
  auto &states = latest_control_->motors;
  states.erase(std::remove_if(states.begin(), states.end(), [this](const auto &state) {
    return !expected_can_ids_.count(state.motor_id);
  }), states.end());
  control_received_ = now;
  control_valid_ = true;
}

void MicroRosSystem::on_neck_state(const NeckState::SharedPtr message) {
  if (!has_neck_actuators_ || !message || message->sequence == 0U) {
    return;
  }
  const uint64_t neck_stamp_ns = stamp_to_ns(message->header.stamp);
  const auto now = Clock::now();
  if (!source_stamp_ok(neck_stamp_ns, now, kNeckFresh, now)) {
    return;
  }
  if (control_session_ != 0U && message->session_id != 0U &&
      message->session_id != control_session_) {
    return;
  }
  if (expected_can_ids_.empty() && control_session_ == 0U && message->session_id != 0U) {
    control_session_ = message->session_id;
    session_time_floor_ns_ = neck_stamp_ns;
  }
  if (message->session_id != last_neck_session_) {
    last_neck_session_ = message->session_id;
    neck_seq_ = 0U;
    prev_neck_valid_.fill(false);
  } else if (neck_seq_ != 0U && !newer(message->sequence, neck_seq_)) {
    return;
  }
  neck_seq_ = message->sequence;
  const double raw_per_rad = neck_raw_per_rad();
  for (std::size_t k = 0U; k < 8U; ++k) {
    const bool valid = (((message->position_valid_mask >> k) & 1U) != 0U) &&
      message->position_age_ms[k] <= 300U;
    if (!valid) {
      neck_servo_valid_[k] = 0U;
      continue;
    }
    const double pos_rad =
      (static_cast<double>(message->position_raw[k]) - kNeckRawCenter) / raw_per_rad;
    double vel_rad_s = neck_actuators_cache_[k].velocity;
    if (prev_neck_valid_[k] && neck_stamp_ns > prev_neck_stamp_ns_[k]) {
      const double dt_s =
        static_cast<double>(neck_stamp_ns - prev_neck_stamp_ns_[k]) * 1e-9;
      if (dt_s >= 0.005 && dt_s <= 0.25) {
        vel_rad_s = (pos_rad - prev_neck_pos_[k]) / dt_s;
        prev_neck_pos_[k] = pos_rad;
        prev_neck_stamp_ns_[k] = neck_stamp_ns;
      } else if (dt_s > 0.25) {
        vel_rad_s = 0.0;
        prev_neck_pos_[k] = pos_rad;
        prev_neck_stamp_ns_[k] = neck_stamp_ns;
      }
    } else {
      vel_rad_s = 0.0;
      prev_neck_pos_[k] = pos_rad;
      prev_neck_stamp_ns_[k] = neck_stamp_ns;
      prev_neck_valid_[k] = true;
    }
    const double eff_nm = (((message->current_valid_mask >> k) & 1U) != 0U)
      ? (static_cast<double>(message->current_raw[k]) * kNeckCurrentToNm)
      : 0.0;
    neck_actuators_cache_[k] = robot_transmission::Axis(pos_rad, vel_rad_s, eff_nm);
    neck_servo_valid_[k] = 1U;
  }
  latest_neck_state_ = *message;
  neck_received_ = now;
  neck_valid_ = true;
}

bool MicroRosSystem::neck_current(const TimePoint &now) const {
  if (!has_neck_actuators_ || !neck_valid_ || !latest_neck_state_) {
    return false;
  }
  if (control_session_ != 0U && latest_neck_state_->session_id != 0U &&
      latest_neck_state_->session_id != control_session_) {
    return false;
  }
  const uint64_t neck_stamp_ns = stamp_to_ns(latest_neck_state_->header.stamp);
  return source_stamp_ok(neck_stamp_ns, neck_received_, kNeckFresh, now);
}

bool MicroRosSystem::motion_current(const TimePoint &now, bool latch, std::string &error) {
  if (expected_can_ids_.empty()) {
    if (!neck_current(now)) {
      error = "fresh neck telemetry is unavailable";
      return latch ? fail(error) : false;
    }
    return true;
  }
  if (!motion_valid_ || !latest_motion_) {
    error = "fresh complete motion feedback is unavailable";
    return latch ? fail(error) : false;
  }
  const uint64_t motion_stamp_ns = stamp_to_ns(latest_motion_->header.stamp);
  if (motion_stamp_ns < session_time_floor_ns_ ||
      !source_stamp_ok(motion_stamp_ns, motion_received_, kMotionFresh, now)) {
    error = "motion feedback is stale or predates control session";
    return latch ? fail(error) : false;
  }
  for (const auto &state : latest_motion_->states) {
    const uint64_t read_elapsed_ms = elapsed_ms(motion_received_, now);
    if (static_cast<uint64_t>(state.state_age_ms) + motion_source_delay_ms_ +
        read_elapsed_ms >
        static_cast<uint64_t>(kMotionFresh.count())) {
      error = "measured motion feedback exceeds " +
              std::to_string(kMotionFresh.count()) + " ms (motor_id=" +
              std::to_string(state.motor_id) +
              ", state_age_ms=" + std::to_string(state.state_age_ms) +
              ", source_delay_ms=" + std::to_string(motion_source_delay_ms_) +
              ", elapsed_ms=" + std::to_string(read_elapsed_ms) + ")";
      return latch ? fail(error) : false;
    }
  }
  return true;
}

bool MicroRosSystem::control_current(const TimePoint &now, bool latch, std::string &error) {
  if (expected_can_ids_.empty()) {
    if (!neck_current(now)) {
      error = "fresh neck state is unavailable";
      return latch ? fail(error) : false;
    }
    return true;
  }
  if (!control_valid_ || !latest_control_) {
    error = "control stream snapshot is unavailable";
    return latch ? fail(error) : false;
  }
  const uint64_t control_stamp_ns = stamp_to_ns(latest_control_->header.stamp);
  if (!source_stamp_ok(control_stamp_ns, control_received_, kControlFresh, now)) {
    error = "control stream freshness rejected: source_age_ms=" + std::to_string(
      (static_cast<int64_t>(now_ns()) - static_cast<int64_t>(control_stamp_ns)) / 1000000.0) +
      ", receive_age_ms=" + std::to_string(elapsed_ms(control_received_, now)) +
      ", sequence=" + std::to_string(latest_control_->sequence);
    return latch ? fail(error) : false;
  }
  return true;
}

bool MicroRosSystem::controls_armed(const TimePoint &now, std::string &error) const {
  bool can_enabled = false;
  if (!expected_can_ids_.empty()) {
    if (!latest_control_) {
      return false;
    }
    for (const auto &state : latest_control_->motors) {
      if (!state.policy_enabled) {
        continue;
      }
      can_enabled = true;
      if (!state.online ||
          state.control_lifecycle != firmware_msgs::msg::MotorState::CONTROL_LIFECYCLE_ACTIVE ||
          !healthy_execution(state.execution_state) ||
          state.unified_fault_code != 0U || state.vendor_fault_code != 0U) {
        error = "enabled motor lacks ACTIVE, healthy policy (motor_id=" +
                std::to_string(state.motor_id) +
                ", online=" + std::to_string(state.online ? 1 : 0) +
                ", lifecycle=" + std::to_string(state.control_lifecycle) +
                ", exec=" + std::to_string(state.execution_state) +
                ", ufault=" + std::to_string(state.unified_fault_code) +
                ", vfault=" + std::to_string(state.vendor_fault_code) + ")";
        return false;
      }
    }
  }
  const bool neck_armed = has_neck_actuators_ && neck_current(now) &&
    latest_neck_state_->startup_state == NeckState::STARTUP_READY &&
    !latest_neck_state_->fault_latched &&
    (latest_neck_state_->enabled_mask & expected_neck_mask_) != 0U;
  if (!can_enabled && !neck_armed) {
    error = "no configured motor has an enabled policy";
    return false;
  }
  return true;
}

bool MicroRosSystem::update_states(const TimePoint &now, bool latch, std::string &error,
                                   bool allow_partial_mapping) {
  if (!motion_current(now, latch, error)) {
    return false;
  }
  const uint32_t cur_neck_seq = neck_current(now) ? latest_neck_state_->sequence : 0U;
  const uint32_t cur_motion_seq = (!expected_can_ids_.empty() && latest_motion_) ? latest_motion_->seq : 0U;
  if ((expected_can_ids_.empty() || (last_mapped_motion_seq_ != 0U && cur_motion_seq == last_mapped_motion_seq_)) &&
      (!has_neck_actuators_ || cur_neck_seq == last_mapped_neck_seq_) &&
      (last_mapping_complete_ || allow_partial_mapping)) {
    return true;
  }
  std::fill(rt_actuator_present_.begin(), rt_actuator_present_.end(), 0U);
  if (!expected_can_ids_.empty() && latest_motion_) {
    for (const auto &state : latest_motion_->states) {
      if (state.motor_id > 0U && state.motor_id <= kIdMax && expected_can_ids_.count(state.motor_id)) {
        const int ai = motor_id_to_actuator_idx_[state.motor_id];
        if (ai >= 0) {
          rt_actuators_in_[static_cast<std::size_t>(ai)] =
            robot_transmission::Axis(state.position, state.velocity, state.effort);
          rt_actuator_present_[static_cast<std::size_t>(ai)] = 1U;
        }
      }
    }
    for (const uint16_t can_id : expected_can_ids_) {
      const int ai = motor_id_to_actuator_idx_[can_id];
      if (ai < 0 || rt_actuator_present_[static_cast<std::size_t>(ai)] == 0U) {
        error = "motion snapshot misses configured actuator";
        return latch ? fail(error) : false;
      }
    }
  }
  const bool neck_ok_now = neck_current(now);
  if (has_neck_actuators_ && neck_ok_now) {
    for (std::size_t k = 0U; k < 8U; ++k) {
      const int ai = neck_servo_to_actuator_idx_[k];
      if (ai >= 0 && neck_servo_valid_[k] != 0U) {
        rt_actuators_in_[static_cast<std::size_t>(ai)] = neck_actuators_cache_[k];
        rt_actuator_present_[static_cast<std::size_t>(ai)] = 1U;
      }
    }
  }

  const auto invalid = std::numeric_limits<double>::quiet_NaN();
  std::string mapping_error;
  const auto &groups = model_->groups();
  for (std::size_t group_idx = 0; group_idx < model_->group_count(); ++group_idx) {
    const auto &group_joint_indices = model_->group_joint_indices(group_idx);
    const auto &group_act_indices = model_->group_actuator_indices(group_idx);
    const bool is_neck_group = group_idx < group_is_neck_.size() && group_is_neck_[group_idx] != 0U;
    bool all_present = true;
    for (const std::size_t ai : group_act_indices) {
      if (rt_actuator_present_[ai] == 0U) {
        all_present = false;
        break;
      }
    }
    const char *rt_err = nullptr;
    const bool group_ok = all_present && model_->actuator_to_joint_group_rt(
      group_idx,
      rt_actuators_in_.data(), rt_actuators_in_.size(),
      rt_joints_out_.data(), rt_joints_out_.size(),
      &rt_err);
    if (group_ok) {
      for (const std::size_t mi : group_joint_indices) {
        const std::size_t hw_idx = model_joint_to_hw_idx_[mi];
        const auto &axis = rt_joints_out_[mi];
        position_[hw_idx] = axis.position;
        velocity_[hw_idx] = axis.velocity;
        effort_[hw_idx] = axis.effort;
      }
    } else if (is_neck_group && !expected_can_ids_.empty()) {
      // 颈部故障/未上电隔离：保持现有或零位有限关节角，绝不拖垮 CAN 全身控制环。
      for (const std::size_t mi : group_joint_indices) {
        const std::size_t hw_idx = model_joint_to_hw_idx_[mi];
        if (!std::isfinite(position_[hw_idx])) {
          position_[hw_idx] = 0.0;
        }
        velocity_[hw_idx] = 0.0;
        effort_[hw_idx] = 0.0;
      }
    } else {
      for (const std::size_t mi : group_joint_indices) {
        const std::size_t hw_idx = model_joint_to_hw_idx_[mi];
        position_[hw_idx] = invalid;
        velocity_[hw_idx] = invalid;
        effort_[hw_idx] = invalid;
      }
      if (mapping_error.empty()) {
        const char *reason = all_present ? (rt_err ? rt_err : "failed") : "missing neck telemetry";
        mapping_error = "transmission feedback mapping failed (" + groups[group_idx].name + "): " + reason;
      }
    }
  }
  last_mapped_motion_seq_ = cur_motion_seq;
  last_mapped_neck_seq_ = cur_neck_seq;
  if (mapping_error.empty()) {
    last_mapping_complete_ = true;
    return true;
  }
  last_mapping_complete_ = false;
  error = mapping_error;
  if (allow_partial_mapping) {
    if (node_) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "partial transmission feedback: %s", error.c_str());
    }
    return true;
  }
  return latch ? fail(error) : false;
}

hardware_interface::return_type MicroRosSystem::perform_command_mode_switch(
  const std::vector<std::string> &start_interfaces,
  const std::vector<std::string> &stop_interfaces) {
  std::set<std::string> next;
  std::set<std::string> started;
  if (!transitioned_claims(start_interfaces, stop_interfaces, next, started)) {
    close_writer();
    return hardware_interface::return_type::ERROR;
  }
  const bool start_motion = std::any_of(started.begin(), started.end(),
    [this](const auto &name) { return required_command_interfaces_.count(name); });
  const bool motion_claimed = std::includes(next.begin(), next.end(),
    required_command_interfaces_.begin(), required_command_interfaces_.end());
  const bool effort_claimed = !effort_command_interfaces_.empty() &&
    std::includes(next.begin(), next.end(),
                  effort_command_interfaces_.begin(), effort_command_interfaces_.end());
  const bool any_claimed = motion_claimed || effort_claimed;
  const bool opening_writer = (!writer_enabled_ && any_claimed) || start_motion;
  const bool effort_changed = std::any_of(start_interfaces.begin(), start_interfaces.end(),
    [this](const auto &name) { return effort_command_interfaces_.count(name); }) ||
    std::any_of(stop_interfaces.begin(), stop_interfaces.end(),
    [this](const auto &name) { return effort_command_interfaces_.count(name); });
  if (start_motion || effort_changed || !any_claimed) {
    std::fill(command_effort_.begin(), command_effort_.end(), 0.0);
  }
  if (opening_writer) {
    const auto now = Clock::now();
    std::string error;
    if (!active_ || faulted_ || !control_current(now, false, error) ||
        !update_states(now, false, error)) {
      close_writer();
      return hardware_interface::return_type::ERROR;
    }
    for (std::size_t index = 0; index < info_.joints.size(); ++index) {
      command_position_[index] = position_[index];
      command_velocity_[index] = 0.0;
    }
    writer_enabled_ = true;
    armed_ = controls_armed(now, error);
  } else if (!any_claimed) {
    close_writer();
  } else if (!motion_claimed && effort_claimed) {
    const auto invalid = std::numeric_limits<double>::quiet_NaN();
    for (std::size_t index = 0; index < info_.joints.size(); ++index) {
      const bool keep_gravity_hold =
        gravity_hold_joint_[index] && std::isfinite(command_position_[index]);
      if (!keep_gravity_hold && std::isfinite(position_[index])) {
        command_position_[index] = position_[index];
      }
      command_velocity_[index] = 0.0;
      recovery_min_[index] = invalid;
      recovery_max_[index] = invalid;
    }
  }
  claimed_command_interfaces_ = std::move(next);
  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    rt_effort_claimed_[index] =
      claimed_command_interfaces_.count(info_.joints[index].name + "/effort") ? 1U : 0U;
  }
  rt_motion_claimed_ = std::includes(
    claimed_command_interfaces_.begin(), claimed_command_interfaces_.end(),
    required_command_interfaces_.begin(), required_command_interfaces_.end());
  return hardware_interface::return_type::OK;
}

bool MicroRosSystem::command_valid(std::string &error) {
  if (command_position_.size() != info_.joints.size() ||
      command_velocity_.size() != info_.joints.size() ||
      command_effort_.size() != info_.joints.size() ||
      recovery_min_.size() != info_.joints.size() ||
      recovery_max_.size() != info_.joints.size()) {
    error = "command interface storage is invalid";
    return false;
  }
  const bool motion_claimed = rt_motion_claimed_;
  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    double &position = command_position_[index];
    double &velocity = command_velocity_[index];
    if (!std::isfinite(position) || !std::isfinite(velocity)) {
      error = "joint command is NaN/Inf: " + info_.joints[index].name;
      return false;
    }
    if (motion_claimed) {
      position = normalize_boundary_roundoff(position, position_limits_[index].min,
                                            position_limits_[index].max);
      velocity = normalize_boundary_roundoff(velocity, velocity_limits_[index].min,
                                            velocity_limits_[index].max);
      constexpr double kHoldComplianceRad = 0.02;
      constexpr double kComplianceBulgeRad = 0.002;
      const double measured = index < position_.size()
        ? position_[index] : std::numeric_limits<double>::quiet_NaN();
      const bool below_min = !within(position_limits_[index].min, position, false);
      const bool above_max = !within(position_limits_[index].max, position, true);
      const auto invalid = std::numeric_limits<double>::quiet_NaN();
      if (!below_min && !above_max) {
        recovery_min_[index] = invalid;
        recovery_max_[index] = invalid;
      } else {
        bool compliance_ok = false;
        if (above_max && !below_min && position_limits_[index].max) {
          const double max_limit = *position_limits_[index].max;
          double ceil = invalid;
          if (std::isfinite(recovery_max_[index])) {
            ceil = recovery_max_[index];
          } else if (std::isfinite(measured) &&
                     measured >= max_limit - kComplianceBulgeRad &&
                     (measured - max_limit) <= kHoldComplianceRad) {
            ceil = std::min(max_limit + kHoldComplianceRad,
                            std::max(measured, max_limit) + kComplianceBulgeRad);
          }
          if (std::isfinite(ceil) &&
              (position - max_limit) <= kHoldComplianceRad &&
              position <= ceil + 1e-6) {
            compliance_ok = true;
            recovery_max_[index] = ceil;
            recovery_min_[index] = invalid;
          }
        } else if (below_min && !above_max && position_limits_[index].min) {
          const double min_limit = *position_limits_[index].min;
          double floor = invalid;
          if (std::isfinite(recovery_min_[index])) {
            floor = recovery_min_[index];
          } else if (std::isfinite(measured) &&
                     measured <= min_limit + kComplianceBulgeRad &&
                     (min_limit - measured) <= kHoldComplianceRad) {
            floor = std::max(min_limit - kHoldComplianceRad,
                             std::min(measured, min_limit) - kComplianceBulgeRad);
          }
          if (std::isfinite(floor) &&
              (min_limit - position) <= kHoldComplianceRad &&
              position >= floor - 1e-6) {
            compliance_ok = true;
            recovery_min_[index] = floor;
            recovery_max_[index] = invalid;
          }
        }
        if (!compliance_ok) {
          error = "joint position command exceeds host position limit: " + info_.joints[index].name;
          return false;
        }
      }
      if (!within(velocity_limits_[index].min, velocity, false) ||
          !within(velocity_limits_[index].max, velocity, true)) {
        error = "joint velocity command exceeds URDF limit: " + info_.joints[index].name;
        return false;
      }
    }
    if (rt_effort_claimed_[index] != 0U) {
      const double effort = command_effort_[index];
      if (!std::isfinite(effort) || !within(effort_limits_[index].min, effort, false) ||
          !within(effort_limits_[index].max, effort, true)) {
        error = "joint effort command is nonfinite or exceeds URDF limit: " + info_.joints[index].name;
        return false;
      }
    }
  }
  return true;
}

bool MicroRosSystem::publish(bool commanded, std::string &error) {
  const auto stamp = ns_to_stamp(now_ns());
  if (commanded) {
    for (std::size_t index = 0; index < info_.joints.size(); ++index) {
      const std::size_t mi = hw_joint_to_model_idx_[index];
      const double effort = rt_effort_claimed_[index] != 0U ? command_effort_[index] : 0.0;
      rt_joints_in_[mi] = robot_transmission::Axis(
        command_position_[index], command_velocity_[index], effort);
      rt_measured_positions_[mi] = position_[index];
    }
    const char *rt_err = nullptr;
    if (!model_->joint_to_actuator_rt(
          rt_joints_in_.data(), rt_measured_positions_.data(), rt_joints_in_.size(),
          rt_actuators_out_.data(), rt_actuators_out_.size(), &rt_err)) {
      error = "transmission command mapping failed: " + std::string(rt_err ? rt_err : "failed");
      return false;
    }
  }

  if (!expected_can_ids_.empty() && command_pub_) {
    rt_command_msg_.targets.clear();
    rt_command_msg_.header.stamp = stamp;
    rt_command_msg_.session_id = control_session_;
    rt_command_msg_.lease_id = (latest_control_ && latest_control_->lease_id != 0U)
      ? latest_control_->lease_id : 0U;
    if (++command_seq_ == 0U) {
      ++command_seq_;
    }
    rt_command_msg_.sequence = command_seq_;
    if (commanded && latest_control_) {
      std::fill(rt_motor_enabled_.begin(), rt_motor_enabled_.end(), 0U);
      for (const auto &state : latest_control_->motors) {
        if (state.motor_id > 0U && state.motor_id <= kIdMax &&
            expected_can_ids_.count(state.motor_id) && state.policy_enabled) {
          const int ai = motor_id_to_actuator_idx_[state.motor_id];
          if (ai >= 0) {
            rt_motor_enabled_[static_cast<std::size_t>(ai)] = 1U;
          }
        }
      }
      for (std::size_t ai = 0; ai < actuator_idx_to_motor_id_.size(); ++ai) {
        const uint16_t mid = actuator_idx_to_motor_id_[ai];
        if (rt_motor_enabled_[ai] == 0U || motor_id_to_neck_servo_[mid] != 0U) {
          continue;
        }
        const auto &axis = rt_actuators_out_[ai];
        firmware_msgs::msg::MotorCommandTarget target;
        target.motor_id = mid;
        target.position = static_cast<float>(axis.position);
        target.velocity = static_cast<float>(axis.velocity);
        target.effort = static_cast<float>(axis.effort);
        if (!std::isfinite(target.position) || !std::isfinite(target.velocity) ||
            !std::isfinite(target.effort)) {
          error = "actuator command exceeds wire float range";
          return false;
        }
        rt_command_msg_.targets.push_back(target);
      }
    }
    command_pub_->publish(rt_command_msg_);
  }

  if (has_neck_actuators_ && commanded && neck_command_pub_ && neck_current(Clock::now()) &&
      latest_neck_state_->startup_state == NeckState::STARTUP_READY &&
      !latest_neck_state_->fault_latched) {
    const uint8_t active_mask =
      static_cast<uint8_t>(latest_neck_state_->enabled_mask & expected_neck_mask_);
    if (active_mask != 0U) {
      NeckCommand neck_msg;
      neck_msg.header.stamp = stamp;
      neck_msg.session_id = control_session_;
      if (++neck_command_seq_ == 0U) {
        ++neck_command_seq_;
      }
      neck_msg.sequence = neck_command_seq_;
      neck_msg.axis_mask = active_mask;
      const double raw_per_rad = neck_raw_per_rad();
      for (std::size_t k = 0U; k < 8U; ++k) {
        if ((active_mask & (1U << k)) == 0U) {
          continue;
        }
        const int ai = neck_servo_to_actuator_idx_[k];
        if (ai < 0) {
          continue;
        }
        const double raw_f =
          kNeckRawCenter + rt_actuators_out_[static_cast<std::size_t>(ai)].position * raw_per_rad;
        if (!std::isfinite(raw_f)) {
          error = "neck actuator command is nonfinite";
          return false;
        }
        const long long raw_i = std::clamp(std::llround(raw_f), 0LL, 4095LL);
        neck_msg.position_raw[k] = static_cast<int16_t>(raw_i);
      }
      neck_command_pub_->publish(neck_msg);
    }
  }
  return true;
}

hardware_interface::CallbackReturn
MicroRosSystem::on_activate(const rclcpp_lifecycle::State &previous_state) {
  static_cast<void>(previous_state);
  if (!node_ || !executor_) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  active_ = false;
  armed_ = false;
  close_writer();
  claimed_command_interfaces_.clear();
  std::fill(rt_effort_claimed_.begin(), rt_effort_claimed_.end(), 0U);
  rt_motion_claimed_ = false;
  prev_neck_enabled_mask_ = 0U;
  faulted_ = false;
  motion_valid_ = false;
  control_valid_ = false;
  neck_valid_ = false;
  latest_motion_.reset();
  latest_control_.reset();
  latest_neck_state_.reset();
  neck_servo_valid_.fill(0U);
  prev_neck_valid_.fill(false);
  control_session_ = 0U;
  last_neck_session_ = 0U;
  session_time_floor_ns_ = 0U;
  motion_seq_ = 0U;
  neck_seq_ = 0U;
  last_mapped_motion_seq_ = 0U;
  last_mapped_neck_seq_ = 0U;
  last_mapping_complete_ = false;
  control_seq_ = 0U;
  // 首次 DDS 发现可能超过 1 秒，运行期各反馈流的保护窗口保持独立。
  std::string last_error;
  const auto deadline = Clock::now() + std::chrono::seconds(5);
  while (Clock::now() < deadline) {
    executor_->spin_some();
    if (faulted_) {
      return hardware_interface::CallbackReturn::ERROR;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    const auto now = Clock::now();
    std::string error;
    if (control_current(now, false, error) && update_states(now, false, error, true)) {
      for (std::size_t index = 0; index < info_.joints.size(); ++index) {
        command_position_[index] = position_[index];
        command_velocity_[index] = 0.0;
      }
      active_ = true;
      armed_ = controls_armed(now, error);
      prev_neck_enabled_mask_ =
        (has_neck_actuators_ && neck_current(now) &&
         latest_neck_state_->startup_state == NeckState::STARTUP_READY &&
         !latest_neck_state_->fault_latched)
          ? static_cast<uint8_t>(latest_neck_state_->enabled_mask & expected_neck_mask_)
          : 0U;
      if (latest_control_ && latest_control_->command_sequence > command_seq_) {
        command_seq_ = latest_control_->command_sequence;
      }
      if (!publish(false, error)) {
        active_ = false;
        return hardware_interface::CallbackReturn::ERROR;
      }
      return hardware_interface::CallbackReturn::SUCCESS;
    }
    last_error = error;
  }
  RCLCPP_ERROR(node_->get_logger(), "activation timed out waiting for fresh complete feedback: %s", last_error.c_str());
  return hardware_interface::CallbackReturn::ERROR;
}

hardware_interface::CallbackReturn
MicroRosSystem::on_deactivate(const rclcpp_lifecycle::State &previous_state) {
  static_cast<void>(previous_state);
  std::string error;
  if (node_ && !publish(false, error)) {
    RCLCPP_ERROR(node_->get_logger(), "failed to publish stop snapshot: %s", error.c_str());
  }
  active_ = false;
  armed_ = false;
  close_writer();
  claimed_command_interfaces_.clear();
  std::fill(rt_effort_claimed_.begin(), rt_effort_claimed_.end(), 0U);
  rt_motion_claimed_ = false;
  prev_neck_enabled_mask_ = 0U;
  faulted_ = false;
  motion_valid_ = false;
  control_valid_ = false;
  neck_valid_ = false;
  last_mapped_motion_seq_ = 0U;
  last_mapped_neck_seq_ = 0U;
  last_mapping_complete_ = false;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type
MicroRosSystem::read(const rclcpp::Time &time, const rclcpp::Duration &period) {
  static_cast<void>(time);
  static_cast<void>(period);
  if (!active_ || faulted_) {
    return hardware_interface::return_type::ERROR;
  }
  try {
    executor_->spin_some();
  } catch (const std::exception &exception) {
    fail("ROS callback failed: " + std::string(exception.what()));
    return hardware_interface::return_type::ERROR;
  }
  if (faulted_) {
    return hardware_interface::return_type::ERROR;
  }
  const auto now = Clock::now();
  std::string error;
  if (!control_current(now, writer_enabled_, error) ||
      !update_states(now, writer_enabled_, error, !writer_enabled_)) {
    if (writer_enabled_) {
      return hardware_interface::return_type::ERROR;
    }
    const auto invalid = std::numeric_limits<double>::quiet_NaN();
    std::fill(position_.begin(), position_.end(), invalid);
    std::fill(velocity_.begin(), velocity_.end(), invalid);
    std::fill(effort_.begin(), effort_.end(), invalid);
    last_mapped_motion_seq_ = 0U;
    last_mapped_neck_seq_ = 0U;
    last_mapping_complete_ = false;
    armed_ = false;
    return hardware_interface::return_type::OK;
  }
  if (!writer_enabled_) {
    armed_ = false;
  } else if (controls_armed(now, error)) {
    armed_ = true;
  } else if (armed_) {
    fail(error);
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type
MicroRosSystem::write(const rclcpp::Time &time, const rclcpp::Duration &period) {
  static_cast<void>(time);
  static_cast<void>(period);
  if (!active_) {
    return hardware_interface::return_type::ERROR;
  }
  std::string error;
  if (faulted_) {
    publish(false, error);
    return hardware_interface::return_type::ERROR;
  }
  if (!writer_enabled_) {
    return publish(false, error) ? hardware_interface::return_type::OK :
      hardware_interface::return_type::ERROR;
  }
  const auto now = Clock::now();
  if (!control_current(now, true, error) || !update_states(now, true, error)) {
    const bool sent = publish(false, error);
    static_cast<void>(sent);
    return hardware_interface::return_type::ERROR;
  }
  if (!controls_armed(now, error)) {
    if (armed_) {
      fail(error);
      publish(false, error);
      return hardware_interface::return_type::ERROR;
    }
    if (!publish(false, error)) {
      return hardware_interface::return_type::ERROR;
    }
    return hardware_interface::return_type::OK;
  }
  armed_ = true;
  const bool motion_claimed = rt_motion_claimed_;
  const uint8_t cur_neck_mask =
    (has_neck_actuators_ && neck_current(now) &&
     latest_neck_state_->startup_state == NeckState::STARTUP_READY &&
     !latest_neck_state_->fault_latched)
      ? static_cast<uint8_t>(latest_neck_state_->enabled_mask & expected_neck_mask_)
      : 0U;
  const uint8_t newly_enabled_neck =
    static_cast<uint8_t>(cur_neck_mask & static_cast<uint8_t>(~prev_neck_enabled_mask_));
  if (newly_enabled_neck != 0U) {
    constexpr double kNeckLateEnableJumpRad = 0.15;
    for (std::size_t gi = 0; gi < model_->group_count(); ++gi) {
      if (gi >= group_is_neck_.size() || group_is_neck_[gi] == 0U) {
        continue;
      }
      for (const std::size_t mi : model_->group_joint_indices(gi)) {
        const std::size_t hw_idx = model_joint_to_hw_idx_[mi];
        if (!std::isfinite(position_[hw_idx])) {
          continue;
        }
        if (motion_claimed) {
          if (std::isfinite(command_position_[hw_idx]) &&
              std::abs(command_position_[hw_idx] - position_[hw_idx]) > kNeckLateEnableJumpRad) {
            fail("neck enabled while motion target diverges from measured pose: " +
                 info_.joints[hw_idx].name);
            publish(false, error);
            return hardware_interface::return_type::ERROR;
          }
        } else {
          command_position_[hw_idx] = position_[hw_idx];
          command_velocity_[hw_idx] = 0.0;
        }
      }
    }
  }
  prev_neck_enabled_mask_ = cur_neck_mask;
  if (!motion_claimed) {
    auto hold_group_enabled = [this, cur_neck_mask](std::size_t index) {
      if (gravity_hold_motor_ids_[index].empty()) {
        return false;
      }
      for (const uint16_t motor_id : gravity_hold_motor_ids_[index]) {
        const uint8_t servo_id =
          (motor_id <= kIdMax) ? motor_id_to_neck_servo_[motor_id] : 0U;
        if (servo_id != 0U) {
          if ((cur_neck_mask & static_cast<uint8_t>(1U << (servo_id - 1U))) == 0U) {
            return false;
          }
          continue;
        }
        if (!latest_control_) {
          return false;
        }
        const auto it = std::find_if(
          latest_control_->motors.begin(), latest_control_->motors.end(),
          [motor_id](const auto &state) { return state.motor_id == motor_id; });
        if (it == latest_control_->motors.end() || !it->policy_enabled) {
          return false;
        }
      }
      return true;
    };
    for (std::size_t index = 0; index < info_.joints.size(); ++index) {
      const bool hold_position = gravity_hold_joint_[index] &&
        std::isfinite(command_position_[index]) && hold_group_enabled(index);
      if (!hold_position) {
        command_position_[index] = position_[index];
      }
      command_velocity_[index] = 0.0;
    }
  }
  if (!command_valid(error)) {
    fail(error);
    publish(false, error);
    return hardware_interface::return_type::ERROR;
  }
  if (!publish(true, error)) {
    fail(error);
    publish(false, error);
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

} // namespace motor_hardware_interface

PLUGINLIB_EXPORT_CLASS(motor_hardware_interface::MicroRosSystem,
                       hardware_interface::SystemInterface)
