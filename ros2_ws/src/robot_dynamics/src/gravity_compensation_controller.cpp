#include "robot_dynamics/gravity_compensation_controller.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_set>

#include "controller_interface/helpers.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace robot_dynamics {
namespace {
constexpr char kJointEffortGainsName[] = "joint_effort_gains";
constexpr char kJointEffortGainsPrefix[] = "joint_effort_gains.";
constexpr double kMaxGravityGain = 2.0;
constexpr double kJointGainInherit = -1.0;
constexpr double kMaxCollisionMarginM = 0.05;
constexpr double kNominalPeriodS = 0.005;

double validate_gain(double gain, const std::string &name) {
  if (!std::isfinite(gain) || gain < 0.0 || gain > kMaxGravityGain) {
    throw std::invalid_argument(name + " must be finite and within [0,2]");
  }
  return gain;
}

double validate_nonnegative(double value, const std::string &name) {
  if (!std::isfinite(value) || value < 0.0) {
    throw std::invalid_argument(name + " must be finite and >= 0");
  }
  return value;
}

double validate_range_open_lo(double value, double lo, double hi, const std::string &name) {
  if (!std::isfinite(value) || value <= lo || value > hi) {
    throw std::invalid_argument(name + " must be finite and within (" +
                                std::to_string(lo) + ", " + std::to_string(hi) + "]");
  }
  return value;
}

double validate_joint_override(double gain, const std::string &name) {
  if (!std::isfinite(gain)) {
    throw std::invalid_argument(name + " must be finite");
  }
  if (gain == kJointGainInherit) {
    return gain;
  }
  if (gain < 0.0 || gain > kMaxGravityGain) {
    throw std::invalid_argument(name + " must be -1 or within [0,2]");
  }
  return gain;
}

std::vector<bool> build_locked_mask(
  const std::vector<std::string> &locked_names,
  const std::unordered_map<std::string, std::size_t> &joint_indices,
  std::size_t joint_count) {
  std::vector<bool> mask(joint_count, false);
  for (const auto &joint : locked_names) {
    const auto found = joint_indices.find(joint);
    if (found == joint_indices.end()) {
      throw std::invalid_argument("unknown joint in locked_joints: " + joint);
    }
    mask[found->second] = true;
  }
  return mask;
}

bool has_prefix(const std::string &value, const char *prefix) {
  const auto length = std::char_traits<char>::length(prefix);
  return value.size() >= length && value.compare(0, length, prefix) == 0;
}
}  // namespace

using CallbackReturn = controller_interface::CallbackReturn;
using Return = controller_interface::return_type;

CallbackReturn GravityCompensationController::on_init() {
  try {
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<std::vector<std::string>>("ignored_joints", {});
    auto_declare<std::vector<std::string>>("assumed_zero_joints", {});
    auto_declare<std::vector<std::string>>("locked_joints", {});
    auto_declare<std::string>("urdf_file", "");
    auto_declare<bool>("enabled", false);
    auto_declare<double>("effort_gain", 1.0);
    auto_declare<std::string>("collision_urdf_file", "");
    auto_declare<std::string>("collision_srdf_file", "");
    auto_declare<bool>("collision_enabled", false);
    auto_declare<double>("collision_margin_m", 0.020);
    auto_declare<double>("collision_stiffness", 600.0);
    auto_declare<double>("collision_damping", 20.0);
    auto_declare<double>("collision_max_force_n", 12.0);
    auto_declare<double>("collision_max_torque", 4.0);
    auto_declare<double>("collision_effort_fraction", 0.5);
    auto_declare<double>("collision_slew_rate_nm_per_s", 40.0);
    auto_declare<double>("collision_ramp_s", 1.0);
    parameter_callback_ = get_node()->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> &parameters) {
        const std::lock_guard<std::mutex> lock(configuration_mutex_);
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = false;
        try {
          const bool configured = configured_.load();
          Parameters next = configured ? current_parameters_ : Parameters{
            get_node()->get_parameter("enabled").as_bool(),
            get_node()->get_parameter("effort_gain").as_double(),
            {},
            {},
            get_node()->get_parameter("collision_enabled").as_bool(),
            get_node()->get_parameter("collision_margin_m").as_double(),
            get_node()->get_parameter("collision_stiffness").as_double(),
            get_node()->get_parameter("collision_damping").as_double(),
            get_node()->get_parameter("collision_max_force_n").as_double(),
            get_node()->get_parameter("collision_max_torque").as_double(),
            get_node()->get_parameter("collision_effort_fraction").as_double(),
            get_node()->get_parameter("collision_slew_rate_nm_per_s").as_double(),
            get_node()->get_parameter("collision_ramp_s").as_double()};
          for (const auto &parameter : parameters) {
            const auto &name = parameter.get_name();
            if (name == "enabled") {
              next.enabled = parameter.as_bool();
            } else if (name == "effort_gain") {
              next.effort_gain = parameter.as_double();
            } else if (name == "collision_enabled") {
              next.collision_enabled = parameter.as_bool();
            } else if (name == "collision_margin_m") {
              next.collision_margin_m = parameter.as_double();
            } else if (name == "collision_stiffness") {
              next.collision_stiffness = parameter.as_double();
            } else if (name == "collision_damping") {
              next.collision_damping = parameter.as_double();
            } else if (name == "collision_max_force_n") {
              next.collision_max_force_n = parameter.as_double();
            } else if (name == "collision_max_torque") {
              next.collision_max_torque = parameter.as_double();
            } else if (name == "collision_effort_fraction") {
              next.collision_effort_fraction = parameter.as_double();
            } else if (name == "collision_slew_rate_nm_per_s") {
              next.collision_slew_rate_nm_per_s = parameter.as_double();
            } else if (name == "collision_ramp_s") {
              next.collision_ramp_s = parameter.as_double();
            } else if (name == "locked_joints") {
              if (configured) {
                next.locked_joints = build_locked_mask(
                  parameter.as_string_array(), joint_indices_, joints_.size());
              }
            } else if (configured && (name == "joints" || name == "urdf_file" || name == "ignored_joints" ||
                                      name == "assumed_zero_joints" || name == "collision_urdf_file" ||
                                      name == "collision_srdf_file")) {
              throw std::invalid_argument(
                "joints, ignored_joints, assumed_zero_joints, urdf_file and collision URDF/SRDF are immutable after configuration");
            } else if (name == kJointEffortGainsName) {
              throw std::invalid_argument("joint_effort_gains must specify per-joint gains");
            } else if (has_prefix(name, kJointEffortGainsPrefix)) {
              const std::string joint = name.substr(
                std::char_traits<char>::length(kJointEffortGainsPrefix));
              if (joint.empty()) {
                throw std::invalid_argument("joint_effort_gains joint name must not be empty");
              }
              const double gain = validate_joint_override(parameter.as_double(), name);
              if (configured) {
                const auto found = joint_indices_.find(joint);
                if (found == joint_indices_.end()) {
                  throw std::invalid_argument("unknown joint in joint_effort_gains: " + joint);
                }
                next.joint_effort_gains[found->second] = gain;
              }
            }
          }
          validate_gain(next.effort_gain, "effort_gain");
          validate_range_open_lo(next.collision_margin_m, 0.0, kMaxCollisionMarginM, "collision_margin_m");
          validate_nonnegative(next.collision_stiffness, "collision_stiffness");
          validate_nonnegative(next.collision_damping, "collision_damping");
          validate_nonnegative(next.collision_max_force_n, "collision_max_force_n");
          validate_nonnegative(next.collision_max_torque, "collision_max_torque");
          validate_range_open_lo(next.collision_effort_fraction, 0.0, 1.0, "collision_effort_fraction");
          validate_nonnegative(next.collision_slew_rate_nm_per_s, "collision_slew_rate_nm_per_s");
          validate_nonnegative(next.collision_ramp_s, "collision_ramp_s");
          if (next.enabled && configured && !model_error_.empty()) {
            throw std::invalid_argument(model_error_);
          }
          if (next.collision_enabled && configured) {
            if (!collision_error_.empty()) {
              throw std::invalid_argument(collision_error_);
            }
            if (!collision_field_) {
              throw std::invalid_argument("collision_urdf_file is not configured");
            }
          }
          if (configured) {
            current_parameters_ = next;
            parameters_.writeFromNonRT(next);
          }
          result.successful = true;
        } catch (const std::exception &error) {
          result.reason = error.what();
        }
        return result;
      });
  } catch (const std::exception &error) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
GravityCompensationController::interfaces(const std::string &type) const {
  controller_interface::InterfaceConfiguration result;
  result.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto &joint : joints_) {
    result.names.push_back(joint + "/" + type);
  }
  return result;
}

controller_interface::InterfaceConfiguration
GravityCompensationController::command_interface_configuration() const {
  return interfaces(hardware_interface::HW_IF_EFFORT);
}

controller_interface::InterfaceConfiguration
GravityCompensationController::state_interface_configuration() const {
  return interfaces(hardware_interface::HW_IF_POSITION);
}

CallbackReturn GravityCompensationController::on_configure(const rclcpp_lifecycle::State &) {
  active_ = false;
  try {
    {
      const std::lock_guard<std::mutex> lock(configuration_mutex_);
      configured_.store(false);
    }
    // Read and declare ROS parameters outside configuration_mutex_ to avoid AB-BA lock inversion with NodeParameters.
    const auto parameters_snapshot = get_node()->get_parameters(
      {"joints", "urdf_file", "enabled", "effort_gain", "ignored_joints", "locked_joints",
       "assumed_zero_joints", "collision_urdf_file", "collision_srdf_file", "collision_enabled",
       "collision_margin_m", "collision_stiffness", "collision_damping", "collision_max_force_n",
       "collision_max_torque", "collision_effort_fraction", "collision_slew_rate_nm_per_s",
       "collision_ramp_s"});
    auto local_joints = parameters_snapshot[0].as_string_array();
    std::unordered_map<std::string, std::size_t> local_joint_indices;
    for (std::size_t i = 0; i < local_joints.size(); ++i) {
      if (local_joints[i].empty() || !local_joint_indices.emplace(local_joints[i], i).second) {
        throw std::invalid_argument("joints must be nonempty and unique");
      }
    }
    if (local_joints.empty()) {
      throw std::invalid_argument("joints must be nonempty and unique");
    }
    Parameters parameters{
      parameters_snapshot[2].as_bool(),
      validate_gain(parameters_snapshot[3].as_double(), "effort_gain"),
      std::vector<double>(local_joints.size(), kJointGainInherit),
      build_locked_mask(
        parameters_snapshot[5].as_string_array(), local_joint_indices, local_joints.size()),
      parameters_snapshot[9].as_bool(),
      validate_range_open_lo(parameters_snapshot[10].as_double(), 0.0, kMaxCollisionMarginM, "collision_margin_m"),
      validate_nonnegative(parameters_snapshot[11].as_double(), "collision_stiffness"),
      validate_nonnegative(parameters_snapshot[12].as_double(), "collision_damping"),
      validate_nonnegative(parameters_snapshot[13].as_double(), "collision_max_force_n"),
      validate_nonnegative(parameters_snapshot[14].as_double(), "collision_max_torque"),
      validate_range_open_lo(parameters_snapshot[15].as_double(), 0.0, 1.0, "collision_effort_fraction"),
      validate_nonnegative(parameters_snapshot[16].as_double(), "collision_slew_rate_nm_per_s"),
      validate_nonnegative(parameters_snapshot[17].as_double(), "collision_ramp_s")};
    if (get_node()->has_parameter(kJointEffortGainsName)) {
      throw std::invalid_argument("joint_effort_gains must specify per-joint gains");
    }
    for (const auto &[override_name, _] :
         get_node()->get_node_parameters_interface()->get_parameter_overrides()) {
      if (override_name == kJointEffortGainsName) {
        throw std::invalid_argument("joint_effort_gains must specify per-joint gains");
      }
      if (has_prefix(override_name, kJointEffortGainsPrefix)) {
        const std::string joint = override_name.substr(
          std::char_traits<char>::length(kJointEffortGainsPrefix));
        if (joint.empty()) {
          throw std::invalid_argument("joint_effort_gains joint name must not be empty");
        }
        if (local_joint_indices.find(joint) == local_joint_indices.end()) {
          throw std::invalid_argument("unknown joint in joint_effort_gains: " + joint);
        }
      }
    }
    for (const auto &joint : local_joints) {
      const std::string param_name = std::string(kJointEffortGainsPrefix) + joint;
      if (!get_node()->has_parameter(param_name)) {
        get_node()->declare_parameter<double>(param_name, kJointGainInherit);
      }
    }
    const auto listed = get_node()->list_parameters({kJointEffortGainsName}, 0);
    const auto joint_gain_params = get_node()->get_parameters(listed.names);
    for (const auto &param : joint_gain_params) {
      const auto &param_name = param.get_name();
      if (!has_prefix(param_name, kJointEffortGainsPrefix)) {
        throw std::invalid_argument("invalid joint_effort_gains parameter: " + param_name);
      }
      const std::string joint = param_name.substr(
        std::char_traits<char>::length(kJointEffortGainsPrefix));
      const auto found = local_joint_indices.find(joint);
      if (found == local_joint_indices.end()) {
        throw std::invalid_argument("unknown joint in joint_effort_gains: " + joint);
      }
      parameters.joint_effort_gains[found->second] = validate_joint_override(param.as_double(), param_name);
    }
    const auto ignored_list = parameters_snapshot[4].as_string_array();
    const std::unordered_set<std::string> ignored_set(
      ignored_list.begin(), ignored_list.end());
    const auto assumed_zero_list = parameters_snapshot[6].as_string_array();
    const std::unordered_set<std::string> assumed_zero_set(
      assumed_zero_list.begin(), assumed_zero_list.end());
    std::string fatal_error;
    std::string skipped_errors;
    std::unordered_set<std::string> reported_fatal;
    std::unordered_set<std::string> reported_skipped;
    auto record_error = [](std::string &out, std::unordered_set<std::string> &seen,
                           const std::string &message) {
      if (seen.insert(message).second) {
        out += message + "; ";
      }
    };
    std::vector<std::size_t> local_torque_indices(local_joints.size(), 0U);
    std::vector<int> local_v_indices(local_joints.size(), -1);
    std::vector<double> local_effort_limits(
      local_joints.size(), std::numeric_limits<double>::infinity());
    std::vector<bool> local_joint_in_model(local_joints.size(), false);
    std::vector<bool> local_joint_valid(local_joints.size(), false);
    auto local_model = std::make_unique<ArmModel>(parameters_snapshot[1].as_string());
    const auto &non_scalar_joints = local_model->non_scalar_joint_names();
    const std::unordered_set<std::string> non_scalar_set(
      non_scalar_joints.begin(), non_scalar_joints.end());
    const auto &model_joints = local_model->joint_names();
    std::size_t valid_count = 0;
    for (std::size_t i = 0; i < local_joints.size(); ++i) {
      const auto &name = local_joints[i];
      if (assumed_zero_set.count(name)) {
        continue;
      }
      const auto found = std::find(model_joints.begin(), model_joints.end(), name);
      if (ignored_set.count(name)) {
        // 排除输出力矩的关节（腰/骨盆/肩胛/手腕/颈部）仍需向 Pinocchio 喂入实时角度，
        // 保证其下游臂/腿的重力矢量与质心位姿计算准确。
        if (found != model_joints.end()) {
          local_joint_in_model[i] = true;
          local_torque_indices[i] = static_cast<std::size_t>(found - model_joints.begin());
        }
        continue;
      }
      if (found == model_joints.end()) {
        record_error(fatal_error, reported_fatal, "controlled joint is not scalar in model: " + name);
        continue;
      }
      bool joint_ok = true;
      for (const auto &desc : local_model->descendant_joint_names(name)) {
        if (non_scalar_set.count(desc)) {
          joint_ok = false;
          record_error(skipped_errors, reported_skipped, "unsupported model joint: " + desc);
        }
      }
      for (const auto &anc : local_model->ancestor_joint_names(name)) {
        if (non_scalar_set.count(anc)) {
          joint_ok = false;
          record_error(skipped_errors, reported_skipped, "unsupported ancestor joint of " + name + ": " + anc);
        }
      }
      if (joint_ok) {
        const auto model_idx = static_cast<std::size_t>(found - model_joints.begin());
        local_joint_in_model[i] = true;
        local_joint_valid[i] = true;
        local_torque_indices[i] = model_idx;
        local_v_indices[i] = local_model->joint_v_index(model_idx);
        local_effort_limits[i] = local_model->joint_effort_limit(model_idx);
        ++valid_count;
      }
    }
    std::string local_model_error;
    if (!fatal_error.empty()) {
      local_model_error = std::move(fatal_error);
    } else if (valid_count == 0) {
      local_model_error = skipped_errors.empty()
        ? "no eligible joints for gravity compensation"
        : std::move(skipped_errors);
    }
    if (parameters.enabled && !local_model_error.empty()) {
      throw std::invalid_argument(local_model_error);
    }

    // Build optional self-collision field sharing local_model's kinematic pinocchio::Model.
    // Any geometry sitting downstream of an assumed_zero or non-FK joint is deactivated at configure.
    std::unique_ptr<SelfCollisionField> local_collision_field;
    std::string local_collision_error;
    const std::string collision_urdf_file = parameters_snapshot[7].as_string();
    const std::string collision_srdf_file = parameters_snapshot[8].as_string();
    if (!collision_urdf_file.empty()) {
      try {
        const auto & pin_model = local_model->pinocchio_model();
        std::vector<bool> fk_mask(static_cast<std::size_t>(pin_model.njoints), false);
        fk_mask[0] = true;  // universe
        for (std::size_t i = 0; i < local_joints.size(); ++i) {
          if (local_joint_in_model[i] && pin_model.existJointName(local_joints[i])) {
            const auto jid = pin_model.getJointId(local_joints[i]);
            if (jid < fk_mask.size()) {
              fk_mask[jid] = true;
            }
          }
        }
        local_collision_field = std::make_unique<SelfCollisionField>(
          pin_model, collision_urdf_file, collision_srdf_file, fk_mask, parameters.collision_margin_m);
        RCLCPP_INFO(
          get_node()->get_logger(),
          "self-collision field configured (%zu primitives, %zu active pairs, margin=%.1f mm, enabled=%s)",
          local_collision_field->geometry_count(), local_collision_field->active_pair_count(),
          parameters.collision_margin_m * 1000.0, parameters.collision_enabled ? "true" : "false");
      } catch (const std::exception & error) {
        local_collision_error = error.what();
      }
    } else if (parameters.collision_enabled) {
      local_collision_error = "collision_enabled is true but collision_urdf_file is empty";
    }
    if (parameters.collision_enabled && !local_collision_error.empty()) {
      throw std::invalid_argument(local_collision_error);
    }
    {
      const std::lock_guard<std::mutex> lock(configuration_mutex_);
      joints_ = std::move(local_joints);
      joint_indices_ = std::move(local_joint_indices);
      model_ = std::move(local_model);
      model_error_ = std::move(local_model_error);
      collision_field_ = std::move(local_collision_field);
      collision_error_ = std::move(local_collision_error);
      prev_collision_enabled_ = false;
      collision_ramp_elapsed_s_ = 0.0;
      collision_init_penetration_count_.store(0U);
      prev_rep_effort_.assign(joints_.size(), 0.0);
      torque_indices_ = std::move(local_torque_indices);
      v_indices_ = std::move(local_v_indices);
      effort_limits_ = std::move(local_effort_limits);
      joint_in_model_ = std::move(local_joint_in_model);
      joint_valid_ = std::move(local_joint_valid);
      positions_.assign(joints_.size(), 0.0);
      current_parameters_ = std::move(parameters);
      parameters_.initRT(current_parameters_);
      configured_.store(true);
    }
    if (!collision_error_.empty()) {
      RCLCPP_WARN(get_node()->get_logger(), "self-collision disabled; enabling will be rejected: %s",
                  collision_error_.c_str());
    }
    if (!model_error_.empty()) {
      RCLCPP_WARN(get_node()->get_logger(), "gravity disabled; enabling will be rejected: %s",
                  model_error_.c_str());
    } else if (valid_count < model_->joint_names().size()) {
      RCLCPP_INFO(get_node()->get_logger(),
                  "local gravity compensation configured (%zu/%zu controlled, %zu/%zu model scalar joints; skipped %zu)",
                  valid_count, joints_.size(), valid_count, model_->joint_names().size(),
                  joints_.size() - valid_count);
    }
  } catch (const std::exception &error) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

void GravityCompensationController::zero_effort() {
  for (auto &command : command_interfaces_) {
    command.set_value(0.0);
  }
}

CallbackReturn GravityCompensationController::on_activate(const rclcpp_lifecycle::State &) {
  active_ = false;
  zero_effort();
  commands_.clear();
  states_.clear();
  if (!configured_.load() || command_interfaces_.size() != joints_.size() ||
      state_interfaces_.size() != joints_.size() ||
      !controller_interface::get_ordered_interfaces(
        command_interfaces_, joints_, hardware_interface::HW_IF_EFFORT, commands_) ||
      !controller_interface::get_ordered_interfaces(
        state_interfaces_, joints_, hardware_interface::HW_IF_POSITION, states_)) {
    return CallbackReturn::ERROR;
  }
  prev_collision_enabled_ = false;
  collision_ramp_elapsed_s_ = 0.0;
  std::fill(prev_rep_effort_.begin(), prev_rep_effort_.end(), 0.0);
  if (collision_field_) {
    collision_field_->reset_history();
  }
  active_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn GravityCompensationController::on_deactivate(const rclcpp_lifecycle::State &) {
  active_ = false;
  prev_collision_enabled_ = false;
  collision_ramp_elapsed_s_ = 0.0;
  std::fill(prev_rep_effort_.begin(), prev_rep_effort_.end(), 0.0);
  zero_effort();
  commands_.clear();
  states_.clear();
  return CallbackReturn::SUCCESS;
}

CallbackReturn GravityCompensationController::on_error(const rclcpp_lifecycle::State &state) {
  return on_deactivate(state);
}

Return GravityCompensationController::update(const rclcpp::Time &, const rclcpp::Duration &period) {
  zero_effort();
  if (!active_) {
    return Return::OK;
  }
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    positions_[i] = states_[i].get().get_value();
    if (!std::isfinite(positions_[i])) {
      active_ = false;
      return Return::ERROR;
    }
  }
  const auto *parameters = parameters_.readFromRT();
  const bool want_gravity = parameters->enabled;
  const bool want_collision = parameters->collision_enabled;
  if (!want_gravity && !want_collision) {
    prev_collision_enabled_ = false;
    collision_ramp_elapsed_s_ = 0.0;
    std::fill(prev_rep_effort_.begin(), prev_rep_effort_.end(), 0.0);
    return Return::OK;
  }
  if (!model_) {
    active_ = false;
    zero_effort();
    return Return::ERROR;
  }
  if (want_gravity && !model_error_.empty()) {
    active_ = false;
    zero_effort();
    return Return::ERROR;
  }
  if (want_collision && (!collision_error_.empty() || !collision_field_)) {
    active_ = false;
    zero_effort();
    return Return::ERROR;
  }
  if (parameters->joint_effort_gains.size() != joints_.size() ||
      parameters->locked_joints.size() != joints_.size() ||
      v_indices_.size() != joints_.size() ||
      effort_limits_.size() != joints_.size() ||
      prev_rep_effort_.size() != joints_.size()) {
    active_ = false;
    zero_effort();
    return Return::ERROR;
  }
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    if (i < joint_in_model_.size() && joint_in_model_[i]) {
      model_->set_joint_position_by_index(torque_indices_[i], positions_[i]);
    }
  }

  const Eigen::VectorXd *grav_torque = nullptr;
  if (want_gravity) {
    grav_torque = &model_->compute_gravity_torque_rt();
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      if (!joint_valid_[i]) {
        continue;
      }
      const int v = v_indices_[i];
      if (v < 0 || v >= grav_torque->size() || !std::isfinite((*grav_torque)[v])) {
        active_ = false;
        zero_effort();
        return Return::ERROR;
      }
    }
  }

  const Eigen::VectorXd *rep_torque = nullptr;
  double ramp_gain = 0.0;
  const double raw_dt_s = period.seconds();
  const double clamped_dt_s = (std::isfinite(raw_dt_s) && raw_dt_s > 0.0)
    ? std::min(raw_dt_s, 0.05)
    : kNominalPeriodS;
  if (want_collision) {
    if (!prev_collision_enabled_) {
      collision_field_->reset_history();
      collision_ramp_elapsed_s_ = 0.0;
      std::fill(prev_rep_effort_.begin(), prev_rep_effort_.end(), 0.0);
      prev_collision_enabled_ = true;
    }
    if (parameters->collision_ramp_s <= 0.0) {
      ramp_gain = 1.0;
    } else {
      collision_ramp_elapsed_s_ = std::min(
        parameters->collision_ramp_s, collision_ramp_elapsed_s_ + clamped_dt_s);
      ramp_gain = std::clamp(collision_ramp_elapsed_s_ / parameters->collision_ramp_s, 0.0, 1.0);
    }
    SelfCollisionConfig col_cfg;
    col_cfg.margin_m = parameters->collision_margin_m;
    col_cfg.stiffness_n_per_m = parameters->collision_stiffness;
    col_cfg.damping_ns_per_m = parameters->collision_damping;
    col_cfg.max_pair_force_n = parameters->collision_max_force_n;
    col_cfg.nominal_period_s = kNominalPeriodS;
    SelfCollisionStatus col_status;
    try {
      rep_torque = &collision_field_->compute_repulsive_torque_rt(
        model_->current_q(), raw_dt_s, col_cfg, &col_status);
    } catch (...) {
      active_ = false;
      zero_effort();
      return Return::ERROR;
    }
    if (col_status.penetrating_without_history_count > 0U) {
      collision_init_penetration_count_.fetch_add(col_status.penetrating_without_history_count);
    }
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      if (!joint_valid_[i]) {
        continue;
      }
      const int v = v_indices_[i];
      if (v < 0 || v >= rep_torque->size() || !std::isfinite((*rep_torque)[v])) {
        active_ = false;
        zero_effort();
        return Return::ERROR;
      }
    }
  } else {
    prev_collision_enabled_ = false;
    collision_ramp_elapsed_s_ = 0.0;
    std::fill(prev_rep_effort_.begin(), prev_rep_effort_.end(), 0.0);
  }

  for (std::size_t i = 0; i < joints_.size(); ++i) {
    if (!joint_valid_[i] || parameters->locked_joints[i]) {
      commands_[i].get().set_value(0.0);
      prev_rep_effort_[i] = 0.0;
      continue;
    }
    double effort = 0.0;
    const double limit = effort_limits_[i];
    if (want_gravity && grav_torque != nullptr) {
      const double scale = parameters->joint_effort_gains[i] >= 0.0
        ? parameters->joint_effort_gains[i]
        : parameters->effort_gain;
      effort += scale * (*grav_torque)[v_indices_[i]];
    }
    if (want_collision && rep_torque != nullptr) {
      const double raw_rep = ramp_gain * (*rep_torque)[v_indices_[i]];
      double col_cap = parameters->collision_max_torque;
      if (std::isfinite(limit) && limit > 0.0) {
        col_cap = std::min(col_cap, parameters->collision_effort_fraction * limit);
      }
      const double target_rep = std::clamp(raw_rep, -col_cap, col_cap);
      double applied_rep = target_rep;
      if (parameters->collision_slew_rate_nm_per_s > 0.0) {
        const double max_delta = parameters->collision_slew_rate_nm_per_s * clamped_dt_s;
        applied_rep = std::clamp(
          target_rep, prev_rep_effort_[i] - max_delta, prev_rep_effort_[i] + max_delta);
      }
      // Hard clamp after slew limiting so lowering collision_max_torque at runtime takes effect immediately.
      applied_rep = std::clamp(applied_rep, -col_cap, col_cap);
      prev_rep_effort_[i] = applied_rep;
      effort += applied_rep;
    }
    if (std::isfinite(limit) && limit > 0.0) {
      effort = std::clamp(effort, -limit, limit);
    }
    commands_[i].get().set_value(effort);
  }
  return Return::OK;
}

}  // namespace robot_dynamics

PLUGINLIB_EXPORT_CLASS(robot_dynamics::GravityCompensationController,
                       controller_interface::ControllerInterface)
