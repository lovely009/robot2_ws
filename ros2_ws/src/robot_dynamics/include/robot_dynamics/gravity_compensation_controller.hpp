#pragma once

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "robot_dynamics/arm_model.hpp"
#include "robot_dynamics/self_collision_field.hpp"

namespace robot_dynamics {

class GravityCompensationController : public controller_interface::ControllerInterface {
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &) override;
  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  struct Parameters {
    bool enabled{false};
    double effort_gain{1.0};
    std::vector<double> joint_effort_gains;
    std::vector<bool> locked_joints;
    bool collision_enabled{false};
    double collision_margin_m{0.020};
    double collision_stiffness{600.0};
    double collision_damping{20.0};
    double collision_max_force_n{12.0};
    double collision_max_torque{4.0};
    double collision_effort_fraction{0.5};
    double collision_slew_rate_nm_per_s{40.0};
    double collision_ramp_s{1.0};
  };

  void zero_effort();
  controller_interface::InterfaceConfiguration interfaces(const std::string &type) const;

  std::vector<std::string> joints_;
  std::unordered_map<std::string, std::size_t> joint_indices_;
  std::unique_ptr<ArmModel> model_;
  std::string model_error_;
  std::unique_ptr<SelfCollisionField> collision_field_;
  std::string collision_error_;
  std::atomic<bool> configured_{false};
  std::mutex configuration_mutex_;
  bool active_{false};
  bool prev_collision_enabled_{false};
  double collision_ramp_elapsed_s_{0.0};
  std::atomic<std::size_t> collision_init_penetration_count_{0};
  std::vector<double> prev_rep_effort_;
  std::vector<std::size_t> torque_indices_;
  std::vector<int> v_indices_;
  std::vector<double> effort_limits_;
  std::vector<bool> joint_in_model_;
  std::vector<bool> joint_valid_;
  std::vector<double> positions_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>> commands_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> states_;
  Parameters current_parameters_;
  realtime_tools::RealtimeBuffer<Parameters> parameters_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
};

}  // namespace robot_dynamics
