#pragma once

#include <array>
#include <chrono>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "firmware_msgs/msg/motor_command_array.hpp"
#include "firmware_msgs/msg/motor_motion_state_array.hpp"
#include "firmware_msgs/msg/motor_system_state.hpp"
#include "firmware_msgs/msg/neck_servo_command.hpp"
#include "firmware_msgs/msg/neck_servo_state.hpp"
#include "hardware_interface/system_interface.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "robot_transmission/model.hpp"
#include "std_msgs/msg/empty.hpp"

namespace motor_hardware_interface {

class MicroRosSystem final : public hardware_interface::SystemInterface {
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(MicroRosSystem)

  hardware_interface::CallbackReturn
  on_init(const hardware_interface::HardwareInfo &info) override;
  std::vector<hardware_interface::StateInterface>
  export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface>
  export_command_interfaces() override;
  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string> &start_interfaces,
    const std::vector<std::string> &stop_interfaces) override;
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> &start_interfaces,
    const std::vector<std::string> &stop_interfaces) override;
  hardware_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &previous_state) override;
  hardware_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &previous_state) override;
  hardware_interface::return_type read(const rclcpp::Time &time,
                                       const rclcpp::Duration &period) override;
  hardware_interface::return_type write(const rclcpp::Time &time,
                                        const rclcpp::Duration &period) override;

private:
  using TimePoint = std::chrono::steady_clock::time_point;
  using Motion = firmware_msgs::msg::MotorMotionStateArray;
  using Control = firmware_msgs::msg::MotorSystemState;
  using Command = firmware_msgs::msg::MotorCommandArray;
  using NeckState = firmware_msgs::msg::NeckServoState;
  using NeckCommand = firmware_msgs::msg::NeckServoCommand;

  struct Limit {
    std::optional<double> min;
    std::optional<double> max;
  };

  bool load_model(const std::string &path, std::string &error);
  bool build_interface_mapping(std::string &error);
  bool parse_limit(const std::string &value, std::optional<double> &bound, std::string &error) const;
  void on_motion(const Motion::SharedPtr message);
  void on_control(const Control::SharedPtr message);
  void on_neck_state(const NeckState::SharedPtr message);
  bool neck_current(const TimePoint &now) const;
  bool motion_current(const TimePoint &now, bool latch, std::string &error);
  bool control_current(const TimePoint &now, bool latch, std::string &error);
  bool controls_armed(const TimePoint &now, std::string &error) const;
  bool update_states(const TimePoint &now, bool latch, std::string &error,
                     bool allow_partial_mapping = false);
  bool command_valid(std::string &error);
  bool transitioned_claims(const std::vector<std::string> &start_interfaces,
                           const std::vector<std::string> &stop_interfaces,
                           std::set<std::string> &next,
                           std::set<std::string> &started) const;
  void close_writer();
  bool fail(std::string error);
  bool publish(bool commanded, std::string &error);

  std::unique_ptr<robot_transmission::Model> model_;
  std::map<uint16_t, std::string> id_to_actuator_;
  std::set<uint16_t> expected_ids_;
  std::set<uint16_t> expected_can_ids_;
  uint64_t expected_can_mask_{0ULL};
  std::set<uint16_t> gravity_excluded_motor_ids_;
  std::array<uint8_t, 65> motor_id_to_neck_servo_{};
  std::array<int, 8> neck_servo_to_actuator_idx_{};
  std::vector<uint8_t> group_is_neck_;
  uint8_t expected_neck_mask_{0U};
  bool has_neck_actuators_{false};
  std::set<std::string> required_command_interfaces_;
  std::set<std::string> effort_command_interfaces_;
  std::set<std::string> claimed_command_interfaces_;
  std::unordered_map<std::string, std::size_t> joint_indices_;
  std::vector<Limit> position_limits_;
  std::vector<Limit> velocity_limits_;
  std::vector<Limit> effort_limits_;
  std::vector<double> position_;
  std::vector<double> velocity_;
  std::vector<double> effort_;
  std::vector<double> command_position_;
  std::vector<double> command_velocity_;
  std::vector<double> command_effort_;
  std::vector<double> recovery_min_;
  std::vector<double> recovery_max_;
  std::vector<bool> gravity_hold_joint_;
  std::vector<std::vector<uint16_t>> gravity_hold_motor_ids_;
  std::array<int, 65> motor_id_to_actuator_idx_{};
  std::vector<uint16_t> actuator_idx_to_motor_id_;
  std::vector<std::size_t> model_joint_to_hw_idx_;
  std::vector<std::size_t> hw_joint_to_model_idx_;
  std::vector<robot_transmission::Axis> rt_actuators_in_;
  std::vector<robot_transmission::Axis> rt_actuators_out_;
  std::vector<robot_transmission::Axis> rt_joints_in_;
  std::vector<robot_transmission::Axis> rt_joints_out_;
  std::vector<uint8_t> rt_actuator_present_;
  std::vector<uint8_t> rt_motor_enabled_;
  std::vector<uint8_t> rt_effort_claimed_;
  bool rt_motion_claimed_{false};
  uint8_t prev_neck_enabled_mask_{0U};
  std::vector<double> rt_measured_positions_;
  Command rt_command_msg_;

  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr position_limits_callback_;
  rclcpp::Publisher<Command>::SharedPtr command_pub_;
  rclcpp::Publisher<NeckCommand>::SharedPtr neck_command_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr stop_pub_;
  rclcpp::Subscription<Motion>::SharedPtr motion_sub_;
  rclcpp::Subscription<Control>::SharedPtr control_sub_;
  rclcpp::Subscription<NeckState>::SharedPtr neck_state_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr stop_sub_;
  std::optional<Motion> latest_motion_;
  std::optional<Control> latest_control_;
  std::optional<NeckState> latest_neck_state_;
  TimePoint motion_received_{};
  TimePoint control_received_{};
  TimePoint neck_received_{};
  std::array<robot_transmission::Axis, 8> neck_actuators_cache_{};
  std::array<uint8_t, 8> neck_servo_valid_{};
  std::array<double, 8> prev_neck_pos_{};
  std::array<uint64_t, 8> prev_neck_stamp_ns_{};
  std::array<bool, 8> prev_neck_valid_{};
  uint64_t motion_source_delay_ms_{0};
  bool motion_valid_{false};
  bool control_valid_{false};
  bool neck_valid_{false};
  uint64_t control_session_{0};
  uint64_t last_neck_session_{0};
  uint64_t session_time_floor_ns_{0};
  uint32_t motion_seq_{0};
  uint32_t neck_seq_{0};
  uint32_t last_mapped_motion_seq_{0U};
  uint32_t last_mapped_neck_seq_{0U};
  bool last_mapping_complete_{false};
  uint32_t control_seq_{0};
  uint32_t command_seq_{0};
  uint32_t neck_command_seq_{0};
  bool active_{false};
  bool armed_{false};
  bool writer_enabled_{false};
  bool faulted_{false};
};

} // namespace motor_hardware_interface
