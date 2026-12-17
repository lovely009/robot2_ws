#pragma once
#include <array>
#include <atomic>
#include <functional>
#include <vector>
#include "controller_interface/controller_interface.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "motor_hardware_interface/position_profile.hpp"

namespace motor_hardware_interface {
class JointFollowController : public controller_interface::ControllerInterface {
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration &) override;
private:
  std::vector<std::string> joints_;
  std::vector<PositionProfile> profiles_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>> positions_, velocities_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> measured_;
  struct TargetSample {
    static constexpr std::size_t kMaxJoints = 64;
    static constexpr int64_t kDefaultMaxAgeNs = 500000000;
    int64_t stamp_ns{0};
    int64_t max_age_ns{kDefaultMaxAgeNs};
    std::size_t count{0};
    std::array<double, kMaxJoints> position{};
  };
  struct CommandStateSample {
    int64_t stamp_ns{0};
    int64_t target_stamp_ns{0};
    std::size_t count{0};
    bool active{false};
    double jerk_smoothing_s{0.05};
    std::array<double, TargetSample::kMaxJoints> position{};
    std::array<double, TargetSample::kMaxJoints> velocity{};
  };
  void publish_command_state_rt(int64_t stamp_ns, bool active);
  bool read_command_state_nonrt(CommandStateSample &out) const;

  realtime_tools::RealtimeBuffer<TargetSample> target_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr command_state_pub_;
  rclcpp::TimerBase::SharedPtr command_state_timer_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
  int64_t activation_stamp_{0}, target_stamp_{0};
  std::atomic<int64_t> fault_stamp_{0};
  std::atomic<int> fault_joint_{-1};
  mutable std::atomic<uint64_t> command_state_seq_{0};
  CommandStateSample command_state_slot_{};
  double jerk_smoothing_s_{0.05};
  bool active_{false};
};
}  // namespace motor_hardware_interface
