#include <array>
#include <filesystem>
#include <memory>
#include <string>

#include <gtest/gtest.h>

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"

namespace {

hardware_interface::HardwareInfo full_body_info() {
  const auto source_root = std::filesystem::path(__FILE__).parent_path().parent_path().parent_path();
  const auto model = source_root / "robot_description/models/robot2";
  hardware_interface::HardwareInfo info;
  info.name = "nested_plugin_loading_test";
  info.type = "system";
  info.hardware_parameters["config_file"] = (model / "config/motor_driver.yaml").string();
  const std::array<const char *, 40> joint_names = {
    "waist_yaw", "left_shoulder_pitch", "left_shoulder_roll", "left_shoulder_yaw",
    "left_elbow_pitch", "left_forearm_yaw", "right_shoulder_pitch", "right_shoulder_roll",
    "right_shoulder_yaw", "right_elbow_pitch", "right_forearm_yaw", "left_hip_pitch",
    "left_hip_roll", "left_hip_yaw", "left_knee_pitch", "left_shank_yaw",
    "left_ankle_pitch", "left_ankle_roll", "right_hip_pitch", "right_hip_roll",
    "right_hip_yaw", "right_knee_pitch", "right_shank_yaw", "right_ankle_pitch",
    "right_ankle_roll", "waist_pitch", "waist_roll", "pelvis_roll", "pelvis_pitch",
    "left_scapula_yaw", "left_scapula_roll", "left_wrist_pitch", "left_wrist_roll",
    "right_scapula_yaw", "right_scapula_roll", "right_wrist_pitch", "right_wrist_roll",
    "neck_yaw", "neck_pitch", "neck_roll",
  };
  for (const auto *joint_name : joint_names) {
    hardware_interface::ComponentInfo joint;
    joint.name = joint_name;
    for (const auto &name : {hardware_interface::HW_IF_POSITION,
                             hardware_interface::HW_IF_VELOCITY,
                             hardware_interface::HW_IF_EFFORT}) {
      hardware_interface::InterfaceInfo command;
      command.name = name;
      command.min = "-100";
      command.max = "100";
      joint.command_interfaces.push_back(command);
      hardware_interface::InterfaceInfo state;
      state.name = name;
      joint.state_interfaces.push_back(state);
    }
    info.joints.push_back(joint);
  }
  return info;
}

TEST(PluginLoading, MicroRosSystemInitializesNestedTransmission) {
  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader(
    "hardware_interface", "hardware_interface::SystemInterface");
  std::shared_ptr<hardware_interface::SystemInterface> system;
  ASSERT_NO_THROW(system = loader.createSharedInstance("motor_hardware_interface/MicroRosSystem"));
  ASSERT_TRUE(system);
  EXPECT_EQ(system->on_init(full_body_info()), hardware_interface::CallbackReturn::SUCCESS);
}

}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
