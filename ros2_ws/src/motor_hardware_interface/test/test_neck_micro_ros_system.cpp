#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <cstdlib>
#include <unistd.h>

#include "firmware_msgs/msg/motor_command_array.hpp"
#include "firmware_msgs/msg/motor_motion_state_array.hpp"
#include "firmware_msgs/msg/motor_system_state.hpp"
#include "firmware_msgs/msg/neck_servo_command.hpp"
#include "firmware_msgs/msg/neck_servo_state.hpp"
#include "motor_hardware_interface/micro_ros_system.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_transmission/model.hpp"

namespace {
using M = firmware_msgs::msg::MotorMotionStateArray;
using C = firmware_msgs::msg::MotorSystemState;
using Q = firmware_msgs::msg::MotorCommandArray;
using NS = firmware_msgs::msg::NeckServoState;
using NC = firmware_msgs::msg::NeckServoCommand;
using CallbackReturn = hardware_interface::CallbackReturn;
using namespace std::chrono_literals;

uint64_t stamp_now_ns() {
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count());
}

builtin_interfaces::msg::Time ns_to_stamp(uint64_t ns) {
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<int32_t>(ns / 1000000000ULL);
  t.nanosec = static_cast<uint32_t>(ns % 1000000000ULL);
  return t;
}

const char *kNeckRbfGroupYaml =
  "  neck_rbf:\n"
  "    plugin: robot_transmission/NeckRbfTransmission\n"
  "    actuators: [neck_servo_1, neck_servo_2, neck_servo_3, neck_servo_4, neck_servo_5, neck_servo_6, neck_servo_7, neck_servo_8]\n"
  "    joints: [neck_yaw, neck_pitch, neck_roll]\n"
  "    parameters:\n"
  "      sigma: \"33.329218622\"\n"
  "      centers: \"0.025263 -0.036028 -0.030684 -30.150395 -0.586403 -0.785759 -0.295504 -29.657189 0.165610 0.590711 29.879420 -0.152461 29.662087 -0.292579 0.374622 0.134687 -0.626438 -24.803356 -0.223046 -0.483127 24.656053\"\n"
  "      weights: \"276.446263 -16.088706 -53.748551 572.679152 -512.596661 -157.672465 902.416347 563.393432 -30.876576 -150.270548 283.720906 -154.231891 -67.996508 7.783135 197.202330 -51.224964 184.311236 -6.237666 -5.230208 -54.448544 190.268098 62.052323 220.316612 -120.342729 171.799807 -4.531632 -6.276958 -60.631064 191.215804 61.968402 193.816905 -124.286566 -34.062898 -152.221018 287.774850 -156.825535 -70.196882 7.456840 195.463786 -51.598005 -282.815069 165.421774 -254.658740 -72.141118 135.166280 9.225870 -854.134782 -107.595395 -284.802762 163.927796 -251.581300 -74.401000 134.139870 9.185895 -855.081198 -108.345773\"\n"
  "      linear: \"2003.621931 2027.067190 2113.058862 1868.765199 2208.619127 2102.595937 1903.165794 1884.708283 -24.586926 -21.189412 2.063753 2.679950 -5.517657 -3.507771 1.958944 1.150116 1.960801 2.104810 -8.711389 12.108096 -4.440439 3.641053 -20.880246 -19.401570 -1.031311 -0.196074 20.070075 22.022192 3.518406 2.836670 1.987834 0.161940\"\n"
  "      joint_to_rbf_index: \"2 1 0\"\n"
  "      joint_signs: \"1 1 1\"\n"
  "      rot_min_deg: \"-30.150395 -29.657189 -24.803356\"\n"
  "      rot_max_deg: \"29.662087 29.879420 24.656053\"\n"
  "      rot_margin_deg: \"5.0\"\n"
  "      max_inverse_residual_raw: \"250.0\"\n";

hardware_interface::HardwareInfo make_hw_info(
  const std::filesystem::path &driver_path,
  const std::vector<std::string> &joints) {
  hardware_interface::HardwareInfo info;
  info.name = "neck_test_sys";
  info.type = "system";
  info.hardware_parameters["config_file"] = driver_path.string();
  for (const auto &jname : joints) {
    hardware_interface::ComponentInfo joint;
    joint.name = jname;
    for (const auto &iface : {"position", "velocity"}) {
      hardware_interface::InterfaceInfo cmd;
      cmd.name = iface;
      cmd.min = (std::string(iface) == "position") ? "-0.43" : "-2.0";
      cmd.max = (std::string(iface) == "position") ? "0.43" : "2.0";
      joint.command_interfaces.push_back(cmd);
    }
    for (const auto &iface : {"position", "velocity", "effort"}) {
      hardware_interface::InterfaceInfo st;
      st.name = iface;
      joint.state_interfaces.push_back(st);
    }
    info.joints.push_back(joint);
  }
  return info;
}

class NeckMicroRosSystemTest : public ::testing::Test {
protected:
  std::filesystem::path root_;
  std::shared_ptr<rclcpp::Node> peer_;
  rclcpp::Publisher<M>::SharedPtr motion_pub_;
  rclcpp::Publisher<C>::SharedPtr control_pub_;
  rclcpp::Publisher<NS>::SharedPtr neck_state_pub_;
  rclcpp::Subscription<Q>::SharedPtr command_sub_;
  rclcpp::Subscription<NC>::SharedPtr neck_cmd_sub_;
  std::vector<Q> motor_commands_;
  std::vector<NC> neck_commands_;
  uint32_t neck_seq_{0};
  uint32_t motion_seq_{0};
  uint32_t control_seq_{0};

  void SetUp() override {
    static int serial = 0;
    ++serial;
    root_ = std::filesystem::temp_directory_path() /
      ("neck_sys_test_" + std::to_string(getpid()) + "_" + std::to_string(serial));
    std::filesystem::create_directories(root_);
    peer_ = std::make_shared<rclcpp::Node>("neck_test_peer_" + std::to_string(serial));
    motion_pub_ = peer_->create_publisher<M>("/motor/motion", rclcpp::QoS(1).best_effort());
    control_pub_ = peer_->create_publisher<C>("/motor/state", rclcpp::QoS(1).best_effort());
    neck_state_pub_ = peer_->create_publisher<NS>("/neck/state", rclcpp::QoS(1).best_effort());
    command_sub_ = peer_->create_subscription<Q>(
      "/motor/command", rclcpp::QoS(1).reliable(),
      [this](Q::SharedPtr msg) { motor_commands_.push_back(*msg); });
    neck_cmd_sub_ = peer_->create_subscription<NC>(
      "/neck/command", rclcpp::QoS(1).best_effort(),
      [this](NC::SharedPtr msg) { neck_commands_.push_back(*msg); });
  }

  void TearDown() override {
    neck_cmd_sub_.reset();
    command_sub_.reset();
    neck_state_pub_.reset();
    control_pub_.reset();
    motion_pub_.reset();
    peer_.reset();
    std::filesystem::remove_all(root_);
  }

  NS make_neck_state(uint64_t session_id, uint8_t enabled_mask, bool fault_latched = false) {
    NS msg;
    msg.header.stamp = ns_to_stamp(stamp_now_ns());
    msg.session_id = session_id;
    msg.sequence = ++neck_seq_;
    msg.startup_state = fault_latched ? NS::STARTUP_FAULT : NS::STARTUP_READY;
    msg.fault_latched = fault_latched;
    msg.fault_code = fault_latched ? NS::FAULT_JAM : NS::FAULT_NONE;
    msg.fault_axis = fault_latched ? 1U : 0U;
    msg.detected_mask = 0xFFU;
    msg.online_mask = 0xFFU;
    msg.checked_mask = 0xFFU;
    msg.enabled_mask = enabled_mask;
    msg.position_valid_mask = 0xFFU;
    for (std::size_t k = 0; k < 8U; ++k) {
      msg.position_raw[k] = 2048;
      msg.position_age_ms[k] = 2U;
    }
    return msg;
  }
};

TEST_F(NeckMicroRosSystemTest, NeckOnlySystemActivatesReadsAndPublishesCommand) {
  std::ofstream(root_ / "driver.yaml") <<
    "motor_hardware:\n"
    "  transmissions_file: transmissions.yaml\n"
    "  motors:\n"
    "    neck_servo_1: {id: 38, neck_servo_id: 1}\n"
    "    neck_servo_2: {id: 39, neck_servo_id: 2}\n"
    "    neck_servo_3: {id: 40, neck_servo_id: 3}\n"
    "    neck_servo_4: {id: 41, neck_servo_id: 4}\n"
    "    neck_servo_5: {id: 42, neck_servo_id: 5}\n"
    "    neck_servo_6: {id: 43, neck_servo_id: 6}\n"
    "    neck_servo_7: {id: 44, neck_servo_id: 7}\n"
    "    neck_servo_8: {id: 45, neck_servo_id: 8}\n";
  std::ofstream(root_ / "transmissions.yaml") << "transmissions:\n" << kNeckRbfGroupYaml;

  motor_hardware_interface::MicroRosSystem sys;
  ASSERT_EQ(sys.on_init(make_hw_info(root_ / "driver.yaml", {"neck_yaw", "neck_pitch", "neck_roll"})),
            CallbackReturn::SUCCESS);

  const auto wait_deadline = std::chrono::steady_clock::now() + 500ms;
  while ((neck_state_pub_->get_subscription_count() == 0U ||
          neck_cmd_sub_->get_publisher_count() == 0U) &&
         std::chrono::steady_clock::now() < wait_deadline) {
    rclcpp::spin_some(peer_);
    std::this_thread::sleep_for(2ms);
  }
  ASSERT_GE(neck_state_pub_->get_subscription_count(), 1U);
  ASSERT_GE(neck_cmd_sub_->get_publisher_count(), 1U);

  std::atomic<bool> stop{false};
  std::thread pub([&] {
    while (!stop.load()) {
      neck_state_pub_->publish(make_neck_state(77U, 0xFFU));
      std::this_thread::sleep_for(5ms);
    }
  });
  const auto act_res = sys.on_activate(rclcpp_lifecycle::State());
  stop.store(true);
  pub.join();
  ASSERT_EQ(act_res, CallbackReturn::SUCCESS);

  auto cmd_ifaces = sys.export_command_interfaces();
  const std::vector<std::string> claims{
    "neck_yaw/position", "neck_yaw/velocity",
    "neck_pitch/position", "neck_pitch/velocity",
    "neck_roll/position", "neck_roll/velocity",
  };
  ASSERT_EQ(sys.perform_command_mode_switch(claims, {}), hardware_interface::return_type::OK);

  neck_state_pub_->publish(make_neck_state(77U, 0xFFU));
  std::this_thread::sleep_for(5ms);
  ASSERT_EQ(sys.read(rclcpp::Time(0), rclcpp::Duration(10ms)), hardware_interface::return_type::OK);

  for (auto &iface : cmd_ifaces) {
    if (iface.get_name() == "neck_yaw/position") iface.set_value(0.2);
    if (iface.get_name() == "neck_pitch/position") iface.set_value(0.0);
    if (iface.get_name() == "neck_roll/position") iface.set_value(0.0);
  }
  neck_commands_.clear();
  ASSERT_EQ(sys.write(rclcpp::Time(0), rclcpp::Duration(10ms)), hardware_interface::return_type::OK);

  const auto rx_deadline = std::chrono::steady_clock::now() + 200ms;
  while (neck_commands_.empty() && std::chrono::steady_clock::now() < rx_deadline) {
    rclcpp::spin_some(peer_);
    std::this_thread::sleep_for(2ms);
  }
  ASSERT_FALSE(neck_commands_.empty());
  const auto &nc = neck_commands_.back();
  EXPECT_EQ(nc.session_id, 77U);
  EXPECT_EQ(nc.axis_mask, 0xFFU);
  // Check servo 3 & 4 move noticeably when yaw = +0.2 rad (~11.46 deg)
  EXPECT_NE(nc.position_raw[2], 2048);
  EXPECT_NE(nc.position_raw[3], 2048);
  sys.on_deactivate(rclcpp_lifecycle::State());
}

TEST_F(NeckMicroRosSystemTest, CombinedCanAndNeckIsolatesNeckFaultFromCanMotors) {
  std::ofstream(root_ / "driver.yaml") <<
    "motor_hardware:\n"
    "  transmissions_file: transmissions.yaml\n"
    "  motors:\n"
    "    motor_01: {id: 1, joint: waist_yaw}\n"
    "    neck_servo_1: {id: 38, neck_servo_id: 1}\n"
    "    neck_servo_2: {id: 39, neck_servo_id: 2}\n"
    "    neck_servo_3: {id: 40, neck_servo_id: 3}\n"
    "    neck_servo_4: {id: 41, neck_servo_id: 4}\n"
    "    neck_servo_5: {id: 42, neck_servo_id: 5}\n"
    "    neck_servo_6: {id: 43, neck_servo_id: 6}\n"
    "    neck_servo_7: {id: 44, neck_servo_id: 7}\n"
    "    neck_servo_8: {id: 45, neck_servo_id: 8}\n";
  std::ofstream(root_ / "transmissions.yaml") <<
    "transmissions:\n"
    "  direct_waist:\n"
    "    plugin: transmission_interface/SimpleTransmission\n"
    "    actuators: [motor_01]\n"
    "    joints: [waist_yaw]\n" << kNeckRbfGroupYaml;

  motor_hardware_interface::MicroRosSystem sys;
  ASSERT_EQ(sys.on_init(make_hw_info(root_ / "driver.yaml", {"waist_yaw", "neck_yaw", "neck_pitch", "neck_roll"})),
            CallbackReturn::SUCCESS);

  const auto wait_deadline = std::chrono::steady_clock::now() + 500ms;
  while ((motion_pub_->get_subscription_count() == 0U ||
          control_pub_->get_subscription_count() == 0U ||
          neck_state_pub_->get_subscription_count() == 0U ||
          command_sub_->get_publisher_count() == 0U ||
          neck_cmd_sub_->get_publisher_count() == 0U) &&
         std::chrono::steady_clock::now() < wait_deadline) {
    rclcpp::spin_some(peer_);
    std::this_thread::sleep_for(2ms);
  }

  auto pub_can = [&]() {
    M m;
    m.header.stamp = ns_to_stamp(stamp_now_ns());
    m.seq = ++motion_seq_;
    firmware_msgs::msg::MotorMotionStateTarget mt;
    mt.motor_id = 1U;
    mt.position = 0.1f;
    mt.state_age_ms = 0U;
    mt.target_source = firmware_msgs::msg::MotorMotionStateTarget::TARGET_SOURCE_SNAPSHOT;
    m.states.push_back(mt);
    motion_pub_->publish(m);

    C c;
    c.schema_version = C::SCHEMA_VERSION;
    c.header.stamp = ns_to_stamp(stamp_now_ns());
    c.session_id = 88U;
    c.sequence = ++control_seq_;
    firmware_msgs::msg::MotorState cs;
    cs.motor_id = 1U;
    cs.online = true;
    cs.control_lifecycle = firmware_msgs::msg::MotorState::CONTROL_LIFECYCLE_ACTIVE;
    cs.execution_state = firmware_msgs::msg::MotorState::EXECUTION_COMMAND;
    cs.policy_enabled = true;
    cs.motion_enabled = true;
    c.motors.push_back(cs);
    control_pub_->publish(c);
  };

  std::atomic<bool> stop{false};
  std::thread pub([&] {
    while (!stop.load()) {
      pub_can();
      neck_state_pub_->publish(make_neck_state(88U, 0xFFU, false));
      std::this_thread::sleep_for(5ms);
    }
  });
  const auto act_res = sys.on_activate(rclcpp_lifecycle::State());
  stop.store(true);
  pub.join();
  ASSERT_EQ(act_res, CallbackReturn::SUCCESS);

  auto cmd_ifaces = sys.export_command_interfaces();
  const std::vector<std::string> claims{
    "waist_yaw/position", "waist_yaw/velocity",
    "neck_yaw/position", "neck_yaw/velocity",
    "neck_pitch/position", "neck_pitch/velocity",
    "neck_roll/position", "neck_roll/velocity",
  };
  ASSERT_EQ(sys.perform_command_mode_switch(claims, {}), hardware_interface::return_type::OK);

  // Simulate latched neck fault while CAN motor stays healthy
  pub_can();
  neck_state_pub_->publish(make_neck_state(88U, 0x00U, true));
  std::this_thread::sleep_for(5ms);
  ASSERT_EQ(sys.read(rclcpp::Time(0), rclcpp::Duration(10ms)), hardware_interface::return_type::OK);

  for (auto &iface : cmd_ifaces) {
    if (iface.get_name() == "waist_yaw/position") iface.set_value(0.15);
  }
  motor_commands_.clear();
  neck_commands_.clear();
  ASSERT_EQ(sys.write(rclcpp::Time(0), rclcpp::Duration(10ms)), hardware_interface::return_type::OK);

  const auto rx_deadline = std::chrono::steady_clock::now() + 200ms;
  while (motor_commands_.empty() && std::chrono::steady_clock::now() < rx_deadline) {
    rclcpp::spin_some(peer_);
    std::this_thread::sleep_for(2ms);
  }
  ASSERT_FALSE(motor_commands_.empty());
  ASSERT_EQ(motor_commands_.back().targets.size(), 1U);
  EXPECT_EQ(motor_commands_.back().targets[0].motor_id, 1U);
  EXPECT_NEAR(motor_commands_.back().targets[0].position, 0.15f, 1e-5f);
  EXPECT_TRUE(neck_commands_.empty());

  sys.on_deactivate(rclcpp_lifecycle::State());
}

}  // namespace

int main(int argc, char **argv) {
  setenv("ROS_DOMAIN_ID", "47", 1);
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
