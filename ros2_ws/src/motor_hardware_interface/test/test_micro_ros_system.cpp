#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <future>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include <unistd.h>

#include "firmware_msgs/msg/motor_command_array.hpp"
#include "firmware_msgs/msg/motor_motion_state_array.hpp"
#include "firmware_msgs/msg/motor_system_state.hpp"
#include "motor_hardware_interface/micro_ros_system.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/parameter_client.hpp"
#include "robot_transmission/model.hpp"
#include "std_msgs/msg/empty.hpp"

namespace {
using M = firmware_msgs::msg::MotorMotionStateArray;
using C = firmware_msgs::msg::MotorSystemState;
using Q = firmware_msgs::msg::MotorCommandArray;
using CallbackReturn = hardware_interface::CallbackReturn;
using namespace std::chrono_literals;

uint64_t stamp() {
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count());
}

class MicroRosSystemTest : public ::testing::Test {
protected:
  std::filesystem::path root_;
  std::shared_ptr<rclcpp::Node> peer_;
  rclcpp::Publisher<M>::SharedPtr motion_pub_;
  rclcpp::Publisher<C>::SharedPtr control_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr stop_pub_;
  rclcpp::Subscription<Q>::SharedPtr command_sub_;
  std::vector<Q> commands_;
  int motion_seq_{0};
  int control_seq_{0};

  void SetUp() override {
    static int serial = 0;
    root_ = std::filesystem::temp_directory_path() /
      ("micro_ros_system_" + std::to_string(getpid()) + "_" + std::to_string(++serial));
    std::filesystem::create_directories(root_);
    std::ofstream(root_ / "driver.yaml") <<
      "motor_hardware:\n"
      "  transmissions_file: transmissions.yaml\n"
      "  motors:\n"
      "    a: {id: 8, joint: legacy_a}\n"
      "    b: {id: 9, joint: legacy_b}\n";
    std::ofstream(root_ / "transmissions.yaml") <<
      "transmissions:\n"
      "  pair:\n"
      "    plugin: transmission_interface/DifferentialTransmission\n"
      "    actuators: [a,b]\n"
      "    joints: [yaw,pitch]\n";
    peer_ = std::make_shared<rclcpp::Node>("micro_ros_system_test_peer_" + std::to_string(serial));
    motion_pub_ = peer_->create_publisher<M>("/motor/motion",
      rclcpp::QoS(1).best_effort());
    control_pub_ = peer_->create_publisher<C>("/motor/state",
      rclcpp::QoS(1).best_effort());
    stop_pub_ = peer_->create_publisher<std_msgs::msg::Empty>("/control/stop",
      rclcpp::QoS(1).reliable());
    command_sub_ = peer_->create_subscription<Q>("/motor/command",
      rclcpp::QoS(1).reliable(), [this](Q::SharedPtr message) {
        commands_.push_back(*message);
      });
  }

  void TearDown() override {
    command_sub_.reset();
    stop_pub_.reset();
    control_pub_.reset();
    motion_pub_.reset();
    peer_.reset();
    std::filesystem::remove_all(root_);
  }

  hardware_interface::HardwareInfo info(
    const std::vector<std::string> &joints = {"pitch", "yaw"}) {
    hardware_interface::HardwareInfo result;
    result.name = "micro_ros_system_test";
    result.type = "system";
    result.hardware_parameters["config_file"] = (root_ / "driver.yaml").string();
    for (const auto &name : joints) {
      hardware_interface::ComponentInfo joint;
      joint.name = name;
      for (const auto &interface_name : {"position", "velocity"}) {
        hardware_interface::InterfaceInfo command;
        command.name = interface_name;
        command.min = "-1.5";
        command.max = "1.5";
        joint.command_interfaces.push_back(command);
      }
      for (const auto &interface_name : {"position", "velocity", "effort"}) {
        hardware_interface::InterfaceInfo state;
        state.name = interface_name;
        joint.state_interfaces.push_back(state);
      }
      result.joints.push_back(joint);
    }
    return result;
  }

  hardware_interface::HardwareInfo effort_info() {
    auto result = info();
    for (auto &joint : result.joints) {
      hardware_interface::InterfaceInfo effort;
      effort.name = "effort";
      effort.min = "-2";
      effort.max = "2";
      joint.command_interfaces.push_back(effort);
    }
    return result;
  }

  std::vector<std::string> effort_interfaces() {
    return {"pitch/effort", "yaw/effort"};
  }

  void wait_for_feedback_connections() {
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    while ((motion_pub_->get_subscription_count() == 0U ||
            control_pub_->get_subscription_count() == 0U ||
            command_sub_->get_publisher_count() == 0U) &&
           std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(peer_);
      std::this_thread::sleep_for(2ms);
    }
    ASSERT_GE(motion_pub_->get_subscription_count(), 1U);
    ASSERT_GE(control_pub_->get_subscription_count(), 1U);
    ASSERT_GE(command_sub_->get_publisher_count(), 1U);
    std::this_thread::sleep_for(10ms);
  }

  std::unique_ptr<motor_hardware_interface::MicroRosSystem>
  initialized(const hardware_interface::HardwareInfo &hardware_info) {
    auto system = std::make_unique<motor_hardware_interface::MicroRosSystem>();
    EXPECT_EQ(system->on_init(hardware_info), CallbackReturn::SUCCESS);
    wait_for_feedback_connections();
    return system;
  }

  static builtin_interfaces::msg::Time ns_to_stamp(uint64_t ns) {
    builtin_interfaces::msg::Time t;
    t.sec = static_cast<int32_t>(ns / 1000000000ULL);
    t.nanosec = static_cast<uint32_t>(ns % 1000000000ULL);
    return t;
  }

  static uint64_t stamp_to_ns(const builtin_interfaces::msg::Time &t) {
    return static_cast<uint64_t>(t.sec) * 1000000000ULL + static_cast<uint64_t>(t.nanosec);
  }

  M motion_message(uint32_t age = 0) {
    M message;
    message.header.stamp = ns_to_stamp(stamp());
    message.seq = ++motion_seq_;
    for (const auto &[id, position, velocity, effort] :
         std::vector<std::tuple<uint16_t, float, float, float>>{
           {8, 0.2f, 0.3f, 0.4f}, {9, -0.2f, -0.3f, -0.4f}}) {
      firmware_msgs::msg::MotorMotionStateTarget state;
      state.motor_id = id;
      state.position = position;
      state.velocity = velocity;
      state.effort = effort;
      state.state_age_ms = age;
      state.target_source = firmware_msgs::msg::MotorMotionStateTarget::TARGET_SOURCE_SNAPSHOT;
      message.states.push_back(state);
    }
    return message;
  }

  void publish_motion(uint32_t age = 0) {
    motion_pub_->publish(motion_message(age));
  }

  C control_message(
    uint64_t session = 1, bool armed = true, uint32_t age = 0, bool complete = true,
    bool motion_enabled = true,
    uint8_t execution_state = firmware_msgs::msg::MotorState::EXECUTION_COMMAND,
    uint16_t last_failure_reason = 0) {
    C message;
    message.schema_version = C::SCHEMA_VERSION;
    message.header.stamp = ns_to_stamp(stamp());
    message.session_id = session;
    message.sequence = ++control_seq_;
    message.snapshot_tick_ms = 1;
    for (uint16_t id : {uint16_t{8}, uint16_t{9}}) {
      if (!complete && id == 9) {
        continue;
      }
      firmware_msgs::msg::MotorState state;
      state.motor_id = id;
      state.online = true;
      state.control_lifecycle = firmware_msgs::msg::MotorState::CONTROL_LIFECYCLE_ACTIVE;
      state.execution_state = execution_state;
      state.policy_enabled = armed;
      state.motion_enabled = motion_enabled;
      state.state_age_ms = age;
      state.unified_fault_code = 0;
      state.vendor_fault_code = 0;
      state.last_failure_reason = last_failure_reason;
      state.policy_generation = 1;
      message.motors.push_back(state);
    }
    return message;
  }

  void publish_control(
    uint64_t session = 1, bool armed = true, uint32_t age = 0, bool complete = true,
    bool motion_enabled = true,
    uint8_t execution_state = firmware_msgs::msg::MotorState::EXECUTION_COMMAND,
    uint16_t last_failure_reason = 0) {
    control_pub_->publish(control_message(session, armed, age, complete, motion_enabled,
                                          execution_state, last_failure_reason));
  }

  CallbackReturn run_activation(motor_hardware_interface::MicroRosSystem &system,
                                bool armed = false, uint32_t motion_age = 0) {
    std::atomic<bool> stop{false};
    std::thread feedback([&] {
      while (!stop.load()) {
        publish_motion(motion_age);
        publish_control(1, armed);
        std::this_thread::sleep_for(2ms);
      }
    });
    const auto result = system.on_activate(rclcpp_lifecycle::State());
    stop.store(true);
    feedback.join();
    return result;
  }

  void activate(motor_hardware_interface::MicroRosSystem &system,
                bool armed = false) {
    EXPECT_EQ(run_activation(system, armed), CallbackReturn::SUCCESS);
  }

  void spin_until_command(std::size_t count, std::chrono::milliseconds timeout = 300ms) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (commands_.size() < count && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(peer_);
      std::this_thread::sleep_for(2ms);
    }
  }

  bool spin_until_target_count(
    std::size_t target_count, std::chrono::milliseconds timeout = 300ms) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(peer_);
      if (!commands_.empty() && commands_.back().targets.size() == target_count) {
        return true;
      }
      std::this_thread::sleep_for(2ms);
    }
    return false;
  }

  std::vector<std::string> all_command_interfaces() {
    return {"pitch/position", "pitch/velocity", "yaw/position", "yaw/velocity"};
  }

  void start_writer(motor_hardware_interface::MicroRosSystem &system) {
    const auto interfaces = all_command_interfaces();
    ASSERT_EQ(system.prepare_command_mode_switch(interfaces, {}),
              hardware_interface::return_type::OK);
    ASSERT_EQ(system.perform_command_mode_switch(interfaces, {}),
              hardware_interface::return_type::OK);
  }

  void stop_writer(motor_hardware_interface::MicroRosSystem &system) {
    const auto interfaces = all_command_interfaces();
    ASSERT_EQ(system.prepare_command_mode_switch({}, interfaces),
              hardware_interface::return_type::OK);
    ASSERT_EQ(system.perform_command_mode_switch({}, interfaces),
              hardware_interface::return_type::OK);
  }

  void arm(motor_hardware_interface::MicroRosSystem &system) {
    publish_motion();
    publish_control(1, true);
    ASSERT_EQ(system.read(rclcpp::Time(0), rclcpp::Duration(10ms)),
              hardware_interface::return_type::OK);
    start_writer(system);
  }

  void stop_via_topic(motor_hardware_interface::MicroRosSystem &system) {
    const auto deadline = std::chrono::steady_clock::now() + 100ms;
    while (!stop_pub_->get_subscription_count() && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(1ms);
    }
    ASSERT_GE(stop_pub_->get_subscription_count(), 1U);
    stop_pub_->publish(std_msgs::msg::Empty());
    auto interfaces = system.export_command_interfaces();
    while (!std::isnan(interfaces[0].get_value()) && std::chrono::steady_clock::now() < deadline) {
      ASSERT_EQ(system.read(rclcpp::Time(0), rclcpp::Duration(10ms)),
                hardware_interface::return_type::OK);
      std::this_thread::sleep_for(1ms);
    }
    ASSERT_TRUE(std::isnan(interfaces[0].get_value()));
  }

  void expect_snapshot(motor_hardware_interface::MicroRosSystem &system, std::size_t target_count) {
    rclcpp::spin_some(peer_);
    const auto count = commands_.size();
    ASSERT_EQ(system.write(rclcpp::Time(0), rclcpp::Duration(10ms)),
              hardware_interface::return_type::OK);
    spin_until_command(count + 1);
    ASSERT_EQ(commands_.size(), count + 1);
    EXPECT_EQ(commands_.back().targets.size(), target_count);
  }
};

TEST_F(MicroRosSystemTest, PartialPolicyCommandsOnlyEnabledMotorInCoupledGroup) {
  auto system = initialized(info());
  activate(*system, false);
  start_writer(*system);
  auto control = control_message();
  control.motors[1].policy_enabled = false;
  control.motors[1].control_lifecycle =
    firmware_msgs::msg::MotorState::CONTROL_LIFECYCLE_INACTIVE;
  control_pub_->publish(control);
  publish_motion();
  std::this_thread::sleep_for(5ms);
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  expect_snapshot(*system, 1U);
  ASSERT_EQ(commands_.back().targets.size(), 1U);
  EXPECT_EQ(commands_.back().targets.front().motor_id, 8U);
}

TEST_F(MicroRosSystemTest, ValidatesIdsJointsAndFiniteInterfaceBoundsBeforeActivation) {
  auto valid = initialized(info());
  auto commands = valid->export_command_interfaces();
  auto states = valid->export_state_interfaces();
  ASSERT_EQ(commands.size(), 4U);
  EXPECT_EQ(commands[0].get_name(), "pitch/position");
  EXPECT_EQ(commands[1].get_name(), "pitch/velocity");
  ASSERT_EQ(states.size(), 6U);
  EXPECT_EQ(states[0].get_name(), "pitch/position");

  motor_hardware_interface::MicroRosSystem missing_joint;
  EXPECT_EQ(missing_joint.on_init(info({"pitch"})), CallbackReturn::ERROR);
  motor_hardware_interface::MicroRosSystem extra_joint;
  EXPECT_EQ(extra_joint.on_init(info({"pitch", "yaw", "extra"})), CallbackReturn::ERROR);

  auto bad_bounds = info();
  bad_bounds.joints[0].command_interfaces[0].min = "nan";
  motor_hardware_interface::MicroRosSystem nonfinite;
  EXPECT_EQ(nonfinite.on_init(bad_bounds), CallbackReturn::ERROR);
  bad_bounds.joints[0].command_interfaces[0].min = "2";
  bad_bounds.joints[0].command_interfaces[0].max = "1";
  motor_hardware_interface::MicroRosSystem reversed;
  EXPECT_EQ(reversed.on_init(bad_bounds), CallbackReturn::ERROR);
}

TEST_F(MicroRosSystemTest, RejectsDuplicateOrOutOfRangeMotorIds) {
  std::ofstream(root_ / "driver.yaml") <<
    "motor_hardware:\n  transmissions_file: transmissions.yaml\n"
    "  motors:\n    a: {id: 8, joint: legacy_a}\n    b: {id: 8, joint: legacy_b}\n";
  motor_hardware_interface::MicroRosSystem duplicate;
  EXPECT_EQ(duplicate.on_init(info()), CallbackReturn::ERROR);
  std::ofstream(root_ / "driver.yaml") <<
    "motor_hardware:\n  transmissions_file: transmissions.yaml\n"
    "  motors:\n    a: {id: 8, joint: legacy_a}\n    b: {id: 65, joint: legacy_b}\n";
  motor_hardware_interface::MicroRosSystem out_of_range;
  EXPECT_EQ(out_of_range.on_init(info()), CallbackReturn::ERROR);
}

TEST_F(MicroRosSystemTest, ActivationUsesMeasuredJointPositionsAndLeaseStaysEmpty) {
  auto system = initialized(info());
  activate(*system, false);
  auto states = system->export_state_interfaces();
  const auto model = robot_transmission::Model::load((root_ / "driver.yaml").string());
  const auto expected = model.actuator_to_joint({
    {"a", robot_transmission::Axis(0.2, 0.3, 0.4)},
    {"b", robot_transmission::Axis(-0.2, -0.3, -0.4)}});
  EXPECT_NEAR(states[0].get_value(), expected.at("pitch").position, 1e-6);
  EXPECT_NEAR(states[1].get_value(), expected.at("pitch").velocity, 1e-6);
  EXPECT_NEAR(states[2].get_value(), expected.at("pitch").effort, 1e-6);
  EXPECT_NEAR(states[3].get_value(), expected.at("yaw").position, 1e-6);
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(1);
  ASSERT_EQ(commands_.size(), 1U);
  EXPECT_EQ(commands_[0].targets.size(), 0U);
  EXPECT_NE(commands_[0].sequence, 0U);
  EXPECT_NE(stamp_to_ns(commands_[0].header.stamp), 0U);
}

TEST_F(MicroRosSystemTest, IdleFeedbackTimeoutRecoversWithoutHardwareReactivation) {
  auto system = initialized(info());
  const auto states = system->export_state_interfaces();
  ASSERT_EQ(states.size(), 6U);
  activate(*system, false);
  for (const auto &state : states) ASSERT_TRUE(std::isfinite(state.get_value()));

  std::this_thread::sleep_for(320ms);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  for (const auto &state : states) EXPECT_TRUE(std::isnan(state.get_value())) << state.get_name();
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  EXPECT_TRUE(spin_until_target_count(0));
  publish_motion();
  publish_control(1, false);
  std::this_thread::sleep_for(10ms);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  for (const auto &state : states) EXPECT_TRUE(std::isfinite(state.get_value())) << state.get_name();
}

TEST_F(MicroRosSystemTest, HistoricalFailureDoesNotOverrideCurrentActivePermission) {
  auto system = initialized(info());
  activate(*system, false);
  arm(*system);
  publish_motion();
  publish_control(1, true, 0, true, true,
    firmware_msgs::msg::MotorState::EXECUTION_COMMAND, 9);
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  EXPECT_TRUE(spin_until_target_count(2));
}

TEST_F(MicroRosSystemTest, UnarmedCurrentFaultCannotResumePendingCommand) {
  auto system = initialized(info());
  activate(*system, false);
  start_writer(*system);
  auto interfaces = system->export_command_interfaces();
  interfaces[0].set_value(0.8);
  publish_motion();
  auto fault = control_message(1, false);
  fault.motors[0].unified_fault_code = 1;
  control_pub_->publish(fault);
  std::this_thread::sleep_for(10ms);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
  publish_motion();
  publish_control(1, true);
  std::this_thread::sleep_for(10ms);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
  spin_until_command(1);
  for (const auto &command : commands_) {
    EXPECT_TRUE(command.targets.empty());
  }
  EXPECT_EQ(system->on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  activate(*system, true);
  start_writer(*system);
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  EXPECT_TRUE(spin_until_target_count(2));
}

TEST_F(MicroRosSystemTest, ActivationDiscardsExpiredDiscoverySamplesAndWaitsForFreshFeedback) {
  auto system = initialized(info());
  std::atomic<bool> stop{false};
  std::thread feedback([&] {
    auto old_motion = motion_message(); old_motion.header.stamp = ns_to_stamp(stamp() - 1000000000ULL);
    auto old_control = control_message(1, false); old_control.header.stamp = ns_to_stamp(stamp() - 1000000000ULL);
    motion_pub_->publish(old_motion); control_pub_->publish(old_control);
    std::this_thread::sleep_for(40ms);
    while (!stop.load()) {
      publish_motion(); publish_control(1, false);
      std::this_thread::sleep_for(2ms);
    }
  });
  const auto result = system->on_activate(rclcpp_lifecycle::State());
  stop.store(true); feedback.join();
  ASSERT_EQ(result, CallbackReturn::SUCCESS);
  spin_until_command(1);
  ASSERT_FALSE(commands_.empty());
  for (const auto &command : commands_) EXPECT_TRUE(command.targets.empty());
  for (const auto &state : system->export_state_interfaces()) EXPECT_TRUE(std::isfinite(state.get_value()));
}

TEST_F(MicroRosSystemTest, ActivationWaitsForDelayedDiscoveryWithoutSendingTargets) {
  auto system = initialized(info());
  std::atomic<bool> stop{false};
  std::thread feedback([&] {
    std::this_thread::sleep_for(1200ms);
    while (!stop.load()) {
      publish_motion(); publish_control(1, false);
      std::this_thread::sleep_for(2ms);
    }
  });
  const auto result = system->on_activate(rclcpp_lifecycle::State());
  stop.store(true); feedback.join();
  ASSERT_EQ(result, CallbackReturn::SUCCESS);
  spin_until_command(1);
  ASSERT_FALSE(commands_.empty());
  for (const auto &command : commands_) EXPECT_TRUE(command.targets.empty());
}

TEST_F(MicroRosSystemTest, ActivationRejectsPresentDeviceFault) {
  auto system = initialized(info());
  std::atomic<bool> stop{false};
  std::thread feedback([&] {
    while (!stop.load()) {
      auto control = control_message(1, false);
      control.motors[0].vendor_fault_code = 2;
      control_pub_->publish(control);
      publish_motion();
      std::this_thread::sleep_for(2ms);
    }
  });
  const auto result = system->on_activate(rclcpp_lifecycle::State());
  stop.store(true);
  feedback.join();
  EXPECT_EQ(result, CallbackReturn::ERROR);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
}

TEST_F(MicroRosSystemTest, AggregatedFeedbackControlsOnlyConfiguredDevices) {
  auto system = initialized(info());
  std::atomic<bool> stop{false};
  std::thread feedback([&] {
    while (!stop.load()) {
      auto control = control_message();
      firmware_msgs::msg::MotorState unrelated_control;
      unrelated_control.motor_id = 10;
      unrelated_control.vendor_fault_code = 1;
      control.motors.push_back(unrelated_control);
      control_pub_->publish(control);
      auto motion = motion_message();
      firmware_msgs::msg::MotorMotionStateTarget unrelated_motion;
      unrelated_motion.motor_id = 10;
      unrelated_motion.position = std::numeric_limits<float>::quiet_NaN();
      unrelated_motion.state_age_ms = std::numeric_limits<uint32_t>::max();
      unrelated_motion.target_source = 2;
      motion.states.push_back(unrelated_motion);
      motion_pub_->publish(motion);
      std::this_thread::sleep_for(2ms);
    }
  });
  const auto result = system->on_activate(rclcpp_lifecycle::State());
  stop.store(true);
  feedback.join();
  ASSERT_EQ(result, CallbackReturn::SUCCESS);
  start_writer(*system);
  ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  ASSERT_TRUE(spin_until_target_count(2));
  for (const auto &target : commands_.back().targets) {
    EXPECT_TRUE(target.motor_id == 8 || target.motor_id == 9);
  }
}

TEST_F(MicroRosSystemTest, AggregatesStillRequireUniqueAndCompleteConfiguredIds) {
  for (bool duplicate : {false, true}) {
    auto system = initialized(info());
    activate(*system, false);
    auto motion = motion_message();
    if (duplicate) {
      motion.states.push_back(motion.states.front());
    } else {
      motion.states.pop_back();
    }
    motion_pub_->publish(motion);
    publish_control(1, false);
    std::this_thread::sleep_for(10ms);
    EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
              hardware_interface::return_type::ERROR);
  }
}

TEST_F(MicroRosSystemTest, ActivationCannotSucceedAfterRejectedStartupFrame) {
  auto system = initialized(info());
  std::atomic<bool> stop{false};
  std::thread feedback([&] {
    const auto healthy_at = std::chrono::steady_clock::now() + 40ms;
    while (!stop.load()) {
      publish_control(1, false);
      auto motion = motion_message();
      if (std::chrono::steady_clock::now() < healthy_at) {
        motion.states[0].target_source = 2;
      }
      motion_pub_->publish(motion);
      std::this_thread::sleep_for(2ms);
    }
  });
  const auto result = system->on_activate(rclcpp_lifecycle::State());
  stop.store(true);
  feedback.join();
  EXPECT_EQ(result, CallbackReturn::ERROR);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
}

TEST_F(MicroRosSystemTest, ActivationWaitsForInitialUnmeasuredMotionFrames) {
  auto system = initialized(info());
  std::atomic<bool> stop{false};
  std::thread feedback([&] {
    const auto healthy_at = std::chrono::steady_clock::now() + 40ms;
    while (!stop.load()) {
      publish_control(1, false);
      auto motion = motion_message();
      if (std::chrono::steady_clock::now() < healthy_at) {
        motion.states[0].position = std::numeric_limits<float>::quiet_NaN();
        motion.states[0].velocity = std::numeric_limits<float>::quiet_NaN();
        motion.states[0].effort = std::numeric_limits<float>::quiet_NaN();
        motion.states[0].state_age_ms = std::numeric_limits<uint32_t>::max();
        motion.states[0].target_source = motion.states[0].TARGET_SOURCE_NONE;
      }
      motion_pub_->publish(motion);
      std::this_thread::sleep_for(2ms);
    }
  });
  const auto result = system->on_activate(rclcpp_lifecycle::State());
  stop.store(true);
  feedback.join();
  EXPECT_EQ(result, CallbackReturn::SUCCESS);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
}

TEST_F(MicroRosSystemTest, ActivationWaitsForPreProfileNanVelocityEffort) {
  auto system = initialized(info());
  std::atomic<bool> stop{false};
  std::thread feedback([&] {
    const auto healthy_at = std::chrono::steady_clock::now() + 40ms;
    while (!stop.load()) {
      publish_control(1, false);
      auto motion = motion_message();
      if (std::chrono::steady_clock::now() < healthy_at) {
        motion.states[0].velocity = std::numeric_limits<float>::quiet_NaN();
        motion.states[0].effort = std::numeric_limits<float>::quiet_NaN();
        motion.states[0].state_age_ms = 5U;
        motion.states[0].target_source = motion.states[0].TARGET_SOURCE_NONE;
      }
      motion_pub_->publish(motion);
      std::this_thread::sleep_for(2ms);
    }
  });
  const auto result = system->on_activate(rclcpp_lifecycle::State());
  stop.store(true);
  feedback.join();
  EXPECT_EQ(result, CallbackReturn::SUCCESS);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
}

TEST_F(MicroRosSystemTest, MeasuredAgeIncludesQueuedSourceDelay) {
  auto system = initialized(info());
  activate(*system, false);
  start_writer(*system);
  std::this_thread::sleep_for(60ms);
  auto motion = motion_message(270);
  motion.header.stamp = ns_to_stamp(stamp() - 50000000ULL);
  motion_pub_->publish(motion);
  publish_control(1, false);
  std::this_thread::sleep_for(5ms);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
}

TEST_F(MicroRosSystemTest, QueuedMeasuredAgeContinuesAgingAfterReception) {
  auto system = initialized(info());
  activate(*system, false);
  start_writer(*system);
  std::this_thread::sleep_for(60ms);
  auto motion = motion_message(235);
  motion.header.stamp = ns_to_stamp(stamp() - 40000000ULL);
  motion_pub_->publish(motion);
  publish_control(1, false);
  std::this_thread::sleep_for(5ms);
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  std::this_thread::sleep_for(40ms);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
}

TEST_F(MicroRosSystemTest, ControllerClaimsGateWriterAndRestartUsesFreshMeasurement) {
  auto system = initialized(info());
  activate(*system, false);

  EXPECT_EQ(system->prepare_command_mode_switch({"other/position"}, {}),
            hardware_interface::return_type::OK);
  EXPECT_EQ(system->perform_command_mode_switch({"other/position"}, {}),
            hardware_interface::return_type::OK);
  EXPECT_EQ(system->prepare_command_mode_switch({"pitch/position"}, {}),
            hardware_interface::return_type::ERROR);
  const auto baseline = commands_.size();
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(baseline + 1);
  ASSERT_EQ(commands_.size(), baseline + 1);
  EXPECT_EQ(commands_.back().targets.size(), 0U);

  arm(*system);
  auto command_interfaces = system->export_command_interfaces();
  command_interfaces[0].set_value(0.1);
  command_interfaces[2].set_value(0.3);
  const auto after_disarmed_write = commands_.size();
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(after_disarmed_write + 1);
  ASSERT_EQ(commands_.size(), after_disarmed_write + 1);
  EXPECT_EQ(commands_.back().targets.size(), 2U);

  stop_writer(*system);
  const auto before_stop_write = commands_.size();
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(before_stop_write + 1);
  ASSERT_EQ(commands_.size(), before_stop_write + 1);
  EXPECT_EQ(commands_.back().targets.size(), 0U);

  publish_motion();
  publish_control(1, true);
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  start_writer(*system);
  const auto before_restart_write = commands_.size();
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(before_restart_write + 1);
  ASSERT_EQ(commands_.size(), before_restart_write + 1);
  ASSERT_EQ(commands_.back().targets.size(), 2U);
  const auto model = robot_transmission::Model::load((root_ / "driver.yaml").string());
  const auto states = system->export_state_interfaces();
  const auto expected = model.joint_to_actuator({
    {"pitch", robot_transmission::Axis(states[0].get_value(), 0.0, 0.0)},
    {"yaw", robot_transmission::Axis(states[3].get_value(), 0.0, 0.0)}});
  for (const auto &target : commands_.back().targets) {
    const auto name = target.motor_id == 8 ? "a" : "b";
    ASSERT_TRUE(expected.count(name));
    EXPECT_NEAR(target.position, expected.at(name).position, 1e-6);
    EXPECT_NEAR(target.velocity, expected.at(name).velocity, 1e-6);
  }
}

TEST_F(MicroRosSystemTest, PolicyActiveWithoutMotionEnabledCanEmitFirstTarget) {
  auto system = initialized(info());
  activate(*system, false);
  for (int cycle = 0; cycle < 5; ++cycle) {
    publish_motion();
    publish_control(1, true, 0, true, false);
    std::this_thread::sleep_for(10ms);
    ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
              hardware_interface::return_type::OK);
  }
  start_writer(*system);
  auto interfaces = system->export_command_interfaces();
  interfaces[0].set_value(0.1);
  interfaces[2].set_value(0.2);
  const auto before_write = commands_.size();
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(before_write + 1);
  ASSERT_TRUE(spin_until_target_count(2));
  EXPECT_GE(commands_.size(), before_write + 1);
  EXPECT_EQ(commands_.back().targets.size(), 2U);
}

TEST_F(MicroRosSystemTest, EnablingAfterFirstTargetDoesNotRevokeAuthority) {
  auto system = initialized(info());
  activate(*system, false);
  for (int cycle = 0; cycle < 5; ++cycle) {
    publish_motion();
    publish_control(1, true, 0, true, false,
                    firmware_msgs::msg::MotorState::EXECUTION_ENABLING);
    std::this_thread::sleep_for(10ms);
    ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
              hardware_interface::return_type::OK);
  }
  start_writer(*system);
  auto interfaces = system->export_command_interfaces();
  interfaces[0].set_value(0.1);
  interfaces[2].set_value(0.2);
  const auto before_write = commands_.size();
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(before_write + 1);
  ASSERT_TRUE(spin_until_target_count(2));
  EXPECT_GE(commands_.size(), before_write + 1);
  EXPECT_EQ(commands_.back().targets.size(), 2U);

  for (int cycle = 0; cycle < 5; ++cycle) {
    publish_control(1, true, 0, true, false,
                    firmware_msgs::msg::MotorState::EXECUTION_ENABLING);
    std::this_thread::sleep_for(10ms);
    EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
              hardware_interface::return_type::OK);
  }
  const auto after_enabling = commands_.size();
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(after_enabling + 1);
  ASSERT_TRUE(spin_until_target_count(2));
  EXPECT_GE(commands_.size(), after_enabling + 1);
  EXPECT_EQ(commands_.back().targets.size(), 2U);
}

TEST_F(MicroRosSystemTest, WritesMappedJointPositionAndVelocityOncePerControlCycle) {
  auto system = initialized(info());
  activate(*system, false);
  arm(*system);
  auto command_interfaces = system->export_command_interfaces();
  command_interfaces[0].set_value(0.1);
  command_interfaces[1].set_value(0.2);
  command_interfaces[2].set_value(0.3);
  command_interfaces[3].set_value(0.4);
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(1);
  ASSERT_EQ(commands_.size(), 1U);
  ASSERT_EQ(commands_[0].targets.size(), 2U);
  auto model = robot_transmission::Model::load((root_ / "driver.yaml").string());
  const auto expected = model.joint_to_actuator({
    {"pitch", robot_transmission::Axis(0.1, 0.2, 0.0)},
    {"yaw", robot_transmission::Axis(0.3, 0.4, 0.0)}});
  for (const auto &target : commands_[0].targets) {
    const auto name = target.motor_id == 8 ? "a" : "b";
    ASSERT_TRUE(expected.count(name));
    EXPECT_NEAR(target.position, expected.at(name).position, 1e-6);
    EXPECT_NEAR(target.velocity, expected.at(name).velocity, 1e-6);
    EXPECT_NEAR(target.effort, 0.0, 1e-6);
  }
  std::this_thread::sleep_for(40ms);
  rclcpp::spin_some(peer_);
  EXPECT_EQ(commands_.size(), 1U);
  std::this_thread::sleep_for(1ms);
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(2);
  ASSERT_EQ(commands_.size(), 2U);
  EXPECT_NE(commands_[1].sequence, commands_[0].sequence);
  EXPECT_NE(stamp_to_ns(commands_[1].header.stamp), stamp_to_ns(commands_[0].header.stamp));
}

TEST_F(MicroRosSystemTest, AtomicPositionLimitsAllowOverrideAndKeepCommandValidation) {
  auto system = initialized(info());
  activate(*system, false);
  auto client = std::make_shared<rclcpp::AsyncParametersClient>(
    peer_, "micro_ros_system_micro_ros_system_test");
  ASSERT_TRUE(client->wait_for_service(500ms));
  const auto pump = [&](auto &future) {
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    while (future.wait_for(0ms) != std::future_status::ready &&
           std::chrono::steady_clock::now() < deadline) {
      publish_motion(); publish_control(1, true);
      EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
                hardware_interface::return_type::OK);
      rclcpp::spin_some(peer_);
      std::this_thread::sleep_for(2ms);
    }
    return future.wait_for(0ms) == std::future_status::ready;
  };
  const auto set = [&](const std::vector<rclcpp::Parameter> &parameters) {
    auto future = client->set_parameters_atomically(parameters);
    if (!pump(future)) {
      ADD_FAILURE() << "position limit parameter service timed out";
      return rcl_interfaces::msg::SetParametersResult{};
    }
    return future.get();
  };
  const auto limits = [](std::vector<std::string> names, std::vector<double> bounds) {
    return std::vector<rclcpp::Parameter>{
      rclcpp::Parameter("position_limit_names", names),
      rclcpp::Parameter("position_limit_bounds", bounds)};
  };
  const auto widened = limits({"pitch"}, {-3.0, 3.0});
  ASSERT_TRUE(set(limits({"yaw", "pitch"}, {-3, 3, -3, 3})).successful);
  ASSERT_TRUE(set(widened).successful);
  EXPECT_TRUE(set({rclcpp::Parameter("use_sim_time", false)}).successful);
  for (const auto &invalid : {
      limits({"unknown"}, {-3, 3}), limits({"pitch", "pitch"}, {-3, 3, -3, 3}),
      limits({"pitch"}, {-3}), limits({"pitch"}, {3, 3}), limits({}, {}),
      limits({"pitch"}, {std::numeric_limits<double>::quiet_NaN(), 3}),
      limits({"pitch"}, {-3, std::numeric_limits<double>::infinity()}),
      std::vector<rclcpp::Parameter>{widened[0]},
      std::vector<rclcpp::Parameter>{rclcpp::Parameter("position_limit_names", 1), widened[1]}}) {
    EXPECT_FALSE(set(invalid).successful);
  }
  auto readback = client->get_parameters({"position_limit_names", "position_limit_bounds"});
  ASSERT_TRUE(pump(readback));
  EXPECT_EQ(readback.get(), widened);

  arm(*system);
  auto handles = system->export_command_interfaces();
  handles[0].set_value(2.0); handles[2].set_value(0.2);
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  ASSERT_TRUE(spin_until_target_count(2));
  stop_via_topic(*system);
  EXPECT_FALSE(set(limits({"pitch"}, {-1, 1})).successful);
  stop_writer(*system);
  start_writer(*system);
  auto updated = system->export_command_interfaces();
  updated[0].set_value(2.0); updated[2].set_value(0.2);
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  updated[0].set_value(3.1);
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
  ASSERT_EQ(system->on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  activate(*system, true);
  start_writer(*system);
  auto reset = system->export_command_interfaces();
  reset[0].set_value(2.0); reset[2].set_value(2.0);
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
}

TEST_F(MicroRosSystemTest, PositionLimitsCanBeUpdatedWhenOnlyEffortClaimed) {
  auto system = initialized(info());
  activate(*system, false);
  auto client = std::make_shared<rclcpp::AsyncParametersClient>(
    peer_, "micro_ros_system_micro_ros_system_test");
  ASSERT_TRUE(client->wait_for_service(500ms));
  const auto pump = [&](auto &future) {
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    while (future.wait_for(0ms) != std::future_status::ready &&
           std::chrono::steady_clock::now() < deadline) {
      publish_motion(); publish_control(1, true);
      EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
                hardware_interface::return_type::OK);
      rclcpp::spin_some(peer_);
      std::this_thread::sleep_for(2ms);
    }
    return future.wait_for(0ms) == std::future_status::ready;
  };
  ASSERT_EQ(system->perform_command_mode_switch(effort_interfaces(), {}),
            hardware_interface::return_type::OK);
  auto set_future = client->set_parameters_atomically({
    rclcpp::Parameter("position_limit_names", std::vector<std::string>{"pitch"}),
    rclcpp::Parameter("position_limit_bounds", std::vector<double>{-0.4, 0.4})});
  ASSERT_TRUE(pump(set_future));
  EXPECT_TRUE(set_future.get().successful);
  arm(*system);
  auto reject_future = client->set_parameters_atomically({
    rclcpp::Parameter("position_limit_names", std::vector<std::string>{"pitch"}),
    rclcpp::Parameter("position_limit_bounds", std::vector<double>{-0.5, 0.5})});
  ASSERT_TRUE(pump(reject_future));
  EXPECT_FALSE(reject_future.get().successful);
  stop_writer(*system);
}

TEST_F(MicroRosSystemTest, JointCommandOutsideUrdfBoundsStopsWholeSnapshot) {
  auto system = initialized(info());
  activate(*system, false);
  arm(*system);
  auto interfaces = system->export_command_interfaces();
  interfaces[0].set_value(2.0);
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
  spin_until_command(1);
  ASSERT_EQ(commands_.size(), 1U);
  EXPECT_EQ(commands_[0].targets.size(), 0U);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
}

TEST_F(MicroRosSystemTest, PositionAndVelocityBoundaryRoundoffIsNormalizedBeforeMapping) {
  constexpr double lower = -0.12, upper = 0.14;
  auto hardware_info = info();
  for (auto &joint : hardware_info.joints) {
    for (auto &interface : joint.command_interfaces) {
      interface.min = "-0.12";
      interface.max = "0.14";
    }
  }
  auto system = initialized(hardware_info);
  activate(*system, false);
  arm(*system);
  auto interfaces = system->export_command_interfaces();
  ASSERT_EQ(interfaces.size(), 4U);

  // 实际动作 4389/4417 ms 的端点经 float32 输入归一后均为 0.14；
  // 第二点微小负速度使三次 Hermite 在段内产生约 9e-16 的外侧误差。
  const double dt = 0.028, end_velocity = -2.2402714506741015e-13, s = 2.0 / 3.0;
  const double a = dt * end_velocity, b = -dt * end_velocity;
  const double plateau = ((a * s + b) * s) * s + upper;
  ASSERT_GT(plateau, upper);
  const auto model = robot_transmission::Model::load((root_ / "driver.yaml").string());
  for (const auto &values : std::vector<std::vector<double>>{
      {std::nextafter(upper, INFINITY), std::nextafter(lower, -INFINITY),
       std::nextafter(lower, -INFINITY), std::nextafter(upper, INFINITY)},
      {plateau, 0.0, lower - (plateau - upper), 0.0}}) {
    std::vector<double> expected;
    for (std::size_t i = 0; i < interfaces.size(); ++i) {
      interfaces[i].set_value(values[i]);
      expected.push_back(std::min(std::max(values[i], lower), upper));
    }
    publish_motion();
    publish_control(1, true);
    ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
              hardware_interface::return_type::OK);
    commands_.clear();
    ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
              hardware_interface::return_type::OK);
    for (std::size_t i = 0; i < interfaces.size(); ++i) {
      EXPECT_EQ(interfaces[i].get_value(), expected[i]);
    }
    ASSERT_TRUE(spin_until_target_count(2));
    const auto mapped = model.joint_to_actuator({
      {"pitch", robot_transmission::Axis(expected[0], expected[1], 0.0)},
      {"yaw", robot_transmission::Axis(expected[2], expected[3], 0.0)}});
    for (const auto &target : commands_.back().targets) {
      const auto &axis = mapped.at(target.motor_id == 8 ? "a" : "b");
      EXPECT_EQ(target.position, static_cast<float>(axis.position));
      EXPECT_EQ(target.velocity, static_cast<float>(axis.velocity));
      EXPECT_EQ(target.effort, 0.0f);
    }
  }
}

TEST_F(MicroRosSystemTest, PositionAndVelocityOvershootBeyondRoundoffStillLatchesStop) {
  for (const std::size_t index : {0U, 1U}) {
    for (const double value : {-0.12 - 1e-10, 0.14 + 1e-10}) {
      SCOPED_TRACE(::testing::Message() << "interface=" << index << " value=" << value);
      auto hardware_info = info();
      for (auto &joint : hardware_info.joints) {
        for (auto &interface : joint.command_interfaces) {
          interface.min = "-0.12";
          interface.max = "0.14";
        }
      }
      auto system = initialized(hardware_info);
      activate(*system, false);
      arm(*system);
      auto interfaces = system->export_command_interfaces();
      for (auto &interface : interfaces) interface.set_value(0.0);
      interfaces[index].set_value(value);
      commands_.clear();
      EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
                hardware_interface::return_type::ERROR);
      spin_until_command(1);
      ASSERT_FALSE(commands_.empty());
      for (const auto &command : commands_) EXPECT_TRUE(command.targets.empty());
      publish_motion();
      publish_control(1, true);
      EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
                hardware_interface::return_type::ERROR);
    }
  }
}

TEST_F(MicroRosSystemTest, SoftStopComplianceAllowsRecoveryButRejectsOutwardOrLargeOvershoot) {
  constexpr double lower = -0.12, upper = 0.14;
  auto hardware_info = info();
  for (auto &joint : hardware_info.joints) {
    for (auto &interface : joint.command_interfaces) {
      interface.min = "-0.12";
      interface.max = "0.14";
    }
  }
  auto system = initialized(hardware_info);
  activate(*system, false);
  arm(*system);
  auto interfaces = system->export_command_interfaces();
  ASSERT_EQ(interfaces.size(), 4U);

  const auto model = robot_transmission::Model::load((root_ / "driver.yaml").string());
  const auto publish_pitch = [&](double pitch_pos) {
    const auto act = model.joint_to_actuator({
      {"pitch", robot_transmission::Axis(pitch_pos, 0.0, 0.0)},
      {"yaw", robot_transmission::Axis(0.0, 0.0, 0.0)}});
    auto mmsg = motion_message();
    for (auto &st : mmsg.states) {
      const auto &a = act.at(st.motor_id == 8 ? "a" : "b");
      st.position = static_cast<float>(a.position);
    }
    motion_pub_->publish(mmsg);
    publish_control(1, true);
    ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
              hardware_interface::return_type::OK);
  };
  const auto write_pitch = [&](double pitch_cmd) {
    interfaces[0].set_value(pitch_cmd);
    interfaces[1].set_value(0.0);
    interfaces[2].set_value(0.0);
    interfaces[3].set_value(0.0);
    return system->write(rclcpp::Time(0), rclcpp::Duration(10ms));
  };
  const auto reactivate = [&]() {
    ASSERT_EQ(system->on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    activate(*system, true);
    arm(*system);
    interfaces = system->export_command_interfaces();
  };

  // Case 0: tiny Hermite deceleration bulge (measured = upper + 0.0001, command upper + 0.0005 -> OK, then upper -> OK)
  publish_pitch(upper + 0.0001);
  EXPECT_EQ(write_pitch(upper + 0.0005), hardware_interface::return_type::OK);
  publish_pitch(upper);
  EXPECT_EQ(write_pitch(upper), hardware_interface::return_type::OK);

  // Case 1: measured = upper + 0.005, command intermediate recovery upper + 0.003 (above_max == true) -> OK
  reactivate();
  publish_pitch(upper + 0.005);
  ASSERT_GT(system->export_state_interfaces()[0].get_value(), upper);
  EXPECT_EQ(write_pitch(upper + 0.003), hardware_interface::return_type::OK);

  // Case 2: next tick measured moves inward ahead of setpoint (upper - 0.001), command upper + 0.002 -> OK
  publish_pitch(upper - 0.001);
  ASSERT_LT(system->export_state_interfaces()[0].get_value(), upper);
  EXPECT_EQ(write_pitch(upper + 0.002), hardware_interface::return_type::OK);

  // Case 3: outward command exceeding ceil (measured = upper + 0.005 -> ceil = upper + 0.007, command upper + 0.008) -> ERROR
  EXPECT_EQ(write_pitch(upper + 0.008), hardware_interface::return_type::ERROR);

  // Case 4: post-recovery re-exit when measured = upper - 0.005, command upper + 0.001 -> ERROR
  reactivate();
  publish_pitch(upper + 0.005);
  EXPECT_EQ(write_pitch(upper + 0.003), hardware_interface::return_type::OK);
  publish_pitch(upper - 0.005);
  EXPECT_EQ(write_pitch(upper), hardware_interface::return_type::OK);
  EXPECT_EQ(write_pitch(upper + 0.001), hardware_interface::return_type::ERROR);

  // Case 5a: symmetric lower-limit (lower - 0.005) inward recovery -> OK, outward > ceil/floor -> ERROR
  reactivate();
  publish_pitch(lower - 0.005);
  ASSERT_LT(system->export_state_interfaces()[0].get_value(), lower);
  EXPECT_EQ(write_pitch(lower - 0.003), hardware_interface::return_type::OK);
  publish_pitch(lower + 0.001);
  EXPECT_EQ(write_pitch(lower - 0.002), hardware_interface::return_type::OK);
  EXPECT_EQ(write_pitch(lower - 0.008), hardware_interface::return_type::ERROR);

  // Case 5b: overshoot > 0.02 (upper + 0.03) -> ERROR
  reactivate();
  publish_pitch(upper + 0.03);
  EXPECT_EQ(write_pitch(upper + 0.03), hardware_interface::return_type::ERROR);

  // Case 6: after partial recovery (upper + 0.002), JTC abort holds at measured (upper + 0.005) -> OK, outward > ceil -> ERROR
  reactivate();
  publish_pitch(upper + 0.005);
  EXPECT_EQ(write_pitch(upper + 0.002), hardware_interface::return_type::OK);
  EXPECT_EQ(write_pitch(system->export_state_interfaces()[0].get_value()),
            hardware_interface::return_type::OK);
  EXPECT_EQ(write_pitch(upper + 0.008), hardware_interface::return_type::ERROR);
}

TEST_F(MicroRosSystemTest, ArmRevocationLatchesUntilExplicitReactivation) {
  auto system = initialized(info());
  activate(*system, false);
  arm(*system);
  publish_control(1, false);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
  publish_motion();
  publish_control(1, true);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
  EXPECT_EQ(system->on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  activate(*system, true);
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
}

TEST_F(MicroRosSystemTest, SessionChangeInvalidatesMotionFromPreviousSession) {
  auto system = initialized(info());
  activate(*system, false);
  arm(*system);
  publish_control(2, true);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
  publish_motion();
  publish_control(2, true);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
}

TEST_F(MicroRosSystemTest, SessionChangeWhileActiveButUnarmedLatchesUntilReactivation) {
  auto system = initialized(info());
  activate(*system, false);
  for (int cycle = 0; cycle < 5; ++cycle) {
    publish_motion();
    publish_control(1, false);
    std::this_thread::sleep_for(10ms);
    ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
              hardware_interface::return_type::OK);
  }

  std::atomic<bool> stop{false};
  std::thread feedback([&] {
    while (!stop.load()) {
      publish_motion();
      publish_control(2, false);
      std::this_thread::sleep_for(2ms);
    }
  });
  for (int cycle = 0; cycle < 12; ++cycle) {
    std::this_thread::sleep_for(5ms);
    EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
              hardware_interface::return_type::ERROR);
  }
  stop.store(true);
  feedback.join();
  EXPECT_EQ(system->on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  activate(*system, true);
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
}

TEST_F(MicroRosSystemTest, ExpiredMeasuredMotionLatchesAndDoesNotRecoverOnFreshInput) {
  auto system = initialized(info());
  ASSERT_EQ(run_activation(*system, true, 280), CallbackReturn::SUCCESS);
  start_writer(*system);
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  std::this_thread::sleep_for(30ms);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
  publish_motion();
  publish_control(1, true);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
}

TEST_F(MicroRosSystemTest, TenHzControlStreamPermitsFreshMotionAndCommands) {
  auto system = initialized(info());
  std::atomic<bool> stop{false};
  std::thread feedback([&] {
    while (!stop.load()) {
      publish_motion();
      publish_control(1, true, std::numeric_limits<uint32_t>::max());
      std::this_thread::sleep_for(2ms);
    }
  });
  ASSERT_EQ(system->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  stop.store(true);
  feedback.join();
  start_writer(*system);
  for (int cycle = 0; cycle < 12; ++cycle) {
    std::this_thread::sleep_for(10ms);
    publish_motion();
    EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
              hardware_interface::return_type::OK);
  }
  auto command_interfaces = system->export_command_interfaces();
  command_interfaces[0].set_value(0.1);
  command_interfaces[2].set_value(0.2);
  const auto before_write = commands_.size();
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(before_write + 1);
  ASSERT_EQ(commands_.size(), before_write + 1);
  EXPECT_EQ(commands_.back().targets.size(), 2U);
}

TEST_F(MicroRosSystemTest, DeactivatePublishesEmptySnapshotAndStops) {
  auto system = initialized(info());
  activate(*system, false);
  const auto before_deactivate = commands_.size();
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  EXPECT_EQ(system->on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  spin_until_command(before_deactivate + 1);
  ASSERT_EQ(commands_.size(), before_deactivate + 1);
  EXPECT_EQ(commands_.back().targets.size(), 0U);
  const auto count = commands_.size();
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::ERROR);
  std::this_thread::sleep_for(20ms);
  rclcpp::spin_some(peer_);
  EXPECT_EQ(commands_.size(), count);
}

TEST_F(MicroRosSystemTest, OptionalEffortInterfacesValidateBoundsAndGroupClaims) {
  auto system = initialized(effort_info());
  EXPECT_EQ(system->export_command_interfaces().size(), 6U);
  EXPECT_EQ(system->prepare_command_mode_switch({"pitch/effort"}, {}),
            hardware_interface::return_type::ERROR);
  auto pve = all_command_interfaces();
  const auto effort = effort_interfaces();
  pve.insert(pve.end(), effort.begin(), effort.end());
  EXPECT_EQ(system->prepare_command_mode_switch(pve, {}), hardware_interface::return_type::OK);
  for (const auto &bound : {"nan", "3"}) {
    auto invalid = effort_info();
    invalid.joints[0].command_interfaces.back().min = bound;
    motor_hardware_interface::MicroRosSystem rejected;
    EXPECT_EQ(rejected.on_init(invalid), CallbackReturn::ERROR);
  }
}

TEST_F(MicroRosSystemTest, MapsEffortAndClearsItAcrossControllerSwitches) {
  auto system = initialized(effort_info());
  activate(*system);
  arm(*system);
  auto interfaces = system->export_command_interfaces();
  interfaces[0].set_value(0.1);
  interfaces[1].set_value(0.2);
  interfaces[3].set_value(0.3);
  ASSERT_EQ(system->perform_command_mode_switch(effort_interfaces(), {}),
            hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(interfaces[0].get_value(), 0.1);
  EXPECT_DOUBLE_EQ(interfaces[1].get_value(), 0.2);
  interfaces[2].set_value(0.8);
  interfaces[5].set_value(-0.6);
  ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(1);
  ASSERT_EQ(commands_.size(), 1U);
  ASSERT_EQ(commands_.back().targets.size(), 2U);
  const auto model = robot_transmission::Model::load((root_ / "driver.yaml").string());
  const auto expected = model.joint_to_actuator({
    {"pitch", robot_transmission::Axis(0.1, 0.2, 0.8)},
    {"yaw", robot_transmission::Axis(0.3, 0.0, -0.6)}});
  for (const auto &target : commands_.back().targets) {
    const auto &axis = expected.at(target.motor_id == 8 ? "a" : "b");
    EXPECT_NEAR(target.position, axis.position, 1e-6);
    EXPECT_NEAR(target.velocity, axis.velocity, 1e-6);
    EXPECT_NEAR(target.effort, axis.effort, 1e-6);
  }
  ASSERT_EQ(system->perform_command_mode_switch({}, effort_interfaces()),
            hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(interfaces[2].get_value(), 0.0);
  EXPECT_DOUBLE_EQ(interfaces[5].get_value(), 0.0);
  interfaces[2].set_value(1.0);  // 已释放的接口即使残留写入也不得参与输出。
  ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(2);
  ASSERT_EQ(commands_.size(), 2U);
  for (const auto &target : commands_.back().targets) {
    EXPECT_FLOAT_EQ(target.effort, 0.0f);
  }
  ASSERT_EQ(system->perform_command_mode_switch(effort_interfaces(), {}),
            hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(interfaces[2].get_value(), 0.0);
  ASSERT_EQ(system->perform_command_mode_switch({}, effort_interfaces()),
            hardware_interface::return_type::OK);
  stop_writer(*system);
  interfaces[2].set_value(1.0);
  ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(3);
  ASSERT_EQ(commands_.size(), 3U);
  EXPECT_TRUE(commands_.back().targets.empty());
  start_writer(*system);
  EXPECT_DOUBLE_EQ(interfaces[2].get_value(), 0.0);
}

TEST_F(MicroRosSystemTest, NonlinearEffortUsesMeasuredRatherThanTargetPose) {
  std::filesystem::copy_file(std::filesystem::path(__FILE__).parent_path()/"fixtures/spatial_transmissions.yaml",
    root_/"transmissions.yaml",std::filesystem::copy_options::overwrite_existing);
  auto hardware=effort_info();
  for(auto &joint:hardware.joints) { joint.command_interfaces.back().min="-5"; joint.command_interfaces.back().max="5"; }
  auto system=initialized(hardware);
  activate(*system); arm(*system);
  ASSERT_EQ(system->perform_command_mode_switch(effort_interfaces(), {}),hardware_interface::return_type::OK);
  auto interfaces=system->export_command_interfaces();
  interfaces[0].set_value(.08); interfaces[1].set_value(.1); interfaces[2].set_value(4);
  interfaces[3].set_value(.17); interfaces[4].set_value(.2); interfaces[5].set_value(2);
  auto model=robot_transmission::Model::load((root_/"driver.yaml").string());
  auto measured=model.actuator_to_joint({{"a",robot_transmission::Axis(double(.2f))},{"b",robot_transmission::Axis(double(-.2f))}});
  auto torque=model.joint_effort_to_actuator({{"yaw",2},{"pitch",4}},
    {{"yaw",measured.at("yaw").position},{"pitch",measured.at("pitch").position}});
  auto target=model.joint_to_actuator({{"yaw",robot_transmission::Axis(.17,.2,2)},{"pitch",robot_transmission::Axis(.08,.1,4)}});
  ASSERT_GT(std::abs(torque.at("b")-target.at("b").effort),.01);
  ASSERT_EQ(system->write(rclcpp::Time(0),rclcpp::Duration(10ms)),hardware_interface::return_type::OK);
  spin_until_command(1);
  ASSERT_EQ(commands_.size(),1U); ASSERT_EQ(commands_.back().targets.size(),2U);
  for(const auto &v:commands_.back().targets) {
    const auto name=v.motor_id==8?"a":"b";
    EXPECT_NEAR(v.position,target.at(name).position,1e-6);
    EXPECT_NEAR(v.velocity,target.at(name).velocity,1e-6);
    EXPECT_NEAR(v.effort,torque.at(name),1e-6);
  }
  // 新目标几何不可达必须清空整快照并锁存，不能发布半组。
  interfaces[0].set_value(1.5);
  EXPECT_EQ(system->write(rclcpp::Time(0),rclcpp::Duration(10ms)),hardware_interface::return_type::ERROR);
  ASSERT_TRUE(spin_until_target_count(0));
  interfaces[0].set_value(0);
  EXPECT_EQ(system->write(rclcpp::Time(0),rclcpp::Duration(10ms)),hardware_interface::return_type::ERROR);
}

TEST_F(MicroRosSystemTest, NonlinearMotionExpiryBetweenFreshReadAndWriteRejectsResidualPose) {
  std::filesystem::copy_file(std::filesystem::path(__FILE__).parent_path()/"fixtures/spatial_transmissions.yaml",
    root_/"transmissions.yaml",std::filesystem::copy_options::overwrite_existing);
  auto system=initialized(effort_info()); activate(*system); arm(*system);
  ASSERT_EQ(system->perform_command_mode_switch(effort_interfaces(),{}),hardware_interface::return_type::OK);
  auto interfaces=system->export_command_interfaces();
  interfaces[2].set_value(.8); interfaces[5].set_value(-.6);
  publish_motion(220); publish_control(1,true);
  ASSERT_EQ(system->read(rclcpp::Time(0),rclcpp::Duration(10ms)),hardware_interface::return_type::OK);
  ASSERT_EQ(system->write(rclcpp::Time(0),rclcpp::Duration(10ms)),hardware_interface::return_type::OK);
  ASSERT_TRUE(spin_until_target_count(2));
  commands_.clear();
  // 运动反馈 300 ms 到期（初始 age=220 ms），控制授权 300 ms 仍新鲜；刻意不再调用 read。
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(system->write(rclcpp::Time(0),rclcpp::Duration(10ms)),hardware_interface::return_type::ERROR);
  ASSERT_TRUE(spin_until_target_count(0));
  for(const auto &command:commands_) EXPECT_TRUE(command.targets.empty());
  EXPECT_EQ(system->write(rclcpp::Time(0),rclcpp::Duration(10ms)),hardware_interface::return_type::ERROR);
}

TEST_F(MicroRosSystemTest, NonlinearMissingOrStaleFeedbackStopsWholeSnapshot) {
  std::filesystem::copy_file(std::filesystem::path(__FILE__).parent_path()/"fixtures/spatial_transmissions.yaml",
    root_/"transmissions.yaml",std::filesystem::copy_options::overwrite_existing);
  for(bool missing:{false,true}) {
    auto system=initialized(effort_info()); activate(*system); arm(*system);
    auto motion=motion_message(missing?0:700);
    if(missing) motion.states.pop_back();
    motion_pub_->publish(motion);
    std::this_thread::sleep_for(10ms);
    EXPECT_EQ(system->read(rclcpp::Time(0),rclcpp::Duration(10ms)),hardware_interface::return_type::ERROR);
    EXPECT_EQ(system->write(rclcpp::Time(0),rclcpp::Duration(10ms)),hardware_interface::return_type::ERROR);
    ASSERT_TRUE(spin_until_target_count(0));
    system->on_deactivate(rclcpp_lifecycle::State()); commands_.clear();
  }
}

TEST_F(MicroRosSystemTest, EffortOnlyDrivesWithMeasuredPoseAndManualSwitchDropsOldTorque) {
  auto system = initialized(effort_info());
  activate(*system, true);
  ASSERT_EQ(system->perform_command_mode_switch(effort_interfaces(), {}),
            hardware_interface::return_type::OK);
  auto interfaces = system->export_command_interfaces();
  interfaces[2].set_value(0.8);
  interfaces[5].set_value(-0.6);
  ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(1);
  ASSERT_EQ(commands_.size(), 1U);
  ASSERT_EQ(commands_.back().targets.size(), 2U);
  const auto model = robot_transmission::Model::load((root_ / "driver.yaml").string());
  const auto measured = model.actuator_to_joint({
    {"a", robot_transmission::Axis(double(0.2f))},
    {"b", robot_transmission::Axis(double(-0.2f))}});
  const auto expected = model.joint_to_actuator({
    {"pitch", robot_transmission::Axis(measured.at("pitch").position, 0.0, 0.8)},
    {"yaw", robot_transmission::Axis(measured.at("yaw").position, 0.0, -0.6)}});
  for (const auto &target : commands_.back().targets) {
    const auto &axis = expected.at(target.motor_id == 8 ? "a" : "b");
    EXPECT_NEAR(target.position, axis.position, 1e-6);
    EXPECT_NEAR(target.velocity, 0.0, 1e-6);
    EXPECT_NEAR(target.effort, axis.effort, 1e-6);
  }
  // Effort-only mode tracks measured pose even if a joint rests slightly outside host position limits.
  {
    auto motion = motion_message();
    motion.states[0].position = 2.5f;
    motion.states[1].position = -2.5f;
    motion_pub_->publish(motion);
  }
  publish_control(1, true);
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(2);
  ASSERT_EQ(commands_.back().targets.size(), 2U);

  ASSERT_EQ(system->perform_command_mode_switch({}, effort_interfaces()),
            hardware_interface::return_type::OK);
  ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  ASSERT_TRUE(spin_until_target_count(0));

  publish_motion();
  publish_control(1, true);
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  start_writer(*system);
  ASSERT_EQ(system->perform_command_mode_switch(effort_interfaces(), {}),
            hardware_interface::return_type::OK);
  interfaces[2].set_value(1.0);
  auto pve = all_command_interfaces();
  const auto effort = effort_interfaces();
  pve.insert(pve.end(), effort.begin(), effort.end());
  ASSERT_EQ(system->perform_command_mode_switch(pve, pve), hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(interfaces[2].get_value(), 0.0);
  ASSERT_EQ(system->perform_command_mode_switch({}, pve), hardware_interface::return_type::OK);
  ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  ASSERT_TRUE(spin_until_target_count(0));
}

TEST_F(MicroRosSystemTest, InvalidEffortStopsWholeSnapshotAndLatches) {
  for (const double invalid : {2.1, -2.1, std::numeric_limits<double>::quiet_NaN(),
                               std::numeric_limits<double>::infinity()}) {
    auto system = initialized(effort_info());
    activate(*system);
    arm(*system);
    ASSERT_EQ(system->perform_command_mode_switch(effort_interfaces(), {}),
              hardware_interface::return_type::OK);
    auto interfaces = system->export_command_interfaces();
    interfaces[2].set_value(invalid);
    EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
              hardware_interface::return_type::ERROR);
    ASSERT_TRUE(spin_until_target_count(0));
    EXPECT_DOUBLE_EQ(interfaces[2].get_value(), 0.0);
    interfaces[2].set_value(0.0);
    EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
              hardware_interface::return_type::ERROR);
    system->on_deactivate(rclcpp_lifecycle::State());
  }
}

TEST_F(MicroRosSystemTest, StopTopicParksClaimedControllersUntilFullRestartAndNewAuthorization) {
  auto system = initialized(effort_info());
  activate(*system);
  arm(*system);
  ASSERT_EQ(system->perform_command_mode_switch(effort_interfaces(), {}),
            hardware_interface::return_type::OK);
  auto interfaces = system->export_command_interfaces();
  interfaces[0].set_value(0.8);
  interfaces[2].set_value(1.0);
  expect_snapshot(*system, 2);

  stop_via_topic(*system);
  EXPECT_DOUBLE_EQ(interfaces[2].get_value(), 0.0);
  for (auto &interface : interfaces) { interface.set_value(0.5); }
  publish_motion();
  publish_control(1, true);
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  expect_snapshot(*system, 0);

  publish_motion();
  publish_control(1, false);
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  expect_snapshot(*system, 0);
  stop_writer(*system);
  ASSERT_EQ(system->perform_command_mode_switch({}, effort_interfaces()),
            hardware_interface::return_type::OK);
  expect_snapshot(*system, 0);

  publish_motion();
  publish_control(1, true);
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  expect_snapshot(*system, 0);
  publish_motion();
  publish_control(1, false);
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  start_writer(*system);
  expect_snapshot(*system, 0);

  publish_motion();
  publish_control(1, true);
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  expect_snapshot(*system, 2);
  const auto states = system->export_state_interfaces();
  EXPECT_DOUBLE_EQ(interfaces[0].get_value(), states[0].get_value());
  EXPECT_DOUBLE_EQ(interfaces[3].get_value(), states[3].get_value());
  EXPECT_DOUBLE_EQ(interfaces[1].get_value(), 0.0);
  EXPECT_DOUBLE_EQ(interfaces[2].get_value(), 0.0);
}

TEST_F(MicroRosSystemTest, StopTopicAllowsIdleFeedbackRecoveryAndPreservesSessionFaultLatch) {
  for (const bool changed_session : {false, true}) {
    auto system = initialized(info());
    activate(*system);
    arm(*system);
    expect_snapshot(*system, 2);
    stop_via_topic(*system);
    publish_motion(changed_session ? 0 : 1000);
    publish_control(changed_session ? 2 : 1, true);
    ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
              changed_session ? hardware_interface::return_type::ERROR :
                hardware_interface::return_type::OK);
    for (const auto &state : system->export_state_interfaces()) {
      EXPECT_TRUE(std::isnan(state.get_value()));
    }
    stop_writer(*system);
    publish_motion();
    publish_control(1, true);
    std::this_thread::sleep_for(10ms);
    EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
              changed_session ? hardware_interface::return_type::ERROR :
                hardware_interface::return_type::OK);
    EXPECT_EQ(system->perform_command_mode_switch(all_command_interfaces(), {}),
              changed_session ? hardware_interface::return_type::ERROR :
                hardware_interface::return_type::OK);
    system->on_deactivate(rclcpp_lifecycle::State());
  }
}

TEST_F(MicroRosSystemTest, TransientSoftStopWhileActiveDoesNotLatchError) {
  auto system = initialized(effort_info());
  activate(*system);
  arm(*system);
  ASSERT_EQ(system->perform_command_mode_switch(effort_interfaces(), {}),
            hardware_interface::return_type::OK);
  publish_motion();
  publish_control(1, true, 1,
                  firmware_msgs::msg::MotorState::CONTROL_LIFECYCLE_ACTIVE,
                  firmware_msgs::msg::MotorState::EXECUTION_SOFT_STOP);
  std::this_thread::sleep_for(10ms);
  EXPECT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  EXPECT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  system->on_deactivate(rclcpp_lifecycle::State());
}

TEST_F(MicroRosSystemTest, EffortOnlyHoldsCoupledGroupPositionWhileDisabledTracksMeasured) {
  auto system = initialized(effort_info());
  activate(*system, true);
  ASSERT_EQ(system->perform_command_mode_switch(effort_interfaces(), {}),
            hardware_interface::return_type::OK);
  auto interfaces = system->export_command_interfaces();
  interfaces[2].set_value(0.2);
  interfaces[5].set_value(-0.1);
  ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(1);
  const auto latched_targets = commands_.back().targets;
  ASSERT_EQ(latched_targets.size(), 2U);

  // Coupled group stays enabled: measured drift must not overwrite latched position targets.
  {
    auto motion = motion_message();
    motion.states[0].position = 0.6f;
    motion.states[1].position = -0.6f;
    motion_pub_->publish(motion);
  }
  publish_control(1, true);
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(2);
  for (std::size_t i = 0; i < 2; ++i) {
    EXPECT_FLOAT_EQ(commands_.back().targets[i].position, latched_targets[i].position);
  }

  // If motor 8 is disabled (policy_enabled=false), coupled hold tracks measured pose so re-enabling won't jump.
  {
    firmware_msgs::msg::MotorSystemState control;
    control.header.stamp = ns_to_stamp(stamp());
    control.schema_version = firmware_msgs::msg::MotorSystemState::SCHEMA_VERSION;
    control.session_id = 1;
    control.sequence = ++control_seq_;
    control.clock_valid = true;
    for (const uint16_t id : {8, 9}) {
      firmware_msgs::msg::MotorState s;
      s.motor_id = id;
      s.online = true;
      s.policy_enabled = (id == 9);
      s.control_lifecycle = id == 9
        ? firmware_msgs::msg::MotorState::CONTROL_LIFECYCLE_ACTIVE
        : firmware_msgs::msg::MotorState::CONTROL_LIFECYCLE_INACTIVE;
      s.execution_state = firmware_msgs::msg::MotorState::EXECUTION_IDLE;
      control.motors.push_back(s);
    }
    control_pub_->publish(control);
  }
  {
    auto motion = motion_message();
    motion.states[0].position = 0.5f;
    motion.states[1].position = -0.5f;
    motion_pub_->publish(motion);
  }
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(3);
  ASSERT_EQ(commands_.back().targets.size(), 1U);
  EXPECT_FLOAT_EQ(commands_.back().targets[0].position, -0.5f);

  // Re-enabling both motors latches the updated 0.5 / -0.5 pose without jumping back to 0.2 / -0.2.
  publish_control(1, true);
  {
    auto motion = motion_message();
    motion.states[0].position = 0.55f;
    motion.states[1].position = -0.55f;
    motion_pub_->publish(motion);
  }
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(4);
  ASSERT_EQ(commands_.back().targets.size(), 2U);
  EXPECT_FLOAT_EQ(commands_.back().targets[0].position, 0.5f);
  EXPECT_FLOAT_EQ(commands_.back().targets[1].position, -0.5f);
  system->on_deactivate(rclcpp_lifecycle::State());
}

TEST_F(MicroRosSystemTest, EffortOnlyHoldsGravityExcludedDirectMotorWhileEnabled) {
  std::filesystem::remove(root_ / "transmissions.yaml");
  std::ofstream(root_ / "driver.yaml") <<
    "motor_hardware:\n"
    "  gravity_excluded_motor_ids: [8]\n"
    "  motors:\n"
    "    a: {id: 8, joint: yaw}\n"
    "    b: {id: 9, joint: pitch}\n";
  auto system = initialized(effort_info());
  activate(*system, true);
  ASSERT_EQ(system->perform_command_mode_switch(effort_interfaces(), {}),
            hardware_interface::return_type::OK);
  auto interfaces = system->export_command_interfaces();
  interfaces[2].set_value(0.25);
  interfaces[5].set_value(-0.15);
  ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(1);
  const auto latched_targets = commands_.back().targets;
  ASSERT_EQ(latched_targets.size(), 2U);

  // Motor 8 (excluded) holds latched position while motor 9 (compensated) tracks measured drift.
  {
    auto motion = motion_message();
    motion.states[0].position = 0.6f;
    motion.states[1].position = -0.6f;
    motion_pub_->publish(motion);
  }
  publish_control(1, true);
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(2);
  ASSERT_EQ(commands_.back().targets.size(), 2U);
  EXPECT_FLOAT_EQ(commands_.back().targets[0].position, latched_targets[0].position);
  EXPECT_FLOAT_EQ(commands_.back().targets[1].position, -0.6f);

  // When motor 8 is disabled (policy_enabled=false), it tracks measured pose so re-enabling won't jump.
  {
    firmware_msgs::msg::MotorSystemState control;
    control.header.stamp = ns_to_stamp(stamp());
    control.schema_version = firmware_msgs::msg::MotorSystemState::SCHEMA_VERSION;
    control.session_id = 1;
    control.sequence = ++control_seq_;
    control.clock_valid = true;
    for (const uint16_t id : {8, 9}) {
      firmware_msgs::msg::MotorState s;
      s.motor_id = id;
      s.online = true;
      s.policy_enabled = (id == 9);
      s.control_lifecycle = id == 9
        ? firmware_msgs::msg::MotorState::CONTROL_LIFECYCLE_ACTIVE
        : firmware_msgs::msg::MotorState::CONTROL_LIFECYCLE_INACTIVE;
      s.execution_state = firmware_msgs::msg::MotorState::EXECUTION_COMMAND;
      s.motion_enabled = true;
      s.state_age_ms = 0;
      s.policy_generation = 1;
      control.motors.push_back(s);
    }
    control_pub_->publish(control);
  }
  {
    auto motion = motion_message();
    motion.states[0].position = 0.5f;
    motion.states[1].position = -0.5f;
    motion_pub_->publish(motion);
  }
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(3);
  ASSERT_EQ(commands_.back().targets.size(), 1U);
  EXPECT_FLOAT_EQ(commands_.back().targets[0].position, -0.5f);

  publish_control(1, true);
  {
    auto motion = motion_message();
    motion.states[0].position = 0.55f;
    motion.states[1].position = -0.55f;
    motion_pub_->publish(motion);
  }
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  ASSERT_EQ(system->write(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  spin_until_command(4);
  ASSERT_EQ(commands_.back().targets.size(), 2U);
  EXPECT_FLOAT_EQ(commands_.back().targets[0].position, 0.5f);
  EXPECT_FLOAT_EQ(commands_.back().targets[1].position, -0.55f);
  system->on_deactivate(rclcpp_lifecycle::State());
}

TEST_F(MicroRosSystemTest, IdleUnsolvableCoupledGroupPreservesOtherJointsAndGatesWriter) {
  std::filesystem::copy_file(
    std::filesystem::path(__FILE__).parent_path() / "fixtures/spatial_transmissions.yaml",
    root_ / "transmissions.yaml",
    std::filesystem::copy_options::overwrite_existing);
  std::ofstream(root_ / "driver.yaml") <<
    "motor_hardware:\n"
    "  transmissions_file: transmissions.yaml\n"
    "  motors:\n"
    "    a: {id: 8, joint: legacy_a}\n"
    "    b: {id: 9, joint: legacy_b}\n"
    "    c: {id: 1, joint: direct_yaw}\n";
  auto hw_info = info({"pitch", "yaw", "direct_yaw"});
  auto system = initialized(hw_info);
  auto states = system->export_state_interfaces();
  auto state_of = [&](const std::string &name) {
    for (const auto &s : states) {
      if (s.get_name() == name) return s.get_value();
    }
    ADD_FAILURE() << "missing state interface " << name;
    return std::numeric_limits<double>::quiet_NaN();
  };

  auto publish_3 = [&](float b_pos, float c_pos) {
    M msg;
    msg.header.stamp = ns_to_stamp(stamp());
    msg.seq = ++motion_seq_;
    for (const auto &[id, pos] : std::vector<std::pair<uint16_t, float>>{{8, 0.0f}, {9, b_pos}, {1, c_pos}}) {
      firmware_msgs::msg::MotorMotionStateTarget st;
      st.motor_id = id;
      st.position = pos;
      st.velocity = 0.0f;
      st.effort = 0.0f;
      st.state_age_ms = 0U;
      st.target_source = firmware_msgs::msg::MotorMotionStateTarget::TARGET_SOURCE_SNAPSHOT;
      msg.states.push_back(st);
    }
    motion_pub_->publish(msg);
  };

  auto publish_ctrl_3 = [&]() {
    auto ctrl = control_message(1, false);
    auto extra = ctrl.motors.front();
    extra.motor_id = 1;
    ctrl.motors.push_back(extra);
    control_pub_->publish(ctrl);
  };

  std::atomic<bool> stop{false};
  std::thread pub([&] {
    while (!stop.load()) {
      publish_ctrl_3();
      publish_3(-2.5f, 0.4f);
      std::this_thread::sleep_for(5ms);
    }
  });
  const auto act_res = system->on_activate(rclcpp_lifecycle::State());
  stop.store(true);
  pub.join();
  ASSERT_EQ(act_res, CallbackReturn::SUCCESS);

  publish_ctrl_3();
  publish_3(-2.5f, 0.4f);
  std::this_thread::sleep_for(5ms);
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  EXPECT_NEAR(state_of("direct_yaw/position"), 0.4, 1e-5);
  EXPECT_TRUE(std::isnan(state_of("yaw/position")));
  EXPECT_TRUE(std::isnan(state_of("pitch/position")));

  const std::vector<std::string> all_cmd{
    "pitch/position", "pitch/velocity", "yaw/position", "yaw/velocity",
    "direct_yaw/position", "direct_yaw/velocity"};
  EXPECT_EQ(system->perform_command_mode_switch(all_cmd, {}),
            hardware_interface::return_type::ERROR);

  publish_ctrl_3();
  publish_3(0.0f, 0.45f);
  std::this_thread::sleep_for(5ms);
  ASSERT_EQ(system->read(rclcpp::Time(0), rclcpp::Duration(10ms)),
            hardware_interface::return_type::OK);
  EXPECT_NEAR(state_of("direct_yaw/position"), 0.45, 1e-5);
  EXPECT_NEAR(state_of("yaw/position"), 0.0, 1e-5);
  EXPECT_NEAR(state_of("pitch/position"), 0.0, 1e-5);
  EXPECT_EQ(system->perform_command_mode_switch(all_cmd, {}),
            hardware_interface::return_type::OK);
  system->on_deactivate(rclcpp_lifecycle::State());
}

} // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
