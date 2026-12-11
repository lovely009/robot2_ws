#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_dynamics/gravity_compensation_controller.hpp"

namespace {
using Controller = robot_dynamics::GravityCompensationController;
using CallbackReturn = controller_interface::CallbackReturn;
using Return = controller_interface::return_type;

class GravityControllerTest : public ::testing::Test {
protected:
  // 配置顺序和硬件接口顺序均故意不等于模型顺序。
  std::vector<std::string> joints_{"elbow", "shoulder"};
  double shoulder_position_{0.4}, elbow_position_{-0.2};
  double shoulder_effort_{7.0}, elbow_effort_{8.0};
  std::vector<hardware_interface::CommandInterface> commands_;
  std::vector<hardware_interface::StateInterface> states_;

  std::unique_ptr<Controller> configured(
    bool enabled = false, double gain = 1.0, std::vector<std::string> joints = {"elbow", "shoulder"},
    const std::string &fixture = "gravity_controller.urdf",
    CallbackReturn expected = CallbackReturn::SUCCESS) {
    auto controller = std::make_unique<Controller>();
    rclcpp::NodeOptions options;
    options.parameter_overrides({
      rclcpp::Parameter("joints", joints),
      rclcpp::Parameter("urdf_file", std::string(TEST_SOURCE_DIR) + "/test/fixtures/" + fixture),
      rclcpp::Parameter("enabled", enabled), rclcpp::Parameter("effort_gain", gain)});
    EXPECT_EQ(controller->init("gravity_controller_test", "", options), Return::OK);
    EXPECT_EQ(controller->on_configure(rclcpp_lifecycle::State()), expected);
    return controller;
  }

  void assign(Controller &controller, bool complete = true) {
    commands_.clear();
    states_.clear();
    commands_.emplace_back("shoulder", "effort", &shoulder_effort_);
    commands_.emplace_back("elbow", "effort", &elbow_effort_);
    states_.emplace_back("shoulder", "position", &shoulder_position_);
    if (complete) {
      states_.emplace_back("elbow", "position", &elbow_position_);
    }
    std::vector<hardware_interface::LoanedCommandInterface> commands;
    std::vector<hardware_interface::LoanedStateInterface> states;
    for (auto &command : commands_) { commands.emplace_back(command); }
    for (auto &state : states_) { states.emplace_back(state); }
    controller.assign_interfaces(std::move(commands), std::move(states));
  }

  Return update(Controller &controller) {
    return controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01));
  }
};

TEST_F(GravityControllerTest, ClaimsOnlyEffortAndMeasuredPositionAndDefaultsToZero) {
  auto controller = configured();
  const auto commands = controller->command_interface_configuration();
  EXPECT_EQ(commands.type, controller_interface::interface_configuration_type::INDIVIDUAL);
  EXPECT_EQ(commands.names, (std::vector<std::string>{"elbow/effort", "shoulder/effort"}));
  EXPECT_EQ(controller->state_interface_configuration().names,
            (std::vector<std::string>{"elbow/position", "shoulder/position"}));
  assign(*controller);
  ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  EXPECT_DOUBLE_EQ(shoulder_effort_, 0.0);
  EXPECT_EQ(update(*controller), Return::OK);
  EXPECT_DOUBLE_EQ(elbow_effort_, 0.0);
}

TEST_F(GravityControllerTest, ComputesMeasuredGravityByNameAndRuntimeGainAndDisableClearOutput) {
  auto controller = configured(true, 0.5);
  assign(*controller);
  ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  ASSERT_EQ(update(*controller), Return::OK);
  const double elbow = -9.81 * 0.5 * 0.25 * std::cos(0.2);
  const double shoulder = -9.81 * (std::cos(0.4) + 0.125 * std::cos(0.2));
  EXPECT_NEAR(shoulder_effort_, 0.5 * shoulder, 1e-12);
  EXPECT_NEAR(elbow_effort_, 0.5 * elbow, 1e-12);
  ASSERT_TRUE(controller->get_node()->set_parameters_atomically(
    {rclcpp::Parameter("effort_gain", 0.25)}).successful);
  ASSERT_EQ(update(*controller), Return::OK);
  EXPECT_NEAR(shoulder_effort_, 0.25 * shoulder, 1e-12);
  ASSERT_TRUE(controller->get_node()->set_parameters_atomically(
    {rclcpp::Parameter("enabled", false)}).successful);
  ASSERT_EQ(update(*controller), Return::OK);
  EXPECT_DOUBLE_EQ(shoulder_effort_, 0.0);
  EXPECT_DOUBLE_EQ(elbow_effort_, 0.0);
  ASSERT_TRUE(controller->get_node()->set_parameters_atomically(
    {rclcpp::Parameter("enabled", true)}).successful);
  ASSERT_EQ(update(*controller), Return::OK);
  ASSERT_EQ(controller->on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  EXPECT_DOUBLE_EQ(shoulder_effort_, 0.0);
  EXPECT_DOUBLE_EQ(elbow_effort_, 0.0);
  EXPECT_EQ(update(*controller), Return::OK);
  EXPECT_DOUBLE_EQ(shoulder_effort_, 0.0);
}

TEST_F(GravityControllerTest, NonfiniteStateClearsAllOutputsAndRequiresReactivation) {
  for (const double value : {std::numeric_limits<double>::quiet_NaN(),
                              std::numeric_limits<double>::infinity()}) {
    auto controller = configured(true);
    assign(*controller);
    ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    ASSERT_EQ(update(*controller), Return::OK);
    shoulder_position_ = value;
    EXPECT_EQ(update(*controller), Return::ERROR);
    EXPECT_DOUBLE_EQ(shoulder_effort_, 0.0);
    EXPECT_DOUBLE_EQ(elbow_effort_, 0.0);
    shoulder_position_ = 0.4;
    EXPECT_EQ(update(*controller), Return::OK);
    EXPECT_DOUBLE_EQ(shoulder_effort_, 0.0);
  }
}

TEST_F(GravityControllerTest, RejectsMissingInterfacesAndZerosCommandsOnFailedActivation) {
  auto controller = configured(true);
  assign(*controller, false);
  EXPECT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::ERROR);
  EXPECT_DOUBLE_EQ(shoulder_effort_, 0.0);
  EXPECT_DOUBLE_EQ(elbow_effort_, 0.0);
}

TEST_F(GravityControllerTest, ValidatesGainAndFreezesConfiguredModelParameters) {
  for (double gain : {-0.1, 2.1, std::numeric_limits<double>::quiet_NaN()}) {
    configured(false, gain, joints_, "gravity_controller.urdf", CallbackReturn::ERROR);
  }
  auto controller = configured();
  for (double gain : {-0.1, 2.1, std::numeric_limits<double>::infinity()}) {
    EXPECT_FALSE(controller->get_node()->set_parameters_atomically(
      {rclcpp::Parameter("enabled", true), rclcpp::Parameter("effort_gain", gain)}).successful);
    EXPECT_FALSE(controller->get_node()->get_parameter("enabled").as_bool());
  }
  for (double bad_override : {-0.5, -1.5, 2.1, std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_FALSE(controller->get_node()->set_parameters_atomically(
      {rclcpp::Parameter("joint_effort_gains.shoulder", bad_override)}).successful);
  }
  EXPECT_FALSE(controller->get_node()->set_parameters_atomically(
    {rclcpp::Parameter("locked_joints", std::vector<std::string>{"unknown"})}).successful);
  EXPECT_FALSE(controller->get_node()->set_parameters_atomically(
    {rclcpp::Parameter("joints", std::vector<std::string>{"elbow"})}).successful);
  EXPECT_FALSE(controller->get_node()->set_parameters_atomically(
    {rclcpp::Parameter("urdf_file", "other.urdf")}).successful);
  configured(false, 1.0, {"elbow", "elbow"}, "gravity_controller.urdf", CallbackReturn::ERROR);
}

TEST_F(GravityControllerTest, SupportsOvercompensationOverridesAndLockedJoints) {
  auto controller = configured(true, 1.5);
  assign(*controller);
  ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  ASSERT_EQ(update(*controller), Return::OK);
  const double elbow = -9.81 * 0.5 * 0.25 * std::cos(0.2);
  const double shoulder = -9.81 * (std::cos(0.4) + 0.125 * std::cos(0.2));
  EXPECT_NEAR(shoulder_effort_, 1.5 * shoulder, 1e-12);
  EXPECT_NEAR(elbow_effort_, 1.5 * elbow, 1e-12);

  // Per-joint override replaces (does not multiply) global effort_gain.
  ASSERT_TRUE(controller->get_node()->set_parameters_atomically(
    {rclcpp::Parameter("joint_effort_gains.elbow", 0.4),
     rclcpp::Parameter("effort_gain", 1.8)}).successful);
  ASSERT_EQ(update(*controller), Return::OK);
  EXPECT_NEAR(shoulder_effort_, 1.8 * shoulder, 1e-12);
  EXPECT_NEAR(elbow_effort_, 0.4 * elbow, 1e-12);

  // Resetting per-joint override to -1.0 restores inheritance from effort_gain.
  ASSERT_TRUE(controller->get_node()->set_parameters_atomically(
    {rclcpp::Parameter("joint_effort_gains.elbow", -1.0)}).successful);
  ASSERT_EQ(update(*controller), Return::OK);
  EXPECT_NEAR(elbow_effort_, 1.8 * elbow, 1e-12);

  // Locking a joint zeros its effort output while still using its measured angle for coupled gravity.
  ASSERT_TRUE(controller->get_node()->set_parameters_atomically(
    {rclcpp::Parameter("locked_joints", std::vector<std::string>{"elbow"})}).successful);
  ASSERT_EQ(update(*controller), Return::OK);
  EXPECT_NEAR(shoulder_effort_, 1.8 * shoulder, 1e-12);
  EXPECT_DOUBLE_EQ(elbow_effort_, 0.0);

  // Disabled still zeros even when overrides are active.
  ASSERT_TRUE(controller->get_node()->set_parameters_atomically(
    {rclcpp::Parameter("enabled", false),
     rclcpp::Parameter("joint_effort_gains.shoulder", 1.2)}).successful);
  ASSERT_EQ(update(*controller), Return::OK);
  EXPECT_DOUBLE_EQ(shoulder_effort_, 0.0);
  EXPECT_DOUBLE_EQ(elbow_effort_, 0.0);
}

TEST_F(GravityControllerTest, DisabledUnsupportedOrIncompleteModelsDoNotBlockOtherControllers) {
  {
    const std::vector<std::string> joints{"elbow", "shoulder", "unknown"};
    auto controller = configured(false, 1.0, joints);
    const auto result = controller->get_node()->set_parameters_atomically(
      {rclcpp::Parameter("enabled", true)});
    EXPECT_FALSE(result.successful);
    EXPECT_FALSE(result.reason.empty());
    configured(true, 1.0, joints, "gravity_controller.urdf", CallbackReturn::ERROR);
  }
  {
    auto controller = std::make_unique<Controller>();
    rclcpp::NodeOptions options;
    options.parameter_overrides({
      rclcpp::Parameter("joints", std::vector<std::string>{"shoulder", "elbow"}),
      rclcpp::Parameter("ignored_joints", std::vector<std::string>{"shoulder", "elbow"}),
      rclcpp::Parameter("urdf_file",
                        std::string(TEST_SOURCE_DIR) + "/test/fixtures/gravity_controller.urdf"),
      rclcpp::Parameter("enabled", false),
      rclcpp::Parameter("effort_gain", 1.0)});
    ASSERT_EQ(controller->init("gravity_controller_all_ignored_test", "", options), Return::OK);
    ASSERT_EQ(controller->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    const auto result = controller->get_node()->set_parameters_atomically(
      {rclcpp::Parameter("enabled", true)});
    EXPECT_FALSE(result.successful);
    EXPECT_FALSE(result.reason.empty());
  }
  auto controller = configured(false, 1.0, {"joint_1", "joint_2", "joint_3", "joint_aux"},
                               "planar_arm.urdf");
  const auto result = controller->get_node()->set_parameters_atomically(
    {rclcpp::Parameter("enabled", true)});
  EXPECT_FALSE(result.successful);
  EXPECT_NE(result.reason.find("joint_aux"), std::string::npos);
}

TEST_F(GravityControllerTest, SupportsSingleArmAndSingleLegSubtreesWithClosedFormTorques) {
  auto assign_subset = [this](Controller &controller, const std::vector<std::string> &names,
                              std::vector<double> &positions, std::vector<double> &efforts) {
    commands_.clear();
    states_.clear();
    efforts.assign(names.size(), 7.0);
    for (std::size_t i = 0; i < names.size(); ++i) {
      commands_.emplace_back(names[i], "effort", &efforts[i]);
      states_.emplace_back(names[i], "position", &positions[i]);
    }
    std::vector<hardware_interface::LoanedCommandInterface> commands;
    std::vector<hardware_interface::LoanedStateInterface> states;
    for (auto &command : commands_) { commands.emplace_back(command); }
    for (auto &state : states_) { states.emplace_back(state); }
    controller.assign_interfaces(std::move(commands), std::move(states));
  };

  // Single left arm (root-attached branch).
  {
    const std::vector<std::string> names{"left_arm_shoulder", "left_arm_elbow"};
    std::vector<double> pos{0.4, -0.2}, eff;
    auto controller = configured(true, 0.5, names, "branched_robot.urdf");
    assign_subset(*controller, names, pos, eff);
    ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    ASSERT_EQ(update(*controller), Return::OK);
    const double elbow = -9.81 * 0.5 * 0.25 * std::cos(0.2);
    const double shoulder = -9.81 * (std::cos(0.4) + 0.125 * std::cos(0.2));
    EXPECT_NEAR(eff[0], 0.5 * shoulder, 1e-12);
    EXPECT_NEAR(eff[1], 0.5 * elbow, 1e-12);
  }

  // Single left leg (unmeasured ancestor waist remains at neutral zero).
  {
    const std::vector<std::string> names{"left_leg_hip", "left_leg_knee"};
    std::vector<double> pos{0.4, -0.2}, eff;
    auto controller = configured(true, 1.0, names, "branched_robot.urdf");
    assign_subset(*controller, names, pos, eff);
    ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    ASSERT_EQ(update(*controller), Return::OK);
    const double knee = -9.81 * 0.5 * 0.25 * std::cos(0.2);
    const double hip = -9.81 * (std::cos(0.4) + 0.125 * std::cos(0.2));
    EXPECT_NEAR(eff[0], hip, 1e-12);
    EXPECT_NEAR(eff[1], knee, 1e-12);
  }

  // Combined partial subset (left arm + left leg) and waist + both legs.
  {
    const std::vector<std::string> arm_leg{
      "left_arm_shoulder", "left_arm_elbow", "left_leg_hip", "left_leg_knee"};
    std::vector<double> pos{0.4, -0.2, 0.4, -0.2}, eff;
    auto controller = configured(true, 1.0, arm_leg, "branched_robot.urdf");
    assign_subset(*controller, arm_leg, pos, eff);
    ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    ASSERT_EQ(update(*controller), Return::OK);
    const double distal = -9.81 * 0.5 * 0.25 * std::cos(0.2);
    const double proximal = -9.81 * (std::cos(0.4) + 0.125 * std::cos(0.2));
    EXPECT_NEAR(eff[0], proximal, 1e-12);
    EXPECT_NEAR(eff[1], distal, 1e-12);
    EXPECT_NEAR(eff[2], proximal, 1e-12);
    EXPECT_NEAR(eff[3], distal, 1e-12);

    configured(true, 1.0,
               {"waist", "left_leg_hip", "left_leg_knee", "right_leg_hip", "right_leg_knee"},
               "branched_robot.urdf");
  }

  // Proximal joint with missing distal joint evaluates missing distal joint at neutral zero.
  {
    const std::vector<std::string> names{"left_arm_shoulder"};
    std::vector<double> pos{0.4}, eff;
    auto controller = configured(true, 1.0, names, "branched_robot.urdf");
    assign_subset(*controller, names, pos, eff);
    ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    ASSERT_EQ(update(*controller), Return::OK);
    const double shoulder_with_zero_elbow = -9.81 * (std::cos(0.4) + 0.125 * std::cos(0.4));
    EXPECT_NEAR(eff[0], shoulder_with_zero_elbow, 1e-12);
  }

  // Partial branches with missing distal/sibling joints: all controlled scalar joints
  // remain eligible and evaluate unmeasured joints at neutral zero.
  {
    const std::vector<std::string> names{"waist", "left_leg_hip", "left_leg_knee"};
    std::vector<double> pos{0.25, 0.4, -0.2}, eff;
    auto controller = configured(true, 1.0, names, "branched_robot.urdf");
    assign_subset(*controller, names, pos, eff);
    ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    ASSERT_EQ(update(*controller), Return::OK);
    // right_leg_* is unmeasured (0.0); left_leg_* is evaluated at waist=0.25.
    const double q_hip_world = 0.25 + 0.4;
    const double q_knee_world = q_hip_world - 0.2;
    const double knee = -9.81 * 0.5 * 0.25 * std::cos(q_knee_world);
    const double hip = -9.81 * (1.0 * 0.5 * std::cos(q_hip_world) +
                                0.5 * (1.0 * std::cos(q_hip_world) + 0.25 * std::cos(q_knee_world)));
    const double waist = -9.81 * 1.925 * std::cos(0.25) + hip;
    EXPECT_NEAR(eff[0], waist, 1e-12);
    EXPECT_NEAR(eff[1], hip, 1e-12);
    EXPECT_NEAR(eff[2], knee, 1e-12);
  }

  {
    const std::vector<std::string> names{
      "left_arm_shoulder", "right_arm_shoulder", "right_arm_elbow"};
    std::vector<double> pos{0.3, 0.4, -0.2}, eff;
    auto controller = configured(true, 1.0, names, "branched_robot.urdf");
    assign_subset(*controller, names, pos, eff);
    ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    ASSERT_EQ(update(*controller), Return::OK);
    const double left_shoulder = -9.81 * (std::cos(0.3) + 0.125 * std::cos(0.3));
    EXPECT_NEAR(eff[0], left_shoulder, 1e-12);
    const double elbow = -9.81 * 0.5 * 0.25 * std::cos(0.2);
    const double shoulder = -9.81 * (std::cos(0.4) + 0.125 * std::cos(0.2));
    EXPECT_NEAR(eff[1], shoulder, 1e-12);
    EXPECT_NEAR(eff[2], elbow, 1e-12);
  }

  // ignored_joints (e.g. HIL auxiliary flange joints) are skipped with 0.0 output.
  {
    const std::vector<std::string> names{"left_arm_shoulder", "left_arm_elbow", "aux_flange"};
    std::vector<double> pos{0.4, -0.2, 0.7}, eff;
    auto controller = std::make_unique<Controller>();
    rclcpp::NodeOptions options;
    options.parameter_overrides({
      rclcpp::Parameter("joints", names),
      rclcpp::Parameter("ignored_joints", std::vector<std::string>{"aux_flange"}),
      rclcpp::Parameter("urdf_file",
                        std::string(TEST_SOURCE_DIR) + "/test/fixtures/branched_robot.urdf"),
      rclcpp::Parameter("enabled", true),
      rclcpp::Parameter("effort_gain", 1.0)});
    ASSERT_EQ(controller->init("gravity_controller_ignored_test", "", options), Return::OK);
    ASSERT_EQ(controller->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    assign_subset(*controller, names, pos, eff);
    ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    ASSERT_EQ(update(*controller), Return::OK);
    const double elbow = -9.81 * 0.5 * 0.25 * std::cos(0.2);
    const double shoulder = -9.81 * (std::cos(0.4) + 0.125 * std::cos(0.2));
    EXPECT_NEAR(eff[0], shoulder, 1e-12);
    EXPECT_NEAR(eff[1], elbow, 1e-12);
    EXPECT_DOUBLE_EQ(eff[2], 0.0);
  }

  // ignored_joints that exist in the URDF (e.g. ancestor torso/shoulder) must still feed live
  // measured angles into Pinocchio so downstream child gravity torques remain accurate, while output stays 0.0.
  {
    const std::vector<std::string> names{"left_arm_shoulder", "left_arm_elbow"};
    std::vector<double> pos{0.5, -0.2}, eff;
    auto controller = std::make_unique<Controller>();
    rclcpp::NodeOptions options;
    options.parameter_overrides({
      rclcpp::Parameter("joints", names),
      rclcpp::Parameter("ignored_joints", std::vector<std::string>{"left_arm_shoulder"}),
      rclcpp::Parameter("urdf_file",
                        std::string(TEST_SOURCE_DIR) + "/test/fixtures/branched_robot.urdf"),
      rclcpp::Parameter("enabled", true),
      rclcpp::Parameter("effort_gain", 1.0)});
    ASSERT_EQ(controller->init("gravity_controller_ignored_ancestor_test", "", options), Return::OK);
    ASSERT_EQ(controller->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    assign_subset(*controller, names, pos, eff);
    ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    ASSERT_EQ(update(*controller), Return::OK);
    const double elbow_with_live_shoulder = -9.81 * 0.5 * 0.25 * std::cos(0.5 - 0.2);
    EXPECT_DOUBLE_EQ(eff[0], 0.0);
    EXPECT_NEAR(eff[1], elbow_with_live_shoulder, 1e-12);
  }

  // assumed_zero_joints allows upstream joints to run gravity compensation with missing distal joints assumed at 0.
  {
    const std::vector<std::string> names{"right_arm_shoulder"};
    std::vector<double> pos{0.4}, eff;
    auto controller = std::make_unique<Controller>();
    rclcpp::NodeOptions options;
    options.parameter_overrides({
      rclcpp::Parameter("joints", names),
      rclcpp::Parameter("assumed_zero_joints", std::vector<std::string>{"right_arm_elbow"}),
      rclcpp::Parameter("urdf_file",
                        std::string(TEST_SOURCE_DIR) + "/test/fixtures/branched_robot.urdf"),
      rclcpp::Parameter("enabled", true),
      rclcpp::Parameter("effort_gain", 1.0)});
    ASSERT_EQ(controller->init("gravity_controller_assumed_zero_test", "", options), Return::OK);
    ASSERT_EQ(controller->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    assign_subset(*controller, names, pos, eff);
    ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    ASSERT_EQ(update(*controller), Return::OK);
    const double shoulder_with_zero_elbow = -9.81 * (std::cos(0.4) + 0.125 * std::cos(0.4));
    EXPECT_NEAR(eff[0], shoulder_with_zero_elbow, 1e-12);
  }
}

TEST_F(GravityControllerTest, AppliesStartupPerJointEffortGainsOnConfigure) {
  auto controller = std::make_unique<Controller>();
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter("joints", joints_),
    rclcpp::Parameter("urdf_file",
                      std::string(TEST_SOURCE_DIR) + "/test/fixtures/gravity_controller.urdf"),
    rclcpp::Parameter("enabled", true),
    rclcpp::Parameter("effort_gain", 1.0),
    rclcpp::Parameter("joint_effort_gains.shoulder", 0.4),
    rclcpp::Parameter("joint_effort_gains.elbow", 0.5)});
  ASSERT_EQ(controller->init("gravity_controller_startup_gains_test", "", options), Return::OK);
  ASSERT_EQ(controller->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  assign(*controller);
  ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  ASSERT_EQ(update(*controller), Return::OK);
  const double elbow = -9.81 * 0.5 * 0.25 * std::cos(0.2);
  const double shoulder = -9.81 * (std::cos(0.4) + 0.125 * std::cos(0.2));
  EXPECT_NEAR(shoulder_effort_, 0.4 * shoulder, 1e-12);
  EXPECT_NEAR(elbow_effort_, 0.5 * elbow, 1e-12);
}

TEST_F(GravityControllerTest, ClampsEffortToUrdfLimitAndRejectsNonfiniteState) {
  auto controller = configured(true, 2.0);
  assign(*controller);
  ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  // At q=(0.4, -0.2), 2.0 * shoulder ≈ -20.47 Nm, clamped to -20.0 Nm from URDF <limit effort="20"/>.
  ASSERT_EQ(update(*controller), Return::OK);
  const double elbow = -9.81 * 0.5 * 0.25 * std::cos(0.2);
  EXPECT_DOUBLE_EQ(shoulder_effort_, -20.0);
  EXPECT_NEAR(elbow_effort_, 2.0 * elbow, 1e-12);

  // Non-finite state rejects update, zeroes all outputs, and deactivates controller.
  elbow_position_ = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(update(*controller), Return::ERROR);
  EXPECT_DOUBLE_EQ(shoulder_effort_, 0.0);
  EXPECT_DOUBLE_EQ(elbow_effort_, 0.0);
}

TEST_F(GravityControllerTest, PluginIsDiscoverable) {
  pluginlib::ClassLoader<controller_interface::ControllerInterface> loader(
    "controller_interface", "controller_interface::ControllerInterface");
  EXPECT_TRUE(loader.isClassAvailable("robot_dynamics/GravityCompensationController"));
  EXPECT_NE(loader.createSharedInstance("robot_dynamics/GravityCompensationController"), nullptr);
}
}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
