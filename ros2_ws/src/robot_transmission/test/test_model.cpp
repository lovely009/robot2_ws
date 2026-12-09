#include <gtest/gtest.h>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <unistd.h>
#include "robot_transmission/model.hpp"
#include "spatial_fixture.hpp"

namespace rt = robot_transmission;
class ModelTest : public ::testing::Test {
protected:
  std::filesystem::path root;
  void SetUp() override {
    root = std::filesystem::temp_directory_path() / ("transmission_test_" + std::to_string(getpid()));
    std::filesystem::create_directories(root);
    std::ofstream(root / "driver.yaml") << "motor_hardware:\n  motors:\n    a: {id: 8, joint: yaw}\n    b: {id: 9, joint: pitch}\n    c: {id: 1, joint: shoulder}\n";
  }
  void TearDown() override { std::filesystem::remove_all(root); }
  rt::Model model(const std::string &extra = "") {
    std::ofstream(root / "transmissions.yaml") << "transmissions:\n  wrist:\n    plugin: transmission_interface/DifferentialTransmission\n    actuators: [a,b]\n    joints: [yaw,pitch]\n    actuator_reduction: [1,1]\n    joint_reduction: [1,1]\n    joint_offset: [0,0]\n" << extra;
    return rt::Model::load((root / "driver.yaml").string());
  }
};
TEST_F(ModelTest, SameAndOppositeMotionDecodeBothJoints) {
  auto m = model();
  auto same = m.actuator_to_joint({{"a",rt::Axis(0.2)}, {"b",rt::Axis(0.2)}});
  EXPECT_NEAR(same.at("yaw").position,0.2,1e-12);
  EXPECT_NEAR(same.at("pitch").position,0,1e-12);
  auto opposite = m.actuator_to_joint({{"a",rt::Axis(0.2)}, {"b",rt::Axis(-0.2)}});
  EXPECT_NEAR(opposite.at("yaw").position,0,1e-12);
  EXPECT_NEAR(opposite.at("pitch").position,0.2,1e-12);
}
TEST_F(ModelTest, MixedCommandAndPowerArePreserved) {
  auto m = model();
  auto a = m.joint_to_actuator({{"yaw",rt::Axis(0.2,0.3,2)}, {"pitch",rt::Axis(0.1,0.2,4)}});
  EXPECT_NEAR(a.at("a").position,0.3,1e-12);
  EXPECT_NEAR(a.at("b").position,0.1,1e-12);
  EXPECT_NEAR(a.at("a").effort,3,1e-12);
  EXPECT_NEAR(a.at("b").effort,-1,1e-12);
  EXPECT_NEAR(a.at("a").effort*a.at("a").velocity + a.at("b").effort*a.at("b").velocity,1.4,1e-12);
  auto j=m.actuator_to_joint(a);
  EXPECT_NEAR(j.at("pitch").effort,4,1e-12);
  EXPECT_EQ(m.actuator_ids().at("a"),8);
  EXPECT_EQ(m.actuators_for_joint("yaw"),(std::vector<std::string>{"a","b"}));
}
TEST_F(ModelTest, MissingActuatorDoesNotInventEitherJoint) {
  auto m=model();
  auto j=m.actuator_to_joint({{"a",rt::Axis(0.1)}, {"c",rt::Axis(0.4)}});
  ASSERT_EQ(j.size(),1U);
  EXPECT_NEAR(j.at("shoulder").position,0.4,1e-12);
  EXPECT_THROW(m.joint_to_actuator({{"yaw",rt::Axis(0.1)}}),std::invalid_argument);
}
TEST_F(ModelTest, DuplicateOwnershipAndInvalidPluginFailClosed) {
  EXPECT_THROW(model("  other:\n    plugin: transmission_interface/SimpleTransmission\n    actuators: [a]\n    joints: [other]\n"),std::invalid_argument);
  EXPECT_THROW(model("  other:\n    plugin: does_not_exist\n    actuators: [c]\n    joints: [shoulder]\n"),std::exception);
}
TEST_F(ModelTest, DeclaredMissingFileCannotFallBackToDirectMapping) {
  std::ofstream(root/"driver.yaml") << "motor_hardware:\n  transmissions_file: missing.yaml\n  motors:\n    a: {id: 8, joint: yaw}\n";
  EXPECT_THROW(rt::Model::load((root/"driver.yaml").string()),std::exception);
}
TEST_F(ModelTest, LegacyMappingWithoutTransmissionFileIsIdentity) {
  auto m=rt::Model::load((root/"driver.yaml").string());
  auto j=m.actuator_to_joint({{"a",rt::Axis(0.4,0.2,0.3)}});
  EXPECT_DOUBLE_EQ(j.at("yaw").position,0.4);
  EXPECT_DOUBLE_EQ(j.at("yaw").effort,0.3);
}
TEST_F(ModelTest, SignedRatioAndOffsetAreBidirectional) {
  std::ofstream(root/"transmissions.yaml") << "transmissions:\n  ratio:\n    plugin: transmission_interface/SimpleTransmission\n    actuators: [a]\n    joints: [yaw]\n    actuator_reduction: [-2]\n    joint_offset: [0.1]\n";
  auto m=rt::Model::load((root/"driver.yaml").string());
  auto j=m.actuator_to_joint({{"a",rt::Axis(0.4,0.2,0.3)}});
  EXPECT_NEAR(j.at("yaw").position,-0.1,1e-12);
  EXPECT_NEAR(j.at("yaw").effort,-0.6,1e-12);
  auto a=m.joint_to_actuator(j);
  EXPECT_NEAR(a.at("a").position,0.4,1e-12);
}
TEST_F(ModelTest, ZeroRatioAndNonFiniteSampleAreRejected) {
  std::ofstream(root/"transmissions.yaml") << "transmissions:\n  ratio:\n    plugin: transmission_interface/SimpleTransmission\n    actuators: [a]\n    joints: [yaw]\n    actuator_reduction: [0]\n";
  EXPECT_THROW(rt::Model::load((root/"driver.yaml").string()),std::invalid_argument);
  auto m=model();
  EXPECT_THROW(m.actuator_to_joint({{"a",rt::Axis(std::numeric_limits<double>::quiet_NaN())}}),std::invalid_argument);
}

TEST_F(ModelTest, MoreDifferentialGroupsNeedOnlyConfiguration) {
  std::ofstream(root / "driver.yaml") << "motor_hardware:\n  motors:\n    a: {id: 8, joint: yaw}\n    b: {id: 9, joint: pitch}\n    c: {id: 17, joint: yaw_b}\n    d: {id: 18, joint: pitch_b}\n";
  auto m=model("  second:\n    plugin: transmission_interface/DifferentialTransmission\n    actuators: [d,c]\n    joints: [yaw_b,pitch_b]\n    actuator_reduction: [2,4]\n");
  auto j=m.actuator_to_joint({{"a",rt::Axis(.2)}, {"b",rt::Axis(.2)}, {"c",rt::Axis(-1.2)}, {"d",rt::Axis(.6)}});
  EXPECT_NEAR(j.at("yaw").position,.2,1e-12);
  EXPECT_NEAR(j.at("pitch").position,0,1e-12);
  EXPECT_NEAR(j.at("yaw_b").position,0,1e-12);
  EXPECT_NEAR(j.at("pitch_b").position,.3,1e-12);
}

TEST_F(ModelTest, ConfigurationTyposAndRepeatedNamesDoNotSilentlyChangeMechanics) {
  EXPECT_THROW(model("  second:\n    plugin: transmission_interface/SimpleTransmission\n    actuators: [c]\n    joints: [shoulder]\n    joint_offet: [0.2]\n"),std::invalid_argument);
  EXPECT_THROW(model("  wrist:\n    plugin: transmission_interface/SimpleTransmission\n    actuators: [c]\n    joints: [shoulder]\n"),std::invalid_argument);
}

TEST_F(ModelTest, ExplicitRelativeTransmissionPathUsesDriverDirectory) {
  std::ofstream(root/"custom.yaml") << "transmissions:\n  ratio:\n    plugin: transmission_interface/SimpleTransmission\n    actuators: [a]\n    joints: [yaw]\n    joint_reduction: [2]\n";
  auto m=rt::Model::load((root/"driver.yaml").string(),"custom.yaml");
  auto j=m.actuator_to_joint({{"a",rt::Axis(.4)}});
  EXPECT_NEAR(j.at("yaw").position,.2,1e-12);
}
TEST_F(ModelTest, NonlinearEffortNeedsCompleteInputSidePose) {
  auto m=rt::Model::load(write_spatial_driver(root,{1,1}).string());
  EXPECT_TRUE(m.groups().front().position_dependent);
  const std::map<std::string,double> effort{{"Joint_Link1",2},{"Joint_Link2",4}};
  const std::map<std::string,double> pose{{"Joint_Link1",.17},{"Joint_Link2",.08}};
  auto expected=m.joint_to_actuator({{"Joint_Link1",rt::Axis(.17,0,2)},{"Joint_Link2",rt::Axis(.08,0,4)}});
  auto a=m.joint_effort_to_actuator(effort,pose);
  for(const auto &[name,axis]:expected) EXPECT_NEAR(a.at(name),axis.effort,1e-12);
  auto zero=m.joint_effort_to_actuator(effort,{{"Joint_Link1",0},{"Joint_Link2",0}});
  EXPECT_GT(std::abs(a.at("arm_joint2")-zero.at("arm_joint2")),1e-3);
  std::map<std::string,double> actuator_pose;
  for(const auto &[name,axis]:expected) actuator_pose[name]=axis.position;
  auto back=m.actuator_effort_to_joint(a,actuator_pose);
  EXPECT_NEAR(back.at("Joint_Link1"),2,1e-10);
  EXPECT_NEAR(back.at("Joint_Link2"),4,1e-10);
  EXPECT_THROW(m.joint_effort_to_actuator(effort),std::invalid_argument);
  EXPECT_THROW(m.joint_effort_to_actuator({{"Joint_Link1",0},{"Joint_Link2",0}}),std::invalid_argument);
  EXPECT_THROW(m.actuator_effort_to_joint(a),std::invalid_argument);
  EXPECT_THROW(m.joint_effort_to_actuator({{"Joint_Link1",2}},pose),std::invalid_argument);
  EXPECT_THROW(m.actuator_effort_to_joint({{"arm_joint2",0}},actuator_pose),std::invalid_argument);
  EXPECT_THROW(m.joint_effort_to_actuator(effort,{{"Joint_Link1",0}}),std::invalid_argument);
  EXPECT_THROW(m.actuator_effort_to_joint(a,{{"arm_joint2",0}}),std::invalid_argument);
  for (auto invalid: {std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
    EXPECT_THROW(m.joint_effort_to_actuator(effort,{{"Joint_Link1",invalid},{"Joint_Link2",0}}),std::invalid_argument);
    EXPECT_THROW(m.actuator_effort_to_joint(a,{{"arm_joint1",invalid},{"arm_joint2",0}}),std::invalid_argument);
  }
  EXPECT_THROW(m.joint_effort_to_actuator(effort,{{"unknown",0}}),std::invalid_argument);
  EXPECT_THROW(m.actuator_effort_to_joint(a,{{"unknown",0}}),std::invalid_argument);
}
TEST_F(ModelTest, LinearEffortRemainsBackwardCompatible) {
  auto m=model();
  EXPECT_FALSE(m.groups().front().position_dependent);
  auto a=m.joint_effort_to_actuator({{"yaw",2},{"pitch",4}});
  EXPECT_NEAR(a.at("a"),3,1e-12); EXPECT_NEAR(a.at("b"),-1,1e-12);
  EXPECT_EQ(a,m.joint_effort_to_actuator({{"yaw",2},{"pitch",4}},{{"yaw",.2},{"pitch",.1},{"shoulder",.8}}));
  EXPECT_EQ(a.size(),2U);
  auto j=m.actuator_effort_to_joint(a);
  EXPECT_NEAR(j.at("yaw"),2,1e-12); EXPECT_NEAR(j.at("pitch"),4,1e-12);
}
TEST_F(ModelTest, ParallelLinkageRoundTripsOutsideCadBoundsWhileRejectingUnreachable) {
  std::ofstream(root / "driver.yaml") <<
    "motor_hardware:\n"
    "  motors:\n"
    "    motor_16: {id: 16}\n"
    "    motor_15: {id: 15}\n";
  std::ofstream(root / "transmissions.yaml") <<
    "transmissions:\n"
    "  right_shoulder:\n"
    "    plugin: robot_transmission/ParallelLinkageTransmission\n"
    "    actuators: [motor_16, motor_15]\n"
    "    joints: [right_scapula_yaw, right_scapula_roll]\n"
    "    actuator_reduction: [1, 1]\n"
    "    joint_reduction: [1, 1]\n"
    "    joint_offset: [0, 0]\n"
    "    parameters:\n"
    "      direct_first: '1'\n"
    "      joint1_origin: -0.023734028881999505 -0.059000255270200128 1.3143895908260037\n"
    "      joint1_axis: -2.7755575615628909e-16 1.4000000048142169e-08 1\n"
    "      joint2_origin: 0.0090659711280004981 -0.064000254920400124 1.3346895908960037\n"
    "      joint2_axis: 1 1.9999999434361371e-09 0\n"
    "      motor1_bounds: -1.6708 1.09484\n"
    "      motor2_bounds: -0.172701 1.42885\n"
    "      motor2_origin: 8.3970588694054493e-05 -0.094347034973365093 1.2321895223208585\n"
    "      motor2_axis: -0.036840638118567713 0.9993211532750671 -8.1650508861302458e-08\n"
    "      motor2_ball: -0.016711141758002621 -0.09496619883207133 1.2213479093180892\n"
    "      motor2_platform: -0.024234191704674689 -0.097662668081289539 1.3279546561072775\n"
    "      motor2_length: '0.10690587302803434'\n";
  auto m = rt::Model::load((root / "driver.yaml").string());
  auto j = m.actuator_to_joint({
    {"motor_16", rt::Axis(0.7277, 0.1, 0.2)},
    {"motor_15", rt::Axis(-0.3113, -0.2, 0.3)},
  });
  EXPECT_NEAR(j.at("right_scapula_yaw").position, 0.7277, 1e-6);
  EXPECT_NEAR(j.at("right_scapula_roll").position, 0.164626, 1e-4);
  EXPECT_TRUE(std::isfinite(j.at("right_scapula_roll").velocity));
  EXPECT_TRUE(std::isfinite(j.at("right_scapula_roll").effort));
  auto a = m.joint_to_actuator(j);
  EXPECT_NEAR(a.at("motor_16").position, 0.7277, 1e-6);
  EXPECT_NEAR(a.at("motor_16").velocity, 0.1, 1e-6);
  EXPECT_NEAR(a.at("motor_16").effort, 0.2, 1e-6);
  EXPECT_NEAR(a.at("motor_15").position, -0.3113, 1e-6);
  EXPECT_NEAR(a.at("motor_15").velocity, -0.2, 1e-6);
  EXPECT_NEAR(a.at("motor_15").effort, 0.3, 1e-6);
  EXPECT_THROW(m.joint_to_actuator({
    {"right_scapula_yaw", rt::Axis(0.0)},
    {"right_scapula_roll", rt::Axis(1.5)},
  }), std::invalid_argument);
  EXPECT_THROW(m.actuator_to_joint({
    {"motor_16", rt::Axis(0.0)},
    {"motor_15", rt::Axis(2.8)},
  }), std::invalid_argument);
  EXPECT_THROW(m.joint_to_actuator({
    {"right_scapula_yaw", rt::Axis(0.0)},
    {"right_scapula_roll", rt::Axis(1.5)},
  }), std::invalid_argument);
}

TEST_F(ModelTest, RtIndexedApiMatchesAxisMapForLinearAndNonlinearGroups) {
  auto m = rt::Model::load(write_spatial_driver(root, {1, 1}).string());
  ASSERT_EQ(m.actuator_count(), 2U);
  ASSERT_EQ(m.joint_count(), 2U);
  ASSERT_EQ(m.group_count(), 1U);

  const auto &anames = m.actuator_names();
  const auto &jnames = m.joint_names();
  std::vector<rt::Axis> act_in(m.actuator_count()), jnt_out(m.joint_count());
  rt::AxisMap act_map;
  for (std::size_t i = 0; i < anames.size(); ++i) {
    act_in[i] = rt::Axis(0.12 + 0.03 * i, 0.25 - 0.1 * i, 1.5 + 0.5 * i);
    act_map.emplace(anames[i], act_in[i]);
  }
  const auto expected_j = m.actuator_to_joint(act_map);
  const char *err = nullptr;
  ASSERT_TRUE(m.actuator_to_joint_group_rt(0, act_in.data(), act_in.size(), jnt_out.data(), jnt_out.size(), &err))
      << (err ? err : "");
  for (std::size_t i = 0; i < jnames.size(); ++i) {
    EXPECT_NEAR(jnt_out[i].position, expected_j.at(jnames[i]).position, 1e-12);
    EXPECT_NEAR(jnt_out[i].velocity, expected_j.at(jnames[i]).velocity, 1e-12);
    EXPECT_NEAR(jnt_out[i].effort, expected_j.at(jnames[i]).effort, 1e-12);
  }

  std::vector<rt::Axis> jnt_target(m.joint_count()), act_out(m.actuator_count());
  std::vector<double> measured_pos(m.joint_count());
  rt::AxisMap jnt_map;
  std::map<std::string, double> eff_map, pose_map;
  for (std::size_t i = 0; i < jnames.size(); ++i) {
    jnt_target[i] = rt::Axis(0.17 - 0.05 * i, 0.3, 2.0 + 2.0 * i);
    measured_pos[i] = 0.08 + 0.04 * i;
    jnt_map.emplace(jnames[i], jnt_target[i]);
    eff_map.emplace(jnames[i], jnt_target[i].effort);
    pose_map.emplace(jnames[i], measured_pos[i]);
  }
  const auto expected_a = m.joint_to_actuator(jnt_map);
  const auto expected_eff = m.joint_effort_to_actuator(eff_map, pose_map);
  ASSERT_TRUE(m.joint_to_actuator_rt(
      jnt_target.data(), measured_pos.data(), jnt_target.size(),
      act_out.data(), act_out.size(), &err)) << (err ? err : "");
  for (std::size_t i = 0; i < anames.size(); ++i) {
    EXPECT_NEAR(act_out[i].position, expected_a.at(anames[i]).position, 1e-12);
    EXPECT_NEAR(act_out[i].velocity, expected_a.at(anames[i]).velocity, 1e-12);
    EXPECT_NEAR(act_out[i].effort, expected_eff.at(anames[i]), 1e-12);
  }
}
