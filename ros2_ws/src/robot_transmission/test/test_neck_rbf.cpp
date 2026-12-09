#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <unistd.h>
#include <vector>

#include "robot_transmission/model.hpp"
#include "robot_transmission/neck_rbf.hpp"

namespace rt = robot_transmission;
namespace {

const double kPi = std::acos(-1.0);
const double kRadPerDeg = kPi / 180.0;
const double kRawPerRad = 4096.0 / (2.0 * kPi);

// 与原工程 Neck_Rbf_Task.c 完全一致的 v13 七姿态 RBF 参数。
double ref_evaluate_raw(const std::array<double, 3> &rot, std::size_t servo) {
  constexpr double kSigma = 33.329218622;
  constexpr double kDenom = 2.0 * kSigma * kSigma;
  static const double centers[7][3] = {
    {0.025263, -0.036028, -0.030684},
    {-30.150395, -0.586403, -0.785759},
    {-0.295504, -29.657189, 0.165610},
    {0.590711, 29.879420, -0.152461},
    {29.662087, -0.292579, 0.374622},
    {0.134687, -0.626438, -24.803356},
    {-0.223046, -0.483127, 24.656053},
  };
  static const double weights[7][8] = {
    {276.446263, -16.088706, -53.748551, 572.679152, -512.596661, -157.672465, 902.416347, 563.393432},
    {-30.876576, -150.270548, 283.720906, -154.231891, -67.996508, 7.783135, 197.202330, -51.224964},
    {184.311236, -6.237666, -5.230208, -54.448544, 190.268098, 62.052323, 220.316612, -120.342729},
    {171.799807, -4.531632, -6.276958, -60.631064, 191.215804, 61.968402, 193.816905, -124.286566},
    {-34.062898, -152.221018, 287.774850, -156.825535, -70.196882, 7.456840, 195.463786, -51.598005},
    {-282.815069, 165.421774, -254.658740, -72.141118, 135.166280, 9.225870, -854.134782, -107.595395},
    {-284.802762, 163.927796, -251.581300, -74.401000, 134.139870, 9.185895, -855.081198, -108.345773},
  };
  static const double linear[4][8] = {
    {2003.621931, 2027.067190, 2113.058862, 1868.765199, 2208.619127, 2102.595937, 1903.165794, 1884.708283},
    {-24.586926, -21.189412, 2.063753, 2.679950, -5.517657, -3.507771, 1.958944, 1.150116},
    {1.960801, 2.104810, -8.711389, 12.108096, -4.440439, 3.641053, -20.880246, -19.401570},
    {-1.031311, -0.196074, 20.070075, 22.022192, 3.518406, 2.836670, 1.987834, 0.161940},
  };
  double out = linear[0][servo] + rot[0] * linear[1][servo]
    + rot[1] * linear[2][servo] + rot[2] * linear[3][servo];
  for (std::size_t c = 0; c < 7; ++c) {
    const double d0 = rot[0] - centers[c][0];
    const double d1 = rot[1] - centers[c][1];
    const double d2 = rot[2] - centers[c][2];
    out += std::exp(-(d0 * d0 + d1 * d1 + d2 * d2) / kDenom) * weights[c][servo];
  }
  return out;
}

class NeckRbfTest : public ::testing::Test {
protected:
  std::filesystem::path root_;

  void SetUp() override {
    root_ = std::filesystem::temp_directory_path() /
      ("neck_rbf_test_" + std::to_string(getpid()) + "_" +
       std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(root_);
    std::ofstream(root_ / "driver.yaml") <<
      "motor_hardware:\n"
      "  transmissions_file: transmissions.yaml\n"
      "  motors:\n"
      "    neck_servo_1: {id: 38}\n"
      "    neck_servo_2: {id: 39}\n"
      "    neck_servo_3: {id: 40}\n"
      "    neck_servo_4: {id: 41}\n"
      "    neck_servo_5: {id: 42}\n"
      "    neck_servo_6: {id: 43}\n"
      "    neck_servo_7: {id: 44}\n"
      "    neck_servo_8: {id: 45}\n";
    std::ofstream(root_ / "transmissions.yaml") <<
      "transmissions:\n"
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
  }

  void TearDown() override { std::filesystem::remove_all(root_); }
};

TEST_F(NeckRbfTest, LoadsViaPluginlibAndMatchesReferenceForward) {
  auto model = rt::Model::load((root_ / "driver.yaml").string());
  ASSERT_EQ(model.group_count(), 1U);
  EXPECT_TRUE(model.groups()[0].position_dependent);
  EXPECT_EQ(model.actuator_count(), 8U);
  EXPECT_EQ(model.joint_count(), 3U);

  const std::vector<std::array<double, 3>> test_rots{
    {0.0, 0.0, 0.0},
    {-30.150395, -0.586403, -0.785759},
    {-0.295504, -29.657189, 0.165610},
    {0.590711, 29.879420, -0.152461},
    {29.662087, -0.292579, 0.374622},
    {0.134687, -0.626438, -24.803356},
    {-0.223046, -0.483127, 24.656053},
    {15.0, -12.0, 8.5},
  };
  for (const auto &rot : test_rots) {
    // rot = (tilt=roll, pitch, yaw) -> joints = (yaw=rot[2], pitch=rot[1], roll=rot[0])
    const rt::AxisMap q_in{
      {"neck_yaw", rt::Axis(rot[2] * kRadPerDeg)},
      {"neck_pitch", rt::Axis(rot[1] * kRadPerDeg)},
      {"neck_roll", rt::Axis(rot[0] * kRadPerDeg)},
    };
    const auto a = model.joint_to_actuator(q_in);
    for (std::size_t s = 0; s < 8; ++s) {
      const double actual_raw = 2048.0 + a.at("neck_servo_" + std::to_string(s + 1)).position * kRawPerRad;
      EXPECT_NEAR(actual_raw, ref_evaluate_raw(rot, s), 1e-5);
    }

    const auto q_back = model.actuator_to_joint(a);
    EXPECT_NEAR(q_back.at("neck_yaw").position, rot[2] * kRadPerDeg, 1e-6);
    EXPECT_NEAR(q_back.at("neck_pitch").position, rot[1] * kRadPerDeg, 1e-6);
    EXPECT_NEAR(q_back.at("neck_roll").position, rot[0] * kRadPerDeg, 1e-6);
  }
}

TEST_F(NeckRbfTest, PreservesVelocityEffortAndZeroProbe) {
  auto model = rt::Model::load((root_ / "driver.yaml").string());

  // WorkbenchModel.__init__ calls actuator_to_joint with zero actuator positions
  rt::AxisMap zero_probe;
  for (std::size_t s = 0; s < 8; ++s) {
    zero_probe["neck_servo_" + std::to_string(s + 1)] = rt::Axis(0.0);
  }
  const auto q_zero = model.actuator_to_joint(zero_probe);
  EXPECT_TRUE(std::isfinite(q_zero.at("neck_yaw").position));
  EXPECT_LT(std::abs(q_zero.at("neck_yaw").position), 0.05);

  // Velocity + effort power preservation
  const rt::AxisMap q_cmd{
    {"neck_yaw", rt::Axis(10.0 * kRadPerDeg, 0.4, 0.7)},
    {"neck_pitch", rt::Axis(-8.0 * kRadPerDeg, -0.3, 1.1)},
    {"neck_roll", rt::Axis(5.0 * kRadPerDeg, 0.2, -0.5)},
  };
  const auto a_cmd = model.joint_to_actuator(q_cmd);
  const auto q_rec = model.actuator_to_joint(a_cmd);

  for (const auto &name : {"neck_yaw", "neck_pitch", "neck_roll"}) {
    EXPECT_NEAR(q_rec.at(name).position, q_cmd.at(name).position, 1e-6);
    EXPECT_NEAR(q_rec.at(name).velocity, q_cmd.at(name).velocity, 1e-8);
    EXPECT_NEAR(q_rec.at(name).effort, q_cmd.at(name).effort, 1e-8);
  }

  double p_joint = 0.0;
  double p_act = 0.0;
  for (const auto &[name, axis] : q_cmd) {
    p_joint += axis.velocity * axis.effort;
  }
  for (const auto &[name, axis] : a_cmd) {
    p_act += axis.velocity * axis.effort;
  }
  EXPECT_NEAR(p_joint, p_act, 1e-9);
}

TEST_F(NeckRbfTest, RejectsInconsistentManifoldAndBounds) {
  auto model = rt::Model::load((root_ / "driver.yaml").string());
  rt::AxisMap bogus;
  for (std::size_t s = 0; s < 8; ++s) {
    bogus["neck_servo_" + std::to_string(s + 1)] =
      rt::Axis(((s % 2U == 0U) ? 800.0 : -800.0) / kRawPerRad);
  }
  EXPECT_THROW(model.actuator_to_joint(bogus), std::invalid_argument);
  EXPECT_THROW(
    model.joint_to_actuator({
      {"neck_yaw", rt::Axis(1.2)},
      {"neck_pitch", rt::Axis(0.0)},
      {"neck_roll", rt::Axis(0.0)},
    }),
    std::invalid_argument);
}

}  // namespace
