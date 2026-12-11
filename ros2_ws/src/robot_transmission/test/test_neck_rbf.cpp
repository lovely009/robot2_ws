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

TEST_F(NeckRbfTest, SupportsDynamicCenterCountAndRejectsShapeMismatch) {
  // 15-pose PlasticNeck calibration model (sigma=25.0)
  std::ofstream(root_ / "transmissions.yaml") <<
    "transmissions:\n"
    "  neck_rbf:\n"
    "    plugin: robot_transmission/NeckRbfTransmission\n"
    "    actuators: [neck_servo_1, neck_servo_2, neck_servo_3, neck_servo_4, neck_servo_5, neck_servo_6, neck_servo_7, neck_servo_8]\n"
    "    joints: [neck_yaw, neck_pitch, neck_roll]\n"
    "    parameters:\n"
    "      sigma: \"25.000000\"\n"
    "      centers: \"0.000000 0.000000 0.000000 25.000000 0.000000 0.000000 -25.000000 0.000000 0.000000 0.000000 33.000000 0.000000 0.000000 -31.000000 0.000000 0.000000 0.000000 31.000000 0.000000 0.000000 -30.000000 -12.500000 -15.500000 -15.000000 -12.500000 -15.500000 15.500000 -12.500000 16.500000 -15.000000 -12.500000 16.500000 15.500000 12.500000 -15.500000 -15.000000 12.500000 -15.500000 15.500000 12.500000 16.500000 -15.000000 12.500000 16.500000 15.500000\"\n"
    "      weights: \"-143.351061 -196.254199 -706.134907 -907.411956 12.484565 -44.094597 174.100080 272.561367 341.412586 -182.900996 -234.119967 -478.623479 -881.627722 185.227632 129.969619 -45.113115 -1008.952391 -1046.324607 199.082745 -280.483866 -64.353330 -515.884752 222.556147 221.140320 29.625072 -146.608116 -401.196217 -730.022945 -403.140304 -175.399299 325.130378 228.769886 -189.698761 -499.823208 -239.406097 -560.680824 -219.592763 136.930913 204.350018 199.693027 -219.518918 -413.003407 -550.640063 -665.603988 -396.242267 104.935786 444.702285 477.004750 -150.117736 -103.742405 -379.634517 -645.660008 -148.503181 63.551716 -40.022061 137.922957 651.119587 628.033533 136.834188 316.567076 -195.901818 48.602446 47.524254 0.636508 627.955008 680.479415 49.854133 501.416335 34.903598 130.027159 -366.947240 -519.633687 207.894446 335.360813 239.952912 713.927417 105.782841 214.407906 -214.206758 -294.944509 533.696540 513.878318 296.180566 404.193091 288.428488 430.441173 -289.350018 -198.301342 -155.686150 161.550350 282.758519 649.516275 427.440034 -222.995464 -156.173024 -190.242873 -217.819417 197.727048 540.894495 523.762343 613.865470 -142.976244 -140.295389 -17.595394 -97.499543 -127.129973 329.174165 447.780253 473.718212 128.503577 71.847083 75.494515 -209.059263 198.757433 436.400045 711.324276 352.738177 -341.277953 -413.185375 -347.392410\"\n"
    "      linear: \"2043.259448 1976.074737 2117.669227 2058.416291 1886.022785 2081.321890 2109.347870 2079.934391 -18.495295 -19.319746 6.812426 5.478092 -3.252388 -4.285000 -0.002087 -0.695175 -0.177554 1.177803 -7.425246 8.046570 -6.352681 4.500546 -19.707739 -19.302886 0.604131 0.050939 6.973536 7.124102 5.429309 5.860457 1.599524 1.914589\"\n"
    "      joint_to_rbf_index: \"2 1 0\"\n"
    "      joint_signs: \"1 1 1\"\n"
    "      rot_min_deg: \"-25.000000 -31.000000 -30.000000\"\n"
    "      rot_max_deg: \"25.000000 33.000000 31.000000\"\n"
    "      rot_margin_deg: \"5.0\"\n"
    "      max_inverse_residual_raw: \"250.0\"\n";

  auto model = rt::Model::load((root_ / "driver.yaml").string());
  const std::vector<std::array<double, 3>> poses{
    {0.0, 0.0, 0.0},
    {25.0, 0.0, 0.0},
    {-25.0, 0.0, 0.0},
    {0.0, 33.0, 0.0},
    {0.0, -31.0, 0.0},
    {0.0, 0.0, 31.0},
    {0.0, 0.0, -30.0},
    {12.5, -15.5, 15.5},
  };
  for (const auto &rot : poses) {
    const rt::AxisMap q_in{
      {"neck_yaw", rt::Axis(rot[2] * kRadPerDeg)},
      {"neck_pitch", rt::Axis(rot[1] * kRadPerDeg)},
      {"neck_roll", rt::Axis(rot[0] * kRadPerDeg)},
    };
    const auto a = model.joint_to_actuator(q_in);
    const auto q_back = model.actuator_to_joint(a);
    EXPECT_NEAR(q_back.at("neck_yaw").position, rot[2] * kRadPerDeg, 1e-6);
    EXPECT_NEAR(q_back.at("neck_pitch").position, rot[1] * kRadPerDeg, 1e-6);
    EXPECT_NEAR(q_back.at("neck_roll").position, rot[0] * kRadPerDeg, 1e-6);
  }

  // Neutral pose (0,0,0) maps exactly to 180 deg (raw 2048 -> actuator 0 rad)
  const auto a_zero = model.joint_to_actuator({
    {"neck_yaw", rt::Axis(0.0)},
    {"neck_pitch", rt::Axis(0.0)},
    {"neck_roll", rt::Axis(0.0)},
  });
  for (std::size_t s = 0; s < 8; ++s) {
    EXPECT_NEAR(a_zero.at("neck_servo_" + std::to_string(s + 1)).position, 0.0, 1e-5);
  }

  // Reject mismatched centers / weights counts
  std::ofstream(root_ / "transmissions.yaml") <<
    "transmissions:\n"
    "  neck_rbf:\n"
    "    plugin: robot_transmission/NeckRbfTransmission\n"
    "    actuators: [neck_servo_1, neck_servo_2, neck_servo_3, neck_servo_4, neck_servo_5, neck_servo_6, neck_servo_7, neck_servo_8]\n"
    "    joints: [neck_yaw, neck_pitch, neck_roll]\n"
    "    parameters:\n"
    "      sigma: \"25.0\"\n"
    "      centers: \"0 0 0 10 0 0\"\n"
    "      weights: \"1 2 3 4 5 6 7 8\"\n"
    "      linear: \"2048 2048 2048 2048 2048 2048 2048 2048 1 0 0 0 0 0 0 0 0 1 0 0 0 0 0 0 0 0 1 0 0 0 0 0\"\n"
    "      joint_to_rbf_index: \"2 1 0\"\n"
    "      joint_signs: \"1 1 1\"\n"
    "      rot_min_deg: \"-25 -31 -30\"\n"
    "      rot_max_deg: \"25 33 31\"\n";
  EXPECT_THROW(rt::Model::load((root_ / "driver.yaml").string()), std::invalid_argument);
}

}  // namespace
