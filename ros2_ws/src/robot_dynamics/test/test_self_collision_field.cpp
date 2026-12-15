#include <atomic>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <new>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "robot_dynamics/arm_model.hpp"
#include "robot_dynamics/gravity_compensation_controller.hpp"
#include "robot_dynamics/self_collision_field.hpp"

namespace {

// Global operator new hook used only during the explicit RT zero-allocation test.
std::atomic<bool> g_count_allocs{false};
std::atomic<std::size_t> g_alloc_count{0};

}  // namespace

void * operator new(std::size_t size) {
  if (g_count_allocs.load(std::memory_order_relaxed)) {
    g_alloc_count.fetch_add(1U, std::memory_order_relaxed);
  }
  void * ptr = std::malloc(size == 0U ? 1U : size);
  if (!ptr) {
    throw std::bad_alloc();
  }
  return ptr;
}

void operator delete(void * ptr) noexcept {
  std::free(ptr);
}

void operator delete(void * ptr, std::size_t) noexcept {
  std::free(ptr);
}

namespace {

// Minimal 2-sphere URDF: fixed sphere at origin (r=0.05) + prismatic X sphere (r=0.05)
// mounted on a second branch (so parentJoint of sphere2 is not direct child of sphere1's joint).
std::string write_temp_urdf(const std::string & name, const std::string & xml) {
  const auto path = std::filesystem::temp_directory_path() / name;
  std::ofstream out(path);
  out << xml;
  return path.string();
}

// Branch 1: base -> (fixed) -> obstacle_link (sphere r=0.05 at x=0)
// Branch 2: base -> j1 (prismatic X) -> slider_link -> j2 (prismatic Y) -> probe_link (sphere r=0.05 at x=0.15)
// At q=(0,0): centers are 0.15m apart -> surface distance = 0.15 - 0.10 = 0.05m (well > 1cm).
// Moving j1 negative brings probe_link toward obstacle_link along -X.
// At q1=-0.045: surface distance = 0.005m (inside 1cm margin). Repulsive force on probe_link MUST be +X (+tau on j1)!
const char * kTwoSpherePrismaticUrdf = R"XML(
<robot name="two_sphere_prismatic">
  <link name="base_link">
    <inertial><mass value="1.0"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.05"/></geometry>
    </collision>
  </link>
  <link name="slider_link">
    <inertial><mass value="1.0"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>
  <link name="probe_link">
    <inertial><mass value="1.0"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision>
      <origin xyz="0.15 0 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.05"/></geometry>
    </collision>
  </link>
  <joint name="j1" type="prismatic">
    <parent link="base_link"/>
    <child link="slider_link"/>
    <axis xyz="1 0 0"/>
    <limit lower="-0.2" upper="0.2" effort="1.8" velocity="2.0"/>
  </joint>
  <joint name="j2" type="prismatic">
    <parent link="slider_link"/>
    <child link="probe_link"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.2" upper="0.2" effort="10.0" velocity="2.0"/>
  </joint>
</robot>
)XML";

// Revolute lever-arm URDF: base_link sphere (r=0.05 at x=0, y=0.25) and revolute-Z link with
// sphere (r=0.05 at local x=0.25, y=0). At q=0, distance = sqrt(0.25^2+0.25^2)-0.10 = 0.253m.
// As q -> +pi/2, tip approaches (0, 0.25) from +X side; repulsive force pushes toward +X -> NEGATIVE torque on +Z revolute!
const char * kRevoluteLeverUrdf = R"XML(
<robot name="revolute_lever">
  <link name="base_link">
    <inertial><mass value="1.0"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision>
      <origin xyz="0 0.25 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.05"/></geometry>
    </collision>
  </link>
  <link name="mid_link">
    <inertial><mass value="0.5"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>
  <link name="arm_link">
    <inertial><mass value="0.5"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision>
      <origin xyz="0.25 0 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.05"/></geometry>
    </collision>
  </link>
  <joint name="j_base" type="revolute">
    <parent link="base_link"/>
    <child link="mid_link"/>
    <axis xyz="0 0 1"/>
    <limit lower="-2.0" upper="2.0" effort="10.0" velocity="2.0"/>
  </joint>
  <joint name="j_tip" type="revolute">
    <parent link="mid_link"/>
    <child link="arm_link"/>
    <axis xyz="0 0 1"/>
    <limit lower="-2.0" upper="2.0" effort="10.0" velocity="2.0"/>
  </joint>
</robot>
)XML";

TEST(SelfCollisionFieldTest, SphereSeparatedTouchingOverlappingAndDamping) {
  const auto urdf_path = write_temp_urdf("test_two_sphere_prismatic.urdf", kTwoSpherePrismaticUrdf);
  robot_dynamics::ArmModel arm(urdf_path);
  robot_dynamics::SelfCollisionField field(arm.pinocchio_model(), urdf_path, "", {}, 0.01);
  ASSERT_EQ(field.active_pair_count(), 1U);

  robot_dynamics::SelfCollisionConfig cfg;
  cfg.margin_m = 0.01;
  cfg.stiffness_n_per_m = 600.0;
  cfg.damping_ns_per_m = 20.0;
  cfg.max_pair_force_n = 12.0;

  // 1) Separated (> 1cm): zero torque
  Eigen::VectorXd q(2);
  q << 0.0, 0.0;
  robot_dynamics::SelfCollisionStatus st;
  const auto & tau_far = field.compute_repulsive_torque_rt(q, 0.005, cfg, &st);
  EXPECT_NEAR(st.min_distance_m, 0.05, 1e-4);
  EXPECT_EQ(st.active_pair_count, 0U);
  EXPECT_DOUBLE_EQ(tau_far[0], 0.0);

  // 2) Inside 1cm margin (d = 5mm -> delta = 5mm -> f_spring = 600 * 0.005^2 / 0.01 = 1.5 N)
  // First step enters from d=0.05 -> approaching, so let it settle at constant d=0.005 first.
  q << -0.045, 0.0;
  (void)field.compute_repulsive_torque_rt(q, 0.005, cfg, &st);
  const auto & tau_mid = field.compute_repulsive_torque_rt(q, 0.005, cfg, &st);
  EXPECT_NEAR(st.min_distance_m, 0.005, 1e-4);
  EXPECT_EQ(st.active_pair_count, 1U);
  // Must push probe_link toward +X (+tau on j1)!
  EXPECT_GT(tau_mid[0], 1.4);
  EXPECT_LT(tau_mid[0], 2.5);

  // 3) Approaching produces larger force than receding (unidirectional damping, no suction)
  q << -0.047, 0.0;  // approaching by 2mm in 5ms -> -0.4 m/s
  const double tau_approach = field.compute_repulsive_torque_rt(q, 0.005, cfg, &st)[0];
  q << -0.045, 0.0;  // receding by 2mm in 5ms -> +0.4 m/s (zero damping, spring only = 1.5 N)
  const double tau_recede = field.compute_repulsive_torque_rt(q, 0.005, cfg, &st)[0];
  EXPECT_GT(tau_approach, tau_recede);
  EXPECT_NEAR(tau_recede, 1.5, 1e-2);

  // 4) Touching (d = 0) and overlapping (d = -0.02m):
  // Normal remains latched +X, force saturates at k*margin = 6.0 N (never 200 N runaway!)
  q << -0.05, 0.0;
  (void)field.compute_repulsive_torque_rt(q, 0.005, cfg, &st);
  q << -0.07, 0.0;  // 2 cm overlap
  (void)field.compute_repulsive_torque_rt(q, 0.005, cfg, &st);
  // Hold steady at -0.07 so damping decays -> pure spring saturation = k * margin = 6.0 N
  for (int k = 0; k < 20; ++k) {
    (void)field.compute_repulsive_torque_rt(q, 0.005, cfg, &st);
  }
  const double tau_overlap = field.compute_repulsive_torque_rt(q, 0.005, cfg, &st)[0];
  EXPECT_LT(st.min_distance_m, -0.015);
  EXPECT_NEAR(tau_overlap, 6.0, 0.05);
  EXPECT_LE(tau_overlap, cfg.max_pair_force_n + 1e-9);
}

TEST(SelfCollisionFieldTest, InitialPenetrationWithoutHistoryAppliesNoForce) {
  const auto urdf_path = write_temp_urdf("test_init_pen.urdf", kTwoSpherePrismaticUrdf);
  robot_dynamics::ArmModel arm(urdf_path);
  robot_dynamics::SelfCollisionField field(arm.pinocchio_model(), urdf_path);

  robot_dynamics::SelfCollisionConfig cfg;
  Eigen::VectorXd q(2);
  q << -0.07, 0.0;  // already overlapping on very first tick after reset!
  robot_dynamics::SelfCollisionStatus st;
  const auto & tau = field.compute_repulsive_torque_rt(q, 0.005, cfg, &st);
  EXPECT_EQ(st.penetrating_without_history_count, 1U);
  EXPECT_DOUBLE_EQ(tau[0], 0.0);
  EXPECT_DOUBLE_EQ(tau[1], 0.0);
}

TEST(SelfCollisionFieldTest, RevolutePointJacobianSignAndLeverArm) {
  const auto urdf_path = write_temp_urdf("test_rev_lever.urdf", kRevoluteLeverUrdf);
  robot_dynamics::ArmModel arm(urdf_path);
  robot_dynamics::SelfCollisionField field(arm.pinocchio_model(), urdf_path, "", {}, 0.01);
  ASSERT_EQ(field.active_pair_count(), 1U);

  robot_dynamics::SelfCollisionConfig cfg;
  cfg.margin_m = 0.01;
  cfg.stiffness_n_per_m = 600.0;
  cfg.damping_ns_per_m = 0.0;

  // Put arm tip at theta = pi/2 - 0.42 rad -> distance to (0, 0.25) is 2*0.25*sin(0.21) - 0.10 ~= 0.0042m
  const double theta = M_PI * 0.5 - 0.42;
  Eigen::VectorXd q(2);
  q << theta, 0.0;
  robot_dynamics::SelfCollisionStatus st;
  const auto & tau = field.compute_repulsive_torque_rt(q, 0.005, cfg, &st);
  EXPECT_LT(st.min_distance_m, 0.01);
  EXPECT_GT(st.min_distance_m, 0.0);
  // Pushing tip away from (0, 0.25) rotates arm clockwise (decreasing theta) -> NEGATIVE torque!
  EXPECT_LT(tau[0], -0.1);
  EXPECT_NEAR(tau[0], tau[1], 1e-6);  // Same z-axis at origin -> identical lever arm on j_base and j_tip
}

TEST(SelfCollisionFieldTest, Robot2Full40Dof150PairsAndZeroHeapAllocationRT) {
  const std::filesystem::path repo_src(REPO_SRC_DIR);
  const auto urdf_main = repo_src / "robot_description/models/robot2/urdf/robot2.urdf";
  const auto urdf_rl = repo_src / "robot_description/models/robot2/urdf/robot2.rl.urdf";
  const auto srdf = repo_src / "robot_description/models/robot2/urdf/robot2.srdf";
  if (!std::filesystem::is_regular_file(urdf_main) ||
      !std::filesystem::is_regular_file(urdf_rl) ||
      !std::filesystem::is_regular_file(srdf))
  {
    GTEST_SKIP() << "robot2 model files not present";
  }

  robot_dynamics::ArmModel arm(urdf_main.string());
  robot_dynamics::SelfCollisionField field(
    arm.pinocchio_model(), urdf_rl.string(), srdf.string(), {}, 0.01);
  EXPECT_EQ(field.geometry_count(), 22U);
  EXPECT_EQ(field.active_pair_count(), 204U);

  robot_dynamics::SelfCollisionConfig cfg;
  Eigen::VectorXd q = arm.current_q();
  robot_dynamics::SelfCollisionStatus st;
  // Warm up one active call first
  const auto & tau0 = field.compute_repulsive_torque_rt(q, 0.005, cfg, &st);
  EXPECT_GT(st.min_distance_m, 0.02);
  EXPECT_EQ(st.active_pair_count, 0U);
  EXPECT_DOUBLE_EQ(tau0.norm(), 0.0);

  // Verify ZERO heap allocations across 50 RT ticks on full 40-DOF robot2 (150 pairs)!
  g_alloc_count.store(0U, std::memory_order_relaxed);
  g_count_allocs.store(true, std::memory_order_relaxed);
  for (int i = 0; i < 50; ++i) {
    (void)field.compute_repulsive_torque_rt(q, 0.005, cfg, &st);
  }
  g_count_allocs.store(false, std::memory_order_relaxed);
  EXPECT_EQ(g_alloc_count.load(std::memory_order_relaxed), 0U);

  // Also prove ZERO heap allocations when actively computing Jacobians & repulsive torque!
  const auto sphere_urdf = write_temp_urdf("test_zero_alloc_active.urdf", kTwoSpherePrismaticUrdf);
  robot_dynamics::ArmModel sphere_arm(sphere_urdf);
  robot_dynamics::SelfCollisionField sphere_field(sphere_arm.pinocchio_model(), sphere_urdf);
  Eigen::VectorXd qs(2);
  qs << -0.045, 0.0;
  (void)sphere_field.compute_repulsive_torque_rt(qs, 0.005, cfg, &st);
  EXPECT_EQ(st.active_pair_count, 1U);
  g_alloc_count.store(0U, std::memory_order_relaxed);
  g_count_allocs.store(true, std::memory_order_relaxed);
  for (int i = 0; i < 50; ++i) {
    (void)sphere_field.compute_repulsive_torque_rt(qs, 0.005, cfg, &st);
  }
  g_count_allocs.store(false, std::memory_order_relaxed);
  EXPECT_EQ(g_alloc_count.load(std::memory_order_relaxed), 0U);
}

TEST(SelfCollisionFieldTest, ControllerDecoupledEnableRampSlewAndSmallJointCap) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  const auto urdf_path = write_temp_urdf("test_ctrl_col.urdf", kTwoSpherePrismaticUrdf);
  robot_dynamics::GravityCompensationController ctrl;
  ASSERT_EQ(ctrl.init("test_col_ctrl"), controller_interface::return_type::OK);

  auto node = ctrl.get_node();
  ASSERT_TRUE(node->set_parameters({
    rclcpp::Parameter("joints", std::vector<std::string>{"j1", "j2"}),
    rclcpp::Parameter("urdf_file", urdf_path),
    rclcpp::Parameter("enabled", false),
    rclcpp::Parameter("collision_urdf_file", urdf_path),
    rclcpp::Parameter("collision_enabled", true),
    rclcpp::Parameter("collision_margin_m", 0.01),
    rclcpp::Parameter("collision_stiffness", 600.0),
    rclcpp::Parameter("collision_damping", 0.0),
    rclcpp::Parameter("collision_max_torque", 4.0),
    rclcpp::Parameter("collision_effort_fraction", 0.5),
    rclcpp::Parameter("collision_slew_rate_nm_per_s", 40.0),
    rclcpp::Parameter("collision_ramp_s", 0.1),
  })[0].successful);

  ASSERT_EQ(ctrl.on_configure(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);

  double pos[2] = {-0.048, 0.0};  // d = 2mm -> raw spring = 600 * 0.008^2 / 0.01 = 3.84 N
  double cmd[2] = {0.0, 0.0};
  std::vector<hardware_interface::StateInterface> state_storage;
  std::vector<hardware_interface::CommandInterface> cmd_storage;
  state_storage.emplace_back("j1", hardware_interface::HW_IF_POSITION, &pos[0]);
  state_storage.emplace_back("j2", hardware_interface::HW_IF_POSITION, &pos[1]);
  cmd_storage.emplace_back("j1", hardware_interface::HW_IF_EFFORT, &cmd[0]);
  cmd_storage.emplace_back("j2", hardware_interface::HW_IF_EFFORT, &cmd[1]);

  std::vector<hardware_interface::LoanedStateInterface> loaned_states;
  std::vector<hardware_interface::LoanedCommandInterface> loaned_cmds;
  for (auto & s : state_storage) loaned_states.emplace_back(s);
  for (auto & c : cmd_storage) loaned_cmds.emplace_back(c);
  ctrl.assign_interfaces(std::move(loaned_cmds), std::move(loaned_states));

  ASSERT_EQ(ctrl.on_activate(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);

  const rclcpp::Duration dt = rclcpp::Duration::from_seconds(0.005);
  // First tick: ramp = 0.005/0.1 = 0.05 -> target ~0.192 Nm, slew <= 0.2 Nm/tick
  ASSERT_EQ(ctrl.update(rclcpp::Time(0), dt), controller_interface::return_type::OK);
  EXPECT_GT(cmd[0], 0.0);
  EXPECT_LE(cmd[0], 0.2001);

  // Run 40 ticks (0.2s): ramp finishes, j1 effort limit is 1.8 Nm -> cap = 0.5 * 1.8 = 0.9 Nm!
  double prev = cmd[0];
  for (int k = 0; k < 40; ++k) {
    ASSERT_EQ(ctrl.update(rclcpp::Time(0), dt), controller_interface::return_type::OK);
    EXPECT_LE(std::abs(cmd[0] - prev), 0.2001);
    prev = cmd[0];
  }
  EXPECT_NEAR(cmd[0], 0.9, 1e-3);
  EXPECT_DOUBLE_EQ(cmd[1], 0.0);

  // Runtime cap reduction must take effect immediately (never exceed new cap due to slew lag!)
  ASSERT_TRUE(node->set_parameters({
    rclcpp::Parameter("collision_max_torque", 0.3),
  })[0].successful);
  ASSERT_EQ(ctrl.update(rclcpp::Time(0), dt), controller_interface::return_type::OK);
  EXPECT_LE(std::abs(cmd[0]), 0.3 + 1e-9);
}

TEST(SelfCollisionFieldTest, AssumedZeroJointDeactivatesDownstreamCollisionPairs) {
  const auto urdf_path = write_temp_urdf("test_assumed_zero.urdf", kTwoSpherePrismaticUrdf);
  robot_dynamics::ArmModel arm(urdf_path);
  const auto & pin_model = arm.pinocchio_model();
  // Mark j1 inactive (assumed_zero) -> probe_link is downstream of j1 -> its pair must be removed!
  std::vector<bool> fk_mask(static_cast<std::size_t>(pin_model.njoints), true);
  fk_mask[pin_model.getJointId("j1")] = false;
  robot_dynamics::SelfCollisionField field(pin_model, urdf_path, "", fk_mask, 0.01);
  EXPECT_EQ(field.active_pair_count(), 0U);
}

TEST(SelfCollisionFieldTest, VelocityAndPeriodBoundedBroadphasePrimesBeforeEntry) {
  const auto urdf_path = write_temp_urdf("test_speed_prime.urdf", kTwoSpherePrismaticUrdf);
  robot_dynamics::ArmModel arm(urdf_path);
  const auto & pin_model = arm.pinocchio_model();
  robot_dynamics::SelfCollisionField field(pin_model, urdf_path, "", {}, 0.01);

  robot_dynamics::SelfCollisionConfig cfg;
  cfg.margin_m = 0.01;
  cfg.nominal_period_s = 0.005;
  cfg.max_closing_speed_m_per_s = 3.0;
  cfg.stiffness_n_per_m = 800.0;
  cfg.damping_ns_per_m = 0.0;
  cfg.max_pair_force_n = 12.0;

  // A-priori next-tick bound at nominal 5ms tick: next_tick_bound = 2 * 0.005 = 0.010s ->
  // speed_pad = 3.0 * 0.010 = 0.030m -> broadphase_margin = 0.040m!
  // Tick 1 (dt=5ms) at d = 0.026m (q1 = -0.024): primed a-priori BEFORE a 5ms -> 10ms jitter!
  Eigen::VectorXd q = Eigen::VectorXd::Zero(pin_model.nq);
  q[0] = -0.024;
  robot_dynamics::SelfCollisionStatus st1;
  const auto & tau1 = field.compute_repulsive_torque_rt(q, 0.005, cfg, &st1);
  EXPECT_DOUBLE_EQ(tau1[0], 0.0);
  EXPECT_NEAR(st1.min_distance_m, 0.026, 1e-4);

  // Tick 2 jitters 5ms -> 10ms and closes at exact 3.0 m/s (30mm step): 26mm -> -4mm (q1 = -0.054).
  // Must use latched normal from Tick 1 and output repulsive torque with zero unprimed penetrations!
  q[0] = -0.054;
  robot_dynamics::SelfCollisionStatus st2;
  const auto & tau2 = field.compute_repulsive_torque_rt(q, 0.010, cfg, &st2);
  EXPECT_GT(tau2[0], 1.0);
  EXPECT_EQ(st2.penetrating_without_history_count, 0U);
  EXPECT_FALSE(st2.period_overrun);

  // Tick 3 exceeds 2x nominal period ceiling (5ms -> 20ms overrun): MUST throw & flag period_overrun!
  robot_dynamics::SelfCollisionStatus st3;
  EXPECT_THROW(
    (void)field.compute_repulsive_torque_rt(q, 0.020, cfg, &st3),
    std::runtime_error);
  EXPECT_TRUE(st3.period_overrun);
}

TEST(SelfCollisionFieldTest, CylinderFirstSphereSecondExactDistanceAndTorque) {
  // Cylinder (r=0.05, length=0.40 along Z) on base_link + Sphere (r=0.05) on prismatic X probe_link.
  // At q=0, sphere center is at (0.15, 0, 0) -> surface distance = 0.05m.
  // At q=-0.045, sphere center is at (0.105, 0, 0) -> true surface distance = 0.005m (5mm, inside 1cm margin!).
  const char * kCylSphereUrdf = R"XML(
<robot name="cyl_sphere">
  <link name="base_link">
    <inertial><mass value="1.0"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><cylinder radius="0.05" length="0.40"/></geometry>
    </collision>
  </link>
  <link name="mid_link">
    <inertial><mass value="1.0"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>
  <link name="probe_link">
    <inertial><mass value="1.0"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision>
      <origin xyz="0.15 0 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.05"/></geometry>
    </collision>
  </link>
  <joint name="j1" type="prismatic">
    <parent link="base_link"/><child link="mid_link"/>
    <axis xyz="1 0 0"/><limit lower="-0.2" upper="0.2" effort="5.0" velocity="2.0"/>
  </joint>
  <joint name="j2" type="prismatic">
    <parent link="mid_link"/><child link="probe_link"/>
    <axis xyz="0 1 0"/><limit lower="-0.2" upper="0.2" effort="5.0" velocity="2.0"/>
  </joint>
</robot>
)XML";
  const auto urdf_path = write_temp_urdf("test_cyl_sphere.urdf", kCylSphereUrdf);
  robot_dynamics::ArmModel arm(urdf_path);
  const auto & pin_model = arm.pinocchio_model();
  robot_dynamics::SelfCollisionField field(pin_model, urdf_path, "", {}, 0.01);
  ASSERT_EQ(field.active_pair_count(), 1U);

  robot_dynamics::SelfCollisionConfig cfg;
  cfg.margin_m = 0.01;
  cfg.stiffness_n_per_m = 800.0;
  cfg.damping_ns_per_m = 0.0;
  cfg.max_pair_force_n = 12.0;

  Eigen::VectorXd q = Eigen::VectorXd::Zero(pin_model.nq);
  q[0] = -0.045;  // true surface gap = 5.0 mm
  robot_dynamics::SelfCollisionStatus st;
  const auto & tau = field.compute_repulsive_torque_rt(q, 0.005, cfg, &st);
  EXPECT_NEAR(st.min_distance_m, 0.005, 1e-4);
  EXPECT_GT(tau[0], 1.0);
  EXPECT_EQ(st.active_pair_count, 1U);
}

}  // namespace
