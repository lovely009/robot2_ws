#pragma once

#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <pinocchio/geometry.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

namespace robot_dynamics {

struct SelfCollisionConfig {
  double margin_m{0.020};             // 2 cm inflation layer; valid range (0, 0.05]
  double stiffness_n_per_m{600.0};    // Quadratic spring k [N/m] (effective boundary stiffness <= 2k)
  double damping_ns_per_m{20.0};      // Unidirectional approaching damping c [N*s/m]
  double max_pair_force_n{12.0};      // Hard per-pair repulsive force cap [N]
  double nominal_period_s{0.005};     // 200 Hz nominal controller period [s]
  double max_closing_speed_m_per_s{3.0};  // Worst-case link closing speed for broadphase priming [m/s]
  double ddot_ema_alpha{0.3};         // EMA smoothing coefficient for finite-difference d_dot
};

struct SelfCollisionStatus {
  double min_distance_m{std::numeric_limits<double>::infinity()};
  std::size_t active_pair_count{0};
  std::size_t penetrating_without_history_count{0};
  bool period_overrun{false};
};

// 200Hz real-time zero-allocation elastic self-collision repulsive torque field.
// Shares the caller's kinematic pinocchio::Model (no model drift) and loads primitive
// collision geometries (from collision_urdf_path) + SRDF <disable_collisions> pairs.
class SelfCollisionField {
public:
  // Throws std::invalid_argument on missing/invalid URDF/SRDF, missing link frames,
  // unsupported coal shape pairs, or neutral-pose clearance violation.
  // joint_active_fk_mask: optional per-joint boolean mask (size == model.njoints);
  // any geometry sitting downstream of a joint with mask==false is deactivated at configure.
  SelfCollisionField(
    const pinocchio::Model & model,
    const std::string & collision_urdf_path,
    const std::string & srdf_path = "",
    const std::vector<bool> & joint_active_fk_mask = {},
    double neutral_assert_margin_m = 0.0);

  std::size_t geometry_count() const noexcept {
    return geom_model_.geometryObjects.size();
  }

  std::size_t active_pair_count() const noexcept {
    return geom_model_.collisionPairs.size();
  }

  // Reset per-pair normal & distance history (call on activate / enable transition).
  void reset_history() noexcept;

  // Zero-allocation RT computation of joint repulsive torques [Nm] (size == model.nv).
  // Uses exact coal normal (always o1 -> o2) and world witness point Jacobians:
  //   tau += (J2(p2) - J1(p1))^T * (F_rep * n).
  const Eigen::VectorXd & compute_repulsive_torque_rt(
    const Eigen::VectorXd & q,
    double dt_s,
    const SelfCollisionConfig & cfg,
    SelfCollisionStatus * status_out = nullptr);

private:
  struct PairState {
    Eigen::Vector3d last_normal{Eigen::Vector3d::Zero()};
    bool has_valid_normal{false};
    double prev_dist{std::numeric_limits<double>::infinity()};
    double ddot_ema{0.0};
    bool has_prev_dist{false};
    bool was_inside{false};
  };

  struct LocalAabb {
    Eigen::Vector3d center{Eigen::Vector3d::Zero()};
    Eigen::Vector3d half_extents{Eigen::Vector3d::Zero()};
  };

  struct WorldAabb {
    Eigen::Vector3d center{Eigen::Vector3d::Zero()};
    Eigen::Vector3d half_extents{Eigen::Vector3d::Zero()};
  };

  struct LocalBox {
    bool valid{false};
    Eigen::Vector3d half_extents{Eigen::Vector3d::Zero()};
  };

  struct LocalCapsule {
    bool valid{false};
    double half_length{0.0};
    double radius{0.0};
  };

  struct WorldCapsule {
    bool valid{false};
    Eigen::Vector3d p0{Eigen::Vector3d::Zero()};
    Eigen::Vector3d p1{Eigen::Vector3d::Zero()};
    double radius{0.0};
  };

  const pinocchio::Model & model_;
  pinocchio::Data data_;
  pinocchio::GeometryModel geom_model_;
  pinocchio::GeometryData geom_data_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> J1_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> J2_;
  Eigen::VectorXd tau_out_;
  std::vector<LocalAabb> local_aabbs_;
  std::vector<WorldAabb> world_aabbs_;
  std::vector<LocalBox> local_boxes_;
  std::vector<LocalCapsule> local_capsules_;
  std::vector<WorldCapsule> world_capsules_;
  std::vector<PairState> pair_states_;
};

}  // namespace robot_dynamics
