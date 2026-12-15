#include "robot_dynamics/self_collision_field.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <coal/shape/geometric_shapes.h>
#include <pinocchio/algorithm/geometry.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/collision/distance.hpp>
#include <pinocchio/parsers/srdf.hpp>
#include <pinocchio/parsers/urdf.hpp>

namespace robot_dynamics {
namespace {

bool joint_chain_active(
  const pinocchio::Model & model,
  pinocchio::JointIndex jid,
  const std::vector<bool> & mask,
  const std::vector<bool> & has_child_joint)
{
  if (mask.empty()) {
    return true;
  }
  pinocchio::JointIndex cur = jid;
  // Mirror L2 SelfCollisionPusher: if a geometry sits on a terminal leaf joint whose entire
  // upstream limb is online (e.g. foot sole on offline ankle_roll while ankle_pitch is online),
  // keep it active at nominal 0.0 so the mounted distal body still gets collision protection.
  if (cur > 0U && cur < mask.size() && !mask[cur] &&
      cur < has_child_joint.size() && !has_child_joint[cur] &&
      model.parents[cur] > 0U)
  {
    cur = model.parents[cur];
  }
  while (cur > 0U) {
    if (cur >= mask.size() || !mask[cur]) {
      return false;
    }
    cur = model.parents[cur];
  }
  return true;
}

// Exact Euclidean distance between 3D line segments [a0, a1] and [b0, b1] (zero allocation).
double segment_segment_distance(
  const Eigen::Vector3d & a0, const Eigen::Vector3d & a1,
  const Eigen::Vector3d & b0, const Eigen::Vector3d & b1) noexcept
{
  const Eigen::Vector3d u = a1 - a0;
  const Eigen::Vector3d v = b1 - b0;
  const Eigen::Vector3d w = a0 - b0;
  const double a = u.dot(u);
  const double b = u.dot(v);
  const double c = v.dot(v);
  const double d = u.dot(w);
  const double e = v.dot(w);
  constexpr double kEps = 1e-12;

  // Explicit point-vs-point and point-vs-segment degenerate cases (e.g., Sphere vs Cylinder/Capsule).
  if (a <= kEps && c <= kEps) {
    return w.norm();
  }
  if (a <= kEps) {
    const double tc = std::clamp(e / c, 0.0, 1.0);
    return (w - tc * v).norm();
  }
  if (c <= kEps) {
    const double sc = std::clamp(-d / a, 0.0, 1.0);
    return (w + sc * u).norm();
  }

  const double denom = a * c - b * b;

  double sN = 0.0, sD = denom;
  double tN = 0.0, tD = denom;
  if (denom < kEps) {
    sN = 0.0;
    sD = 1.0;
    tN = e;
    tD = c;
  } else {
    sN = b * e - c * d;
    tN = a * e - b * d;
    if (sN < 0.0) {
      sN = 0.0;
      tN = e;
      tD = c;
    } else if (sN > sD) {
      sN = sD;
      tN = e + b;
      tD = c;
    }
  }
  if (tN < 0.0) {
    tN = 0.0;
    if (-d < 0.0) {
      sN = 0.0;
    } else if (-d > a) {
      sN = sD;
    } else {
      sN = -d;
      sD = a;
    }
  } else if (tN > tD) {
    tN = tD;
    if (-d + b < 0.0) {
      sN = 0.0;
    } else if (-d + b > a) {
      sN = sD;
    } else {
      sN = -d + b;
      sD = a;
    }
  }
  const double sc = (std::abs(sN) < kEps || sD < kEps) ? 0.0 : (sN / sD);
  const double tc = (std::abs(tN) < kEps || tD < kEps) ? 0.0 : (tN / tD);
  return (w + sc * u - tc * v).norm();
}

// Sound zero-allocation lower bound between an oriented Box and a Capsule/enclosing-Cylinder:
// transform the capsule's axis segment into the Box's local frame (where the Box is [-h, +h]),
// compute the exact segment-AABB vs box-AABB gap, and subtract the capsule radius.
double box_capsule_lower_bound(
  const pinocchio::SE3 & M_box,
  const Eigen::Vector3d & half_extents,
  const Eigen::Vector3d & p0,
  const Eigen::Vector3d & p1,
  double radius) noexcept
{
  const Eigen::Vector3d q0 = M_box.actInv(p0);
  const Eigen::Vector3d q1 = M_box.actInv(p1);
  const Eigen::Vector3d seg_min = q0.cwiseMin(q1);
  const Eigen::Vector3d seg_max = q0.cwiseMax(q1);
  const Eigen::Vector3d gap =
    (seg_min - half_extents).cwiseMax(-half_extents - seg_max).cwiseMax(0.0);
  return gap.norm() - radius;
}

}  // namespace

SelfCollisionField::SelfCollisionField(
  const pinocchio::Model & model,
  const std::string & collision_urdf_path,
  const std::string & srdf_path,
  const std::vector<bool> & joint_active_fk_mask,
  double neutral_assert_margin_m)
: model_(model),
  data_(model),
  geom_model_(),
  geom_data_(geom_model_),
  J1_(6, model.nv),
  J2_(6, model.nv),
  tau_out_(Eigen::VectorXd::Zero(model.nv))
{
  if (collision_urdf_path.empty() || !std::filesystem::is_regular_file(collision_urdf_path)) {
    throw std::invalid_argument("collision_urdf_file does not exist: " + collision_urdf_path);
  }
  if (!srdf_path.empty() && !std::filesystem::is_regular_file(srdf_path)) {
    throw std::invalid_argument("collision_srdf_file does not exist: " + srdf_path);
  }
  if (!joint_active_fk_mask.empty() &&
      joint_active_fk_mask.size() != static_cast<std::size_t>(model_.njoints))
  {
    throw std::invalid_argument("joint_active_fk_mask size must match model.njoints");
  }

  pinocchio::Model col_model;
  pinocchio::urdf::buildModel(collision_urdf_path, col_model);
  pinocchio::GeometryModel src_geom;
  pinocchio::urdf::buildGeom(col_model, collision_urdf_path, pinocchio::COLLISION, src_geom);
  if (src_geom.geometryObjects.empty()) {
    throw std::invalid_argument("collision_urdf_file contains no collision geometries: " +
                                collision_urdf_path);
  }

  // Transfer each collision primitive onto the caller's kinematic model by matching link BODY frames.
  for (const auto & src_obj : src_geom.geometryObjects) {
    if (src_obj.parentFrame >= col_model.frames.size()) {
      throw std::invalid_argument("invalid parentFrame in collision URDF geometry: " + src_obj.name);
    }
    const auto & src_frame = col_model.frames[src_obj.parentFrame];
    const std::string & link_name = src_frame.name;
    if (!model_.existFrame(link_name, pinocchio::BODY)) {
      throw std::invalid_argument("collision geometry link missing in kinematic URDF: " + link_name);
    }
    const pinocchio::FrameIndex target_fid = model_.getFrameId(link_name, pinocchio::BODY);
    const auto & target_frame = model_.frames[target_fid];

    const pinocchio::SE3 M_link_geom = src_frame.placement.inverse() * src_obj.placement;
    pinocchio::GeometryObject transferred = src_obj;
    transferred.parentFrame = target_fid;
    transferred.parentJoint = target_frame.parentJoint;
    transferred.placement = target_frame.placement * M_link_geom;
    geom_model_.addGeometryObject(transferred);
  }

  geom_model_.addAllCollisionPairs();
  if (!srdf_path.empty()) {
    pinocchio::srdf::removeCollisionPairs(model_, geom_model_, srdf_path, false);
  }

  // Remove degenerate same-joint pairs and pairs downstream of inactive/assumed_zero FK joints
  // directly from geom_model_ at configure time (zero skipping in RT loop).
  std::vector<bool> has_child_joint(static_cast<std::size_t>(model_.njoints), false);
  for (pinocchio::JointIndex jid = 1U; jid < static_cast<pinocchio::JointIndex>(model_.njoints); ++jid) {
    const auto p_jid = model_.parents[jid];
    if (p_jid > 0U && static_cast<std::size_t>(p_jid) < has_child_joint.size()) {
      has_child_joint[p_jid] = true;
    }
  }
  std::vector<pinocchio::CollisionPair> to_remove;
  to_remove.reserve(geom_model_.collisionPairs.size());
  for (const auto & cp : geom_model_.collisionPairs) {
    const auto j1 = geom_model_.geometryObjects[cp.first].parentJoint;
    const auto j2 = geom_model_.geometryObjects[cp.second].parentJoint;
    const bool same_joint = (j1 == j2);
    const bool direct_adjacent = (model_.parents[j1] == j2) || (model_.parents[j2] == j1);
    const bool active1 = joint_chain_active(model_, j1, joint_active_fk_mask, has_child_joint);
    const bool active2 = joint_chain_active(model_, j2, joint_active_fk_mask, has_child_joint);
    if (same_joint || direct_adjacent || !active1 || !active2) {
      to_remove.push_back(cp);
    }
  }
  for (const auto & cp : to_remove) {
    geom_model_.removeCollisionPair(cp);
  }

  geom_data_ = pinocchio::GeometryData(geom_model_);
  pair_states_.assign(geom_model_.collisionPairs.size(), PairState{});
  local_aabbs_.resize(geom_model_.geometryObjects.size());
  world_aabbs_.resize(geom_model_.geometryObjects.size());
  local_boxes_.resize(geom_model_.geometryObjects.size());
  local_capsules_.resize(geom_model_.geometryObjects.size());
  world_capsules_.resize(geom_model_.geometryObjects.size());
  for (std::size_t i = 0; i < geom_model_.geometryObjects.size(); ++i) {
    const auto & geom = geom_model_.geometryObjects[i].geometry;
    if (geom) {
      geom->computeLocalAABB();
      const Eigen::Vector3d lo = geom->aabb_local.min_.template cast<double>();
      const Eigen::Vector3d hi = geom->aabb_local.max_.template cast<double>();
      local_aabbs_[i].center = 0.5 * (lo + hi);
      local_aabbs_[i].half_extents = 0.5 * (hi - lo);
      // Enclosing capsule bound (exact for Sphere/Capsule; strict superset for Cylinder since
      // every point in Cylinder(r, h) lies within distance r of its axis segment [-h, +h]).
      if (const auto * bx = dynamic_cast<const coal::Box *>(geom.get())) {
        local_boxes_[i] = {true, bx->halfSide.template cast<double>()};
      } else if (const auto * sp = dynamic_cast<const coal::Sphere *>(geom.get())) {
        local_capsules_[i] = {true, 0.0, static_cast<double>(sp->radius)};
      } else if (const auto * cap = dynamic_cast<const coal::Capsule *>(geom.get())) {
        local_capsules_[i] = {true, static_cast<double>(cap->halfLength), static_cast<double>(cap->radius)};
      } else if (const auto * cyl = dynamic_cast<const coal::Cylinder *>(geom.get())) {
        local_capsules_[i] = {true, static_cast<double>(cyl->halfLength), static_cast<double>(cyl->radius)};
      }
    }
  }

  // Warm-up at configure time: allocates internal coal GJK/EPA buffers and validates all pairs.
  const Eigen::VectorXd q_neutral = pinocchio::neutral(model_);
  pinocchio::computeJointJacobians(model_, data_, q_neutral);
  pinocchio::updateGeometryPlacements(model_, data_, geom_model_, geom_data_);
  pinocchio::computeDistances(geom_model_, geom_data_);
  for (const auto & go : geom_model_.geometryObjects) {
    if (go.parentJoint > 0U) {
      J1_.setZero();
      pinocchio::getJointJacobian(model_, data_, go.parentJoint, pinocchio::LOCAL_WORLD_ALIGNED, J1_);
    }
  }

  if (neutral_assert_margin_m > 0.0) {
    for (std::size_t idx = 0; idx < geom_model_.collisionPairs.size(); ++idx) {
      const double dist = geom_data_.distanceResults[idx].min_distance;
      if (!std::isfinite(dist) || dist <= neutral_assert_margin_m) {
        const auto & cp = geom_model_.collisionPairs[idx];
        const auto & n1 = geom_model_.geometryObjects[cp.first].name;
        const auto & n2 = geom_model_.geometryObjects[cp.second].name;
        throw std::invalid_argument(
          "neutral pose violates self-collision margin (" + std::to_string(dist) + " m <= " +
          std::to_string(neutral_assert_margin_m) + " m) for pair " + n1 + " <-> " + n2);
      }
    }
  }
}

void SelfCollisionField::reset_history() noexcept {
  for (auto & st : pair_states_) {
    st.last_normal.setZero();
    st.has_valid_normal = false;
    st.prev_dist = std::numeric_limits<double>::infinity();
    st.ddot_ema = 0.0;
    st.has_prev_dist = false;
    st.was_inside = false;
  }
}

const Eigen::VectorXd & SelfCollisionField::compute_repulsive_torque_rt(
  const Eigen::VectorXd & q,
  double dt_s,
  const SelfCollisionConfig & cfg,
  SelfCollisionStatus * status_out)
{
  tau_out_.setZero();
  SelfCollisionStatus status;
  if (geom_model_.collisionPairs.empty() || !std::isfinite(cfg.margin_m) || cfg.margin_m <= 0.0) {
    if (status_out != nullptr) {
      *status_out = status;
    }
    return tau_out_;
  }

  pinocchio::computeJointJacobians(model_, data_, q);
  pinocchio::updateGeometryPlacements(model_, data_, geom_model_, geom_data_);

  // Compute tight world-space AABBs and enclosing capsules (zero allocation) for broadphase culling.
  for (std::size_t i = 0; i < geom_model_.geometryObjects.size(); ++i) {
    const auto & oMg = geom_data_.oMg[i];
    world_aabbs_[i].center = oMg.rotation() * local_aabbs_[i].center + oMg.translation();
    world_aabbs_[i].half_extents = oMg.rotation().cwiseAbs() * local_aabbs_[i].half_extents;
    if (local_capsules_[i].valid) {
      const Eigen::Vector3d axis_vec = oMg.rotation().col(2) * local_capsules_[i].half_length;
      world_capsules_[i].valid = true;
      world_capsules_[i].p0 = oMg.translation() - axis_vec;
      world_capsules_[i].p1 = oMg.translation() + axis_vec;
      world_capsules_[i].radius = local_capsules_[i].radius;
    } else {
      world_capsules_[i].valid = false;
    }
  }

  // Hard-enforce the RT period ceiling (2 * nominal_period_s) that the a-priori broadphase priming
  // guarantee relies on; an overrun (e.g., 5ms -> 20ms) cannot silently run with unprimed penetration.
  if (!std::isfinite(dt_s) || dt_s <= 0.0 ||
      (cfg.nominal_period_s > 0.0 && dt_s > 2.0 * cfg.nominal_period_s))
  {
    status.period_overrun = true;
    reset_history();
    if (status_out != nullptr) {
      *status_out = status;
    }
    throw std::runtime_error("self-collision RT update period exceeded 2x nominal ceiling");
  }

  const bool dt_valid = cfg.nominal_period_s > 0.0 &&
    dt_s >= 0.5 * cfg.nominal_period_s && dt_s <= 2.0 * cfg.nominal_period_s;
  const double alpha = std::clamp(cfg.ddot_ema_alpha, 0.0, 1.0);
  const double inv_margin = 1.0 / cfg.margin_m;
  // A-priori next-tick upper bound (enforced <= 2 * nominal_period_s above) guarantees at least one
  // priming tick before entry at max_closing_speed_m_per_s, while tight capsule+AABB bounds keep 0 allocs.
  const double next_tick_bound_s = (cfg.nominal_period_s > 0.0)
    ? (2.0 * cfg.nominal_period_s)
    : dt_s;
  const double speed_pad = std::isfinite(cfg.max_closing_speed_m_per_s) && cfg.max_closing_speed_m_per_s > 0.0
    ? cfg.max_closing_speed_m_per_s * next_tick_bound_s
    : 0.0;
  const double broadphase_margin = cfg.margin_m + std::max(0.015, speed_pad);

  for (std::size_t idx = 0; idx < geom_model_.collisionPairs.size(); ++idx) {
    const auto & cp = geom_model_.collisionPairs[idx];
    auto & st = pair_states_[idx];

    const auto & a1 = world_aabbs_[cp.first];
    const auto & a2 = world_aabbs_[cp.second];
    const Eigen::Vector3d gap =
      ((a1.center - a2.center).cwiseAbs() - (a1.half_extents + a2.half_extents)).cwiseMax(0.0);
    double lower_bound = gap.norm();
    const auto & c1 = world_capsules_[cp.first];
    const auto & c2 = world_capsules_[cp.second];
    if (c1.valid && c2.valid) {
      const double cap_lb = segment_segment_distance(c1.p0, c1.p1, c2.p0, c2.p1) - (c1.radius + c2.radius);
      if (cap_lb > lower_bound) {
        lower_bound = cap_lb;
      }
    } else if (local_boxes_[cp.first].valid && c2.valid) {
      const double box_lb = box_capsule_lower_bound(
        geom_data_.oMg[cp.first], local_boxes_[cp.first].half_extents, c2.p0, c2.p1, c2.radius);
      if (box_lb > lower_bound) {
        lower_bound = box_lb;
      }
    } else if (local_boxes_[cp.second].valid && c1.valid) {
      const double box_lb = box_capsule_lower_bound(
        geom_data_.oMg[cp.second], local_boxes_[cp.second].half_extents, c1.p0, c1.p1, c1.radius);
      if (box_lb > lower_bound) {
        lower_bound = box_lb;
      }
    }
    if (lower_bound >= broadphase_margin) {
      if (lower_bound < status.min_distance_m) {
        status.min_distance_m = lower_bound;
      }
      // Clear both distance and normal history so re-entry from the opposite side never uses a stale normal.
      st.last_normal.setZero();
      st.has_valid_normal = false;
      st.has_prev_dist = false;
      st.was_inside = false;
      st.ddot_ema = 0.0;
      continue;
    }

    const auto & res = pinocchio::computeDistance(geom_model_, geom_data_, idx);
    const double d = res.min_distance;

    if (!std::isfinite(d)) {
      throw std::runtime_error("coal distance returned non-finite min_distance");
    }
    if (d < status.min_distance_m) {
      status.min_distance_m = d;
    }

    // coal 3.0 DistanceResult::normal ALWAYS points o1 -> o2 (even when d <= 0).
    // Never recompute from (p2 - p1), which flips sign for d < 0 and is 0/0 at d == 0.
    Eigen::Vector3d n = res.normal;
    const double n_norm = n.allFinite() ? n.norm() : 0.0;
    const bool n_valid = (n_norm >= 0.5);
    if (n_valid) {
      n /= n_norm;
    }

    if (d <= 0.0) {
      if (!st.has_valid_normal) {
        // Already penetrating on first tick with no prior normal history: apply NO force.
        ++status.penetrating_without_history_count;
        st.has_prev_dist = true;
        st.prev_dist = d;
        st.was_inside = true;
        st.ddot_ema = 0.0;
        continue;
      }
      if (!n_valid || n.dot(st.last_normal) < 0.0) {
        // Latch previous normal against EPA medial-axis flips.
        n = st.last_normal;
      } else {
        st.last_normal = n;
      }
    } else {
      if (n_valid) {
        st.last_normal = n;
        st.has_valid_normal = true;
      } else if (st.has_valid_normal) {
        n = st.last_normal;
      } else {
        st.has_prev_dist = true;
        st.prev_dist = d;
        st.was_inside = false;
        st.ddot_ema = 0.0;
        continue;
      }
    }

    if (d >= cfg.margin_m) {
      st.has_prev_dist = true;
      st.prev_dist = d;
      st.ddot_ema = 0.0;
      st.was_inside = false;
      continue;
    }

    ++status.active_pair_count;
    if (st.has_prev_dist && dt_valid) {
      // On entry from outside the margin, clamp prev_dist to margin_m so large initial jumps
      // never synthesize a huge fake approaching velocity spike; immediately zero EMA when receding.
      const double ref_prev = st.was_inside ? st.prev_dist : std::min(st.prev_dist, cfg.margin_m);
      const double raw_ddot = (d - ref_prev) / dt_s;
      if (raw_ddot >= 0.0) {
        st.ddot_ema = 0.0;
      } else if (!st.was_inside) {
        st.ddot_ema = raw_ddot;
      } else {
        st.ddot_ema = alpha * raw_ddot + (1.0 - alpha) * st.ddot_ema;
      }
    } else {
      st.ddot_ema = 0.0;
    }
    st.has_prev_dist = true;
    st.prev_dist = d;
    st.was_inside = true;

    // Penetration depth capped at margin_m so force saturates at k*margin_m + damping <= max_pair_force_n.
    const double delta = std::min(cfg.margin_m - d, cfg.margin_m);
    const double ratio = delta * inv_margin;
    const double f_spring = cfg.stiffness_n_per_m * delta * ratio;
    const double approach_speed = std::max(0.0, -st.ddot_ema);
    const double f_damp = cfg.damping_ns_per_m * approach_speed * ratio;
    const double force = std::min(f_spring + f_damp, cfg.max_pair_force_n);
    if (force <= 0.0 || !std::isfinite(force)) {
      continue;
    }

    const Eigen::Vector3d f_vec = force * n;  // Force on o2 (+F*n), force on o1 (-F*n)
    const auto j1 = geom_model_.geometryObjects[cp.first].parentJoint;
    const auto j2 = geom_model_.geometryObjects[cp.second].parentJoint;
    const Eigen::Vector3d p1 = res.nearest_points[0];
    const Eigen::Vector3d p2 = res.nearest_points[1];
    if (!p1.allFinite() || !p2.allFinite()) {
      throw std::runtime_error("coal distance returned non-finite witness points");
    }

    // Point Jacobian transpose times force: (J_lin - [p - o]_x J_ang)^T f = J^T [f; (p - o) x f].
    if (j2 > 0U) {
      J2_.setZero();
      pinocchio::getJointJacobian(model_, data_, j2, pinocchio::LOCAL_WORLD_ALIGNED, J2_);
      const Eigen::Vector3d r2 = p2 - data_.oMi[j2].translation();
      Eigen::Matrix<double, 6, 1> w2;
      w2.head<3>() = f_vec;
      w2.tail<3>() = r2.cross(f_vec);
      tau_out_.noalias() += J2_.transpose() * w2;
    }
    if (j1 > 0U) {
      J1_.setZero();
      pinocchio::getJointJacobian(model_, data_, j1, pinocchio::LOCAL_WORLD_ALIGNED, J1_);
      const Eigen::Vector3d r1 = p1 - data_.oMi[j1].translation();
      const Eigen::Vector3d f1 = -f_vec;
      Eigen::Matrix<double, 6, 1> w1;
      w1.head<3>() = f1;
      w1.tail<3>() = r1.cross(f1);
      tau_out_.noalias() += J1_.transpose() * w1;
    }
  }

  if (status_out != nullptr) {
    *status_out = status;
  }
  return tau_out_;
}

}  // namespace robot_dynamics
