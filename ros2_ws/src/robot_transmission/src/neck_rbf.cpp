#include "robot_transmission/neck_rbf.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>

namespace robot_transmission {
namespace {

constexpr double kSingularityTol = 1e-10;
const double kPi = std::acos(-1.0);
const double kRadToDeg = 180.0 / kPi;
const double kDegToRad = kPi / 180.0;

void require(bool ok, const std::string &reason) {
  if (!ok) {
    throw std::invalid_argument("neck rbf: " + reason);
  }
}

double ensure_finite(double value, const char *label) {
  require(std::isfinite(value), std::string("nonfinite ") + label);
  return value;
}

std::vector<double> parse_doubles(const std::string &text, std::size_t count) {
  std::istringstream stream(text);
  std::vector<double> result(count);
  for (double &v : result) {
    require(bool(stream >> v) && std::isfinite(v), "invalid numeric parameter");
  }
  stream >> std::ws;
  require(stream.eof(), "trailing numeric parameter data");
  return result;
}

std::vector<double> parse_all_doubles(const std::string &text) {
  std::istringstream stream(text);
  std::vector<double> result;
  std::string token;
  while (stream >> token) {
    std::istringstream item(token);
    double v = 0.0;
    require(bool(item >> v) && std::isfinite(v), "invalid numeric parameter");
    item >> std::ws;
    require(item.eof(), "invalid numeric parameter");
    result.push_back(v);
  }
  return result;
}

std::array<double, 3> solve_3x3(std::array<std::array<double, 3>, 3> a,
                                std::array<double, 3> b) {
  for (std::size_t col = 0; col < 3; ++col) {
    std::size_t pivot = col;
    double best = std::abs(a[col][col]);
    for (std::size_t row = col + 1; row < 3; ++row) {
      const double candidate = std::abs(a[row][col]);
      if (candidate > best) {
        best = candidate;
        pivot = row;
      }
    }
    require(best > kSingularityTol, "singular 3x3 Jacobian matrix");
    if (pivot != col) {
      std::swap(a[pivot], a[col]);
      std::swap(b[pivot], b[col]);
    }
    const double diag = a[col][col];
    for (std::size_t row = col + 1; row < 3; ++row) {
      const double factor = a[row][col] / diag;
      for (std::size_t k = col; k < 3; ++k) {
        a[row][k] -= factor * a[col][k];
      }
      b[row] -= factor * b[col];
    }
  }
  std::array<double, 3> x{};
  for (int row = 2; row >= 0; --row) {
    double sum = b[static_cast<std::size_t>(row)];
    for (std::size_t col = static_cast<std::size_t>(row + 1); col < 3; ++col) {
      sum -= a[static_cast<std::size_t>(row)][col] * x[col];
    }
    x[static_cast<std::size_t>(row)] = sum / a[static_cast<std::size_t>(row)][static_cast<std::size_t>(row)];
    ensure_finite(x[static_cast<std::size_t>(row)], "linear solve result");
  }
  return x;
}

template <class Handle, std::size_t N>
std::vector<Handle> bind_handles(const std::vector<Handle> &handles,
                                 const std::array<std::string, N> &names) {
  require(handles.size() == N * 3U, "incomplete P/V/E handle set");
  std::vector<Handle> result;
  result.reserve(N * 3U);
  const std::array<std::string, 3> interfaces{"position", "velocity", "effort"};
  for (std::size_t i = 0; i < N; ++i) {
    for (std::size_t k = 0; k < 3U; ++k) {
      std::size_t count = 0;
      const std::string expected = names[i] + "/" + interfaces[k];
      for (const auto &h : handles) {
        if (h.get_name() == expected) {
          require(bool(h), "null handle");
          result.push_back(h);
          ++count;
        }
      }
      require(count == 1U, "missing or duplicate handle: " + expected);
    }
  }
  return result;
}

}  // namespace

NeckRbfTransmission::NeckRbfTransmission(const hardware_interface::TransmissionInfo &info) {
  require(info.actuators.size() == kActuators && info.joints.size() == kJoints,
          "requires 8 actuators and 3 joints");

  std::set<std::string> seen_actuators;
  for (std::size_t i = 0; i < kActuators; ++i) {
    actuator_signs_[i] = info.actuators[i].mechanical_reduction;
    require(actuator_signs_[i] == 1.0 || actuator_signs_[i] == -1.0,
            "actuator reduction must be +1 or -1");
    actuator_names_[i] = info.actuators[i].name;
    require(!actuator_names_[i].empty() && seen_actuators.insert(actuator_names_[i]).second,
            "invalid or duplicate actuator name");
  }

  std::set<std::string> seen_joints;
  for (std::size_t j = 0; j < kJoints; ++j) {
    require(info.joints[j].mechanical_reduction == 1.0 && info.joints[j].offset == 0.0,
            "joint reduction/offset unsupported");
    joint_names_[j] = info.joints[j].name;
    require(!joint_names_[j].empty() && seen_joints.insert(joint_names_[j]).second,
            "invalid or duplicate joint name");
  }

  const std::set<std::string> required_keys{
    "sigma", "centers", "weights", "linear",
    "joint_to_rbf_index", "joint_signs", "rot_min_deg", "rot_max_deg"
  };
  const std::set<std::string> allowed_keys{
    "sigma", "centers", "weights", "linear",
    "joint_to_rbf_index", "joint_signs", "rot_min_deg", "rot_max_deg",
    "raw_center", "raw_per_rad", "raw_min", "raw_max",
    "rot_margin_deg", "max_inverse_residual_raw"
  };

  for (const auto &key : required_keys) {
    require(info.parameters.count(key) == 1U, "missing required parameter " + key);
  }
  for (const auto &[key, value] : info.parameters) {
    (void)value;
    require(allowed_keys.count(key) == 1U, "unknown parameter " + key);
  }

  sigma_ = parse_doubles(info.parameters.at("sigma"), 1U)[0];
  require(sigma_ > 0.0, "sigma must be positive");
  denom_ = ensure_finite(2.0 * sigma_ * sigma_, "denom");
  require(denom_ > 0.0, "denom underflow");

  const auto raw_centers = parse_all_doubles(info.parameters.at("centers"));
  require(!raw_centers.empty() && (raw_centers.size() % kJoints) == 0U,
          "centers must contain a positive multiple of 3 values");
  const std::size_t num_centers = raw_centers.size() / kJoints;
  centers_.resize(num_centers);
  for (std::size_t c = 0; c < num_centers; ++c) {
    for (std::size_t a = 0; a < kJoints; ++a) {
      centers_[c][a] = raw_centers[c * kJoints + a];
    }
  }

  const auto raw_weights = parse_doubles(info.parameters.at("weights"), num_centers * kActuators);
  weights_.resize(num_centers);
  for (std::size_t c = 0; c < num_centers; ++c) {
    for (std::size_t s = 0; s < kActuators; ++s) {
      weights_[c][s] = raw_weights[c * kActuators + s];
    }
  }

  const auto raw_linear = parse_doubles(info.parameters.at("linear"), 4U * kActuators);
  for (std::size_t r = 0; r < 4U; ++r) {
    for (std::size_t s = 0; s < kActuators; ++s) {
      linear_[r][s] = raw_linear[r * kActuators + s];
    }
  }

  const auto idx_vals = parse_doubles(info.parameters.at("joint_to_rbf_index"), kJoints);
  std::set<std::size_t> used_rbf;
  for (std::size_t j = 0; j < kJoints; ++j) {
    const double rounded = std::round(idx_vals[j]);
    require(std::abs(idx_vals[j] - rounded) <= 1e-9 && rounded >= 0.0 && rounded <= 2.0,
            "joint_to_rbf_index entries must be integers in {0,1,2}");
    joint_to_rbf_index_[j] = static_cast<std::size_t>(rounded);
    require(used_rbf.insert(joint_to_rbf_index_[j]).second,
            "joint_to_rbf_index must be a permutation of {0,1,2}");
  }

  const auto sign_vals = parse_doubles(info.parameters.at("joint_signs"), kJoints);
  for (std::size_t j = 0; j < kJoints; ++j) {
    require(sign_vals[j] == 1.0 || sign_vals[j] == -1.0, "joint_signs must be +1 or -1");
    joint_signs_[j] = sign_vals[j];
  }

  const auto rmin = parse_doubles(info.parameters.at("rot_min_deg"), kJoints);
  const auto rmax = parse_doubles(info.parameters.at("rot_max_deg"), kJoints);
  for (std::size_t a = 0; a < kJoints; ++a) {
    require(rmin[a] < rmax[a], "rot_min_deg must be less than rot_max_deg");
    rot_min_deg_[a] = rmin[a];
    rot_max_deg_[a] = rmax[a];
  }

  raw_per_rad_ = 4096.0 / (2.0 * kPi);
  if (info.parameters.count("raw_center")) {
    raw_center_ = parse_doubles(info.parameters.at("raw_center"), 1U)[0];
  }
  if (info.parameters.count("raw_per_rad")) {
    raw_per_rad_ = parse_doubles(info.parameters.at("raw_per_rad"), 1U)[0];
    require(raw_per_rad_ > 0.0, "raw_per_rad must be positive");
  }
  if (info.parameters.count("raw_min")) {
    raw_min_ = parse_doubles(info.parameters.at("raw_min"), 1U)[0];
  }
  if (info.parameters.count("raw_max")) {
    raw_max_ = parse_doubles(info.parameters.at("raw_max"), 1U)[0];
  }
  require(raw_min_ < raw_max_, "raw_min must be less than raw_max");
  if (info.parameters.count("rot_margin_deg")) {
    rot_margin_deg_ = parse_doubles(info.parameters.at("rot_margin_deg"), 1U)[0];
    require(rot_margin_deg_ >= 0.0, "rot_margin_deg must be non-negative");
  }
  if (info.parameters.count("max_inverse_residual_raw")) {
    max_inverse_residual_raw_ =
      parse_doubles(info.parameters.at("max_inverse_residual_raw"), 1U)[0];
    require(max_inverse_residual_raw_ > 0.0, "max_inverse_residual_raw must be positive");
  }

  // 预计算零位响应与 (J0^T J0)^-1 J0^T 线性初值映射，确保 LM 反解无状态且稳定。
  std::array<std::array<double, kJoints>, kActuators> j0{};
  evaluate_raw({0.0, 0.0, 0.0}, f0_, &j0);

  std::array<std::array<double, kJoints>, kJoints> h0{};
  for (std::size_t a = 0; a < kJoints; ++a) {
    for (std::size_t b = 0; b < kJoints; ++b) {
      double acc = 0.0;
      for (std::size_t s = 0; s < kActuators; ++s) {
        acc += j0[s][a] * j0[s][b];
      }
      h0[a][b] = acc;
    }
  }
  for (std::size_t s = 0; s < kActuators; ++s) {
    const std::array<double, 3> rhs{j0[s][0], j0[s][1], j0[s][2]};
    const auto col = solve_3x3(h0, rhs);
    for (std::size_t a = 0; a < kJoints; ++a) {
      l_pinv_[a][s] = col[a];
    }
  }
}

void NeckRbfTransmission::configure(
  const std::vector<transmission_interface::JointHandle> &joints,
  const std::vector<transmission_interface::ActuatorHandle> &actuators) {
  configured_ = false;
  auto j = bind_handles(joints, joint_names_);
  auto a = bind_handles(actuators, actuator_names_);
  joints_ = std::move(j);
  actuators_ = std::move(a);
  configured_ = true;
}

void NeckRbfTransmission::evaluate_raw(
  const std::array<double, kJoints> &rot_deg,
  std::array<double, kActuators> &out_raw,
  std::array<std::array<double, kJoints>, kActuators> *out_jac) const {
  for (std::size_t s = 0; s < kActuators; ++s) {
    out_raw[s] = linear_[0][s]
      + rot_deg[0] * linear_[1][s]
      + rot_deg[1] * linear_[2][s]
      + rot_deg[2] * linear_[3][s];
    if (out_jac != nullptr) {
      (*out_jac)[s][0] = linear_[1][s];
      (*out_jac)[s][1] = linear_[2][s];
      (*out_jac)[s][2] = linear_[3][s];
    }
  }
  for (std::size_t c = 0; c < centers_.size(); ++c) {
    const double d0 = rot_deg[0] - centers_[c][0];
    const double d1 = rot_deg[1] - centers_[c][1];
    const double d2 = rot_deg[2] - centers_[c][2];
    const double phi = std::exp(-(d0 * d0 + d1 * d1 + d2 * d2) / denom_);
    for (std::size_t s = 0; s < kActuators; ++s) {
      const double w = weights_[c][s];
      out_raw[s] += phi * w;
      if (out_jac != nullptr) {
        const double factor = phi * (-2.0 / denom_) * w;
        (*out_jac)[s][0] += factor * d0;
        (*out_jac)[s][1] += factor * d1;
        (*out_jac)[s][2] += factor * d2;
      }
    }
  }
}

void NeckRbfTransmission::build_joint_jacobian(
  const std::array<std::array<double, kJoints>, kActuators> &j_raw_rot,
  std::array<std::array<double, kJoints>, kActuators> &out_j) const {
  const double unit_scale = kRadToDeg / raw_per_rad_;
  for (std::size_t s = 0; s < kActuators; ++s) {
    for (std::size_t j = 0; j < kJoints; ++j) {
      out_j[s][j] = actuator_signs_[s] * unit_scale
        * j_raw_rot[s][joint_to_rbf_index_[j]] * joint_signs_[j];
    }
  }
}

std::array<double, NeckRbfTransmission::kJoints>
NeckRbfTransmission::solve_inverse_rot(
  const std::array<double, kActuators> &target_raw) const {
  std::array<double, kJoints> rot{};
  for (std::size_t a = 0; a < kJoints; ++a) {
    double acc = 0.0;
    for (std::size_t s = 0; s < kActuators; ++s) {
      acc += l_pinv_[a][s] * (target_raw[s] - f0_[s]);
    }
    rot[a] = std::clamp(acc, rot_min_deg_[a] - rot_margin_deg_,
                        rot_max_deg_[a] + rot_margin_deg_);
  }

  std::array<double, kActuators> f{};
  std::array<std::array<double, kJoints>, kActuators> jac{};
  evaluate_raw(rot, f, &jac);
  auto compute_cost = [&](const std::array<double, kActuators> &vals) {
    double sum_sq = 0.0;
    for (std::size_t s = 0; s < kActuators; ++s) {
      const double r = vals[s] - target_raw[s];
      sum_sq += r * r;
    }
    return 0.5 * sum_sq;
  };

  double cost = compute_cost(f);
  double lambda = 1e-3;
  for (int iter = 0; iter < 25; ++iter) {
    std::array<std::array<double, 3>, 3> h{};
    std::array<double, 3> g{};
    for (std::size_t a = 0; a < kJoints; ++a) {
      double g_acc = 0.0;
      for (std::size_t s = 0; s < kActuators; ++s) {
        g_acc += jac[s][a] * (f[s] - target_raw[s]);
      }
      g[a] = -g_acc;
      for (std::size_t b = 0; b < kJoints; ++b) {
        double h_acc = 0.0;
        for (std::size_t s = 0; s < kActuators; ++s) {
          h_acc += jac[s][a] * jac[s][b];
        }
        h[a][b] = h_acc;
      }
    }
    for (std::size_t a = 0; a < kJoints; ++a) {
      h[a][a] += lambda * std::max(h[a][a], 1e-6);
    }

    const auto delta = solve_3x3(h, g);
    std::array<double, kJoints> cand{};
    double max_step = 0.0;
    for (std::size_t a = 0; a < kJoints; ++a) {
      const double soft_lo = rot_min_deg_[a] - 2.0 * rot_margin_deg_ - 10.0;
      const double soft_hi = rot_max_deg_[a] + 2.0 * rot_margin_deg_ + 10.0;
      cand[a] = std::clamp(rot[a] + delta[a], soft_lo, soft_hi);
      max_step = std::max(max_step, std::abs(delta[a]));
    }

    std::array<double, kActuators> f_cand{};
    std::array<std::array<double, kJoints>, kActuators> jac_cand{};
    evaluate_raw(cand, f_cand, &jac_cand);
    const double cand_cost = compute_cost(f_cand);
    if (cand_cost <= cost) {
      rot = cand;
      f = f_cand;
      jac = jac_cand;
      cost = cand_cost;
      lambda = std::max(1e-9, lambda * 0.3);
      if (max_step < 1e-7) {
        break;
      }
    } else {
      lambda *= 10.0;
      if (lambda > 1e9) {
        break;
      }
    }
  }

  evaluate_raw(rot, f, nullptr);
  double sum_sq = 0.0;
  for (std::size_t s = 0; s < kActuators; ++s) {
    const double r = f[s] - target_raw[s];
    sum_sq += r * r;
  }
  const double rms = std::sqrt(sum_sq / static_cast<double>(kActuators));
  require(std::isfinite(rms) && rms <= max_inverse_residual_raw_,
          "actuator pose deviates too far from RBF manifold");
  for (std::size_t a = 0; a < kJoints; ++a) {
    ensure_finite(rot[a], "solved rot_deg");
    require(rot[a] >= rot_min_deg_[a] - rot_margin_deg_
            && rot[a] <= rot_max_deg_[a] + rot_margin_deg_,
            "solved neck angle outside calibrated RBF domain");
  }
  return rot;
}

void NeckRbfTransmission::joint_to_actuator() {
  require(configured_, "handles not configured");
  std::array<Axis, kJoints> j_in{};
  for (std::size_t j = 0; j < kJoints; ++j) {
    j_in[j] = Axis(
      ensure_finite(joints_[3U * j].get_value(), "joint position"),
      ensure_finite(joints_[3U * j + 1U].get_value(), "joint velocity"),
      ensure_finite(joints_[3U * j + 2U].get_value(), "joint effort"));
  }

  std::array<double, kJoints> rot_deg{};
  for (std::size_t j = 0; j < kJoints; ++j) {
    const std::size_t rbf_idx = joint_to_rbf_index_[j];
    const double deg = j_in[j].position * joint_signs_[j] * kRadToDeg;
    require(deg >= rot_min_deg_[rbf_idx] - rot_margin_deg_
            && deg <= rot_max_deg_[rbf_idx] + rot_margin_deg_,
            "joint target outside calibrated RBF range");
    rot_deg[rbf_idx] = deg;
  }

  std::array<double, kActuators> raw{};
  std::array<std::array<double, kJoints>, kActuators> j_raw_rot{};
  evaluate_raw(rot_deg, raw, &j_raw_rot);

  std::array<std::array<double, kJoints>, kActuators> j_mat{};
  build_joint_jacobian(j_raw_rot, j_mat);

  std::array<std::array<double, 3>, 3> jtj{};
  for (std::size_t a = 0; a < kJoints; ++a) {
    for (std::size_t b = 0; b < kJoints; ++b) {
      double acc = 0.0;
      for (std::size_t s = 0; s < kActuators; ++s) {
        acc += j_mat[s][a] * j_mat[s][b];
      }
      jtj[a][b] = acc;
    }
  }
  const std::array<double, 3> q_eff{j_in[0].effort, j_in[1].effort, j_in[2].effort};
  const auto min_norm_x = solve_3x3(jtj, q_eff);

  std::array<Axis, kActuators> out{};
  for (std::size_t s = 0; s < kActuators; ++s) {
    const double clamped_raw = std::clamp(raw[s], raw_min_, raw_max_);
    const double a_pos = actuator_signs_[s] * (clamped_raw - raw_center_) / raw_per_rad_;
    double a_vel = 0.0;
    double a_eff = 0.0;
    for (std::size_t j = 0; j < kJoints; ++j) {
      a_vel += j_mat[s][j] * j_in[j].velocity;
      a_eff += j_mat[s][j] * min_norm_x[j];
    }
    out[s] = Axis(
      ensure_finite(a_pos, "actuator position"),
      ensure_finite(a_vel, "actuator velocity"),
      ensure_finite(a_eff, "actuator effort"));
  }

  for (std::size_t s = 0; s < kActuators; ++s) {
    actuators_[3U * s].set_value(out[s].position);
    actuators_[3U * s + 1U].set_value(out[s].velocity);
    actuators_[3U * s + 2U].set_value(out[s].effort);
  }
}

void NeckRbfTransmission::actuator_to_joint() {
  require(configured_, "handles not configured");
  std::array<Axis, kActuators> a_in{};
  std::array<double, kActuators> target_raw{};
  for (std::size_t s = 0; s < kActuators; ++s) {
    a_in[s] = Axis(
      ensure_finite(actuators_[3U * s].get_value(), "actuator position"),
      ensure_finite(actuators_[3U * s + 1U].get_value(), "actuator velocity"),
      ensure_finite(actuators_[3U * s + 2U].get_value(), "actuator effort"));
    target_raw[s] = raw_center_ + actuator_signs_[s] * a_in[s].position * raw_per_rad_;
  }

  const auto rot_deg = solve_inverse_rot(target_raw);

  std::array<double, kActuators> f{};
  std::array<std::array<double, kJoints>, kActuators> j_raw_rot{};
  evaluate_raw(rot_deg, f, &j_raw_rot);
  std::array<std::array<double, kJoints>, kActuators> j_mat{};
  build_joint_jacobian(j_raw_rot, j_mat);

  std::array<std::array<double, 3>, 3> jtj{};
  std::array<double, 3> jtv{};
  for (std::size_t j = 0; j < kJoints; ++j) {
    double v_acc = 0.0;
    for (std::size_t s = 0; s < kActuators; ++s) {
      v_acc += j_mat[s][j] * a_in[s].velocity;
    }
    jtv[j] = v_acc;
    for (std::size_t k = 0; k < kJoints; ++k) {
      double h_acc = 0.0;
      for (std::size_t s = 0; s < kActuators; ++s) {
        h_acc += j_mat[s][j] * j_mat[s][k];
      }
      jtj[j][k] = h_acc;
    }
  }
  const auto q_vel = solve_3x3(jtj, jtv);

  std::array<Axis, kJoints> out{};
  for (std::size_t j = 0; j < kJoints; ++j) {
    const double q_pos = rot_deg[joint_to_rbf_index_[j]] * kDegToRad * joint_signs_[j];
    double q_eff = 0.0;
    for (std::size_t s = 0; s < kActuators; ++s) {
      q_eff += j_mat[s][j] * a_in[s].effort;
    }
    out[j] = Axis(
      ensure_finite(q_pos, "joint position"),
      ensure_finite(q_vel[j], "joint velocity"),
      ensure_finite(q_eff, "joint effort"));
  }

  for (std::size_t j = 0; j < kJoints; ++j) {
    joints_[3U * j].set_value(out[j].position);
    joints_[3U * j + 1U].set_value(out[j].velocity);
    joints_[3U * j + 2U].set_value(out[j].effort);
  }
}

std::shared_ptr<transmission_interface::Transmission>
NeckRbfTransmissionLoader::load(const hardware_interface::TransmissionInfo &info) {
  return std::make_shared<NeckRbfTransmission>(info);
}

}  // namespace robot_transmission
