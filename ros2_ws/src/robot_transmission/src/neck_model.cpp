#include "robot_transmission/neck_model.hpp"
#include "robot_transmission/neck_rbf.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <utility>
#include <yaml-cpp/yaml.h>
#include <hardware_interface/hardware_info.hpp>
#include <transmission_interface/handle.hpp>

namespace robot_transmission {
namespace {

constexpr std::size_t kNeckServos = 8;
constexpr std::size_t kNeckJoints = 3;
const double kTwoPi = 2.0 * std::acos(-1.0);

bool axis_finite(const Axis &a) {
  return std::isfinite(a.position) && std::isfinite(a.velocity) && std::isfinite(a.effort);
}

std::vector<double> parse_numbers(const YAML::Node &node, const char *key,
                                  std::size_t expected, double fallback, bool nonzero) {
  std::vector<double> result(expected, fallback);
  if (node[key]) {
    result = node[key].as<std::vector<double>>();
  }
  if (result.size() != expected) {
    throw std::invalid_argument(std::string("neck.yaml: ") + key + " length mismatch");
  }
  for (double v : result) {
    if (!std::isfinite(v) || (nonzero && v == 0.0)) {
      throw std::invalid_argument(std::string("neck.yaml: ") + key + " invalid numeric value");
    }
  }
  return result;
}

}  // namespace

struct NeckModel::Impl {
  std::vector<std::string> servo_names;
  std::vector<int> servo_ids;
  std::vector<std::string> joint_names;
  double raw_center{2048.0};
  double raw_per_rev{4096.0};
  int raw_min{0};
  int raw_max{4095};
  double current_scale_a{0.0065};

  std::unique_ptr<NeckRbfTransmission> transmission;
  std::array<Axis, kNeckServos> actuators{};
  std::array<Axis, kNeckJoints> joints{};

  void configure() {
    std::vector<transmission_interface::ActuatorHandle> a;
    std::vector<transmission_interface::JointHandle> j;
    a.reserve(kNeckServos * 3U);
    j.reserve(kNeckJoints * 3U);
    for (std::size_t i = 0; i < kNeckServos; ++i) {
      const auto name = "actuator_" + std::to_string(1000000 + i);
      a.emplace_back(name, "position", &actuators[i].position);
      a.emplace_back(name, "velocity", &actuators[i].velocity);
      a.emplace_back(name, "effort", &actuators[i].effort);
    }
    for (std::size_t i = 0; i < kNeckJoints; ++i) {
      const auto name = "joint_" + std::to_string(1000000 + i);
      j.emplace_back(name, "position", &joints[i].position);
      j.emplace_back(name, "velocity", &joints[i].velocity);
      j.emplace_back(name, "effort", &joints[i].effort);
    }
    transmission->configure(j, a);
  }
};

NeckModel::NeckModel(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
NeckModel::~NeckModel() = default;
NeckModel::NeckModel(NeckModel &&) noexcept = default;
NeckModel &NeckModel::operator=(NeckModel &&) noexcept = default;

NeckModel NeckModel::load(const std::string &neck_file) {
  auto root = YAML::LoadFile(neck_file);
  auto neck = root["neck"];
  if (!neck || !neck.IsMap()) {
    throw std::invalid_argument("neck.yaml requires top-level 'neck' mapping");
  }
  auto impl = std::make_unique<Impl>();

  if (neck["raw_center"]) impl->raw_center = neck["raw_center"].as<double>();
  if (neck["raw_per_rev"]) impl->raw_per_rev = neck["raw_per_rev"].as<double>();
  if (neck["raw_min"]) impl->raw_min = neck["raw_min"].as<int>();
  if (neck["raw_max"]) impl->raw_max = neck["raw_max"].as<int>();
  if (neck["current_scale_a"]) impl->current_scale_a = neck["current_scale_a"].as<double>();
  if (!std::isfinite(impl->raw_center) || !std::isfinite(impl->raw_per_rev) ||
      impl->raw_per_rev <= 0.0 || impl->raw_min >= impl->raw_max ||
      !std::isfinite(impl->current_scale_a) || impl->current_scale_a <= 0.0) {
    throw std::invalid_argument("neck.yaml invalid raw scaling parameters");
  }

  auto servos = neck["servos"];
  if (!servos || !servos.IsSequence() || servos.size() != kNeckServos) {
    throw std::invalid_argument("neck.yaml requires 8 entries in neck.servos");
  }
  std::set<std::string> seen_servos;
  std::set<int> seen_ids;
  for (const auto &entry : servos) {
    if (!entry.IsMap() || !entry["name"] || !entry["servo_id"]) {
      throw std::invalid_argument("neck.yaml servo entry requires name and servo_id");
    }
    const auto name = entry["name"].as<std::string>();
    const int sid = entry["servo_id"].as<int>();
    if (name.empty() || sid < 1 || sid > 8 ||
        !seen_servos.insert(name).second || !seen_ids.insert(sid).second) {
      throw std::invalid_argument("neck.yaml invalid or duplicate servo definition");
    }
    impl->servo_names.push_back(name);
    impl->servo_ids.push_back(sid);
  }

  auto tr = neck["transmission"];
  if (!tr || !tr.IsMap()) {
    throw std::invalid_argument("neck.yaml requires neck.transmission");
  }
  const auto tr_actuators = tr["actuators"].as<std::vector<std::string>>();
  const auto tr_joints = tr["joints"].as<std::vector<std::string>>();
  if (tr_actuators.size() != kNeckServos || tr_joints.size() != kNeckJoints) {
    throw std::invalid_argument("neck.yaml transmission requires 8 actuators and 3 joints");
  }
  if (tr_actuators != impl->servo_names) {
    throw std::invalid_argument("neck.yaml transmission.actuators must match neck.servos order");
  }
  impl->joint_names = tr_joints;

  const auto act_red = parse_numbers(tr, "actuator_reduction", kNeckServos, 1.0, true);
  const auto jnt_red = parse_numbers(tr, "joint_reduction", kNeckJoints, 1.0, true);
  const auto jnt_off = parse_numbers(tr, "joint_offset", kNeckJoints, 0.0, false);

  hardware_interface::TransmissionInfo info;
  info.name = tr["name"] ? tr["name"].as<std::string>() : "neck_rbf";
  info.type = tr["plugin"] ? tr["plugin"].as<std::string>() : "robot_transmission/NeckRbfTransmission";
  if (tr["parameters"] && tr["parameters"].IsMap()) {
    for (const auto &kv : tr["parameters"]) {
      info.parameters.emplace(kv.first.as<std::string>(), kv.second.as<std::string>());
    }
  }
  for (std::size_t i = 0; i < kNeckServos; ++i) {
    hardware_interface::ActuatorInfo a;
    a.name = "actuator_" + std::to_string(1000000 + i);
    a.role = "actuator" + std::to_string(i + 1);
    a.mechanical_reduction = act_red[i];
    info.actuators.push_back(a);
  }
  for (std::size_t i = 0; i < kNeckJoints; ++i) {
    hardware_interface::JointInfo j;
    j.name = "joint_" + std::to_string(1000000 + i);
    j.role = "joint" + std::to_string(i + 1);
    j.mechanical_reduction = jnt_red[i];
    j.offset = jnt_off[i];
    info.joints.push_back(j);
  }

  impl->transmission = std::make_unique<NeckRbfTransmission>(info);
  impl->configure();
  return NeckModel(std::move(impl));
}

const std::vector<std::string> &NeckModel::servo_names() const { return impl_->servo_names; }
const std::vector<int> &NeckModel::servo_ids() const { return impl_->servo_ids; }
const std::vector<std::string> &NeckModel::joint_names() const { return impl_->joint_names; }
double NeckModel::raw_center() const noexcept { return impl_->raw_center; }
double NeckModel::raw_per_rev() const noexcept { return impl_->raw_per_rev; }
int NeckModel::raw_min() const noexcept { return impl_->raw_min; }
int NeckModel::raw_max() const noexcept { return impl_->raw_max; }
double NeckModel::current_scale_a() const noexcept { return impl_->current_scale_a; }

AxisMap NeckModel::actuator_to_joint(const AxisMap &actuators) const {
  if (actuators.size() != kNeckServos) {
    throw std::invalid_argument("neck actuator_to_joint requires all 8 servos");
  }
  for (std::size_t i = 0; i < kNeckServos; ++i) {
    const auto it = actuators.find(impl_->servo_names[i]);
    if (it == actuators.end() || !axis_finite(it->second)) {
      throw std::invalid_argument("missing or nonfinite neck servo " + impl_->servo_names[i]);
    }
    impl_->actuators[i] = it->second;
  }
  std::fill(impl_->joints.begin(), impl_->joints.end(), Axis{});
  impl_->transmission->actuator_to_joint();
  AxisMap out;
  for (std::size_t i = 0; i < kNeckJoints; ++i) {
    if (!axis_finite(impl_->joints[i])) {
      throw std::invalid_argument("nonfinite neck joint output " + impl_->joint_names[i]);
    }
    out.emplace(impl_->joint_names[i], impl_->joints[i]);
  }
  return out;
}

AxisMap NeckModel::joint_to_actuator(const AxisMap &joints) const {
  if (joints.size() != kNeckJoints) {
    throw std::invalid_argument("neck joint_to_actuator requires all 3 joints");
  }
  for (std::size_t i = 0; i < kNeckJoints; ++i) {
    const auto it = joints.find(impl_->joint_names[i]);
    if (it == joints.end() || !axis_finite(it->second)) {
      throw std::invalid_argument("missing or nonfinite neck joint " + impl_->joint_names[i]);
    }
    impl_->joints[i] = it->second;
  }
  std::fill(impl_->actuators.begin(), impl_->actuators.end(), Axis{});
  impl_->transmission->joint_to_actuator();
  AxisMap out;
  for (std::size_t i = 0; i < kNeckServos; ++i) {
    if (!axis_finite(impl_->actuators[i])) {
      throw std::invalid_argument("nonfinite neck actuator output " + impl_->servo_names[i]);
    }
    out.emplace(impl_->servo_names[i], impl_->actuators[i]);
  }
  return out;
}

std::map<std::string, double> NeckModel::raw_to_joint_positions(
    const std::array<int, 8> &position_raw) const {
  const double rad_per_raw = kTwoPi / impl_->raw_per_rev;
  for (std::size_t i = 0; i < kNeckServos; ++i) {
    const int sid = impl_->servo_ids[i];
    const int raw = position_raw[static_cast<std::size_t>(sid - 1)];
    impl_->actuators[i] = Axis((static_cast<double>(raw) - impl_->raw_center) * rad_per_raw, 0.0, 0.0);
  }
  std::fill(impl_->joints.begin(), impl_->joints.end(), Axis{});
  impl_->transmission->actuator_to_joint();
  std::map<std::string, double> out;
  for (std::size_t i = 0; i < kNeckJoints; ++i) {
    if (!std::isfinite(impl_->joints[i].position)) {
      throw std::invalid_argument("nonfinite neck joint position " + impl_->joint_names[i]);
    }
    out.emplace(impl_->joint_names[i], impl_->joints[i].position);
  }
  return out;
}

std::array<int, 8> NeckModel::joint_positions_to_raw(
    const std::map<std::string, double> &joint_positions) const {
  for (std::size_t i = 0; i < kNeckJoints; ++i) {
    const auto it = joint_positions.find(impl_->joint_names[i]);
    if (it == joint_positions.end() || !std::isfinite(it->second)) {
      throw std::invalid_argument("missing or nonfinite neck joint target " + impl_->joint_names[i]);
    }
    impl_->joints[i] = Axis(it->second, 0.0, 0.0);
  }
  std::fill(impl_->actuators.begin(), impl_->actuators.end(), Axis{});
  impl_->transmission->joint_to_actuator();
  const double raw_per_rad = impl_->raw_per_rev / kTwoPi;
  std::array<int, 8> out{};
  for (std::size_t i = 0; i < kNeckServos; ++i) {
    const int sid = impl_->servo_ids[i];
    const double raw_f = impl_->raw_center + impl_->actuators[i].position * raw_per_rad;
    if (!std::isfinite(raw_f)) {
      throw std::invalid_argument("nonfinite neck raw target");
    }
    const int raw_i = static_cast<int>(std::llround(raw_f));
    out[static_cast<std::size_t>(sid - 1)] = std::clamp(raw_i, impl_->raw_min, impl_->raw_max);
  }
  return out;
}

}  // namespace robot_transmission
