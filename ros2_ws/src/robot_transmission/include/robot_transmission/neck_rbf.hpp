#pragma once

#include <array>
#include <cstddef>
#include <hardware_interface/hardware_info.hpp>
#include <memory>
#include <string>
#include <transmission_interface/transmission_loader.hpp>
#include "robot_transmission/model.hpp"

namespace robot_transmission {

class NeckRbfTransmission : public transmission_interface::Transmission {
public:
  explicit NeckRbfTransmission(const hardware_interface::TransmissionInfo &info);
  void configure(const std::vector<transmission_interface::JointHandle> &joints,
                 const std::vector<transmission_interface::ActuatorHandle> &actuators) override;
  void actuator_to_joint() override;
  void joint_to_actuator() override;
  std::size_t num_actuators() const override { return kActuators; }
  std::size_t num_joints() const override { return kJoints; }

private:
  static constexpr std::size_t kActuators = 8;
  static constexpr std::size_t kJoints = 3;
  static constexpr std::size_t kCenters = 7;

  double sigma_{0.0};
  double denom_{0.0};
  double raw_center_{2048.0};
  double raw_per_rad_{0.0};
  double raw_min_{0.0};
  double raw_max_{4095.0};
  double rot_margin_deg_{5.0};
  double max_inverse_residual_raw_{250.0};

  std::array<std::array<double, kJoints>, kCenters> centers_{};
  std::array<std::array<double, kActuators>, kCenters> weights_{};
  std::array<std::array<double, kActuators>, 4> linear_{};
  std::array<std::size_t, kJoints> joint_to_rbf_index_{};
  std::array<double, kJoints> joint_signs_{};
  std::array<double, kActuators> actuator_signs_{};
  std::array<double, kJoints> rot_min_deg_{};
  std::array<double, kJoints> rot_max_deg_{};

  std::array<double, kActuators> f0_{};
  std::array<std::array<double, kActuators>, kJoints> l_pinv_{};

  std::array<std::string, kActuators> actuator_names_{};
  std::array<std::string, kJoints> joint_names_{};
  std::vector<transmission_interface::JointHandle> joints_{};
  std::vector<transmission_interface::ActuatorHandle> actuators_{};
  bool configured_{false};

  void evaluate_raw(const std::array<double, kJoints> &rot_deg,
                    std::array<double, kActuators> &out_raw,
                    std::array<std::array<double, kJoints>, kActuators> *out_jac) const;
  void build_joint_jacobian(const std::array<std::array<double, kJoints>, kActuators> &j_raw_rot,
                            std::array<std::array<double, kJoints>, kActuators> &out_j) const;
  std::array<double, kJoints> solve_inverse_rot(const std::array<double, kActuators> &target_raw) const;
};

class NeckRbfTransmissionLoader : public transmission_interface::TransmissionLoader {
public:
  std::shared_ptr<transmission_interface::Transmission> load(
    const hardware_interface::TransmissionInfo &info) override;
};

}  // namespace robot_transmission
