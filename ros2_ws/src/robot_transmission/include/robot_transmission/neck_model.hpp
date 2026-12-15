#pragma once

#include <array>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include "robot_transmission/model.hpp"

namespace robot_transmission {

// 独立颈部 RBF 传动模型，直接从 models/<model>/config/neck.yaml 加载。
class NeckModel {
public:
  static NeckModel load(const std::string &neck_file);
  ~NeckModel();
  NeckModel(NeckModel &&) noexcept;
  NeckModel &operator=(NeckModel &&) noexcept;
  NeckModel(const NeckModel &) = delete;
  NeckModel &operator=(const NeckModel &) = delete;

  const std::vector<std::string> &servo_names() const;
  const std::vector<int> &servo_ids() const;
  const std::vector<std::string> &joint_names() const;
  double raw_center() const noexcept;
  double raw_per_rev() const noexcept;
  int raw_min() const noexcept;
  int raw_max() const noexcept;
  double current_scale_a() const noexcept;

  AxisMap actuator_to_joint(const AxisMap &actuators) const;
  AxisMap joint_to_actuator(const AxisMap &joints) const;
  std::map<std::string, double> raw_to_joint_positions(
      const std::array<int, 8> &position_raw) const;
  std::array<int, 8> joint_positions_to_raw(
      const std::map<std::string, double> &joint_positions) const;

private:
  struct Impl;
  explicit NeckModel(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

}  // namespace robot_transmission
