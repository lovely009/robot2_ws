#include "robot_dynamics/trajectory_impedance.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>

namespace robot_dynamics {

TrajectoryImpedanceResult trajectory_impedance_feedforward(
    const std::vector<TrajectoryImpedancePoint> & points,
    const TrajectoryImpedanceParameters & parameters) {
  TrajectoryImpedanceResult result;
  result.effort_delta_nm.assign(points.size(), 0.0);

  // 功能关闭：不改变原有动作库前馈力矩。
  if (!parameters.enabled) {
    return result;
  }

  const double limit = parameters.spring_torque_limit_nm;
  if (!std::isfinite(limit) || limit < 0.0) {
    throw std::invalid_argument(
        "trajectory_impedance: spring_torque_limit_nm must be finite and nonnegative");
  }

  // 每台电机独立计算，不改变其他电机的参数，不改变动作时间轴。
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto & point = points[i];
    if (!std::isfinite(point.target_position_rad) ||
        !std::isfinite(point.actual_position_rad) ||
        !std::isfinite(point.kp_nm_per_rad) ||
        point.kp_nm_per_rad < 0.0) {
      throw std::invalid_argument(
          "trajectory_impedance: invalid input for motor_id " +
          std::to_string(point.motor_id));
    }

    // 1. 当前时刻的目标角度与实际角度之差 [rad]。
    const double error =
        point.target_position_rad - point.actual_position_rad;

    // 2. 电机原本的 MIT 位置弹簧力矩 [Nm]。
    const double spring_torque = point.kp_nm_per_rad * error;
    if (!std::isfinite(error) || !std::isfinite(spring_torque)) {
      throw std::invalid_argument(
          "trajectory_impedance: nonfinite spring torque for motor_id " +
          std::to_string(point.motor_id));
    }

    // 3. 只限制弹簧项，不限制原有重力前馈或速度阻尼项。
    const double limited_torque =
        std::clamp(spring_torque, -limit, limit);

    // 4. 反向抵消超限部分；误差未超限时修正量为零。
    //    由外部统一叠加到本周期原始 TFF，而非上周期修正后的 TFF。
    result.effort_delta_nm[i] = limited_torque - spring_torque;
  }

  return result;
}

}  // namespace robot_dynamics
