#pragma once

#include <cstdint>
#include <vector>

namespace robot_dynamics {

// 当前控制周期内一台电机的最小输入视图。
// 调用方按 motor_id 匹配本周期目标指令与最新有效反馈。
// 角度必须使用相同的零点、方向和坐标系；Kp 为实际 MIT 指令的物理刚度。
struct TrajectoryImpedancePoint {
  std::uint16_t motor_id{0};
  double target_position_rad{0.0};  // 动作库当前目标角度 [rad]
  double actual_position_rad{0.0};  // 当前实际反馈角度 [rad]
  double kp_nm_per_rad{0.0};         // 原始 MIT Kp [Nm/rad]
};

// 由动作执行节点从 YAML 读取并传入；算法层不依赖 ROS 或 YAML 库。
struct TrajectoryImpedanceParameters {
  bool enabled{false};
  double spring_torque_limit_nm{3.0};  // 最大弹簧恢复力矩绝对值 [Nm]
};

struct TrajectoryImpedanceResult {
  std::vector<double> effort_delta_nm;  // 与 points 逐位对齐 [Nm]
};

// 逐电机计算前馈修正量：
//   tau_p = kp * (q_des - q_actual)
//   delta = clamp(tau_p, -limit, limit) - tau_p
// 调用方发送 tau_ff_original + delta，保持 q_des、dq_des、Kp、Kd 不变。
// 关闭时返回等长零数组；启用时无效数值抛出 std::invalid_argument。
// 不负责反馈超时、最终 TFF 量程/量化或总电机力矩保护，由调用方处理。
// 必须在每次 MIT 指令更新前调用，不可作为离线轨迹前馈一次性计算。
TrajectoryImpedanceResult trajectory_impedance_feedforward(
    const std::vector<TrajectoryImpedancePoint> & points,
    const TrajectoryImpedanceParameters & parameters);

}  // namespace robot_dynamics
